// BVH_Displaced traversal on the GPU (tinybvh::BVH_Displaced, after Build), in float: a 4-wide tree over the base
// triangles, and below each base triangle an implicit 4-ary tree over its micro-grid whose boxes are computed during
// traversal (the full zero tree, albert-041 / ruben-043). Nothing is stored per tree node except, by default, a 2-byte
// height range. A tree leaf is one micro-triangle, tested with the class's vertices and triangle test, so the hits are
// the CPU's (BVH_Displaced::Intersect / IsOccluded), up to ties at shared edges.
//
// Build options: BVH_Displaced::GPUOptions() (-DDISP_TREE_L, -DDISP_TREE_STACK, -DDISP_BAKED), and
// for the CPU's floats -cl-fp32-correctly-rounded-divide-sqrt, without -cl-fast-relaxed-math.
// - DISP_TREE_L: Level(), the levels of the per-face trees.
// - DISP_TREE_STACK: the stack entries a ray may need (GPUStackSize()).
// - DISP_BAKED=<MapFloats()>u: the micro-vertex heights are read from the baked table after the map (GetMicroHeights());
//   without it they are filtered from the map.
//
// Buffers, from BVH_Displaced's read-only accessors:
// - nodes: GetGPUNodes(), 7 float4 (112 bytes) per BVH_Displaced::Node: xmin[4], xmax[4], ymin[4], ymax[4], zmin[4],
//   zmax[4], child[4] (0: empty; bit 31: a leaf, count - 1 in bits 27..30, the first entry of faceList in bits 0..26;
//   else a node). Node 0 is the root.
// - faceList: GetGPUFaceList(), base triangle indices.
// - corners: 3 float4 per corner c = 3 f + k: (GetCornerPositions()[c], GetCornerScales()[c]),
//   (GetCornerNormals()[c], 0), (GetCornerUVs()[c], 0, 0).
// - faces: GetGPUFaces(), 9 float4 per base triangle: (root box min, eps), (root box max, hlo), (origin, hhi), (R0,
//   PEi.x), (R1, PEi.y), (R2, PEi.z), (PEj, DA.x), (DA.y, DA.z, DEi.x, DEi.y), (DEi.z, DEj): the root box in world
//   space, the rest in the face's frame (rotation rows R0, R1, R2 about the origin, the face's first corner).
// - subs: GetGPUSubs(), per heap index: down | i0 << 1 | j0 << 14 | level << 27.
// - ranges: GetGPURanges() (2 bytes per face and node m >= 1).
// - map: GetHeightMap(), MapFloats() floats (texels, then the (lo, hi) pairs of each mip level), then with DISP_BAKED
//   the baked heights (GetMicroHeights(), triCount x MicroHeightsPerFace() floats).
// - meta: 104 uints: MapWidth(), MapHeight(), MipLevels(), 1 << Level(), then as_uint of heightScale, heightOffset
//   and creaseCos (not read here), then skipping (not read here), then MipOffset( L ), MipWidth( L ), MipHeight( L ) for
//   L < 32, 32 each.
// Hit: (t, u, v, base triangle as uint), u and v on the base triangle (as BVH_Displaced::Intersect); a miss leaves t
// at tmax and the triangle at ~0. disp_normal gives the micro-triangle's normal at a hit (BVH_Displaced::GetNormal).
//
// The per-face tree (BVH_Displaced's GPU data comment): heap order, node m has the children 4m + 1 .. 4m + 4, the root
// (m = 0) is the face, the nodes of level DISP_TREE_L are the micro-triangles. A node's children's boxes come from its
// six lattice points and the children's height ranges: per axis P = i PEi + j PEj and D = (DA + i DEi) + j DEj, per
// child the min and max of P + hl D and P + hh D over its three points, minus and plus eps. The boxes are in the
// face's frame (albert-045: tighter on sloped faces, 0.78-0.83x the node visits of world boxes on filled primary rays
// and 0.54-0.71x on shadow rays in the CPU count): the ray is rotated when the walk enters a face's tree, and the
// base tree, root boxes and micro-triangle test stay in world space. The box arithmetic uses fused
// multiply-add (albert-044: 1.04-1.09x on filled frames): a box only has to hold its micro-vertices, and eps covers far
// more than the one-ulp difference; the micro-triangle test keeps the CPU's floats, so the hits do not change. The ranges:
// relative to the parent's (2 bytes each), clamped to the face's range [hlo, hhi].
// The height map's sides are powers of two (BVH_Displaced::Build refuses others), so texel addressing wraps with masks.

#pragma OPENCL FP_CONTRACT OFF

#ifndef DISP_TREE_L
#error "traverse_displaced.cl: build with BVH_Displaced::GPUOptions() (DISP_TREE_L and the rest)"
#endif
#ifndef DISP_TREE_STACK
#define DISP_TREE_STACK 96
#endif
#define DISP_BIG 1e30f
#define DISP_LEAF 0x80000000u
#define DISP_FACE_FLOAT4 9 // BVH_Displaced::GPU_FACE_FLOAT4
#define DISP_TREE_R ((((uint)1 << (2 * DISP_TREE_L)) - 1) / 3) // internal nodes per face
#define DISP_TREE_HEAP ((((uint)1 << (2 * DISP_TREE_L + 2)) - 1) / 3) // all nodes per face (GPUSubCount())
// a stack entry: kind in bits 62..63; a base node or a base leaf (Node's child reference) in bits 0..31; or a face in
// bits 32..61 and a heap index in bits 0..31
#define DISP_K_BASE 0u
#define DISP_K_LEAF 1u
#define DISP_K_NODE 2u
#define DISP_K_MICRO 3u
#define DISP_REF( kind, hi, lo ) (((ulong)(kind) << 62) | ((ulong)(hi) << 32) | (ulong)(lo))

typedef struct
{
	global const float4* nodes;
	global const uint* faceList;
	global const float4* corners;
	global const float4* faces;
	global const uint* subs;
	global const uchar* ranges;
	global const float* map;
	global const uint* meta;
	uint mapW, mapH, mipLevels, n; // n: micro-triangles per base triangle edge
	float scale, offset;
} DispMesh;

DispMesh disp_mesh( global const float4* nodes, global const uint* faceList, global const float4* corners, global const float4* faces,
	global const uint* subs, global const uchar* ranges, global const float* map, global const uint* meta )
{
	DispMesh m;
	m.nodes = nodes, m.faceList = faceList, m.corners = corners, m.faces = faces, m.subs = subs, m.ranges = ranges, m.map = map, m.meta = meta;
	m.mapW = meta[0], m.mapH = meta[1], m.mipLevels = meta[2], m.n = meta[3];
	m.scale = as_float( meta[4] ), m.offset = as_float( meta[5] );
	return m;
}

// ---- vector math in TinyBVH's operation order (the built-in dot and cross may fuse) --------------------------------
float3 disp_cross( const float3 a, const float3 b ) { return (float3)( a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x ); }
float disp_dot( const float3 a, const float3 b ) { return a.x * b.x + a.y * b.y + a.z * b.z; }
float3 disp_normalize( const float3 a ) { const float l = sqrt( disp_dot( a, a ) ); return a * (l == 0 ? 0 : 1.0f / l); }
float disp_rcp( const float x ) { return fabs( x ) >= 1e-30f ? 1 / x : copysign( 1e30f, x ); } // no inf - inf in the slabs

// ---- corners and the height map -----------------------------------------------------------------------------------------
float3 disp_P( const DispMesh* m, const uint c ) { return m->corners[c * 3].xyz; }
float3 disp_N( const DispMesh* m, const uint c ) { return m->corners[c * 3 + 1].xyz; }
float2 disp_UV( const DispMesh* m, const uint c ) { return m->corners[c * 3 + 2].xy; }
float3 disp_dir( const DispMesh* m, const uint c ) { return m->corners[c * 3 + 1].xyz * m->corners[c * 3].w; }

float disp_texel( const DispMesh* m, int x, int y )
{
	x &= (int)m->mapW - 1, y &= (int)m->mapH - 1;
	return m->map[(uint)x + (uint)y * m->mapW];
}
float disp_height( const DispMesh* m, const float2 uv ) // bilinear, wrapping
{
	const float x = uv.x * (float)m->mapW - 0.5f, y = uv.y * (float)m->mapH - 0.5f, fx = floor( x ), fy = floor( y );
	const int ix = (int)fx, iy = (int)fy;
	const float ax = x - fx, ay = y - fy;
	const float t00 = disp_texel( m, ix, iy ), t10 = disp_texel( m, ix + 1, iy ), t01 = disp_texel( m, ix, iy + 1 ), t11 = disp_texel( m, ix + 1, iy + 1 );
	const float top = t00 + (t10 - t00) * ax, bottom = t01 + (t11 - t01) * ax;
	return m->offset + m->scale * (top + (bottom - top) * ay);
}

// ---- the surface: micro-vertex = position + height * direction, interpolated over the base triangle ----------------
// The height of micro-vertex (i, j) of face f, at uv: from the map, or with DISP_BAKED from the baked table (per face
// (n + 1)(n + 2) / 2 heights, row i from i (2 n + 3 - i) / 2; the floats disp_height returns for them, bit-exact).
float disp_vh( const DispMesh* m, const uint f, const uint i, const uint j, const float2 uv )
{
#ifdef DISP_BAKED
	const uint n = m->n;
	return m->map[(size_t)(DISP_BAKED) + (size_t)f * ((n + 1) * (n + 2) / 2) + i * (2 * n + 3 - i) / 2 + j];
#else
	return disp_height( m, uv );
#endif
}
// A micro-vertex's position on the base triangle, displacement direction and uv: a corner, a point on an edge
// (from the edge's smaller corner, so neighbours agree), or inside
void disp_frame_corner( const DispMesh* m, const uint c, float3* p, float3* d, float2* uv ) { *p = disp_P( m, c ), * d = disp_dir( m, c ), * uv = disp_UV( m, c ); }
void disp_frame_edge( const DispMesh* m, uint ca, uint cb, uint k, float3* p, float3* d, float2* uv )
{
	const float3 pa = disp_P( m, ca ), pb = disp_P( m, cb );
	if (pb.x < pa.x || (pb.x == pa.x && (pb.y < pa.y || (pb.y == pa.y && pb.z < pa.z)))) { const uint t = ca; ca = cb, cb = t, k = m->n - k; }
	const float f = (float)k / (float)m->n;
	*p = disp_P( m, ca ) + (disp_P( m, cb ) - disp_P( m, ca )) * f;
	const float3 da = disp_dir( m, ca ), db = disp_dir( m, cb );
	*d = da + (db - da) * f;
	*uv = disp_UV( m, ca ) + (disp_UV( m, cb ) - disp_UV( m, ca )) * f;
}
void disp_frame( const DispMesh* m, const uint f, const uint i, const uint j, float3* p, float3* d, float2* uv ) // at barycentrics (i / n, j / n)
{
	const uint c = f * 3, n = m->n;
	if (i == 0 && j == 0) { disp_frame_corner( m, c, p, d, uv ); return; }
	if (i == n) { disp_frame_corner( m, c + 1, p, d, uv ); return; }
	if (j == n) { disp_frame_corner( m, c + 2, p, d, uv ); return; }
	if (j == 0) { disp_frame_edge( m, c, c + 1, i, p, d, uv ); return; }
	if (i == 0) { disp_frame_edge( m, c, c + 2, j, p, d, uv ); return; }
	if (i + j == n) { disp_frame_edge( m, c + 1, c + 2, j, p, d, uv ); return; }
	const float s = 1.0f / (float)n, b1 = (float)i * s, b2 = (float)j * s, b0 = (float)(n - i - j) * s;
	*p = disp_P( m, c ) * b0 + disp_P( m, c + 1 ) * b1 + disp_P( m, c + 2 ) * b2;
	*d = disp_dir( m, c ) * b0 + disp_dir( m, c + 1 ) * b1 + disp_dir( m, c + 2 ) * b2;
	*uv = disp_UV( m, c ) * b0 + disp_UV( m, c + 1 ) * b1 + disp_UV( m, c + 2 ) * b2;
}
float3 disp_micro_vertex( const DispMesh* m, const uint f, const uint i, const uint j ) // position + height * direction
{
	float3 p, d;
	float2 uv;
	disp_frame( m, f, i, j, &p, &d, &uv );
	return p + disp_vh( m, f, i, j, uv ) * d;
}
// Micro-triangle id = 2 (i n + j) + down; its corners on the grid: (i, j), (i + 1, j), (i, j + 1), or for down:
// (i + 1, j), (i + 1, j + 1), (i, j + 1)
void disp_micro_grid( const DispMesh* m, const uint id, uint* g )
{
	const uint i = (id >> 1) >> (31 - clz( m->n )), j = (id >> 1) & (m->n - 1); // n is a power of two
	if (!(id & 1)) g[0] = i, g[1] = j, g[2] = i + 1, g[3] = j, g[4] = i, g[5] = j + 1;
	else g[0] = i + 1, g[1] = j, g[2] = i + 1, g[3] = j + 1, g[4] = i, g[5] = j + 1;
}
void disp_micro_triangle( const DispMesh* m, const uint f, const uint id, float3* v0, float3* v1, float3* v2 )
{
	uint g[6];
	disp_micro_grid( m, id, g );
	*v0 = disp_micro_vertex( m, f, g[0], g[1] ), * v1 = disp_micro_vertex( m, f, g[2], g[3] ), * v2 = disp_micro_vertex( m, f, g[4], g[5] );
}
// TinyBVH's triangle test (Moeller-Trumbore). hit: (t, u, v, micro-triangle id), u and v on the micro-triangle.
bool disp_test_tri( const float3 p0, const float3 p1, const float3 p2, const uint id, const float3 O, const float3 D, float4* hit )
{
	const float3 e1 = p1 - p0, e2 = p2 - p0, h = disp_cross( D, e2 );
	const float a = disp_dot( e1, h );
	if (a == 0) return false;
	const float3 s = O - p0;
	const float xs = disp_dot( s, h );
	const float3 q = disp_cross( s, e1 );
	const float ys = disp_dot( D, q );
	const float k = 1 / a;
	const float u = k * xs;
	const float v = k * ys;
	if (!(u >= 0 && v >= 0 && u + v <= 1)) return false;
	const float t = k * disp_dot( e2, q );
	if (!(t >= 0 && t < hit->x)) return false;
	*hit = (float4)( t, u, v, as_float( id ) );
	return true;
}
// A micro-hit (t, micro u, micro v, micro id) of face f as (t, u, v, f), u and v on the base triangle
void disp_set_hit( const DispMesh* m, const uint f, const float4 h, float4* hit )
{
	uint g[6];
	disp_micro_grid( m, as_uint( h.w ), g );
	const float w = 1 - h.y - h.z, invn = 1.0f / (float)m->n;
	const float b1 = ((float)g[0] * w + (float)g[2] * h.y + (float)g[4] * h.z) * invn;
	const float b2 = ((float)g[1] * w + (float)g[3] * h.y + (float)g[5] * h.z) * invn;
	*hit = (float4)( h.x, b1, b2, as_float( f ) );
}

// ---- the per-face tree: computed boxes ---------------------------------------------------------------------------------
#define DISP_FACE( m, f ) ((m)->faces + (size_t)(f) * DISP_FACE_FLOAT4)
#define DISP_ZC( v, a ) ((a) == 0 ? (v).x : ((a) == 1 ? (v).y : (v).z))
#define DISP_ZC4( v, c ) ((c) == 0 ? (v).x : ((c) == 1 ? (v).y : ((c) == 2 ? (v).z : (v).w)))
// A node's six lattice points, as (di, dj) from (i0, j0), s = S / 2: up: (0, 0), (s, 0), (S, 0), (0, s), (s, s), (0, S);
// down: (S, 0), (s, s), (0, S), (S, s), (s, S), (S, S). Both kinds then have the children c0 = {0, 1, 3}, c1 = {1, 2, 4},
// c2 = {3, 4, 5}, c3 = {1, 3, 4} (the class's point sets; only a down node's labels differ).
void disp_zero_lattice( const uint sub, const uint n, float* fi, float* fj )
{
	const uint i0 = (sub >> 1) & 0x1fffu, j0 = (sub >> 14) & 0x1fffu, S = n >> (sub >> 27), s = S >> 1;
	if ((sub & 1) == 0)
	{
		fi[0] = (float)i0, fi[1] = (float)(i0 + s), fi[2] = (float)(i0 + S), fi[3] = (float)i0, fi[4] = (float)(i0 + s), fi[5] = (float)i0;
		fj[0] = (float)j0, fj[1] = (float)j0, fj[2] = (float)j0, fj[3] = (float)(j0 + s), fj[4] = (float)(j0 + s), fj[5] = (float)(j0 + S);
	}
	else
	{
		fi[0] = (float)(i0 + S), fi[1] = (float)(i0 + s), fi[2] = (float)i0, fi[3] = (float)(i0 + S), fi[4] = (float)(i0 + s), fi[5] = (float)(i0 + S);
		fj[0] = (float)j0, fj[1] = (float)(j0 + s), fj[2] = (float)(j0 + S), fj[3] = (float)(j0 + s), fj[4] = (float)(j0 + S), fj[5] = (float)(j0 + S);
	}
}
// The four children's boxes (b[0] xmin of children 0..3, b[1] xmax, b[2] ymin, ..., b[5] zmax) from the lattice and
// the children's height ranges [hl, hh]
void disp_zero_boxes( const DispMesh* m, const uint f, const uint sub, const float4 hl, const float4 hh, float4* b )
{
	const global float4* fr = DISP_FACE( m, f );
	const float eps = fr[0].w;
	// the frame vectors, in the face's frame (its first corner is 0)
	const float4 g6 = fr[6], g7 = fr[7], g8 = fr[8];
	const float3 vEi = (float3)( fr[3].w, fr[4].w, fr[5].w ), vEj = g6.xyz, vDA = (float3)( g6.w, g7.x, g7.y );
	const float3 vDi = (float3)( g7.z, g7.w, g8.x ), vDj = g8.yzw;
	float fi[6], fj[6];
	disp_zero_lattice( sub, m->n, fi, fj );
#pragma unroll
	for (int a = 0; a < 3; a++)
	{
		const float PEi = DISP_ZC( vEi, a ), PEj = DISP_ZC( vEj, a );
		const float DA = DISP_ZC( vDA, a ), DEi = DISP_ZC( vDi, a ), DEj = DISP_ZC( vDj, a );
		float P[6], Dv[6];
#pragma unroll
		for (int x = 0; x < 6; x++) P[x] = fma( fj[x], PEj, fi[x] * PEi ), Dv[x] = fma( fj[x], DEj, fma( fi[x], DEi, DA ) );
#define DISP_ZBOX( c, p, q, r, LO, HI ) { \
			const float l = DISP_ZC4( hl, c ), u = DISP_ZC4( hh, c ); \
			const float a0 = fma( l, Dv[p], P[p] ), a1 = fma( l, Dv[q], P[q] ), a2 = fma( l, Dv[r], P[r] ); \
			const float a3 = fma( u, Dv[p], P[p] ), a4 = fma( u, Dv[q], P[q] ), a5 = fma( u, Dv[r], P[r] ); \
			LO = fmin( fmin( fmin( a0, a1 ), fmin( a2, a3 ) ), fmin( a4, a5 ) ) - eps; \
			HI = fmax( fmax( fmax( a0, a1 ), fmax( a2, a3 ) ), fmax( a4, a5 ) ) + eps; }
		float4 lo, hi;
		DISP_ZBOX( 0, 0, 1, 3, lo.x, hi.x ) DISP_ZBOX( 1, 1, 2, 4, lo.y, hi.y ) DISP_ZBOX( 2, 3, 4, 5, lo.z, hi.z ) DISP_ZBOX( 3, 1, 3, 4, lo.w, hi.w )
#undef DISP_ZBOX
		b[2 * a] = lo, b[2 * a + 1] = hi;
	}
}
// Every range is clamped to the face's micro-vertex height range (record floats 7 and 11)
void disp_zero_clamp( const global float4* fr, float4* hl, float4* hh )
{
	*hl = fmax( *hl, (float4)( fr[1].w ) ), * hh = fmin( *hh, (float4)( fr[2].w ) );
}
// 2-byte ranges: the four children of node m (heap indices 4m + 1 .. 4m + 4) relative to m's range pr
void disp_zero_ranges( const DispMesh* m, const uint f, const uint hm, const float2 pr, float4* hl, float4* hh )
{
	const uchar8 q = vload8( 0, m->ranges + ((size_t)f * (DISP_TREE_HEAP - 1) + 4 * hm) * 2 );
	const float step = (pr.y - pr.x) * (1.0f / 255.0f);
	*hl = (float4)( pr.x ) + convert_float4( q.even ) * step, * hh = (float4)( pr.x ) + convert_float4( q.odd ) * step;
	disp_zero_clamp( DISP_FACE( m, f ), hl, hh );
}

// ---- traversal ---------------------------------------------------------------------------------------------------------
// A box's entry distance if the ray enters it before tmax, else DISP_BIG
float disp_box( const float4 lo, const float4 hi, const float3 O, const float3 rD, const float tmax )
{
	const float x0 = (lo.x - O.x) * rD.x, x1 = (hi.x - O.x) * rD.x;
	const float y0 = (lo.y - O.y) * rD.y, y1 = (hi.y - O.y) * rD.y;
	const float z0 = (lo.z - O.z) * rD.z, z1 = (hi.z - O.z) * rD.z;
	const float tn = fmax( fmax( fmin( x0, x1 ), fmin( y0, y1 ) ), fmax( fmin( z0, z1 ), 0.0f ) );
	const float tf = fmin( fmin( fmax( x0, x1 ), fmax( y0, y1 ) ), fmax( z0, z1 ) );
	return (tn <= tf && tn < tmax) ? tn : DISP_BIG;
}
// Nearest hit (anyHit false) or any hit closer than tmax. Returns (t, u, v, base triangle). Children whose boxes the
// ray enters before the nearest hit so far go on the stack farthest first; the nearest is visited next. A base leaf
// puts its faces' roots on the stack (with several faces, those whose root boxes the ray enters); a face's tree node
// computes its children's boxes; a micro-triangle is tested.
float4 disp_trace( const DispMesh* m, const float3 O, const float3 D, const float tmax, const bool anyHit )
{
	float4 h = (float4)( tmax, 0, 0, 0 ); // the nearest micro hit so far: (t, micro u, micro v, micro id)
	uint hf = ~0u; // and its face
	const float3 rD = (float3)( disp_rcp( D.x ), disp_rcp( D.y ), disp_rcp( D.z ) );
	ulong stackR[DISP_TREE_STACK];
	float stackT[DISP_TREE_STACK];
	float2 stackH[DISP_TREE_STACK], curH = (float2)( 0 ); // a tree node's height range, decoded by its parent
	uint sp = 0;
	uint lf = ~0u; // the face whose frame lO, lrD hold (albert-045)
	float3 lO = (float3)( 0 ), lrD = (float3)( 0 );
	ulong cur = DISP_REF( DISP_K_BASE, 0, 0 ); // the root of the base tree
	float curT = 0;
	while (true)
	{
		const uint kind = (uint)(cur >> 62), lo = (uint)cur, hi = (uint)(cur >> 32) & 0x3fffffffu;
		bool next = false; // a child became cur
		if (kind == DISP_K_LEAF) // a base leaf: its faces' roots
		{
			const uint first = lo & 0x7ffffffu, cnt = ((lo >> 27) & 15) + 1;
			for (uint p = first; p < first + cnt; p++)
			{
				const uint f = m->faceList[p];
				float t = curT; // one face: the leaf's box is its root box
				if (cnt > 1)
				{
					const global float4* fb = DISP_FACE( m, f );
					t = disp_box( fb[0], fb[1], O, rD, h.x );
					if (t >= DISP_BIG) continue;
				}
				if (sp < DISP_TREE_STACK)
				{
					stackR[sp] = DISP_REF( DISP_TREE_R ? DISP_K_NODE : DISP_K_MICRO, f, 0 ), stackT[sp] = t;
					stackH[sp] = (float2)( DISP_FACE( m, f )[1].w, DISP_FACE( m, f )[2].w ); // the root: the face's range
					sp++;
				}
			}
		}
		else if (kind == DISP_K_MICRO) // a micro-triangle: heap index lo of face hi
		{
			const uint s = m->subs[lo], id = 2 * (((s >> 1) & 0x1fffu) * m->n + ((s >> 14) & 0x1fffu)) + (s & 1);
			float3 p0, p1, p2;
			disp_micro_triangle( m, hi, id, &p0, &p1, &p2 );
			if (disp_test_tri( p0, p1, p2, id, O, D, &h ))
			{
				hf = hi;
				if (anyHit) break;
			}
		}
		else // a node of the base tree or of a face's tree: its four children's boxes
		{
			float4 b[6];
			ulong r0, r1, r2, r3;
			float2 g0 = (float2)( 0 ), g1 = g0, g2 = g0, g3 = g0; // the children's ranges, for the stack
			uint4 valid;
			float3 bO = O, brD = rD; // the ray in the boxes' space: world, or the face's frame
			if (kind == DISP_K_BASE)
			{
				const global float4* n4 = m->nodes + (size_t)lo * 7;
				b[0] = n4[0], b[1] = n4[1], b[2] = n4[2], b[3] = n4[3], b[4] = n4[4], b[5] = n4[5];
				const uint4 c = as_uint4( n4[6] );
				valid = (uint4)( c.x != 0, c.y != 0, c.z != 0, c.w != 0 );
				r0 = DISP_REF( (c.x & DISP_LEAF) ? DISP_K_LEAF : DISP_K_BASE, 0, c.x ), r1 = DISP_REF( (c.y & DISP_LEAF) ? DISP_K_LEAF : DISP_K_BASE, 0, c.y );
				r2 = DISP_REF( (c.z & DISP_LEAF) ? DISP_K_LEAF : DISP_K_BASE, 0, c.z ), r3 = DISP_REF( (c.w & DISP_LEAF) ? DISP_K_LEAF : DISP_K_BASE, 0, c.w );
			}
			else
			{
				const uint sub = m->subs[lo];
				float4 hl, hh;
				disp_zero_ranges( m, hi, lo, curH, &hl, &hh );
				g0 = (float2)( hl.x, hh.x ), g1 = (float2)( hl.y, hh.y ), g2 = (float2)( hl.z, hh.z ), g3 = (float2)( hl.w, hh.w );
				disp_zero_boxes( m, hi, sub, hl, hh, b );
				if (hi != lf) // the ray in the face's frame: R (O - origin), R D
				{
					const global float4* fr = DISP_FACE( m, hi );
					const float3 R0 = fr[3].xyz, R1 = fr[4].xyz, R2 = fr[5].xyz, d = O - fr[2].xyz;
					lO = (float3)( disp_dot( R0, d ), disp_dot( R1, d ), disp_dot( R2, d ) );
					lrD = (float3)( disp_rcp( disp_dot( R0, D ) ), disp_rcp( disp_dot( R1, D ) ), disp_rcp( disp_dot( R2, D ) ) );
					lf = hi;
				}
				bO = lO, brD = lrD;
				const uint c0 = 4 * lo + 1, kind1 = c0 >= DISP_TREE_R ? DISP_K_MICRO : DISP_K_NODE;
				valid = (uint4)( 1 );
				r0 = DISP_REF( kind1, hi, c0 ), r1 = DISP_REF( kind1, hi, c0 + 1 ), r2 = DISP_REF( kind1, hi, c0 + 2 ), r3 = DISP_REF( kind1, hi, c0 + 3 );
			}
			const float4 x0 = (b[0] - bO.x) * brD.x, x1 = (b[1] - bO.x) * brD.x;
			const float4 y0 = (b[2] - bO.y) * brD.y, y1 = (b[3] - bO.y) * brD.y;
			const float4 z0 = (b[4] - bO.z) * brD.z, z1 = (b[5] - bO.z) * brD.z;
			const float4 tn = fmax( fmax( fmin( x0, x1 ), fmin( y0, y1 ) ), fmax( fmin( z0, z1 ), (float4)( 0 ) ) );
			const float4 tf = fmin( fmin( fmax( x0, x1 ), fmax( y0, y1 ) ), fmax( z0, z1 ) );
			float t0 = (valid.x && tn.x <= tf.x && tn.x < h.x) ? tn.x : DISP_BIG, t1 = (valid.y && tn.y <= tf.y && tn.y < h.x) ? tn.y : DISP_BIG;
			float t2 = (valid.z && tn.z <= tf.z && tn.z < h.x) ? tn.z : DISP_BIG, t3 = (valid.w && tn.w <= tf.w && tn.w < h.x) ? tn.w : DISP_BIG;
#define DISP_TSWAP( a, b ) if (t##b < t##a) { const float t = t##a; t##a = t##b, t##b = t; const ulong r = r##a; r##a = r##b, r##b = r; const float2 g = g##a; g##a = g##b, g##b = g; }
			DISP_TSWAP( 0, 1 ) DISP_TSWAP( 2, 3 ) DISP_TSWAP( 0, 2 ) DISP_TSWAP( 1, 3 ) DISP_TSWAP( 1, 2 )
#undef DISP_TSWAP
			if (t3 < DISP_BIG && sp < DISP_TREE_STACK) stackR[sp] = r3, stackH[sp] = g3, stackT[sp++] = t3;
			if (t2 < DISP_BIG && sp < DISP_TREE_STACK) stackR[sp] = r2, stackH[sp] = g2, stackT[sp++] = t2;
			if (t1 < DISP_BIG && sp < DISP_TREE_STACK) stackR[sp] = r1, stackH[sp] = g1, stackT[sp++] = t1;
			if (t0 < DISP_BIG) cur = r0, curH = g0, curT = t0, next = true;
		}
		if (next) continue;
		// pop the nearest waiting entry that starts before the nearest hit so far
		bool found = false;
		while (sp)
		{
			sp--;
			if (stackT[sp] < h.x) { cur = stackR[sp], curH = stackH[sp], curT = stackT[sp], found = true; break; }
		}
		if (!found) break;
	}
	float4 hit = (float4)( tmax, 0, 0, as_float( ~0u ) );
	if (hf != ~0u) disp_set_hit( m, hf, h, &hit );
	return hit;
}

// The unit normal of the micro-triangle at a hit, turned to face the ray (BVH_Displaced::GetNormal)
float3 disp_normal( const DispMesh* m, const float4 hit, const float3 D )
{
	const int n = (int)m->n;
	const float x = hit.y * n, y = hit.z * n;
	int i = max( min( (int)floor( x ), n - 1 ), 0 ), j = max( min( (int)floor( y ), n - 1 ), 0 );
	while (i + j > n - 1) { if (i > j) i--; else j--; }
	const bool down = (x - i) + (y - j) > 1 && i + j + 1 < n;
	float3 v0, v1, v2;
	disp_micro_triangle( m, as_uint( hit.w ), 2 * (uint)(i * n + j) + (down ? 1 : 0), &v0, &v1, &v2 );
	const float3 N = disp_normalize( disp_cross( v1 - v0, v2 - v0 ) );
	return disp_dot( N, D ) > 0 ? N * -1.0f : N;
}

// Batch entry points, packed rays: rays[2 i] = (O, tmax), rays[2 i + 1] = (D, 0).
// Nearest: hits[i] = (t, u, v, base triangle as uint; ~0 on a miss). Any hit: occluded[i] = 1 or 0.
void kernel batch_displaced( global const float4* nodes, global const uint* faceList, global const float4* corners, global const float4* faces,
	global const uint* subs, global const uchar* ranges, global const float* map, global const uint* meta, global const float4* rays, global float4* hits, const uint count )
{
	const uint i = get_global_id( 0 );
	if (i >= count) return;
	const DispMesh m = disp_mesh( nodes, faceList, corners, faces, subs, ranges, map, meta );
	const float4 O4 = rays[2 * i], D4 = rays[2 * i + 1];
	hits[i] = disp_trace( &m, O4.xyz, D4.xyz, O4.w, false );
}
void kernel batch_displaced_any( global const float4* nodes, global const uint* faceList, global const float4* corners, global const float4* faces,
	global const uint* subs, global const uchar* ranges, global const float* map, global const uint* meta, global const float4* rays, global uint* occluded, const uint count )
{
	const uint i = get_global_id( 0 );
	if (i >= count) return;
	const DispMesh m = disp_mesh( nodes, faceList, corners, faces, subs, ranges, map, meta );
	const float4 O4 = rays[2 * i], D4 = rays[2 * i + 1];
	occluded[i] = as_uint( disp_trace( &m, O4.xyz, D4.xyz, O4.w, true ).w ) != ~0u ? 1 : 0;
}

#pragma OPENCL FP_CONTRACT ON
