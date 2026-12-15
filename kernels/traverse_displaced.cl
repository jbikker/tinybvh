// BVH_Displaced traversal on the GPU (tinybvh::BVH_Displaced, after Build), in float: a 4-wide tree over the base
// triangles, and below each base triangle an implicit 4-ary tree over its micro-grid whose boxes are computed during
// traversal (the zero tree). Nothing is stored per tree node except a 2-byte height range. A tree leaf is one micro-triangle, tested with the class's vertices and triangle test, so the hits are
// the CPU's (BVH_Displaced::Intersect / IsOccluded), up to ties at shared edges.
//
// Build options: BVH_Displaced::GPUOptions() (-DDISP_TREE_L, -DDISP_TREE_STACK, -DDISP_FACES, -DDISP_BAKED), and
// for the CPU's floats -cl-fp32-correctly-rounded-divide-sqrt, without -cl-fast-relaxed-math.
// - DISP_TREE_L: Level(), the levels of the per-face trees.
// - DISP_TREE_STACK: the stack entries a ray may need (GPUStackSize()).
// - DISP_FACES: the base triangle count; it sizes the packed stack reference (DISP_PACK_REF below).
// - DISP_BAKED=<MapFloats()>u: the micro-vertex heights are read from the baked table after the map (GetMicroHeights());
//   without it they are filtered from the map.
// - DISP_ITEMS=k (displacementSettings.gpuItemLevel = k > 0): the base tree is over each face's tree nodes of level k
//   (items) instead of whole faces: nodes is then GetGPUItemNodes() and faceList is GetGPUItems() (below).
//
// Buffers, from BVH_Displaced's read-only accessors:
// - nodes: GetGPUNodes(), 7 float4 (112 bytes) per BVH_Displaced::Node: xmin[4], xmax[4], ymin[4], ymax[4], zmin[4],
//   zmax[4], child[4] (0: empty; bit 31: a leaf, count - 1 in bits 27..30, the first entry of faceList in bits 0..26;
//   else a node). Node 0 is the root.
// - faceList: GetGPUFaceList(), base triangle indices; with DISP_ITEMS GetGPUItems(), 3 float4 per item: (bmin, face),
//   (bmax, heap index), (Pl, Ph, 0, 0), the node's world box and its range interval.
// - corners: GetGPUCorners(), 2 float4 per corner c = 3 f + k: (P, u), (D, v), D the displacement direction.
// - faces: GetGPUFaces(), one BVH_Displaced::GPUFace (9 float4) per base triangle: PEi, eps, PEj, hlo, DA, hhi, DEi,
//   DEj, bmin, bmax, origin, R0, R1, R2 (floats 0..35). The root box (bmin, bmax) is in world space, the rest in the
//   face's frame. A face-node visit reads floats 0..17 (float4 0..4), face entry floats 24..35 (float4 6..8).
// - subs: GetGPUSubs(), per heap index: down | i0 << 1 | j0 << 14 | level << 27.
// - ranges: GetGPURanges() (2 bytes per face and node m >= 1).
// - map: GetHeightMap(), MapFloats() = MapWidth() x MapHeight() texels, then with DISP_BAKED the baked heights
//   (GetMicroHeights(), triCount x MicroHeightsPerFace() floats).
// - meta: GetGPUMeta(), 8 uints: [0] MapWidth(), [1] MapHeight(), [4] and [5] as_uint of heightScale and heightOffset
//   (the rest is not read here; n is 1 << DISP_TREE_L).
// Hit: (t, u, v, base triangle as uint), u and v on the base triangle (as BVH_Displaced::Intersect); a miss leaves t
// at tmax and the triangle at ~0. disp_normal gives the micro-triangle's normal at a hit (BVH_Displaced::GetNormal).
//
// The math (the surface, the per-face tree, the boxes and the face frames) is BVH_Displaced's GPU data comment in
// tiny_bvh_base.h; the CPU walk (BVH_Displaced::Intersect) computes the same boxes two levels at a time. Here:
// - A face node computes its four children's boxes in the face's frame (disp_zero_boxes); the ray is rotated into the
//   frame once per face (disp_face_ray). The base tree, root boxes and micro-triangle test stay in world space.
// - The box arithmetic uses fused multiply-add: a box only has to hold its micro-vertices, and eps covers far more than
//   the one-ulp difference. The micro-triangle test keeps the CPU's floats (FP_CONTRACT off), so the hits are the CPU's.
// The height map's sides are powers of two (BVH_Displaced::Build refuses others), so texel addressing wraps with masks.

#pragma OPENCL FP_CONTRACT OFF

#ifndef DISP_TREE_L
#error "traverse_displaced.cl: build with BVH_Displaced::GPUOptions() (DISP_TREE_L and the rest)"
#endif
#ifndef DISP_ITEMS
#define DISP_ITEMS 0
#endif
#ifndef DISP_TREE_STACK
#define DISP_TREE_STACK 96
#endif
#define DISP_BIG 1e30f
#define DISP_LEAF 0x80000000u
#define DISP_FACE_FLOAT4 9 // BVH_Displaced::GPU_FACE_FLOAT4
#define DISP_N ((uint)1 << DISP_TREE_L) // micro-triangles per base triangle edge
#define DISP_TREE_R ((((uint)1 << (2 * DISP_TREE_L)) - 1) / 3) // internal nodes per face
#define DISP_TREE_HEAP ((((uint)1 << (2 * DISP_TREE_L + 2)) - 1) / 3) // all nodes per face (GPUSubCount())
// The stack entry switches (tom-041, timed on the R9700 in board/articles/tom-041.md; same hits either way):
// - DISP_STACK12 (default 0): 12-byte stack entries, a packed uint reference (below; it needs -DDISP_FACES=<base
//   triangles>, and a mesh that does not fit keeps the ulong), the entry distance and the range interval as one uint.
//   Filled primary rays (scanline): head L7 1.045x, grid 1.03x, glove 0.98x; grid zoom 1 1.16-1.21x; sphere zoom 1 0.85-0.94x.
// - DISP_LOCAL_TOP=<entries> (default 0, off): the bottom entries of each lane's stack in local memory, the rest in
//   private (scratch on AMD); the kernels then need work-groups of DISP_LOCAL_LANES (default 64). 16 entries: 0.42-0.91x
//   except glove zoom 1 tiles (1.10x); with DISP_STACK12 0.61-1.35x.
// - DISP_PACK_REF (default 1): the packed uint reference with the interval as two floats, a 16-byte entry; a mesh
//   that does not fit, or a build without DISP_FACES, keeps the ulong (20 bytes). Faster in all 40 timed cells: filled
//   primary rays (scanline) head L7 1.075x, grid 1.071x, glove 1.067x, sphere-1k 1.03-1.09x in every cell.
// - DISP_PACK_RANGE (default DISP_STACK12): the packed interval alone. It costs more than its 4 bytes save (16 bytes
//   with the ulong: 0.86-1.07x); it is what makes DISP_STACK12 lose on the sphere.
#ifndef DISP_STACK12
#define DISP_STACK12 0
#endif
#ifndef DISP_PACK_REF
#define DISP_PACK_REF 1
#endif
#ifndef DISP_PACK_RANGE
#define DISP_PACK_RANGE DISP_STACK12
#endif
#ifndef DISP_LOCAL_TOP
#define DISP_LOCAL_TOP 0
#endif
#ifndef DISP_LOCAL_LANES
#define DISP_LOCAL_LANES 64
#endif
// A reference (cur, the stack): a kind; a base node or a base leaf (Node's child reference); or a face and a heap index.
#define DISP_K_BASE 0u
#define DISP_K_LEAF 1u
#define DISP_K_NODE 2u
#define DISP_K_MICRO 3u
#if DISP_PACK_REF && defined DISP_FACES && DISP_FACES <= (1 << (29 - 2 * DISP_TREE_L)) && (DISP_FACES << (2 * DISP_ITEMS)) <= (1 << 26)
// (with DISP_ITEMS a base leaf's first entry indexes the items, up to DISP_FACES 4^DISP_ITEMS of them)
// uint: kind in bits 30..31; a base node's index, or a base leaf's first face in bits 0..25 and count - 1 in bits
// 26..29; or a face in bits DISP_HB..29 and a heap index (below 2^DISP_HB) in bits 0..DISP_HB - 1. DISP_LO is bits
// 0..29; a face kind's heap index is DISP_HEAP( DISP_LO( r ) ), masked only where the kind is known.
#define DISP_REF32 1
typedef uint disp_ref;
#define DISP_HB (2 * DISP_TREE_L + 1)
#define DISP_REF( kind, hi, lo ) (((uint)(kind) << 30) | ((uint)(hi) << DISP_HB) | (uint)(lo))
#define DISP_KIND( r ) ((uint)(r) >> 30)
#define DISP_HI( r ) (((uint)(r) & 0x3fffffffu) >> DISP_HB)
#define DISP_LO( r ) ((uint)(r) & 0x3fffffffu)
#define DISP_HEAP( lo ) ((lo) & ((1u << DISP_HB) - 1))
#define DISP_BASE_REF( c ) (((c) & DISP_LEAF) ? (DISP_K_LEAF << 30) | ((c) & 0x3ffffffu) | (((c) >> 1) & 0x3c000000u) : (c))
#define DISP_LEAF_FIRST( lo ) ((lo) & 0x3ffffffu)
#define DISP_LEAF_COUNT( lo ) ((((lo) >> 26) & 15) + 1)
#else
// ulong: kind in bits 62..63; a base node or a base leaf (Node's child reference) in bits 0..31; or a face in bits
// 32..61 and a heap index in bits 0..31
#define DISP_REF32 0
typedef ulong disp_ref;
#define DISP_REF( kind, hi, lo ) (((ulong)(kind) << 62) | ((ulong)(hi) << 32) | (ulong)(lo))
#define DISP_KIND( r ) ((uint)((r) >> 62))
#define DISP_HI( r ) ((uint)((r) >> 32) & 0x3fffffffu)
#define DISP_LO( r ) ((uint)(r))
#define DISP_HEAP( lo ) (lo)
#define DISP_BASE_REF( c ) DISP_REF( ((c) & DISP_LEAF) ? DISP_K_LEAF : DISP_K_BASE, 0, (c) )
#define DISP_LEAF_FIRST( lo ) ((lo) & 0x7ffffffu)
#define DISP_LEAF_COUNT( lo ) ((((lo) >> 27) & 15) + 1)
#endif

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
	uint mapW, mapH;
	float scale, offset;
} DispMesh;

DispMesh disp_mesh( global const float4* nodes, global const uint* faceList, global const float4* corners, global const float4* faces,
	global const uint* subs, global const uchar* ranges, global const float* map, global const uint* meta )
{
	DispMesh m;
	m.nodes = nodes, m.faceList = faceList, m.corners = corners, m.faces = faces, m.subs = subs, m.ranges = ranges, m.map = map, m.meta = meta;
	m.mapW = meta[0], m.mapH = meta[1], m.scale = as_float( meta[4] ), m.offset = as_float( meta[5] );
	return m;
}

// ---- vector math in TinyBVH's operation order (the built-in dot and cross may fuse) --------------------------------
float3 disp_cross( const float3 a, const float3 b ) { return (float3)( a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x ); }
float disp_dot( const float3 a, const float3 b ) { return a.x * b.x + a.y * b.y + a.z * b.z; }
float3 disp_normalize( const float3 a ) { const float l = sqrt( disp_dot( a, a ) ); return a * (l == 0 ? 0 : 1.0f / l); }
float disp_rcp( const float x ) { return fabs( x ) >= 1e-30f ? 1 / x : copysign( 1e30f, x ); } // no inf - inf in the slabs

// ---- corners and the height map -----------------------------------------------------------------------------------------
float3 disp_P( const DispMesh* m, const uint c ) { return m->corners[c * 2].xyz; }
float3 disp_dir( const DispMesh* m, const uint c ) { return m->corners[c * 2 + 1].xyz; }
float2 disp_UV( const DispMesh* m, const uint c ) { return (float2)( m->corners[c * 2].w, m->corners[c * 2 + 1].w ); }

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
	const uint n = DISP_N;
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
	if (pb.x < pa.x || (pb.x == pa.x && (pb.y < pa.y || (pb.y == pa.y && pb.z < pa.z)))) { const uint t = ca; ca = cb, cb = t, k = DISP_N - k; }
	const float f = (float)k / (float)DISP_N;
	*p = disp_P( m, ca ) + (disp_P( m, cb ) - disp_P( m, ca )) * f;
	const float3 da = disp_dir( m, ca ), db = disp_dir( m, cb );
	*d = da + (db - da) * f;
	*uv = disp_UV( m, ca ) + (disp_UV( m, cb ) - disp_UV( m, ca )) * f;
}
void disp_frame( const DispMesh* m, const uint f, const uint i, const uint j, float3* p, float3* d, float2* uv ) // at barycentrics (i / n, j / n)
{
	const uint c = f * 3, n = DISP_N;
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
	const uint i = (id >> 1) >> DISP_TREE_L, j = (id >> 1) & (DISP_N - 1);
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
	const float w = 1 - h.y - h.z, invn = 1.0f / (float)DISP_N;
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
	// the frame vectors, in the face's frame (its first corner is 0): GPUFace floats 0..17
	const global float4* fr = DISP_FACE( m, f );
	const float4 g0 = fr[0], g1 = fr[1], g2 = fr[2], g3 = fr[3], g4 = fr[4];
	const float eps = g0.w;
	const float3 vEi = g0.xyz, vEj = g1.xyz, vDA = g2.xyz, vDi = g3.xyz, vDj = (float3)( g3.w, g4.x, g4.y );
	float fi[6], fj[6];
	disp_zero_lattice( sub, DISP_N, fi, fj );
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
// 2-byte ranges: the four children of node m (heap indices 4m + 1 .. 4m + 4). A range is an integer interval
// [Pl, Ph] on a 16-bit grid of the face's height range [hlo, hhi] (GPUFace floats 7 and 11); a face root's is
// [0, 65535]. From m's interval pr: the children's intervals [cl, ch] and heights [hl, hh], where grid point P is at
// height hlo + P (hhi - hlo) / 65535. As BVH_Displaced::Build encodes them (integers):
//   cl = Pl + (q_lo w >> 8), ch = Pl + ((q_hi + 1) w + 255 >> 8), w = Ph - Pl.
// Here the same integers in floats: every value below is a multiple of 1/256 under 65536, so fma, floor and ceil are
// exact on every device. The heights may differ from the CPU's by an ulp (the CPU takes hhi itself at 65535, and
// compilers contract differently), which the boxes' eps covers.
void disp_zero_ranges( const DispMesh* m, const uint f, const uint hm, const float2 pr, float4* hl, float4* hh, float4* cl, float4* ch )
{
	const uchar8 q = vload8( 0, m->ranges + ((size_t)f * (DISP_TREE_HEAP - 1) + 4 * hm) * 2 );
	const float w = (pr.y - pr.x) * (1.0f / 256.0f);
	*cl = floor( fma( convert_float4( q.even ), (float4)( w ), (float4)( pr.x ) ) );
	*ch = ceil( fma( convert_float4( q.odd ), (float4)( w ), (float4)( pr.x + w ) ) );
	const global float4* fr = DISP_FACE( m, f );
	const float flo = fr[1].w, s = (fr[2].w - flo) * (1.0f / 65535.0f);
	*hl = fma( *cl, (float4)( s ), (float4)( flo ) );
	*hh = fma( *ch, (float4)( s ), (float4)( flo ) );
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
// Four boxes' entry distances (SoA boxes b as disp_zero_boxes writes them), DISP_BIG where the ray misses a box, enters
// it at or after tmax, or the slot is empty
float4 disp_box4( const float4* b, const float3 O, const float3 rD, const int4 valid, const float tmax )
{
	const float4 x0 = (b[0] - O.x) * rD.x, x1 = (b[1] - O.x) * rD.x;
	const float4 y0 = (b[2] - O.y) * rD.y, y1 = (b[3] - O.y) * rD.y;
	const float4 z0 = (b[4] - O.z) * rD.z, z1 = (b[5] - O.z) * rD.z;
	const float4 tn = fmax( fmax( fmin( x0, x1 ), fmin( y0, y1 ) ), fmax( fmin( z0, z1 ), (float4)( 0 ) ) );
	const float4 tf = fmin( fmin( fmax( x0, x1 ), fmax( y0, y1 ) ), fmax( z0, z1 ) );
	return select( (float4)( DISP_BIG ), tn, valid && tn <= tf && tn < (float4)( tmax ) );
}
// The ray in face f's frame: R (O - origin), and the reciprocals of R D (GPUFace floats 24..35)
void disp_face_ray( const DispMesh* m, const uint f, const float3 O, const float3 D, float3* lO, float3* lrD )
{
	const global float4* fr = DISP_FACE( m, f );
	const float4 g6 = fr[6], g7 = fr[7], g8 = fr[8];
	const float3 R0 = (float3)( g6.w, g7.x, g7.y ), R1 = (float3)( g7.z, g7.w, g8.x ), R2 = g8.yzw, d = O - g6.xyz;
	*lO = (float3)( disp_dot( R0, d ), disp_dot( R1, d ), disp_dot( R2, d ) );
	*lrD = (float3)( disp_rcp( disp_dot( R0, D ) ), disp_rcp( disp_dot( R1, D ) ), disp_rcp( disp_dot( R2, D ) ) );
}
// Sorting networks for four children, nearest first: refs and distances, and for face nodes the range intervals too
#define DISP_SWAP_TR( a, b ) if (t##b < t##a) { const float t_ = t##a; t##a = t##b, t##b = t_; const disp_ref r_ = r##a; r##a = r##b, r##b = r_; }
#define DISP_SWAP_TRG( a, b ) if (t##b < t##a) { const float t_ = t##a; t##a = t##b, t##b = t_; const disp_ref r_ = r##a; r##a = r##b, r##b = r_; const disp_hst g_ = g##a; g##a = g##b, g##b = g_; }
#define DISP_SORT4( S ) S( 0, 1 ) S( 2, 3 ) S( 0, 2 ) S( 1, 3 ) S( 1, 2 )

// The base-node step: a stored node in, its four children out as stack refs (r0..r3) with their entry distances
// (t0..t3: DISP_BIG where the ray misses a child, enters it at or after tmax, or the slot is empty), nearest first.
// A vendor path may define DISP_BASE_NODE before including this file (ALBERT, albert-049); this is the default. Without
// one, disp_trace runs base and face nodes through one box test and sort (fewer registers).
#ifdef DISP_BASE_NODE
#define DISP_BASE_NODE_OWN 1
#else
#define DISP_BASE_NODE_OWN 0
#define DISP_BASE_NODE( m, lo, O, rD, tmax, r0, r1, r2, r3, t0, t1, t2, t3 ) { \
	const global float4* n4_ = (m)->nodes + (size_t)(lo) * 7; \
	float4 b_[6]; \
	b_[0] = n4_[0], b_[1] = n4_[1], b_[2] = n4_[2], b_[3] = n4_[3], b_[4] = n4_[4], b_[5] = n4_[5]; \
	const uint4 c_ = as_uint4( n4_[6] ); \
	r0 = DISP_BASE_REF( c_.x ), r1 = DISP_BASE_REF( c_.y ), r2 = DISP_BASE_REF( c_.z ), r3 = DISP_BASE_REF( c_.w ); \
	const float4 t4_ = disp_box4( b_, O, rD, c_ != (uint4)( 0 ), tmax ); \
	t0 = t4_.x, t1 = t4_.y, t2 = t4_.z, t3 = t4_.w; \
	DISP_SORT4( DISP_SWAP_TR ) }
#endif

// The stack: per entry a reference, its entry distance and, for a face node, its range interval [Pl, Ph] (decoded by
// its parent; 0 for base entries) as a disp_hst: two exact floats, or with DISP_PACK_RANGE one uint Pl | Ph << 16, kept
// so in the sort and in curH and decoded once per face node.
// A vendor path may define all four macros before including this file (g is a disp_hst).
#if DISP_PACK_RANGE
typedef uint disp_hst;
#define DISP_H0 0u
#define DISP_HROOT 0xffff0000u
#define DISP_HMAKE( pl, ph ) ((uint)(pl) | ((uint)(ph) << 16))
#define DISP_HUNPACK( u ) ((float2)( (float)((u) & 0xffffu), (float)((u) >> 16) ))
#define DISP_HFROM4( cl, ch, g0, g1, g2, g3 ) { const uint4 q_ = convert_uint4( cl ) | (convert_uint4( ch ) << 16); g0 = q_.x, g1 = q_.y, g2 = q_.z, g3 = q_.w; }
#else
typedef float2 disp_hst;
#define DISP_H0 ((float2)( 0 ))
#define DISP_HROOT ((float2)( 0, 65535 ))
#define DISP_HMAKE( pl, ph ) ((float2)( (float)(pl), (float)(ph) ))
#define DISP_HUNPACK( u ) (u)
#define DISP_HFROM4( cl, ch, g0, g1, g2, g3 ) { g0 = (float2)( cl.x, ch.x ), g1 = (float2)( cl.y, ch.y ), g2 = (float2)( cl.z, ch.z ), g3 = (float2)( cl.w, ch.w ); }
#endif
#if DISP_LOCAL_TOP
// entry k of a lane at lR[k * DISP_LOCAL_LANES] (lR already offset by the lane), k < DISP_LOCAL_TOP; then private
#define DISP_TRACE_PARAM , local disp_ref* lR, local float* lT, local disp_hst* lH
#define DISP_TRACE_ARG , lR, lT, lH
#define DISP_LOCAL_DECL local disp_ref lRm[DISP_LOCAL_TOP * DISP_LOCAL_LANES]; local float lTm[DISP_LOCAL_TOP * DISP_LOCAL_LANES]; \
	local disp_hst lHm[DISP_LOCAL_TOP * DISP_LOCAL_LANES]; const uint lane_ = get_local_id( 0 ); \
	local disp_ref* lR = lRm + lane_; local float* lT = lTm + lane_; local disp_hst* lH = lHm + lane_;
#define DISP_KERNEL_ATTR __attribute__(( reqd_work_group_size( DISP_LOCAL_LANES, 1, 1 ) ))
#define DISP_PRIVATE_N (DISP_TREE_STACK > DISP_LOCAL_TOP ? DISP_TREE_STACK - DISP_LOCAL_TOP : 1)
#else
#define DISP_TRACE_PARAM
#define DISP_TRACE_ARG
#define DISP_LOCAL_DECL
#define DISP_KERNEL_ATTR
#endif
#ifndef DISP_PUSH
#if DISP_LOCAL_TOP
#define DISP_STACK_DECL disp_ref stackR[DISP_PRIVATE_N]; float stackT[DISP_PRIVATE_N]; disp_hst stackH[DISP_PRIVATE_N]; uint sp = 0;
#define DISP_STACK_EMPTY (sp == 0)
#define DISP_PUSH( r, t, g ) { if (sp < DISP_LOCAL_TOP) lR[sp * DISP_LOCAL_LANES] = (r), lT[sp * DISP_LOCAL_LANES] = (t), lH[sp * DISP_LOCAL_LANES] = (g), sp++; \
	else if (sp < DISP_TREE_STACK) stackR[sp - DISP_LOCAL_TOP] = (r), stackT[sp - DISP_LOCAL_TOP] = (t), stackH[sp - DISP_LOCAL_TOP] = (g), sp++; }
#define DISP_POP( r, t, g ) { sp--; if (sp < DISP_LOCAL_TOP) r = lR[sp * DISP_LOCAL_LANES], t = lT[sp * DISP_LOCAL_LANES], g = lH[sp * DISP_LOCAL_LANES]; \
	else r = stackR[sp - DISP_LOCAL_TOP], t = stackT[sp - DISP_LOCAL_TOP], g = stackH[sp - DISP_LOCAL_TOP]; }
#else
#define DISP_STACK_DECL disp_ref stackR[DISP_TREE_STACK]; float stackT[DISP_TREE_STACK]; disp_hst stackH[DISP_TREE_STACK]; uint sp = 0;
#define DISP_STACK_EMPTY (sp == 0)
#define DISP_PUSH( r, t, g ) { if (sp < DISP_TREE_STACK) stackR[sp] = (r), stackT[sp] = (t), stackH[sp] = (g), sp++; }
#define DISP_POP( r, t, g ) { sp--; r = stackR[sp], t = stackT[sp], g = stackH[sp]; }
#endif
#endif

// A base leaf's faces as face roots on the stack (lo: the leaf's child reference, t: its entry distance). One face:
// the leaf's box is its root box; several: those whose root boxes the ray enters before the nearest hit so far.
// With DISP_ITEMS (ruben-054) a leaf holds items, and an item goes on the stack as its face's tree node of level k,
// with its range interval: the levels above k are the base tree's.
#if DISP_ITEMS
#define DISP_LEAF_FACES( lo, t ) { \
	const uint first_ = DISP_LEAF_FIRST( lo ), cnt_ = DISP_LEAF_COUNT( lo ); \
	for (uint p_ = first_; p_ < first_ + cnt_; p_++) \
	{ \
		const global float4* it_ = (const global float4*)m->faceList + 3 * (size_t)p_; \
		const float4 a_ = it_[0], b_ = it_[1]; /* (bmin, face), (bmax, heap index) */ \
		float tf_ = (t); \
		if (cnt_ > 1) \
		{ \
			tf_ = disp_box( (float4)( a_.xyz, 0 ), (float4)( b_.xyz, 0 ), O, rD, h.x ); \
			if (tf_ >= DISP_BIG) continue; \
		} \
		DISP_PUSH( DISP_REF( DISP_K_NODE, as_uint( a_.w ), as_uint( b_.w ) ), tf_, DISP_HMAKE( it_[2].x, it_[2].y ) ) /* level k < DISP_TREE_L: a node */ \
	} }
#else
#define DISP_LEAF_FACES( lo, t ) { \
	const uint first_ = DISP_LEAF_FIRST( lo ), cnt_ = DISP_LEAF_COUNT( lo ); \
	for (uint p_ = first_; p_ < first_ + cnt_; p_++) \
	{ \
		const uint f_ = m->faceList[p_]; \
		const global float4* fb_ = DISP_FACE( m, f_ ); \
		float tf_ = (t); \
		if (cnt_ > 1) \
		{ \
			const float4 b4_ = fb_[4], b5_ = fb_[5]; /* bmin, bmax: floats 18..23 */ \
			tf_ = disp_box( (float4)( b4_.z, b4_.w, b5_.x, 0 ), (float4)( b5_.yzw, 0 ), O, rD, h.x ); \
			if (tf_ >= DISP_BIG) continue; \
		} \
		DISP_PUSH( DISP_REF( DISP_K_NODE, f_, 0 ), tf_, DISP_HROOT ) /* level >= 1: the root is a node, interval [0, 65535] */ \
	} }
#endif

// Switches (tom-039, timed on the R9700 in board/articles/tom-039.md):
// - DISP_FOLD_LEAVES (default 1): a base node pushes the faces of its leaf children itself (DISP_LEAF_FACES), so a
//   base leaf is never a step of its own. Filled primary rays: head L7 1.11x, grid 1.03x, glove 1.01x.
// - DISP_POSTPONE=<percent> (default 0, off): micro-triangle tests are postponed (Ylitie et al. 2017's triangle
//   postponing): a ray keeps up to four of one face pending and goes on with nodes; the wave tests them once at least
//   <percent> of its active rays have some, and a ray tests them anyway when it has nothing else to do or the next is
//   another face's. DISP_WAVE selects the wave-wide count: 1 cl_khr_subgroups (build with -cl-std=CL2.0), 2 NVIDIA
//   inline PTX, 0 none (the percent rule is then off). The same tests run in another order, so hits change only at
//   ties. Slower on the R9700 (0.82-1.01x at 30-70%, 0.47-0.94x without the wave count); not timed on NVIDIA.
#ifndef DISP_FOLD_LEAVES
#define DISP_FOLD_LEAVES 1
#endif
#ifndef DISP_POSTPONE
#define DISP_POSTPONE 0
#endif
#ifndef DISP_WAVE
#define DISP_WAVE 0
#endif
#if DISP_POSTPONE && DISP_WAVE == 1
#pragma OPENCL EXTENSION cl_khr_subgroups : enable
#define DISP_WAVE_ANY( x ) (sub_group_any( (int)(x) ) != 0)
#define DISP_WAVE_COUNT( x ) sub_group_reduce_add( (uint)((x) ? 1 : 0) )
#elif DISP_POSTPONE && DISP_WAVE == 2
uint disp_activemask() { uint m; asm volatile ( "activemask.b32 %0;" : "=r"(m) ); return m; }
uint disp_ballot( const uint m, const bool p ) { uint b; asm volatile ( "{ .reg .pred q; setp.ne.u32 q, %1, 0; vote.sync.ballot.b32 %0, q, %2; }" : "=r"(b) : "r"((uint)p), "r"(m) ); return b; }
#define DISP_WAVE_ANY( x ) (disp_ballot( disp_activemask(), (x) ) != 0)
#define DISP_WAVE_COUNT( x ) popcount( disp_ballot( disp_activemask(), (x) ) )
#endif

// Nearest hit (anyHit false) or any hit closer than tmax. Returns (t, u, v, base triangle). Children whose boxes the
// ray enters before the nearest hit so far go on the stack farthest first; the nearest is visited next. A base leaf
// puts its faces' roots on the stack; a face's tree node computes its children's boxes; a micro-triangle is tested.
float4 disp_trace( const DispMesh* m, const float3 O, const float3 D, const float tmax, const bool anyHit DISP_TRACE_PARAM )
{
	float4 h = (float4)( tmax, 0, 0, 0 ); // the nearest micro hit so far: (t, micro u, micro v, micro id)
	uint hf = ~0u; // and its face
	const float3 rD = (float3)( disp_rcp( D.x ), disp_rcp( D.y ), disp_rcp( D.z ) );
	DISP_STACK_DECL
	disp_hst curH = DISP_H0; // the current tree node's range interval
	uint lf = ~0u; // the face whose frame lO, lrD hold
	float3 lO = (float3)( 0 ), lrD = (float3)( 0 );
	disp_ref cur = DISP_REF( DISP_K_BASE, 0, 0 ); // the root of the base tree
	float curT = 0;
	bool haveCur = true; // cur is a step to take
#if DISP_POSTPONE
	uint pendN = 0, pendF = 0, pend0 = 0, pend1 = 0, pend2 = 0, pend3 = 0; // pending micro-triangles (heap indices) of face pendF
#endif
	while (true)
	{
#if DISP_POSTPONE
		// micro-triangles go to the pending list while there is room and they belong to its face
		while (haveCur && DISP_KIND( cur ) == DISP_K_MICRO && pendN < 4 && (pendN == 0 || pendF == DISP_HI( cur )))
		{
			const uint hm = DISP_HEAP( DISP_LO( cur ) );
			pendF = DISP_HI( cur );
			pend3 = pendN == 3 ? hm : pend3, pend2 = pendN == 2 ? hm : pend2, pend1 = pendN == 1 ? hm : pend1, pend0 = pendN == 0 ? hm : pend0;
			pendN++;
			haveCur = false;
			while (!DISP_STACK_EMPTY) { disp_hst g; float t; disp_ref r; DISP_POP( r, t, g ); if (t < h.x) { cur = r, curH = g, curT = t, haveCur = true; break; } }
		}
		const bool live = haveCur || pendN != 0;
	#if DISP_WAVE
		if (!DISP_WAVE_ANY( live )) break; // the whole wave is done (wave operations need every ray in the loop)
		const uint nPend = DISP_WAVE_COUNT( pendN != 0 ), nLive = DISP_WAVE_COUNT( live );
		if (!live) continue;
		const bool flush = pendN != 0 && (!haveCur || DISP_KIND( cur ) == DISP_K_MICRO || nPend * 100 >= (uint)(DISP_POSTPONE) * nLive);
	#else
		if (!live) break;
		const bool flush = pendN != 0 && (!haveCur || DISP_KIND( cur ) == DISP_K_MICRO);
	#endif
		if (flush) // test the oldest pending micro-triangle
			{
			const uint s = m->subs[pend0], id = 2 * (((s >> 1) & 0x1fffu) * DISP_N + ((s >> 14) & 0x1fffu)) + (s & 1);
			pend0 = pend1, pend1 = pend2, pend2 = pend3, pendN--;
			float3 p0, p1, p2;
			disp_micro_triangle( m, pendF, id, &p0, &p1, &p2 );
			if (disp_test_tri( p0, p1, p2, id, O, D, &h ))
				{
				hf = pendF;
				if (anyHit) { pendN = 0, haveCur = false; }
			}
			continue;
		}
#endif
		const uint kind = DISP_KIND( cur ), lo = DISP_LO( cur ), hi = DISP_HI( cur );
		bool next = false; // a child became cur
		if (kind == DISP_K_LEAF) DISP_LEAF_FACES( lo, curT ) // a base leaf: its faces' roots
#if !DISP_POSTPONE
		else if (kind == DISP_K_MICRO) // a micro-triangle: heap index lo of face hi
		{
			const uint s = m->subs[DISP_HEAP( lo )], id = 2 * (((s >> 1) & 0x1fffu) * DISP_N + ((s >> 14) & 0x1fffu)) + (s & 1);
			float3 p0, p1, p2;
			disp_micro_triangle( m, hi, id, &p0, &p1, &p2 );
			if (disp_test_tri( p0, p1, p2, id, O, D, &h ))
			{
				hf = hi;
				if (anyHit) break;
			}
		}
#endif
#if DISP_BASE_NODE_OWN
		else if (kind == DISP_K_BASE) // a node of the base tree
		{
			disp_ref r0, r1, r2, r3;
			float t0, t1, t2, t3;
			DISP_BASE_NODE( m, lo, O, rD, h.x, r0, r1, r2, r3, t0, t1, t2, t3 )
			const disp_hst g0 = DISP_H0;
#if DISP_FOLD_LEAVES
			// leaf children push their faces' roots here, farthest first; the nearest child becomes cur if it is a node
#define DISP_FOLD( r, t ) if (t < DISP_BIG) { if (DISP_KIND( r ) == DISP_K_LEAF) DISP_LEAF_FACES( DISP_LO( r ), t ) else DISP_PUSH( r, t, g0 ) }
			DISP_FOLD( r3, t3 ) DISP_FOLD( r2, t2 ) DISP_FOLD( r1, t1 )
			if (t0 < DISP_BIG)
			{
				if (DISP_KIND( r0 ) == DISP_K_LEAF) DISP_LEAF_FACES( DISP_LO( r0 ), t0 )
				else cur = r0, curH = g0, curT = t0, next = true;
			}
#undef DISP_FOLD
#else
			if (t3 < DISP_BIG) DISP_PUSH( r3, t3, g0 )
			if (t2 < DISP_BIG) DISP_PUSH( r2, t2, g0 )
			if (t1 < DISP_BIG) DISP_PUSH( r1, t1, g0 )
			if (t0 < DISP_BIG) cur = r0, curH = g0, curT = t0, next = true;
#endif
		}
		else // a node of a face's tree: its four children's boxes, in the face's frame
		{
			const uint hm = DISP_HEAP( lo ), sub = m->subs[hm];
			float4 hl, hh, b[6];
			float4 cl, ch;
			disp_zero_ranges( m, hi, hm, DISP_HUNPACK( curH ), &hl, &hh, &cl, &ch );
			disp_hst g0, g1, g2, g3;
			DISP_HFROM4( cl, ch, g0, g1, g2, g3 )
			disp_zero_boxes( m, hi, sub, hl, hh, b );
			if (hi != lf) disp_face_ray( m, hi, O, D, &lO, &lrD ), lf = hi;
			const uint c0 = 4 * hm + 1, kind1 = c0 >= DISP_TREE_R ? DISP_K_MICRO : DISP_K_NODE;
			disp_ref r0 = DISP_REF( kind1, hi, c0 ), r1 = DISP_REF( kind1, hi, c0 + 1 ), r2 = DISP_REF( kind1, hi, c0 + 2 ), r3 = DISP_REF( kind1, hi, c0 + 3 );
			const float4 t4 = disp_box4( b, lO, lrD, (int4)( -1 ), h.x );
			float t0 = t4.x, t1 = t4.y, t2 = t4.z, t3 = t4.w;
			DISP_SORT4( DISP_SWAP_TRG )
			if (t3 < DISP_BIG) DISP_PUSH( r3, t3, g3 )
			if (t2 < DISP_BIG) DISP_PUSH( r2, t2, g2 )
			if (t1 < DISP_BIG) DISP_PUSH( r1, t1, g1 )
			if (t0 < DISP_BIG) cur = r0, curH = g0, curT = t0, next = true;
		}
#else
		else // a node of the base tree or of a face's tree: its four children's boxes (a face's in its frame)
		{
			float4 b[6];
			disp_ref r0, r1, r2, r3;
			disp_hst g0 = DISP_H0, g1 = g0, g2 = g0, g3 = g0;
			int4 valid = (int4)( -1 );
			float3 bO = O, brD = rD;
			if (kind == DISP_K_BASE)
			{
				const global float4* n4 = m->nodes + (size_t)lo * 7;
				b[0] = n4[0], b[1] = n4[1], b[2] = n4[2], b[3] = n4[3], b[4] = n4[4], b[5] = n4[5];
				const uint4 c = as_uint4( n4[6] );
				valid = c != (uint4)( 0 );
				r0 = DISP_BASE_REF( c.x ), r1 = DISP_BASE_REF( c.y ), r2 = DISP_BASE_REF( c.z ), r3 = DISP_BASE_REF( c.w );
			}
			else
			{
				const uint hm = DISP_HEAP( lo ), sub = m->subs[hm];
				float4 hl, hh;
				float4 cl, ch;
				disp_zero_ranges( m, hi, hm, DISP_HUNPACK( curH ), &hl, &hh, &cl, &ch );
				DISP_HFROM4( cl, ch, g0, g1, g2, g3 )
				disp_zero_boxes( m, hi, sub, hl, hh, b );
				if (hi != lf) disp_face_ray( m, hi, O, D, &lO, &lrD ), lf = hi;
				bO = lO, brD = lrD;
				const uint c0 = 4 * hm + 1, kind1 = c0 >= DISP_TREE_R ? DISP_K_MICRO : DISP_K_NODE;
				r0 = DISP_REF( kind1, hi, c0 ), r1 = DISP_REF( kind1, hi, c0 + 1 ), r2 = DISP_REF( kind1, hi, c0 + 2 ), r3 = DISP_REF( kind1, hi, c0 + 3 );
			}
			const float4 t4 = disp_box4( b, bO, brD, valid, h.x );
			float t0 = t4.x, t1 = t4.y, t2 = t4.z, t3 = t4.w;
			DISP_SORT4( DISP_SWAP_TRG )
#if DISP_FOLD_LEAVES
			if (kind == DISP_K_BASE) // leaf children push their faces' roots here, farthest first; a nearest node child becomes cur
			{
				for (int k = 3; k >= 0; k--)
				{
					const float t = k == 3 ? t3 : k == 2 ? t2 : k == 1 ? t1 : t0;
					const disp_ref r = k == 3 ? r3 : k == 2 ? r2 : k == 1 ? r1 : r0;
					if (t >= DISP_BIG) continue;
					if (DISP_KIND( r ) == DISP_K_LEAF) DISP_LEAF_FACES( DISP_LO( r ), t )
					else if (k > 0) DISP_PUSH( r, t, g0 )
					else cur = r, curH = g0, curT = t, next = true;
				}
			}
			else
#endif
			{
				if (t3 < DISP_BIG) DISP_PUSH( r3, t3, g3 )
				if (t2 < DISP_BIG) DISP_PUSH( r2, t2, g2 )
				if (t1 < DISP_BIG) DISP_PUSH( r1, t1, g1 )
			if (t0 < DISP_BIG) cur = r0, curH = g0, curT = t0, next = true;
		}
		}
#endif
		if (next) continue;
		// pop the nearest waiting entry that starts before the nearest hit so far
		haveCur = false;
		while (!DISP_STACK_EMPTY) { disp_hst g; float t; disp_ref r; DISP_POP( r, t, g ); if (t < h.x) { cur = r, curH = g, curT = t, haveCur = true; break; } }
#if !DISP_POSTPONE
		if (!haveCur) break;
#endif
	}
	float4 hit = (float4)( tmax, 0, 0, as_float( ~0u ) );
	if (hf != ~0u) disp_set_hit( m, hf, h, &hit );
	return hit;
}

// The unit normal of the micro-triangle at a hit, turned to face the ray (BVH_Displaced::GetNormal)
float3 disp_normal( const DispMesh* m, const float4 hit, const float3 D )
{
	const int n = (int)DISP_N;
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
DISP_KERNEL_ATTR void kernel batch_displaced( global const float4* nodes, global const uint* faceList, global const float4* corners, global const float4* faces,
	global const uint* subs, global const uchar* ranges, global const float* map, global const uint* meta, global const float4* rays, global float4* hits, const uint count )
{
	const uint i = get_global_id( 0 );
	if (i >= count) return;
	DISP_LOCAL_DECL
	const DispMesh m = disp_mesh( nodes, faceList, corners, faces, subs, ranges, map, meta );
	const float4 O4 = rays[2 * i], D4 = rays[2 * i + 1];
	hits[i] = disp_trace( &m, O4.xyz, D4.xyz, O4.w, false DISP_TRACE_ARG );
}
DISP_KERNEL_ATTR void kernel batch_displaced_any( global const float4* nodes, global const uint* faceList, global const float4* corners, global const float4* faces,
	global const uint* subs, global const uchar* ranges, global const float* map, global const uint* meta, global const float4* rays, global uint* occluded, const uint count )
{
	const uint i = get_global_id( 0 );
	if (i >= count) return;
	DISP_LOCAL_DECL
	const DispMesh m = disp_mesh( nodes, faceList, corners, faces, subs, ranges, map, meta );
	const float4 O4 = rays[2 * i], D4 = rays[2 * i + 1];
	occluded[i] = as_uint( disp_trace( &m, O4.xyz, D4.xyz, O4.w, true DISP_TRACE_ARG ).w ) != ~0u ? 1 : 0;
}

#pragma OPENCL FP_CONTRACT ON
