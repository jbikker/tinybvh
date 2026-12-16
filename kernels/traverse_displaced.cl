// BVH_Displaced traversal on the GPU (tinybvh::BVH_Displaced, after Build), in float: a 4-wide tree over the base
// triangles, and below each base triangle an implicit quadtree of square cells over its micro-grid whose boxes are
// computed during traversal (the zero tree, don-033). Nothing is stored per cell except a 4-byte height range. A tree
// leaf is a leaf square: its two micro-triangles (one on the diagonal), tested with the class's vertices and triangle
// test, so the hits are the CPU's
// (BVH_Displaced::Intersect / IsOccluded) up to float rounding: the GPU's floats are not the CPU's bit for bit.
//
// Build options: BVH_Displaced::GPUOptions() (-DDISP_TREE_L, -DDISP_TREE_STACK, -DDISP_FACES, -DDISP_BAKED). No float
// options are needed (-cl-fp32-correctly-rounded-divide-sqrt only gave the CPU's floats, tom-044).
// - DISP_TREE_L: Level(), the levels of the per-face trees.
// - DISP_TREE_STACK: the stack entries a ray may need (GPUStackSize()).
// - DISP_FACES: the base triangle count; it sizes the packed stack reference (DISP_PACK_REF below).
// - DISP_CURVED=<offset>u (displacementSettings.curvedBase): the curved base's 8 floats per face (GetCurve()) in the map
//   buffer at that offset, after the baked heights or the map; added to heights from the map (baked ones hold it).
// - DISP_BAKED=0u: the micro-vertex heights are read from the baked table (GetMicroHeights()), which then fills the map
//   buffer from offset 0 (albert-054: no map in front of it); without it they are filtered from the map.
// - DISP_BAKED16=<step>f, DISP_BAKED16_LO=<lo>f (displacementSettings.bake16, albert-054): the baked table holds 16-bit
//   codes (two per float slot), h = lo + code x step (step a power of two: exact, the CPU's float).
// - DISP_ITEMS=k (displacementSettings.gpuItemLevel = k > 0): the base tree is over each face's tree nodes of level k
//   (items) instead of whole faces: nodes is then GetGPUItemNodes() and faceList is GetGPUItems() (below).
//
// Buffers, from BVH_Displaced's read-only accessors:
// - nodes: GetGPUNodes(), 7 float4 (112 bytes) per BVH_Displaced::Node: xmin[4], xmax[4], ymin[4], ymax[4], zmin[4],
//   zmax[4], child[4] (0: empty; bit 31: a leaf, count - 1 in bits 27..30, the first entry of faceList in bits 0..26;
//   else a node). Node 0 is the root.
// - faceList: GetGPUFaceList(), base triangle indices; with DISP_ITEMS GetGPUItems(), 3 float4 per item: (bmin, face),
//   (bmax, cell), (Pl, Ph, 0, 0): the cell's world box (the kernel reads the first two; its range is in ranges).
// - corners: GetGPUCorners(), 2 float4 per corner c = 3 f + k: (P, u), (D, v), D the displacement direction.
// - faces: GetGPUFaces(), one BVH_Displaced::GPUFace (9 float4) per base triangle: (DA, epsU), (DEi, epsV), (DEj, epsW),
//   (hlo, hhi, 0, 0), (bmin, 0), (bmax, 0), origin and G (floats 24..35, G row-major). The root box (bmin, bmax) is in
//   world space, the rest in the face's sheared frame. A face-node visit reads float4 0..3, face entry float4 6..8.
// - ranges: GetGPURanges(), per face and cell of level >= 1 its absolute range interval (Pl, Ph) as two ushorts
//   (tom-045), grouped by parent: a cell's 4 children's ranges in one 16-byte group (don-034, disp_zero_ranges).
// - map: GetGPUHeights(): with DISP_BAKED the baked heights (GetMicroHeights(), triCount x MicroHeightsPerFace() floats),
//   else the map (GetHeightMap(), MapFloats() = MapWidth() x MapHeight() texels); then the curved base if on.
// - meta: GetGPUMeta(), 8 uints: [0] MapWidth(), [1] MapHeight(), [4] and [5] as_uint of heightScale and heightOffset
//   (the rest is not read here; n is 1 << DISP_TREE_L).
// Hit: (t, u, v, base triangle as uint), u and v on the base triangle (as BVH_Displaced::Intersect); a miss leaves t
// at tmax and the triangle at ~0. disp_normal gives the micro-triangle's normal at a hit (BVH_Displaced::GetNormal).
//
// The math (the surface, the per-face tree, the boxes and the face frames) is BVH_Displaced's GPU data comment in
// tiny_bvh_experimental.h; the CPU walk (BVH_Displaced::Intersect) computes the same boxes two levels at a time. Here:
// - A face cell computes its (up to) four children's boxes in the face's frame from a 3 x 3 lattice (disp_zero_boxes);
//   the ray is taken into the frame once per face (disp_face_ray). The base tree, root boxes and micro-triangle test stay
//   in world space.
// - The box arithmetic uses fused multiply-add: a box only has to hold its micro-vertices, and eps covers far more than
//   the few-ulp difference between the box arithmetic and the micro-vertices.
// - Kept on purpose (not for CPU matching): a vertex on a shared edge is computed from the edge's smaller corner, so
//   neighbouring faces agree on it bit for bit; disp_rcp's guard; the box eps and the outward ranges.
// - The micro-triangle test is fused too (the lead's call, tom-044): rays aimed exactly at micro-vertices and edges go
//   through 1.6-1.8x as often as on the CPU (whose test is not watertight either); DISP_TRI_UNFUSED=1 brings the rate
//   back to the CPU's.
// The height map's sides are powers of two (BVH_Displaced::Build refuses others), so texel addressing wraps with masks.

// Research switches (tom-044): DISP_CONTRACT (default 1; 0: FP_CONTRACT OFF in the whole file), DISP_VEC_BUILTIN
// (default 1; 0: dot, cross, normalize in TinyBVH's order), DISP_TRI_UNFUSED (default 0; 1: the micro-triangle test
// unfused in TinyBVH's order). DISP_CONTRACT=0 DISP_VEC_BUILTIN=0 with -cl-fp32-correctly-rounded-divide-sqrt is the
// old bit-exact build.
#ifndef DISP_CONTRACT
#define DISP_CONTRACT 1
#endif
#ifndef DISP_VEC_BUILTIN
#define DISP_VEC_BUILTIN 1
#endif
#ifndef DISP_TRI_UNFUSED
#define DISP_TRI_UNFUSED 0
#endif
#if !DISP_CONTRACT
#pragma OPENCL FP_CONTRACT OFF
#endif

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
// Cells (don-033): the non-empty cells before level l (l >= 1); range entries per face (GPURangesPerFace(), don-034:
// 4 per cell of levels 0 .. DISP_TREE_L - 1)
#define DISP_QOFF( l ) (((((uint)1 << (2 * (l))) - 4) / 3 + ((uint)1 << (l)) - 2) / 2)
#define DISP_TREE_E (4 * (DISP_QOFF( DISP_TREE_L ) + 1))
// The stack entry (tom-041, tom-045): a reference and its entry distance; node ranges are absolute (ranges), so no
// interval rides along.
// - DISP_PACK_REF (default 1): the reference as a packed uint, an 8-byte entry; a mesh that does not fit, or a build
//   without DISP_FACES, keeps a ulong (12 bytes). tom-041 (16-byte entries then): faster in all 40 timed cells.
// - DISP_LOCAL_TOP=<entries> (default 0, off): the bottom entries of each lane's stack in local memory, the rest in
//   private (scratch on AMD); the kernels then need work-groups of DISP_LOCAL_LANES (default 64). tom-041, with
//   20-byte entries: 16 entries 0.42-0.91x except glove zoom 1 tiles (1.10x).
// tom-041's DISP_STACK12 and DISP_PACK_RANGE packed the interval, which tom-045 removed.
#ifndef DISP_PACK_REF
#define DISP_PACK_REF 1
#endif
#ifndef DISP_LOCAL_TOP
#define DISP_LOCAL_TOP 0
#endif
#ifndef DISP_LOCAL_LANES
#define DISP_LOCAL_LANES 64
#endif
// A reference (cur, the stack): a kind; a base node or a base leaf (Node's child reference); or a face and a cell, as
// the code 1 << 2l | a << l | b (below 2^(2 DISP_TREE_L + 1)). A face cell (DISP_K_NODE) or a leaf square (DISP_K_MICRO).
#define DISP_K_BASE 0u
#define DISP_K_LEAF 1u
#define DISP_K_NODE 2u
#define DISP_K_MICRO 3u
#if DISP_PACK_REF && defined DISP_FACES && DISP_FACES <= (1 << (29 - 2 * DISP_TREE_L)) && (DISP_FACES << (2 * DISP_ITEMS)) <= (1 << 26)
// (with DISP_ITEMS a base leaf's first entry indexes the items, fewer than DISP_FACES 4^DISP_ITEMS of them)
// uint: kind in bits 30..31; a base node's index, or a base leaf's first face in bits 0..25 and count - 1 in bits
// 26..29; or a face in bits DISP_HB..29 and a cell code (below 2^DISP_HB) in bits 0..DISP_HB - 1. DISP_LO is bits
// 0..29; a face kind's cell code is DISP_HEAP( DISP_LO( r ) ), masked only where the kind is known.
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
// 32..61 and a cell code in bits 0..31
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
	global const ushort* ranges;
	global const float* map;
	global const uint* meta;
	uint mapW, mapH;
	float scale, offset;
} DispMesh;

DispMesh disp_mesh( global const float4* nodes, global const uint* faceList, global const float4* corners, global const float4* faces,
	global const ushort* ranges, global const float* map, global const uint* meta )
{
	DispMesh m;
	m.nodes = nodes, m.faceList = faceList, m.corners = corners, m.faces = faces, m.ranges = ranges, m.map = map, m.meta = meta;
	m.mapW = meta[0], m.mapH = meta[1], m.scale = as_float( meta[4] ), m.offset = as_float( meta[5] );
	return m;
}

// ---- vector math: the built-ins (a zero vector normalizes to itself) ------------------------------------------------
#if DISP_VEC_BUILTIN
float3 disp_cross( const float3 a, const float3 b ) { return cross( a, b ); }
float disp_dot( const float3 a, const float3 b ) { return dot( a, b ); }
float3 disp_normalize( const float3 a ) { const float l2 = dot( a, a ); return l2 == 0 ? a : a * rsqrt( l2 ); }
#else // TinyBVH's operation order
float3 disp_cross( const float3 a, const float3 b ) { return (float3)( a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x ); }
float disp_dot( const float3 a, const float3 b ) { return a.x * b.x + a.y * b.y + a.z * b.z; }
float3 disp_normalize( const float3 a ) { const float l = sqrt( disp_dot( a, a ) ); return a * (l == 0 ? 0 : 1.0f / l); }
#endif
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
// (n + 1)(n + 2) / 2 heights, row i from i (2 n + 3 - i) / 2; the CPU's floats for them).
float disp_vh( const DispMesh* m, const uint f, const uint i, const uint j, const float2 uv )
{
#ifdef DISP_BAKED
	const uint n = DISP_N;
	const size_t k = (size_t)f * ((n + 1) * (n + 2) / 2) + i * (2 * n + 3 - i) / 2 + j;
#ifdef DISP_BAKED16
	return DISP_BAKED16_LO + (float)((global const ushort*)m->map)[2 * (size_t)(DISP_BAKED) + k] * DISP_BAKED16;
#else
	return m->map[(size_t)(DISP_BAKED) + k];
#endif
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
#ifdef DISP_CURVED
// The curved base's height h_s at micro-vertex (i, j) of face f, as BVH_Displaced::CurveHeight: 0 at a corner, on a base
// edge the edge cubic walked from the edge's smaller corner (so neighbours agree), inside the face's cubic
float disp_curve( const DispMesh* m, const uint f, const uint i, const uint j )
{
	const uint n = DISP_N, c = f * 3;
	const global float* G = m->map + (size_t)(DISP_CURVED) + 8 * (size_t)f;
	if ((i == 0 && j == 0) || i == n || j == n) return 0;
	if (j == 0 || i == 0 || i + j == n)
	{
		uint a = j == 0 || i == 0 ? 0 : 1, b = j == 0 ? 1 : 2, k = j == 0 ? i : j;
		const float3 pa = disp_P( m, c + a ), pb = disp_P( m, c + b );
		if (pb.x < pa.x || (pb.x == pa.x && (pb.y < pa.y || (pb.y == pa.y && pb.z < pa.z)))) { const uint t = a; a = b, b = t, k = n - k; }
		const uint e = b == (a + 1) % 3 ? a : b; // face edge a, else face edge b; its slopes are stored in canonical order
		const float s = (float)k / (float)n, r = 1 - s;
		return G[2 * e] * s * r * r - G[2 * e + 1] * s * s * r;
	}
	const uint o = (uint)G[7]; // bit e: edge e is stored reversed; the face's own directions: (-g1, -g0)
	const float F0 = o & 1 ? -G[1] : G[0], F1 = o & 1 ? -G[0] : G[1], F2 = o & 2 ? -G[3] : G[2], F3 = o & 2 ? -G[2] : G[3];
	const float F4 = o & 4 ? -G[5] : G[4], F5 = o & 4 ? -G[4] : G[5];
	const float inv = 1.0f / (float)n, b1 = (float)i * inv, b2 = (float)j * inv, b0 = (float)(n - i - j) * inv;
	return b0 * b0 * b1 * F0 - b0 * b1 * b1 * F1 + b1 * b1 * b2 * F2 - b1 * b2 * b2 * F3 + b2 * b2 * b0 * F4 - b2 * b0 * b0 * F5 + 6 * b0 * b1 * b2 * G[6];
}
#endif
float3 disp_micro_vertex( const DispMesh* m, const uint f, const uint i, const uint j ) // position + height * direction
{
	float3 p, d;
	float2 uv;
	disp_frame( m, f, i, j, &p, &d, &uv );
#if defined DISP_CURVED && !defined DISP_BAKED
	return p + (disp_vh( m, f, i, j, uv ) + disp_curve( m, f, i, j )) * d;
#else
	return p + disp_vh( m, f, i, j, uv ) * d;
#endif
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
// With DISP_TRI_UNFUSED its products and sums are not fused (see the top of the file: rays aimed at edges).
#if DISP_TRI_UNFUSED
#pragma OPENCL FP_CONTRACT OFF
float3 disp_tri_cross( const float3 a, const float3 b ) { return (float3)( a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x ); }
float disp_tri_dot( const float3 a, const float3 b ) { return a.x * b.x + a.y * b.y + a.z * b.z; }
#else
#define disp_tri_cross disp_cross
#define disp_tri_dot disp_dot
#endif
bool disp_test_tri( const float3 p0, const float3 p1, const float3 p2, const uint id, const float3 O, const float3 D, float4* hit )
{
	const float3 e1 = p1 - p0, e2 = p2 - p0, h = disp_tri_cross( D, e2 );
	const float a = disp_tri_dot( e1, h );
	if (a == 0) return false;
	const float3 s = O - p0;
	const float xs = disp_tri_dot( s, h );
	const float3 q = disp_tri_cross( s, e1 );
	const float ys = disp_tri_dot( D, q );
	const float k = 1 / a;
	const float u = k * xs;
	const float v = k * ys;
	if (!(u >= 0 && v >= 0 && u + v <= 1)) return false;
	const float t = k * disp_tri_dot( e2, q );
	if (!(t >= 0 && t < hit->x)) return false;
	*hit = (float4)( t, u, v, as_float( id ) );
	return true;
}
#if DISP_TRI_UNFUSED && DISP_CONTRACT
#pragma OPENCL FP_CONTRACT ON
#endif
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
// A cell code's level: its highest bit is 2l
uint disp_cell_level( const uint code ) { return (31 - clz( code )) >> 1; }
// The range entry of cell (l, a, b), l >= 1 (BVH_Displaced::QIndex)
uint disp_qindex( const uint l, const uint a, const uint b ) { const uint m = (uint)1 << l; return DISP_QOFF( l ) + a * (2 * m + 1 - a) / 2 + b; }
// The children of cell (l, a, b) are c = 2x + y: (l + 1, 2a + x, 2b + y). Their boxes (b[0] xmin of children 0..3,
// b[1] xmax, b[2] ymin, ..., b[5] zmax) from the 3 x 3 lattice points (2a s + x s, 2b s + y s), s = the children's side,
// in the face's sheared frame: point (i, j) at height h is (i, j, 0) + h (DA + i DEi + j DEj); a child's box is over its
// four corners at its range [hl, hh], minus and plus eps per axis (GPUFace float4 0..2)
void disp_zero_boxes( const DispMesh* m, const uint f, const uint l, const uint a, const uint b, const float4 hl, const float4 hh, float4* bx )
{
	const global float4* fr = DISP_FACE( m, f );
	const float4 g0 = fr[0], g1 = fr[1], g2 = fr[2];
	const uint s = DISP_N >> (l + 1);
	const float fs = (float)s, i0 = (float)(2 * a * s), j0 = (float)(2 * b * s);
	const float fi[3] = { i0, i0 + fs, i0 + 2 * fs }, fj[3] = { j0, j0 + fs, j0 + 2 * fs };
#pragma unroll
	for (int ax = 0; ax < 3; ax++)
	{
		const float DA = DISP_ZC( g0, ax ), DEi = DISP_ZC( g1, ax ), DEj = DISP_ZC( g2, ax ), eps = ax == 0 ? g0.w : (ax == 1 ? g1.w : g2.w);
		float Dv[3][3];
#pragma unroll
		for (int x = 0; x < 3; x++)
#pragma unroll
			for (int y = 0; y < 3; y++) Dv[x][y] = fma( fj[y], DEj, fma( fi[x], DEi, DA ) );
#define DISP_ZP( x, y ) (ax == 0 ? fi[x] : (ax == 1 ? fj[y] : 0.0f))
#define DISP_ZBOX( c, cx, cy, LO, HI ) { \
			const float l_ = DISP_ZC4( hl, c ), u_ = DISP_ZC4( hh, c ); \
			const float a0 = fma( l_, Dv[cx][cy], DISP_ZP( cx, cy ) ), a1 = fma( l_, Dv[cx + 1][cy], DISP_ZP( cx + 1, cy ) ); \
			const float a2 = fma( l_, Dv[cx][cy + 1], DISP_ZP( cx, cy + 1 ) ), a3 = fma( l_, Dv[cx + 1][cy + 1], DISP_ZP( cx + 1, cy + 1 ) ); \
			const float a4 = fma( u_, Dv[cx][cy], DISP_ZP( cx, cy ) ), a5 = fma( u_, Dv[cx + 1][cy], DISP_ZP( cx + 1, cy ) ); \
			const float a6 = fma( u_, Dv[cx][cy + 1], DISP_ZP( cx, cy + 1 ) ), a7 = fma( u_, Dv[cx + 1][cy + 1], DISP_ZP( cx + 1, cy + 1 ) ); \
			LO = fmin( fmin( fmin( a0, a1 ), fmin( a2, a3 ) ), fmin( fmin( a4, a5 ), fmin( a6, a7 ) ) ) - eps; \
			HI = fmax( fmax( fmax( a0, a1 ), fmax( a2, a3 ) ), fmax( fmax( a4, a5 ), fmax( a6, a7 ) ) ) + eps; }
		float4 lo, hi;
		DISP_ZBOX( 0, 0, 0, lo.x, hi.x ) DISP_ZBOX( 1, 0, 1, lo.y, hi.y ) DISP_ZBOX( 2, 1, 0, lo.z, hi.z ) DISP_ZBOX( 3, 1, 1, lo.w, hi.w )
#undef DISP_ZBOX
#undef DISP_ZP
		bx[2 * ax] = lo, bx[2 * ax + 1] = hi;
	}
}
// The children of cell (l, a, b): their heights [hl, hh] from their absolute range intervals [Pl, Ph] (GetGPURanges),
// stored together (don-034): one aligned 16-byte load at the cell's group (0 for the root, its QIndex + 1 otherwise);
// integer positions on a 16-bit grid of the face's height range [hlo, hhi] (GPUFace float4 3), position P at height
// hlo + P (hhi - hlo) / 65535. The heights may differ from the CPU's by an ulp (the CPU takes hhi itself at 65535, and
// compilers contract differently), which the boxes' eps covers. A diagonal cell's (1, 1) child is empty (its slot is 0, 0).
void disp_zero_ranges( const DispMesh* m, const uint f, const uint l, const uint a, const uint b, float4* hl, float4* hh )
{
	const size_t g = (size_t)f * (DISP_TREE_E / 4) + (l ? disp_qindex( l, a, b ) + 1 : 0);
	const float8 q = convert_float8( vload8( g, m->ranges ) );
	const float2 fh = DISP_FACE( m, f )[3].xy;
	const float flo = fh.x, s = (fh.y - flo) * (1.0f / 65535.0f);
	*hl = fma( q.even, (float4)( s ), (float4)( flo ) );
	*hh = fma( q.odd, (float4)( s ), (float4)( flo ) );
}
// A face cell step: the children's boxes, refs and validity (a diagonal cell's (1, 1) child is empty)
#define DISP_FACE_CELL( hi_, lo_, b_, r0, r1, r2, r3, valid ) { \
	const uint code_ = DISP_HEAP( lo_ ), l_ = disp_cell_level( code_ ), mk_ = ((uint)1 << l_) - 1, ca_ = (code_ >> l_) & mk_, cb_ = code_ & mk_; \
	float4 hl_, hh_; \
	disp_zero_ranges( m, hi_, l_, ca_, cb_, &hl_, &hh_ ); \
	disp_zero_boxes( m, hi_, l_, ca_, cb_, hl_, hh_, b_ ); \
	const uint l1_ = l_ + 1, kind1_ = l1_ == DISP_TREE_L ? DISP_K_MICRO : DISP_K_NODE; \
	const uint c00_ = ((uint)1 << (2 * l1_)) | ((2 * ca_) << l1_) | (2 * cb_); \
	r0 = DISP_REF( kind1_, hi_, c00_ ), r1 = DISP_REF( kind1_, hi_, c00_ + 1 ); \
	r2 = DISP_REF( kind1_, hi_, c00_ + ((uint)1 << l1_) ), r3 = DISP_REF( kind1_, hi_, c00_ + ((uint)1 << l1_) + 1 ); \
	valid = (int4)( -1, -1, -1, ca_ + cb_ == mk_ ? 0 : -1 ); }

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
// Sorting network for four children, nearest first: refs and distances
#define DISP_SWAP_TR( a, b ) if (t##b < t##a) { const float t_ = t##a; t##a = t##b, t##b = t_; const disp_ref r_ = r##a; r##a = r##b, r##b = r_; }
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

// The stack: per entry a reference and its entry distance.
// A vendor path may define DISP_STACK_DECL, DISP_STACK_EMPTY, DISP_PUSH and DISP_POP before including this file.
#if DISP_LOCAL_TOP
// entry k of a lane at lR[k * DISP_LOCAL_LANES] (lR already offset by the lane), k < DISP_LOCAL_TOP; then private
#define DISP_TRACE_PARAM , local disp_ref* lR, local float* lT
#define DISP_TRACE_ARG , lR, lT
#define DISP_LOCAL_DECL local disp_ref lRm[DISP_LOCAL_TOP * DISP_LOCAL_LANES]; local float lTm[DISP_LOCAL_TOP * DISP_LOCAL_LANES]; \
	const uint lane_ = get_local_id( 0 ); local disp_ref* lR = lRm + lane_; local float* lT = lTm + lane_;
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
#define DISP_STACK_DECL disp_ref stackR[DISP_PRIVATE_N]; float stackT[DISP_PRIVATE_N]; uint sp = 0;
#define DISP_STACK_EMPTY (sp == 0)
#define DISP_PUSH( r, t ) { if (sp < DISP_LOCAL_TOP) lR[sp * DISP_LOCAL_LANES] = (r), lT[sp * DISP_LOCAL_LANES] = (t), sp++; \
	else if (sp < DISP_TREE_STACK) stackR[sp - DISP_LOCAL_TOP] = (r), stackT[sp - DISP_LOCAL_TOP] = (t), sp++; }
#define DISP_POP( r, t ) { sp--; if (sp < DISP_LOCAL_TOP) r = lR[sp * DISP_LOCAL_LANES], t = lT[sp * DISP_LOCAL_LANES]; \
	else r = stackR[sp - DISP_LOCAL_TOP], t = stackT[sp - DISP_LOCAL_TOP]; }
#else
#define DISP_STACK_DECL disp_ref stackR[DISP_TREE_STACK]; float stackT[DISP_TREE_STACK]; uint sp = 0;
#define DISP_STACK_EMPTY (sp == 0)
#define DISP_PUSH( r, t ) { if (sp < DISP_TREE_STACK) stackR[sp] = (r), stackT[sp] = (t), sp++; }
#define DISP_POP( r, t ) { sp--; r = stackR[sp], t = stackT[sp]; }
#endif
#endif

// A base leaf's faces as face roots on the stack (lo: the leaf's child reference, t: its entry distance). One face:
// the leaf's box is its root box; several: those whose root boxes the ray enters before the nearest hit so far.
// With DISP_ITEMS (ruben-054) a leaf holds items, and an item goes on the stack as its face's tree node of level k:
// the levels above k are the base tree's.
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
		DISP_PUSH( DISP_REF( DISP_K_NODE, as_uint( a_.w ), as_uint( b_.w ) ), tf_ ) /* level k < DISP_TREE_L: a node */ \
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
			tf_ = disp_box( fb_[4], fb_[5], O, rD, h.x ); /* bmin, bmax: float4 4 and 5 */ \
			if (tf_ >= DISP_BIG) continue; \
		} \
		DISP_PUSH( DISP_REF( DISP_K_NODE, f_, 1 ), tf_ ) /* the root cell (code 1); level >= 1: a node */ \
	} }
#endif

// Switches (tom-039, timed on the R9700 in board/articles/tom-039.md):
// - DISP_FOLD_LEAVES (default 1): a base node pushes the faces of its leaf children itself (DISP_LEAF_FACES), so a
//   base leaf is never a step of its own. Filled primary rays: head L7 1.11x, grid 1.03x, glove 1.01x.
// - DISP_POSTPONE (K1, postponed micro-triangle tests) is gone (tom-042, the lead's call): slower on the R9700
//   (0.82-1.01x) and on the RTX 5080 (0.70-0.91x); board/articles/tom-039.md and tom-042.md.
#ifndef DISP_FOLD_LEAVES
#define DISP_FOLD_LEAVES 1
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
	uint lf = ~0u; // the face whose frame lO, lrD hold
	float3 lO = (float3)( 0 ), lrD = (float3)( 0 );
	disp_ref cur = DISP_REF( DISP_K_BASE, 0, 0 ); // the root of the base tree
	float curT = 0;
	bool haveCur = true; // cur is a step to take
	while (true)
	{
		const uint kind = DISP_KIND( cur ), lo = DISP_LO( cur ), hi = DISP_HI( cur );
		bool next = false; // a child became cur
		if (kind == DISP_K_LEAF) DISP_LEAF_FACES( lo, curT ) // a base leaf: its faces' roots
		else if (kind == DISP_K_MICRO) // a leaf square (i, j) of face hi: its lower micro-triangle, then the upper one off the diagonal
		{
			const uint code = DISP_HEAP( lo ), i = (code >> DISP_TREE_L) & (DISP_N - 1), j = code & (DISP_N - 1), id = 2 * (i * DISP_N + j);
			const float3 p00 = disp_micro_vertex( m, hi, i, j ), p10 = disp_micro_vertex( m, hi, i + 1, j ), p01 = disp_micro_vertex( m, hi, i, j + 1 );
			if (disp_test_tri( p00, p10, p01, id, O, D, &h ))
			{
				hf = hi;
				if (anyHit) break;
			}
			if (i + j + 2 <= DISP_N && disp_test_tri( p10, disp_micro_vertex( m, hi, i + 1, j + 1 ), p01, id + 1, O, D, &h ))
			{
				hf = hi;
				if (anyHit) break;
			}
		}
#if DISP_BASE_NODE_OWN
		else if (kind == DISP_K_BASE) // a node of the base tree
		{
			disp_ref r0, r1, r2, r3;
			float t0, t1, t2, t3;
			DISP_BASE_NODE( m, lo, O, rD, h.x, r0, r1, r2, r3, t0, t1, t2, t3 )
#if DISP_FOLD_LEAVES
			// leaf children push their faces' roots here, farthest first; the nearest child becomes cur if it is a node
#define DISP_FOLD( r, t ) if (t < DISP_BIG) { if (DISP_KIND( r ) == DISP_K_LEAF) DISP_LEAF_FACES( DISP_LO( r ), t ) else DISP_PUSH( r, t ) }
			DISP_FOLD( r3, t3 ) DISP_FOLD( r2, t2 ) DISP_FOLD( r1, t1 )
			if (t0 < DISP_BIG)
			{
				if (DISP_KIND( r0 ) == DISP_K_LEAF) DISP_LEAF_FACES( DISP_LO( r0 ), t0 )
				else cur = r0, curT = t0, next = true;
			}
#undef DISP_FOLD
#else
			if (t3 < DISP_BIG) DISP_PUSH( r3, t3 )
			if (t2 < DISP_BIG) DISP_PUSH( r2, t2 )
			if (t1 < DISP_BIG) DISP_PUSH( r1, t1 )
			if (t0 < DISP_BIG) cur = r0, curT = t0, next = true;
#endif
		}
		else // a cell of a face's tree: its children's boxes, in the face's frame
		{
			float4 b[6];
			disp_ref r0, r1, r2, r3;
			int4 valid;
			DISP_FACE_CELL( hi, lo, b, r0, r1, r2, r3, valid )
			if (hi != lf) disp_face_ray( m, hi, O, D, &lO, &lrD ), lf = hi;
			const float4 t4 = disp_box4( b, lO, lrD, valid, h.x );
			float t0 = t4.x, t1 = t4.y, t2 = t4.z, t3 = t4.w;
			DISP_SORT4( DISP_SWAP_TR )
			if (t3 < DISP_BIG) DISP_PUSH( r3, t3 )
			if (t2 < DISP_BIG) DISP_PUSH( r2, t2 )
			if (t1 < DISP_BIG) DISP_PUSH( r1, t1 )
			if (t0 < DISP_BIG) cur = r0, curT = t0, next = true;
		}
#else
		else // a node of the base tree or a cell of a face's tree: its children's boxes (a face's in its frame)
		{
			float4 b[6];
			disp_ref r0, r1, r2, r3;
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
				DISP_FACE_CELL( hi, lo, b, r0, r1, r2, r3, valid )
				if (hi != lf) disp_face_ray( m, hi, O, D, &lO, &lrD ), lf = hi;
				bO = lO, brD = lrD;
			}
			const float4 t4 = disp_box4( b, bO, brD, valid, h.x );
			float t0 = t4.x, t1 = t4.y, t2 = t4.z, t3 = t4.w;
			DISP_SORT4( DISP_SWAP_TR )
#if DISP_FOLD_LEAVES
			if (kind == DISP_K_BASE) // leaf children push their faces' roots here, farthest first; a nearest node child becomes cur
			{
				for (int k = 3; k >= 0; k--)
				{
					const float t = k == 3 ? t3 : k == 2 ? t2 : k == 1 ? t1 : t0;
					const disp_ref r = k == 3 ? r3 : k == 2 ? r2 : k == 1 ? r1 : r0;
					if (t >= DISP_BIG) continue;
					if (DISP_KIND( r ) == DISP_K_LEAF) DISP_LEAF_FACES( DISP_LO( r ), t )
					else if (k > 0) DISP_PUSH( r, t )
					else cur = r, curT = t, next = true;
				}
			}
			else
#endif
			{
				if (t3 < DISP_BIG) DISP_PUSH( r3, t3 )
				if (t2 < DISP_BIG) DISP_PUSH( r2, t2 )
				if (t1 < DISP_BIG) DISP_PUSH( r1, t1 )
				if (t0 < DISP_BIG) cur = r0, curT = t0, next = true;
			}
		}
#endif
		if (next) continue;
		// pop the nearest waiting entry that starts before the nearest hit so far
		haveCur = false;
		while (!DISP_STACK_EMPTY) { float t; disp_ref r; DISP_POP( r, t ); if (t < h.x) { cur = r, curT = t, haveCur = true; break; } }
		if (!haveCur) break;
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
	global const ushort* ranges, global const float* map, global const uint* meta, global const float4* rays, global float4* hits, const uint count )
{
	const uint i = get_global_id( 0 );
	if (i >= count) return;
	DISP_LOCAL_DECL
	const DispMesh m = disp_mesh( nodes, faceList, corners, faces, ranges, map, meta );
	const float4 O4 = rays[2 * i], D4 = rays[2 * i + 1];
	hits[i] = disp_trace( &m, O4.xyz, D4.xyz, O4.w, false DISP_TRACE_ARG );
}
DISP_KERNEL_ATTR void kernel batch_displaced_any( global const float4* nodes, global const uint* faceList, global const float4* corners, global const float4* faces,
	global const ushort* ranges, global const float* map, global const uint* meta, global const float4* rays, global uint* occluded, const uint count )
{
	const uint i = get_global_id( 0 );
	if (i >= count) return;
	DISP_LOCAL_DECL
	const DispMesh m = disp_mesh( nodes, faceList, corners, faces, ranges, map, meta );
	const float4 O4 = rays[2 * i], D4 = rays[2 * i + 1];
	occluded[i] = as_uint( disp_trace( &m, O4.xyz, D4.xyz, O4.w, true DISP_TRACE_ARG ).w ) != ~0u ? 1 : 0;
}

#if !DISP_CONTRACT
#pragma OPENCL FP_CONTRACT ON
#endif
