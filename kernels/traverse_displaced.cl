// BVH_Displaced traversal on the GPU: a 4-wide tree over the base triangles, and below each base triangle an implicit
// quadtree of square cells over its micro-grid, each cell storing its four children's boxes (8-bit, compact or exact).
// A leaf square holds two micro-triangles. Hits match BVH_Displaced::Intersect / IsOccluded up to float rounding.
// The math is in BVH_Displaced's GPU data comment (tiny_bvh_experimental.h).
//
// Build options, from BVH_Displaced::GPUOptions():
// - DISP_TREE_L: Level(); DISP_TREE_STACK: GPUStackSize(); DISP_FACES: the base triangle count.
// - DISP_ITEMS=k: the base tree is over each face's cells of level k (GetGPUItemNodes(), GetGPUItems()).
// - DISP_BAND (displacementSettings.band): the base tree (GetGPUItemNodes()) has one face, or with DISP_ITEMS=1 one level-1
//   cell, per leaf, with the two planes around its surface; a leaf whose band the ray misses is not entered.
// - DISP_BAKED=0u, DISP_BAKED16=<step>f, DISP_BAKED16_LO=<lo>f: heights from the baked table of 16-bit codes,
//   h = lo + code * step. Without DISP_BAKED, heights are filtered from the map.
// - DISP_CURVED=<offset>u: the curved base's 8 floats per face (GetCurve()) in the map buffer at that offset.
// - DISP_EXACT_BOXES (displacementSettings.exactBoxes): the cells' child boxes as floats (96 bytes per cell), else 8-bit
//   (40 bytes per cell, 8-byte aligned).
// - DISP_COMPACT_BOXES (displacementSettings.compactBoxes): 16-byte records (z as the 8-bit record, x and y from
//   the cell lattice), the slope bytes in an array after the records.
// - DISP_NVIDIA (the host appends BVH_Displaced::GPUOptionsNVIDIA() on an NVIDIA device; tinyocl's kernel loader defines
//   ISNVIDIA, which does the same): one 8-byte stack entry and small unsigned ints to float through PTX prmt.
//   Same hits; other vendors keep the generic code, which is faster there.
// - DISP_MIXED: meshes of several levels in one program (tlasblas.cl, BLAS_DISPLACED): the level, the face count and the
//   heights' step and offset come from the mesh (disp_mesh_mixed) instead of DISP_TREE_L, DISP_FACES, DISP_BAKED16 and
//   DISP_BAKED16_LO. Needs baked heights and no curved base in the map buffer; the other options hold for all meshes.
//   DISP_REF64: ulong references, for a mesh that does not fit a uint (see disp_ref). No batch kernels.
//
// Buffers:
// - nodes: GetGPUNodes() (or GetGPUItemNodes()), 7 float4 per BVH_Displaced::Node; child 0: empty, bit 31: a leaf
//   (count - 1 in bits 27..30, first faceList entry in bits 0..26). Node 0 is the root.
// - faceList: GetGPUFaceList(), or with DISP_ITEMS GetGPUItems(): 2 float4 per item, (bmin, face), (bmax, cell);
//   with DISP_BAND a uint4 per leaf (BVH_Displaced::GPUBandItem).
// - corners: GetGPUCorners(), 2 float4 per corner: (P, u), (D, v).
// - faces: GetGPUFaces(), one GPUFace (9 float4) per base triangle.
// - boxes: GetGPUBoxes(), per face and cell of levels 0 .. Level() - 1 its children's boxes (GPUBoxRecordBytes() each).
// - map: GetGPUHeights(), the baked heights or the height map, then the curved base.
// - meta: GetGPUMeta(): [0] map width, [1] map height, [4] heightScale, [5] heightOffset (as uint).
// Hit: (t, u, v, base triangle as uint), u and v on the base triangle; a miss leaves t at tmax and the triangle at ~0.
// disp_normal and disp_shading_normal: GetNormal and GetShadingNormal at a hit.
//
// Box and triangle arithmetic is fused; the box eps covers the difference. Leaf squares are tested in their face's frame,
// as the cell boxes are: cheaper than world space, but a vertex on a shared base edge is no longer the same float in both
// faces (world-space vertices, for the normals, still are). Map sides are powers of two: texel addressing wraps.

#ifdef DISP_MIXED
#undef DISP_BAKED
#undef DISP_BAKED16
#undef DISP_BAKED16_LO
#define DISP_TREE_L (m->L) // every function that uses these has the mesh as m
#define DISP_FACES (m->faceCount)
#define DISP_BAKED 0u
#define DISP_BAKED16 (m->hStep)
#define DISP_BAKED16_LO (m->hLo)
#define DISP_WALK __attribute__(( always_inline )) // several kernels share the walk: a call costs registers and keeps anyHit variable
#else
#define DISP_WALK
#endif
#if !defined DISP_TREE_L || !defined DISP_TREE_STACK || !defined DISP_FACES
#error "traverse_displaced.cl: build with BVH_Displaced::GPUOptions()"
#endif
#ifndef DISP_ITEMS
#define DISP_ITEMS 0
#endif
#define DISP_BIG 1e30f
#define DISP_LEAF 0x80000000u
#define DISP_FACE_FLOAT4 9 // BVH_Displaced::GPU_FACE_FLOAT4
#define DISP_N ((uint)1 << DISP_TREE_L) // micro-triangles per base triangle edge
// The non-empty cells before level l (l >= 1); box records per face (GPUBoxesPerFace())
#define DISP_QOFF( l ) (((((uint)1 << (2 * (l))) - 4) / 3 + ((uint)1 << (l)) - 2) / 2)
#define DISP_BOXES_PER_FACE (DISP_QOFF( DISP_TREE_L ) + 1)
// A reference (cur and the stack entries): a kind, and a base node or leaf (Node's child reference), or a face and a
// cell code 1 << 2l | a << l | b: a face cell (DISP_K_NODE) or a leaf square (DISP_K_MICRO).
#define DISP_K_BASE 0u
#define DISP_K_LEAF 1u
#define DISP_K_NODE 2u
#define DISP_K_MICRO 3u
#ifdef DISP_MIXED
#ifndef DISP_REF64
#define DISP_REF32
#endif
#elif DISP_FACES <= (1 << (29 - 2 * DISP_TREE_L)) && (DISP_FACES << (2 * DISP_ITEMS)) <= (1 << 26)
#define DISP_REF32
#endif
#ifdef DISP_REF32
// A uint where the mesh fits (with DISP_ITEMS a leaf's first entry indexes the items, under DISP_FACES 4^DISP_ITEMS),
// else a ulong. uint: kind in bits 30..31; a base node's index, or a base leaf's first face in bits 0..25 and count - 1
// in bits 26..29; or a face in bits DISP_HB..29 and a cell code in bits 0..DISP_HB - 1. DISP_LO is bits 0..29; a face
// kind's cell code is DISP_HEAP( DISP_LO( r ) ), masked only where the kind is known.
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

#ifdef DISP_MIXED
// A mesh in a shared pool of 16-byte blocks: the first blocks of its base nodes, items (or face list), faces, boxes, heights
// and corners. Offsets, not pointers: they differ per ray, and a pointer takes two registers. For the same reason the walk's
// indices (DISP_*_AT, in blocks) are added to an offset in 32 bits first.
typedef struct
{
	global const float4* pool;
	uint nodes, items, faces, boxes, heights, corners, L, faceCount;
	float hStep, hLo;
	uint mapW, mapH; // no height map: the heights are baked
	float scale, offset;
} DispMesh;
#define DISP_NODES_AT( m, i ) ((m)->pool + ((m)->nodes + (uint)(i)))
#define DISP_ITEMS_AT( m, i ) ((m)->pool + ((m)->items + (uint)(i)))
#define DISP_FACES_AT( m, i ) ((m)->pool + ((m)->faces + (uint)(i)))
#define DISP_BOXES_AT( m, i ) ((m)->pool + ((m)->boxes + (uint)(i)))
#define DISP_FACELIST( m ) ((global const uint*)((m)->pool + (m)->items))
#define DISP_CORNERS( m ) ((m)->pool + (m)->corners)
#define DISP_BOXES( m ) ((global const uint*)((m)->pool + (m)->boxes))
#define DISP_MAP( m ) ((global const float*)((m)->pool + (m)->heights))
// info: (level, base triangle count, heights' step and offset as float bits)
DispMesh disp_mesh_mixed( global const float4* pool, const uint nodes, const uint items, const uint faces, const uint boxes, const uint heights,
	const uint corners, const uint4 info )
{
	DispMesh m;
	m.pool = pool, m.nodes = nodes, m.items = items, m.faces = faces, m.boxes = boxes, m.heights = heights, m.corners = corners;
	m.L = info.x, m.faceCount = info.y, m.hStep = as_float( info.z ), m.hLo = as_float( info.w );
	m.mapW = m.mapH = 0, m.scale = m.offset = 0;
	return m;
}
#else
typedef struct
{
	global const float4* nodes;
	global const uint* faceList;
	global const float4* corners;
	global const float4* faces;
	global const uint* boxes;
	global const float* map;
	global const uint* meta;
	uint mapW, mapH;
	float scale, offset;
} DispMesh;
#define DISP_NODES_AT( m, i ) ((m)->nodes + (size_t)(i))
#define DISP_ITEMS_AT( m, i ) ((global const float4*)(m)->faceList + (size_t)(i))
#define DISP_FACES_AT( m, i ) ((m)->faces + (size_t)(i))
#define DISP_BOXES_AT( m, i ) ((global const float4*)(m)->boxes + (size_t)(i))
#define DISP_FACELIST( m ) ((m)->faceList)
#define DISP_CORNERS( m ) ((m)->corners)
#define DISP_BOXES( m ) ((m)->boxes)
#define DISP_MAP( m ) ((m)->map)
DispMesh disp_mesh( global const float4* nodes, global const uint* faceList, global const float4* corners, global const float4* faces,
	global const uint* boxes, global const float* map, global const uint* meta )
{
	DispMesh m;
	m.nodes = nodes, m.faceList = faceList, m.corners = corners, m.faces = faces, m.boxes = boxes, m.map = map, m.meta = meta;
	m.mapW = meta[0], m.mapH = meta[1], m.scale = as_float( meta[4] ), m.offset = as_float( meta[5] );
	return m;
}
#endif

#if defined DISP_NVIDIA || defined ISNVIDIA
#define DISP_NV
#endif
// Small unsigned ints (below 2^23) to float. NVIDIA: through the bits of 2^23 (exact) instead of a conversion instruction,
// which runs at a fraction of the fma rate there; the bytes of a uint go in with one prmt each.
#ifdef DISP_NV
#define DISP_U2F( x ) (as_float( (uint)(x) | 0x4B000000u ) - 8388608.0f)
uint disp_prmt( const uint a, const uint sel ) { uint d; asm( "prmt.b32 %0, %1, 0x4B000000, %2;" : "=r"(d) : "r"(a), "r"(sel) ); return d; }
#define DISP_B2F( w ) (as_float4( (uint4)( disp_prmt( (w), 0x7540u ), disp_prmt( (w), 0x7541u ), disp_prmt( (w), 0x7542u ), disp_prmt( (w), 0x7543u ) ) ) - (float4)( 8388608.0f ))
#else
#define DISP_U2F( x ) ((float)(x))
#define DISP_B2F( w ) convert_float4( as_uchar4( w ) )
#endif

// ---- vector math (a zero vector normalizes to itself) ------------------------------------------------------------------
float3 disp_cross( const float3 a, const float3 b ) { return cross( a, b ); }
float disp_dot( const float3 a, const float3 b ) { return dot( a, b ); }
float3 disp_normalize( const float3 a ) { const float l2 = dot( a, a ); return l2 == 0 ? a : a * rsqrt( l2 ); }
float disp_rcp( const float x ) { return fabs( x ) >= 1e-30f ? 1 / x : copysign( 1e30f, x ); } // no inf - inf in the slabs

// ---- corners and the height map -----------------------------------------------------------------------------------------
float3 disp_P( const DispMesh* m, const uint c ) { return DISP_CORNERS( m )[c * 2].xyz; }
float3 disp_dir( const DispMesh* m, const uint c ) { return DISP_CORNERS( m )[c * 2 + 1].xyz; }
float2 disp_UV( const DispMesh* m, const uint c ) { return (float2)( DISP_CORNERS( m )[c * 2].w, DISP_CORNERS( m )[c * 2 + 1].w ); }

float disp_texel( const DispMesh* m, int x, int y )
{
	x &= (int)m->mapW - 1, y &= (int)m->mapH - 1;
	return DISP_MAP( m )[(uint)x + (uint)y * m->mapW];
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
// (n + 1)(n + 2) / 2 heights, row i from i (2 n + 3 - i) / 2).
float disp_vh( const DispMesh* m, const uint f, const uint i, const uint j, const float2 uv )
{
#ifdef DISP_BAKED
	const uint n = DISP_N;
	const size_t k = (size_t)f * ((n + 1) * (n + 2) / 2) + i * (2 * n + 3 - i) / 2 + j;
	return DISP_BAKED16_LO + DISP_U2F( ((global const ushort*)DISP_MAP( m ))[2 * (size_t)(DISP_BAKED) + k] ) * DISP_BAKED16;
#else
	return disp_height( m, uv );
#endif
}
// The canonical corner order of a base edge: a before b when a is smaller in x, then y, then z
bool disp_less( const float3 a, const float3 b ) { return a.x < b.x || (a.x == b.x && (a.y < b.y || (a.y == b.y && a.z < b.z))); }
// A micro-vertex's position on the base triangle, displacement direction and uv: a corner, a point on an edge
// (from the edge's smaller corner, so neighbours agree), or inside
void disp_frame_corner( const DispMesh* m, const uint c, float3* p, float3* d, float2* uv ) { *p = disp_P( m, c ), * d = disp_dir( m, c ), * uv = disp_UV( m, c ); }
void disp_frame_edge( const DispMesh* m, uint ca, uint cb, uint k, float3* p, float3* d, float2* uv )
{
	const float3 pa = disp_P( m, ca ), pb = disp_P( m, cb );
	if (disp_less( pb, pa )) { const uint t = ca; ca = cb, cb = t, k = DISP_N - k; }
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
	const global float* G = DISP_MAP( m ) + (size_t)(DISP_CURVED) + 8 * (size_t)f;
	if ((i == 0 && j == 0) || i == n || j == n) return 0;
	if (j == 0 || i == 0 || i + j == n)
	{
		uint a = j == 0 || i == 0 ? 0 : 1, b = j == 0 ? 1 : 2, k = j == 0 ? i : j;
		const float3 pa = disp_P( m, c + a ), pb = disp_P( m, c + b );
		if (disp_less( pb, pa )) { const uint t = a; a = b, b = t, k = n - k; }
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

// ---- the per-face tree: stored boxes -----------------------------------------------------------------------------------
#define DISP_FACE( m, f ) DISP_FACES_AT( m, (size_t)(f) * DISP_FACE_FLOAT4 )
// A cell code's level: its highest bit is 2l
uint disp_cell_level( const uint code ) { return (31 - clz( code )) >> 1; }
// The index of cell (l, a, b), l >= 1, among a face's cells (BVH_Displaced::QIndex)
uint disp_qindex( const uint l, const uint a, const uint b ) { const uint m = (uint)1 << l; return DISP_QOFF( l ) + a * (2 * m + 1 - a) / 2 + b; }
// The record of cell (l, a, b) of face f (GetGPUBoxes()): its children c = 2x + y, the cells (l + 1, 2a + x, 2b + y)
#define DISP_CELL_RECORD( f, l, a, b ) ((size_t)(f) * DISP_BOXES_PER_FACE + ((l) ? disp_qindex( (l), (a), (b) ) + 1 : 0))
// DISP_SLAB (displacementSettings.slab): 56-byte records with the cell's plane and its children's bands (the
// face frame's direction lD is kept next to lO and lrD); without it the extra parameters below are empty
#if defined DISP_SLAB && defined DISP_COMPACT_BOXES
#define DISP_BOX_U 8 // compact: 16 bytes and the slab's 16
#elif defined DISP_SLAB
#define DISP_BOX_U 14
#endif
#ifdef DISP_SLAB
#define DISP_SLAB_PARAMS , const float3 lD, float4* sn, float4* sf
#define DISP_SLAB_ARGS , lD, &sn, &sf
#define DISP_LD_PARAM , float3* lD
#define DISP_LD_ARG , &lD
#define DISP_BOX_SLAB_PARAMS , const float4 sn, const float4 sf
#define DISP_BOX_SLAB_ARGS , sn, sf
#else
#ifdef DISP_COMPACT_BOXES
#define DISP_BOX_U 4
#else
#define DISP_BOX_U 10
#endif
#define DISP_SLAB_PARAMS
#define DISP_SLAB_ARGS
#define DISP_LD_PARAM
#define DISP_LD_ARG
#define DISP_BOX_SLAB_PARAMS
#define DISP_BOX_SLAB_ARGS
#endif
// The children's planes of cell (l, a, b) of face f as values v (bx[0] xmin of children 0..3, bx[1] xmax, bx[2] ymin, ...,
// bx[5] zmax) and per axis A and B, so that a plane's distance along the ray (lO, lrD: in the face's sheared frame) is
// fma( v, A, B ) (disp_box4). Exact boxes: v the plane, A = lrD, B = -lO lrD. 8-bit (the record's origin o, per axis an
// exponent e + 127, a byte q per child and plane; the plane is o + q 2^e): v = q, A = 2^e lrD (exact), B = (o - lO) lrD.
// One fma per plane and no decoded boxes. DISP_SLAB: also the children's
// slab intervals sn, sf along the ray: w = z - b x - c y of the frame ray (lO, lD), a band plane so + q 2^ez (the
// record's z step) reached at t = q 2^ez / dw + (so - ow) / dw, one fma per plane as the box planes.
// DISP_COMPACT_BOXES (the record u: z origin oz with k in its 3 low bits, ez | pad << 8 | dx << 16 | dy << 24, zlo, zhi
// bytes; s = 2^(L - l - 1) the children's side, c = s 2^(2k - 8)): child (x, y) has the x planes X0 + s x - pad c and
// X0 + s (x + 1) + pad c, X0 = 2a s + dx c (y the same with b, dy); as values v = x - P and x + 1 + P, P = pad 2^(2k - 8),
// with A = s lrD and B = (X0 - lO) lrD, so fma( v, A, B ) is the plane's distance (as the 8-bit planes, exact in float);
// z as the 8-bit record. Returns the record's index: its slope byte is in the array after the records (disp_cell_slope).
#ifdef DISP_COMPACT_BOXES
#define DISP_SLOPE_U ((size_t)DISP_FACES * DISP_BOXES_PER_FACE * DISP_BOX_U) // the slope bytes, after the records
uint disp_cell_slope( const DispMesh* m, const uint rec ) { return ((const global uchar*)(DISP_BOXES( m ) + DISP_SLOPE_U))[rec]; }
#endif
uint disp_cell_planes( const DispMesh* m, const uint f, const uint l, const uint a, const uint b, const float3 lO, const float3 lrD,
	float4* bx, float3* A, float3* B DISP_SLAB_PARAMS ) // returns the cell's slope byte (255: none); compact: the record's index
{
#ifdef DISP_EXACT_BOXES
	const global float4* p = DISP_BOXES_AT( m, DISP_CELL_RECORD( f, l, a, b ) * 6 );
	bx[0] = p[0], bx[1] = p[1], bx[2] = p[2], bx[3] = p[3], bx[4] = p[4], bx[5] = p[5];
	*A = lrD, *B = -lO * lrD;
	return 255u;
#elif defined DISP_COMPACT_BOXES
	const uint rec = (uint)DISP_CELL_RECORD( f, l, a, b );
	const global uint* pw = (const global uint*)DISP_BOXES_AT( m, (size_t)rec * (DISP_BOX_U / 4) );
	const uint4 u = *(const global uint4*)pw; // one 16-byte load
	const uint k = u.x & 7u, e = u.y;
	const float s = as_float( (uint)(127 + DISP_TREE_L - 1 - l) << 23 ), c = as_float( (119u + 2 * k) << 23 ); // 2^(2k - 8)
	const float P = DISP_U2F( (e >> 8) & 255u ) * c, sc = s * c;
	const float X0 = fma( (float)(as_int( e << 8 ) >> 24), sc, s * DISP_U2F( 2 * a ) ), Y0 = fma( (float)(as_int( e ) >> 24), sc, s * DISP_U2F( 2 * b ) );
	bx[0] = (float4)( 0, 0, 1, 1 ) - P, bx[1] = (float4)( 1, 1, 2, 2 ) + P, bx[2] = (float4)( 0, 1, 0, 1 ) - P, bx[3] = (float4)( 1, 2, 1, 2 ) + P;
	bx[4] = DISP_B2F( u.z ), bx[5] = DISP_B2F( u.w );
	const float ez = as_float( (e & 255u) << 23 );
	*A = (float3)( s * lrD.x, s * lrD.y, ez * lrD.z );
	*B = ((float3)( X0, Y0, as_float( u.x & ~7u ) ) - lO) * lrD;
#ifdef DISP_SLAB
	const uint4 w4 = *(const global uint4*)(pw + 4); // the slab words: so, b | c (half floats), the band bytes
	const float so = as_float( w4.x ), sb = vload_half( 0, (const global half*)(pw + 5) ), sc2 = vload_half( 1, (const global half*)(pw + 5) );
	const float ow = fma( -sc2, lO.y, fma( -sb, lO.x, lO.z ) ), dw = fma( -sc2, lD.y, fma( -sb, lD.x, lD.z ) );
	const float rw = disp_rcp( dw ), aw = ez * rw, bw = (so - ow) * rw; // the record's z step
	const float4 w0 = fma( DISP_B2F( w4.z ), (float4)( aw ), (float4)( bw ) ), w1 = fma( DISP_B2F( w4.w ), (float4)( aw ), (float4)( bw ) );
	*sn = fmin( w0, w1 ), *sf = fmax( w0, w1 );
#endif
	return rec;
#else
	const global uint2* p = (const global uint2*)(DISP_BOXES( m ) + DISP_CELL_RECORD( f, l, a, b ) * DISP_BOX_U); // five 8-byte loads (merged)
	const uint2 p0 = p[0], p1 = p[1], p2 = p[2], p3 = p[3], v = p[4];
	const float4 o = as_float4( (uint4)( p0, p1 ) );
	const uint4 u = (uint4)( p2, p3 );
	const uint e = as_uint( o.w );
	bx[0] = DISP_B2F( u.x ), bx[1] = DISP_B2F( u.y ), bx[2] = DISP_B2F( u.z ), bx[3] = DISP_B2F( u.w ), bx[4] = DISP_B2F( v.x ), bx[5] = DISP_B2F( v.y );
	*A = (float3)( as_float( (e & 255u) << 23 ), as_float( ((e >> 8) & 255u) << 23 ), as_float( ((e >> 16) & 255u) << 23 ) ) * lrD;
	*B = (o.xyz - lO) * lrD;
#ifdef DISP_SLAB
	const uint2 s0 = p[5], s1 = p[6];
	const float so = as_float( s0.x ), sb = vload_half( 2, (const global half*)(p + 5) ), sc = vload_half( 3, (const global half*)(p + 5) );
	const float ow = fma( -sc, lO.y, fma( -sb, lO.x, lO.z ) ), dw = fma( -sc, lD.y, fma( -sb, lD.x, lD.z ) );
	const float rw = disp_rcp( dw ), aw = as_float( ((e >> 16) & 255u) << 23 ) * rw, bw = (so - ow) * rw; // the record's z step
	const float4 w0 = fma( DISP_B2F( s1.x ), (float4)( aw ), (float4)( bw ) ), w1 = fma( DISP_B2F( s1.y ), (float4)( aw ), (float4)( bw ) );
	*sn = fmin( w0, w1 ), *sf = fmax( w0, w1 );
#endif
	return e >> 24;
#endif
}
// A face cell step: the children's plane values and A, B (disp_cell_planes), refs and validity (a diagonal cell's (1, 1)
// child is empty). A cell of a shadow ray's origin chain that the ray clears (its slope byte below oT, disp_trace_origin)
// gets no valid child; with oT = 0 the test folds away.
#define DISP_FACE_CELL( hi_, lo_, b_, r0, r1, r2, r3, valid, A_, B_ ) { \
	const uint code_ = DISP_HEAP( lo_ ), l_ = disp_cell_level( code_ ), mk_ = ((uint)1 << l_) - 1, ca_ = (code_ >> l_) & mk_, cb_ = code_ & mk_; \
	const uint cs_ = disp_cell_planes( m, hi_, l_, ca_, cb_, lO, lrD, b_, &A_, &B_ DISP_SLAB_ARGS ); /* the slope byte; compact: the record's index */ \
	const uint l1_ = l_ + 1, kind1_ = l1_ == DISP_TREE_L ? DISP_K_MICRO : DISP_K_NODE; \
	const uint c00_ = ((uint)1 << (2 * l1_)) | ((2 * ca_) << l1_) | (2 * cb_); \
	r0 = DISP_REF( kind1_, hi_, c00_ ), r1 = DISP_REF( kind1_, hi_, c00_ + 1 ); \
	r2 = DISP_REF( kind1_, hi_, c00_ + ((uint)1 << l1_) ), r3 = DISP_REF( kind1_, hi_, c00_ + ((uint)1 << l1_) + 1 ); \
	valid = (int4)( -1, -1, -1, ca_ + cb_ == mk_ ? 0 : -1 ); \
	DISP_ORIGIN_CELL( hi_, l_, ca_, cb_, cs_, valid ) }
#ifdef DISP_COMPACT_BOXES // cs_ is the record's index: its slope byte is read on the origin's chain only
#define DISP_ORIGIN_CELL( hi_, l_, ca_, cb_, rec_, valid ) \
	if (oT && (hi_) == oF && (oI >> (DISP_TREE_L - l_)) == ca_ && (oJ >> (DISP_TREE_L - l_)) == cb_ && disp_cell_slope( m, rec_ ) < oT) valid = (int4)( 0 );
#else
#define DISP_ORIGIN_CELL( hi_, l_, ca_, cb_, slope_, valid ) \
	if (slope_ < oT && (hi_) == oF && (oI >> (DISP_TREE_L - l_)) == ca_ && (oJ >> (DISP_TREE_L - l_)) == cb_) valid = (int4)( 0 );
#endif

// ---- traversal ---------------------------------------------------------------------------------------------------------
// A box's entry distance if the ray enters it before tmax, else DISP_BIG
float disp_box( const float4 lo, const float4 hi, const float3 O, const float3 rD, const float tmax )
{
	const float3 oR = -O * rD; // a plane's distance is fma( plane, rD, -O rD )
	const float x0 = fma( lo.x, rD.x, oR.x ), x1 = fma( hi.x, rD.x, oR.x );
	const float y0 = fma( lo.y, rD.y, oR.y ), y1 = fma( hi.y, rD.y, oR.y );
	const float z0 = fma( lo.z, rD.z, oR.z ), z1 = fma( hi.z, rD.z, oR.z );
	const float tn = fmax( fmax( fmin( x0, x1 ), fmin( y0, y1 ) ), fmax( fmin( z0, z1 ), 0.0f ) );
	const float tf = fmin( fmin( fmax( x0, x1 ), fmax( y0, y1 ) ), fmax( z0, z1 ) );
	return (tn <= tf && tn < tmax) ? tn : DISP_BIG;
}
// Four boxes' entry distances, DISP_BIG where the ray misses a box, enters it at or after tmax, or the slot is empty. The
// boxes' planes are values b (SoA: b[0] xmin of boxes 0..3, b[1] xmax, ..., b[5] zmax) whose distance along the ray is
// fma( b, A, B ) per axis: for planes in world space A = rD, B = -O rD; for a face cell see disp_cell_planes.
// DISP_BAND: tExit, their exit distances.
#ifdef DISP_BAND
#define DISP_BOX_FAR_PARAM , float4* tExit
#define DISP_BOX_FAR_ARG , &x4
#else
#define DISP_BOX_FAR_PARAM
#define DISP_BOX_FAR_ARG
#endif
float4 disp_box4( const float4* b, const float3 A, const float3 B, const int4 valid, const float tmax DISP_BOX_SLAB_PARAMS DISP_BOX_FAR_PARAM )
{
	const float4 x0 = fma( b[0], (float4)( A.x ), (float4)( B.x ) ), x1 = fma( b[1], (float4)( A.x ), (float4)( B.x ) );
	const float4 y0 = fma( b[2], (float4)( A.y ), (float4)( B.y ) ), y1 = fma( b[3], (float4)( A.y ), (float4)( B.y ) );
	const float4 z0 = fma( b[4], (float4)( A.z ), (float4)( B.z ) ), z1 = fma( b[5], (float4)( A.z ), (float4)( B.z ) );
#ifdef DISP_SLAB
	const float4 tn = fmax( fmax( fmax( fmin( x0, x1 ), fmin( y0, y1 ) ), fmax( fmin( z0, z1 ), (float4)( 0 ) ) ), sn );
	const float4 tf = fmin( fmin( fmin( fmax( x0, x1 ), fmax( y0, y1 ) ), fmax( z0, z1 ) ), sf );
#else
	const float4 tn = fmax( fmax( fmin( x0, x1 ), fmin( y0, y1 ) ), fmax( fmin( z0, z1 ), (float4)( 0 ) ) );
	const float4 tf = fmin( fmin( fmax( x0, x1 ), fmax( y0, y1 ) ), fmax( z0, z1 ) );
#endif
#ifdef DISP_BAND
	*tExit = tf;
#endif
	return select( (float4)( DISP_BIG ), tn, valid && tn <= tf && tn < (float4)( tmax ) );
}
#ifdef DISP_BAND
// A base leaf the ray enters at t and leaves at x: r becomes its face's root or level-1 cell; returns the entry distance clipped
// to the band, DISP_BIG where nothing is left before tmax. pad: the rounding of O along the band's direction.
float disp_band( const DispMesh* m, disp_ref* r, const float3 O, const float3 D, const float t, const float x, const float tmax )
{
	const uint4 e = as_uint4( *DISP_ITEMS_AT( m, DISP_LEAF_FIRST( DISP_LO( *r ) ) ) ); // face | cell << 30, direction, lo, hi
	*r = DISP_REF( DISP_K_NODE, e.x & 0x3fffffffu, DISP_ITEMS ? 4 | (e.x >> 30) : 1 );
	const float nx = (float)((int)(e.y << 16) >> 16) * (1.0f / 32767.0f), ny = (float)((int)e.y >> 16) * (1.0f / 32767.0f), nz = 1 - fabs( nx ) - fabs( ny );
	const float o = fma( nx, O.x, fma( ny, O.y, nz * O.z ) ), rn = disp_rcp( fma( nx, D.x, fma( ny, D.y, nz * D.z ) ) );
	const float pad = 5e-7f * (fabs( O.x ) + fabs( O.y ) + fabs( O.z ));
	const float a = (as_float( e.z ) - o - pad) * rn, b = (as_float( e.w ) - o + pad) * rn, tn = fmax( t, fmin( a, b ) );
	return tn <= fmin( x, fmax( a, b ) ) && tn < tmax ? tn : DISP_BIG;
}
#define DISP_BAND_CHILD( r, t, tx ) if (t < DISP_BIG && DISP_KIND( r ) == DISP_K_LEAF) t = disp_band( m, &r, O, D, t, tx, h.x );
#endif
// The ray in face f's frame: R (O - origin), and the reciprocals of R D (GPUFace floats 24..35)
void disp_face_ray( const DispMesh* m, const uint f, const float3 O, const float3 D, float3* lO, float3* lrD DISP_LD_PARAM )
{
	const global float4* fr = DISP_FACE( m, f );
	const float4 g6 = fr[6], g7 = fr[7], g8 = fr[8];
	const float3 R0 = (float3)( g6.w, g7.x, g7.y ), R1 = (float3)( g7.z, g7.w, g8.x ), R2 = g8.yzw, d = O - g6.xyz;
	*lO = (float3)( disp_dot( R0, d ), disp_dot( R1, d ), disp_dot( R2, d ) );
#ifdef DISP_SLAB
	*lD = (float3)( disp_dot( R0, D ), disp_dot( R1, D ), disp_dot( R2, D ) );
	*lrD = (float3)( disp_rcp( lD->x ), disp_rcp( lD->y ), disp_rcp( lD->z ) );
#else
	*lrD = (float3)( disp_rcp( disp_dot( R0, D ) ), disp_rcp( disp_dot( R1, D ) ), disp_rcp( disp_dot( R2, D ) ) );
#endif
}
// The ray's direction in face f's frame: R D. Recomputed per leaf square rather than kept live (fewer registers).
float3 disp_face_dir( const DispMesh* m, const uint f, const float3 D )
{
	const global float4* fr = DISP_FACE( m, f );
	const float4 g6 = fr[6], g7 = fr[7], g8 = fr[8];
	return (float3)( disp_dot( (float3)( g6.w, g7.x, g7.y ), D ), disp_dot( (float3)( g7.z, g7.w, g8.x ), D ), disp_dot( g8.yzw, D ) );
}
// Micro-vertex (i, j) of face f in the face's frame: (i, j, 0) + h (DA + i DEi + j DEj) (GPUFace float4 0..2), with the
// fused multiply-adds Build uses for the cell boxes. Cheaper than disp_micro_vertex: no corner loads, one path.
float3 disp_leaf_vertex( const DispMesh* m, const uint f, const uint i, const uint j, const float3 DA, const float3 DEi, const float3 DEj )
{
	const float fi = DISP_U2F( i ), fj = DISP_U2F( j );
	const float3 Dv = fma( (float3)( fj ), DEj, fma( (float3)( fi ), DEi, DA ) );
#ifdef DISP_BAKED
	const float h = disp_vh( m, f, i, j, (float2)( 0 ) ); // baked heights hold the curved base
#else
	float3 p, d;
	float2 uv;
	disp_frame( m, f, i, j, &p, &d, &uv );
#ifdef DISP_CURVED
	const float h = disp_vh( m, f, i, j, uv ) + disp_curve( m, f, i, j );
#else
	const float h = disp_vh( m, f, i, j, uv );
#endif
#endif
	return fma( (float3)( h ), Dv, (float3)( fi, fj, 0 ) );
}
// The watertight micro-triangle test's helpers (BVH_Displaced::TestBlock). A face-frame point a relative to the
// ray origin, in the ray's space: (a_kx - Sx a_kz, a_ky - Sy a_kz, Sz a_kz), kx and ky the axes after kz.
float3 disp_ray_space( const float3 a, const uint kz, const float Sx, const float Sy, const float Sz )
{
	const float az = kz == 0 ? a.x : kz == 1 ? a.y : a.z, ax = kz == 0 ? a.y : kz == 1 ? a.z : a.x, ay = kz == 0 ? a.z : kz == 1 ? a.x : a.y;
	return (float3)( fma( -Sx, az, ax ), fma( -Sy, az, ay ), Sz * az );
}
// The ray space of the frame direction fD (Woop, Benthin and Wald 2013): kz its dominant axis, dz = fD[kz], the shear
// (Sx, Sy) and the scale Sz
void disp_shear( const float3 fD, uint* kz, float* dz, float* Sx, float* Sy, float* Sz )
{
	const float3 aD = fabs( fD );
	const uint k = aD.x > aD.y ? (aD.x > aD.z ? 0u : 2u) : (aD.y > aD.z ? 1u : 2u);
	const float d = k == 0 ? fD.x : k == 1 ? fD.y : fD.z, s = 1 / d;
	*kz = k, *dz = d, *Sz = s, *Sx = (k == 0 ? fD.y : k == 1 ? fD.z : fD.x) * s, *Sy = (k == 0 ? fD.z : k == 1 ? fD.x : fD.y) * s;
}
// The 2D edge function of points a, b (lower lattice point first), its multiply-add spelled out
float disp_edge( const float3 a, const float3 b ) { return fma( a.x, b.y, -(a.y * b.x) ); }
// The seam slack's scale at a point: the largest terms of its 2D coordinates (a_kz = Z dz, a_kx = X + Sx a_kz)
float disp_seam_scale( const float3 q, const float Sx, const float Sy, const float dz )
{
	const float az = q.z * dz, sx = Sx * az, sy = Sy * az;
	return fmax( fabs( q.x + sx ) + fabs( sx ), fabs( q.y + sy ) + fabs( sy ) );
}
// A border edge (a, b) with value e passes up to sqrt( slack2 ) outside
bool disp_seam_ok( const float e, const float3 a, const float3 b, const float slack2 ) { const float dx = a.x - b.x, dy = a.y - b.y; return e * e <= slack2 * (dx * dx + dy * dy); }
#define DISP_SEAM_SLACK 16.0f // BVH_Displaced::SEAM_SLACK

// Sorting network for four children, nearest first: refs and distances
#define DISP_SWAP_TR( a, b ) if (t##b < t##a) { const float t_ = t##a; t##a = t##b, t##b = t_; const disp_ref r_ = r##a; r##a = r##b, r##b = r_; }
#define DISP_SORT4( S ) S( 0, 1 ) S( 2, 3 ) S( 0, 2 ) S( 1, 3 ) S( 1, 2 )

// The stack: per entry a reference and its entry distance. NVIDIA with uint references: one 8-byte entry (one load and
// one store per pop and push). AMD: any hit stacks references only (4 bytes per entry): its entries all start before tmax,
// which does not change until the ray ends, so none is dropped at the pop (DISP_WAITS). anyHit is constant after inlining.
#define DISP_WAITS( t ) t < h.x
#if defined DISP_NV && defined DISP_REF32
#define DISP_STACK_DECL uint2 stack[DISP_TREE_STACK]; uint sp = 0;
#define DISP_STACK_EMPTY (sp == 0)
#define DISP_PUSH( r, t ) { if (sp < DISP_TREE_STACK) stack[sp] = (uint2)( (uint)(r), as_uint( t ) ), sp++; }
#define DISP_POP( r, t ) { sp--; const uint2 e_ = stack[sp]; r = e_.x, t = as_float( e_.y ); }
#else
#define DISP_STACK_DECL disp_ref stackR[DISP_TREE_STACK]; float stackT[DISP_TREE_STACK]; uint sp = 0;
#define DISP_STACK_EMPTY (sp == 0)
#ifdef ISAMD
#define DISP_PUSH( r, t ) { if (sp < DISP_TREE_STACK) { stackR[sp] = (r); if (!anyHit) stackT[sp] = (t); sp++; } }
#define DISP_POP( r, t ) { sp--; r = stackR[sp], t = anyHit ? 0 : stackT[sp]; }
#undef DISP_WAITS
#define DISP_WAITS( t ) (anyHit || t < h.x)
#else
#define DISP_PUSH( r, t ) { if (sp < DISP_TREE_STACK) stackR[sp] = (r), stackT[sp] = (t), sp++; }
#define DISP_POP( r, t ) { sp--; r = stackR[sp], t = stackT[sp]; }
#endif
#endif

// A base leaf's faces as face roots on the stack (lo: the leaf's child reference, t: its entry distance). One face:
// the leaf's box is its root box; several: those whose root boxes the ray enters before the nearest hit so far.
// With DISP_ITEMS a leaf holds items, and an item goes on the stack as its face's cell of level k.
#ifdef DISP_BAND // the base step opens its leaves (disp_band)
#elif DISP_ITEMS
#define DISP_LEAF_FACES( lo, t ) { \
	const uint first_ = DISP_LEAF_FIRST( lo ), cnt_ = DISP_LEAF_COUNT( lo ); \
	for (uint p_ = first_; p_ < first_ + cnt_; p_++) \
	{ \
		const global float4* it_ = DISP_ITEMS_AT( m, 2 * (size_t)p_ ); \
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
		const uint f_ = DISP_FACELIST( m )[p_]; \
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

// Nearest hit (anyHit false) or any hit closer than tmax. Returns (t, u, v, base triangle). Children whose boxes the
// ray enters before the nearest hit so far go on the stack farthest first; the nearest is visited next. A base leaf
// puts its faces' roots on the stack; a face's tree node reads its children's boxes; a micro-triangle is tested.
// oF, oI, oJ, oT: a shadow ray's origin face, leaf square and threshold (disp_trace_origin); oT = 0: none.
DISP_WALK float4 disp_trace_o( const DispMesh* m, const float3 O, const float3 D, const float tmax, const bool anyHit, const uint oF, const uint oI, const uint oJ, const uint oT )
{
	float4 h = (float4)( tmax, 0, 0, 0 ); // the nearest micro hit so far: (t, micro u, micro v, micro id)
	uint hf = ~0u; // and its face
	const float3 rD = (float3)( disp_rcp( D.x ), disp_rcp( D.y ), disp_rcp( D.z ) ), nOrD = -O * rD; // a world plane's distance: fma( plane, rD, -O rD )
	DISP_STACK_DECL
	uint lf = ~0u; // the face whose frame lO, lrD hold
	float3 lO = (float3)( 0 ), lrD = (float3)( 0 );
#ifdef DISP_SLAB
	float3 lD = (float3)( 0 ); // the frame direction, for the slab
#endif
	disp_ref cur = DISP_REF( DISP_K_BASE, 0, 0 ); // the root of the base tree
	float curT = 0;
	bool haveCur = true; // cur is a step to take
	while (true)
	{
		const uint kind = DISP_KIND( cur ), lo = DISP_LO( cur ), hi = DISP_HI( cur );
		bool next = false; // a child became cur
#if !defined ISAMD && !defined DISP_BAND // never reached: base leaves are opened when their node is tested. Left out on AMD, where that measured faster.
		if (kind == DISP_K_LEAF) DISP_LEAF_FACES( lo, curT ) // a base leaf: its faces' roots
		else
#endif
		if (kind == DISP_K_MICRO) // a leaf square (i, j) of face hi: its lower micro-triangle, then the upper one off the diagonal
		{ // tested in the face's frame, where the cell steps put the ray (t is the same there)
			const uint code = DISP_HEAP( lo ), i = (code >> DISP_TREE_L) & (DISP_N - 1), j = code & (DISP_N - 1), id = 2 * (i * DISP_N + j);
			if (hi != lf) disp_face_ray( m, hi, O, D, &lO, &lrD DISP_LD_ARG ), lf = hi;
			const global float4* fr = DISP_FACE( m, hi );
			const float3 DA = fr[0].xyz, DEi = fr[1].xyz, DEj = fr[2].xyz;
			// Watertight within the face (Woop, Benthin and Wald 2013), as BVH_Displaced::TestBlock. The ray's
			// space: kz the dominant axis of the frame direction, the points relative to lO and sheared so that the ray runs along z.
#ifdef DISP_SLAB
#define DISP_FD lD // disp_face_ray wrote it for this face (lf == hi): the same floats as disp_face_dir
#else
#define DISP_FD disp_face_dir( m, hi, D )
#endif
			uint kz;
			float dz, Sx, Sy, Sz;
			disp_shear( DISP_FD, &kz, &dz, &Sx, &Sy, &Sz );
#undef DISP_FD
			const float3 q00 = disp_ray_space( disp_leaf_vertex( m, hi, i, j, DA, DEi, DEj ) - lO, kz, Sx, Sy, Sz );
			const float3 q10 = disp_ray_space( disp_leaf_vertex( m, hi, i + 1, j, DA, DEi, DEj ) - lO, kz, Sx, Sy, Sz );
			const float3 q01 = disp_ray_space( disp_leaf_vertex( m, hi, i, j + 1, DA, DEi, DEj ) - lO, kz, Sx, Sy, Sz );
			// the lower triangle (q00, q10, q01): U, V, W its corners' weights times det, from the square's edges with the
			// lower lattice point first, so the micro-triangles of an edge get the same float of opposite sign
			const float eD = disp_edge( q01, q10 ), U = -eD, V = -disp_edge( q00, q01 ), W = disp_edge( q00, q10 ), det = U + V + W;
			bool in = (U >= 0 && V >= 0 && W >= 0) || (U <= 0 && V <= 0 && W <= 0);
			if (!in && det != 0 && (i == 0 || j == 0 || i + j + 1 == DISP_N)) // a base-triangle border edge may be slack outside
			{
				// only when every weight of the wrong sign is on a border edge, the scale and the slack test
				const float sg = det < 0 ? -1.0f : 1.0f;
				if ((sg * U >= 0 || i + j + 1 == DISP_N) && (sg * V >= 0 || i == 0) && (sg * W >= 0 || j == 0))
				{
					const float sc = fmax( disp_seam_scale( q00, Sx, Sy, dz ), fmax( disp_seam_scale( q10, Sx, Sy, dz ), disp_seam_scale( q01, Sx, Sy, dz ) ) );
					const float slack = DISP_SEAM_SLACK * 1.1920929e-7f * sc, slack2 = slack * slack;
					in = (sg * U >= 0 || disp_seam_ok( U, q10, q01, slack2 )) && (sg * V >= 0 || disp_seam_ok( V, q01, q00, slack2 )) &&
						(sg * W >= 0 || disp_seam_ok( W, q00, q10, slack2 ));
				}
			}
			if (in && det != 0)
			{
				const float k = 1 / det, t = fma( U, q00.z, fma( V, q10.z, W * q01.z ) ) * k;
				if (t >= 0 && t < h.x)
				{
					h = (float4)( t, V * k, W * k, as_float( id ) ), hf = hi;
					if (anyHit) break;
				}
			}
			if (i + j + 2 <= DISP_N) // the upper triangle (q10, q11, q01), never on the border
			{
				const float3 q11 = disp_ray_space( disp_leaf_vertex( m, hi, i + 1, j + 1, DA, DEi, DEj ) - lO, kz, Sx, Sy, Sz );
				const float U2 = -disp_edge( q01, q11 ), V2 = eD, W2 = disp_edge( q10, q11 ), det2 = U2 + V2 + W2;
				if (((U2 >= 0 && V2 >= 0 && W2 >= 0) || (U2 <= 0 && V2 <= 0 && W2 <= 0)) && det2 != 0)
				{
					const float k = 1 / det2, t = fma( U2, q10.z, fma( V2, q11.z, W2 * q01.z ) ) * k;
					if (t >= 0 && t < h.x)
					{
						h = (float4)( t, V2 * k, W2 * k, as_float( id + 1 ) ), hf = hi;
						if (anyHit) break;
					}
				}
			}
		}
		else // a node of the base tree or a cell of a face's tree: its children's boxes (a face's in its frame)
		{
			float4 b[6];
			disp_ref r0, r1, r2, r3;
			int4 valid = (int4)( -1 );
			float3 A = rD, B = nOrD; // the planes' distances are fma( b, A, B ) per axis (disp_box4)
#ifdef DISP_SLAB
			float4 sn = (float4)( 0 ), sf = (float4)( DISP_BIG ); // the slab intervals (a base node has none)
#endif
			if (kind == DISP_K_BASE)
			{
				const global float4* n4 = DISP_NODES_AT( m, (size_t)lo * 7 );
				b[0] = n4[0], b[1] = n4[1], b[2] = n4[2], b[3] = n4[3], b[4] = n4[4], b[5] = n4[5];
				const uint4 c = as_uint4( n4[6] );
				valid = c != (uint4)( 0 );
				r0 = DISP_BASE_REF( c.x ), r1 = DISP_BASE_REF( c.y ), r2 = DISP_BASE_REF( c.z ), r3 = DISP_BASE_REF( c.w );
			}
			else
			{
				if (hi != lf) disp_face_ray( m, hi, O, D, &lO, &lrD DISP_LD_ARG ), lf = hi;
				DISP_FACE_CELL( hi, lo, b, r0, r1, r2, r3, valid, A, B )
			}
#ifdef DISP_BAND
			float4 x4;
#endif
			const float4 t4 = disp_box4( b, A, B, valid, h.x DISP_BOX_SLAB_ARGS DISP_BOX_FAR_ARG ); // shared by both node kinds (fewer registers than one per branch)
			float t0 = t4.x, t1 = t4.y, t2 = t4.z, t3 = t4.w;
#ifdef DISP_BAND
			if (kind == DISP_K_BASE) // leaf children become face cells: no list, and the nearest is visited next
			{
				DISP_BAND_CHILD( r0, t0, x4.x ) DISP_BAND_CHILD( r1, t1, x4.y ) DISP_BAND_CHILD( r2, t2, x4.z ) DISP_BAND_CHILD( r3, t3, x4.w )
			}
#endif
			DISP_SORT4( DISP_SWAP_TR )
#ifndef DISP_BAND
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
		if (next) continue;
		// pop the nearest waiting entry that starts before the nearest hit so far
		haveCur = false;
		while (!DISP_STACK_EMPTY) { float t; disp_ref r; DISP_POP( r, t ); if (DISP_WAITS( t )) { cur = r, curT = t, haveCur = true; break; } }
		if (!haveCur) break;
	}
	float4 hit = (float4)( tmax, 0, 0, as_float( ~0u ) );
	if (hf != ~0u) disp_set_hit( m, hf, h, &hit );
	return hit;
}
DISP_WALK float4 disp_trace( const DispMesh* m, const float3 O, const float3 D, const float tmax, const bool anyHit )
{
	return disp_trace_o( m, O, D, tmax, anyHit, 0, 0, 0, 0 );
}
// Any hit for a shadow ray that starts on the surface (BVH_Displaced::IsOccluded with origin). origin: as
// BVH_Displaced::ShadowOrigin fills it on the host: (base triangle of its primary hit, leaf square | threshold << 24),
// for this very ray (O after its offset from the hit point, D); for another ray the skip is not conservative. On the
// GPU, disp_shadow_origin computes it.
// Same result as disp_trace( .., true ); cells of the origin's chain whose slope byte is below the threshold are not entered.
// Not a default: with shadow rays only from surfaces that face the light, disp_trace is usually faster, on AMD and NVIDIA.
// origin.y = ~0: the ray hits its origin micro-triangle, occluded without a walk (w = the face, t = 0).
float4 disp_trace_origin( const DispMesh* m, const float3 O, const float3 D, const float tmax, const uint2 origin )
{
	if (origin.y == ~0u) return (float4)( 0, 0, 0, as_float( origin.x ) );
	const uint sq = origin.y & 0xffffffu;
	return disp_trace_o( m, O, D, tmax, true, origin.x, sq >> DISP_TREE_L, sq & (DISP_N - 1), origin.y >> 24 );
}
// BVH_Displaced::ShadowOrigin on the GPU, for shadow rays made on the GPU (a shading kernel, or a kernel that traces
// both rays): face and micro are the primary hit's base triangle and micro-triangle (disp_hit_micro), O, D and tmax the
// shadow ray as traced. In floats with wider margins than the host's double version (its threshold is mostly the same
// or lower; the host's is 0 where the ray cannot clear the chain's finest cell, which skips the same cells).
// o: the origin micro-triangle at O's (x, y) in the face's frame (clamped into it); the ray clears a slope byte c when
// c < 255 k / (1 + k), k the smaller of its own steepness |dz| / |(dx, dy)| and that of O - o (z on the ray's side).
// (face, ~0): the ray hits the origin micro-triangle before tmax, inside it by a margin (as the host's):
// occluded, disp_trace_origin does not walk. tmax 0: no such test.
uint2 disp_shadow_origin( const DispMesh* m, const uint face, const uint micro, const float3 O, const float3 D, const float tmax )
{
	uint oT = 0;
	const uint sq = micro >> 1;
	if (face < DISP_FACES)
	{
		const uint i = sq >> DISP_TREE_L, j = sq & (DISP_N - 1);
		const global float4* fr = DISP_FACE( m, face );
		const float3 DA = fr[0].xyz, DEi = fr[1].xyz, DEj = fr[2].xyz;
		const bool up = micro & 1;
		const float3 v0 = disp_leaf_vertex( m, face, up ? i + 1 : i, j, DA, DEi, DEj );
		const float3 v1 = disp_leaf_vertex( m, face, i + 1, up ? j + 1 : j, DA, DEi, DEj ), v2 = disp_leaf_vertex( m, face, i, j + 1, DA, DEi, DEj );
		float3 lO, lrD, lD;
		disp_face_ray( m, face, O, D, &lO, &lrD DISP_LD_ARG ); // DISP_SLAB: also writes lD
#ifndef DISP_SLAB
		lD = disp_face_dir( m, face, D );
#endif
		const float3 e1 = v1 - v0, e2 = v2 - v0;
		{ // the ray hits its origin micro-triangle (BVH_Displaced::SlopeThreshold's ORIGIN_HIT, same margins)
			const float3 n = disp_cross( e1, e2 ), w = lO - v0;
			const float nn = disp_dot( n, n ), nd = disp_dot( n, lD ), hO = disp_dot( n, w ), t = nd != 0 ? -hO / nd : -1;
			if (nn > 0 && fabs( nd ) >= 1e-2f * sqrt( nn * disp_dot( lD, lD ) ) && fabs( hO ) >= 1e-5f * (1 + length( lO )) * sqrt( nn ) &&
				t > 0 && t < tmax * (1 - 1e-4f))
			{
				const float3 p = w + t * lD; // the hit point - v0
				const float bu = disp_dot( disp_cross( p, e2 ), n ) / nn, bv = disp_dot( disp_cross( e1, p ), n ) / nn;
				if (bu >= 1e-3f && bv >= 1e-3f && 1 - bu - bv >= 1e-3f) return (uint2)( face, ~0u );
			}
		}
#ifndef DISP_EXACT_BOXES
		const float det = e1.x * e2.y - e1.y * e2.x;
		float u = det != 0 ? ((lO.x - v0.x) * e2.y - (lO.y - v0.y) * e2.x) / det : 0, v = det != 0 ? (e1.x * (lO.y - v0.y) - e1.y * (lO.x - v0.x)) / det : 0;
		u = fmax( u, 0.0f ), v = fmax( v, 0.0f );
		if (u + v > 1) { const float w = u + v; u /= w, v /= w; }
		const float3 e = lO - (v0 + u * e1 + v * e2);
		const float sg = lD.z >= 0 ? 1.0f : -1.0f, dxy = length( lD.xy ), exy = length( e.xy ), mrg = sg * e.z - 1e-3f * length( e );
		float k = dxy > 0 ? (sg * lD.z) / (dxy * 1.001f) : 1e30f;
		if (exy > 0) k = fmin( k, mrg / exy );
		if (mrg > 0 && k > 0) oT = (uint)min( ceil( 255.0f * (k / (1 + k)) * 0.999f ), 255.0f );
#endif
	}
	return (uint2)( face, (sq & 0xffffffu) | (oT << 24) );
}

// The micro-triangle id of a hit (BVH_Displaced::HitMicro)
uint disp_hit_micro( const DispMesh* m, const float4 hit )
{
	const int n = (int)DISP_N;
	const float x = hit.y * n, y = hit.z * n;
	int i = max( min( (int)floor( x ), n - 1 ), 0 ), j = max( min( (int)floor( y ), n - 1 ), 0 );
	while (i + j > n - 1) { if (i > j) i--; else j--; }
	const bool down = (x - i) + (y - j) > 1 && i + j + 1 < n;
	return 2 * (uint)(i * n + j) + (down ? 1 : 0);
}
// A shadow ray from a primary hit (disp_trace's (t, u, v, base triangle); a miss: no origin), as BVH_Displaced::IsOccluded(
// shadowRay, primaryRay). O and D: the shadow ray as traced. One disp_trace_o: a miss gets threshold 0, which skips nothing.
// See disp_trace_origin: usually disp_trace( .., true ) is the better choice.
float4 disp_trace_shadow( const DispMesh* m, const float4 hit, const float3 O, const float3 D, const float tmax )
{
	return disp_trace_origin( m, O, D, tmax, disp_shadow_origin( m, as_uint( hit.w ), disp_hit_micro( m, hit ), O, D, tmax ) );
}
// Nearest hit for a ray leaving a primary hit (reflection etc.), as BVH_Displaced::Intersect( ray, primaryRay ): the
// origin as in disp_trace_shadow. Same result as disp_trace( .., false ).
float4 disp_trace_from( const DispMesh* m, const float4 hit, const float3 O, const float3 D, const float tmax )
{
	const uint2 o = disp_shadow_origin( m, as_uint( hit.w ), disp_hit_micro( m, hit ), O, D, 0 ); // tmax 0: no origin-hit test
	const uint sq = o.y & 0xffffffu;
	return disp_trace_o( m, O, D, tmax, false, o.x, sq >> DISP_TREE_L, sq & (DISP_N - 1), o.y >> 24 );
}
// The unit normal of the micro-triangle at a hit, turned to face the ray (BVH_Displaced::GetNormal)
float3 disp_normal( const DispMesh* m, const float4 hit, const float3 D )
{
	float3 v0, v1, v2;
	disp_micro_triangle( m, as_uint( hit.w ), disp_hit_micro( m, hit ), &v0, &v1, &v2 );
	const float3 N = disp_normalize( disp_cross( v1 - v0, v2 - v0 ) );
	return disp_dot( N, D ) > 0 ? N * -1.0f : N;
}
// The smoothed normal at a hit (BVH_Displaced::GetShadingNormal): normalize( N_i + |N_i| (n_m - n_0) ), n_m the
// micro-triangle's normal, n_0 that of the same micro-triangle at height 0, N_i the blend of the corner normals
float3 disp_shading_normal( const DispMesh* m, const float4 hit, const float3 D )
{
	const uint f = as_uint( hit.w ), c = f * 3, id = disp_hit_micro( m, hit );
	uint g[6];
	disp_micro_grid( m, id, g );
	float3 v0, v1, v2, p0, p1, p2, d;
	float2 uv;
	disp_micro_triangle( m, f, id, &v0, &v1, &v2 );
#ifdef DISP_CURVED // on the curved base (BVH_Displaced::BasePoint)
	disp_frame( m, f, g[0], g[1], &p0, &d, &uv ), p0 += disp_curve( m, f, g[0], g[1] ) * d;
	disp_frame( m, f, g[2], g[3], &p1, &d, &uv ), p1 += disp_curve( m, f, g[2], g[3] ) * d;
	disp_frame( m, f, g[4], g[5], &p2, &d, &uv ), p2 += disp_curve( m, f, g[4], g[5] ) * d;
#else
	disp_frame( m, f, g[0], g[1], &p0, &d, &uv ), disp_frame( m, f, g[2], g[3], &p1, &d, &uv ), disp_frame( m, f, g[4], g[5], &p2, &d, &uv );
#endif
	float3 Nm = disp_normalize( disp_cross( v1 - v0, v2 - v0 ) ), N0 = disp_normalize( disp_cross( p1 - p0, p2 - p0 ) );
	const float b0 = 1 - hit.y - hit.z;
	const float3 Ni = disp_normalize( disp_dir( m, c ) ) * b0 + disp_normalize( disp_dir( m, c + 1 ) ) * hit.y + disp_normalize( disp_dir( m, c + 2 ) ) * hit.z;
	const float li = sqrt( disp_dot( Ni, Ni ) );
	if (li == 0) return disp_dot( Nm, D ) > 0 ? Nm * -1.0f : Nm; // opposing corner normals: the micro-triangle's
	if (disp_dot( Ni, N0 ) < 0) Nm = Nm * -1.0f, N0 = N0 * -1.0f; // the corner normals' side of the face
	const float3 Ns = disp_normalize( Ni + (Nm - N0) * li );
	return disp_dot( Nm, D ) > 0 ? Ns * -1.0f : Ns;
}

#ifndef DISP_MIXED
// Batch entry points, packed rays: rays[2 i] = (O, tmax), rays[2 i + 1] = (D, 0).
// Nearest: hits[i] = (t, u, v, base triangle as uint; ~0 on a miss). Any hit: occluded[i] = 1 or 0.
void kernel batch_displaced( global const float4* nodes, global const uint* faceList, global const float4* corners, global const float4* faces,
	global const uint* boxes, global const float* map, global const uint* meta, global const float4* rays, global float4* hits, const uint count )
{
	const uint i = get_global_id( 0 );
	if (i >= count) return;
	const DispMesh m = disp_mesh( nodes, faceList, corners, faces, boxes, map, meta );
	const float4 O4 = rays[2 * i], D4 = rays[2 * i + 1];
	hits[i] = disp_trace( &m, O4.xyz, D4.xyz, O4.w, false );
}
// Any hit with origins: origins[i] from BVH_Displaced::ShadowOrigin (disp_trace_origin); (~0, 0): none. Same result as
// batch_displaced_any.
void kernel batch_displaced_any_origin( global const float4* nodes, global const uint* faceList, global const float4* corners, global const float4* faces,
	global const uint* boxes, global const float* map, global const uint* meta, global const float4* rays, global const uint2* origins, global uint* occluded, const uint count )
{
	const uint i = get_global_id( 0 );
	if (i >= count) return;
	const DispMesh m = disp_mesh( nodes, faceList, corners, faces, boxes, map, meta );
	const float4 O4 = rays[2 * i], D4 = rays[2 * i + 1];
	const uint2 o = origins[i];
	occluded[i] = as_uint( disp_trace_origin( &m, O4.xyz, D4.xyz, O4.w, o ).w ) != ~0u ? 1 : 0;
}
// Any hit for shadow rays made on the host from primary hits: hits[i] as batch_displaced wrote it for shadow ray i's
// primary ray; the origin is computed here (disp_trace_shadow). Same result as batch_displaced_any.
void kernel batch_displaced_any_hit( global const float4* nodes, global const uint* faceList, global const float4* corners, global const float4* faces,
	global const uint* boxes, global const float* map, global const uint* meta, global const float4* rays, global const float4* hits, global uint* occluded, const uint count )
{
	const uint i = get_global_id( 0 );
	if (i >= count) return;
	const DispMesh m = disp_mesh( nodes, faceList, corners, faces, boxes, map, meta );
	const float4 O4 = rays[2 * i], D4 = rays[2 * i + 1];
	occluded[i] = as_uint( disp_trace_shadow( &m, hits[i], O4.xyz, D4.xyz, O4.w ).w ) != ~0u ? 1 : 0;
}
// Nearest hit for rays made on the host from primary hits: primary[i] as batch_displaced wrote it for ray i's primary
// ray (disp_trace_from). Same result as batch_displaced.
void kernel batch_displaced_from( global const float4* nodes, global const uint* faceList, global const float4* corners, global const float4* faces,
	global const uint* boxes, global const float* map, global const uint* meta, global const float4* rays, global const float4* primary, global float4* hits, const uint count )
{
	const uint i = get_global_id( 0 );
	if (i >= count) return;
	const DispMesh m = disp_mesh( nodes, faceList, corners, faces, boxes, map, meta );
	const float4 O4 = rays[2 * i], D4 = rays[2 * i + 1];
	hits[i] = disp_trace_from( &m, primary[i], O4.xyz, D4.xyz, O4.w );
}
void kernel batch_displaced_any( global const float4* nodes, global const uint* faceList, global const float4* corners, global const float4* faces,
	global const uint* boxes, global const float* map, global const uint* meta, global const float4* rays, global uint* occluded, const uint count )
{
	const uint i = get_global_id( 0 );
	if (i >= count) return;
	const DispMesh m = disp_mesh( nodes, faceList, corners, faces, boxes, map, meta );
	const float4 O4 = rays[2 * i], D4 = rays[2 * i + 1];
	occluded[i] = as_uint( disp_trace( &m, O4.xyz, D4.xyz, O4.w, true ).w ) != ~0u ? 1 : 0;
}
#endif // DISP_MIXED
