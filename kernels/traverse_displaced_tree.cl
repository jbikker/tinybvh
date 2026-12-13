// BVH_Displaced as a plain BVH (albert-040, research; RUBEN's plan, board/plans/displacement-500-ruben.md). Below
// each base face, the 1:4 subdivision of its micro-grid is a complete 4-ary tree; each node's box holds its
// sub-triangle's own micro-vertices. One 4-wide loop walks the base tree and these implicit trees; a leaf is a
// sub-triangle of side DISP_TREE_LEAF whose micro-triangles are generated and tested as kernels/traverse_displaced.cl
// does (the same vertices, the same test, so the same hits). No prism clip, path, walk, margin or split patch.
//
// Use: append this file to kernels/traverse_displaced.cl (it uses its mesh, vertex and triangle code); disp_trace
// then means disp_trace_tree. Build options:
//   -DDISP_TREE_LEAF=1, 2 or 4 (the leaf sub-triangle's side in micro-cells; 1, one micro-triangle per leaf, is a
//   probe), -DDISP_TREE_L=<Level() - log2(DISP_TREE_LEAF)> (the levels of internal nodes), -DDISP_TREE_Q8 for the
//   8-bit boxes, and optionally -DDISP_BAKED.
// The data is tools/research/disptree.h's (RUBEN, ruben-040, BuildDispTree; the layout agreed for ruben-040 /
// albert-040):
// - Sub-triangles: up (i0, j0, S) has the corners (i0, j0), (i0 + S, j0), (i0, j0 + S); down (i0, j0, S) has
//   (i0 + S, j0), (i0, j0 + S), (i0 + S, j0 + S). With h = S / 2, the children of up (i0, j0, S) are up (i0, j0, h),
//   up (i0 + h, j0, h), up (i0, j0 + h, h), down (i0, j0, h); of down (i0, j0, S): down (i0 + h, j0, h), down (i0,
//   j0 + h, h), down (i0 + h, j0 + h, h), up (i0 + h, j0 + h, h). The root is up (0, 0, n). Heap order: node m's
//   children are 4m + 1 .. 4m + 4; the internal nodes are m < R = (4^L - 1) / 3, their children at level L the leaves.
// - nodes, primIdx: DispTree::baseNodes, the whole-face build's 4-wide tree with its boxes refit to the faces' root
//   boxes, and that build's GetPatches() (every patch is a face).
// - hulls: per face f and internal node m, the boxes of m's four children. The float format: 6 float4 at
//   (f R + m) * 6, in BVH_Displaced::Node's box order (xmin[4], xmax[4], ymin[4], ymax[4], zmin[4], zmax[4]). The
//   8-bit format: 6 uints at (f R + m) * 6, the planes xlo, xhi, ylo, yhi, zlo, zhi; byte c is child c's value in
//   the node's frame.
// - faces: DispTree::subPacked (per heap index: down | i0 << 1 | j0 << 14 | level << 27; the same for every face),
//   padded to whole float4s; then per face 7 float4: the root box's lo and hi (xyz, w 0) and the 20 frame floats (the
//   lo map's A, Ei, Ej, the hi map's A, Ei, Ej, eps, 0).
// Hit: as disp_trace, (t, u, v, base triangle).
//
// The zero tree (albert-041, the layout agreed with RUBEN for ruben-041: albert-041-layout-proposal.md v1 + A1),
// -DDISP_TREE_CUT=k: only the internal nodes m < Rs = (4^(L - k) - 1) / 3 are stored (records at (f Rs + m) * 6,
// same formats); a node Rs <= m < R computes its children's boxes (disp_zero_boxes) from 7 more float4 per face record
// (the zframe, after the 7 above: (PA, hlo), (PEi, hhi), (PEj, UA.x), (DA, UA.y), (DEi, UEi.x), (DEj, UEi.y),
// (UEj.x, UEj.y, 0, 0): the position, direction and uv maps over the micro-grid and the face's micro-vertex height
// range) and each child's height range. k = L: nothing stored below the faces' root boxes. The height range, with
// -DDISP_TREE_RANGE=0 (default): from the min-max mips over the child's uv rectangle, widened one texel each side
// (disp_zero_mip_ranges; A2: 1/64 texel instead); =1: 2 bytes per node (lo, hi) relative to its parent's range, the table of uchar2 per face
// and heap index m >= T0 = max(Rs, 1) at byte DISP_TREE_RANGES * 8 of hulls (after the stored records); a stored node
// and the root of a full zero tree have the face's range; a computed node's children's ranges ride on the stack.
// Every range is clamped to the face's range (A1) before it is used or passed down.

#pragma OPENCL FP_CONTRACT OFF

#ifndef DISP_TREE_LEAF
#define DISP_TREE_LEAF 2
#endif
#ifndef DISP_TREE_L
#error "traverse_displaced_tree.cl: define DISP_TREE_L (Level() - log2(DISP_TREE_LEAF))"
#endif
#define DISP_TREE_R ((((uint)1 << (2 * DISP_TREE_L)) - 1) / 3) // internal nodes per face
#define DISP_TREE_HEAP ((((uint)1 << (2 * DISP_TREE_L + 2)) - 1) / 3) // internal nodes and leaves per face
#ifndef DISP_TREE_CUT
#define DISP_TREE_CUT 0
#endif
#ifndef DISP_TREE_RANGE
#define DISP_TREE_RANGE 0
#endif
#define DISP_TREE_RS ((((uint)1 << (2 * (DISP_TREE_L - DISP_TREE_CUT))) - 1) / 3) // stored internal nodes per face
#define DISP_TREE_T0 (DISP_TREE_RS > 0 ? DISP_TREE_RS : 1u) // the first heap index with a 2-byte range
#define DISP_TREE_FSTRIDE (DISP_TREE_CUT > 0 ? 14 : 7) // float4 per face record
#if DISP_TREE_CUT > 0 && DISP_TREE_RANGE == 1
#define DISP_TREE_R16
#ifndef DISP_TREE_RANGES
#error "traverse_displaced_tree.cl: define DISP_TREE_RANGES (the 2-byte table's offset in hulls, in 8-byte units)"
#endif
#endif
#define DISP_TREE_FACE( m, f ) ((const global float4*)(m)->faces + (DISP_TREE_HEAP + 3) / 4 + (size_t)(f) * DISP_TREE_FSTRIDE)
#ifndef DISP_TREE_STACK
#define DISP_TREE_STACK 96 // 3 entries per level of the base tree and of the implicit tree, and a base leaf's faces (dispgpu checks)
#endif
// a stack entry: kind in bits 62..63; a base node or a base leaf (BVH_Displaced::Node's child reference) in bits
// 0..31; or a face in bits 32..61 and a heap index in bits 0..31
#define DISP_K_BASE 0u
#define DISP_K_LEAF 1u
#define DISP_K_NODE 2u
#define DISP_K_SUB 3u
#define DISP_REF( kind, hi, lo ) (((ulong)(kind) << 62) | ((ulong)(hi) << 32) | (ulong)(lo))

// A box's entry distance if the ray enters it before tmax, else DISP_BIG (the node test's slab test, one box)
float disp_tree_box( const float4 lo, const float4 hi, const float3 O, const float3 rD, const float tmax )
{
	const float x0 = (lo.x - O.x) * rD.x, x1 = (hi.x - O.x) * rD.x;
	const float y0 = (lo.y - O.y) * rD.y, y1 = (hi.y - O.y) * rD.y;
	const float z0 = (lo.z - O.z) * rD.z, z1 = (hi.z - O.z) * rD.z;
	const float tn = fmax( fmax( fmin( x0, x1 ), fmin( y0, y1 ) ), fmax( fmin( z0, z1 ), 0.0f ) );
	const float tf = fmin( fmin( fmax( x0, x1 ), fmax( y0, y1 ) ), fmax( z0, z1 ) );
	return (tn <= tf && tn < tmax) ? tn : DISP_BIG;
}

// The 8-bit format: one axis of a node's frame, (lo, hi): over the face's lo and hi maps (k = 0, 1), the extent of
// the sub-triangle's corners Q = A + i0 Ei + j0 Ej, plus u = S Ei and v = S Ej (up: Q, Q + u, Q + v; down: Q + u,
// Q + v, Q + u + v). The float operations of disptree::Frame, in its order.
float2 disp_tree_frame_axis( const global float* fr, const int a, const float fi, const float fj, const float fs, const bool up )
{
	float mn = DISP_BIG, mx = -DISP_BIG;
	for (int k = 0; k < 2; k++)
	{
		const float A = fr[k * 9 + a], Ei = fr[k * 9 + 3 + a], Ej = fr[k * 9 + 6 + a];
		const float Q = A + fi * Ei + fj * Ej, u = fs * Ei, v = fs * Ej;
		float l, h;
		if (up) l = fmin( 0.0f, fmin( u, v ) ), h = fmax( 0.0f, fmax( u, v ) );
		else { const float w = u + v; l = fmin( u, fmin( v, w ) ), h = fmax( u, fmax( v, w ) ); }
		mn = fmin( mn, Q + l ), mx = fmax( mx, Q + h );
	}
	return (float2)( mn, mx );
}
// The 8-bit format: the boxes of face f's internal node hm's four children, in the float format's order (b[0] xmin
// of children 0..3, b[1] xmax, b[2] ymin, ..., b[5] zmax). Child c's box, per axis: frame lo + q (frame extent / 255)
// - eps, frame lo + q' (frame extent / 255) + eps (disptree::Dequantize, in its order).
void disp_tree_q8_boxes( const DispMesh* m, const uint f, const uint hm, float4* b )
{
	const uint s = as_uint( m->faces[hm] );
	const float fi = (float)((s >> 1) & 0x1fffu), fj = (float)((s >> 14) & 0x1fffu), fs = (float)(m->n >> (s >> 27));
	const bool up = (s & 1) == 0;
	const global float* fr = (const global float*)(DISP_TREE_FACE( m, f ) + 2);
	const global uint* q = (const global uint*)m->hulls + ((size_t)f * DISP_TREE_RS + hm) * 6;
	const uint2 qx = vload2( 0, q ), qy = vload2( 1, q ), qz = vload2( 2, q );
	const float eps = fr[18];
	const float2 fx = disp_tree_frame_axis( fr, 0, fi, fj, fs, up ), fy = disp_tree_frame_axis( fr, 1, fi, fj, fs, up );
	const float2 fz = disp_tree_frame_axis( fr, 2, fi, fj, fs, up );
	const float sx = (fx.y - fx.x) * (1.0f / 255.0f), sy = (fy.y - fy.x) * (1.0f / 255.0f), sz = (fz.y - fz.x) * (1.0f / 255.0f);
	b[0] = (float4)( fx.x ) + convert_float4( as_uchar4( qx.x ) ) * sx - (float4)( eps );
	b[1] = (float4)( fx.x ) + convert_float4( as_uchar4( qx.y ) ) * sx + (float4)( eps );
	b[2] = (float4)( fy.x ) + convert_float4( as_uchar4( qy.x ) ) * sy - (float4)( eps );
	b[3] = (float4)( fy.x ) + convert_float4( as_uchar4( qy.y ) ) * sy + (float4)( eps );
	b[4] = (float4)( fz.x ) + convert_float4( as_uchar4( qz.x ) ) * sz - (float4)( eps );
	b[5] = (float4)( fz.x ) + convert_float4( as_uchar4( qz.y ) ) * sz + (float4)( eps );
}

#if DISP_TREE_CUT > 0
// ---- the zero tree (albert-041) --------------------------------------------------------------------------------------
#define DISP_ZC( v, a ) ((a) == 0 ? (v).x : ((a) == 1 ? (v).y : (v).z))
// A computed node's six lattice points (corners and edge midpoints), numbered so that both node kinds have the
// children c0 = {0, 1, 3}, c1 = {1, 2, 4}, c2 = {3, 4, 5}, c3 = {1, 3, 4} (the agreed point sets; only the labels of
// a down node's points differ from the proposal's, which leaves every child's six values the same). As (di, dj) from
// (i0, j0), s = S / 2: up: (0, 0), (s, 0), (S, 0), (0, s), (s, s), (0, S); down: (S, 0), (s, s), (0, S), (S, s),
// (s, S), (S, S).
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
// The four children's boxes (the float format's order) from the lattice and the children's height ranges [hl, hh]:
// per axis P = (PA + fi PEi) + fj PEj and D likewise at each point; per child the six values P + hl D, P + hh D of its
// three points; min - eps, max + eps.
void disp_zero_boxes( const DispMesh* m, const uint f, const uint sub, const float4 hl, const float4 hh, float4* b )
{
	const global float4* z = DISP_TREE_FACE( m, f ) + 7;
	const float eps = ((const global float*)(DISP_TREE_FACE( m, f ) + 2))[18];
	float fi[6], fj[6];
	disp_zero_lattice( sub, m->n, fi, fj );
#pragma unroll
	for (int a = 0; a < 3; a++)
	{
		const float PA = DISP_ZC( z[0], a ), PEi = DISP_ZC( z[1], a ), PEj = DISP_ZC( z[2], a );
		const float DA = DISP_ZC( z[3], a ), DEi = DISP_ZC( z[4], a ), DEj = DISP_ZC( z[5], a );
		float P[6], Dv[6];
#pragma unroll
		for (int x = 0; x < 6; x++) P[x] = (PA + fi[x] * PEi) + fj[x] * PEj, Dv[x] = (DA + fi[x] * DEi) + fj[x] * DEj;
#define DISP_ZBOX( c, p, q, r, LO, HI ) { \
			const float l = DISP_ZC4( hl, c ), u = DISP_ZC4( hh, c ); \
			const float a0 = P[p] + l * Dv[p], a1 = P[q] + l * Dv[q], a2 = P[r] + l * Dv[r]; \
			const float a3 = P[p] + u * Dv[p], a4 = P[q] + u * Dv[q], a5 = P[r] + u * Dv[r]; \
			LO = fmin( fmin( fmin( a0, a1 ), fmin( a2, a3 ) ), fmin( a4, a5 ) ) - eps; \
			HI = fmax( fmax( fmax( a0, a1 ), fmax( a2, a3 ) ), fmax( a4, a5 ) ) + eps; }
#define DISP_ZC4( v, c ) ((c) == 0 ? (v).x : ((c) == 1 ? (v).y : ((c) == 2 ? (v).z : (v).w)))
		float4 lo, hi;
		DISP_ZBOX( 0, 0, 1, 3, lo.x, hi.x ) DISP_ZBOX( 1, 1, 2, 4, lo.y, hi.y ) DISP_ZBOX( 2, 3, 4, 5, lo.z, hi.z ) DISP_ZBOX( 3, 1, 3, 4, lo.w, hi.w )
#undef DISP_ZBOX
		b[2 * a] = lo, b[2 * a + 1] = hi;
	}
}
// A1: a range clamped to the face's micro-vertex height range (zframe floats 3 and 7)
void disp_zero_clamp( const global float4* z, float4* hl, float4* hh )
{
	*hl = fmax( *hl, (float4)( z[0].w ) ), * hh = fmin( *hh, (float4)( z[1].w ) );
}
#ifdef DISP_TREE_R16
// 2-byte ranges: the four children of node c0 / 4 (heap indices c0 .. c0 + 3) relative to their parent's range pr
void disp_zero_r16( const DispMesh* m, const uint f, const uint c0, const float2 pr, float4* hl, float4* hh )
{
	const global uchar* t = (const global uchar*)m->hulls + (size_t)(DISP_TREE_RANGES) * 8;
	const uchar8 q = vload8( 0, t + ((size_t)f * (DISP_TREE_HEAP - DISP_TREE_T0) + (c0 - DISP_TREE_T0)) * 2 );
	const float step = (pr.y - pr.x) * (1.0f / 255.0f);
	*hl = (float4)( pr.x ) + convert_float4( q.even ) * step, * hh = (float4)( pr.x ) + convert_float4( q.odd ) * step;
	disp_zero_clamp( DISP_TREE_FACE( m, f ) + 7, hl, hh );
}
// A computed node's own range: the face's at the root of a full zero tree; its own 2 bytes against the face's range at
// the cut level; else the range its parent decoded (carried on the stack)
float2 disp_zero_own( const DispMesh* m, const uint f, const uint hm, const float2 carried )
{
	const global float4* z = DISP_TREE_FACE( m, f ) + 7;
	const float2 face = (float2)( z[0].w, z[1].w );
	if (hm == 0) return face;
	if (hm >= 4 * DISP_TREE_RS + 1) return carried;
	const global uchar* t = (const global uchar*)m->hulls + (size_t)(DISP_TREE_RANGES) * 8;
	const uchar2 q = vload2( 0, t + ((size_t)f * (DISP_TREE_HEAP - DISP_TREE_T0) + (hm - DISP_TREE_T0)) * 2 );
	const float step = (face.y - face.x) * (1.0f / 255.0f);
	float4 l = (float4)( face.x + (float)q.x * step ), h = (float4)( face.x + (float)q.y * step );
	disp_zero_clamp( z, &l, &h );
	return (float2)( l.x, h.x );
}
#else
// The height range (after scale and offset) of the bilinear surface over a uv rectangle: the texels the bilinear
// fetches read, with 1/64 texel of slack each side for the ulps between the lattice uv and the micro-vertex uv (A2,
// RUBEN; v1 widened by one texel: -DDISP_TREE_MIP_V1)
void disp_zero_range( const DispMesh* m, const float u0, const float u1, const float v0, const float v1, float* hlo, float* hhi )
{
#ifdef DISP_TREE_MIP_V1
	const int x0 = (int)floor( u0 * (float)m->mapW - 0.5f ) - 1, x1 = (int)floor( u1 * (float)m->mapW - 0.5f ) + 2;
	const int y0 = (int)floor( v0 * (float)m->mapH - 0.5f ) - 1, y1 = (int)floor( v1 * (float)m->mapH - 0.5f ) + 2;
#else
	const int x0 = (int)floor( u0 * (float)m->mapW - 0.515625f ), x1 = (int)floor( u1 * (float)m->mapW - 0.484375f ) + 1;
	const int y0 = (int)floor( v0 * (float)m->mapH - 0.515625f ), y1 = (int)floor( v1 * (float)m->mapH - 0.484375f ) + 1;
#endif
	float lo = 1e30f, hi = -1e30f;
#ifdef DISP_TREE_MIPFAST
	// RUBEN's first proposal (albert-041 job 2): one level, the finest whose cells are at least as wide as the rect, so
	// that 2 x 2 cells cover it; wrapped by masks (power-of-two maps; a level's cell X covers texels X 2^L .. (X + 1)
	// 2^L - 1, and a level of width 1 covers the whole axis). Conservative like disp_range_rect, not always the same range.
	const int s = max( x1 - x0, y1 - y0 );
	const uint L = min( s <= 1 ? 0u : 32u - clz( (uint)(s - 1) ), m->mipLevels - 1 );
	const int xa = x0 >= 0 ? x0 >> L : ~((~x0) >> L), ya = y0 >= 0 ? y0 >> L : ~((~y0) >> L); // floor division
	const uint wm = disp_mip_w( m, L ) - 1, hm = disp_mip_h( m, L ) - 1, w = wm + 1;
	const uint ax = (uint)xa & wm, bx = (uint)(xa + 1) & wm, ay = ((uint)ya & hm) * w, by = ((uint)(ya + 1) & hm) * w;
	if (L == 0)
	{
		const float t0 = m->map[ax + ay], t1 = m->map[bx + ay], t2 = m->map[ax + by], t3 = m->map[bx + by];
		lo = fmin( fmin( t0, t1 ), fmin( t2, t3 ) ), hi = fmax( fmax( t0, t1 ), fmax( t2, t3 ) );
	}
	else
	{
		const global float* p = m->map + disp_mip_offset( m, L );
		const float2 e0 = vload2( ax + ay, p ), e1 = vload2( bx + ay, p ), e2 = vload2( ax + by, p ), e3 = vload2( bx + by, p );
		lo = fmin( fmin( e0.x, e1.x ), fmin( e2.x, e3.x ) ), hi = fmax( fmax( e0.y, e1.y ), fmax( e2.y, e3.y ) );
	}
#else
	int xs[2], xe[2], ys[2], ye[2], nx, ny;
	disp_wrap_axis( x0, x1, (int)m->mapW, xs, xe, &nx ), disp_wrap_axis( y0, y1, (int)m->mapH, ys, ye, &ny );
	for (int a = 0; a < nx; a++) for (int b = 0; b < ny; b++) disp_range_rect( m, xs[a], xe[a], ys[b], ye[b], &lo, &hi );
#endif
	*hlo = m->offset + m->scale * lo, * hhi = m->offset + m->scale * hi;
	if (*hlo > *hhi) { const float t = *hlo; *hlo = *hhi, * hhi = t; }
}
// Mip ranges: the four children's from their uv rectangles (the uv map at the lattice points, (UA + fi UEi) + fj UEj)
void disp_zero_mip_ranges( const DispMesh* m, const uint f, const uint sub, float4* hl, float4* hh )
{
	const global float4* z = DISP_TREE_FACE( m, f ) + 7;
	const float UAx = z[2].w, UAy = z[3].w, UEix = z[4].w, UEiy = z[5].w, UEjx = z[6].x, UEjy = z[6].y;
	float fi[6], fj[6], U[6], V[6];
	disp_zero_lattice( sub, m->n, fi, fj );
#pragma unroll
	for (int x = 0; x < 6; x++) U[x] = (UAx + fi[x] * UEix) + fj[x] * UEjx, V[x] = (UAy + fi[x] * UEiy) + fj[x] * UEjy;
	float l0, h0, l1, h1, l2, h2, l3, h3;
#define DISP_ZRANGE( p, q, r, L, H ) disp_zero_range( m, fmin( fmin( U[p], U[q] ), U[r] ), fmax( fmax( U[p], U[q] ), U[r] ), \
		fmin( fmin( V[p], V[q] ), V[r] ), fmax( fmax( V[p], V[q] ), V[r] ), &L, &H );
	DISP_ZRANGE( 0, 1, 3, l0, h0 ) DISP_ZRANGE( 1, 2, 4, l1, h1 ) DISP_ZRANGE( 3, 4, 5, l2, h2 ) DISP_ZRANGE( 1, 3, 4, l3, h3 )
#undef DISP_ZRANGE
	*hl = (float4)( l0, l1, l2, l3 ), * hh = (float4)( h0, h1, h2, h3 );
	disp_zero_clamp( z, hl, hh );
}
#endif
#endif

// The micro-triangles of face f's leaf hm, cell by cell (disp_test_cell: the class's vertices and test; sides 2 and 4
// have faster paths, -DDISP_TREE_CELLS turns them off). In an up sub-triangle of side s, cell (i0 + a, j0 + b) holds
// the up micro-triangle where a + b < s and the down one where a + b + 1 < s; in a down sub-triangle, the down one
// where a + b + 1 >= s and the up one where a + b >= s.
bool disp_tree_leaf( const DispMesh* m, const uint f, const uint hm, const float3 O, const float3 D, const bool anyHit, float4* h )
{
	const uint s = as_uint( m->faces[hm] ), i0 = (s >> 1) & 0x1fffu, j0 = (s >> 14) & 0x1fffu;
	const bool up = (s & 1) == 0;
	bool found = false;
#if DISP_TREE_LEAF == 2 && !defined( DISP_TREE_CELLS )
	// side 2: the six micro-vertices once (disp_test_cell would evaluate ten); the same vertices in the same order per
	// micro-triangle, so the same hits. Up: cells (0,0) up and down, (1,0) up, (0,1) up; down: cells (1,0) down,
	// (0,1) down, (1,1) down and up (cell offsets from (i0, j0)).
	const uint n = m->n, id0 = 2 * (i0 * n + j0);
	if (up)
	{
		const float3 v00 = disp_micro_vertex( m, f, i0, j0 ), v10 = disp_micro_vertex( m, f, i0 + 1, j0 ), v01 = disp_micro_vertex( m, f, i0, j0 + 1 );
		const float3 v11 = disp_micro_vertex( m, f, i0 + 1, j0 + 1 ), v20 = disp_micro_vertex( m, f, i0 + 2, j0 ), v02 = disp_micro_vertex( m, f, i0, j0 + 2 );
		if (disp_test_tri( v00, v10, v01, id0, O, D, h )) { found = true; if (anyHit) return true; }
		if (disp_test_tri( v10, v11, v01, id0 + 1, O, D, h )) { found = true; if (anyHit) return true; }
		if (disp_test_tri( v10, v20, v11, id0 + 2 * n, O, D, h )) { found = true; if (anyHit) return true; }
		if (disp_test_tri( v01, v11, v02, id0 + 2, O, D, h )) found = true;
	}
	else
	{
		const float3 v20 = disp_micro_vertex( m, f, i0 + 2, j0 ), v11 = disp_micro_vertex( m, f, i0 + 1, j0 + 1 ), v02 = disp_micro_vertex( m, f, i0, j0 + 2 );
		const float3 v21 = disp_micro_vertex( m, f, i0 + 2, j0 + 1 ), v12 = disp_micro_vertex( m, f, i0 + 1, j0 + 2 ), v22 = disp_micro_vertex( m, f, i0 + 2, j0 + 2 );
		if (disp_test_tri( v20, v21, v11, id0 + 2 * n + 1, O, D, h )) { found = true; if (anyHit) return true; }
		if (disp_test_tri( v11, v12, v02, id0 + 3, O, D, h )) { found = true; if (anyHit) return true; }
		if (disp_test_tri( v21, v22, v12, id0 + 2 * n + 3, O, D, h )) { found = true; if (anyHit) return true; }
		if (disp_test_tri( v11, v21, v12, id0 + 2 * n + 2, O, D, h )) found = true;
	}
	return found;
#elif DISP_TREE_LEAF == 4 && !defined( DISP_TREE_CELLS )
	// side 4: row by row (rows i0 + a and i0 + a + 1), each of the 15 micro-vertices once (disp_test_cell would
	// evaluate 34); per cell the up micro-triangle, then the down one, with the vertices in disp_test_cell's order
	const uint n = m->n;
	float3 lo[5], hi[5]; // the micro-vertices of rows a and a + 1, by column b
	if (up) // row a: columns 0 .. 4 - a; cells (a, b): up where a + b <= 3, down where a + b <= 2
	{
#pragma unroll
		for (uint b = 0; b <= 4; b++) lo[b] = disp_micro_vertex( m, f, i0, j0 + b );
#pragma unroll
		for (uint a = 0; a < 4; a++)
		{
#pragma unroll
			for (uint b = 0; b <= 3 - a; b++) hi[b] = disp_micro_vertex( m, f, i0 + a + 1, j0 + b );
			const uint id = 2 * ((i0 + a) * n + j0);
#pragma unroll
			for (uint b = 0; b <= 3 - a; b++)
			{
				if (disp_test_tri( lo[b], hi[b], lo[b + 1], id + 2 * b, O, D, h )) { found = true; if (anyHit) return true; }
				if (b + a <= 2 && disp_test_tri( hi[b], hi[b + 1], lo[b + 1], id + 2 * b + 1, O, D, h )) { found = true; if (anyHit) return true; }
			}
#pragma unroll
			for (uint b = 0; b <= 3 - a; b++) lo[b] = hi[b];
		}
	}
	else // row a: columns 4 - a .. 4; cells (a, b): up where a + b >= 4, down where a + b >= 3
	{
		lo[4] = disp_micro_vertex( m, f, i0, j0 + 4 );
#pragma unroll
		for (uint a = 0; a < 4; a++)
		{
#pragma unroll
			for (uint b = 3 - a; b <= 4; b++) hi[b] = disp_micro_vertex( m, f, i0 + a + 1, j0 + b );
			const uint id = 2 * ((i0 + a) * n + j0);
#pragma unroll
			for (uint b = 3 - a; b <= 3; b++)
			{
				if (b + a >= 4 && disp_test_tri( lo[b], hi[b], lo[b + 1], id + 2 * b, O, D, h )) { found = true; if (anyHit) return true; }
				if (disp_test_tri( hi[b], hi[b + 1], lo[b + 1], id + 2 * b + 1, O, D, h )) { found = true; if (anyHit) return true; }
			}
#pragma unroll
			for (uint b = 3 - a; b <= 4; b++) lo[b] = hi[b];
		}
	}
	return found;
#endif
	for (uint a = 0; a < DISP_TREE_LEAF; a++) for (uint b = 0; b < DISP_TREE_LEAF; b++)
	{
		const uint q = a + b;
		const bool tu = up ? q < DISP_TREE_LEAF : q >= DISP_TREE_LEAF, td = up ? q + 1 < DISP_TREE_LEAF : q + 1 >= DISP_TREE_LEAF;
		if (!tu && !td) continue;
		if (disp_test_cell( m, f, i0 + a, j0 + b, tu, td, O, D, anyHit, h ))
		{
			found = true;
			if (anyHit) return true;
		}
	}
	return found;
}

// Nearest hit (anyHit false) or any hit closer than tmax. Children whose boxes the ray enters before the nearest hit
// so far go on the stack farthest first; the nearest is visited next. A base leaf puts its faces' roots on the stack
// (with several faces, those whose root boxes the ray enters); an internal node's record holds its children's boxes;
// a leaf sub-triangle tests its micro-triangles.
float4 disp_trace_tree( const DispMesh* m, const float3 O, const float3 D, const float tmax, const bool anyHit )
{
	float4 h = (float4)( tmax, 0, 0, 0 ); // the nearest micro hit so far: (t, micro u, micro v, micro id)
	uint hf = ~0u; // and its face
	const float3 rD = (float3)( disp_rcp( D.x ), disp_rcp( D.y ), disp_rcp( D.z ) );
	ulong stackR[DISP_TREE_STACK];
	float stackT[DISP_TREE_STACK];
#ifdef DISP_TREE_R16
	float2 stackH[DISP_TREE_STACK], curH = (float2)( 0 ); // a computed node's height range, decoded by its parent
#endif
	uint sp = 0;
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
				const uint f = m->primIdx[2 * p];
				float t = curT; // one face: the leaf's box is its root box
				if (cnt > 1)
				{
					const global float4* fb = DISP_TREE_FACE( m, f );
					t = disp_tree_box( fb[0], fb[1], O, rD, h.x );
					if (t >= DISP_BIG) continue;
				}
				if (sp < DISP_TREE_STACK) stackR[sp] = DISP_REF( DISP_TREE_R ? DISP_K_NODE : DISP_K_SUB, f, 0 ), stackT[sp++] = t;
			}
		}
		else if (kind == DISP_K_SUB) // a leaf sub-triangle
		{
			if (disp_tree_leaf( m, hi, lo, O, D, anyHit, &h ))
			{
				hf = hi;
				if (anyHit) break;
			}
		}
		else // a node of the base tree or of a face's tree: its four children's boxes
		{
			float4 b[6];
			ulong r0, r1, r2, r3;
#ifdef DISP_TREE_R16
			float2 g0 = (float2)( 0 ), g1 = g0, g2 = g0, g3 = g0; // the children's ranges, for the stack
#endif
			uint4 valid;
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
#if DISP_TREE_CUT > 0
				if (lo >= DISP_TREE_RS) // a computed node (albert-041)
				{
					const uint sub = as_uint( m->faces[lo] );
					float4 hl, hh;
#ifdef DISP_TREE_R16
					disp_zero_r16( m, hi, 4 * lo + 1, disp_zero_own( m, hi, lo, curH ), &hl, &hh );
					g0 = (float2)( hl.x, hh.x ), g1 = (float2)( hl.y, hh.y ), g2 = (float2)( hl.z, hh.z ), g3 = (float2)( hl.w, hh.w );
#else
					disp_zero_mip_ranges( m, hi, sub, &hl, &hh );
#endif
					disp_zero_boxes( m, hi, sub, hl, hh, b );
				}
				else
#endif
				{
#ifdef DISP_TREE_Q8
					disp_tree_q8_boxes( m, hi, lo, b );
#else
					const global float4* n4 = m->hulls + ((size_t)hi * DISP_TREE_RS + lo) * 6;
					b[0] = n4[0], b[1] = n4[1], b[2] = n4[2], b[3] = n4[3], b[4] = n4[4], b[5] = n4[5];
#endif
				}
				const uint c0 = 4 * lo + 1, kind1 = c0 >= DISP_TREE_R ? DISP_K_SUB : DISP_K_NODE;
				valid = (uint4)( 1 );
				r0 = DISP_REF( kind1, hi, c0 ), r1 = DISP_REF( kind1, hi, c0 + 1 ), r2 = DISP_REF( kind1, hi, c0 + 2 ), r3 = DISP_REF( kind1, hi, c0 + 3 );
			}
			const float4 x0 = (b[0] - O.x) * rD.x, x1 = (b[1] - O.x) * rD.x;
			const float4 y0 = (b[2] - O.y) * rD.y, y1 = (b[3] - O.y) * rD.y;
			const float4 z0 = (b[4] - O.z) * rD.z, z1 = (b[5] - O.z) * rD.z;
			const float4 tn = fmax( fmax( fmin( x0, x1 ), fmin( y0, y1 ) ), fmax( fmin( z0, z1 ), (float4)( 0 ) ) );
			const float4 tf = fmin( fmin( fmax( x0, x1 ), fmax( y0, y1 ) ), fmax( z0, z1 ) );
			float t0 = (valid.x && tn.x <= tf.x && tn.x < h.x) ? tn.x : DISP_BIG, t1 = (valid.y && tn.y <= tf.y && tn.y < h.x) ? tn.y : DISP_BIG;
			float t2 = (valid.z && tn.z <= tf.z && tn.z < h.x) ? tn.z : DISP_BIG, t3 = (valid.w && tn.w <= tf.w && tn.w < h.x) ? tn.w : DISP_BIG;
#ifdef DISP_TREE_R16
#define DISP_TSWAP( a, b ) if (t##b < t##a) { const float t = t##a; t##a = t##b, t##b = t; const ulong r = r##a; r##a = r##b, r##b = r; const float2 g = g##a; g##a = g##b, g##b = g; }
#else
#define DISP_TSWAP( a, b ) if (t##b < t##a) { const float t = t##a; t##a = t##b, t##b = t; const ulong r = r##a; r##a = r##b, r##b = r; }
#endif
			DISP_TSWAP( 0, 1 ) DISP_TSWAP( 2, 3 ) DISP_TSWAP( 0, 2 ) DISP_TSWAP( 1, 3 ) DISP_TSWAP( 1, 2 )
#undef DISP_TSWAP
#ifdef DISP_TREE_LEAFNOW
			if (kind != DISP_K_BASE && 4 * lo + 1 >= DISP_TREE_R) // the children are leaves: tested now, nearest first
			{
				bool stop = false;
				for (int c = 0; c < 4 && !stop; c++)
				{
					const float tc = c == 0 ? t0 : (c == 1 ? t1 : (c == 2 ? t2 : t3));
					if (tc >= h.x) break; // and the farther ones
					const uint lc = (uint)(c == 0 ? r0 : (c == 1 ? r1 : (c == 2 ? r2 : r3)));
					if (disp_tree_leaf( m, hi, lc, O, D, anyHit, &h )) hf = hi, stop = anyHit;
				}
				if (stop) break;
			}
			else
#endif
			{
#ifdef DISP_TREE_R16
				if (t3 < DISP_BIG && sp < DISP_TREE_STACK) stackR[sp] = r3, stackH[sp] = g3, stackT[sp++] = t3;
				if (t2 < DISP_BIG && sp < DISP_TREE_STACK) stackR[sp] = r2, stackH[sp] = g2, stackT[sp++] = t2;
				if (t1 < DISP_BIG && sp < DISP_TREE_STACK) stackR[sp] = r1, stackH[sp] = g1, stackT[sp++] = t1;
				if (t0 < DISP_BIG) cur = r0, curH = g0, curT = t0, next = true;
#else
				if (t3 < DISP_BIG && sp < DISP_TREE_STACK) stackR[sp] = r3, stackT[sp++] = t3;
				if (t2 < DISP_BIG && sp < DISP_TREE_STACK) stackR[sp] = r2, stackT[sp++] = t2;
				if (t1 < DISP_BIG && sp < DISP_TREE_STACK) stackR[sp] = r1, stackT[sp++] = t1;
				if (t0 < DISP_BIG) cur = r0, curT = t0, next = true;
#endif
			}
		}
		if (next) continue;
		// pop the nearest waiting entry that starts before the nearest hit so far
		bool found = false;
		while (sp)
		{
			sp--;
#ifdef DISP_TREE_R16
			if (stackT[sp] < h.x) { cur = stackR[sp], curH = stackH[sp], curT = stackT[sp], found = true; break; }
#else
			if (stackT[sp] < h.x) { cur = stackR[sp], curT = stackT[sp], found = true; break; }
#endif
		}
		if (!found) break;
	}
	float4 hit = (float4)( tmax, 0, 0, as_float( ~0u ) );
	if (hf != ~0u) disp_set_hit( m, hf, h, &hit );
	return hit;
}
#define disp_trace disp_trace_tree

#pragma OPENCL FP_CONTRACT ON
