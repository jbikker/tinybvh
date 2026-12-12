// BVH_Displaced traversal (tinybvh::BVH_Displaced), in float: a 4-wide tree over the base triangles' prisms; per prism
// the hull clip, the ray's path through it in the prism's coordinates, the min-max walk over the height map, and the march
// over the micro-triangles near the path (a DDA on the path's chord, since albert-033). A port of the class's CPU
// code, with the path in float instead of double.
// Buffers, from the read-only accessors of BVH_Displaced:
// - nodes: GetNodes(), 7 float4 (112 bytes) per BVH_Displaced::Node: xmin[4], xmax[4], ymin[4], ymax[4], zmin[4],
//   zmax[4], child[4] (0: empty, bit 31: a leaf, patches - 1 in bits 27..30 and the first patch in bits 0..26; else
//   a node). Node 0 is the root.
// - primIdx: GetPatches(), 2 uints per BVH_Displaced::Patch (face, ij = i0 | j0 << 12 | sizeLog2 << 24), in leaf
//   order: a whole face (sizeLog2 = Level()) or the cells i0 <= i < i0 + 2^sizeLog2, j0 <= j < j0 + 2^sizeLog2.
// - corners: 3 float4 per corner c = 3 f + k: (GetCornerPositions()[c], GetCornerScales()[c]),
//   (GetCornerNormals()[c], 0), (GetCornerUVs()[c], 0, 0).
// - faces: GetFaces(), 22 floats (88 bytes) per base triangle.
// - hulls: GetHulls(), 5 float4 (80 bytes) per base triangle: (n, dlo), (dhi, 0, 0, 0), then three side planes
//   (m, w); a point x lies in the prism's hull where dlo <= n.x <= dhi and m.x <= w for each side (unused for a
//   degenerate triangle, which the clip tests against its box).
// - map: GetHeightMap(), MapFloats() floats (texels, then the (lo, hi) pairs of each mip level).
// - meta: 104 uints: MapWidth(), MapHeight(), MipLevels(), 1 << Level(), then as_uint of heightScale, heightOffset
//   and creaseCos, then skipping (0 or 1), then MipOffset( L ), MipWidth( L ), MipHeight( L ) for L < 32, 32 each.
// Hit: (t, u, v, base triangle as uint), u and v on the base triangle (as BVH_Displaced::Intersect); a miss leaves t
// at tmax and the triangle at ~0. disp_normal gives the micro-triangle's normal at a hit (BVH_Displaced::GetNormal).
// Precision: the micro-triangle test uses the CPU's floats in the CPU's order. Built without -cl-fast-relaxed-math
// and with -cl-fp32-correctly-rounded-divide-sqrt, a hit is the CPU's hit whenever the float path stays within the
// march's margin of the exact one; the march and the walk only decide which micro-triangles are tested. The
// march's margin has an empirical float slack (DISP_SLACK), checked against the tessellated surface (albert-033).
// The height map's sides are powers of two (BVH_Displaced::Build refuses others), so texel addressing wraps with masks.

#pragma OPENCL FP_CONTRACT OFF

#define DISP_STACK_SIZE 96 // 4-wide: 3 entries per level below the root and one more; enough for a depth of 31
#define DISP_BIG 1e30f
#define DISP_TINY 1e-30f
#define DISP_LINEAR 1e-6f // a quadratic whose c2 is this small, relative to its largest coefficient, is linear
#define DISP_PAD 1e-5f // the height slab's widening, relative to the path length
#define DISP_STEP 1e-6f // the smallest step along the path, relative to the path's tau range: float rounding
#define DISP_FACE_FLOATS 22

typedef struct
{
	global const float4* nodes;
	global const uint* primIdx;
	global const float4* corners;
	global const float* faces;
	global const float4* hulls;
	global const float* map;
	global const uint* meta;
	uint mapW, mapH, mipLevels, n; // n: micro-triangles per base triangle edge
	float scale, offset, creaseCos;
	uint skipping;
#ifdef DISP_COUNT_FACES
	global uint* count; // a research counter (albert-037): this ray's last face, face visits, face changes
#endif
} DispMesh;

// -DDISP_CONST_META=<the 104 meta values> (albert-037, TOM 3, a research build): the mesh's sizes and settings
// as compile-time constants instead of loads (the kernel is then built per mesh)
#ifdef DISP_CONST_META
constant uint disp_cmeta[104] = { DISP_CONST_META };
#define DISP_META( k ) disp_cmeta[k]
#else
#define DISP_META( k ) meta[k]
#endif
DispMesh disp_mesh( global const float4* nodes, global const uint* primIdx, global const float4* corners,
	global const float* faces, global const float4* hulls, global const float* map, global const uint* meta )
{
	DispMesh m;
	m.nodes = nodes, m.primIdx = primIdx, m.corners = corners, m.faces = faces, m.hulls = hulls, m.map = map, m.meta = meta;
	m.mapW = DISP_META( 0 ), m.mapH = DISP_META( 1 ), m.mipLevels = DISP_META( 2 ), m.n = DISP_META( 3 );
	m.scale = as_float( DISP_META( 4 ) ), m.offset = as_float( DISP_META( 5 ) ), m.creaseCos = as_float( DISP_META( 6 ) ), m.skipping = DISP_META( 7 );
	return m;
}
#ifdef DISP_CONST_META
uint disp_mip_offset( const DispMesh* m, const uint L ) { return disp_cmeta[8 + L]; }
uint disp_mip_w( const DispMesh* m, const uint L ) { return disp_cmeta[40 + L]; }
uint disp_mip_h( const DispMesh* m, const uint L ) { return disp_cmeta[72 + L]; }
#else
uint disp_mip_offset( const DispMesh* m, const uint L ) { return m->meta[8 + L]; }
uint disp_mip_w( const DispMesh* m, const uint L ) { return m->meta[40 + L]; }
uint disp_mip_h( const DispMesh* m, const uint L ) { return m->meta[72 + L]; }
#endif

// ---- vector math in TinyBVH's operation order (the built-in dot and cross may fuse) --------------------------------
float3 disp_cross( const float3 a, const float3 b ) { return (float3)( a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x ); }
float disp_dot( const float3 a, const float3 b ) { return a.x * b.x + a.y * b.y + a.z * b.z; }
float3 disp_normalize( const float3 a ) { const float l = sqrt( disp_dot( a, a ) ); return a * (l == 0 ? 0 : 1.0f / l); }
float disp_min( const float a, const float b ) { return a < b ? a : b; }
float disp_max( const float a, const float b ) { return a > b ? a : b; }
float3 disp_min3( const float3 a, const float3 b ) { return (float3)( disp_min( a.x, b.x ), disp_min( a.y, b.y ), disp_min( a.z, b.z ) ); }
float3 disp_max3( const float3 a, const float3 b ) { return (float3)( disp_max( a.x, b.x ), disp_max( a.y, b.y ), disp_max( a.z, b.z ) ); }
float disp_axis_of( const float3 v, const int a ) { return a == 0 ? v.x : (a == 1 ? v.y : v.z); }

// ---- corners and the height map -----------------------------------------------------------------------------------------
float3 disp_P( const DispMesh* m, const uint c ) { return m->corners[c * 3].xyz; }
float3 disp_N( const DispMesh* m, const uint c ) { return m->corners[c * 3 + 1].xyz; }
float2 disp_UV( const DispMesh* m, const uint c ) { return m->corners[c * 3 + 2].xy; }
float3 disp_dir( const DispMesh* m, const uint c ) { return m->corners[c * 3 + 1].xyz * m->corners[c * 3].w; }
float3 disp_face_vec( const DispMesh* m, const uint f, const uint at ) { const global float* p = m->faces + f * DISP_FACE_FLOATS + at; return (float3)( p[0], p[1], p[2] ); }
bool disp_degenerate( const DispMesh* m, const uint f ) { return as_uint( m->faces[f * DISP_FACE_FLOATS + 3] ) != 0; }

float disp_texel( const DispMesh* m, int x, int y )
{
	x &= (int)m->mapW - 1, y &= (int)m->mapH - 1; // the sides are powers of two (Build refuses others)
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
// The texel range of a rectangle of texels (inclusive, inside the map), from the coarsest mip level that has at most
// 2 x 2 cells over it
void disp_range_rect( const DispMesh* m, const int x0, const int x1, const int y0, const int y1, float* lo, float* hi )
{
	uint L = 0;
	while (((x1 >> L) - (x0 >> L) > 1 || (y1 >> L) - (y0 >> L) > 1) && L + 1 < m->mipLevels) L++;
	const uint w = disp_mip_w( m, L ), h = disp_mip_h( m, L ), off = disp_mip_offset( m, L );
	for (int y = y0 >> L; y <= (y1 >> L); y++) for (int x = x0 >> L; x <= (x1 >> L); x++)
	{
		const uint i = (uint)min( x, (int)w - 1 ) + (uint)min( y, (int)h - 1 ) * w;
		if (L == 0) *lo = disp_min( *lo, m->map[i] ), * hi = disp_max( *hi, m->map[i] );
		else *lo = disp_min( *lo, m->map[off + 2 * i] ), * hi = disp_max( *hi, m->map[off + 2 * i + 1] );
	}
}
void disp_wrap_axis( const int a0, const int a1, const int size, int* s, int* e, int* count )
{
	if (a1 - a0 + 1 >= size) { s[0] = 0, e[0] = size - 1, * count = 1; return; }
	const int b0 = a0 & (size - 1);
	const int b1 = b0 + (a1 - a0);
	if (b1 < size) { s[0] = b0, e[0] = b1, * count = 1; return; }
	s[0] = b0, e[0] = size - 1, s[1] = 0, e[1] = b1 - size, * count = 2;
}
// The height range (after scale and offset) of the bilinear surface over a uv rectangle, wrapping
void disp_height_range( const DispMesh* m, const float u0, const float u1, const float v0, const float v1, float* hlo, float* hhi )
{
	const int x0 = (int)floor( u0 * (float)m->mapW - 0.5f ), x1 = (int)floor( u1 * (float)m->mapW - 0.5f ) + 1;
	const int y0 = (int)floor( v0 * (float)m->mapH - 0.5f ), y1 = (int)floor( v1 * (float)m->mapH - 0.5f ) + 1;
	int xs[2], xe[2], ys[2], ye[2], nx, ny;
	disp_wrap_axis( x0, x1, (int)m->mapW, xs, xe, &nx ), disp_wrap_axis( y0, y1, (int)m->mapH, ys, ye, &ny );
	float lo = 1e30f, hi = -1e30f;
	for (int a = 0; a < nx; a++) for (int b = 0; b < ny; b++) disp_range_rect( m, xs[a], xe[a], ys[b], ye[b], &lo, &hi );
	*hlo = m->offset + m->scale * lo, * hhi = m->offset + m->scale * hi;
	if (*hlo > *hhi) { const float t = *hlo; *hlo = *hhi, * hhi = t; }
}

// ---- the surface: micro-vertex = position + height * direction, interpolated over the base triangle ----------------
// The height of micro-vertex (i, j) of face f, at uv: from the map, or with -DDISP_BAKED=<offset> (albert-037, a
// research build) from a table after the map's floats: per face, (n + 1)(n + 2) / 2 heights, row i from
// i (2 n + 3 - i) / 2, the floats disp_height returns for them here (baked by the same code: bit-exact).
float disp_vh( const DispMesh* m, const uint f, const uint i, const uint j, const float2 uv )
{
#ifdef DISP_BAKED
	const uint n = m->n;
	return m->map[(uint)(DISP_BAKED) + f * ((n + 1) * (n + 2) / 2) + i * (2 * n + 3 - i) / 2 + j];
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
#define DISP_HAS_FRAME // disp_frame exists (research tools test for it)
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
bool disp_test_micro( const DispMesh* m, const uint f, const uint id, const float3 O, const float3 D, float4* hit )
{
	float3 p0, p1, p2;
	disp_micro_triangle( m, f, id, &p0, &p1, &p2 );
	return disp_test_tri( p0, p1, p2, id, O, D, hit );
}
// The up and / or down micro-triangle of cell (i, j), from the cell's four corners: the two they share, (i + 1, j)
// and (i, j + 1), are evaluated once (albert-034). Same vertices, same order, same hits as disp_test_micro.
bool disp_test_cell( const DispMesh* m, const uint f, const uint i, const uint j, const bool up, const bool down, const float3 O, const float3 D, const bool anyHit, float4* hit )
{
	const uint id = 2 * (i * m->n + j);
	const float3 v10 = disp_micro_vertex( m, f, i + 1, j ), v01 = disp_micro_vertex( m, f, i, j + 1 );
	bool found = false;
	if (up && disp_test_tri( disp_micro_vertex( m, f, i, j ), v10, v01, id, O, D, hit )) { found = true; if (anyHit) return true; }
	if (down && disp_test_tri( v10, disp_micro_vertex( m, f, i + 1, j + 1 ), v01, id + 1, O, D, hit )) found = true;
	return found;
}

// ---- the prism clip: the five half-spaces of the face's hull (BVH_Displaced's DispHull), each moved out by a few
// ulps of the distances involved; the interval inside them within [0, tlimit]: [tmin, tmax] -----------------------------
bool disp_hull( const DispMesh* m, const uint f, const float3 O, const float3 D, const float tlimit, float* tmin, float* tmax )
{
	const global float4* hl = m->hulls + f * 5;
	const float4 h0 = hl[0];
	const float dlo = h0.w, dhi = hl[1].x;
	float t0 = 0, t1 = tlimit;
	const float on = disp_dot( h0.xyz, O ), dn = disp_dot( h0.xyz, D ), tol = 1e-5f * (fabs( on ) + fabs( dlo ) + fabs( dhi ));
	const float lo = dlo - tol, hi = dhi + tol;
	if (dn == 0) { if (on < lo || on > hi) return false; }
	else
	{
		const float r = 1 / dn, a = (lo - on) * r, b = (hi - on) * r;
		t0 = disp_max( t0, disp_min( a, b ) ), t1 = disp_min( t1, disp_max( a, b ) );
	}
	for (int k = 0; k < 3; k++)
	{
		const float4 mk = hl[2 + k];
		const float om = disp_dot( mk.xyz, O ), dm = disp_dot( mk.xyz, D );
		const float s = om - mk.w - 1e-5f * (fabs( om ) + fabs( mk.w )); // inside where s + t dm <= 0
		if (dm == 0) { if (s > 0) return false; }
		else if (dm > 0) t1 = disp_min( t1, -s / dm );
		else t0 = disp_max( t0, -s / dm );
	}
	if (!(t0 <= t1)) return false;
	*tmin = t0, * tmax = t1;
	return true;
}
// The box of a base triangle's surface, slightly widened (a degenerate triangle stores it)
void disp_face_box( const DispMesh* m, const uint f, float3* bmin, float3* bmax )
{
	if (disp_degenerate( m, f )) { *bmin = disp_face_vec( m, f, 4 ), * bmax = disp_face_vec( m, f, 7 ); }
	else
	{
		*bmin = *bmax = disp_face_vec( m, f, 4 );
		for (int k = 0; k < 3; k++)
		{
			const float3 lo = disp_face_vec( m, f, 4 + 3 * k ), hi = disp_face_vec( m, f, 13 + 3 * k );
			*bmin = disp_min3( disp_min3( *bmin, lo ), hi ), * bmax = disp_max3( disp_max3( *bmax, lo ), hi );
		}
	}
	const float3 ext = *bmax - *bmin, mag = disp_max3( *bmin * -1.0f, *bmax );
	const float pad = 1e-5f * disp_max( ext.x, disp_max( ext.y, ext.z ) ) + 1e-6f * disp_max( mag.x, disp_max( mag.y, mag.z ) ) + 1e-30f;
	*bmin = *bmin - (float3)( pad ), * bmax = *bmax + (float3)( pad );
}

// ---- the path through a prism: barycentric b_k(tau) = B_k(tau) / A(tau), height d(tau) = d0 + dd tau, with
// tau = t - t0; quadratics in tau -----------------------------------------------------------------------------------------
typedef struct { float c0, c1, c2; } DispQuad;
typedef struct { DispQuad A, B[3]; float d0, dd, t0; } DispPath;
float disp_q( const DispQuad q, const float t ) { return q.c0 + t * (q.c1 + t * q.c2); }
DispQuad disp_q_minus( const DispQuad b, const float line, const DispQuad A ) // b - line A
{
	const DispQuad r = { b.c0 - line * A.c0, b.c1 - line * A.c1, b.c2 - line * A.c2 };
	return r;
}
int disp_roots( const DispQuad q, float* r ) // sorted
{
	const float scale = disp_max( fabs( q.c0 ), disp_max( fabs( q.c1 ), fabs( q.c2 ) ) );
	if (scale == 0) return 0;
	if (fabs( q.c2 ) <= DISP_LINEAR * scale)
	{
		if (fabs( q.c1 ) <= DISP_LINEAR * scale) return 0;
		r[0] = -q.c0 / q.c1;
		return 1;
	}
	const float disc = q.c1 * q.c1 - 4 * q.c2 * q.c0;
	if (disc < 0) return 0;
	const float sq = sqrt( disc ), qq = -0.5f * (q.c1 + (q.c1 < 0 ? -sq : sq));
	if (qq == 0) { r[0] = 0; return 1; }
	r[0] = qq / q.c2, r[1] = q.c0 / qq;
	if (r[0] > r[1]) { const float s = r[0]; r[0] = r[1], r[1] = s; }
	return 2;
}
// The range of b / A over [ta, tb]: the ends, and where it turns
void disp_range_of( const DispPath* p, const DispQuad b, const float ta, const float tb, float* lo, float* hi )
{
	const DispQuad A = p->A;
	const float va = disp_q( b, ta ) / disp_q( A, ta ), vb = disp_q( b, tb ) / disp_q( A, tb );
	*lo = disp_min( va, vb ), * hi = disp_max( va, vb );
	const DispQuad q = { b.c1 * A.c0 - b.c0 * A.c1, 2 * (b.c2 * A.c0 - b.c0 * A.c2), b.c2 * A.c1 - b.c1 * A.c2 };
	float r[2];
	const int nr = disp_roots( q, r );
	for (int i = 0; i < nr; i++) if (r[i] > ta && r[i] < tb)
	{
		const float v = disp_q( b, r[i] ) / disp_q( A, r[i] );
		*lo = disp_min( *lo, v ), * hi = disp_max( *hi, v );
	}
}
// The first tau in (after, limit) where b / A crosses a grid line k h, or limit. The lines: the two around the
// value at tau and the next one in the direction of travel, so a value that float rounding puts on the wrong side
// of a line still finds the line ahead (and a path that turns, the line behind).
float disp_next_line( const DispPath* p, const DispQuad b, const float h, const float tau, const float after, float limit )
{
	const DispQuad A = p->A;
	const float At = disp_q( A, tau ), bt = disp_q( b, tau );
	const float slope = (b.c1 + 2 * tau * b.c2) * At - bt * (A.c1 + 2 * tau * A.c2);
	const float cell = floor( bt / At / h ), first = slope >= 0 ? cell : cell - 1;
	for (int i = 0; i < 3; i++)
	{
		float r[2];
		const int nr = disp_roots( disp_q_minus( b, (first + (float)i) * h, A ), r );
		for (int j = 0; j < nr; j++) if (r[j] > after && r[j] < limit) { limit = r[j]; break; }
	}
	return limit;
}
DispQuad disp_cr( const float a0x, const float a0y, const float a1x, const float a1y, const float b0x, const float b0y, const float b1x, const float b1y )
{
	const DispQuad r = { a0x * b0y - a0y * b0x, (a0x * b1y - a0y * b1x) + (a1x * b0y - a1y * b0x), a1x * b1y - a1y * b1x };
	return r;
}
// The path of the ray from t0 on, in the coordinates of the prism over base triangle f (BVH_Displaced::Path)
void disp_path( DispPath* p, const DispMesh* m, const uint f, const float3 O, const float3 D, const float t0 )
{
	const uint c = f * 3;
	const float3 V0 = disp_P( m, c ), V1 = disp_P( m, c + 1 ), V2 = disp_P( m, c + 2 );
	const float3 ng = disp_normalize( disp_cross( V1 - V0, V2 - V0 ) ), T1 = disp_normalize( V1 - V0 ), T2 = disp_cross( ng, T1 );
	float sx[3], sy[3];
	for (int k = 0; k < 3; k++)
	{
		const float3 Nk = disp_N( m, c + k );
		const float ck = disp_dot( Nk, ng ), kk = ck < m->creaseCos ? m->creaseCos : ck;
		const float3 tk = (Nk - ng * ck) * (1 / kk);
		sx[k] = disp_dot( tk, T1 ), sy[k] = disp_dot( tk, T2 );
	}
	const float v1x = disp_dot( V1 - V0, T1 ), v1y = disp_dot( V1 - V0, T2 ), v2x = disp_dot( V2 - V0, T1 ), v2y = disp_dot( V2 - V0, T2 );
	p->t0 = t0;
	const float3 S = O + D * t0;
	const float ox = disp_dot( S - V0, T1 ), oy = disp_dot( S - V0, T2 ), Dx = disp_dot( D, T1 ), Dy = disp_dot( D, T2 );
	const float d0 = p->d0 = disp_dot( S - V0, ng ), dd = p->dd = disp_dot( D, ng );
	const float q0x = ox - d0 * sx[0], q0y = oy - d0 * sy[0], q1x = Dx - dd * sx[0], q1y = Dy - dd * sy[0];
	const float f1x = sx[1] - sx[0], f1y = sy[1] - sy[0], f2x = sx[2] - sx[0], f2y = sy[2] - sy[0];
	const float e10x = v1x + d0 * f1x, e10y = v1y + d0 * f1y, e11x = dd * f1x, e11y = dd * f1y;
	const float e20x = v2x + d0 * f2x, e20y = v2y + d0 * f2y, e21x = dd * f2x, e21y = dd * f2y;
	p->A = disp_cr( e10x, e10y, e11x, e11y, e20x, e20y, e21x, e21y );
	p->B[1] = disp_cr( q0x, q0y, q1x, q1y, e20x, e20y, e21x, e21y );
	p->B[2] = disp_cr( e10x, e10y, e11x, e11y, q0x, q0y, q1x, q1y );
	const DispQuad b0 = { p->A.c0 - p->B[1].c0 - p->B[2].c0, p->A.c1 - p->B[1].c1 - p->B[2].c1, p->A.c2 - p->B[1].c2 - p->B[2].c2 };
	p->B[0] = b0;
}

// The part of [tmin, tmax] (the prism clip) where the ray can meet the surface of base triangle f: [ta, tb]. For a
// degenerate triangle, the part inside its box.
// The part of [0, tray] inside the (padded) box of a degenerate face: [ta, tb]
bool disp_box_clip( const DispMesh* m, const uint f, const float3 O, const float3 D, const float tray, float* ta, float* tb )
{
	float3 bmin, bmax;
	disp_face_box( m, f, &bmin, &bmax );
	float t0 = 0, t1 = tray;
	for (int a = 0; a < 3; a++)
	{
		const float o = disp_axis_of( O, a ), dr = disp_axis_of( D, a ), lo = disp_axis_of( bmin, a ), hi = disp_axis_of( bmax, a );
		if (dr == 0) { if (o < lo || o > hi) return false; continue; }
		float u = (lo - o) / dr, v = (hi - o) / dr;
		if (u > v) { const float t = u; u = v, v = t; }
		t0 = disp_max( t0, u - DISP_PAD * fabs( u ) ), t1 = disp_min( t1, v + DISP_PAD * fabs( v ) );
	}
	if (t0 > t1) return false;
	*ta = t0, * tb = t1;
	return true;
}
bool disp_clip( const DispMesh* m, const uint f, const float3 O, const float3 D, const float tray, const float tmin, const float tmax, DispPath* path, float* ta, float* tb )
{
	if (disp_degenerate( m, f )) return disp_box_clip( m, f, O, D, tray, ta, tb );
	*ta = tmin, * tb = disp_min( tmax, tray );
	if (*ta > *tb) return false;
	disp_path( path, m, f, O, D, *ta );
	const global float* fd = m->faces + f * DISP_FACE_FLOATS;
	float s0 = 0, s1 = *tb - *ta;
	if (fabs( path->dd ) < DISP_TINY) { if (path->d0 < fd[0] || path->d0 > fd[1]) return false; }
	else
	{
		float a = (fd[0] - path->d0) / path->dd, b = (fd[1] - path->d0) / path->dd;
		if (a > b) { const float t = a; a = b, b = t; }
		const float pad = DISP_PAD * (1 + s1);
		s0 = disp_max( s0, a - pad ), s1 = disp_min( s1, b + pad );
	}
	if (s0 > s1) return false;
	*ta = path->t0 + s0, * tb = path->t0 + s1;
	return true;
}

// ---- the chord march (BVH_Displaced::March, ruben-028, in float): over [ta, tb], b_k(tau) stays within
// M_k h^2 / 8 of its chord, with M_k a bound on |b_k''| (disp_curve) and h the length of the stretch. The march
// steps along the chord from grid line to grid line (a DDA, no root solves) and tests every micro-triangle whose
// cell lies within that margin, plus the face's eps and a float slack, of each piece; done once a piece passes the
// nearest hit. The slack is empirical (DISP_SLACK float ulps of the terms of b_k = B_k / A), checked against the
// tessellated surface, not proven.
#ifndef DISP_SLACK
#define DISP_SLACK 16.0f
#endif
void disp_qrange( const DispQuad a, const float p, const float q, float* lo, float* hi ) // a quadratic's range over [p, q]
{
	const float ap = disp_q( a, p ), aq = disp_q( a, q );
	*lo = disp_min( ap, aq ), * hi = disp_max( ap, aq );
	if (a.c2 != 0)
	{
		const float s = -a.c1 / (2 * a.c2);
		if (s > p && s < q) { const float as = disp_q( a, s ); *lo = disp_min( *lo, as ), * hi = disp_max( *hi, as ); }
	}
}
// Bounds on |b_k''| over [p, q], from (B / A)'' = B'' / A - (2 B' A' + B A'') / A^2 + 2 B A'^2 / A^3 in interval
// arithmetic (BVH_Displaced::Path::Bounds); DISP_BIG where A may vanish.
void disp_curve( const DispPath* path, const float p, const float q, float* cb )
{
	const DispQuad A = path->A;
	float alo, ahi;
	disp_qrange( A, p, q, &alo, &ahi );
	const float amin = alo > 0 ? alo : (ahi < 0 ? -ahi : 0);
	if (!(amin > 0)) { cb[0] = cb[1] = cb[2] = DISP_BIG; return; }
	const float ia = 1 / amin, A2 = 2 * fabs( A.c2 ), A1 = disp_max( fabs( A.c1 + 2 * A.c2 * p ), fabs( A.c1 + 2 * A.c2 * q ) );
	for (int k = 0; k < 3; k++)
	{
		const DispQuad B = path->B[k];
		float plo, phi;
		disp_qrange( B, p, q, &plo, &phi );
		const float Pm = disp_max( fabs( plo ), fabs( phi ) ), P2 = 2 * fabs( B.c2 );
		const float P1 = disp_max( fabs( B.c1 + 2 * B.c2 * p ), fabs( B.c1 + 2 * B.c2 * q ) );
		cb[k] = disp_min( ia * (P2 + ia * (2 * P1 * A1 + Pm * A2 + 2 * Pm * A1 * A1 * ia)) * (1 + 1e-5f) + 1e-30f, DISP_BIG );
	}
}
float disp_qabs( const DispQuad q, const float t ) { return fabs( q.c0 ) + fabs( t ) * (fabs( q.c1 ) + fabs( t ) * fabs( q.c2 )); }
bool disp_march( const DispMesh* m, const uint f, const float3 O, const float3 D, const DispPath* path, const float ta, const float tb, const bool anyHit, float4* hit )
{
	const uint n = m->n;
	bool found = false;
	if (disp_degenerate( m, f ))
	{
		// no prism coordinates: every micro-triangle (the BVH box holds them all)
		for (uint i = 0; i < n; i++) for (uint j = 0; i + j < n; j++)
			if (disp_test_cell( m, f, i, j, true, i + j + 1 < n, O, D, anyHit, hit )) { found = true; if (anyHit) return true; }
		return found;
	}
	const float eps = m->faces[f * DISP_FACE_FLOATS + 2], dn = (float)n, in = 1.0f / dn;
	const float tau0 = ta - path->t0, tau1 = tb - path->t0, h = tau1 - tau0;
	float tauEnd = tau1;
	// per family k: the chord's value at tau0 and its slope per unit tau, the margin, the strip mk (b_k in
	// [mk / n, (mk + 1) / n)) the chord is in, and where the chord leaves the strip (carried: recomputing it per
	// step saved no registers on gfx1201, albert-033)
	float ba[3], sl[3], mar[3];
	int mk[3];
	float next[3], isl[3];
	{
		float cb[3];
		disp_curve( path, tau0, tau1, cb );
		const float A0 = disp_q( path->A, tau0 ), A1 = disp_q( path->A, tau1 ), ih = h > 0 ? 1 / h : 0;
		const float a0 = disp_qabs( path->A, tau0 ), a1 = disp_qabs( path->A, tau1 );
		for (int k = 0; k < 3; k++)
		{
			const float b0 = disp_q( path->B[k], tau0 ) / A0, b1 = disp_q( path->B[k], tau1 ) / A1, db = b1 - b0;
			// float error of b = B / A: a few ulps of B's terms and of A's terms times |b|, over |A|
			const float slack = DISP_SLACK * FLT_EPSILON * disp_max( (disp_qabs( path->B[k], tau0 ) + a0 * fabs( b0 )) / fabs( A0 ),
				(disp_qabs( path->B[k], tau1 ) + a1 * fabs( b1 )) / fabs( A1 ) );
			ba[k] = b0, sl[k] = db * ih;
			mar[k] = disp_min( cb[k] * h * h * 0.125f, DISP_BIG ) + eps + slack + 1e-12f;
			mk[k] = (int)floor( disp_min( disp_max( b0, -2.0f ), 3.0f ) * dn );
			isl[k] = db != 0 ? h / db : 0;
			next[k] = sl[k] != 0 ? tau0 + ((float)(mk[k] + (sl[k] > 0 ? 1 : 0)) * in - b0) * isl[k] : DISP_BIG;
		}
	}
	float tau = tau0;
	uint recent[8], recentCount = 0, recentHead = 0; // the last tested micro-triangles: pieces overlap
	const int maxSteps = 6 * (int)n + 64; // a safety net; past it, one last piece covers the rest
	for (int step = 0; ; step++)
	{
		int kx = next[0] <= next[1] ? 0 : 1;
		if (next[2] < next[kx]) kx = 2;
		const bool last = step >= maxSteps || next[kx] >= tauEnd;
		const float tNext = last ? tauEnd : disp_max( tau, next[kx] );
		// every cell within the margin of the chord over [tau, tNext]
		float lo[3], hi[3];
		for (int k = 0; k < 3; k++)
		{
			const float ca = ba[k] + sl[k] * (tau - tau0), cc = ba[k] + sl[k] * (tNext - tau0);
			lo[k] = disp_max( disp_min( ca, cc ) - mar[k], -2.0f ), hi[k] = disp_min( disp_max( ca, cc ) + mar[k], 3.0f );
		}
		const int i0 = max( 0, (int)floor( lo[1] * dn ) ), i1 = min( (int)n - 1, (int)floor( hi[1] * dn ) );
		const int j0 = max( 0, (int)floor( lo[2] * dn ) ), j1 = min( (int)n - 1, (int)floor( hi[2] * dn ) );
		const float l0 = lo[0] * dn, h0 = hi[0] * dn;
		for (int i = i0; i <= i1; i++) for (int j = j0; j <= j1; j++)
		{
			const int c = (int)n - i - j; // b_0 of the cell: [c - 1, c] / n, or [c - 2, c - 1] / n for the down triangle
			bool test[2];
			for (int down = 0; down < 2; down++)
			{
				test[down] = !(c - 1 - down < 0 || (float)(c - down) < l0 || (float)(c - 1 - down) > h0);
				if (!test[down]) continue;
				const uint id = 2 * ((uint)i * n + (uint)j) + (uint)down;
				for (uint q = 0; q < recentCount; q++) if (recent[q] == id) { test[down] = false; break; }
				if (test[down]) recent[recentHead++ & 7] = id, recentCount = min( recentCount + 1, 8u );
			}
			if ((test[0] || test[1]) && disp_test_cell( m, f, (uint)i, (uint)j, test[0], test[1], O, D, anyHit, hit ))
			{
				found = true;
				if (anyHit) return true;
			}
		}
		// done once the piece passes the nearest hit: every triangle that could be hit earlier is tested
		if (found) tauEnd = disp_min( tauEnd, hit->x - path->t0 );
		if (last || tNext >= tauEnd) break;
		mk[kx] += sl[kx] > 0 ? 1 : -1, tau = tNext;
		next[kx] = tau0 + ((float)(mk[kx] + (sl[kx] > 0 ? 1 : 0)) * in - ba[kx]) * isl[kx];
	}
	return found;
}

// ---- the min-max walk (stackless, after Tevs et al. 2008), in texture space: a stretch of the path inside one
// level-L texel is skipped when the path's height range over it misses the height range of every micro-triangle
// that can lie near it; at the finest level the stretch goes to the march. Speed only: the result is the march's. --
bool disp_walk( const DispMesh* m, const uint f, const float3 O, const float3 D, const DispPath* path, const float ta, const float tb, const bool anyHit, float4* hit, const bool patch )
{
	if (!m->skipping || disp_degenerate( m, f )) return disp_march( m, f, O, D, path, ta, tb, anyHit, hit );
	const uint c = f * 3;
	const float2 uv0 = disp_UV( m, c ), uv1 = disp_UV( m, c + 1 ), uv2 = disp_UV( m, c + 2 );
	const float W = (float)m->mapW, H = (float)m->mapH;
	float start = ta;
	bool firstHit = false;
	if (!patch) // a patch's path is walked from the start: it is short, but its box is a weaker cull than the walk's
	{
		// paths of at most four texels are marched at once, and so is the first texel of a longer one
		const float s0 = ta - path->t0, s1 = tb - path->t0;
		float u0 = 0, v0 = 0, u1 = 0, v1 = 0;
		const float2 uv[3] = { uv0, uv1, uv2 };
		for (int k = 0; k < 3; k++)
		{
			const float a = disp_q( path->B[k], s0 ) / disp_q( path->A, s0 ), e = disp_q( path->B[k], s1 ) / disp_q( path->A, s1 );
			u0 += a * uv[k].x, v0 += a * uv[k].y, u1 += e * uv[k].x, v1 += e * uv[k].y;
		}
		const float ends = disp_max( fabs( u1 - u0 ) * W, fabs( v1 - v0 ) * H );
		if (ends <= 4) return disp_march( m, f, O, D, path, ta, tb, anyHit, hit );
		const float tm = ta + (tb - ta) / ends;
		if (disp_march( m, f, O, D, path, ta, tm, anyHit, hit ))
		{
			if (anyHit || hit->x <= tm) return true;
			firstHit = true;
		}
		start = tm;
	}
	// uv(tau) = (sum_k UV_k B_k) / A
	const DispPath* p = path;
	const DispQuad U = { uv0.x * p->B[0].c0 + uv1.x * p->B[1].c0 + uv2.x * p->B[2].c0, uv0.x * p->B[0].c1 + uv1.x * p->B[1].c1 + uv2.x * p->B[2].c1, uv0.x * p->B[0].c2 + uv1.x * p->B[1].c2 + uv2.x * p->B[2].c2 };
	const DispQuad V = { uv0.y * p->B[0].c0 + uv1.y * p->B[1].c0 + uv2.y * p->B[2].c0, uv0.y * p->B[0].c1 + uv1.y * p->B[1].c1 + uv2.y * p->B[2].c1, uv0.y * p->B[0].c2 + uv1.y * p->B[1].c2 + uv2.y * p->B[2].c2 };
	// the micro-triangles' heights lie along their directions: d = h (dir . ng), dir . ng in [gmin, gmax]
	const float3 V0 = disp_P( m, c ), ng = disp_normalize( disp_cross( disp_P( m, c + 1 ) - V0, disp_P( m, c + 2 ) - V0 ) );
	float gmin = DISP_BIG, gmax = -DISP_BIG;
	for (int k = 0; k < 3; k++) { const float g = disp_dot( disp_dir( m, c + k ), ng ); gmin = disp_min( gmin, g ), gmax = disp_max( gmax, g ); }
	const global float* fd = m->faces + f * DISP_FACE_FLOATS;
	const float eps = fd[2], s = 1.0f / (float)m->n;
	// widen the uv range by one micro-cell plus eps (in uv) and one texel (the bilinear samples, in disp_height_range)
	const float mu = (s + eps) * (fabs( uv1.x - uv0.x ) + fabs( uv2.x - uv0.x )) + 1e-6f;
	const float mv = (s + eps) * (fabs( uv1.y - uv0.y ) + fabs( uv2.y - uv0.y )) + 1e-6f;
	float tau = start - p->t0, tauEnd = disp_min( tb, hit->x ) - p->t0;
	float eu0, eu1, ev0, ev1;
	disp_range_of( p, U, tau, tauEnd, &eu0, &eu1 ), disp_range_of( p, V, tau, tauEnd, &ev0, &ev1 );
	const float extent = disp_max( (eu1 - eu0) * W, (ev1 - ev0) * H );
	int Ltop = 0;
	while ((float)(1 << Ltop) < extent && Ltop < (int)m->mipLevels - 1) Ltop++;
	const int Lmin = min( 1, Ltop );
	const float pad = 1e-6f * (fabs( fd[0] ) + fabs( fd[1] )) + 1e-6f;
	const float step = DISP_STEP * (fabs( tau ) + fabs( tauEnd )) + DISP_TINY;
	int L = Ltop;
	bool found = false;
	for (int iter = 0; tau < tauEnd; iter++)
	{
		if (iter > 1 << 16) // a safety net: march the rest
		{
			if (disp_march( m, f, O, D, p, p->t0 + tau, p->t0 + tauEnd, anyHit, hit )) found = true;
			break;
		}
		const float su = (float)(1 << L) / W, sv = (float)(1 << L) / H;
		float tx = disp_next_line( p, U, su, tau, tau + step, tauEnd );
		tx = disp_next_line( p, V, sv, tau, tau + step, tx );
		float ulo, uhi, vlo, vhi, hlo, hhi;
		disp_range_of( p, U, tau, tx, &ulo, &uhi ), disp_range_of( p, V, tau, tx, &vlo, &vhi );
		disp_height_range( m, ulo - mu, uhi + mu, vlo - mv, vhi + mv, &hlo, &hhi );
		const float dlo = disp_min( hlo * gmin, hlo * gmax ) - pad, dhi = disp_max( hhi * gmin, hhi * gmax ) + pad;
		const float ra = p->d0 + p->dd * tau, rb = p->d0 + p->dd * tx;
		const bool disjoint = disp_max( ra, rb ) < dlo || disp_min( ra, rb ) > dhi;
		if (!disjoint && L > Lmin) { L--; continue; }
		if (!disjoint && disp_march( m, f, O, D, p, p->t0 + tau, p->t0 + tx, anyHit, hit ))
		{
			found = true;
			if (anyHit) return true;
			tauEnd = disp_min( tauEnd, hit->x - p->t0 );
		}
		tau = tx;
		if (L < Ltop) L++;
	}
	return found || firstHit;
}

// ---- one base triangle, after its prism test: the hit becomes (t, u, v, f), u and v on the base triangle ----------------
void disp_set_hit( const DispMesh* m, const uint f, const float4 h, float4* hit ) // h: (t, micro u, micro v, micro id)
{
	uint g[6];
	disp_micro_grid( m, as_uint( h.w ), g );
	const float w = 1 - h.y - h.z, invn = 1.0f / (float)m->n;
	const float b1 = ((float)g[0] * w + (float)g[2] * h.y + (float)g[4] * h.z) * invn;
	const float b2 = ((float)g[1] * w + (float)g[3] * h.y + (float)g[5] * h.z) * invn;
	*hit = (float4)( h.x, b1, b2, as_float( f ) );
}
bool disp_face( const DispMesh* m, const uint f, const float3 O, const float3 D, const float tmin, const float tmax, const bool anyHit, float4* hit )
{
	DispPath path;
	float ta, tb;
	if (!disp_clip( m, f, O, D, hit->x, tmin, tmax, &path, &ta, &tb )) return false;
	if (disp_degenerate( m, f )) path.t0 = 0;
	float4 h = (float4)( hit->x, 0, 0, 0 );
	if (!disp_walk( m, f, O, D, &path, ta, tb, anyHit, &h, false )) return false;
	disp_set_hit( m, f, h, hit );
	return true;
}

// ---- one patch of a leaf (BVH_Displaced::VisitFace and VisitPatch, ruben-035): the cells i0 <= i < i0 + S,
// j0 <= j < j0 + S of face f; a whole face when S = n. A degenerate face's split patch tests its micro-triangles.
// Otherwise the prism clip, narrowed for a split patch to [tIn, tOut], the ray's interval in the patch's box (its
// leaf's box, which holds every micro-triangle of the patch, so a hit in the patch lies in that interval), then the
// walk (from the start, for a split patch); it tests every cell near the path there, in any patch. One copy of the
// clip and the walk serves both (albert-037: two copies spilled 144 VGPRs, 7-10% on primary rays).
bool disp_patch( const DispMesh* m, const uint f, const uint ij, const float3 O, const float3 D, const float tIn, const float tOut, const bool anyHit, float4* hit )
{
	const uint n = m->n, S = 1u << (ij >> 24);
	const bool split = S != n, degenerate = disp_degenerate( m, f );
#ifdef DISP_COUNT_FACES // a face whose cells this ray tests: a degenerate split patch, or a face past the clip
#define DISP_COUNT_FACE() { m->count[1]++; if (m->count[0] != f) m->count[0] = f, m->count[2]++; }
#else
#define DISP_COUNT_FACE()
#endif
	float4 h = (float4)( hit->x, 0, 0, 0 );
	if (split && degenerate)
	{
		DISP_COUNT_FACE()
		const uint i0 = ij & 4095, j0 = (ij >> 12) & 4095;
		bool found = false;
		for (uint i = i0; i < i0 + S && i < n; i++) for (uint j = j0; j < j0 + S && i + j < n; j++)
			if (disp_test_cell( m, f, i, j, true, i + j + 1 < n, O, D, anyHit, &h ))
			{
				found = true;
				if (anyHit) { disp_set_hit( m, f, h, hit ); return true; }
			}
		if (found) disp_set_hit( m, f, h, hit );
		return found;
	}
	float tmin = 0, tmax = 0, ta, tb;
	if (!degenerate && !disp_hull( m, f, O, D, hit->x, &tmin, &tmax )) return false;
	DispPath path;
	if (!disp_clip( m, f, O, D, hit->x, tmin, tmax, &path, &ta, &tb )) return false;
	if (degenerate) path.t0 = 0;
	if (split)
	{
		ta = disp_max( ta, tIn * (1 - 1e-6f) ), tb = disp_min( tb, tOut * (1 + 1e-6f) + 1e-30f );
		if (!(ta <= tb)) return false;
	}
	DISP_COUNT_FACE()
	if (!disp_walk( m, f, O, D, &path, ta, tb, anyHit, &h, split )) return false;
	disp_set_hit( m, f, h, hit );
	return true;
}

// ---- the tree, nearest first (BVH_Displaced::Traverse) -----------------------------------------------------------------
float disp_rcp( const float x ) { return fabs( x ) >= 1e-30f ? 1 / x : copysign( 1e30f, x ); } // no inf - inf in the slabs
#define DISP_LEAF 0x80000000u
// The patches of a leaf, p in [first, first + count); [tIn, tOut]: the ray's interval in the leaf's box
bool disp_leaf( const DispMesh* m, const uint ref, const float3 O, const float3 D, const float tIn, const float tOut, const bool anyHit, float4* hit )
{
	const uint first = ref & 0x7ffffffu, last = first + ((ref >> 27) & 15) + 1;
	bool found = false;
	for (uint p = first; p < last; p++)
	{
		if (!disp_patch( m, m->primIdx[2 * p], m->primIdx[2 * p + 1], O, D, tIn, tOut, anyHit, hit )) continue;
		found = true;
		if (anyHit) return true;
	}
	return found;
}
// Nearest hit (anyHit false) or the first hit closer than tmax. Returns (t, u, v, base triangle). The children a
// node's boxes hit go on the stack farthest deepest (a stable sort, as the CPU's), so a leaf waits behind a nearer
// node; an entry whose box starts beyond the nearest hit so far is skipped when it is popped. An occlusion test
// visits a node's leaves at once, nearest first, before its nodes (1.38x on the head's shadow rays, albert-035).
float4 disp_trace( const DispMesh* m, const float3 O, const float3 D, const float tmax, const bool anyHit )
{
	float4 hit = (float4)( tmax, 0, 0, as_float( ~0u ) );
	const float3 rD = (float3)( disp_rcp( D.x ), disp_rcp( D.y ), disp_rcp( D.z ) );
	uint stackRef[DISP_STACK_SIZE], sp = 1;
	float stackT[DISP_STACK_SIZE], stackF[DISP_STACK_SIZE]; // the entry's box: [t, tfar] along the ray
	stackRef[0] = 0, stackT[0] = 0, stackF[0] = 0;
	while (sp)
	{
		sp--;
		const uint ref = stackRef[sp];
		const float tIn = stackT[sp], tOut = stackF[sp];
		if (!(tIn < hit.x)) continue; // behind the nearest hit so far
		if (ref & DISP_LEAF)
		{
			if (disp_leaf( m, ref, O, D, tIn, tOut, anyHit, &hit ) && anyHit) return hit;
			continue;
		}
		const global float4* n = m->nodes + ref * 7;
		const float4 x0 = (n[0] - O.x) * rD.x, x1 = (n[1] - O.x) * rD.x;
		const float4 y0 = (n[2] - O.y) * rD.y, y1 = (n[3] - O.y) * rD.y;
		const float4 z0 = (n[4] - O.z) * rD.z, z1 = (n[5] - O.z) * rD.z;
		const float4 tn = fmax( fmax( fmin( x0, x1 ), fmin( y0, y1 ) ), fmax( fmin( z0, z1 ), (float4)( 0 ) ) );
		const float4 tf = fmin( fmin( fmax( x0, x1 ), fmax( y0, y1 ) ), fmax( z0, z1 ) );
		const uint4 c = as_uint4( n[6] );
		// the children hit, in slot order; a miss gets DISP_BIG and sorts last (a ray's tmax is at most 1e30, BVH_FAR)
		float t0 = (c.x && tn.x <= tf.x && tn.x < hit.x) ? tn.x : DISP_BIG, t1 = (c.y && tn.y <= tf.y && tn.y < hit.x) ? tn.y : DISP_BIG;
		float t2 = (c.z && tn.z <= tf.z && tn.z < hit.x) ? tn.z : DISP_BIG, t3 = (c.w && tn.w <= tf.w && tn.w < hit.x) ? tn.w : DISP_BIG;
		float f0 = tf.x, f1 = tf.y, f2 = tf.z, f3 = tf.w;
		uint r0 = c.x, r1 = c.y, r2 = c.z, r3 = c.w;
#define DISP_CSWAP( a, b ) if (t##b < t##a) { float t = t##a; t##a = t##b, t##b = t; t = f##a, f##a = f##b, f##b = t; const uint r = r##a; r##a = r##b, r##b = r; }
		DISP_CSWAP( 0, 1 ) DISP_CSWAP( 1, 2 ) DISP_CSWAP( 2, 3 ) DISP_CSWAP( 0, 1 ) DISP_CSWAP( 1, 2 ) DISP_CSWAP( 0, 1 )
#undef DISP_CSWAP
		if (anyHit)
		{
#define DISP_LEAF_NOW( k ) if (t##k < DISP_BIG && (r##k & DISP_LEAF)) { if (disp_leaf( m, r##k, O, D, t##k, f##k, true, &hit )) return hit; t##k = DISP_BIG; }
			DISP_LEAF_NOW( 0 ) DISP_LEAF_NOW( 1 ) DISP_LEAF_NOW( 2 ) DISP_LEAF_NOW( 3 )
#undef DISP_LEAF_NOW
		}
		if (t3 < DISP_BIG) stackRef[sp] = r3, stackT[sp] = t3, stackF[sp++] = f3;
		if (t2 < DISP_BIG) stackRef[sp] = r2, stackT[sp] = t2, stackF[sp++] = f2;
		if (t1 < DISP_BIG) stackRef[sp] = r1, stackT[sp] = t1, stackF[sp++] = f1;
		if (t0 < DISP_BIG) stackRef[sp] = r0, stackT[sp] = t0, stackF[sp++] = f0;
	}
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
void kernel batch_displaced( global const float4* nodes, global const uint* primIdx, global const float4* corners,
	global const float* faces, global const float4* hulls, global const float* map, global const uint* meta, global const float4* rays, global float4* hits, const uint count )
{
	const uint i = get_global_id( 0 );
	if (i >= count) return;
	const DispMesh m = disp_mesh( nodes, primIdx, corners, faces, hulls, map, meta );
	const float4 O4 = rays[2 * i], D4 = rays[2 * i + 1];
	hits[i] = disp_trace( &m, O4.xyz, D4.xyz, O4.w, false );
}
void kernel batch_displaced_any( global const float4* nodes, global const uint* primIdx, global const float4* corners,
	global const float* faces, global const float4* hulls, global const float* map, global const uint* meta, global const float4* rays, global uint* occluded, const uint count )
{
	const uint i = get_global_id( 0 );
	if (i >= count) return;
	const DispMesh m = disp_mesh( nodes, primIdx, corners, faces, hulls, map, meta );
	const float4 O4 = rays[2 * i], D4 = rays[2 * i + 1];
	occluded[i] = as_uint( disp_trace( &m, O4.xyz, D4.xyz, O4.w, true ).w ) != ~0u ? 1 : 0;
}

#pragma OPENCL FP_CONTRACT ON
