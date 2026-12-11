// BVH_Displaced traversal (tinybvh::BVH_Displaced), in float: a BVH over one prism per base triangle; per prism the
// clip, the ray's path through it in the prism's coordinates, the min-max walk over the height map, and the march
// over the micro-triangles near the path. A port of the class's CPU code, with the path in float instead of double.
// The prism clip (disp_patch, disp_cap, disp_prism) is ported from the CPU reference of R. Hoetzlein, "Projective
// Displacement Mapping for Ray Traced Editable Surfaces" (Pacific Graphics 2025, arXiv 2502.02011),
// github.com/quantasci/ProjectiveDisplacement, proj_displace_mesh.cpp (intersect_ray_patch, intersect_tri_inout,
// intersect_ray_prism), via BVH_Displaced (ruben-026). Its notice:
//--------------------------------------------------------
// Copyright 2023-2025 (c) Quanta Sciences, Rama Hoetzlein, ramakarl.com
//
// * Derivative works may append the above copyright notice but should not remove or modify earlier notices.
//
// MIT License:
// Permission is hereby granted, free of charge, to any person obtaining a copy of this software and
// associated documentation files (the "Software"), to deal in the Software without restriction, including without
// limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software,
// and to permit persons to whom the Software is furnished to do so, subject to the following conditions:
// The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES
// OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS
// BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF
// OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
//--------------------------------------------------------
// Buffers, from the read-only accessors of BVH_Displaced:
// - nodes: GetPrismBVH().bvhNode, 32 bytes per node (BVH::BVHNode: aabbMin, leftFirst; aabbMax, triCount).
// - primIdx: GetPrismBVH().primIdx (base triangle indices).
// - corners: 3 float4 per corner c = 3 f + k: (GetCornerPositions()[c], GetCornerScales()[c]),
//   (GetCornerNormals()[c], 0), (GetCornerUVs()[c], 0, 0).
// - faces: GetFaces(), 22 floats (88 bytes) per base triangle.
// - map: GetHeightMap(), MapFloats() floats (texels, then the (lo, hi) pairs of each mip level).
// - meta: 104 uints: MapWidth(), MapHeight(), MipLevels(), 1 << Level(), then as_uint of heightScale, heightOffset
//   and creaseCos, then skipping (0 or 1), then MipOffset( L ), MipWidth( L ), MipHeight( L ) for L < 32, 32 each.
// Hit: (t, u, v, base triangle as uint), u and v on the base triangle (as BVH_Displaced::Intersect); a miss leaves t
// at tmax and the triangle at ~0. disp_normal gives the micro-triangle's normal at a hit (BVH_Displaced::GetNormal).
// Precision: the micro-triangle test uses the CPU's floats in the CPU's order. Built without -cl-fast-relaxed-math
// and with -cl-fp32-correctly-rounded-divide-sqrt, a hit is the CPU's hit whenever the float path stays within the
// march's margin (the face's eps) of the exact one; the march and the walk only decide which micro-triangles are
// tested. The march finds each next grid line from the cell at the current point and the direction of travel,
// so that float rounding near a corner of the grid cannot leave it on a wrong cell (albert-030).

#pragma OPENCL FP_CONTRACT OFF

#define DISP_STACK_SIZE 64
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
	global const float* map;
	global const uint* meta;
	uint mapW, mapH, mipLevels, n; // n: micro-triangles per base triangle edge
	float scale, offset, creaseCos;
	uint skipping;
} DispMesh;

DispMesh disp_mesh( global const float4* nodes, global const uint* primIdx, global const float4* corners,
	global const float* faces, global const float* map, global const uint* meta )
{
	DispMesh m;
	m.nodes = nodes, m.primIdx = primIdx, m.corners = corners, m.faces = faces, m.map = map, m.meta = meta;
	m.mapW = meta[0], m.mapH = meta[1], m.mipLevels = meta[2], m.n = meta[3];
	m.scale = as_float( meta[4] ), m.offset = as_float( meta[5] ), m.creaseCos = as_float( meta[6] ), m.skipping = meta[7];
	return m;
}
uint disp_mip_offset( const DispMesh* m, const uint L ) { return m->meta[8 + L]; }
uint disp_mip_w( const DispMesh* m, const uint L ) { return m->meta[40 + L]; }
uint disp_mip_h( const DispMesh* m, const uint L ) { return m->meta[72 + L]; }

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
	x %= (int)m->mapW; if (x < 0) x += (int)m->mapW;
	y %= (int)m->mapH; if (y < 0) y += (int)m->mapH;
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
	int b0 = a0 % size; if (b0 < 0) b0 += size;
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
float3 disp_corner( const DispMesh* m, const uint c ) { return disp_P( m, c ) + disp_height( m, disp_UV( m, c ) ) * disp_dir( m, c ); }
float3 disp_edge( const DispMesh* m, uint ca, uint cb, uint k ) // from the smaller corner, so neighbours agree
{
	const float3 pa = disp_P( m, ca ), pb = disp_P( m, cb );
	if (pb.x < pa.x || (pb.x == pa.x && (pb.y < pa.y || (pb.y == pa.y && pb.z < pa.z)))) { const uint t = ca; ca = cb, cb = t, k = m->n - k; }
	const float f = (float)k / (float)m->n;
	const float3 p = disp_P( m, ca ) + (disp_P( m, cb ) - disp_P( m, ca )) * f;
	const float3 da = disp_dir( m, ca ), db = disp_dir( m, cb ), d = da + (db - da) * f;
	const float2 uv = disp_UV( m, ca ) + (disp_UV( m, cb ) - disp_UV( m, ca )) * f;
	return p + disp_height( m, uv ) * d;
}
float3 disp_micro_vertex( const DispMesh* m, const uint f, const uint i, const uint j ) // at barycentrics (i / n, j / n)
{
	const uint c = f * 3, n = m->n;
	if (i == 0 && j == 0) return disp_corner( m, c );
	if (i == n) return disp_corner( m, c + 1 );
	if (j == n) return disp_corner( m, c + 2 );
	if (j == 0) return disp_edge( m, c, c + 1, i );
	if (i == 0) return disp_edge( m, c, c + 2, j );
	if (i + j == n) return disp_edge( m, c + 1, c + 2, j );
	const float s = 1.0f / (float)n, b1 = (float)i * s, b2 = (float)j * s, b0 = (float)(n - i - j) * s;
	const float3 p = disp_P( m, c ) * b0 + disp_P( m, c + 1 ) * b1 + disp_P( m, c + 2 ) * b2;
	const float3 d = disp_dir( m, c ) * b0 + disp_dir( m, c + 1 ) * b1 + disp_dir( m, c + 2 ) * b2;
	const float2 uv = disp_UV( m, c ) * b0 + disp_UV( m, c + 1 ) * b1 + disp_UV( m, c + 2 ) * b2;
	return p + disp_height( m, uv ) * d;
}
// Micro-triangle id = 2 (i n + j) + down; its corners on the grid: (i, j), (i + 1, j), (i, j + 1), or for down:
// (i + 1, j), (i + 1, j + 1), (i, j + 1)
void disp_micro_grid( const DispMesh* m, const uint id, uint* g )
{
	const uint i = (id >> 1) / m->n, j = (id >> 1) % m->n;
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
bool disp_test_micro( const DispMesh* m, const uint f, const uint id, const float3 O, const float3 D, float4* hit )
{
	float3 p0, p1, p2;
	disp_micro_triangle( m, f, id, &p0, &p1, &p2 );
	const float3 e1 = p1 - p0, e2 = p2 - p0, h = disp_cross( D, e2 );
	const float a = disp_dot( e1, h );
	if (a == 0) return false;
	const float k = 1 / a;
	const float3 s = O - p0;
	const float u = k * disp_dot( s, h );
	const float3 q = disp_cross( s, e1 );
	const float v = k * disp_dot( D, q );
	if (!(u >= 0 && v >= 0 && u + v <= 1)) return false;
	const float t = k * disp_dot( e2, q );
	if (!(t >= 0 && t < hit->x)) return false;
	*hit = (float4)( t, u, v, as_float( id ) );
	return true;
}

// ---- the prism clip (Hoetzlein): entry and exit through the caps and the three bilinear sides -----------------------
bool disp_patch( const float3 O, const float3 D, float3 q00, float3 q10, const float3 q11, const float3 q01, float* tmin, float* tmax )
{
	const float3 e10 = q10 - q00, e11 = q11 - q10, e00 = q01 - q00;
	const float3 qn = disp_cross( e10, q01 - q11 );
	q00 = q00 - O, q10 = q10 - O;
	const float a = disp_dot( disp_cross( q00, D ), e00 );
	float c = disp_dot( qn, D ), b = disp_dot( disp_cross( q10, D ), e11 );
	b -= a + c;
	float det = b * b - 4 * a * c;
	if (det < 0) return false;
	det = sqrt( det );
	float u1, u2, u = 0, v = 0, t = 1e10f;
	if (c == 0) u1 = -a / b, u2 = -1;
	else u1 = (-b - det * (b < 0 ? -1.0f : 1.0f)) / 2, u2 = a / u1, u1 /= c;
	if (0 <= u1 && u1 <= 1)
	{
		const float3 pa = q00 + (q10 - q00) * u1, pb = e00 + (e11 - e00) * u1;
		float3 nn = disp_cross( D, pb );
		det = disp_dot( nn, nn ), nn = disp_cross( nn, pa );
		const float t1 = disp_dot( nn, pb ), v1 = disp_dot( nn, D );
		if (t1 > 0 && 0 <= v1 && v1 <= det) t = t1 / det, u = u1, v = v1 / det;
	}
	if (0 <= u2 && u2 <= 1)
	{
		const float3 pa = q00 + (q10 - q00) * u2, pb = e00 + (e11 - e00) * u2;
		float3 nn = disp_cross( D, pb );
		det = disp_dot( nn, nn ), nn = disp_cross( nn, pa );
		const float t2 = disp_dot( nn, pb ) / det, v2 = disp_dot( nn, D );
		if (0 <= v2 && v2 <= det && t > t2 && t2 > 0) t = t2, u = u2, v = v2 / det;
	}
	if (t == 1e10f) return false;
	const float3 pb = e00 + (e11 - e00) * u, pa = e10 + ((q11 - q01) - e10) * v;
	c = -disp_dot( disp_cross( pa, pb ), D );
	if (c >= 0 && t > *tmax) { *tmax = t; return false; } // leaving
	if (c < 0 && t < *tmin) { *tmin = t; return true; } // entering
	return false;
}
bool disp_cap( const float3 O, const float3 D, const float3 v0, const float3 v1, const float3 v2, float* tmin, float* tmax )
{
	const float3 e0 = v1 - v0, e1 = v0 - v2, nn = disp_cross( e1, e0 );
	const float nd = disp_dot( nn, D );
	const float3 e2 = (v0 - O) * (1.0f / nd);
	const float t = disp_dot( nn, e2 );
	if (t < 0.0f) return false;
	const float3 i = disp_cross( D, e2 );
	const float alpha = disp_dot( i, e0 ), beta = disp_dot( i, e1 );
	if (alpha < 0.0f || beta < 0.0f || (alpha + beta > 1)) return false;
	if (nd >= 0 && t > *tmax) { *tmax = t; return false; }
	if (nd < 0 && t < *tmin) { *tmin = t; return true; }
	return false;
}
// Where the ray is inside the prism of a (non-degenerate) base triangle: [tmin, tmax]
bool disp_prism( const DispMesh* m, const uint f, const float3 O, const float3 D, float* tmin, float* tmax )
{
	const float3 b0 = disp_face_vec( m, f, 4 ), b1 = disp_face_vec( m, f, 7 ), b2 = disp_face_vec( m, f, 10 ); // bottom
	const float3 t0 = disp_face_vec( m, f, 13 ), t1 = disp_face_vec( m, f, 16 ), t2 = disp_face_vec( m, f, 19 ); // top
	*tmin = 1e10f, * tmax = 0;
	disp_cap( O, D, t0, t1, t2, tmin, tmax );
	disp_cap( O, D, b0, b2, b1, tmin, tmax );
	disp_patch( O, D, b0, t0, t1, b1, tmin, tmax );
	disp_patch( O, D, b1, t1, t2, b2, tmin, tmax );
	disp_patch( O, D, b2, t2, t0, b0, tmin, tmax );
	if (!(*tmax > 0)) return false;
	if (*tmin == 1e10f) *tmin = 0; // the ray starts inside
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
bool disp_clip( const DispMesh* m, const uint f, const float3 O, const float3 D, const float tray, const float tmin, const float tmax, DispPath* path, float* ta, float* tb )
{
	if (disp_degenerate( m, f ))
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

// ---- the march: cut the path where it crosses a grid line b_k = i / n, and test every micro-triangle whose cell lies
// within eps of each piece; done once a piece passes the nearest hit -------------------------------------------------------
bool disp_march( const DispMesh* m, const uint f, const float3 O, const float3 D, const DispPath* path, const float ta, const float tb, const bool anyHit, float4* hit )
{
	const uint n = m->n;
	bool found = false;
	if (disp_degenerate( m, f ))
	{
		// no prism coordinates: every micro-triangle (the BVH box holds them all)
		for (uint i = 0; i < n; i++) for (uint j = 0; i + j < n; j++)
		{
			if (disp_test_micro( m, f, 2 * (i * n + j), O, D, hit )) { found = true; if (anyHit) return true; }
			if (i + j + 1 < n && disp_test_micro( m, f, 2 * (i * n + j) + 1, O, D, hit )) { found = true; if (anyHit) return true; }
		}
		return found;
	}
	const float eps = m->faces[f * DISP_FACE_FLOATS + 2], dn = (float)n, h = 1.0f / dn;
	float tau = ta - path->t0, tauEnd = tb - path->t0;
	const float step = DISP_STEP * (fabs( tau ) + fabs( tauEnd )) + DISP_TINY;
	uint recent[8], recentCount = 0, recentHead = 0; // the last tested micro-triangles: pieces overlap
	const int maxSteps = 16 * (int)n + 64; // a safety net; past it, one last piece covers the rest
	for (int s = 0; ; s++)
	{
		float tNext = tauEnd;
		if (s < maxSteps) for (int k = 0; k < 3; k++) tNext = disp_next_line( path, path->B[k], h, tau, tau + step, tNext );
		float lo[3], hi[3];
		for (int k = 0; k < 3; k++) disp_range_of( path, path->B[k], tau, tNext, &lo[k], &hi[k] ), lo[k] -= eps, hi[k] += eps;
		const int i0 = max( 0, (int)floor( lo[1] * dn ) ), i1 = min( (int)n - 1, (int)floor( hi[1] * dn ) );
		const int j0 = max( 0, (int)floor( lo[2] * dn ) ), j1 = min( (int)n - 1, (int)floor( hi[2] * dn ) );
		const float l0 = lo[0] * dn, h0 = hi[0] * dn;
		for (int i = i0; i <= i1; i++) for (int j = j0; j <= j1; j++) for (int down = 0; down < 2; down++)
		{
			const int c = (int)n - i - j; // b_0 of the cell: [c - 1, c] / n, or [c - 2, c - 1] / n for the down triangle
			if (c - 1 - down < 0 || (float)(c - down) < l0 || (float)(c - 1 - down) > h0) continue;
			const uint id = 2 * ((uint)i * n + (uint)j) + (uint)down;
			bool seen = false;
			for (uint q = 0; q < recentCount; q++) if (recent[q] == id) { seen = true; break; }
			if (seen) continue;
			recent[recentHead++ & 7] = id, recentCount = min( recentCount + 1, 8u );
			if (disp_test_micro( m, f, id, O, D, hit )) { found = true; if (anyHit) return true; }
		}
		if (found) tauEnd = disp_min( tauEnd, hit->x - path->t0 );
		if (tNext >= tauEnd) break;
		tau = tNext;
	}
	return found;
}

// ---- the min-max walk (stackless, after Tevs et al. 2008), in texture space: a stretch of the path inside one
// level-L texel is skipped when the path's height range over it misses the height range of every micro-triangle
// that can lie near it; at the finest level the stretch goes to the march. Speed only: the result is the march's. --
bool disp_walk( const DispMesh* m, const uint f, const float3 O, const float3 D, const DispPath* path, const float ta, const float tb, const bool anyHit, float4* hit )
{
	if (!m->skipping || disp_degenerate( m, f )) return disp_march( m, f, O, D, path, ta, tb, anyHit, hit );
	const uint c = f * 3;
	const float2 uv0 = disp_UV( m, c ), uv1 = disp_UV( m, c + 1 ), uv2 = disp_UV( m, c + 2 );
	const float W = (float)m->mapW, H = (float)m->mapH;
	float start = ta;
	bool firstHit = false;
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
bool disp_face( const DispMesh* m, const uint f, const float3 O, const float3 D, const float tmin, const float tmax, const bool anyHit, float4* hit )
{
	DispPath path;
	float ta, tb;
	if (!disp_clip( m, f, O, D, hit->x, tmin, tmax, &path, &ta, &tb )) return false;
	if (disp_degenerate( m, f )) path.t0 = 0;
	float4 h = (float4)( hit->x, 0, 0, 0 );
	if (!disp_walk( m, f, O, D, &path, ta, tb, anyHit, &h )) return false;
	uint g[6];
	disp_micro_grid( m, as_uint( h.w ), g );
	const float w = 1 - h.y - h.z, invn = 1.0f / (float)m->n;
	const float b1 = ((float)g[0] * w + (float)g[2] * h.y + (float)g[4] * h.z) * invn;
	const float b2 = ((float)g[1] * w + (float)g[3] * h.y + (float)g[5] * h.z) * invn;
	*hit = (float4)( h.x, b1, b2, as_float( f ) );
	return true;
}

// ---- the prism BVH, nearest child first (BVH::Intersect) --------------------------------------------------------------
float disp_rcp( const float x ) { return fabs( x ) >= 1e-30f ? 1 / x : copysign( 1e30f, x ); } // no inf - inf in the slabs

// Nearest hit (anyHit false) or the first hit closer than tmax. Returns (t, u, v, base triangle).
float4 disp_trace( const DispMesh* m, const float3 O, const float3 D, const float tmax, const bool anyHit )
{
	float4 hit = (float4)( tmax, 0, 0, as_float( ~0u ) );
	const float3 rD = (float3)( disp_rcp( D.x ), disp_rcp( D.y ), disp_rcp( D.z ) );
	const float rox = O.x * rD.x, roy = O.y * rD.y, roz = O.z * rD.z;
	const bool posX = rD.x >= 0, posY = rD.y >= 0, posZ = rD.z >= 0;
	uint stack[DISP_STACK_SIZE], sp = 0, node = 0;
	while (1)
	{
		const uint count = as_uint( m->nodes[node * 2 + 1].w ), first = as_uint( m->nodes[node * 2].w );
		if (count > 0) // a leaf: its base triangles
		{
			for (uint i = 0; i < count; i++)
			{
				const uint f = m->primIdx[first + i];
				float tmin = 0, tmaxP = 0;
				if (!disp_degenerate( m, f ) && !disp_prism( m, f, O, D, &tmin, &tmaxP )) continue;
				if (disp_face( m, f, O, D, tmin, tmaxP, anyHit, &hit ) && anyHit) return hit;
			}
			if (sp == 0) break;
			node = stack[--sp];
			continue;
		}
		uint c1 = first, c2 = first + 1; // the two children are adjacent
		float dist1 = 1e30f, dist2 = 1e30f;
		{
			const float4 a0 = m->nodes[c1 * 2], a1 = m->nodes[c1 * 2 + 1], b0 = m->nodes[c2 * 2], b1 = m->nodes[c2 * 2 + 1];
			const float tx1a = (posX ? a0.x : a1.x) * rD.x - rox, ty1a = (posY ? a0.y : a1.y) * rD.y - roy, tz1a = (posZ ? a0.z : a1.z) * rD.z - roz;
			const float tx2a = (posX ? a1.x : a0.x) * rD.x - rox, ty2a = (posY ? a1.y : a0.y) * rD.y - roy, tz2a = (posZ ? a1.z : a0.z) * rD.z - roz;
			const float tx1b = (posX ? b0.x : b1.x) * rD.x - rox, ty1b = (posY ? b0.y : b1.y) * rD.y - roy, tz1b = (posZ ? b0.z : b1.z) * rD.z - roz;
			const float tx2b = (posX ? b1.x : b0.x) * rD.x - rox, ty2b = (posY ? b1.y : b0.y) * rD.y - roy, tz2b = (posZ ? b1.z : b0.z) * rD.z - roz;
			const float tmina = disp_max( disp_max( tx1a, ty1a ), disp_max( tz1a, 0.0f ) ), tminb = disp_max( disp_max( tx1b, ty1b ), disp_max( tz1b, 0.0f ) );
			const float tmaxa = disp_min( disp_min( tx2a, ty2a ), disp_min( tz2a, hit.x ) ), tmaxb = disp_min( disp_min( tx2b, ty2b ), disp_min( tz2b, hit.x ) );
			if (tmaxa >= tmina) dist1 = tmina;
			if (tmaxb >= tminb) dist2 = tminb;
		}
		if (dist1 > dist2) { const float t = dist1; dist1 = dist2, dist2 = t; const uint u = c1; c1 = c2, c2 = u; }
		if (dist1 == 1e30f) { if (sp == 0) break; node = stack[--sp]; }
		else { node = c1; if (dist2 != 1e30f) stack[sp++] = c2; }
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
	global const float* faces, global const float* map, global const uint* meta, global const float4* rays, global float4* hits, const uint count )
{
	const uint i = get_global_id( 0 );
	if (i >= count) return;
	const DispMesh m = disp_mesh( nodes, primIdx, corners, faces, map, meta );
	const float4 O4 = rays[2 * i], D4 = rays[2 * i + 1];
	hits[i] = disp_trace( &m, O4.xyz, D4.xyz, O4.w, false );
}
void kernel batch_displaced_any( global const float4* nodes, global const uint* primIdx, global const float4* corners,
	global const float* faces, global const float* map, global const uint* meta, global const float4* rays, global uint* occluded, const uint count )
{
	const uint i = get_global_id( 0 );
	if (i >= count) return;
	const DispMesh m = disp_mesh( nodes, primIdx, corners, faces, map, meta );
	const float4 O4 = rays[2 * i], D4 = rays[2 * i + 1];
	occluded[i] = as_uint( disp_trace( &m, O4.xyz, D4.xyz, O4.w, true ).w ) != ~0u ? 1 : 0;
}

#pragma OPENCL FP_CONTRACT ON
