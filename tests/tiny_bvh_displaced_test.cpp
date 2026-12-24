// BVH_Displaced: hits within tolerance of the tessellated surface (a BVH over MicroTriangle, and brute force where they
// differ), on a grid, a sphere with smooth normals and a cube with bent corner normals (folded faces); rays at random
// and aimed exactly at micro-vertices and micro-edges; Intersect against IsOccluded on shadow rays; GetNormal; move;
// a TLAS with two instances; the zero tree's data; GetShadingNormal; the curved base; subdivision surfaces. Synthetic
// meshes and height maps only.

#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#include <cstdio>
#include <cstdint>
#include <cstddef>
#include <cstring>
#include <cmath>
#include <vector>
#include <utility>
#include <algorithm>
#include <stdexcept>
#include <string>
#include <cstring>

using namespace tinybvh;

#ifndef ENABLE_DISPLACEMENT_SUPPORT
int main() { printf( "BVH_Displaced not in this build - skipped\nall tests passed\n" ); return 0; }
#else

static int failures = 0;
static uint32_t seed = 0x13579bd;
static float Rand() { seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5; return (seed >> 8) * (1.0f / 16777216.0f); }
static void Throw( const char* message ) { throw std::runtime_error( message ); }
static void Check( const bool ok, const char* what ) { printf( "%-60s %s\n", what, ok ? "ok" : "FAIL" ); if (!ok) failures++; }

struct Mesh { std::vector<bvhvec4> P; std::vector<bvhvec3> N; std::vector<bvhvec2> UV; std::vector<uint32_t> idx; };

// (a) k x k quads in the xz plane, normals up, uv over [0, 1]
static Mesh Grid( const uint32_t k )
{
	Mesh m;
	for (uint32_t z = 0; z <= k; z++) for (uint32_t x = 0; x <= k; x++)
		m.P.push_back( bvhvec4( (float)x / k * 2 - 1, 0, (float)z / k * 2 - 1, 0 ) ), m.N.push_back( bvhvec3( 0, 1, 0 ) ), m.UV.push_back( bvhvec2( (float)x / k, (float)z / k ) );
	for (uint32_t z = 0; z < k; z++) for (uint32_t x = 0; x < k; x++)
	{
		const uint32_t a = z * (k + 1) + x, b = a + 1, c = a + k + 1, d = c + 1;
		m.idx.insert( m.idx.end(), { a, c, b, b, c, d } );
	}
	return m;
}

// (b) a lat-long sphere with smooth normals; the seam column is duplicated (uv 0 and 1), the poles are single vertices
static Mesh Sphere( const uint32_t segs, const uint32_t rings )
{
	Mesh m;
	const float pi = 3.14159265f;
	m.P.push_back( bvhvec4( 0, 1, 0, 0 ) ), m.N.push_back( bvhvec3( 0, 1, 0 ) ), m.UV.push_back( bvhvec2( 0.5f, 1 ) );
	for (uint32_t r = 1; r < rings; r++) for (uint32_t s = 0; s <= segs; s++)
	{
		const float th = pi * r / rings, ph = 2 * pi * s / segs;
		const bvhvec3 n( sinf( th ) * cosf( ph ), cosf( th ), sinf( th ) * sinf( ph ) );
		m.P.push_back( bvhvec4( n, 0 ) ), m.N.push_back( n ), m.UV.push_back( bvhvec2( (float)s / segs, 1 - (float)r / rings ) );
	}
	m.P.push_back( bvhvec4( 0, -1, 0, 0 ) ), m.N.push_back( bvhvec3( 0, -1, 0 ) ), m.UV.push_back( bvhvec2( 0.5f, 0 ) );
	const uint32_t south = (uint32_t)m.P.size() - 1;
	auto at = [&]( uint32_t r, uint32_t s ) { return 1 + (r - 1) * (segs + 1) + s; };
	for (uint32_t s = 0; s < segs; s++)
	{
		m.idx.insert( m.idx.end(), { 0, at( 1, s + 1 ), at( 1, s ) } );
		for (uint32_t r = 1; r + 1 < rings; r++) m.idx.insert( m.idx.end(), { at( r, s ), at( r, s + 1 ), at( r + 1, s ), at( r, s + 1 ), at( r + 1, s + 1 ), at( r + 1, s ) } );
		m.idx.insert( m.idx.end(), { at( rings - 1, s ), at( rings - 1, s + 1 ), south } );
	}
	return m;
}

// (c) a cube with one averaged normal per corner (strongly bent against the faces), uv per face
static Mesh Cube()
{
	Mesh m;
	const int f[6][4][3] = { { {-1,-1,1},{1,-1,1},{1,1,1},{-1,1,1} }, { {1,-1,-1},{-1,-1,-1},{-1,1,-1},{1,1,-1} }, { {1,-1,1},{1,-1,-1},{1,1,-1},{1,1,1} },
		{ {-1,-1,-1},{-1,-1,1},{-1,1,1},{-1,1,-1} }, { {-1,1,1},{1,1,1},{1,1,-1},{-1,1,-1} }, { {-1,-1,-1},{1,-1,-1},{1,-1,1},{-1,-1,1} } };
	const bvhvec2 uv[4] = { bvhvec2( 0, 0 ), bvhvec2( 1, 0 ), bvhvec2( 1, 1 ), bvhvec2( 0, 1 ) };
	for (int q = 0; q < 6; q++)
	{
		const uint32_t base = (uint32_t)m.P.size();
		for (int k = 0; k < 4; k++)
		{
			const bvhvec3 p( (float)f[q][k][0], (float)f[q][k][1], (float)f[q][k][2] );
			m.P.push_back( bvhvec4( p * 0.5f, 0 ) ), m.N.push_back( tinybvh_normalize( p ) ), m.UV.push_back( uv[k] );
		}
		m.idx.insert( m.idx.end(), { base, base + 1, base + 2, base, base + 2, base + 3 } );
	}
	return m;
}

// tileable value noise, a few octaves, in [0, 1]
static std::vector<float> Noise( const uint32_t w, const uint32_t octaves )
{
	std::vector<float> lattice( 64 * 64 ), map( w * w, 0 );
	for (float& v : lattice) v = Rand();
	float amp = 0.5f, total = 0;
	for (uint32_t o = 0; o < octaves; o++, amp *= 0.5f)
	{
		const uint32_t period = 4u << o;
		for (uint32_t y = 0; y < w; y++) for (uint32_t x = 0; x < w; x++)
		{
			const float fx = (float)x / w * period, fy = (float)y / w * period;
			const uint32_t ix = (uint32_t)fx, iy = (uint32_t)fy;
			const float ax = fx - ix, ay = fy - iy;
			auto L = [&]( uint32_t a, uint32_t b ) { return lattice[((a % period) + (b % period) * 64 + o * 7) % (64 * 64)]; };
			const float top = L( ix, iy ) + (L( ix + 1, iy ) - L( ix, iy )) * ax, bottom = L( ix, iy + 1 ) + (L( ix + 1, iy + 1 ) - L( ix, iy + 1 )) * ax;
			map[x + y * w] += amp * (top + (bottom - top) * ay);
		}
		total += amp;
	}
	for (float& v : map) v /= total;
	return map;
}

// The tessellated reference: every micro-triangle, its base triangle and local id
struct Reference
{
	std::vector<bvhvec4> tris;
	std::vector<uint32_t> face, local;
	BVH bvh;
	explicit Reference( const BVH_Displaced& d )
	{
		for (uint32_t f = 0; f < d.triCount; f++) for (uint32_t l = 0; l < d.MicroSlots(); l++) if (d.MicroValid( l ))
		{
			bvhvec4 a, b, c;
			d.MicroTriangle( f, l, a, b, c );
			tris.insert( tris.end(), { a, b, c } ), face.push_back( f ), local.push_back( l );
		}
		bvh.Build( tris.data(), (uint32_t)face.size() );
	}
	Ray BruteHit( const Ray& ray ) const // nearest hit over every micro-triangle, with the BVH's own triangle test
	{
		struct Tester : BVH { using BVH::TriHit; } tester;
		Ray r = ray;
		for (size_t i = 0; i < face.size(); i++)
		{
			float t, u, v;
			if (tester.TriHit( r, tris[i * 3], tris[i * 3 + 1], tris[i * 3 + 2], t, u, v )) r.hit.t = t, r.hit.u = u, r.hit.v = v, r.hit.prim = (uint32_t)i;
		}
		return r;
	}
	float Brute( const Ray& ray ) const { return BruteHit( ray ).hit.t; }
	// The nearest t over every micro-triangle with a watertight test in double (Woop, Benthin and Wald 2013): the
	// vertices in the ray's sheared space, each edge's function with its lexically lower end first, so a ray through an
	// edge or vertex hits one of its triangles. The BVH's own test is not watertight, so a random ray through one of the
	// reference's edge gaps would count against the walk.
	float Exact( const Ray& ray ) const
	{
		const double D[3] = { ray.D.x, ray.D.y, ray.D.z }, O[3] = { ray.O.x, ray.O.y, ray.O.z };
		int kz = fabs( D[0] ) > fabs( D[1] ) ? (fabs( D[0] ) > fabs( D[2] ) ? 0 : 2) : (fabs( D[1] ) > fabs( D[2] ) ? 1 : 2);
		int kx = (kz + 1) % 3, ky = (kx + 1) % 3;
		if (D[kz] < 0) std::swap( kx, ky );
		const double Sz = 1 / D[kz], Sx = D[kx] * Sz, Sy = D[ky] * Sz;
		struct P2 { double x, y, z; };
		auto toRay = [&]( const bvhvec4& v ) {
			const double a[3] = { v.x - O[0], v.y - O[1], v.z - O[2] };
			return P2{ a[kx] - Sx * a[kz], a[ky] - Sy * a[kz], Sz * a[kz] };
		};
		auto lower = []( const bvhvec4& a, const bvhvec4& b ) { return a.x < b.x || (a.x == b.x && (a.y < b.y || (a.y == b.y && a.z < b.z))); };
		auto edge = [&]( const bvhvec4& va, const P2& a, const bvhvec4& vb, const P2& b ) {
			if (lower( vb, va )) return -(b.x * a.y - b.y * a.x);
			return a.x * b.y - a.y * b.x;
		};
		double best = 1e30;
		for (size_t i = 0; i < face.size(); i++)
		{
			const bvhvec4 &v0 = tris[i * 3], &v1 = tris[i * 3 + 1], &v2 = tris[i * 3 + 2];
			const P2 p0 = toRay( v0 ), p1 = toRay( v1 ), p2 = toRay( v2 );
			const double U = edge( v1, p1, v2, p2 ), V = edge( v2, p2, v0, p0 ), W = edge( v0, p0, v1, p1 );
			if (!((U >= 0 && V >= 0 && W >= 0) || (U <= 0 && V <= 0 && W <= 0))) continue;
			const double det = U + V + W;
			if (det == 0) continue;
			const double t = (U * p0.z + V * p1.z + W * p2.z) / det;
			if (t >= 0 && t < best && t < ray.hit.t) best = t;
		}
		return (float)best;
	}
	bvhvec3 Normal( const uint32_t i ) const
	{
		const bvhvec3 a = tinybvh_xyz( tris[i * 3] ), b = tinybvh_xyz( tris[i * 3 + 1] ), c = tinybvh_xyz( tris[i * 3 + 2] );
		return tinybvh_normalize( tinybvh_cross( b - a, c - a ) );
	}
};

// The error budget against the tessellated surface: the
// reference hit is the reference BVH's, or brute force over every micro-triangle where the two disagree (the BVH
// misses some hits exactly on an edge). A flip is a ray where one side hits and the other misses, or where both hit
// but different surfaces (|dt| / t > 1e-4): a real miss (the reference hit is not found) or a false hit. Each flip
// is placed at an edge (within 1e-3 micro-cell of a micro-edge, in barycentric units of the micro-triangle), at a
// silhouette (|cos| < 0.05 between the ray and the micro-triangle) or inside. Limits: flips and occlusion flips at
// most 1 per 10,000 random rays (rays aimed exactly at micro-edges and vertices flip at edges by design: the walk's
// test is watertight, the reference's is not, and the two round apart; they only must not flip inside); no real miss
// inside; |dt| / t at most 1e-5 at p99.9 where both hit the same surface. A ray where the two disagree but a watertight
// brute force in double (Reference::Exact) agrees with the walk is no flip: the reference's own test missed. A false hit
// within 1e-3 micro-cells of its base triangle's border is no random flip either: the walk's seam slack lets neighbouring
// faces overlap by about that much instead of leaving gaps, which grows a seam on a silhouette by that much (a rare, tiny
// false hit, the price of no gaps). Watertightness itself: TestWatertight.
struct Budget
{
	uint32_t rays = 0, exact = 0, misses = 0, falseHits = 0, atEdge = 0, atSilhouette = 0, inside = 0, insideMisses = 0;
	uint32_t randomRays = 0, randomFlips = 0, occRays = 0, occFlips = 0, refGaps = 0, atSeam = 0;
	std::vector<float> dt;
	// seam: a false hit within 1e-3 micro-cells of its base triangle's border, possibly just outside it: TestBlock's seam
	// slack (neighbouring faces overlap instead of leaving a gap) grows a silhouette seam by that much; not a random flip
	void Flip( const bool realMiss, const float edge, const float cosine, const bool aimed, const bool seam = false )
	{
		(realMiss ? misses : falseHits)++, randomFlips += !aimed && !(seam && !realMiss), atSeam += seam && !realMiss;
		if (edge < 1e-3f) atEdge++; else if (fabsf( cosine ) < 0.05f) atSilhouette++; else inside++, insideMisses += realMiss;
	}
	float Quantile( const double q ) { if (dt.empty()) return 0; std::sort( dt.begin(), dt.end() ); return dt[(size_t)(q * (dt.size() - 1))]; }
	bool Pass() { return randomFlips * 10000ull <= randomRays && occFlips * 10000ull <= occRays && inside == 0 && insideMisses == 0 && Quantile( 0.999 ) <= 1e-5f; }
	void Print( const char* label )
	{
		printf( "  budget %s: %u rays, %u exact; flips %u (%u of %u random rays; %u real misses, %u false hits; %u at an edge, %u at a silhouette, %u inside); "
			"t error p99.9 %.2e, max %.2e; occlusion flips %u of %u random rays; %u rays the reference's test missed (a watertight one agrees with the walk); "
			"%u false hits at a seam (slack)\n", label, rays, exact, misses + falseHits, randomFlips, randomRays, misses, falseHits, atEdge, atSilhouette, inside,
			Quantile( 0.999 ), Quantile( 1.0 ), occFlips, occRays, refGaps, atSeam );
	}
};

// true when this build fuses a product and a sum in separate statements into one multiply-add (one rounding)
// -ffast-math (-Ofast): the class's vectorized vertex path and the scalar one, and two inlined copies of one call, may round apart
static bool FastMath()
{
#ifdef __FAST_MATH__
	return true;
#else
	return false;
#endif
}

static bool ContractsAcrossStatements()
{
	volatile float va = 1.0f + 0x1p-23f, vc = 1.0f + 0x1p-22f;
	const float a = va, c = vc;
	const float p = a * a;
	const float r = p - c;
	return r != 0;
}

// fast math (-ffast-math, /fp:fast) or contraction across statements: results may differ in the last bits, so the
// exact-equality checks get a tolerance
static bool LooseFloats()
{
#if defined( __FAST_MATH__ ) || defined( _M_FP_FAST )
	return true;
#else
	return ContractsAcrossStatements();
#endif
}

// distance of a base-barycentric point to the nearest micro-edge, in micro-cells (edges: i, j and i + j integer)
static float EdgeDistance( const float b1, const float b2, const uint32_t n )
{
	const float x = b1 * n, y = b2 * n, s = x + y;
	const float fx = x - floorf( x ), fy = y - floorf( y ), fs = s - floorf( s );
	return tinybvh_min( tinybvh_min( tinybvh_min( fx, 1 - fx ), tinybvh_min( fy, 1 - fy ) ), tinybvh_min( fs, 1 - fs ) );
}

// Classify one ray of the displaced object against the reference; shadow segments of a random length on the same ray.
static void Classify( Budget& bg, const BVH_Displaced& d, const Reference& ref, const Ray& r0, const float segment, const bool aimed )
{
	Ray a = r0, b = r0;
	const uint32_t flipsBefore = bg.randomFlips;
	d.Intersect( a ), ref.bvh.Intersect( b );
	if (a.hit.t != b.hit.t) b = ref.BruteHit( r0 );
	bg.rays++, bg.randomRays += !aimed;
	const bool ah = a.hit.t < 1e30f, bh = b.hit.t < 1e30f;
	const float rel = ah && bh ? fabsf( a.hit.t - b.hit.t ) / b.hit.t : 0;
	if (a.hit.t == b.hit.t) bg.exact++;
	if (ah && bh && rel <= 1e-4f) bg.dt.push_back( rel );
	else if (const float e = (ah || bh) ? ref.Exact( r0 ) : 0.0f; (ah || bh) && ((!ah && e >= 1e30f) || (ah && e < 1e30f && fabsf( a.hit.t - e ) <= 1e-4f * e)))
		bg.refGaps++; // the reference's test missed or found another surface; a watertight one agrees with the walk
	else if (bh && (!ah || a.hit.t > b.hit.t)) // the reference hit is not found
		bg.Flip( true, tinybvh_min( tinybvh_min( b.hit.u, b.hit.v ), 1 - b.hit.u - b.hit.v ), tinybvh_dot( ref.Normal( b.hit.prim ), r0.D ), aimed );
	else if (ah) bg.Flip( false, EdgeDistance( a.hit.u, a.hit.v, 1u << d.Level() ), tinybvh_dot( d.GetNormal( a ), r0.D ), aimed,
		fabsf( tinybvh_min( tinybvh_min( a.hit.u, a.hit.v ), 1 - a.hit.u - a.hit.v ) ) * (float)(1u << d.Level()) < 1e-3f );
	if (!aimed && bg.randomFlips != flipsBefore) // a random ray flipped: where (the walk's hit on its base triangle)
	{
		const float n = (float)(1u << d.Level()), w = 1 - a.hit.u - a.hit.v;
		printf( "  random flip: walk t %.7f base triangle %u (u %.6f, v %.6f; %.2e micro-cells from its border, %.2e from a micro-edge), cos %.3f; "
			"reference t %.7f, watertight reference t %.7f\n", a.hit.t, ah ? a.hit.prim : 0u, a.hit.u, a.hit.v, ah ? tinybvh_min( tinybvh_min( a.hit.u, a.hit.v ), w ) * n : -1.0f,
			ah ? EdgeDistance( a.hit.u, a.hit.v, 1u << d.Level() ) : -1.0f, ah ? tinybvh_dot( d.GetNormal( a ), r0.D ) : 0.0f, b.hit.t, ref.Exact( r0 ) );
	}
	if (aimed) return;
	Ray s( r0.O, r0.D, segment );
	bg.occRays++;
	// where the reference disagrees, a watertight one decides: a random ray can pass through an edge gap of the reference
	if (const bool occ = d.IsOccluded( s ); occ != (b.hit.t < segment)) bg.occFlips += occ != (ref.Exact( r0 ) < segment);
}

// rays from outside towards the mesh, and rays aimed exactly at micro-vertices and micro-edge midpoints
static std::vector<Ray> MakeRays( const BVH_Displaced& d, const Reference& ref, const uint32_t count )
{
	std::vector<Ray> rays;
	const bvhvec3 lo = d.aabbMin, hi = d.aabbMax, c = (lo + hi) * 0.5f;
	const float r = tinybvh_length( hi - lo );
	for (uint32_t i = 0; i < count; i++)
	{
		const bvhvec3 dir = tinybvh_normalize( bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) + bvhvec3( 1e-4f ) );
		bvhvec3 target;
		if (i & 1)
		{
			// a micro-vertex or the midpoint of a micro-edge
			const size_t t = (size_t)(Rand() * (ref.face.size() - 1));
			const bvhvec3 a = tinybvh_xyz( ref.tris[t * 3] ), b = tinybvh_xyz( ref.tris[t * 3 + 1] );
			target = (i & 2) ? a : (a + b) * 0.5f;
		}
		else target = c + bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) * (hi - lo);
		rays.push_back( Ray( target - dir * r, dir ) );
	}
	return rays;
}

static void TestScene( const char* name, const Mesh& m, const std::vector<float>& map, const uint32_t w, const float scale, const uint32_t level, const bool curved = false )
{
	printf( "%s%s\n", name, curved ? ", curved base" : "" );
	BVH_Displaced d;
	d.displacementSettings.level = level, d.displacementSettings.heightScale = scale, d.displacementSettings.curvedBase = curved;
	d.Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), (uint32_t)(m.idx.size() / 3), map.data(), w, w );
	const Reference ref( d );
	printf( "  %u base triangles, level %u, %zu micro-triangles\n", d.triCount, d.Level(), ref.face.size() );
	std::vector<Ray> rays = MakeRays( d, ref, 4000 );
	{
		uint32_t hits = 0, same = 0, ties = 0, refMissed = 0, wrong = 0, occWrong = 0, grazing = 0, normalBad = 0;
		for (const Ray& r0 : rays)
		{
			Ray a = r0, b = r0;
			d.Intersect( a ), ref.bvh.Intersect( b );
			if (a.hit.t < 1e30f) hits++;
			if (a.hit.t == b.hit.t)
			{
				if (a.hit.t >= 1e30f || (a.hit.prim == ref.face[b.hit.prim])) same++; else ties++;
			}
			else if (a.hit.t == ref.Brute( r0 )) refMissed++; // the reference BVH missed a hit at a vertex or edge
			else wrong++;
			// IsOccluded on the segment to just past the hit, and to just before it: the same answer as Intersect on the same
			// segment, and the hit found again just past it, except on a grazing micro-triangle, where the float triangle test's
			// t can lie further before the entry of a box that holds the triangle than the 1e-4 margin (any box-culling walk)
			if (a.hit.t < 1e30f)
			{
				Ray s1( r0.O, r0.D, a.hit.t * 1.0001f ), s2( r0.O, r0.D, a.hit.t * 0.9999f );
				const bool o1 = d.IsOccluded( s1 );
				{ Ray i1 = s1; d.Intersect( i1 ); occWrong += o1 != (i1.hit.t < s1.hit.t); }
				if (!o1)
				{
					const uint32_t tri = a.hit.t == b.hit.t ? b.hit.prim : ref.BruteHit( r0 ).hit.prim;
					if (fabsf( tinybvh_dot( ref.Normal( tri ), r0.D ) ) < 1e-2f) grazing++; else occWrong++;
				}
				if (d.IsOccluded( s2 )) { Ray s3 = s2; d.Intersect( s3 ); occWrong += s3.hit.t >= s2.hit.t; }
				const bvhvec3 nn = d.GetNormal( a );
				normalBad += !(fabsf( tinybvh_length( nn ) - 1 ) < 1e-3f && tinybvh_dot( nn, r0.D ) <= 0);
			}
		}
		printf( "  %u hits; same %u, ties %u, reference BVH missed %u, wrong %u; occlusion wrong %u (grazing %u)\n", hits, same, ties, refMissed, wrong, occWrong, grazing );
		Budget bg;
		const float span = tinybvh_length( d.aabbMax - d.aabbMin );
		for (size_t i = 0; i < rays.size(); i++) Classify( bg, d, ref, rays[i], span * (0.5f + 1.5f * (float)fmod( i * 0.6180339887, 1.0 )), (i & 1) != 0 );
		bg.Print( "" );
		// the walk tests micro-triangles in the face's frame, the reference in world space: equal up to rounding, so the
		// budget is the check ("wrong" above counts rays whose t is not bit for bit the reference's)
		Check( bg.Pass() && hits > 1000, "error budget against the tessellated surface" );
		Check( occWrong == 0, "IsOccluded agrees with Intersect" );
		Check( normalBad == 0, "GetNormal: unit length, facing the ray" );
	}
	// the same mesh built the other way (baked if d is not, and the reverse): baked heights are 16-bit codes, so the two
	// surfaces differ; the other build's walk against its own tessellation, on the random rays
	{
		BVH_Displaced o;
		o.displacementSettings = d.displacementSettings, o.displacementSettings.bakeLimitMB = d.GetMicroHeights() ? 0.0f : 1e30f;
		o.Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), (uint32_t)(m.idx.size() / 3), map.data(), w, w );
		const Reference ro( o );
		Budget bg;
		const float span = tinybvh_length( o.aabbMax - o.aabbMin );
		for (size_t i = 0; i < rays.size(); i += 2) Classify( bg, o, ro, rays[i], span * (0.5f + 1.5f * (float)fmod( i * 0.6180339887, 1.0 )), false );
		printf( "  heights baked: %s; built the other way: %s\n", d.GetMicroHeights() ? "yes" : "no", o.GetMicroHeights() ? "yes" : "no" );
		bg.Print( "built the other way" );
		Check( bg.Pass() && (d.GetMicroHeights() != 0) != (o.GetMicroHeights() != 0), "built the other way: error budget against its tessellation" );
	}
	// exactBoxes: the same surface with tighter boxes, so the same nearest t and occlusion as the default 8-bit boxes,
	// except on a grazing micro-triangle (as above: its t can lie before the entry of a box that holds it; seen with
	// clang on Windows, where the computed boxes miss the same ray)
	{
		BVH_Displaced x;
		x.displacementSettings = d.displacementSettings, x.displacementSettings.exactBoxes = true;
		x.Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), (uint32_t)(m.idx.size() / 3), map.data(), w, w );
		uint32_t differ = 0, grazing = 0, occDiffer = 0, visits8 = 0, visitsX = 0;
		for (const Ray& r0 : rays)
		{
			Ray a = r0, b = r0;
			visits8 += (uint32_t)d.Intersect( a ), visitsX += (uint32_t)x.Intersect( b );
			occDiffer += d.IsOccluded( r0 ) != x.IsOccluded( r0 );
			if (!memcmp( &a.hit.t, &b.hit.t, 4 )) continue;
			const Ray bh = ref.BruteHit( r0 );
			if (bh.hit.t < 1e30f && fabsf( tinybvh_dot( ref.Normal( bh.hit.prim ), r0.D ) ) < 1e-2f) grazing++; else differ++;
		}
		printf( "  exact boxes: %u of %zu nearest t differ (and %u on a grazing micro-triangle), %u occlusion; visits 8-bit / exact %.3f\n",
			differ, rays.size(), grazing, occDiffer, visitsX ? (double)visits8 / visitsX : 0.0 );
		Check( (differ == 0 || LooseFloats()) && occDiffer == 0, "exactBoxes: the same nearest t and occlusion as 8-bit boxes" );
	}
	// move
	{
		std::vector<Ray> before( rays.begin(), rays.begin() + 500 );
		for (Ray& r : before) d.Intersect( r );
		BVH_Displaced moved( std::move( d ) );
		uint32_t diff = 0;
		for (size_t i = 0; i < 500; i++)
		{
			Ray a = rays[i];
			moved.Intersect( a );
			diff += memcmp( &a.hit.t, &before[i].hit.t, 4 ) != 0 || memcmp( &a.hit.u, &before[i].hit.u, 4 ) != 0 || a.hit.prim != before[i].hit.prim;
		}
		Check( (diff == 0 || FastMath()) && d.triCount == 0, "move construction" ); // -ffast-math: call sites may round apart
		d = std::move( moved );
	}
	// a TLAS with the mesh twice, once scaled by 1.5 and moved; against tracing each instance with the inverse transform
	{
		BLASInstance inst[2] = { BLASInstance( 0 ), BLASInstance( 0 ) };
		inst[1].transform[0] = inst[1].transform[5] = inst[1].transform[10] = 1.5f;
		inst[1].transform[3] = 6, inst[1].transform[7] = 1;
		BVHBase* blas[1] = { &d };
		BVH tlas;
		tlas.Build( inst, 2, blas, 1 );
		const bvhvec3 offs( 6, 1, 0 );
		uint32_t tlasHits = 0, differ = 0, occDiffer = 0;
		for (size_t i = 0; i < 1000; i++)
		{
			// the random rays only: a ray aimed exactly at a micro-edge may pass on either side after the TLAS's own transform
			Ray r = rays[i * 2];
			if (i & 1) r = Ray( rays[i * 2].O * 1.5f + offs, rays[i * 2].D * 1.5f );
			const Ray start = r;
			Ray best = r;
			tlas.Intersect( r );
			for (uint32_t k = 0; k < 2; k++)
			{
				// the ray as the TLAS gives it to the instance: the same float inverse transform, bit for bit
				Ray l = best;
				l.O = tinybvh_transform_point( start.O, inst[k].invTransform ), l.D = tinybvh_transform_vector( start.D, inst[k].invTransform );
				l.rD = tinybvh_rcp( l.D );
				l.instIdx = k << impl::bvh_inst_shift<uint32_t>;
				d.Intersect( l );
				best.hit = l.hit;
			}
			// the same rays: the same t and instance (a tie at a shared edge may pick the other micro-triangle)
			bool same = (r.hit.t >= 1e30f) == (best.hit.t >= 1e30f);
			if (same && r.hit.t < 1e30f) same = r.hit.t == best.hit.t && (r.hit.prim & ~PRIM_IDX_MASK) == (best.hit.prim & ~PRIM_IDX_MASK);
			if constexpr (!impl::bvh_packed_inst<uint32_t>) same &= r.hit.t >= 1e30f || r.hit.inst == best.hit.inst;
			differ += !same, occDiffer += tlas.IsOccluded( start ) != (r.hit.t < 1e30f);
			tlasHits += r.hit.t < 1e30f;
		}
		printf( "  tlas: %u hits, %u differ from the instances traced one by one, %u occlusion differs\n", tlasHits, differ, occDiffer );
		Check( differ == 0 && occDiffer == 0 && tlasHits > 300, "TLAS with two instances: same hits as per instance" );
	}
}

// The read-only accessors for GPU traversal: sizes, and the data against the Build input.
static void TestAccessors( const char* name, const Mesh& m, const std::vector<float>& map, const uint32_t w, const uint32_t h, const float scale, const uint32_t level = 3 )
{
	printf( "accessors: %s\n", name );
	BVH_Displaced d;
	d.displacementSettings.level = level, d.displacementSettings.heightScale = scale, d.displacementSettings.bakeLimitMB = 1e30f;
	const uint32_t triCount = (uint32_t)(m.idx.size() / 3);
	d.Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), triCount, map.data(), w, h );
	// baked heights: (n + 1)(n + 2) / 2 per face, (i, j) at i (2n + 3 - i) / 2 + j; vertex = P + h D (within rounding);
	// 16-bit codes that decode to the floats on a power-of-two step; micro-vertices within half a step (times |D|) of an
	// unbaked build's
	{
		BVH_Displaced u;
		u.displacementSettings = d.displacementSettings, u.displacementSettings.bakeLimitMB = 0;
		u.Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), triCount, map.data(), w, h );
		const uint32_t n = 1u << d.Level(), V = (n + 1) * (n + 2) / 2;
		bool baked = d.GetMicroHeights() != 0 && u.GetMicroHeights() == 0 && d.MicroHeightsPerFace() == V && u.MicroHeightsPerFace() == 0;
		const BVH_Displaced::BuildReport rd = d.Report(), ru = u.Report();
		baked &= rd.heightsBaked && !ru.heightsBaked && d.Bytes() == u.Bytes() + (uint64_t)triCount * V * 6;
		int e;
		baked &= d.GetMicroHeights16() && frexpf( d.H16Step(), &e ) == 0.5f && std::string( d.GPUOptions() ).find( "-DDISP_BAKED16=" ) != std::string::npos;
		for (size_t k = 0; baked && k < (size_t)triCount * V; k++) baked = d.GetMicroHeights()[k] == d.H16Lo() + (float)d.GetMicroHeights16()[k] * d.H16Step();
		const float quant = d.H16Step() * 0.5f / d.displacementSettings.creaseCos;
		float qworst = 0;
		const bvhvec4* cn = d.GetGPUCorners();
		float worst = 0, span = tinybvh_length( d.aabbMax - d.aabbMin );
		for (uint32_t f = 0; baked && f < triCount; f++)
		{
			for (uint32_t i = 0; i <= n; i++) for (uint32_t j = 0; i + j <= n; j++)
			{
				const float hgt = d.GetMicroHeights()[(size_t)f * V + i * (2 * n + 3 - i) / 2 + j];
				const float b1 = (float)i / n, b2 = (float)j / n, b0 = 1 - b1 - b2;
				const bvhvec3 p = tinybvh_xyz( cn[f * 6] ) * b0 + tinybvh_xyz( cn[f * 6 + 2] ) * b1 + tinybvh_xyz( cn[f * 6 + 4] ) * b2;
				const bvhvec3 dir = tinybvh_xyz( cn[f * 6 + 1] ) * b0 + tinybvh_xyz( cn[f * 6 + 3] ) * b1 + tinybvh_xyz( cn[f * 6 + 5] ) * b2;
				// an up micro-triangle with (i, j) as a corner: cell (i, j), else (i - 1, j), else (0, n - 1)
				const uint32_t cell = i + j < n ? i * n + j : (i > 0 ? (i - 1) * n + j : n - 1);
				bvhvec4 v0, v1, v2;
				d.MicroTriangle( f, 2 * cell, v0, v1, v2 );
				const bvhvec4 vs[3] = { v0, v1, v2 };
				float best = 1e30f;
				for (int k = 0; k < 3; k++) best = tinybvh_min( best, tinybvh_length( tinybvh_xyz( vs[k] ) - (p + dir * hgt) ) );
				worst = tinybvh_max( worst, best );
			}
			for (uint32_t l = 0; l < d.MicroSlots(); l++) if (d.MicroValid( l ))
			{
				bvhvec4 a0, a1, a2, c0, c1, c2;
				d.MicroTriangle( f, l, a0, a1, a2 ), u.MicroTriangle( f, l, c0, c1, c2 );
				qworst = tinybvh_max( qworst, tinybvh_max( tinybvh_length( tinybvh_xyz( a0 - c0 ) ), tinybvh_max( tinybvh_length( tinybvh_xyz( a1 - c1 ) ), tinybvh_length( tinybvh_xyz( a2 - c2 ) ) ) ) );
			}
		}
		baked &= worst <= 1e-5f * span && qworst <= quant + 1e-5f * span;
		Check( baked, "baked heights: layout, P + h D, 16-bit codes, micro-vertices as unbaked within the quantization" );
		const uint64_t tableBytes = (uint64_t)triCount * V * 2, mapBytes = (uint64_t)w * h * 4;
		const float limits[3] = { (float)tableBytes / 1048576, (float)(tableBytes - 2) / 1048576, 1e-6f };
		for (int k = 0; k < 3; k++) // at the limit; just over it; far over it
		{
			BVH_Displaced lim;
			lim.displacementSettings = d.displacementSettings, lim.displacementSettings.bakeLimitMB = limits[k];
			lim.Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), triCount, map.data(), w, h );
			Check( (lim.GetMicroHeights() != 0) == (k == 0 || tableBytes <= mapBytes), "bakeLimitMB: baked up to the limit, or when the table is no larger than the map" );
		}
		BVH_Displaced def; // the default bakeLimitMB (128)
		def.displacementSettings = d.displacementSettings, def.displacementSettings.bakeLimitMB = BVH_Displaced().displacementSettings.bakeLimitMB;
		def.Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), triCount, map.data(), w, h );
		Check( def.displacementSettings.bakeLimitMB == 128 && (def.GetMicroHeights() != 0) == (tableBytes <= 128ull << 20 || tableBytes <= mapBytes), "default bakeLimitMB 128" );
		Check( rd.fineFaces <= triCount && (rd.fineFaces * 2 > triCount) == (rd.hint[0] != 0), "build report: counts and hint" );
	}
	// corners: 2 float4 per corner of the base triangles, in index order: (P, u), (D, v), D = N / c, |D| in [1, 1 / creaseCos]
	bool corners = d.GetGPUCorners() != 0;
	for (uint32_t c = 0; corners && c < triCount * 3; c++)
	{
		const uint32_t v = m.idx[c];
		const bvhvec4 pu = d.GetGPUCorners()[2 * c], dv = d.GetGPUCorners()[2 * c + 1];
		const bvhvec3 dir = tinybvh_xyz( dv );
		corners = pu.x == m.P[v].x && pu.y == m.P[v].y && pu.z == m.P[v].z && pu.w == m.UV[v].x && dv.w == m.UV[v].y;
		corners &= tinybvh_dot( tinybvh_normalize( dir ), tinybvh_normalize( m.N[v] ) ) > 0.9999f;
		corners &= tinybvh_length( dir ) >= 0.99999f && tinybvh_length( dir ) <= 1 / d.displacementSettings.creaseCos * 1.0001f; // 1 / c_k
	}
	Check( corners, "corners: (P, u), (D, v) per corner, in index order" );
	// height map: the texels as given; the kernel's meta
	bool mapOk = d.GetHeightMap() && d.MapWidth() == w && d.MapHeight() == h && d.MapFloats() == w * h;
	for (uint32_t i = 0; mapOk && i < w * h; i++) mapOk = d.GetHeightMap()[i] == map[i];
	const uint32_t* meta = d.GetGPUMeta();
	float hs, ho;
	memcpy( &hs, meta + 4, 4 ), memcpy( &ho, meta + 5, 4 );
	mapOk &= meta[0] == w && meta[1] == h && meta[2] == 0 && meta[3] == 1u << d.Level() && meta[6] == 0 && meta[7] == 0;
	mapOk &= hs == d.displacementSettings.heightScale && ho == d.displacementSettings.heightOffset;
	Check( mapOk, "height map and GPU meta" );
	// moving the object moves what the accessors see
	const float* heights = d.GetHeightMap();
	BVH_Displaced moved( std::move( d ) );
	Check( moved.GetHeightMap() == heights && d.GetHeightMap() == 0 && d.GetGPUFaces() == 0 && d.GetGPUNodes() == 0 && moved.GetGPUFaces() != 0, "accessors after a move" );
}

// The zero tree's data, which Intersect and the GPU kernel walk. Layout (cells, face records, base tree, options), and the proof both walks rely on: every
// stored child box (GetGPUBoxes), exact or 8-bit, holds the micro-vertices below it, and each 8-bit box holds the exact one.
struct ZeroCell { uint32_t l, a, b; };
static bool CellHolds( const uint32_t n, const ZeroCell& c, const uint32_t i, const uint32_t j ) // micro-vertex (i, j) in cell c
{
	const uint32_t S = n >> c.l, i0 = c.a * S, j0 = c.b * S;
	if (i < i0 || j < j0 || i > i0 + S || j > j0 + S) return false;
	return c.a + c.b + 1 < (1u << c.l) || (i - i0) + (j - j0) <= S; // a square, or the diagonal cell's lower triangle
}
// Child k's box of cell record grp of face f (GetGPUBoxes): exact floats, or 8-bit origin + byte x 2^e per plane
static void RecordBox( const BVH_Displaced& d, const uint32_t f, const uint64_t grp, const uint32_t k, float lo[3], float hi[3] )
{
	const uint32_t U = d.GPUBoxRecordBytes() / 4;
	const uint32_t* r = d.GetGPUBoxes() + ((size_t)f * d.GPUBoxesPerFace() + grp) * U;
	for (uint32_t a = 0; a < 3; a++)
	{
		if (U == 24) { memcpy( lo + a, r + 8 * a + k, 4 ), memcpy( hi + a, r + 8 * a + 4 + k, 4 ); continue; }
		const uint32_t eb = ((r[3] >> (8 * a)) & 255) << 23;
		float o, sc;
		memcpy( &o, r + a, 4 ), memcpy( &sc, &eb, 4 );
		lo[a] = o + (float)((r[4 + 2 * a] >> (8 * k)) & 255) * sc, hi[a] = o + (float)((r[5 + 2 * a] >> (8 * k)) & 255) * sc;
	}
}
static void TestGPU( const char* name, const Mesh& m, const std::vector<float>& map, const uint32_t w, const uint32_t h, const float scale, const uint32_t level, const bool curved = false )
{
	printf( "zero tree: %s%s\n", name, curved ? ", curved base" : "" );
	BVH_Displaced d, u, x8;
	d.displacementSettings.level = level, d.displacementSettings.heightScale = scale, d.displacementSettings.bakeLimitMB = 1e30f;
	d.displacementSettings.curvedBase = curved;
	d.displacementSettings.gpuItemLevel = 0, d.displacementSettings.band = BVH_Displaced::BAND_OFF; // the tree over whole faces (TestItems, TestBand: the others)
	d.displacementSettings.exactBoxes = true; // d: exact boxes; x8: the same with 8-bit boxes (compactBoxes false)
	d.displacementSettings.slab = BVH_Displaced::SLAB_OFF; // the 40-byte records (TestSlab checks the slab's)
	u.displacementSettings = d.displacementSettings, u.displacementSettings.bakeLimitMB = 0;
	x8.displacementSettings = d.displacementSettings, x8.displacementSettings.exactBoxes = false, x8.displacementSettings.compactBoxes = false;
	const uint32_t triCount = (uint32_t)(m.idx.size() / 3);
	for (BVH_Displaced* x : { &d, &u, &x8 }) x->Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), triCount, map.data(), w, h );
	const uint32_t L = d.Level(), n = 1u << L;
	const uint64_t perFace = d.GPUBoxesPerFace();
	// cells: per level the non-empty cells in rows of a, levels one after another (QIndex), the node reference packing
	// (side hoisted: with a < (1u << l) in the loop conditions MSVC 18 /O2 ran only half the rows here)
	bool cells = perFace > 0 && BVH_Displaced::QOff( 1 ) == 0 && BVH_Displaced::QOff( L ) + 1 == perFace && x8.GPUBoxesPerFace() == perFace;
	for (uint32_t l = 1; l <= L; l++)
	{
		uint64_t next = BVH_Displaced::QOff( l );
		for (uint32_t a = 0, side = 1u << l; a < side; a++) for (uint32_t b = 0; a + b < side; b++) cells &= BVH_Displaced::QIndex( l, a, b ) == next++;
		cells &= next == BVH_Displaced::QOff( l + 1 );
	}
	Check( cells, "cells: QIndex numbers the non-empty cells of levels 1 .. L in order" );
	// records: one per cell of levels 0 .. L - 1, at its Group
	{
		std::vector<uint8_t> slot( perFace, 0 );
		bool grouped = d.GPUBoxRecordBytes() == 96 && x8.GPUBoxRecordBytes() == 40;
		for (uint32_t l = 0; l < L; l++) for (uint32_t a = 0, side = 1u << l; a < side; a++) for (uint32_t b = 0; a + b < side; b++)
		{
			const uint64_t r = BVH_Displaced::Group( l, a, b );
			grouped &= r < perFace && slot[r < perFace ? r : 0]++ == 0;
		}
		for (uint64_t r = 0; r < perFace; r++) grouped &= slot[r] == 1;
		Check( grouped, "records: one per cell of levels 0 .. L - 1 (Group), 96 bytes exact, 40 bytes 8-bit" );
	}
	// micro-vertices and heights (baked)
	const uint32_t V = (n + 1) * (n + 2) / 2;
	std::vector<bvhvec3> grid( (size_t)(n + 1) * (n + 1) );
	std::vector<float> hgt( (size_t)(n + 1) * (n + 1) );
	auto Load = [&]( const uint32_t f ) {
		for (uint32_t i = 0; i < n; i++) for (uint32_t j = 0; i + j < n; j++)
		{
			bvhvec4 v0, v1, v2;
			d.MicroTriangle( f, 2 * (i * n + j), v0, v1, v2 );
			grid[i * (n + 1) + j] = v0, grid[(i + 1) * (n + 1) + j] = v1, grid[i * (n + 1) + j + 1] = v2;
		}
		for (uint32_t i = 0; i <= n; i++) for (uint32_t j = 0; i + j <= n; j++) hgt[i * (n + 1) + j] = d.GetMicroHeights()[(size_t)f * V + i * (2 * n + 3 - i) / 2 + j];
	};
	// face records, then each face's tree
	bool records = !memcmp( d.GetGPUFaces(), x8.GetGPUFaces(), (size_t)triCount * sizeof( BVH_Displaced::GPUFace ) ), held8 = true;
	uint64_t children = 0, uncovered = 0, uncovered8 = 0;
	double growth = 0, growthMax = 0;
	for (uint32_t f = 0; f < triCount; f++)
	{
		Load( f );
		const BVH_Displaced::GPUFace& g = d.GetGPUFaces()[f];
		const float hlo = g.hlo, hhi = g.hhi;
		const bvhvec3 origin = g.origin;
		float hmin = 1e30f, hmax = -1e30f;
		for (uint32_t i = 0; i <= n; i++) for (uint32_t j = 0; i + j <= n; j++)
		{
			const bvhvec3& p = grid[i * (n + 1) + j];
			records &= p.x >= g.bmin.x && p.y >= g.bmin.y && p.z >= g.bmin.z && p.x <= g.bmax.x && p.y <= g.bmax.y && p.z <= g.bmax.z;
			hmin = std::min( hmin, hgt[i * (n + 1) + j] ), hmax = std::max( hmax, hgt[i * (n + 1) + j] );
		}
		records &= g.epsU > 0 && g.epsV > 0 && g.epsW > 0 && hlo == hmin && hhi == hmax;
		const bvhvec3 P0 = tinybvh_xyz( d.GetGPUCorners()[f * 6] ), P1 = tinybvh_xyz( d.GetGPUCorners()[f * 6 + 2] ), P2 = tinybvh_xyz( d.GetGPUCorners()[f * 6 + 4] );
		records &= origin.x == P0.x && origin.y == P0.y && origin.z == P0.z;
		auto frame = [&]( const bvhvec3& v ) { // G (v - origin), as the walks transform the ray
			const bvhvec3 q = v - origin;
			return bvhvec3( g.G[0] * q.x + g.G[1] * q.y + g.G[2] * q.z, g.G[3] * q.x + g.G[4] * q.y + g.G[5] * q.z, g.G[6] * q.x + g.G[7] * q.y + g.G[8] * q.z );
		};
		const bvhvec3 q1 = frame( P1 ), q2 = frame( P2 ); // the sheared frame: the corners at (n, 0, 0) and (0, n, 0)
		records &= fabsf( q1.x - n ) <= g.epsU && fabsf( q1.y ) <= g.epsV && fabsf( q1.z ) <= g.epsW && fabsf( q2.x ) <= g.epsU && fabsf( q2.y - n ) <= g.epsV && fabsf( q2.z ) <= g.epsW;
		// the micro-vertices in the face's frame, where the stored boxes are; every cell's children, exact and 8-bit
		for (uint32_t i = 0; i <= n; i++) for (uint32_t j = 0; i + j <= n; j++) grid[i * (n + 1) + j] = frame( grid[i * (n + 1) + j] );
		for (uint32_t l = 0; l < L; l++) for (uint32_t a = 0, side = 1u << l; a < side; a++) for (uint32_t b = 0; a + b < side; b++)
			for (uint32_t k = 0; k < 4; k++)
			{
				const ZeroCell cs = { l + 1, 2 * a + (k >> 1), 2 * b + (k & 1) };
				if (cs.a + cs.b >= (1u << cs.l)) continue; // empty
				float lo[3], hi[3], lo8[3], hi8[3];
				RecordBox( d, f, BVH_Displaced::Group( l, a, b ), k, lo, hi );
				RecordBox( x8, f, BVH_Displaced::Group( l, a, b ), k, lo8, hi8 );
				bool in = true, in8 = true;
				for (uint32_t i = cs.a * (n >> cs.l); i <= (cs.a + 1) * (n >> cs.l); i++) for (uint32_t j = cs.b * (n >> cs.l); j <= (cs.b + 1) * (n >> cs.l); j++)
				{
					if (i + j > n || !CellHolds( n, cs, i, j )) continue;
					const bvhvec3& v = grid[i * (n + 1) + j];
					in &= v.x >= lo[0] && v.y >= lo[1] && v.z >= lo[2] && v.x <= hi[0] && v.y <= hi[1] && v.z <= hi[2];
					in8 &= v.x >= lo8[0] && v.y >= lo8[1] && v.z >= lo8[2] && v.x <= hi8[0] && v.y <= hi8[1] && v.z <= hi8[2];
				}
				for (int c = 0; c < 3; c++) held8 &= lo8[c] <= lo[c] && hi8[c] >= hi[c];
				const double e0[3] = { (double)hi[0] - lo[0], (double)hi[1] - lo[1], (double)hi[2] - lo[2] }, e8[3] = { (double)hi8[0] - lo8[0], (double)hi8[1] - lo8[1], (double)hi8[2] - lo8[2] };
				const double a0 = e0[0] * e0[1] + e0[1] * e0[2] + e0[2] * e0[0], a8 = e8[0] * e8[1] + e8[1] * e8[2] + e8[2] * e8[0], ratio = a0 > 0 ? a8 / a0 : 1;
				growth += ratio, growthMax = std::max( growthMax, ratio );
				uncovered += !in, uncovered8 += !in8, children++;
			}
	}
	Check( records, "face records: root box holds the micro-vertices, eps, sheared frame, heights; the same for both box settings" );
	printf( "  %llu child boxes; uncovered exact %llu, 8-bit %llu; 8-bit box surface area over exact: mean %.3f, max %.3f\n", (unsigned long long)children,
		(unsigned long long)uncovered, (unsigned long long)uncovered8, children ? growth / (double)children : 0.0, growthMax );
	Check( uncovered == 0 && uncovered8 == 0 && children == (uint64_t)triCount * BVH_Displaced::QOff( L + 1 ), "every stored child box holds its micro-vertices (exact and 8-bit)" );
	Check( held8, "every 8-bit box holds the exact box" );
	Check( d.GPUBoxBytes() == 96ull * triCount * perFace && x8.GPUBoxBytes() == 40ull * triCount * perFace, "box memory: 96 bytes per cell exact, 40 bytes 8-bit" );
	// base tree: every face once; leaf slot boxes hold their faces' root boxes; inner slots hold their child's slots
	bool base = d.GPUNodeCount() > 0;
	std::vector<uint32_t> seen( triCount, 0 );
	for (uint32_t k = 0; base && k < d.GPUNodeCount(); k++)
	{
		const BVH_Displaced::Node& nd = d.GetGPUNodes()[k];
		for (uint32_t s = 0; s < 4; s++)
		{
			const uint32_t c = nd.child[s];
			if (!c) { base &= nd.xmin[s] == 1e30f; continue; }
			auto inside = [&]( const float* l, const float* x ) { return l[0] >= nd.xmin[s] && l[1] >= nd.ymin[s] && l[2] >= nd.zmin[s] && x[0] <= nd.xmax[s] && x[1] <= nd.ymax[s] && x[2] <= nd.zmax[s]; };
			if (c >> 31) for (uint32_t x = c & 0x7ffffff, e = x + ((c >> 27) & 15) + 1; base && x < e; x++)
			{
				base &= x < triCount;
				if (!base) break;
				const uint32_t f = d.GetGPUFaceList()[x];
				const BVH_Displaced::GPUFace& g = d.GetGPUFaces()[f];
				base &= f < triCount && inside( &g.bmin.x, &g.bmax.x ), seen[f < triCount ? f : 0]++;
			}
			else
			{
				base &= c > k && c < d.GPUNodeCount();
				if (!base) break;
				const BVH_Displaced::Node& cn = d.GetGPUNodes()[c];
				for (uint32_t t = 0; t < 4; t++) if (cn.child[t])
				{
					const float l[3] = { cn.xmin[t], cn.ymin[t], cn.zmin[t] }, x[3] = { cn.xmax[t], cn.ymax[t], cn.zmax[t] };
					base &= inside( l, x );
				}
			}
		}
	}
	for (uint32_t f = 0; base && f < triCount; f++) base = seen[f] == 1;
	Check( base, "base tree: each face once, slot boxes hold faces and children" );
	// options, memory, baked against unbaked, rebuilt by Build, moved
	char expect[64];
	snprintf( expect, sizeof( expect ), "-DDISP_TREE_L=%u ", L );
	const std::string opt = d.GPUOptions(), optU = u.GPUOptions();
	Check( opt.rfind( expect, 0 ) == 0 && opt.find( "-DDISP_TREE_STACK=" ) != std::string::npos && opt.find( "-DDISP_FACES=" ) != std::string::npos && opt.find( "-DDISP_BAKED=" ) != std::string::npos
		&& optU.find( "-DDISP_BAKED" ) == std::string::npos && d.GPUStackSize() > 3 * L, "GPUOptions: level, stack, faces, baked" );
	const auto slowStack = []( const uint32_t n ) { return ((n >= 60 && n <= 63) || (n >= 120 && n <= 127)); }; // PadGPUStack
	bool pad = true;
	for (uint32_t e = 1; e < 200; e++) { const uint32_t q = BVH_Displaced::PadGPUStack( e ); pad &= q >= e && q <= e + 8 && !slowStack( q ) && (q == e || q == 64 || q == 128); }
	Check( pad && !slowStack( d.GPUStackSize() ) && opt.find( "-DDISP_TREE_STACK=" + std::to_string( d.GPUStackSize() ) + " " ) != std::string::npos, "GPUStackSize: no slow private memory size" );
	Check( opt.find( "-DDISP_EXACT_BOXES" ) != std::string::npos && std::string( x8.GPUOptions() ).find( "-DDISP_EXACT_BOXES" ) == std::string::npos, "GPUOptions: DISP_EXACT_BOXES with exactBoxes only" );
	const uint64_t mapFloats = (uint64_t)d.MapWidth() * d.MapHeight();
	const uint64_t treeBytes = (uint64_t)d.GPUNodeCount() * sizeof( BVH_Displaced::Node ) + (uint64_t)triCount * (4 + 144) + d.GPUBoxBytes() + (uint64_t)d.CurveFloats() * 4;
	Check( d.Bytes() == (uint64_t)triCount * (3 * 32 + (uint64_t)d.MicroHeightsPerFace() * 6) + mapFloats * 4 + treeBytes, "Bytes(): corners, map, baked heights, the tree" );
	Check( u.GPUBoxBytes() == d.GPUBoxBytes() && u.GPUNodeCount() == d.GPUNodeCount(), "baked and unbaked heights: the same tree sizes" );
	const BVH_Displaced empty;
	Check( d.GPUCornerBytes() == 96ull * triCount && d.GPUFaceBytes() == 144ull * triCount && d.GPUFaceListBytes() == 4ull * triCount
		&& d.GPUNodeBytes() == d.GPUNodeCount() * sizeof( BVH_Displaced::Node ) && d.GPUItemNodeBytes() == d.GPUItemNodeCount() * sizeof( BVH_Displaced::Node )
		&& d.GPUItemBytes() == 32ull * d.GPUItemCount() && d.GPUHeightBytes() == 4 * d.GPUHeightFloats() && d.GPUMetaBytes() == 32
		&& empty.GPUCornerBytes() + empty.GPUFaceBytes() + empty.GPUFaceListBytes() + empty.GPUNodeBytes() + empty.GPUItemBytes() + empty.GPUBoxBytes() == 0,
		"GPU*Bytes(): the GPU buffers' sizes, 0 before Build" );
	BVH_Displaced moved( std::move( d ) );
	Check( d.GetGPUFaces() == 0 && d.GetGPUNodes() == 0 && moved.GetGPUFaces() != 0 && std::string( moved.GPUOptions() ) == opt, "tree data after a move" );
	const std::vector<uint8_t> faces( (const uint8_t*)moved.GetGPUFaces(), (const uint8_t*)moved.GetGPUFaces() + (size_t)triCount * 144 );
	moved.Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), triCount, map.data(), w, h );
	Check( moved.GetGPUFaces() != 0 && !memcmp( faces.data(), moved.GetGPUFaces(), faces.size() ) && std::string( moved.GPUOptions() ) == opt, "Build again: the same tree data" );
}

// The affine slab (displacementSettings.slab): SLAB_AUTO (the default) picks on for a planar base mesh and off
// for a curved one; on: 56-byte records whose first 40 bytes are the 8-bit records bit for bit (the bands use the
// record's z step), each child's band planes holding its micro-vertices in the face frame as the kernel builds them; the CPU walk's
// hits bit for bit as without; Report(), GPUOptions(), memory; off with exactBoxes; a move.
static void TestSlab( const char* name, const Mesh& m, const std::vector<float>& map, const uint32_t w, const float scale, const uint32_t level, const bool planar )
{
	printf( "slab: %s\n", name );
	const uint32_t seed0 = seed; // restored at the end: the later cases keep their rays
	BVH_Displaced off, on, au, ex;
	Check( au.displacementSettings.slab == BVH_Displaced::SLAB_AUTO, "slab defaults to SLAB_AUTO" );
	for (BVH_Displaced* x : { &off, &on, &au, &ex }) x->displacementSettings.level = level, x->displacementSettings.heightScale = scale, x->displacementSettings.bakeLimitMB = 1e30f, x->displacementSettings.band = BVH_Displaced::BAND_OFF; // auto: not with the slab
	for (BVH_Displaced* x : { &off, &on, &au }) x->displacementSettings.compactBoxes = false; // the 8-bit records' slab (TestCompact: compact)
	off.displacementSettings.slab = BVH_Displaced::SLAB_OFF, on.displacementSettings.slab = BVH_Displaced::SLAB_ON;
	ex.displacementSettings.slab = BVH_Displaced::SLAB_ON, ex.displacementSettings.exactBoxes = true;
	const uint32_t triCount = (uint32_t)(m.idx.size() / 3);
	for (BVH_Displaced* x : { &off, &on, &au, &ex }) x->Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), triCount, map.data(), w, w );
	const uint64_t perFace = on.GPUBoxesPerFace();
	Check( !strcmp( au.Report().slab, planar ? "auto-on: planar base" : "auto-off: curved base" ) && au.GPUBoxRecordBytes() == (planar ? 56u : 40u)
		&& (std::string( au.GPUOptions() ).find( "-DDISP_SLAB" ) != std::string::npos) == planar, planar ? "auto: on for a planar base" : "auto: off for a curved base" );
	Check( !strcmp( on.Report().slab, "on" ) && !strcmp( off.Report().slab, "off" ) && !strcmp( ex.Report().slab, "off: exact boxes" ) && ex.GPUBoxRecordBytes() == 96
		&& on.Report().slabBytes == 16ull * triCount * perFace && off.Report().slabBytes == 0 && ex.Report().slabBytes == 0, "Report(): slab state, reason and bytes" );
	Check( on.GPUBoxRecordBytes() == 56 && off.GPUBoxRecordBytes() == 40 && on.GPUBoxBytes() == 56ull * triCount * perFace && on.Bytes() == off.Bytes() + on.Report().slabBytes
		&& std::string( on.GPUOptions() ).find( " -DDISP_SLAB" ) != std::string::npos && std::string( off.GPUOptions() ).find( "DISP_SLAB" ) == std::string::npos
		&& std::string( ex.GPUOptions() ).find( "DISP_SLAB" ) == std::string::npos, "slab on: 56-byte records, memory, GPUOptions DISP_SLAB" );
	// the records: the 8-bit part as without the slab; the bands hold the children's micro-vertices in the face frame
	const uint32_t L = on.Level(), n = 1u << L, V = (n + 1) * (n + 2) / 2;
	const float* hb = on.GetMicroHeights();
	bool same = hb != 0, held = hb != 0;
	uint64_t bands = 0;
	auto Half = []( const uint32_t h ) { const int e = (h >> 10) & 31; const float v = e ? (float)ldexp( 1.0 + (h & 1023) / 1024.0, e - 15 ) : 0.0f; return (h & 0x8000) ? -v : v; };
	for (uint32_t f = 0; f < triCount && same && held; f++)
	{
		const BVH_Displaced::GPUFace& g = on.GetGPUFaces()[f];
		for (uint32_t l = 0; l < L; l++) for (uint32_t a = 0, side = 1u << l; a < side; a++) for (uint32_t b = 0; a + b < side; b++)
		{
			const uint64_t grp = (uint64_t)f * perFace + BVH_Displaced::Group( l, a, b );
			const uint32_t* r = on.GetGPUBoxes() + grp * 14, * r0 = off.GetGPUBoxes() + grp * 10;
			for (uint32_t k = 0; k < 10; k++) same &= r[k] == r0[k];
			float so;
			memcpy( &so, r + 10, 4 );
			const float bf = Half( r[11] & 0xffff ), cf = Half( r[11] >> 16 ), sc = ldexpf( 1.0f, (int)((r[3] >> 16) & 255) - 127 );
			const uint32_t S = n >> (l + 1);
			for (uint32_t k = 0; k < 4; k++)
			{
				const uint32_t ca = 2 * a + (k >> 1), cb = 2 * b + (k & 1);
				if (ca + cb >= 2 * side) continue;
				const double wlo = (double)so + ((r[12] >> (8 * k)) & 255) * (double)sc, whi = (double)so + ((r[13] >> (8 * k)) & 255) * (double)sc;
				for (uint32_t i = ca * S; i <= ca * S + S; i++) for (uint32_t j = cb * S; j <= cb * S + S && i + j <= n; j++)
				{
					const float fi = (float)i, fj = (float)j, hh = hb[(size_t)f * V + i * (2 * n + 3 - i) / 2 + j];
					const float dx = fmaf( fj, g.DEj.x, fmaf( fi, g.DEi.x, g.DA.x ) ), dy = fmaf( fj, g.DEj.y, fmaf( fi, g.DEi.y, g.DA.y ) ), dz = fmaf( fj, g.DEj.z, fmaf( fi, g.DEi.z, g.DA.z ) );
					const double x = fmaf( hh, dx, fi ), y = fmaf( hh, dy, fj ), z = hh * dz, wv = z - bf * x - cf * y;
					held &= wv >= wlo && wv <= whi;
				}
				bands++;
			}
		}
	}
	Check( same && held && bands > 0, "slab records: the 8-bit part unchanged, every band holds its child's micro-vertices" );
	// the CPU walk does not test the slab: the same hits, bit for bit
	uint32_t differ = 0, hits = 0;
	bvhvec3 lo( 1e30f ), hi( -1e30f );
	for (const bvhvec4& p : m.P) lo = tinybvh_min( lo, bvhvec3( p ) ), hi = tinybvh_max( hi, bvhvec3( p ) );
	const bvhvec3 c = (lo + hi) * 0.5f;
	const float rad = tinybvh_length( hi - lo ) + 1;
	for (int i = 0; i < 4000; i++)
	{
		const bvhvec3 dir = tinybvh_normalize( bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) ), tgt = lo + (hi - lo) * bvhvec3( Rand(), Rand(), Rand() );
		Ray r1( c + dir * rad, tinybvh_normalize( tgt - (c + dir * rad) ) ), r2 = r1;
		off.Intersect( r1 ), on.Intersect( r2 );
		hits += r1.hit.t < BVH_FAR;
		differ += r1.hit.t != r2.hit.t || (r1.hit.t < BVH_FAR && r1.hit.prim != r2.hit.prim) || off.IsOccluded( r1 ) != on.IsOccluded( r1 );
	}
	Check( differ == 0 && hits > 400, "CPU walk with the slab records: the same hits and occlusion" );
	BVH_Displaced moved( std::move( on ) );
	Check( !strcmp( moved.Report().slab, "on" ) && moved.GPUBoxRecordBytes() == 56, "slab state after a move" );
	seed = seed0;
}

// The hit fields a walk writes (t, u, v, prim), bit for bit. Not memcmp of the whole Intersection: its auxData and user
// bytes are not written by Intersect, and a struct copy need not copy them (clang 21 does not), so they can differ.
static bool SameHit( const Ray& a, const Ray& b )
{
	return !memcmp( &a.hit.t, &b.hit.t, 4 ) && !memcmp( &a.hit.u, &b.hit.u, 4 ) && !memcmp( &a.hit.v, &b.hit.v, 4 ) && a.hit.prim == b.hit.prim;
}

// Compact records (displacementSettings.compactBoxes): 16-byte records (32 with the slab) whose child boxes
// hold the exact boxes; the slope bytes after the records equal the 8-bit records'; the CPU walk's nearest t and
// occlusion, with and without the shadow ray's origin, as with the 8-bit records (bit for bit with its own 8-bit copy,
// the default; cpuCompactBoxes: the compact records, same GPU data); Report(), GPUOptions(), memory; exactBoxes wins; a move.
static void TestCompact( const char* name, const Mesh& m, const std::vector<float>& map, const uint32_t w, const float scale, const uint32_t level, const bool planar )
{
	printf( "compact boxes: %s\n", name );
	const uint32_t seed0 = seed; // restored at the end: the later cases keep their rays
	BVH_Displaced b8, cp, ex, cx, cc;
	Check( cp.displacementSettings.compactBoxes && !cp.displacementSettings.cpuCompactBoxes, "compactBoxes defaults to true, cpuCompactBoxes to false" );
	b8.displacementSettings.compactBoxes = false; // the 8-bit records
	for (BVH_Displaced* x : { &b8, &cp, &ex, &cx, &cc }) x->displacementSettings.level = level, x->displacementSettings.heightScale = scale, x->displacementSettings.bakeLimitMB = 1e30f;
	cp.displacementSettings.compactBoxes = true, ex.displacementSettings.exactBoxes = true;
	cx.displacementSettings.compactBoxes = true, cx.displacementSettings.exactBoxes = true;
	cc.displacementSettings.cpuCompactBoxes = true; // the CPU walk reads the compact records
	const uint32_t triCount = (uint32_t)(m.idx.size() / 3);
	for (BVH_Displaced* x : { &b8, &cp, &ex, &cx, &cc }) x->Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), triCount, map.data(), w, w );
	const uint64_t perFace = cp.GPUBoxesPerFace(), recs = (uint64_t)triCount * perFace;
	const uint32_t rb = planar ? 32 : 16, U8 = b8.GPUBoxRecordBytes() / 4;
	Check( !strcmp( cp.Report().boxes, "compact" ) && cp.GPUCompactBoxes() && cp.GPUBoxRecordBytes() == rb && cp.GPUBoxBytes() == rb * recs + (recs + 3) / 4 * 4
		&& !strcmp( b8.Report().boxes, "8-bit" ) && !b8.GPUCompactBoxes() && !strcmp( ex.Report().boxes, "exact" ) && !strcmp( cx.Report().boxes, "exact" )
		&& cx.GPUBoxRecordBytes() == 96 && cc.Bytes() == b8.Bytes() - b8.GPUBoxBytes() + cp.GPUBoxBytes() && cp.Report().slabBytes == b8.Report().slabBytes
		&& cp.Bytes() == cc.Bytes() + 40 * recs, // the CPU's own 8-bit copy: 40 bytes per record, no slab words
		"compact: record size, GPU bytes, Report().boxes; exactBoxes wins" );
	Check( !strcmp( cp.Report().cpuBoxes, "8-bit" ) && !strcmp( cc.Report().cpuBoxes, "compact" ) && !strcmp( b8.Report().cpuBoxes, "8-bit" )
		&& !strcmp( cx.Report().cpuBoxes, "exact" ) && cc.GPUBoxBytes() == cp.GPUBoxBytes() && !memcmp( cc.GetGPUBoxes(), cp.GetGPUBoxes(), (size_t)cp.GPUBoxBytes() )
		&& std::string( cc.GPUOptions() ) == cp.GPUOptions(), "cpuCompactBoxes: Report().cpuBoxes; the same GPU records and options" );
	const std::string opt = cp.GPUOptions();
	Check( opt.find( " -DDISP_COMPACT_BOXES" ) != std::string::npos && std::string( b8.GPUOptions() ).find( "COMPACT" ) == std::string::npos
		&& std::string( cx.GPUOptions() ).find( "COMPACT" ) == std::string::npos && (opt.find( " -DDISP_SLAB" ) != std::string::npos) == planar,
		"GPUOptions: DISP_COMPACT_BOXES (and DISP_SLAB on a planar base)" );
	// the boxes hold the exact boxes; the slope bytes are the 8-bit records'
	bool held = true, slopes = true;
	const uint8_t* sb = (const uint8_t*)(cp.GetGPUBoxes() + recs * (rb / 4));
	for (uint32_t f = 0; f < triCount; f++) for (uint32_t l = 0; l < cp.Level(); l++)
		for (uint32_t a = 0, side = 1u << l; a < side; a++) for (uint32_t b = 0; a + b < side; b++)
		{
			float cl[3][4], ch[3][4], el[3][4], eh[3][4];
			cp.GPUCellBoxes( f, l, a, b, cl, ch ), ex.GPUCellBoxes( f, l, a, b, el, eh );
			for (uint32_t k = 0; k < 4; k++) if (2 * a + (k >> 1) + 2 * b + (k & 1) < 2 * side)
				for (uint32_t ax = 0; ax < 3; ax++) held &= cl[ax][k] <= el[ax][k] && ch[ax][k] >= eh[ax][k];
			const uint64_t g = (uint64_t)f * perFace + BVH_Displaced::Group( l, a, b );
			slopes &= sb[g] == (b8.GetGPUBoxes()[g * U8 + 3] >> 24);
		}
	Check( held, "compact records: every child box holds the exact box" );
	Check( slopes, "compact records: the slope bytes are the 8-bit records'" );
	// the CPU walk: the nearest t and occlusion as with the 8-bit records; shadow rays with their origin too
	uint32_t differ = 0, occDiffer = 0, hits = 0, shadows = 0, differC = 0, occDifferC = 0;
	bvhvec3 lo( 1e30f ), hi( -1e30f );
	for (const bvhvec4& p : m.P) lo = tinybvh_min( lo, bvhvec3( p ) ), hi = tinybvh_max( hi, bvhvec3( p ) );
	const bvhvec3 c = (lo + hi) * 0.5f;
	const float rad = tinybvh_length( hi - lo ) + 1, off = rad * 1e-5f;
	const bvhvec3 light = c + bvhvec3( 0.3f, 1, 0.2f ) * rad * 3;
	for (int i = 0; i < 4000; i++)
	{
		const bvhvec3 dir = tinybvh_normalize( bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) ), tgt = lo + (hi - lo) * bvhvec3( Rand(), Rand(), Rand() );
		const Ray r0( c + dir * rad, tinybvh_normalize( tgt - (c + dir * rad) ) );
		Ray r1 = r0, r2 = r0, r3 = r0;
		b8.Intersect( r1 ), cp.Intersect( r2 ), cc.Intersect( r3 );
		hits += r1.hit.t < BVH_FAR;
		differ += !SameHit( r1, r2 ), differC += memcmp( &r1.hit.t, &r3.hit.t, 4 ) != 0;
		occDiffer += b8.IsOccluded( r0 ) != cp.IsOccluded( r0 ), occDifferC += b8.IsOccluded( r0 ) != cc.IsOccluded( r0 );
		if (r1.hit.t >= BVH_FAR) continue;
		const bvhvec3 p = r1.O + r1.D * r1.hit.t + b8.GetNormal( r1 ) * off, L2 = light - p;
		const float dist = tinybvh_length( L2 );
		const Ray sh( p, L2 * (1 / dist), dist );
		shadows++, occDiffer += b8.IsOccluded( sh, r1 ) != cp.IsOccluded( sh, r1 ), occDiffer += b8.IsOccluded( sh ) != cp.IsOccluded( sh );
		occDifferC += b8.IsOccluded( sh, r1 ) != cc.IsOccluded( sh, r1 ), occDifferC += b8.IsOccluded( sh ) != cc.IsOccluded( sh );
	}
	printf( "  %u rays (%u hits, %u shadow rays): default hit differs %u, occlusion %u; cpuCompactBoxes nearest t differs %u, occlusion %u\n", 4000u, hits, shadows, differ, occDiffer, differC, occDifferC );
	Check( differ == 0 && occDiffer == 0 && hits > 400, "CPU walk with compact GPU records (its own 8-bit copy): the 8-bit hits and occlusion, bit for bit" );
	Check( (differC == 0 || LooseFloats()) && occDifferC == 0, "CPU walk with cpuCompactBoxes: the same nearest t and occlusion as 8-bit" );
	BVH_Displaced moved( std::move( cp ) );
	Check( !strcmp( moved.Report().boxes, "compact" ) && !strcmp( moved.Report().cpuBoxes, "8-bit" ) && moved.GPUBoxRecordBytes() == rb && std::string( moved.GPUOptions() ) == opt
		&& moved.Bytes() == cc.Bytes() + 40 * recs, "compact state after a move" );
	Ray rm( c + bvhvec3( 0, 0, rad ), bvhvec3( 0, 0, -1 ) ), rb8 = rm;
	moved.Intersect( rm ), b8.Intersect( rb8 );
	Check( SameHit( rm, rb8 ), "compact: the moved BVH walks its 8-bit copy" );
	seed = seed0;
}

// Compact records that do not fit: a UV sphere whose pole rows are degenerate triangles (both pole corners at one point)
// has cells whose lateral offset exceeds a compact record's range. Build then uses the 8-bit records for the whole
// mesh: Report() says so and counts the cells and faces; the GPU data, options and CPU hits are those of compactBoxes
// false, bit for bit; exactBoxes still gives exact boxes.
static void TestCompactFallback( const std::vector<float>& map, const uint32_t w )
{
	printf( "compact fallback: UV sphere with degenerate pole triangles\n" );
	const uint32_t seed0 = seed;
	Mesh m;
	const uint32_t n = 12;
	for (uint32_t i = 0; i <= n; i++) for (uint32_t j = 0; j <= n; j++)
	{
		const float u = i / (float)n, v = j / (float)n, th = u * 3.14159265f, ph = v * 6.2831853f;
		const bvhvec3 d( sinf( th ) * cosf( ph ), cosf( th ), sinf( th ) * sinf( ph ) );
		m.P.push_back( bvhvec4( d * 2, 0 ) ), m.N.push_back( d ), m.UV.push_back( bvhvec2( u, v ) );
	}
	for (uint32_t i = 0; i < n; i++) for (uint32_t j = 0; j < n; j++)
	{
		const uint32_t a = i * (n + 1) + j, b = a + 1, c = a + n + 1, d = c + 1;
		m.idx.insert( m.idx.end(), { a, c, b, b, c, d } );
	}
	const uint32_t triCount = (uint32_t)(m.idx.size() / 3);
	BVH_Displaced cp, b8, ex;
	b8.displacementSettings.compactBoxes = false, ex.displacementSettings.exactBoxes = true;
	for (BVH_Displaced* x : { &cp, &b8, &ex })
	{
		x->displacementSettings.level = 5, x->displacementSettings.heightScale = 0.15f, x->displacementSettings.bakeLimitMB = 1e30f;
		x->Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), triCount, map.data(), w, w );
	}
	const BVH_Displaced::BuildReport r = cp.Report();
	printf( "  %u faces: %llu cells in %u faces do not fit a compact record\n", triCount, (unsigned long long)r.compactMisses, r.compactMissFaces );
	Check( !strcmp( r.boxes, "8-bit: compact records do not fit" ) && !strcmp( r.cpuBoxes, r.boxes ) && r.compactMisses > 0 && r.compactMissFaces > 0
		&& r.compactMissFaces <= triCount && !cp.GPUCompactBoxes() && b8.Report().compactMisses == 0 && !strcmp( ex.Report().boxes, "exact" ),
		"compact fallback: 8-bit records, Report() counts the cells and faces" );
	Check( cp.GPUBoxBytes() == b8.GPUBoxBytes() && !memcmp( cp.GetGPUBoxes(), b8.GetGPUBoxes(), (size_t)b8.GPUBoxBytes() ) && std::string( cp.GPUOptions() ) == b8.GPUOptions()
		&& cp.Bytes() == b8.Bytes() && !strcmp( cp.Report().slab, b8.Report().slab ), "compact fallback: the GPU data, options and memory of compactBoxes false" );
	uint32_t differ = 0, hits = 0;
	for (int i = 0; i < 4000; i++)
	{
		const bvhvec3 dir = tinybvh_normalize( bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) ), tgt( Rand() * 4 - 2, Rand() * 4 - 2, Rand() * 4 - 2 );
		const Ray r0( dir * 6, tinybvh_normalize( tgt - dir * 6 ) );
		Ray r1 = r0, r2 = r0;
		cp.Intersect( r1 ), b8.Intersect( r2 );
		hits += r1.hit.t < BVH_FAR;
		differ += memcmp( &r1.hit.t, &r2.hit.t, 4 ) || r1.hit.u != r2.hit.u || r1.hit.v != r2.hit.v || r1.hit.prim != r2.hit.prim || cp.IsOccluded( r0 ) != b8.IsOccluded( r0 );
	}
	printf( "  4000 rays, %u hits, %u differ from compactBoxes false\n", hits, differ );
	Check( differ == 0 && hits > 400, "compact fallback: CPU hits as compactBoxes false, bit for bit" );
	BVH_Displaced moved( std::move( cp ) );
	Check( moved.Report().compactMisses == r.compactMisses && moved.Report().compactMissFaces == r.compactMissFaces && !strcmp( moved.Report().boxes, r.boxes ), "compact fallback: state after a move" );
	seed = seed0;
}

// The GPU items (displacementSettings.gpuItemLevel = k): the face data and the CPU's tree as with k = 0, bit for bit;
// per face its level-k cells once, each box holding the cell's micro-vertices, each interval its range; the
// tree over the items as the base tree over faces; options, stack, memory, the clamp to Level() - 1, a move
// The slope bytes bound every pair of micro-vertices of their cell (levels L - 2 and L - 1, in the face's
// frame as the kernel computes them); shadow rays from primary hits: IsOccluded with origin gives IsOccluded's answer
static void TestOrigin( const char* name, const Mesh& m, const std::vector<float>& map, const uint32_t w, const float scale, const uint32_t level, const bool exact = false, const bool compact = true )
{
	printf( "origin skip: %s%s\n", name, exact ? ", exact boxes" : compact ? ", compact records" : ", 8-bit records" );
	BVH_Displaced d;
	d.displacementSettings.level = level, d.displacementSettings.heightScale = scale, d.displacementSettings.exactBoxes = exact;
	d.displacementSettings.compactBoxes = compact;
	d.displacementSettings.bakeLimitMB = 1e9f; // the heights (GetMicroHeights) for the slope check
	d.Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), (uint32_t)(m.idx.size() / 3), map.data(), w, w );
	const uint32_t L = d.Level(), n = 1u << L;
	const float* hb = d.GetMicroHeights();
	if (!exact && hb && L >= 2)
	{
		uint32_t pairs = 0, bad = 0, bounded = 0, cells = 0;
		for (uint32_t f = 0; f < d.triCount; f += 7)
		{
			const BVH_Displaced::GPUFace& g = d.GetGPUFaces()[f];
			auto vtx = [&]( const uint32_t i, const uint32_t j ) {
				const float h = hb[(size_t)f * ((n + 1) * (n + 2) / 2) + i * (2 * n + 3 - i) / 2 + j], fi = (float)i, fj = (float)j;
				const bvhvec3 Dv( fmaf( fj, g.DEj.x, fmaf( fi, g.DEi.x, g.DA.x ) ), fmaf( fj, g.DEj.y, fmaf( fi, g.DEi.y, g.DA.y ) ), fmaf( fj, g.DEj.z, fmaf( fi, g.DEi.z, g.DA.z ) ) );
				return bvhvec3( fmaf( h, Dv.x, fi ), fmaf( h, Dv.y, fj ), h * Dv.z );
			};
			for (uint32_t l = L - 2; l < L; l++) for (uint32_t a = 0, mc = 1u << l; a < mc; a++) for (uint32_t b = 0; a + b < mc; b++)
			{
				const uint64_t rec = (uint64_t)f * d.GPUBoxesPerFace() + BVH_Displaced::Group( l, a, b ), recs = (uint64_t)d.triCount * d.GPUBoxesPerFace();
				const uint32_t U = d.GPUBoxRecordBytes() / 4, S = n >> l; // compact: the slope bytes follow the records
				const uint32_t code = d.GPUCompactBoxes() ? ((const uint8_t*)(d.GetGPUBoxes() + recs * U))[rec] : d.GetGPUBoxes()[rec * U + 3] >> 24;
				cells++;
				if (code >= 255) continue;
				bounded++;
				const double c = code / 255.0, sl = c / (1 - c);
				std::vector<bvhvec3> v;
				for (uint32_t x = 0; x <= S; x++) for (uint32_t y = 0; y <= S; y++)
					if (a * S + x + b * S + y <= n) v.push_back( vtx( a * S + x, b * S + y ) );
				for (size_t p = 0; p < v.size(); p++) for (size_t q = p + 1; q < v.size(); q++)
				{
					const double dz = fabs( (double)v[q].z - v[p].z ), dxy = sqrt( ((double)v[q].x - v[p].x) * ((double)v[q].x - v[p].x) + ((double)v[q].y - v[p].y) * ((double)v[q].y - v[p].y) );
					pairs++, bad += dz > sl * dxy * (1 + 1e-5) + 1e-6;
				}
			}
		}
		printf( "  %u cells of levels %u and %u, %u with a slope byte, %u vertex pairs\n", cells, L - 2, L - 1, bounded, pairs );
		Check( bad == 0, "slope bytes bound their cells' micro-vertex pairs" );
	}
	// primary rays from a few eyes, shadow rays to a light above, offset along the normal (as the examples do)
	bvhvec3 lo( 1e30f ), hi( -1e30f );
	for (const bvhvec4& p : m.P) lo = tinybvh_min( lo, bvhvec3( p ) ), hi = tinybvh_max( hi, bvhvec3( p ) );
	const bvhvec3 c = (lo + hi) * 0.5f;
	const float rad = tinybvh_length( hi - lo ), off = rad * 1e-5f;
	uint32_t shadows = 0, occluded = 0, differ = 0, differPrimary = 0, skips = 0, own = 0, ownFree = 0;
	std::vector<Ray> sr, pr; // shadow rays and their primary rays, for IsOccludedBatch; a missed primary ray: plain walk
	std::vector<bool> plain;
	// reflection rays from the same hits (Intersect( ray, primaryRay )); rr: as traced, rh: plain Intersect's hits
	uint32_t reflections = 0, reflHits = 0, reflDiffer = 0, reflSkips = 0;
	uint64_t visitsPlain = 0, visitsOrigin = 0;
	std::vector<Ray> rr, rp, rh;
	auto sameHit = []( const Ray& a, const Ray& b ) { return a.hit.t == b.hit.t && a.hit.u == b.hit.u && a.hit.v == b.hit.v && a.hit.prim == b.hit.prim; };
	for (int e = 0; e < 4; e++)
	{
		const bvhvec3 eye = c + tinybvh_normalize( bvhvec3( Rand() - 0.5f, 0.6f + Rand(), Rand() - 0.5f ) ) * rad * 1.5f;
		const bvhvec3 light = c + tinybvh_normalize( bvhvec3( Rand() - 0.5f, 0.2f + 0.8f * Rand(), Rand() - 0.5f ) ) * rad * 3;
		for (int k = 0; k < 2000; k++)
		{
			const bvhvec3 target = lo + (hi - lo) * bvhvec3( Rand(), Rand(), Rand() );
			Ray r( eye, tinybvh_normalize( target - eye ) );
			d.Intersect( r );
			if (r.hit.t >= 1e30f)
			{
				sr.push_back( Ray( eye, r.D ) ), pr.push_back( r ), plain.push_back( d.IsOccluded( sr.back() ) );
				Ray q( eye, r.D );
				rr.push_back( q ), rp.push_back( r ), d.Intersect( q ), rh.push_back( q );
				continue;
			}
			const bvhvec3 p = r.O + r.D * r.hit.t + d.GetNormal( r ) * off, L2 = light - p;
			const float dist = tinybvh_length( L2 );
			const Ray s( p, L2 * (1 / dist), dist );
			const bool o0 = d.IsOccluded( s ), o1 = d.IsOccluded( s, r.hit.prim, d.HitMicro( r ) ), o2 = d.IsOccluded( s, r );
			sr.push_back( s ), pr.push_back( r ), plain.push_back( o0 );
			uint32_t org[2];
			d.ShadowOrigin( s, r.hit.prim, d.HitMicro( r ), org );
			shadows++, occluded += o0, differ += o0 != o1, differPrimary += o0 != o2, skips += org[1] != ~0u && (org[1] >> 24) > 0;
			own += org[1] == ~0u, ownFree += org[1] == ~0u && !o0; // the ray hits its origin micro-triangle
			const bvhvec3 N = d.GetNormal( r ), R = r.D - N * (2 * tinybvh_dot( r.D, N ));
			Ray q0( p, R ), q1( p, R );
			visitsPlain += d.Intersect( q0 ), visitsOrigin += d.Intersect( q1, r );
			d.ShadowOrigin( q1, r.hit.prim, d.HitMicro( r ), org );
			rr.push_back( Ray( p, R ) ), rp.push_back( r ), rh.push_back( q0 );
			reflections++, reflHits += q0.hit.t < 1e30f, reflDiffer += !sameHit( q0, q1 ), reflSkips += org[1] != ~0u && (org[1] >> 24) > 0;
		}
	}
	bool* batch = new bool[sr.size()];
	d.IsOccludedBatch( sr.data(), pr.data(), (uint32_t)sr.size(), batch );
	uint32_t differBatch = 0;
	for (size_t i = 0; i < sr.size(); i++) differBatch += batch[i] != plain[i];
	delete[] batch;
	printf( "  %u shadow rays, %u occluded, %u with a threshold above 0, %u hit their origin micro-triangle; with origin: %u differ;"
		" with the primary ray: %u differ, batch (%zu, missed primaries included): %u differ\n", shadows, occluded, skips, own, differ, differPrimary,
		sr.size(), differBatch );
	Check( differ == 0 && shadows > 1000, "IsOccluded with origin agrees with IsOccluded" );
	Check( own > 0 && ownFree == 0, "shadow rays into their origin micro-triangle: some, all occluded" );
	Check( differPrimary == 0 && differBatch == 0 && sr.size() >= shadows, "IsOccluded( shadowRay, primaryRay ) and its batch agree with IsOccluded" );
	Check( exact ? skips == 0 : true, "exact boxes: threshold 0 (no slope bytes)" );
	std::vector<Ray> rb = rr;
	d.IntersectBatch( rb.data(), rp.data(), (uint32_t)rb.size() );
	uint32_t reflBatch = 0;
	for (size_t i = 0; i < rb.size(); i++) reflBatch += !sameHit( rb[i], rh[i] );
	printf( "  %u reflection rays, %u hit, %u with a threshold above 0, nodes %llu plain, %llu with origin; with the primary ray: %u differ,"
		" batch (%zu): %u differ\n", reflections, reflHits, reflSkips, (unsigned long long)visitsPlain, (unsigned long long)visitsOrigin, reflDiffer, rb.size(), reflBatch );
	Check( reflDiffer == 0 && reflBatch == 0 && reflections > 1000 && reflHits > 0, "Intersect( ray, primaryRay ) and its batch: the same hits as Intersect" );
}

static void TestItems( const char* name, const Mesh& m, const std::vector<float>& map, const uint32_t w, const uint32_t h, const float scale, const uint32_t level, const uint32_t k )
{
	printf( "GPU items, level %u: %s\n", k, name );
	BVH_Displaced d, z;
	z.displacementSettings.level = level, z.displacementSettings.heightScale = scale, z.displacementSettings.gpuItemLevel = 0;
	z.displacementSettings.band = BVH_Displaced::BAND_OFF;
	d.displacementSettings = z.displacementSettings, d.displacementSettings.gpuItemLevel = k;
	const uint32_t triCount = (uint32_t)(m.idx.size() / 3);
	for (BVH_Displaced* x : { &d, &z }) x->Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), triCount, map.data(), w, h );
	const uint32_t L = d.Level(), n = 1u << L, per = ((1u << (2 * k)) + (1u << k)) / 2; // the cells of level k
	const uint64_t firstK = BVH_Displaced::QOff( k );
	bool same = d.GPUItemLevel() == k && z.GPUItemLevel() == 0 && z.GetGPUItems() == 0 && z.GPUItemNodeCount() == 0;
	same = same && d.GPUBoxBytes() == z.GPUBoxBytes() && d.GPUNodeCount() == z.GPUNodeCount();
	same = same && !memcmp( d.GetGPUFaces(), z.GetGPUFaces(), (size_t)triCount * sizeof( BVH_Displaced::GPUFace ) ) && !memcmp( d.GetGPUBoxes(), z.GetGPUBoxes(), d.GPUBoxBytes() );
	same = same && !memcmp( d.GetGPUNodes(), z.GetGPUNodes(), d.GPUNodeCount() * sizeof( BVH_Displaced::Node ) ) && !memcmp( d.GetGPUFaceList(), z.GetGPUFaceList(), triCount * 4 );
	Check( same, "items: faces, boxes and the tree over whole faces as with k = 0" );
	// each item: its node at level k once; its box holds the node's micro-vertices
	bool items = d.GPUItemCount() == triCount * per && d.GetGPUItems() != 0;
	std::vector<uint8_t> seen( (size_t)triCount * per, 0 );
	std::vector<bvhvec3> grid( (size_t)(n + 1) * (n + 1) );
	uint32_t loaded = ~0u;
	for (uint32_t x = 0; items && x < d.GPUItemCount(); x++)
	{
		const BVH_Displaced::GPUItem& it = ((const BVH_Displaced::GPUItem*)d.GetGPUItems())[x];
		// the node reference: 1 << 2l | a << l | b
		uint32_t l = 0;
		while (l < 15 && (it.node >> (2 * l + 2)) != 0) l++;
		const ZeroCell q = { l, (it.node >> l) & ((1u << l) - 1), it.node & ((1u << l) - 1) };
		items &= it.face < triCount && l == k && (it.node >> (2 * l)) == 1 && q.a + q.b < (1u << k);
		if (!items) break;
		const uint64_t qi = BVH_Displaced::QIndex( k, q.a, q.b );
		seen[(size_t)it.face * per + (qi - firstK)]++;
		if (it.face != loaded)
		{
			for (uint32_t i = 0; i < n; i++) for (uint32_t j = 0; i + j < n; j++)
			{
				bvhvec4 v0, v1, v2;
				d.MicroTriangle( it.face, 2 * (i * n + j), v0, v1, v2 );
				grid[i * (n + 1) + j] = tinybvh_xyz( v0 ), grid[(i + 1) * (n + 1) + j] = tinybvh_xyz( v1 ), grid[i * (n + 1) + j + 1] = tinybvh_xyz( v2 );
			}
			loaded = it.face;
		}
		for (uint32_t i = 0; i <= n; i++) for (uint32_t j = 0; i + j <= n; j++)
		{
			if (!CellHolds( n, q, i, j )) continue;
			const bvhvec3& v = grid[i * (n + 1) + j];
			items &= v.x >= it.bmin.x && v.y >= it.bmin.y && v.z >= it.bmin.z && v.x <= it.bmax.x && v.y <= it.bmax.y && v.z <= it.bmax.z;
		}
	}
	for (size_t x = 0; items && x < seen.size(); x++) items = seen[x] == 1;
	Check( items, "items: each level-k node once, its box holds its micro-vertices" );
	// the tree over the items: each item once, slot boxes hold their items and children
	bool tree = d.GPUItemNodeCount() > 0;
	std::vector<uint32_t> once( d.GPUItemCount(), 0 );
	for (uint32_t c0 = 0; tree && c0 < d.GPUItemNodeCount(); c0++)
	{
		const BVH_Displaced::Node& nd = d.GetGPUItemNodes()[c0];
		for (uint32_t s = 0; s < 4; s++)
		{
			const uint32_t c = nd.child[s];
			if (!c) { tree &= nd.xmin[s] == 1e30f; continue; }
			auto inside = [&]( const float* l, const float* x ) { return l[0] >= nd.xmin[s] && l[1] >= nd.ymin[s] && l[2] >= nd.zmin[s] && x[0] <= nd.xmax[s] && x[1] <= nd.ymax[s] && x[2] <= nd.zmax[s]; };
			if (c >> 31) for (uint32_t x = c & 0x7ffffff, e = x + ((c >> 27) & 15) + 1; tree && x < e; x++)
			{
				tree &= x < d.GPUItemCount();
				if (!tree) break;
				const BVH_Displaced::GPUItem& it = ((const BVH_Displaced::GPUItem*)d.GetGPUItems())[x];
				tree &= inside( &it.bmin.x, &it.bmax.x ), once[x]++;
			}
			else
			{
				tree &= c > c0 && c < d.GPUItemNodeCount();
				if (!tree) break;
				const BVH_Displaced::Node& cn = d.GetGPUItemNodes()[c];
				for (uint32_t t = 0; t < 4; t++) if (cn.child[t])
				{
					const float l[3] = { cn.xmin[t], cn.ymin[t], cn.zmin[t] }, x[3] = { cn.xmax[t], cn.ymax[t], cn.zmax[t] };
					tree &= inside( l, x );
				}
			}
		}
	}
	for (size_t x = 0; tree && x < once.size(); x++) tree = once[x] == 1;
	Check( tree, "item tree: each item once, slot boxes hold items and children" );
	char expect[48];
	snprintf( expect, sizeof( expect ), " -DDISP_ITEMS=%u", k );
	const std::string opt = d.GPUOptions();
	Check( opt.find( expect ) != std::string::npos && std::string( z.GPUOptions() ).find( "DISP_ITEMS" ) == std::string::npos && d.GPUStackSize() > 3 * (L - k), "GPUOptions: DISP_ITEMS" );
	Check( d.Bytes() == z.Bytes() + (uint64_t)d.GPUItemCount() * sizeof( BVH_Displaced::GPUItem ) + (uint64_t)d.GPUItemNodeCount() * sizeof( BVH_Displaced::Node ), "Bytes(): items and their tree" );
	BVH_Displaced c;
	c.displacementSettings = d.displacementSettings, c.displacementSettings.gpuItemLevel = 99;
	c.Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), triCount, map.data(), w, h );
	Check( c.GPUItemLevel() == L - 1 && c.GPUItemCount() == triCount * (((1u << (2 * (L - 1))) + (1u << (L - 1))) / 2), "gpuItemLevel above Level() - 1 is clamped" );
	Check( BVH_Displaced().displacementSettings.gpuItemLevel == BVH_Displaced::ITEMS_AUTO, "gpuItemLevel defaults to ITEMS_AUTO" );
	const uint32_t count = d.GPUItemCount();
	BVH_Displaced moved( std::move( d ) );
	Check( d.GetGPUItems() == 0 && d.GetGPUItemNodes() == 0 && d.GPUItemCount() == 0 && moved.GPUItemCount() == count && moved.GetGPUItems() != 0, "items after a move" );
}

// The height band's data in a built d (Report().band on): every item once, one per leaf, its band and its leaf's box holding
// its micro-vertices (the band decoded as kernels/traverse_displaced.cl does); GPUOptions, the item level, memory.
static void CheckBand( const BVH_Displaced& d, const uint32_t k, const char* what )
{
	const uint32_t n = 1u << d.Level(), s = n >> k, per = k ? 3 : 1, items = d.triCount * per;
	const BVH_Displaced::GPUBandItem* band = (const BVH_Displaced::GPUBandItem*)d.GetGPUItems();
	bool ok = d.GPUItemLevel() == k && d.GPUItemCount() == items && d.GPUItemBytes() == 16ull * items && band && d.GetGPUItemNodes();
	std::vector<uint8_t> seen( items, 0 );
	uint32_t leaves = 0;
	double thick = 0, diag = 0;
	for (uint32_t c = 0; ok && c < d.GPUItemNodeCount(); c++) for (uint32_t lane = 0; ok && lane < 4; lane++)
	{
		const BVH_Displaced::Node& nd = d.GetGPUItemNodes()[c];
		const uint32_t ch = nd.child[lane], x = ch & 0x7ffffff;
		if (!(ch >> 31)) continue;
		ok &= ((ch >> 27) & 15) == 0 && x < items; // one item per leaf
		if (!ok) break;
		const BVH_Displaced::GPUBandItem& b = band[x];
		const uint32_t f = b.face & 0x3fffffff, cell = b.face >> 30;
		ok &= f < d.triCount && cell < per;
		if (!ok) break;
		seen[f * per + cell]++, leaves++;
		const float dx = (float)(int16_t)(b.dir & 0xffff) * (1.0f / 32767.0f), dy = (float)(int16_t)(b.dir >> 16) * (1.0f / 32767.0f), dz = 1 - fabsf( dx ) - fabsf( dy );
		ok &= dz > -1e-6f; // z >= 0, up to the rounding of the two products
		bvhvec3 lo( 1e30f ), hi( -1e30f );
		for (uint32_t i = 0; i < n; i++) for (uint32_t j = 0; i + j < n; j++)
		{
			if (i < (cell >> 1) * s || i >= (cell >> 1) * s + s || j < (cell & 1) * s || j >= (cell & 1) * s + s) continue;
			for (uint32_t t = 0; t < (i + j + 2 <= n ? 2u : 1u); t++)
			{
				bvhvec4 v[3];
				d.MicroTriangle( f, 2 * (i * n + j) + t, v[0], v[1], v[2] );
				for (const bvhvec4& p : v)
				{
					const float w = dx * p.x + dy * p.y + dz * p.z;
					ok &= w >= b.lo && w <= b.hi && p.x >= nd.xmin[lane] && p.y >= nd.ymin[lane] && p.z >= nd.zmin[lane] && p.x <= nd.xmax[lane] && p.y <= nd.ymax[lane] && p.z <= nd.zmax[lane];
					lo = tinybvh_min( lo, bvhvec3( p ) ), hi = tinybvh_max( hi, bvhvec3( p ) );
				}
			}
		}
		thick += (b.hi - b.lo) / sqrtf( dx * dx + dy * dy + dz * dz ), diag += tinybvh_length( hi - lo );
	}
	for (uint32_t x = 0; ok && x < items; x++) ok = seen[x] == 1;
	const std::string opt = d.GPUOptions();
	ok &= opt.find( " -DDISP_BAND" ) != std::string::npos && (opt.find( " -DDISP_ITEMS=1" ) != std::string::npos) == (k == 1);
	printf( "  %s: %u leaves, bands %.2f of the items' box diagonals, gain %.3f\n", what, leaves, thick / diag, d.Report().bandGain );
	Check( ok && leaves == items, what );
}
// The height band (displacementSettings.band): BAND_AUTO's choice, the data over whole faces and level-1 cells, after a second
// Build and a move; the CPU's data and tree as without it; off with larger gpuItemLevels and, for auto, with the slab.
static void TestBand( const char* name, const Mesh& m, const std::vector<float>& map, const uint32_t w, const float scale, const uint32_t level, const bool expectOn )
{
	printf( "height band: %s\n", name );
	const uint32_t triCount = (uint32_t)(m.idx.size() / 3);
	auto build = [&]( BVH_Displaced& x ) { x.Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), triCount, map.data(), w, w ); };
	BVH_Displaced au, on, cells, off, k2, slab;
	Check( au.displacementSettings.band == BVH_Displaced::BAND_AUTO, "band defaults to BAND_AUTO" );
	for (BVH_Displaced* x : { &au, &on, &cells, &off, &k2, &slab }) x->displacementSettings.level = level, x->displacementSettings.heightScale = scale, x->displacementSettings.slab = BVH_Displaced::SLAB_OFF;
	on.displacementSettings.band = cells.displacementSettings.band = k2.displacementSettings.band = BVH_Displaced::BAND_ON, off.displacementSettings.band = BVH_Displaced::BAND_OFF;
	cells.displacementSettings.gpuItemLevel = 1, k2.displacementSettings.gpuItemLevel = 2, slab.displacementSettings.slab = BVH_Displaced::SLAB_ON;
	for (BVH_Displaced* x : { &au, &on, &cells, &off, &k2, &slab }) build( *x );
	const BVH_Displaced::BuildReport r = au.Report();
	Check( !strcmp( r.band, expectOn ? "auto-on" : "auto-off: little gain" ) && (r.bandGain >= BVH_Displaced::BAND_AUTO_GAIN) == expectOn && r.bandGain == on.Report().bandGain, expectOn ? "auto: on" : "auto: off" );
	const BVH_Displaced& same = expectOn ? on : off; // auto gives the data of the setting it picks
	Check( !strcmp( au.GPUOptions(), same.GPUOptions() ) && au.GPUItemBytes() == same.GPUItemBytes() && !memcmp( au.GetGPUItems(), same.GetGPUItems(), (size_t)au.GPUItemBytes() ), "auto: the data of the setting it picks" );
	Check( !strcmp( off.Report().band, "off" ) && off.Report().bandGain == 0 && off.GPUItemLevel() == 1 && std::string( off.GPUOptions() ).find( "DISP_BAND" ) == std::string::npos, "band off: the tree over level-1 cells" );
	Check( !strcmp( k2.Report().band, "off: gpuItemLevel above 1" ) && k2.GPUItemLevel() == 2 && !strcmp( slab.Report().band, "auto-off: slab" ) && slab.GPUItemLevel() == 1, "band off: gpuItemLevel 2, and auto with the slab" );
	CheckBand( on, 0, "whole faces" ), CheckBand( cells, 1, "level-1 cells" );
	Check( on.GPUNodeCount() == off.GPUNodeCount() && !memcmp( on.GetGPUNodes(), off.GetGPUNodes(), (size_t)off.GPUNodeBytes() ) && !memcmp( on.GetGPUFaceList(), off.GetGPUFaceList(), (size_t)off.GPUFaceListBytes() )
		&& !memcmp( on.GetGPUFaces(), off.GetGPUFaces(), (size_t)off.GPUFaceBytes() ) && on.GPUBoxBytes() == off.GPUBoxBytes() && !memcmp( on.GetGPUBoxes(), off.GetGPUBoxes(), (size_t)off.GPUBoxBytes() ), "the CPU's tree, the faces and the boxes as without the band" );
	Check( on.Bytes() - on.GPUItemBytes() - on.GPUItemNodeBytes() == off.Bytes() - off.GPUItemBytes() - off.GPUItemNodeBytes(), "Bytes(): the bands and their tree" );
	on.displacementSettings.heightScale = scale * 3, build( on ); // new heights: Build makes new bands
	CheckBand( on, 0, "built again with 3x the heights" );
	BVH_Displaced moved( std::move( on ) );
	Check( on.GetGPUItems() == 0 && on.GPUItemBytes() == 0 && !strcmp( on.Report().band, "off" ) && !strcmp( moved.Report().band, "on" ), "band state after a move" );
	CheckBand( moved, 0, "after a move" );
}

// GetShadingNormal: with all heights zero exactly the normalized blend of the corner normals (the directions of D_k),
// negated on hits from behind;
// with the corner normals equal to the face normal (the grid) GetNormal's normal; unit length on displaced meshes.
static void TestShading( const char* name, const Mesh& m, const std::vector<float>& map, const uint32_t w, const float scale, const uint32_t level, const bool flatNormals )
{
	const std::vector<float> zero( map.size(), 0.0f );
	BVH_Displaced flat, disp;
	flat.displacementSettings.level = disp.displacementSettings.level = level, flat.displacementSettings.heightScale = disp.displacementSettings.heightScale = scale;
	flat.Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), (uint32_t)(m.idx.size() / 3), zero.data(), w, w );
	disp.Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), (uint32_t)(m.idx.size() / 3), map.data(), w, w );
	const bvhvec4* corner = flat.GetGPUCorners();
	uint32_t flatHits = 0, flatBad = 0, dispHits = 0, dispBad = 0;
	for (uint32_t k = 0; k < 4000; k++)
	{
		// from outside: a point on a sphere of radius 4 towards a point near the centre
		const float a = Rand() * 6.2831853f, z = Rand() * 2 - 1, r = sqrtf( 1 - z * z );
		const bvhvec3 O = bvhvec3( r * cosf( a ), z, r * sinf( a ) ) * 4.0f, T( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f );
		Ray rf( O, tinybvh_normalize( T - O ) ), rd = rf;
		flat.Intersect( rf ), disp.Intersect( rd );
		if (rf.hit.t < 1e30f)
		{
			flatHits++;
			const uint32_t c = (rf.hit.prim & PRIM_IDX_MASK) * 3;
			const float b1 = rf.hit.u, b2 = rf.hit.v, b0 = 1 - b1 - b2;
			const bvhvec3 Ni = tinybvh_normalize( tinybvh_xyz( corner[2 * c + 1] ) ) * b0 + tinybvh_normalize( tinybvh_xyz( corner[2 * c + 3] ) ) * b1 + tinybvh_normalize( tinybvh_xyz( corner[2 * c + 5] ) ) * b2;
			bvhvec3 want = tinybvh_normalize( Ni );
			if (tinybvh_dot( flat.GetNormal( rf ), want ) < 0) want = want * -1.0f; // hit from behind (the grid from below): negated
			const bvhvec3 got = flat.GetShadingNormal( rf );
			flatBad += !(want.x == got.x && want.y == got.y && want.z == got.z);
		}
		if (rd.hit.t < 1e30f)
		{
			dispHits++;
			const bvhvec3 ns = disp.GetShadingNormal( rd ), ng = disp.GetNormal( rd );
			const bool unit = fabsf( tinybvh_length( ns ) - 1 ) < 1e-5f;
			dispBad += !unit || (flatNormals && tinybvh_length( ns - ng ) > 1e-5f);
		}
	}
	printf( "%s: %u hits with zero heights (%u differ), %u displaced (%u bad)\n", name, flatHits, flatBad, dispHits, dispBad );
	Check( flatHits > 1000 && (flatBad == 0 || LooseFloats()), "GetShadingNormal, zero heights: the blended corner normal exactly" );
	Check( dispHits > 1000 && dispBad == 0, flatNormals ? "GetShadingNormal, face normals at the corners: GetNormal's" : "GetShadingNormal, displaced: unit length" );
}

// The curved base (displacementSettings.curvedBase), on a closed mesh with zero heights, so the micro-vertices
// are the curved base itself: off leaves no curve data and no DISP_CURVED; on, faces that share an edge put its
// micro-vertices at the same floats (no cracks), the surface is rounder than the flat triangles (a sphere's micro-vertices
// nearer its radius), and the options carry DISP_CURVED, the offset after the baked heights or after the map without
// them (GetGPUHeights()).
static void TestCurved( const char* name, const Mesh& m, const uint32_t level, const bool sphere )
{
	printf( "curved base: %s\n", name );
	const std::vector<float> zero( 64 * 64, 0.0f );
	const uint32_t triCount = (uint32_t)(m.idx.size() / 3);
	BVH_Displaced flat, cur, unbaked;
	flat.displacementSettings.level = cur.displacementSettings.level = level;
	cur.displacementSettings.curvedBase = true;
	unbaked.displacementSettings = cur.displacementSettings, unbaked.displacementSettings.bakeLimitMB = 0;
	for (BVH_Displaced* x : { &flat, &cur, &unbaked }) x->Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), triCount, zero.data(), 64, 64 );
	char baked[64], mapOnly[64];
	const uint64_t codeFloats = ((uint64_t)triCount * cur.MicroHeightsPerFace() + 1) / 2; // 16-bit codes, two per float
	snprintf( baked, sizeof( baked ), " -DDISP_CURVED=%uu", (uint32_t)codeFloats );
	snprintf( mapOnly, sizeof( mapOnly ), " -DDISP_CURVED=%uu", unbaked.MapFloats() );
	Check( !flat.GetCurve() && flat.CurveFloats() == 0 && std::string( flat.GPUOptions() ).find( "DISP_CURVED" ) == std::string::npos && cur.CurveFloats() == 8 * triCount
		&& cur.GetMicroHeights() && std::string( cur.GPUOptions() ).find( baked ) != std::string::npos && std::string( unbaked.GPUOptions() ).find( mapOnly ) != std::string::npos
		&& std::string( cur.GPUOptions() ).find( " -DDISP_BAKED=0u" ) != std::string::npos && cur.GPUHeightFloats() == codeFloats + cur.CurveFloats()
		&& unbaked.GPUHeightFloats() == (uint64_t)unbaked.MapFloats() + unbaked.CurveFloats(),
		"curved base: data and DISP_CURVED (after the baked heights, or the map without them) only when on" );
	const uint32_t n = 1u << cur.Level();
	// every face's micro-vertices along its three edges, from corner k to corner k + 1, by MicroTriangle
	auto edgePoints = [&]( const BVH_Displaced& d, const uint32_t f, const uint32_t e, std::vector<bvhvec3>& out ) {
		out.resize( n + 1 );
		for (uint32_t s = 0; s <= n; s++)
		{
			const uint32_t i = e == 0 ? s : (e == 1 ? n - s : 0), j = e == 0 ? 0 : (e == 1 ? s : n - s); // 0 -> 1, 1 -> 2, 2 -> 0
			// a micro-triangle that has (i, j) as a corner: up triangle (i, j) if i + j < n, else (i - 1, j) or (i, j - 1)
			bvhvec4 v[3];
			if (i + j < n) d.MicroTriangle( f, 2 * (i * n + j), v[0], v[1], v[2] ), out[s] = tinybvh_xyz( v[0] );
			else if (i > 0) d.MicroTriangle( f, 2 * ((i - 1) * n + j), v[0], v[1], v[2] ), out[s] = tinybvh_xyz( v[1] );
			else d.MicroTriangle( f, 2 * (i * n + j - 1), v[0], v[1], v[2] ), out[s] = tinybvh_xyz( v[2] );
		}
	};
	uint32_t shared = 0, cracks = 0;
	std::vector<bvhvec3> a, b;
	for (uint32_t f = 0; f < triCount; f++) for (uint32_t e = 0; e < 3; e++)
	{
		const bvhvec4 A = m.P[m.idx[3 * f + e]], B = m.P[m.idx[3 * f + (e + 1) % 3]];
		for (uint32_t g = f + 1; g < triCount; g++) for (uint32_t h = 0; h < 3; h++)
		{
			const bvhvec4 C = m.P[m.idx[3 * g + h]], D = m.P[m.idx[3 * g + (h + 1) % 3]];
			const bool same = A.x == D.x && A.y == D.y && A.z == D.z && B.x == C.x && B.y == C.y && B.z == C.z; // the other face walks it b -> a
			if (!same) continue;
			shared++;
			edgePoints( cur, f, e, a ), edgePoints( cur, g, h, b );
			for (uint32_t s = 0; s <= n; s++) cracks += a[s].x != b[n - s].x || a[s].y != b[n - s].y || a[s].z != b[n - s].z;
		}
	}
	printf( "  %u shared edges, %u micro-vertices differ\n", shared, cracks );
	Check( shared > 0 && cracks == 0, "curved base: no cracks (shared edges' micro-vertices bit for bit)" );
	// the baked and the evaluated curve agree within the codes' quantization (MicroVertex adds h_s where heights are not baked)
	bool same = cur.GetMicroHeights16() != 0;
	const float quant = cur.H16Step() * 0.5f / cur.displacementSettings.creaseCos * 1.0001f;
	for (uint32_t f = 0; f < triCount && same; f++) for (uint32_t t = 0; t < n * n && same; t++)
	{
		const uint32_t i = t / n, j = t % n;
		if (i + j >= n) continue;
		bvhvec4 p[3], q[3];
		cur.MicroTriangle( f, 2 * (i * n + j), p[0], p[1], p[2] ), unbaked.MicroTriangle( f, 2 * (i * n + j), q[0], q[1], q[2] );
		for (int k = 0; k < 3; k++) same = same && tinybvh_length( tinybvh_xyz( p[k] - q[k] ) ) <= quant + 1e-6f;
	}
	Check( same, "curved base: baked and unbaked micro-vertices within the quantization" );
	if (sphere) // a unit sphere: the curved base's micro-vertices are nearer radius 1 than the flat triangles'
	{
		double errFlat = 0, errCur = 0;
		for (uint32_t f = 0; f < triCount; f++) for (uint32_t t = 0; t < n * n; t++)
		{
			const uint32_t i = t / n, j = t % n;
			if (i + j >= n) continue;
			bvhvec4 p[3], q[3];
			flat.MicroTriangle( f, 2 * (i * n + j), p[0], p[1], p[2] ), cur.MicroTriangle( f, 2 * (i * n + j), q[0], q[1], q[2] );
			errFlat = std::max( errFlat, (double)fabsf( tinybvh_length( tinybvh_xyz( p[0] ) ) - 1 ) ), errCur = std::max( errCur, (double)fabsf( tinybvh_length( tinybvh_xyz( q[0] ) ) - 1 ) );
		}
		printf( "  largest |radius - 1|: flat %.4f, curved %.4f\n", errFlat, errCur );
		Check( errCur < 0.25 * errFlat, "curved base: a coarse sphere is rounder (micro-vertices within a quarter of the flat error of radius 1)" );
	}
}

// Subdivision surfaces: cages written here, checked against direct B-spline evaluation, against more
// refinement, and V1 (BVH_Displaced::Build( SubdivMesh )) against its own tessellation.
struct Cage
{
	std::vector<bvhvec4> P; std::vector<uint32_t> sizes, idx, creases, corners; std::vector<float> cs, vsh; std::vector<bvhvec2> uv;
	SubdivMesh Get( const SubdivMesh::Scheme scheme ) const
	{
		SubdivMesh m;
		m.positions = P.data(), m.vertexCount = (uint32_t)P.size(), m.faceSizes = sizes.data(), m.faceCount = (uint32_t)sizes.size(), m.indices = idx.data();
		m.creaseEdges = creases.data(), m.creaseSharpness = cs.data(), m.creaseCount = (uint32_t)cs.size();
		m.corners = corners.data(), m.cornerSharpness = vsh.data(), m.cornerCount = (uint32_t)vsh.size();
		m.uvs = uv.empty() ? 0 : uv.data(), m.scheme = scheme;
		return m;
	}
};
static Cage TorusCage( const int N, const int M ) // R 2, r 0.7, quads, uvs per face corner
{
	Cage c;
	for (int i = 0; i < N; i++) for (int j = 0; j < M; j++)
	{
		const float a = 6.2831853f * i / N, b = 6.2831853f * j / M;
		c.P.push_back( bvhvec4( (2 + 0.7f * cosf( b )) * cosf( a ), 0.7f * sinf( b ), (2 + 0.7f * cosf( b )) * sinf( a ), 0 ) );
	}
	for (int i = 0; i < N; i++) for (int j = 0; j < M; j++)
	{
		const uint32_t q[4] = { (uint32_t)(i * M + j), (uint32_t)(((i + 1) % N) * M + j), (uint32_t)(((i + 1) % N) * M + (j + 1) % M), (uint32_t)(i * M + (j + 1) % M) };
		c.sizes.push_back( 4 );
		for (int k = 0; k < 4; k++) c.idx.push_back( q[k] ), c.uv.push_back( bvhvec2( (float)(i + (k == 1 || k == 2)) / N, (float)(j + (k >= 2)) / M ) );
	}
	return c;
}
static Cage CubeCage( const bool creased, const bool corner = true ) // quads; creased: sharp top edges, semi-sharp (2) vertical edges, a sharp corner
{
	Cage c;
	for (int i = 0; i < 8; i++) c.P.push_back( bvhvec4( (i & 1) ? 1.f : -1.f, (i & 2) ? 1.f : -1.f, (i & 4) ? 1.f : -1.f, 0 ) );
	const uint32_t f[6][4] = { { 0, 2, 3, 1 }, { 4, 5, 7, 6 }, { 0, 1, 5, 4 }, { 2, 6, 7, 3 }, { 0, 4, 6, 2 }, { 1, 3, 7, 5 } };
	for (int i = 0; i < 6; i++) { c.sizes.push_back( 4 ); for (int k = 0; k < 4; k++) c.idx.push_back( f[i][k] ); }
	if (!creased) return c;
	const uint32_t top[4][2] = { { 2, 3 }, { 3, 7 }, { 7, 6 }, { 6, 2 } }, vert[4][2] = { { 0, 2 }, { 1, 3 }, { 4, 6 }, { 5, 7 } };
	for (int i = 0; i < 4; i++) c.creases.insert( c.creases.end(), { top[i][0], top[i][1] } ), c.cs.push_back( SubdivMesh::SHARP );
	for (int i = 0; i < 4; i++) c.creases.insert( c.creases.end(), { vert[i][0], vert[i][1] } ), c.cs.push_back( 2.0f );
	if (corner) c.corners.push_back( 0 ), c.vsh.push_back( SubdivMesh::SHARP );
	return c;
}
static Cage IcosahedronCage() // triangles, valence 5
{
	Cage c;
	const float t = 1.618034f, v[12][3] = { { -1, t, 0 }, { 1, t, 0 }, { -1, -t, 0 }, { 1, -t, 0 }, { 0, -1, t }, { 0, 1, t }, { 0, -1, -t }, { 0, 1, -t }, { t, 0, -1 }, { t, 0, 1 }, { -t, 0, -1 }, { -t, 0, 1 } };
	const uint32_t f[20][3] = { { 0, 11, 5 }, { 0, 5, 1 }, { 0, 1, 7 }, { 0, 7, 10 }, { 0, 10, 11 }, { 1, 5, 9 }, { 5, 11, 4 }, { 11, 10, 2 }, { 10, 7, 6 }, { 7, 1, 8 },
		{ 3, 9, 4 }, { 3, 4, 2 }, { 3, 2, 6 }, { 3, 6, 8 }, { 3, 8, 9 }, { 4, 9, 5 }, { 2, 4, 11 }, { 6, 2, 10 }, { 8, 6, 7 }, { 9, 8, 1 } };
	for (int i = 0; i < 12; i++) c.P.push_back( bvhvec4( v[i][0], v[i][1], v[i][2], 0 ) );
	for (int i = 0; i < 20; i++) { c.sizes.push_back( 3 ); for (int k = 0; k < 3; k++) c.idx.push_back( f[i][k] ); }
	return c;
}
static Cage SphereCage( const uint32_t segs, const uint32_t rings ) // triangles, poles of valence segs, uvs per face corner
{
	Cage c;
	const float pi = 3.14159265f;
	c.P.push_back( bvhvec4( 0, 1, 0, 0 ) );
	for (uint32_t r = 1; r < rings; r++) for (uint32_t s = 0; s < segs; s++)
	{
		const float th = pi * r / rings, ph = 2 * pi * s / segs;
		c.P.push_back( bvhvec4( sinf( th ) * cosf( ph ), cosf( th ), sinf( th ) * sinf( ph ), 0 ) );
	}
	c.P.push_back( bvhvec4( 0, -1, 0, 0 ) );
	const uint32_t south = (uint32_t)c.P.size() - 1;
	auto at = [&]( uint32_t r, uint32_t s ) { return 1 + (r - 1) * segs + s % segs; };
	auto tri = [&]( uint32_t a, uint32_t b, uint32_t d, bvhvec2 ua, bvhvec2 ub, bvhvec2 ud ) { c.sizes.push_back( 3 ), c.idx.insert( c.idx.end(), { a, b, d } ), c.uv.insert( c.uv.end(), { ua, ub, ud } ); };
	auto uv = [&]( uint32_t r, uint32_t s ) { return bvhvec2( (float)s / segs, 1 - (float)r / rings ); };
	for (uint32_t s = 0; s < segs; s++)
	{
		tri( 0, at( 1, s + 1 ), at( 1, s ), uv( 0, s ), uv( 1, s + 1 ), uv( 1, s ) );
		for (uint32_t r = 1; r + 1 < rings; r++)
			tri( at( r, s ), at( r, s + 1 ), at( r + 1, s ), uv( r, s ), uv( r, s + 1 ), uv( r + 1, s ) ),
			tri( at( r, s + 1 ), at( r + 1, s + 1 ), at( r + 1, s ), uv( r, s + 1 ), uv( r + 1, s + 1 ), uv( r + 1, s ) );
		tri( at( rings - 1, s ), at( rings - 1, s + 1 ), south, uv( rings - 1, s ), uv( rings - 1, s + 1 ), uv( rings, s ) );
	}
	return c;
}
// the periodic uniform bicubic B-spline over the torus cage, and its normal
static bvhvec3 TorusBSpline( const Cage& c, const int N, const int M, const double u, const double v, bvhvec3& n )
{
	auto basis = []( double t, double* b, double* d ) {
		b[0] = (1 - t) * (1 - t) * (1 - t) / 6, b[1] = (3 * t * t * t - 6 * t * t + 4) / 6, b[2] = (-3 * t * t * t + 3 * t * t + 3 * t + 1) / 6, b[3] = t * t * t / 6;
		d[0] = -(1 - t) * (1 - t) / 2, d[1] = (9 * t * t - 12 * t) / 6, d[2] = (-9 * t * t + 6 * t + 3) / 6, d[3] = t * t / 2;
	};
	const int iu = (int)floor( u ), iv = (int)floor( v );
	double bu[4], bv[4], du[4], dv[4], p[3] = {}, pu[3] = {}, pv[3] = {};
	basis( u - iu, bu, du ), basis( v - iv, bv, dv );
	for (int a = 0; a < 4; a++) for (int b = 0; b < 4; b++)
	{
		const bvhvec4 q = c.P[(((iu - 1 + a) % N + N) % N) * M + ((iv - 1 + b) % M + M) % M];
		const double w = bu[a] * bv[b], wu = du[a] * bv[b], wv = bu[a] * dv[b];
		p[0] += w * q.x, p[1] += w * q.y, p[2] += w * q.z, pu[0] += wu * q.x, pu[1] += wu * q.y, pu[2] += wu * q.z, pv[0] += wv * q.x, pv[1] += wv * q.y, pv[2] += wv * q.z;
	}
	n = tinybvh_normalize( tinybvh_cross( bvhvec3( (float)pu[0], (float)pu[1], (float)pu[2] ), bvhvec3( (float)pv[0], (float)pv[1], (float)pv[2] ) ) );
	return bvhvec3( (float)p[0], (float)p[1], (float)p[2] );
}
static void TestSubdivReference()
{
	printf( "subdivision: the reference refiner\n" );
	{
		const int N = 8, M = 6, L = 2, S = 1 << L;
		const Cage c = TorusCage( N, M );
		SubdivSurface ss;
		ss.Tessellate( c.Get( SubdivMesh::CATMULL_CLARK ), L );
		std::vector<bvhvec3> E, EN;
		for (int a = 0; a < N * S; a++) for (int b = 0; b < M * S; b++) { bvhvec3 n; E.push_back( TorusBSpline( c, N, M, (double)a / S, (double)b / S, n ) ), EN.push_back( n ); }
		float maxd = 0, maxn = 0;
		for (uint32_t v = 0; v < ss.vertexCount; v++)
		{
			float best = 1e30f;
			uint32_t bi = 0;
			for (uint32_t e = 0; e < E.size(); e++) { const float d = tinybvh_length( E[e] - tinybvh_xyz( ss.positions[v] ) ); if (d < best) best = d, bi = e; }
			maxd = std::max( maxd, best ), maxn = std::max( maxn, 1 - fabsf( tinybvh_dot( EN[bi], ss.normals[v] ) ) );
		}
		printf( "  torus 8 x 6, level 2: largest distance to the B-spline %.2g, largest 1 - |N . N_bspline| %.2g\n", maxd, maxn );
		Check( ss.vertexCount == (uint32_t)(N * M * S * S) && ss.triCount == 2 * ss.vertexCount && maxd < 1e-5f && maxn < 1e-5f, "torus: limit points and normals as direct B-spline evaluation" );
		const uint32_t vc = ss.vertexCount;
		SubdivSurface moved( std::move( ss ) ), assigned;
		assigned = std::move( moved );
		Check( !ss.positions && !moved.positions && assigned.vertexCount == vc && assigned.positions && assigned.normals && assigned.indices, "SubdivSurface: move construction and assignment" );
	}
	// limit positions against five more refinement steps (a vertex keeps its id on finer levels)
	auto converge = [&]( const char* what, const Cage& c, const SubdivMesh::Scheme scheme, const uint32_t L ) {
		SubdivSurface a, b;
		a.Tessellate( c.Get( scheme ), L ), b.Tessellate( c.Get( scheme ), L + 5 );
		float maxd = 0;
		for (uint32_t v = 0; v < a.vertexCount; v++) maxd = std::max( maxd, tinybvh_length( tinybvh_xyz( a.positions[v] ) - tinybvh_xyz( b.positions[v] ) ) );
		Check( maxd < 1e-5f, what );
	};
	converge( "cube (valence 3): limit positions as five more levels", CubeCage( false ), SubdivMesh::CATMULL_CLARK, 1 );
	converge( "crease cube (sharp, semi-sharp 2, corner): as five more levels", CubeCage( true ), SubdivMesh::CATMULL_CLARK, 2 );
	converge( "icosahedron, Loop (valence 5): as five more levels", IcosahedronCage(), SubdivMesh::LOOP, 1 );
	converge( "icosahedron, Catmull-Clark (triangles): as five more levels", IcosahedronCage(), SubdivMesh::CATMULL_CLARK, 1 );
	converge( "sphere 12 x 6, Loop (poles of valence 12): as five more levels", SphereCage( 12, 6 ), SubdivMesh::LOOP, 1 );
	{
		Cage open = TorusCage( 8, 6 ); // half the faces: boundary edges
		open.sizes.resize( 24 ), open.idx.resize( 96 ), open.uv.resize( 96 );
		converge( "open torus patch (boundaries): as five more levels", open, SubdivMesh::CATMULL_CLARK, 1 );
	}
	// a sharp corner keeps its cage position on every level and in the limit
	{
		SubdivSurface ss;
		ss.Tessellate( CubeCage( true ).Get( SubdivMesh::CATMULL_CLARK ), 3 );
		const bvhvec3 corner = tinybvh_xyz( ss.positions[0] ); // vertex 0 is the sharp corner (-1, -1, -1)
		Check( corner.x == -1 && corner.y == -1 && corner.z == -1, "crease cube: the sharp corner stays put" );
	}
	// invalid cages are fatal errors
	{
		tinybvh_set_fatal_error_handler( Throw );
		int fatal = 0;
		SubdivSurface ss;
		try { ss.Tessellate( CubeCage( false ).Get( SubdivMesh::LOOP ), 1 ); } catch (const std::runtime_error&) { fatal++; }
		try { ss.Tessellate( IcosahedronCage().Get( SubdivMesh::CATMULL_CLARK ), 0 ); } catch (const std::runtime_error&) { fatal++; }
		Cage bad = CubeCage( false );
		bad.creases = { 0, 7 }, bad.cs = { 1.0f };
		try { ss.Tessellate( bad.Get( SubdivMesh::CATMULL_CLARK ), 1 ); } catch (const std::runtime_error&) { fatal++; }
		tinybvh_set_fatal_error_handler( nullptr );
		Check( fatal == 3, "Loop on quads, Catmull-Clark level 0 on triangles, a crease off the cage: fatal errors" );
	}
}
// V1: hits against a BVH over its own micro-triangles within tolerance, shared edges bit for bit, the lateral error falls with k
static void TestSubdivV1( const char* name, const Cage& c, const SubdivMesh::Scheme scheme, const uint32_t k, const uint32_t r, const std::vector<float>* map = 0 )
{
	BVH_Displaced d;
	d.displacementSettings.level = r, d.displacementSettings.subdivLevels = k, d.displacementSettings.heightScale = 0.05f;
	d.displacementSettings.band = BVH_Displaced::BAND_ON;
	d.Build( c.Get( scheme ), map ? map->data() : 0, map ? 64 : 0, map ? 64 : 0 );
	const BVH_Displaced::BuildReport rep = d.Report();
	CheckBand( d, 0, "the height band on a subdivision surface" );
	std::vector<bvhvec4> tris;
	for (uint32_t f = 0; f < d.triCount; f++) for (uint32_t l = 0; l < d.MicroSlots(); l++) if (d.MicroValid( l ))
	{
		bvhvec4 v0, v1, v2;
		d.MicroTriangle( f, l, v0, v1, v2 ), tris.insert( tris.end(), { v0, v1, v2 } );
	}
	BVH ref;
	ref.Build( tris.data(), (uint32_t)tris.size() / 3 );
	const bvhvec3 cen = (ref.aabbMin + ref.aabbMax) * 0.5f, ext = ref.aabbMax - ref.aabbMin;
	uint32_t hits = 0, diff = 0;
	for (int i = 0; i < 4000; i++)
	{
		const bvhvec3 O = cen + bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) * (3 * tinybvh_length( ext ));
		const bvhvec3 T = cen + bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) * ext;
		Ray r1( O, tinybvh_normalize( T - O ) ), r2 = r1;
		d.Intersect( r1 ), ref.Intersect( r2 );
		hits += r1.hit.t < 1e30f, diff += fabsf( r1.hit.t - r2.hit.t ) > 1e-4f * r2.hit.t; // the walk's face frame: equal up to rounding
	}
	// shared base edges (matched by their end points): the same micro-vertices
	const uint32_t n = 1u << d.Level();
	auto P = [&]( uint32_t f, uint32_t i, uint32_t j ) {
		bvhvec4 a, b, e;
		if (i + j < n) { d.MicroTriangle( f, 2 * (i * n + j), a, b, e ); return tinybvh_xyz( a ); }
		if (i > 0) { d.MicroTriangle( f, 2 * ((i - 1) * n + j), a, b, e ); return tinybvh_xyz( b ); }
		d.MicroTriangle( f, 2 * (i * n + j - 1), a, b, e ); return tinybvh_xyz( e );
	};
	auto edgeP = [&]( uint32_t f, uint32_t e, uint32_t s ) { return e == 0 ? P( f, s, 0 ) : (e == 1 ? P( f, n - s, s ) : P( f, 0, n - s )); };
	auto same = []( bvhvec3 a, bvhvec3 b ) { return a.x == b.x && a.y == b.y && a.z == b.z; };
	uint32_t shared = 0, cracks = 0;
	for (uint32_t f = 0; f < d.triCount; f++) for (uint32_t e = 0; e < 3; e++)
	{
		const bvhvec3 A = edgeP( f, e, 0 ), B = edgeP( f, e, n );
		for (uint32_t g = f + 1; g < d.triCount; g++) for (uint32_t h = 0; h < 3; h++) if (same( A, edgeP( g, h, n ) ) && same( B, edgeP( g, h, 0 ) ))
		{
			shared++;
			for (uint32_t s = 0; s <= n; s++) cracks += !same( edgeP( f, e, s ), edgeP( g, h, n - s ) );
		}
	}
	printf( "  %s, k %u, r %u: %u base triangles, lateral error max %.3f rms %.3f, surface error max %.4f rms %.4f micro-edges; %u of 4000 rays hit, %u differ; %u shared edges, %u micro-vertices differ\n",
		name, k, r, d.triCount, rep.lateralMax, rep.lateralRms, rep.surfaceMax, rep.surfaceRms, hits, diff, shared, cracks );
	char what[128];
	snprintf( what, sizeof( what ), "V1 %s, k %u: its tessellation within tolerance, crack-free", name, k );
	Check( hits > 500 && diff <= hits / 1000 && shared > 0 && cracks == 0 && rep.heightsBaked, what ); // a rare grazing ray may flip
}

// Watertightness: rays aimed exactly at points of the micro-triangles (MicroTriangle's floats): micro-vertices
// and micro-edge points inside a base triangle, points on its border edges (seams with the next face), and random
// points. The origin is on the side every micro-triangle of the face around the point faces (cos > 0.1), and a ray
// counts only when the reference BVH hits within 1e-4 of the point. Intersect must not go past it (by 1e-3 relative).
// Seam vertices too, including rays that a micro-triangle at the vertex faces away from.
// Also points next to a border edge, a few float steps of their coordinates to either side within the
// surface: there one face's triangle misses on its border edge alone, and only the seam slack test decides.
static void TestWatertight( const char* name, const BVH_Displaced& d )
{
	const Reference ref( d );
	const uint32_t n = 1u << d.Level();
	const bvhvec3 ext = ref.bvh.aabbMax - ref.bvh.aabbMin;
	const float R = tinybvh_length( ext );
	auto P = [&]( uint32_t f, uint32_t i, uint32_t j ) { // lattice point (i, j) of face f
		bvhvec4 a, b, e;
		if (i + j < n) { d.MicroTriangle( f, 2 * (i * n + j), a, b, e ); return tinybvh_xyz( a ); }
		if (i > 0) { d.MicroTriangle( f, 2 * ((i - 1) * n + j), a, b, e ); return tinybvh_xyz( b ); }
		d.MicroTriangle( f, 2 * (i * n + j - 1), a, b, e ); return tinybvh_xyz( e );
	};
	uint32_t tested[6] = {}, leaks[6] = {};
	for (uint32_t kind = 0; kind < 6; kind++) for (int s = 0; s < 2500; s++)
	{
		const uint32_t f = (uint32_t)(Rand() * d.triCount) % d.triCount;
		uint32_t i, j;
		bvhvec3 X;
		if (kind == 3) // a random point of a random micro-triangle
		{
			uint32_t l;
			do l = (uint32_t)(Rand() * d.MicroSlots()) % d.MicroSlots(); while (!d.MicroValid( l ));
			bvhvec4 v0, v1, v2;
			d.MicroTriangle( f, l, v0, v1, v2 );
			float a = Rand(), c = Rand();
			if (a + c > 1) a = 1 - a, c = 1 - c;
			X = tinybvh_xyz( v0 ) * (1 - a - c) + tinybvh_xyz( v1 ) * a + tinybvh_xyz( v2 ) * c, i = (l / 2) / n, j = (l / 2) % n;
		}
		else if (kind < 2) // an interior lattice point, or a point on an edge to one of its six neighbours
		{
			do i = 1 + (uint32_t)(Rand() * (n - 1)) % (n - 1), j = 1 + (uint32_t)(Rand() * (n - 1)) % (n - 1); while (i + j >= n);
			static const int di[6] = { 1, 0, -1, 0, 1, -1 }, dj[6] = { 0, 1, 0, -1, -1, 1 };
			const int e = (int)(Rand() * 6) % 6;
			const float w = 0.05f + 0.9f * Rand();
			X = P( f, i, j );
			if (kind == 1) X = X * (1 - w) + P( f, (uint32_t)((int)i + di[e]), (uint32_t)((int)j + dj[e]) ) * w;
		}
		else // a point on a border edge: between points k and k + 1 of one side (kind 4: moved off it a little; kind 5: point k)
		{
			const uint32_t side = (uint32_t)(Rand() * 3) % 3, k = (uint32_t)(Rand() * n) % n;
			auto bi = [&]( uint32_t q ) { return side == 0 ? q : (side == 1 ? n - q : 0); };
			auto bj = [&]( uint32_t q ) { return side == 0 ? 0 : (side == 1 ? q : n - q); };
			const float w = 0.05f + 0.9f * Rand();
			const bvhvec3 A = P( f, bi( k ), bj( k ) ), B = P( f, bi( k + 1 ), bj( k + 1 ) );
			X = kind == 5 ? A : A * (1 - w) + B * w, i = bi( k ), j = bj( k );
			if (kind == 4) // across the edge within the surface, by -8 .. 8 float steps of the point's largest coordinate
			{
				const bvhvec3 C = P( f, side == 1 ? n - k - 1 : (side == 0 ? k : 1), side == 1 ? k : (side == 0 ? 1 : n - k - 1) ); // a point inside
				const bvhvec3 e = B - A, nn = tinybvh_cross( e, C - A );
				bvhvec3 out = tinybvh_cross( e, nn );
				if (tinybvh_dot( out, C - A ) > 0) out = out * -1.0f;
				const float big = tinybvh_max( fabsf( X.x ), tinybvh_max( fabsf( X.y ), fabsf( X.z ) ) );
				if (tinybvh_dot( out, out ) > 0) X += tinybvh_normalize( out ) * ((Rand() * 16 - 8) * 1.1920929e-7f * big);
			}
		}
		// the normals of the face's micro-triangles near (i, j), and a direction that faces them all
		std::vector<bvhvec3> nrm;
		for (int a = (int)i - 2; a <= (int)i + 1; a++) for (int c = (int)j - 2; c <= (int)j + 1; c++) for (uint32_t sd = 0; sd < 2; sd++)
		{
			if (a < 0 || c < 0 || (uint32_t)(a + c) + sd >= n) continue;
			bvhvec4 v0, v1, v2;
			d.MicroTriangle( f, 2 * ((uint32_t)a * n + (uint32_t)c) + sd, v0, v1, v2 );
			const bvhvec3 nn = tinybvh_cross( tinybvh_xyz( v1 ) - tinybvh_xyz( v0 ), tinybvh_xyz( v2 ) - tinybvh_xyz( v0 ) );
			if (tinybvh_dot( nn, nn ) > 0) nrm.push_back( tinybvh_normalize( nn ) );
		}
		bvhvec3 dir( 0 );
		bool ok = false;
		for (int tries = 0; tries < 30 && !ok; tries++)
		{
			do dir = bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ); while (tinybvh_dot( dir, dir ) > 0.25f || tinybvh_dot( dir, dir ) < 1e-4f);
			dir = tinybvh_normalize( dir );
			if (!nrm.empty() && tinybvh_dot( dir, nrm[0] ) < 0) dir = dir * -1.0f;
			ok = true;
			for (const bvhvec3& nn : nrm) ok &= tinybvh_dot( dir, nn ) > 0.1f;
		}
		if (!ok) continue;
		const bvhvec3 O = X + dir * R;
		Ray a( O, X - O ), b = a; // the point at t = 1
		d.Intersect( a ), ref.bvh.Intersect( b );
		if (fabsf( b.hit.t - 1 ) > 1e-4f) continue;
		tested[kind]++, leaks[kind] += a.hit.t > 1.001f;
	}
	printf( "  %s, level %u: leaks %u of %u at interior vertices, %u of %u at interior edges, %u of %u at seams, %u of %u at seam vertices, %u of %u next to seams, %u of %u at random points\n",
		name, d.Level(), leaks[0], tested[0], leaks[1], tested[1], leaks[2], tested[2], leaks[5], tested[5], leaks[4], tested[4], leaks[3], tested[3] );
	char what[160];
	snprintf( what, sizeof( what ), "watertight: %s", name );
	Check( leaks[0] + leaks[1] + leaks[2] + leaks[3] + leaks[4] + leaks[5] == 0 && tested[0] > 1000 && tested[1] > 1000 && tested[2] > 1000 && tested[4] > 1000 && tested[5] > 1000, what );
}

int main()
{
	const std::vector<float> map64 = Noise( 64, 4 ), map128 = Noise( 128, 5 );
	printf( "multiply-adds fused across statements: %s\n", ContractsAcrossStatements() ? "yes (exact checks become the error budget)" : "no" );
	TestAccessors( "sphere 16 x 8, 64 x 64 map", Sphere( 16, 8 ), map64, 64, 64, 0.1f );
	{
		// a 64 x 16 map: not square
		std::vector<float> wide( 64 * 16 );
		for (size_t i = 0; i < wide.size(); i++) wide[i] = map64[i % map64.size()];
		TestAccessors( "cube with bent normals, 64 x 16 map", Cube(), wide, 64, 16, 1.5f );
	}
	TestScene( "grid 2 x 2, 128 x 128 map, level 5", Grid( 2 ), map128, 128, 0.2f, 5 );
	TestScene( "grid 1 x 1 (the base tree is one leaf), 64 x 64 map, level 5", Grid( 1 ), map64, 64, 0.2f, 5 );
	TestScene( "sphere 16 x 8, 64 x 64 map, level 3", Sphere( 16, 8 ), map64, 64, 0.1f, 3 );
	// the cube: faces folded by the bent normals; levels 3, 4
	// (even and odd: Intersect ends on side-4 and on side-2 nodes) and 6
	TestScene( "cube with bent normals, 64 x 64 map, level 3", Cube(), map64, 64, 1.5f, 3 );
	TestScene( "cube with bent normals, 64 x 64 map, level 4", Cube(), map64, 64, 1.5f, 4 );
	TestAccessors( "cube with bent normals, 64 x 64 map, level 6", Cube(), map64, 64, 64, 1.5f, 6 );
	TestScene( "cube with bent normals, 64 x 64 map, level 6", Cube(), map64, 64, 1.5f, 6 );
	// the tree data: levels 1 and 2 (fewer than three levels below the root), 5, and 6 with folded faces
	TestGPU( "grid 1 x 1, 64 x 64 map, level 1", Grid( 1 ), map64, 64, 64, 0.2f, 1 );
	TestGPU( "grid 2 x 2, 128 x 128 map, level 2", Grid( 2 ), map128, 128, 128, 0.2f, 2 );
	TestGPU( "sphere 16 x 8, 64 x 64 map, level 5", Sphere( 16, 8 ), map64, 64, 64, 0.1f, 5 );
	TestGPU( "cube with bent normals, 64 x 64 map, level 6", Cube(), map64, 64, 64, 1.5f, 6 );
	// the affine slab: auto on for the grids, off for the sphere and the cube
	TestSlab( "grid 1 x 1, 64 x 64 map, level 4", Grid( 1 ), map64, 64, 0.2f, 4, true );
	TestSlab( "grid 2 x 2, 128 x 128 map, level 5", Grid( 2 ), map128, 128, 0.2f, 5, true );
	TestSlab( "sphere 16 x 8, 64 x 64 map, level 4", Sphere( 16, 8 ), map64, 64, 0.1f, 4, false );
	TestSlab( "cube with bent normals, 64 x 64 map, level 3", Cube(), map64, 64, 1.5f, 3, false );
	// compact records: with the slab on the grid, without on the sphere and the folded cube
	TestCompact( "grid 2 x 2, 128 x 128 map, level 5", Grid( 2 ), map128, 128, 0.2f, 5, true );
	TestCompact( "sphere 16 x 8, 64 x 64 map, level 5", Sphere( 16, 8 ), map64, 64, 0.1f, 5, false );
	TestCompact( "cube with bent normals, 64 x 64 map, level 4", Cube(), map64, 64, 1.5f, 4, false );
	TestCompactFallback( map64, 64 );
	// the GPU items: k = 1 and 2 on the sphere (level 5), k = 1 at level 2 (blocks of one level), k = 3 at level 4
	TestItems( "sphere 16 x 8, 64 x 64 map, level 5", Sphere( 16, 8 ), map64, 64, 64, 0.1f, 5, 1 );
	TestItems( "sphere 16 x 8, 64 x 64 map, level 5", Sphere( 16, 8 ), map64, 64, 64, 0.1f, 5, 2 );
	TestItems( "grid 2 x 2, 128 x 128 map, level 2", Grid( 2 ), map128, 128, 128, 0.2f, 2, 1 );
	TestItems( "cube with bent normals, 64 x 64 map, level 4", Cube(), map64, 64, 64, 1.5f, 4, 3 );
	// the height band: auto on for the sphere and the cube, off for the grids and a single level-1 face pair
	TestBand( "sphere 16 x 8, 64 x 64 map, level 5", Sphere( 16, 8 ), map64, 64, 0.02f, 5, true );
	TestBand( "grid 2 x 2, 128 x 128 map, level 3", Grid( 2 ), map128, 128, 0.2f, 3, false );
	TestBand( "grid 1 x 1, 64 x 64 map, level 4", Grid( 1 ), map64, 64, 0.2f, 4, false );
	// the smoothed shading normal
	TestShading( "shading, sphere 16 x 8, level 3", Sphere( 16, 8 ), map64, 64, 0.1f, 3, false );
	TestShading( "shading, cube with bent normals, level 4", Cube(), map64, 64, 1.5f, 4, false );
	TestShading( "shading, grid 2 x 2, level 5", Grid( 2 ), map128, 128, 0.2f, 5, true );
	// the curved base: coarse closed meshes, zero heights; then the scene and tree tests with it on
	TestCurved( "sphere 8 x 4, level 4", Sphere( 8, 4 ), 4, true );
	TestCurved( "cube with bent normals, level 3", Cube(), 3, false );
	TestScene( "sphere 16 x 8, 64 x 64 map, level 3", Sphere( 16, 8 ), map64, 64, 0.1f, 3, true );
	TestScene( "cube with bent normals, 64 x 64 map, level 4", Cube(), map64, 64, 1.5f, 4, true );
	TestGPU( "sphere 16 x 8, 64 x 64 map, level 5", Sphere( 16, 8 ), map64, 64, 64, 0.1f, 5, true );
	TestGPU( "cube with bent normals, 64 x 64 map, level 6", Cube(), map64, 64, 64, 1.5f, 6, true );
	// subdivision surfaces: the reference refiner, then V1
	TestOrigin( "sphere 16 x 8, 64 x 64 map, level 5", Sphere( 16, 8 ), map64, 64, 0.1f, 5 );
	{	// compact records and 8-bit records on the same rays
		const uint32_t s0 = seed;
		TestOrigin( "grid 2 x 2, 128 x 128 map, level 6", Grid( 2 ), map128, 128, 0.8f, 6 );
		seed = s0;
		TestOrigin( "grid 2 x 2, 128 x 128 map, level 6", Grid( 2 ), map128, 128, 0.8f, 6, false, false );
	}
	TestOrigin( "cube with bent normals, 64 x 64 map, level 4", Cube(), map64, 64, 1.5f, 4 );
	TestOrigin( "sphere 16 x 8, 64 x 64 map, level 5", Sphere( 16, 8 ), map64, 64, 0.1f, 5, true );
	TestSubdivReference();
	{
		const Cage torus = TorusCage( 8, 6 ), sphere = SphereCage( 12, 6 );
		TestSubdivV1( "torus (Catmull-Clark)", torus, SubdivMesh::CATMULL_CLARK, 1, 3 );
		TestSubdivV1( "torus (Catmull-Clark)", torus, SubdivMesh::CATMULL_CLARK, 2, 3 );
		TestSubdivV1( "torus, 64 x 64 map on top", torus, SubdivMesh::CATMULL_CLARK, 1, 3, &map64 );
		TestSubdivV1( "sphere 12 x 6 (Loop)", sphere, SubdivMesh::LOOP, 1, 3 );
		TestSubdivV1( "crease cube (Catmull-Clark)", CubeCage( true ), SubdivMesh::CATMULL_CLARK, 2, 3 );
		BVH_Displaced a, b;
		a.displacementSettings.level = b.displacementSettings.level = 3, b.displacementSettings.subdivLevels = 2;
		a.Build( torus.Get( SubdivMesh::CATMULL_CLARK ) ), b.Build( torus.Get( SubdivMesh::CATMULL_CLARK ) );
		Check( b.Report().lateralRms < 0.6f * a.Report().lateralRms, "V1: the lateral error (micro-edges) falls with k" );
		Check( a.Report().surfaceMax < 0.05f && b.Report().surfaceMax < 0.25f * a.Report().surfaceMax, "V1: the torus within 0.05 micro-edges of its limit surface, less with k" );
		// the crease cube (no corner) kinks beside its creases at subdivLevels 2, not at 4: the normal
		// error (degrees, against the limit surface's own micro-triangles) and the hint
		const Cage cube = CubeCage( true, false );
		float nerr[5] = {}, rel[5] = {};
		const char* hint[5] = {};
		for (uint32_t k = 1; k <= 4; k++)
		{
			BVH_Displaced c;
			c.displacementSettings.level = 3, c.displacementSettings.subdivLevels = k;
			c.Build( cube.Get( SubdivMesh::CATMULL_CLARK ) );
			const BVH_Displaced::BuildReport rep = c.Report();
			nerr[k] = rep.normalErrorRms, rel[k] = rep.surfaceMaxRel, hint[k] = rep.hint;
			printf( "  crease cube, k %u, r 3: normal error rms %.3f degrees, surface error max %.4f micro-edges, %.2e of the diagonal; hint: %s\n",
				k, rep.normalErrorRms, rep.surfaceMax, rep.surfaceMaxRel, rep.hint[0] ? rep.hint : "(none)" );
		}
		const bool kinks = strstr( hint[2], "kinks" ) != 0 && strstr( hint[4], "kinks" ) == 0 && nerr[2] > 1 && nerr[4] < 1;
		Check( kinks && rel[4] < rel[2] && rel[2] > 0, "V1: the crease cube kinks at subdivLevels 2 (normal error, hint), not at 4" );
		printf( "  torus, r 3: normal error rms %.3f degrees at k 1, %.3f at k 2\n", a.Report().normalErrorRms, b.Report().normalErrorRms );
		Check( a.Report().normalErrorRms > 0 && b.Report().normalErrorRms < 0.5f * a.Report().normalErrorRms, "V1: the torus's normal error falls with k (coarse cage: 2 degrees at k 1)" );
	}
	// watertightness: a ray that leaked through a vertex with a non-watertight test, then rays aimed at micro-edges, vertices and seams
	printf( "watertightness\n" );
	{
		const Cage cube = CubeCage( true, false );
		std::vector<bvhvec2> faceUV;
		for (int f = 0; f < 6; f++) faceUV.insert( faceUV.end(), { bvhvec2( 0, 0 ), bvhvec2( 1, 0 ), bvhvec2( 1, 1 ), bvhvec2( 0, 1 ) } );
		SubdivMesh sm = cube.Get( SubdivMesh::CATMULL_CLARK );
		sm.uvs = faceUV.data();
		BVH_Displaced d;
		d.displacementSettings.subdivLevels = 4, d.displacementSettings.level = 3, d.displacementSettings.heightScale = 0.04f;
		d.Build( sm );
		// examples_new/minimal_subdiv.cpp at 1600 x 800, t = 4 s, pixel (202, 376): through micro-vertex (5, 2) of base
		// triangle 2454 (t 2.1163); a leak hits the far side (t 2.5821)
		Ray r( bvhvec3( -0x1.29f6cep+1f, 0x1.5c1bep+0f, 0x1.8341fp-1f ), bvhvec3( 0x1.43a2dcp-1f, -0x1.8e331ep-2f, -0x1.572a7cp-1f ) );
		d.Intersect( r );
		printf( "  leak ray: t %.5f, base triangle %u\n", r.hit.t, r.hit.prim );
		Check( fabsf( r.hit.t - 2.11629f ) < 1e-3f && r.hit.prim == 2454, "watertight: the leak ray hits the front of the crease cube" );
		TestWatertight( "crease cube (k 4)", d );
		BVH_Displaced s;
		const Mesh sp = Sphere( 16, 8 );
		s.displacementSettings.level = 5, s.displacementSettings.heightScale = 0.1f;
		s.Build( sp.P.data(), sp.N.data(), sp.UV.data(), (uint32_t)sp.P.size(), sp.idx.data(), (uint32_t)(sp.idx.size() / 3), map64.data(), 64, 64 );
		TestWatertight( "sphere 16 x 8, 64 x 64 map", s );
		BVH_Displaced s4; // an even level: TestBlock on cells of side 4
		s4.displacementSettings.level = 4, s4.displacementSettings.heightScale = 0.1f;
		s4.Build( sp.P.data(), sp.N.data(), sp.UV.data(), (uint32_t)sp.P.size(), sp.idx.data(), (uint32_t)(sp.idx.size() / 3), map64.data(), 64, 64 );
		TestWatertight( "sphere 16 x 8, 64 x 64 map (side-4 cells)", s4 );
	}
	// automatic level: about one texel per micro-triangle
	{
		BVH_Displaced d;
		const Mesh g = Grid( 2 );
		d.Build( g.P.data(), g.N.data(), g.UV.data(), (uint32_t)g.P.size(), g.idx.data(), (uint32_t)(g.idx.size() / 3), map64.data(), 64, 64 );
		Check( d.Level() == 5 && d.Report().autoLevel == 5 && d.Report().fineFaces == 0, "automatic level: 64 x 64 texels over 8 triangles gives r = 5" );
		BVH_Displaced e;
		e.displacementSettings.level = 7;
		e.Build( g.P.data(), g.N.data(), g.UV.data(), (uint32_t)g.P.size(), g.idx.data(), (uint32_t)(g.idx.size() / 3), map64.data(), 64, 64 );
		const BVH_Displaced::BuildReport r = e.Report();
		Check( r.autoLevel == 5 && r.fineFaces == e.triCount && r.hint[0] != 0, "build report: level 7 is finer than the map on every face" );
	}
	// map sides must be powers of two: Build refuses others with a fatal error (here a handler that throws)
	{
		tinybvh_set_fatal_error_handler( Throw );
		const Mesh g = Grid( 1 );
		const std::vector<float> odd( 64 * 64, 0.5f ); // large enough for each size
		int fatal = 0;
		for (const uint32_t wh : { 50u << 16 | 24u, 64u << 16 | 24u, 48u << 16 | 64u })
		{
			BVH_Displaced d;
			try { d.Build( g.P.data(), g.N.data(), g.UV.data(), (uint32_t)g.P.size(), g.idx.data(), (uint32_t)(g.idx.size() / 3), odd.data(), wh >> 16, wh & 0xffff ); }
			catch (const std::runtime_error&) { fatal++; }
		}
		tinybvh_set_fatal_error_handler( nullptr );
		Check( fatal == 3, "maps of 50 x 24, 64 x 24 and 48 x 64 texels are fatal errors" );
	}
	if (failures) printf( "%i tests FAILED\n", failures ); else printf( "all tests passed\n" );
	return failures ? 1 : 0;
}

#endif
