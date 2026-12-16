// BVH_Displaced: hit for hit against the tessellated surface (a BVH over MicroTriangle, and brute force where they
// differ), on a grid, a sphere with smooth normals and a cube with bent corner normals (folded faces); rays at random
// and aimed exactly at micro-vertices and micro-edges; Intersect against IsOccluded on shadow rays; GetNormal; move;
// a TLAS with two instances; the zero tree's data (ruben-043, ruben-045); GetShadingNormal (albert-051). Synthetic meshes
// and height maps only.

#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#include <cstdio>
#include <cstdint>
#include <cstddef>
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
	bvhvec3 Normal( const uint32_t i ) const
	{
		const bvhvec3 a = tinybvh_xyz( tris[i * 3] ), b = tinybvh_xyz( tris[i * 3 + 1] ), c = tinybvh_xyz( tris[i * 3 + 2] );
		return tinybvh_normalize( tinybvh_cross( b - a, c - a ) );
	}
};

// The error budget (board/plans/displacement-cpu.md and displacement-gpu.md), against the tessellated surface: the
// reference hit is the reference BVH's, or brute force over every micro-triangle where the two disagree (the BVH
// misses some hits exactly on an edge). A flip is a ray where one side hits and the other misses, or where both hit
// but different surfaces (|dt| / t > 1e-4): a real miss (the reference hit is not found) or a false hit. Each flip
// is placed at an edge (within 1e-3 micro-cell of a micro-edge, in barycentric units of the micro-triangle), at a
// silhouette (|cos| < 0.05 between the ray and the micro-triangle) or inside. Limits: flips and occlusion flips at
// most 1 per 10,000 random rays (rays aimed exactly at micro-edges and vertices flip at edges by design, since the
// triangle test is not watertight: they only must not flip inside); no real miss inside; |dt| / t at most 1e-5 at
// p99.9 where both hit the same surface.
struct Budget
{
	uint32_t rays = 0, exact = 0, misses = 0, falseHits = 0, atEdge = 0, atSilhouette = 0, inside = 0, insideMisses = 0;
	uint32_t randomRays = 0, randomFlips = 0, occRays = 0, occFlips = 0;
	std::vector<float> dt;
	void Flip( const bool realMiss, const float edge, const float cosine, const bool aimed )
	{
		(realMiss ? misses : falseHits)++, randomFlips += !aimed;
		if (edge < 1e-3f) atEdge++; else if (fabsf( cosine ) < 0.05f) atSilhouette++; else inside++, insideMisses += realMiss;
	}
	float Quantile( const double q ) { if (dt.empty()) return 0; std::sort( dt.begin(), dt.end() ); return dt[(size_t)(q * (dt.size() - 1))]; }
	bool Pass() { return randomFlips * 10000ull <= randomRays && occFlips * 10000ull <= occRays && inside == 0 && insideMisses == 0 && Quantile( 0.999 ) <= 1e-5f; }
	void Print( const char* label )
	{
		printf( "  budget %s: %u rays, %u exact; flips %u (%u of %u random rays; %u real misses, %u false hits; %u at an edge, %u at a silhouette, %u inside); "
			"t error p99.9 %.2e, max %.2e; occlusion flips %u of %u random rays\n", label, rays, exact, misses + falseHits, randomFlips, randomRays, misses,
			falseHits, atEdge, atSilhouette, inside, Quantile( 0.999 ), Quantile( 1.0 ), occFlips, occRays );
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
	d.Intersect( a ), ref.bvh.Intersect( b );
	if (a.hit.t != b.hit.t) b = ref.BruteHit( r0 );
	bg.rays++, bg.randomRays += !aimed;
	const bool ah = a.hit.t < 1e30f, bh = b.hit.t < 1e30f;
	const float rel = ah && bh ? fabsf( a.hit.t - b.hit.t ) / b.hit.t : 0;
	if (a.hit.t == b.hit.t) bg.exact++;
	if (ah && bh && rel <= 1e-4f) bg.dt.push_back( rel );
	else if (bh && (!ah || a.hit.t > b.hit.t)) // the reference hit is not found
		bg.Flip( true, tinybvh_min( tinybvh_min( b.hit.u, b.hit.v ), 1 - b.hit.u - b.hit.v ), tinybvh_dot( ref.Normal( b.hit.prim ), r0.D ), aimed );
	else if (ah) bg.Flip( false, EdgeDistance( a.hit.u, a.hit.v, 1u << d.Level() ), tinybvh_dot( d.GetNormal( a ), r0.D ), aimed );
	if (aimed) return;
	Ray s( r0.O, r0.D, segment );
	bg.occRays++, bg.occFlips += d.IsOccluded( s ) != (b.hit.t < segment);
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

static void TestScene( const char* name, const Mesh& m, const std::vector<float>& map, const uint32_t w, const float scale, const uint32_t level, const bool curved = false, const bool bake16 = false )
{
	printf( "%s%s%s\n", name, curved ? ", curved base" : "", bake16 ? ", 16-bit baked heights" : "" );
	BVH_Displaced d;
	d.displacementSettings.level = level, d.displacementSettings.heightScale = scale, d.displacementSettings.curvedBase = curved;
	d.displacementSettings.bake16 = bake16;
	if (bake16) d.displacementSettings.bakeLimit = 1e9f; // bake whatever the map size
	d.Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), (uint32_t)(m.idx.size() / 3), map.data(), w, w );
	if (bake16) // albert-054: the codes decode to the float table exactly, on a power-of-two step
	{
		const size_t count = (size_t)d.triCount * d.MicroHeightsPerFace();
		size_t bad = 0;
		for (size_t k = 0; k < count; k++) bad += d.GetMicroHeights()[k] != d.H16Lo() + (float)d.GetMicroHeights16()[k] * d.H16Step();
		int e;
		Check( d.GetMicroHeights16() && bad == 0 && frexpf( d.H16Step(), &e ) == 0.5f, "bake16: codes decode to the baked floats, power-of-two step" );
	}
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
		Check( bg.Pass(), "error budget against the tessellated surface" );
		// bit for bit unless the compiler fuses multiply-adds across statements (-ffp-contract=fast, -Ofast): then the
		// class's and the reference's copies of the triangle test round differently, and only the budget below applies
		Check( (wrong == 0 || ContractsAcrossStatements()) && hits > 1000, "Intersect = tessellated surface" );
		Check( occWrong == 0, "IsOccluded agrees with Intersect" );
		Check( normalBad == 0, "GetNormal: unit length, facing the ray" );
	}
	// baked heights: the same mesh built the other way (baked if d is not, and the reverse) gives the same hits, bit for bit
	// (unless -ffast-math: then only the budget above applies)
	{
		BVH_Displaced o;
		o.displacementSettings = d.displacementSettings, o.displacementSettings.bakeLimit = d.GetMicroHeights() ? 0.0f : 1e30f;
		o.Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), (uint32_t)(m.idx.size() / 3), map.data(), w, w );
		uint32_t differ = 0;
		for (const Ray& r0 : rays)
		{
			Ray a = r0, b = r0;
			d.Intersect( a ), o.Intersect( b );
			differ += memcmp( &a.hit.t, &b.hit.t, 4 ) != 0 || memcmp( &a.hit.u, &b.hit.u, 4 ) != 0 || memcmp( &a.hit.v, &b.hit.v, 4 ) != 0 || a.hit.prim != b.hit.prim;
			Ray s1( r0.O, r0.D, a.hit.t < 1e30f ? a.hit.t * 1.0001f : 1e30f );
			differ += d.IsOccluded( s1 ) != o.IsOccluded( s1 );
		}
		printf( "  heights baked: %s; built the other way: %s\n", d.GetMicroHeights() ? "yes" : "no", o.GetMicroHeights() ? "yes" : "no" );
		if (bake16) printf( "  bake16: %u of the rays differ from unbaked float heights (quantized, expected)\n", differ ); // albert-054
		else Check( (differ == 0 || FastMath()) && (d.GetMicroHeights() != 0) != (o.GetMicroHeights() != 0), "baked heights: the same hits as unbaked, bit for bit" );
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
	d.displacementSettings.level = level, d.displacementSettings.heightScale = scale, d.displacementSettings.bakeLimit = 1e30f;
	d.displacementSettings.bake16 = false; // the float table, exact against unbaked (bake16, the default since albert-054: TestScene)
	const uint32_t triCount = (uint32_t)(m.idx.size() / 3);
	d.Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), triCount, map.data(), w, h );
	// baked heights: (n + 1)(n + 2) / 2 per face, (i, j) at i (2n + 3 - i) / 2 + j; vertex = P + h D (within rounding),
	// and the micro-triangles equal those of an unbaked build bit for bit
	{
		BVH_Displaced u;
		u.displacementSettings = d.displacementSettings, u.displacementSettings.bakeLimit = 0;
		u.Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), triCount, map.data(), w, h );
		const uint32_t n = 1u << d.Level(), V = (n + 1) * (n + 2) / 2;
		bool baked = d.GetMicroHeights() != 0 && u.GetMicroHeights() == 0 && d.MicroHeightsPerFace() == V && u.MicroHeightsPerFace() == 0;
		const BVH_Displaced::BuildReport rd = d.Report(), ru = u.Report();
		baked &= rd.heightsBaked && !ru.heightsBaked && d.Bytes() == u.Bytes() + (uint64_t)triCount * V * 4;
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
				baked &= memcmp( &a0, &c0, 12 ) == 0 && memcmp( &a1, &c1, 12 ) == 0 && memcmp( &a2, &c2, 12 ) == 0;
			}
		}
		baked &= worst <= 1e-5f * span;
		Check( baked, "baked heights: layout, P + h D, micro-triangles as unbaked" );
		BVH_Displaced none;
		none.displacementSettings = d.displacementSettings, none.displacementSettings.bakeLimit = 1;
		none.Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), triCount, map.data(), w, h );
		Check( (none.GetMicroHeights() != 0) == ((uint64_t)triCount * V <= (uint64_t)w * h), "bakeLimit 1: baked only when the table is no larger than the map" );
		BVH_Displaced def; // the default bakeLimit (2)
		def.displacementSettings = d.displacementSettings, def.displacementSettings.bakeLimit = BVH_Displaced().displacementSettings.bakeLimit;
		def.Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), triCount, map.data(), w, h );
		Check( def.displacementSettings.bakeLimit == 2 && (def.GetMicroHeights() != 0) == ((uint64_t)triCount * V <= 2ull * w * h), "default bakeLimit 2: baked when the table is at most twice the map" );
		BVH_Displaced def16; // the default bake16 (on, albert-054): codes exactly when baked
		def16.displacementSettings = d.displacementSettings, def16.displacementSettings.bake16 = BVH_Displaced().displacementSettings.bake16;
		def16.Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), triCount, map.data(), w, h );
		Check( def16.displacementSettings.bake16 && def16.GetMicroHeights() && def16.GetMicroHeights16() && std::string( def16.GPUOptions() ).find( "-DDISP_BAKED16=" ) != std::string::npos
			&& def16.Bytes() == d.Bytes() + (uint64_t)triCount * V * 2, "default bake16: 16-bit codes when baked, DISP_BAKED16, Bytes() counts them" );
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

// The zero tree's data (ruben-043; Build makes it since ruben-045; squares since don-033), which Intersect and the GPU
// kernel walk. Layout (cells, face records, base tree, options), and the proof both walks rely on: walking each face's
// tree top down with the agreed box function and the absolute ranges, every child box holds the micro-vertices below it.
struct ZeroCell { uint32_t l, a, b; };
static bool CellHolds( const uint32_t n, const ZeroCell& c, const uint32_t i, const uint32_t j ) // micro-vertex (i, j) in cell c
{
	const uint32_t S = n >> c.l, i0 = c.a * S, j0 = c.b * S;
	if (i < i0 || j < j0 || i > i0 + S || j > j0 + S) return false;
	return c.a + c.b + 1 < (1u << c.l) || (i - i0) + (j - j0) <= S; // a square, or the diagonal cell's lower triangle
}
// the agreed box function (GetGPUFaces): cell c's box for the range [hl, hh], over its four corners
// (i, j, 0) + h (DA + i DEi + j DEj), minus and plus (epsU, epsV, epsW)
static void CellBox( const BVH_Displaced::GPUFace& g, const uint32_t n, const ZeroCell& c, const float hl, const float hh, float lo[3], float hi[3] )
{
	const uint32_t S = n >> c.l;
	const float DA[3] = { g.DA.x, g.DA.y, g.DA.z }, DEi[3] = { g.DEi.x, g.DEi.y, g.DEi.z }, DEj[3] = { g.DEj.x, g.DEj.y, g.DEj.z }, ep[3] = { g.epsU, g.epsV, g.epsW };
	for (int a = 0; a < 3; a++) lo[a] = 1e30f, hi[a] = -1e30f;
	for (uint32_t x = 0; x < 2; x++) for (uint32_t y = 0; y < 2; y++)
	{
		const float fi = (float)((c.a + x) * S), fj = (float)((c.b + y) * S);
		for (int a = 0; a < 3; a++)
		{
			const float P = a == 0 ? fi : (a == 1 ? fj : 0.0f), D = (DA[a] + fi * DEi[a]) + fj * DEj[a];
			const float v0 = P + hl * D, v1 = P + hh * D;
			lo[a] = std::min( lo[a], std::min( v0, v1 ) ), hi[a] = std::max( hi[a], std::max( v0, v1 ) );
		}
	}
	for (int a = 0; a < 3; a++) lo[a] -= ep[a], hi[a] += ep[a];
}
static void TestGPU( const char* name, const Mesh& m, const std::vector<float>& map, const uint32_t w, const uint32_t h, const float scale, const uint32_t level, const bool curved = false )
{
	printf( "zero tree: %s%s\n", name, curved ? ", curved base" : "" );
	BVH_Displaced d, u;
	d.displacementSettings.level = level, d.displacementSettings.heightScale = scale, d.displacementSettings.bakeLimit = 1e30f;
	d.displacementSettings.curvedBase = curved, d.displacementSettings.bake16 = false; // the float table: the same tree as unbaked, bit for bit
	d.displacementSettings.gpuItemLevel = 0; // the tree over whole faces (TestItems checks k > 0)
	u.displacementSettings = d.displacementSettings, u.displacementSettings.bakeLimit = 0;
	const uint32_t triCount = (uint32_t)(m.idx.size() / 3);
	for (BVH_Displaced* x : { &d, &u }) x->Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), triCount, map.data(), w, h );
	const uint32_t L = d.Level(), n = 1u << L;
	const uint64_t perFace = d.GPURangesPerFace();
	// cells: per level the non-empty cells in rows of a, levels one after another (QIndex), the node reference packing
	// (side hoisted: with a < (1u << l) in the loop conditions MSVC 18 /O2 ran only half the rows here, don-033)
	bool cells = perFace > 0 && BVH_Displaced::QOff( 1 ) == 0 && 4 * (BVH_Displaced::QOff( L ) + 1) == perFace;
	for (uint32_t l = 1; l <= L; l++)
	{
		uint64_t next = BVH_Displaced::QOff( l );
		for (uint32_t a = 0, side = 1u << l; a < side; a++) for (uint32_t b = 0; a + b < side; b++) cells &= BVH_Displaced::QIndex( l, a, b ) == next++;
		cells &= next == BVH_Displaced::QOff( l + 1 );
	}
	Check( cells, "cells: QIndex numbers the non-empty cells of levels 1 .. L in order" );
	// ranges grouped by parent (don-034): each cell of levels 1 .. L one slot, 4 per cell of levels 0 .. L - 1, the
	// diagonal cells' empty children's slots (2^L - 1 of them) 0, 0
	{
		std::vector<uint8_t> slot( perFace, 0 );
		bool grouped = BVH_Displaced::QOff( L + 1 ) + (1ull << L) - 1 == perFace;
		for (uint32_t l = 1; l <= L; l++) for (uint32_t a = 0, side = 1u << l; a < side; a++) for (uint32_t b = 0; a + b < side; b++)
		{
			const uint64_t r = BVH_Displaced::RangeIndex( l, a, b );
			grouped &= r < perFace && r / 4 == BVH_Displaced::Group( l - 1, a >> 1, b >> 1 ) && slot[r < perFace ? r : 0]++ == 0;
		}
		for (uint64_t r = 0; r < perFace; r++) if (!slot[r]) for (uint32_t f = 0; f < triCount; f++) grouped &= d.GetGPURanges()[2 * (f * perFace + r)] == 0 && d.GetGPURanges()[2 * (f * perFace + r) + 1] == 0;
		Check( grouped, "ranges grouped by parent, empty children's slots 0" );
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
	bool records = true, ranges = true;
	uint64_t children = 0, uncovered = 0, short16 = 0;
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
		// the micro-vertices in the face's frame, where the computed boxes are
		for (uint32_t i = 0; i <= n; i++) for (uint32_t j = 0; i + j <= n; j++) grid[i * (n + 1) + j] = frame( grid[i * (n + 1) + j] );
		{
			// ranges: absolute integer intervals on a 16-bit grid of [hlo, hhi] (GetGPURanges, tom-045), within the parent's
			struct Item { ZeroCell c; uint32_t Pl, Ph; };
			std::vector<Item> stack = { { { 0, 0, 0 }, 0, 65535 } };
			const float hs = (hhi - hlo) * (1.0f / 65535.0f);
			auto hP = [&]( const uint32_t P ) { return P == 65535 ? hhi : hlo + (float)P * hs; };
			while (!stack.empty())
			{
				const Item it = stack.back();
				stack.pop_back();
				if (it.c.l == L) continue;
				for (uint32_t x = 0; x < 2; x++) for (uint32_t y = 0; y < 2; y++)
				{
					const ZeroCell cs = { it.c.l + 1, 2 * it.c.a + x, 2 * it.c.b + y };
					if (cs.a + cs.b >= (1u << cs.l)) continue; // empty
					const uint16_t* q = d.GetGPURanges() + 2 * ((size_t)f * perFace + BVH_Displaced::RangeIndex( cs.l, cs.a, cs.b ));
					const uint32_t cl = q[0], ch = q[1];
					const float hl = hP( cl ), hh = hP( ch );
					float lo[3], hi[3];
					CellBox( g, n, cs, hl, hh, lo, hi );
					bool in = true, held = true;
					for (uint32_t i = cs.a * (n >> cs.l); i <= (cs.a + 1) * (n >> cs.l); i++) for (uint32_t j = cs.b * (n >> cs.l); j <= (cs.b + 1) * (n >> cs.l); j++)
					{
						if (i + j > n || !CellHolds( n, cs, i, j )) continue;
						const bvhvec3& v = grid[i * (n + 1) + j];
						in &= v.x >= lo[0] && v.y >= lo[1] && v.z >= lo[2] && v.x <= hi[0] && v.y <= hi[1] && v.z <= hi[2];
						held &= hgt[i * (n + 1) + j] >= hl && hgt[i * (n + 1) + j] <= hh;
					}
					uncovered += !in, children++, short16 += !held, ranges &= hl >= hlo && hh <= hhi && cl <= ch && cl >= it.Pl && ch <= it.Ph;
					stack.push_back( { cs, cl, ch } );
				}
			}
		}
	}
	Check( records, "face records: root box holds the micro-vertices, eps, sheared frame, heights" );
	printf( "  %llu child boxes; uncovered %llu; ranges short of their heights (eps covers): %llu\n",
		(unsigned long long)children, (unsigned long long)uncovered, (unsigned long long)short16 );
	Check( uncovered == 0 && children == (uint64_t)triCount * BVH_Displaced::QOff( L + 1 ), "every computed child box holds its micro-vertices" );
	Check( ranges && d.GPURangeBytes() == 4ull * triCount * perFace, "absolute ranges: within the face's range and the parent's, 4 pairs per parent" );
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
	const uint64_t mapFloats = (uint64_t)d.MapWidth() * d.MapHeight();
	const uint64_t treeBytes = (uint64_t)d.GPUNodeCount() * sizeof( BVH_Displaced::Node ) + (uint64_t)triCount * (4 + 144) + d.GPURangeBytes() + (uint64_t)d.CurveFloats() * 4;
	Check( d.Bytes() == (uint64_t)triCount * (3 * 32 + (uint64_t)d.MicroHeightsPerFace() * 4) + mapFloats * 4 + treeBytes, "Bytes(): corners, map, baked heights, the tree" );
	bool same = u.GPURangeBytes() == d.GPURangeBytes() && u.GPUNodeCount() == d.GPUNodeCount();
	same = same && !memcmp( u.GetGPUFaces(), d.GetGPUFaces(), (size_t)triCount * 144 ) && !memcmp( u.GetGPURanges(), d.GetGPURanges(), d.GPURangeBytes() );
	same = same && !memcmp( u.GetGPUNodes(), d.GetGPUNodes(), d.GPUNodeCount() * sizeof( BVH_Displaced::Node ) );
	Check( same, "baked and unbaked heights: the same tree data, bit for bit" );
	BVH_Displaced moved( std::move( d ) );
	Check( d.GetGPUFaces() == 0 && d.GetGPUNodes() == 0 && moved.GetGPUFaces() != 0 && std::string( moved.GPUOptions() ) == opt, "tree data after a move" );
	const std::vector<uint8_t> faces( (const uint8_t*)moved.GetGPUFaces(), (const uint8_t*)moved.GetGPUFaces() + (size_t)triCount * 144 );
	moved.Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), triCount, map.data(), w, h );
	Check( moved.GetGPUFaces() != 0 && !memcmp( faces.data(), moved.GetGPUFaces(), faces.size() ) && std::string( moved.GPUOptions() ) == opt, "Build again: the same tree data" );
}

// The GPU items (displacementSettings.gpuItemLevel = k): the face data and the CPU's tree as with k = 0, bit for bit;
// per face its level-k cells once, each box holding the cell's micro-vertices, each interval its range; the
// tree over the items as the base tree over faces; options, stack, memory, the clamp to Level() - 1, a move
static void TestItems( const char* name, const Mesh& m, const std::vector<float>& map, const uint32_t w, const uint32_t h, const float scale, const uint32_t level, const uint32_t k )
{
	printf( "GPU items, level %u: %s\n", k, name );
	BVH_Displaced d, z;
	z.displacementSettings.level = level, z.displacementSettings.heightScale = scale, z.displacementSettings.gpuItemLevel = 0;
	d.displacementSettings = z.displacementSettings, d.displacementSettings.gpuItemLevel = k;
	const uint32_t triCount = (uint32_t)(m.idx.size() / 3);
	for (BVH_Displaced* x : { &d, &z }) x->Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), triCount, map.data(), w, h );
	const uint32_t L = d.Level(), n = 1u << L, per = ((1u << (2 * k)) + (1u << k)) / 2; // the cells of level k
	const uint64_t perFace = d.GPURangesPerFace(), firstK = BVH_Displaced::QOff( k );
	bool same = d.GPUItemLevel() == k && z.GPUItemLevel() == 0 && z.GetGPUItems() == 0 && z.GPUItemNodeCount() == 0;
	same = same && d.GPURangeBytes() == z.GPURangeBytes() && d.GPUNodeCount() == z.GPUNodeCount();
	same = same && !memcmp( d.GetGPUFaces(), z.GetGPUFaces(), (size_t)triCount * sizeof( BVH_Displaced::GPUFace ) ) && !memcmp( d.GetGPURanges(), z.GetGPURanges(), d.GPURangeBytes() );
	same = same && !memcmp( d.GetGPUNodes(), z.GetGPUNodes(), d.GPUNodeCount() * sizeof( BVH_Displaced::Node ) ) && !memcmp( d.GetGPUFaceList(), z.GetGPUFaceList(), triCount * 4 );
	Check( same, "items: faces, ranges and the tree over whole faces as with k = 0" );
	// each item: its node at level k once; its box holds the node's micro-vertices; its interval is the decoded one
	bool items = d.GPUItemCount() == triCount * per && d.GetGPUItems() != 0;
	std::vector<uint8_t> seen( (size_t)triCount * per, 0 );
	std::vector<bvhvec3> grid( (size_t)(n + 1) * (n + 1) );
	uint32_t loaded = ~0u;
	for (uint32_t x = 0; items && x < d.GPUItemCount(); x++)
	{
		const BVH_Displaced::GPUItem& it = d.GetGPUItems()[x];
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
		const uint16_t* qq = d.GetGPURanges() + ((size_t)it.face * perFace + BVH_Displaced::RangeIndex( k, q.a, q.b )) * 2;
		items &= it.Pl == (float)qq[0] && it.Ph == (float)qq[1];
	}
	for (size_t x = 0; items && x < seen.size(); x++) items = seen[x] == 1;
	Check( items, "items: each level-k node once, its box holds its micro-vertices, its interval is its node's range" );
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
				const BVH_Displaced::GPUItem& it = d.GetGPUItems()[x];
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
	Check( BVH_Displaced().displacementSettings.gpuItemLevel == 1, "gpuItemLevel defaults to 1" );
	const uint32_t count = d.GPUItemCount();
	BVH_Displaced moved( std::move( d ) );
	Check( d.GetGPUItems() == 0 && d.GetGPUItemNodes() == 0 && d.GPUItemCount() == 0 && moved.GPUItemCount() == count && moved.GetGPUItems() != 0, "items after a move" );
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
	Check( flatHits > 1000 && (flatBad == 0 || ContractsAcrossStatements()), "GetShadingNormal, zero heights: the blended corner normal exactly" );
	Check( dispHits > 1000 && dispBad == 0, flatNormals ? "GetShadingNormal, face normals at the corners: GetNormal's" : "GetShadingNormal, displaced: unit length" );
}

// The curved base (displacementSettings.curvedBase, ruben-059), on a closed mesh with zero heights, so the micro-vertices
// are the curved base itself: off leaves no curve data and no DISP_CURVED; on, faces that share an edge put its
// micro-vertices at the same floats (no cracks), the surface is rounder than the flat triangles (a sphere's micro-vertices
// nearer its radius), and the options carry DISP_CURVED, the offset after the baked heights (albert-054: no map in
// front of them; GetGPUHeights()) or after the map without them.
static void TestCurved( const char* name, const Mesh& m, const uint32_t level, const bool sphere )
{
	printf( "curved base: %s\n", name );
	const std::vector<float> zero( 64 * 64, 0.0f );
	const uint32_t triCount = (uint32_t)(m.idx.size() / 3);
	BVH_Displaced flat, cur, unbaked;
	flat.displacementSettings.level = cur.displacementSettings.level = level;
	cur.displacementSettings.curvedBase = true;
	flat.displacementSettings.bake16 = cur.displacementSettings.bake16 = false; // float baked heights: exact against unbaked (albert-054)
	unbaked.displacementSettings = cur.displacementSettings, unbaked.displacementSettings.bakeLimit = 0;
	for (BVH_Displaced* x : { &flat, &cur, &unbaked }) x->Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), triCount, zero.data(), 64, 64 );
	char baked[64], mapOnly[64];
	snprintf( baked, sizeof( baked ), " -DDISP_CURVED=%uu", (uint32_t)((uint64_t)triCount * cur.MicroHeightsPerFace()) );
	snprintf( mapOnly, sizeof( mapOnly ), " -DDISP_CURVED=%uu", unbaked.MapFloats() );
	Check( !flat.GetCurve() && flat.CurveFloats() == 0 && std::string( flat.GPUOptions() ).find( "DISP_CURVED" ) == std::string::npos && cur.CurveFloats() == 8 * triCount
		&& cur.GetMicroHeights() && std::string( cur.GPUOptions() ).find( baked ) != std::string::npos && std::string( unbaked.GPUOptions() ).find( mapOnly ) != std::string::npos
		&& std::string( cur.GPUOptions() ).find( " -DDISP_BAKED=0u" ) != std::string::npos && cur.GPUHeightFloats() == (uint64_t)triCount * cur.MicroHeightsPerFace() + cur.CurveFloats()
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
	// the baked and the evaluated curve agree (MicroVertex adds h_s where heights are not baked)
	bool same = true;
	for (uint32_t f = 0; f < triCount && same; f++) for (uint32_t t = 0; t < n * n && same; t++)
	{
		const uint32_t i = t / n, j = t % n;
		if (i + j >= n) continue;
		bvhvec4 p[3], q[3];
		cur.MicroTriangle( f, 2 * (i * n + j), p[0], p[1], p[2] ), unbaked.MicroTriangle( f, 2 * (i * n + j), q[0], q[1], q[2] );
		for (int k = 0; k < 3; k++) same = same && p[k].x == q[k].x && p[k].y == q[k].y && p[k].z == q[k].z;
	}
	Check( same, "curved base: baked and unbaked micro-vertices bit for bit" );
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

// Subdivision surfaces (ruben-060): cages written here, checked against direct B-spline evaluation, against more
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
static Cage CubeCage( const bool creased ) // quads; creased: sharp top edges, semi-sharp (2) vertical edges, a sharp corner
{
	Cage c;
	for (int i = 0; i < 8; i++) c.P.push_back( bvhvec4( (i & 1) ? 1.f : -1.f, (i & 2) ? 1.f : -1.f, (i & 4) ? 1.f : -1.f, 0 ) );
	const uint32_t f[6][4] = { { 0, 2, 3, 1 }, { 4, 5, 7, 6 }, { 0, 1, 5, 4 }, { 2, 6, 7, 3 }, { 0, 4, 6, 2 }, { 1, 3, 7, 5 } };
	for (int i = 0; i < 6; i++) { c.sizes.push_back( 4 ); for (int k = 0; k < 4; k++) c.idx.push_back( f[i][k] ); }
	if (!creased) return c;
	const uint32_t top[4][2] = { { 2, 3 }, { 3, 7 }, { 7, 6 }, { 6, 2 } }, vert[4][2] = { { 0, 2 }, { 1, 3 }, { 4, 6 }, { 5, 7 } };
	for (int i = 0; i < 4; i++) c.creases.insert( c.creases.end(), { top[i][0], top[i][1] } ), c.cs.push_back( SubdivMesh::SHARP );
	for (int i = 0; i < 4; i++) c.creases.insert( c.creases.end(), { vert[i][0], vert[i][1] } ), c.cs.push_back( 2.0f );
	c.corners.push_back( 0 ), c.vsh.push_back( SubdivMesh::SHARP );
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
// V1: hits against a BVH over its own micro-triangles, shared edges bit for bit, the lateral error falls with k
static void TestSubdivV1( const char* name, const Cage& c, const SubdivMesh::Scheme scheme, const uint32_t k, const uint32_t r, const std::vector<float>* map = 0 )
{
	BVH_Displaced d;
	d.displacementSettings.level = r, d.displacementSettings.subdivLevels = k, d.displacementSettings.heightScale = 0.05f;
	d.Build( c.Get( scheme ), map ? map->data() : 0, map ? 64 : 0, map ? 64 : 0 );
	const BVH_Displaced::BuildReport rep = d.Report();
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
		hits += r1.hit.t < 1e30f, diff += r1.hit.t != r2.hit.t;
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
	snprintf( what, sizeof( what ), "V1 %s, k %u: exact against its tessellation, crack-free", name, k );
	Check( hits > 500 && diff == 0 && shared > 0 && cracks == 0 && rep.heightsBaked, what );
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
	// the cube: faces folded by the bent normals (until ruben-045 the march tested them by brute force); levels 3, 4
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
	// the GPU items: k = 1 and 2 on the sphere (level 5), k = 1 at level 2 (blocks of one level), k = 3 at level 4
	TestItems( "sphere 16 x 8, 64 x 64 map, level 5", Sphere( 16, 8 ), map64, 64, 64, 0.1f, 5, 1 );
	TestItems( "sphere 16 x 8, 64 x 64 map, level 5", Sphere( 16, 8 ), map64, 64, 64, 0.1f, 5, 2 );
	TestItems( "grid 2 x 2, 128 x 128 map, level 2", Grid( 2 ), map128, 128, 128, 0.2f, 2, 1 );
	TestItems( "cube with bent normals, 64 x 64 map, level 4", Cube(), map64, 64, 64, 1.5f, 4, 3 );
	// the smoothed shading normal (albert-051)
	TestShading( "shading, sphere 16 x 8, level 3", Sphere( 16, 8 ), map64, 64, 0.1f, 3, false );
	TestShading( "shading, cube with bent normals, level 4", Cube(), map64, 64, 1.5f, 4, false );
	TestShading( "shading, grid 2 x 2, level 5", Grid( 2 ), map128, 128, 0.2f, 5, true );
	// the curved base (ruben-059): coarse closed meshes, zero heights; then the scene and tree tests with it on
	TestCurved( "sphere 8 x 4, level 4", Sphere( 8, 4 ), 4, true );
	TestCurved( "cube with bent normals, level 3", Cube(), 3, false );
	TestScene( "sphere 16 x 8, 64 x 64 map, level 3", Sphere( 16, 8 ), map64, 64, 0.1f, 3, true );
	TestScene( "cube with bent normals, 64 x 64 map, level 4", Cube(), map64, 64, 1.5f, 4, true );
	// 16-bit baked heights (albert-054): the CPU walk against the tessellation of the same (decoded) heights
	TestScene( "sphere 16 x 8, 64 x 64 map, level 3", Sphere( 16, 8 ), map64, 64, 0.1f, 3, false, true );
	TestScene( "cube with bent normals, 64 x 64 map, level 6", Cube(), map64, 64, 1.5f, 6, false, true );
	TestGPU( "sphere 16 x 8, 64 x 64 map, level 5", Sphere( 16, 8 ), map64, 64, 64, 0.1f, 5, true );
	TestGPU( "cube with bent normals, 64 x 64 map, level 6", Cube(), map64, 64, 64, 1.5f, 6, true );
	// subdivision surfaces (ruben-060): the reference refiner, then V1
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
