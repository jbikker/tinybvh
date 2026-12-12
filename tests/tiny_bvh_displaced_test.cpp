// BVH_Displaced: hit for hit against the tessellated surface (a BVH over MicroTriangle, and brute force where they
// differ), on a grid, a sphere with smooth normals and a cube with bent corner normals (degenerate prisms); rays
// at random and aimed exactly at micro-vertices and micro-edges; Intersect against IsOccluded on shadow rays;
// skipping on and off; GetNormal; move; a TLAS with two instances. Synthetic meshes and height maps only.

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

static void TestScene( const char* name, const Mesh& m, const std::vector<float>& map, const uint32_t w, const float scale, const uint32_t level, const bool expectDegenerate )
{
	printf( "%s\n", name );
	BVH_Displaced d;
	d.displacementSettings.level = level, d.displacementSettings.heightScale = scale;
	d.Build( m.P.data(), m.N.data(), m.UV.data(), (uint32_t)m.P.size(), m.idx.data(), (uint32_t)(m.idx.size() / 3), map.data(), w, w );
	const Reference ref( d );
	printf( "  %u base triangles, level %u, %zu micro-triangles, %u degenerate\n", d.triCount, d.Level(), ref.face.size(), d.DegenerateCount() );
	Check( expectDegenerate == (d.DegenerateCount() > 0), "degenerate prisms where expected" );
	std::vector<Ray> rays = MakeRays( d, ref, 4000 );
	if (d.PatchCount() > d.triCount)
	{
		// faces split into patches: 2000 more rays at micro-vertices and micro-edge midpoints on patch borders
		// (i or j a multiple of the patch size), from random directions
		const uint32_t n = 1u << d.Level(), S = 1u << BVH_Displaced::PATCH_LOG2;
		std::vector<uint32_t> border;
		for (uint32_t t = 0; t < (uint32_t)ref.face.size(); t++)
		{
			const uint32_t cell = ref.local[t] >> 1, i = cell / n, j = cell % n;
			if (i % S == 0 || j % S == 0 || (i + 1) % S == 0 || (j + 1) % S == 0) border.push_back( t );
		}
		const float r = tinybvh_length( d.aabbMax - d.aabbMin );
		for (uint32_t k = 0; k < 2000 && !border.empty(); k++)
		{
			const uint32_t t = border[(size_t)(Rand() * (border.size() - 1))];
			const bvhvec3 a = tinybvh_xyz( ref.tris[t * 3] ), b = tinybvh_xyz( ref.tris[t * 3 + 1] ), c = tinybvh_xyz( ref.tris[t * 3 + 2] );
			const bvhvec3 target = (k % 3 == 0) ? a : ((k % 3 == 1) ? (a + b) * 0.5f : (b + c) * 0.5f);
			const bvhvec3 dir = tinybvh_normalize( bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) + bvhvec3( 1e-4f ) );
			rays.push_back( Ray( target - dir * r, dir ) );
		}
		printf( "  %u patches; 2000 rays at patch borders added\n", d.PatchCount() );
	}
	for (int skipping = 1; skipping >= 0; skipping--)
	{
		d.displacementSettings.skipping = skipping != 0;
		uint32_t hits = 0, same = 0, ties = 0, refMissed = 0, wrong = 0, occWrong = 0, normalBad = 0;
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
			// IsOccluded on the segment to just past the hit, and to just before it
			if (a.hit.t < 1e30f)
			{
				Ray s1( r0.O, r0.D, a.hit.t * 1.0001f ), s2( r0.O, r0.D, a.hit.t * 0.9999f );
				occWrong += !d.IsOccluded( s1 );
				if (d.IsOccluded( s2 )) { Ray s3 = s2; d.Intersect( s3 ); occWrong += s3.hit.t >= s2.hit.t; }
				const bvhvec3 nn = d.GetNormal( a );
				normalBad += !(fabsf( tinybvh_length( nn ) - 1 ) < 1e-3f && tinybvh_dot( nn, r0.D ) <= 0);
			}
		}
		printf( "  skipping %d: %u hits; same %u, ties %u, reference BVH missed %u, wrong %u; occlusion wrong %u\n", skipping, hits, same, ties, refMissed, wrong, occWrong );
		Budget bg;
		const float span = tinybvh_length( d.aabbMax - d.aabbMin );
		for (size_t i = 0; i < rays.size(); i++) Classify( bg, d, ref, rays[i], span * (0.5f + 1.5f * (float)fmod( i * 0.6180339887, 1.0 )), (i & 1) != 0 );
		bg.Print( skipping ? "(skipping)" : "(march only)" );
		Check( bg.Pass(), "error budget against the tessellated surface" );
		// bit for bit unless the compiler fuses multiply-adds across statements (-ffp-contract=fast, -Ofast): then the
		// class's and the reference's copies of the triangle test round differently, and only the budget below applies
		Check( (wrong == 0 || ContractsAcrossStatements()) && hits > 1000, skipping ? "Intersect = tessellated surface (skipping)" : "Intersect = tessellated surface (march only)" );
		Check( occWrong == 0, "IsOccluded agrees with Intersect" );
		Check( normalBad == 0, "GetNormal: unit length, facing the ray" );
	}
	d.displacementSettings.skipping = true;
	// baked heights: the same mesh built the other way (baked if d is not, and the reverse) gives the same hits, bit for bit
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
		Check( differ == 0 && (d.GetMicroHeights() != 0) != (o.GetMicroHeights() != 0), "baked heights: the same hits as unbaked, bit for bit" );
	}
	// move: the callbacks follow the object
	{
		BVH_Displaced moved( std::move( d ) );
		uint32_t diff = 0;
		for (size_t i = 0; i < 500; i++) { Ray a = rays[i], b = rays[i]; moved.Intersect( a ), ref.bvh.Intersect( b ); diff += a.hit.t != b.hit.t && a.hit.t != ref.Brute( rays[i] ); }
		Check( diff == 0 && d.triCount == 0, "move construction" );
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
	static_assert( sizeof( BVH_Displaced::Face ) == 88, "Face is 88 bytes" );
	BVH_Displaced d;
	d.displacementSettings.level = level, d.displacementSettings.heightScale = scale, d.displacementSettings.bakeLimit = 1e30f;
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
		const bvhvec3* P = d.GetCornerPositions(), *N = d.GetCornerNormals();
		const float* sc = d.GetCornerScales();
		float worst = 0, span = tinybvh_length( d.aabbMax - d.aabbMin );
		for (uint32_t f = 0; baked && f < triCount; f++)
		{
			for (uint32_t i = 0; i <= n; i++) for (uint32_t j = 0; i + j <= n; j++)
			{
				const float hgt = d.GetMicroHeights()[(size_t)f * V + i * (2 * n + 3 - i) / 2 + j];
				const float b1 = (float)i / n, b2 = (float)j / n, b0 = 1 - b1 - b2;
				const bvhvec3 p = P[f * 3] * b0 + P[f * 3 + 1] * b1 + P[f * 3 + 2] * b2;
				const bvhvec3 dir = N[f * 3] * sc[f * 3] * b0 + N[f * 3 + 1] * sc[f * 3 + 1] * b1 + N[f * 3 + 2] * sc[f * 3 + 2] * b2;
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
		Check( rd.degenerateFaces == d.DegenerateCount() && rd.zeroAreaFaces == 0 && rd.fineFaces <= triCount && (rd.degenerateFaces == 0 || rd.hint[0] != 0), "build report: counts and hint" );
	}
	// corners: 3 per base triangle in index order
	bool corners = d.GetCornerPositions() && d.GetCornerNormals() && d.GetCornerUVs() && d.GetCornerScales();
	for (uint32_t c = 0; corners && c < triCount * 3; c++)
	{
		const uint32_t v = m.idx[c];
		const bvhvec3 p = d.GetCornerPositions()[c], n = d.GetCornerNormals()[c];
		const bvhvec2 uv = d.GetCornerUVs()[c];
		corners = p.x == m.P[v].x && p.y == m.P[v].y && p.z == m.P[v].z && uv.x == m.UV[v].x && uv.y == m.UV[v].y;
		corners &= fabsf( tinybvh_length( n ) - 1 ) < 1e-5f && tinybvh_dot( n, tinybvh_normalize( m.N[v] ) ) > 0.9999f;
		corners &= d.GetCornerScales()[c] >= 1 && d.GetCornerScales()[c] <= 1 / d.displacementSettings.creaseCos * 1.0001f; // 1 / c_k
	}
	Check( corners, "corner arrays: 3 per base triangle, in index order" );
	// faces: count, the degenerate flags against DegenerateCount, a box per degenerate face
	uint32_t degenerate = 0;
	bool faces = d.GetFaces() != 0;
	for (uint32_t f = 0; faces && f < triCount; f++)
	{
		const BVH_Displaced::Face& fd = d.GetFaces()[f];
		faces = fd.degenerate <= 1 && fd.dlo <= fd.dhi, degenerate += fd.degenerate;
		if (fd.degenerate) faces &= fd.eps == 0 && fd.lo[0].x <= fd.lo[1].x && fd.lo[0].y <= fd.lo[1].y && fd.lo[0].z <= fd.lo[1].z;
		else faces &= fd.eps >= 0 && fd.eps < 0.5f;
	}
	Check( faces && degenerate == d.DegenerateCount(), "faces: one per base triangle, degenerate flags" );
	// hulls: 80 bytes, one per face; all zero for a degenerate face; otherwise unit normals, side planes parallel to
	// n, and every micro-vertex of the face inside, with the ray-time widening (the point as the origin)
	static_assert( sizeof( BVH_Displaced::Hull ) == 80 && offsetof( BVH_Displaced::Hull, dhi ) == 16 && offsetof( BVH_Displaced::Hull, m ) == 32, "Hull layout" );
	bool hulls = d.GetHulls() != 0;
	for (uint32_t f = 0; hulls && f < triCount; f++)
	{
		const BVH_Displaced::Hull& hl = d.GetHulls()[f];
		if (d.GetFaces()[f].degenerate)
		{
			const unsigned char* b = (const unsigned char*)&hl;
			for (size_t i = 0; i < sizeof( hl ); i++) hulls &= b[i] == 0;
			continue;
		}
		hulls = fabsf( tinybvh_length( hl.n ) - 1 ) < 1e-5f && hl.dlo <= hl.dhi;
		for (int k = 0; k < 3; k++)
		{
			const bvhvec3 mk( hl.m[k].x, hl.m[k].y, hl.m[k].z );
			hulls &= fabsf( tinybvh_length( mk ) - 1 ) < 1e-5f && fabsf( tinybvh_dot( mk, hl.n ) ) < 1e-5f;
		}
		for (uint32_t l = 0; l < d.MicroSlots(); l++) if (d.MicroValid( l ))
		{
			bvhvec4 v[3];
			d.MicroTriangle( f, l, v[0], v[1], v[2] );
			for (int i = 0; i < 3; i++)
			{
				const bvhvec3 x = tinybvh_xyz( v[i] );
				const float xn = tinybvh_dot( hl.n, x ), tol = 1e-5f * (fabsf( xn ) + fabsf( hl.dlo ) + fabsf( hl.dhi ));
				hulls &= xn >= hl.dlo - tol && xn <= hl.dhi + tol;
				for (int k = 0; k < 3; k++)
				{
					const float xm = tinybvh_dot( bvhvec3( hl.m[k].x, hl.m[k].y, hl.m[k].z ), x );
					hulls &= xm <= hl.m[k].w + 1e-5f * (fabsf( xm ) + fabsf( hl.m[k].w ));
				}
			}
		}
	}
	Check( hulls, "hulls: one per face, zero if degenerate, micro-vertices inside" );
	// the prism BVH: one primitive per base triangle, each once
	const BVH& prisms = d.GetPrismBVH();
	bool bvhOk = prisms.triCount == triCount && prisms.idxCount == triCount && prisms.usedNodes == d.usedNodes && prisms.bvhNode && prisms.primIdx;
	if (bvhOk)
	{
		std::vector<uint32_t> seen( triCount, 0 );
		for (uint32_t i = 0; i < triCount; i++) if (prisms.primIdx[i] < triCount) seen[prisms.primIdx[i]]++;
		for (uint32_t i = 0; i < triCount; i++) bvhOk &= seen[i] == 1;
	}
	Check( bvhOk, "prism BVH: each base triangle once" );
	// the 4-wide tree: 112-byte nodes, 8-byte patches in leaf order; every leaf reference in range, every patch in
	// exactly one leaf, every micro-cell of every base triangle in exactly one patch (a whole face: i0 = j0 = 0,
	// sizeLog2 = Level(); a split face: aligned squares of 2^PATCH_LOG2 cells), every leaf box holding its patches
	// (a whole face: its corner box from GetFaces; a split one: the micro-triangles of its cells)
	static_assert( sizeof( BVH_Displaced::Node ) == 112 && sizeof( BVH_Displaced::Patch ) == 8, "Node and Patch layout" );
	const uint32_t n = 1u << d.Level();
	bool wideOk = d.GetNodes() && d.GetPatches() && d.NodeCount() >= 1 && d.PatchCount() >= triCount;
	if (wideOk)
	{
		std::vector<uint32_t> inLeaf( d.PatchCount(), 0 ), nodeSeen( d.NodeCount(), 0 );
		std::vector<uint8_t> cellSeen( (size_t)triCount * n * n, 0 );
		std::vector<uint32_t> todo = { 0 };
		nodeSeen[0] = 1;
		while (!todo.empty() && wideOk)
		{
			const BVH_Displaced::Node& nd = d.GetNodes()[todo.back()];
			todo.pop_back();
			for (int k = 0; k < 4; k++)
			{
				const uint32_t c = nd.child[k];
				if (c == 0) { wideOk &= nd.xmin[k] == 1e30f; continue; }
				if (!(c >> 31)) { wideOk &= c < d.NodeCount() && nodeSeen[c]++ == 0; if (wideOk) todo.push_back( c ); continue; }
				const uint32_t first = c & ((1u << 27) - 1), count = ((c >> 27) & 15) + 1;
				wideOk &= first + count <= d.PatchCount();
				for (uint32_t p = first; wideOk && p < first + count; p++)
				{
					const BVH_Displaced::Patch& pt = d.GetPatches()[p];
					inLeaf[p]++;
					const uint32_t sl = pt.ij >> 24, i0 = pt.ij & 4095, j0 = (pt.ij >> 12) & 4095, S = 1u << sl;
					const bool whole = sl == d.Level() && i0 == 0 && j0 == 0;
					wideOk &= pt.face < triCount && (whole || (sl == BVH_Displaced::PATCH_LOG2 && i0 % S == 0 && j0 % S == 0 && i0 + j0 < n));
					if (!wideOk) break;
					auto inside = [&]( const bvhvec3 a ) { return a.x >= nd.xmin[k] && a.y >= nd.ymin[k] && a.z >= nd.zmin[k] && a.x <= nd.xmax[k] && a.y <= nd.ymax[k] && a.z <= nd.zmax[k]; };
					for (uint32_t i = i0; i < i0 + S && i < n; i++) for (uint32_t j = j0; j < j0 + S && i + j < n; j++)
					{
						cellSeen[((size_t)pt.face * n + i) * n + j]++;
						if (whole) continue;
						for (uint32_t l = 2 * (i * n + j); l < 2 * (i * n + j) + 2; l++) if (d.MicroValid( l ))
						{
							bvhvec4 v0, v1, v2;
							d.MicroTriangle( pt.face, l, v0, v1, v2 );
							wideOk &= inside( tinybvh_xyz( v0 ) ) && inside( tinybvh_xyz( v1 ) ) && inside( tinybvh_xyz( v2 ) );
						}
					}
					if (!whole) continue;
					const BVH_Displaced::Face& fd = d.GetFaces()[pt.face];
					const int np = fd.degenerate ? 2 : 3; // the clip corners, or for a degenerate face its box min and max
					for (int q = 0; q < np; q++) wideOk &= inside( fd.lo[q] ) && inside( fd.degenerate ? fd.lo[q] : fd.hi[q] );
				}
			}
		}
		for (uint32_t p = 0; wideOk && p < d.PatchCount(); p++) wideOk = inLeaf[p] == 1;
		for (uint32_t f = 0; f < triCount; f++) for (uint32_t i = 0; i < n; i++) for (uint32_t j = 0; i + j < n; j++)
			wideOk &= cellSeen[((size_t)f * n + i) * n + j] == 1;
	}
	Check( wideOk, "4-wide tree: nodes, leaf references, patches cover each cell once, boxes" );
	// faces split into patches: degenerate ones and those with eps of at least PATCH_MIN_EPS cells, above PATCH_LOG2
	uint32_t splitFaces = 0;
	for (uint32_t f = 0; f < triCount; f++)
		splitFaces += d.Level() > BVH_Displaced::PATCH_LOG2 && (d.GetFaces()[f].degenerate || d.GetFaces()[f].eps * (float)n >= BVH_Displaced::PATCH_MIN_EPS);
	const uint32_t perFace = (n >> BVH_Displaced::PATCH_LOG2) * ((n >> BVH_Displaced::PATCH_LOG2) + 1) / 2;
	Check( d.PatchCount() == triCount + splitFaces * (perFace - 1), "patches on degenerate and wide-eps faces only" );
	// height map: level 0 is the input; levels 1.. halve, round up, end at 1 x 1; (lo, hi) bound the texels below
	bool mapOk = d.GetHeightMap() && d.MapWidth() == w && d.MapHeight() == h && d.MipLevels() >= 1 && d.MipOffset( 0 ) == 0;
	for (uint32_t i = 0; mapOk && i < w * h; i++) mapOk = d.GetHeightMap()[i] == map[i];
	for (uint32_t L = 1; mapOk && L < d.MipLevels(); L++)
	{
		mapOk = d.MipWidth( L ) == (d.MipWidth( L - 1 ) + 1) / 2 && d.MipHeight( L ) == (d.MipHeight( L - 1 ) + 1) / 2;
		mapOk &= d.MipOffset( L ) == (L == 1 ? w * h : d.MipOffset( L - 1 ) + 2 * d.MipWidth( L - 1 ) * d.MipHeight( L - 1 ));
		const uint32_t span = 1u << L;
		for (uint32_t y = 0; mapOk && y < d.MipHeight( L ); y++) for (uint32_t x = 0; mapOk && x < d.MipWidth( L ); x++)
		{
			const float* p = d.GetHeightMap() + d.MipOffset( L ) + 2 * (x + y * d.MipWidth( L ));
			float lo = 1e30f, hi = -1e30f;
			for (uint32_t ty = y * span; ty < tinybvh_min( (y + 1) * span, h ); ty++)
				for (uint32_t tx = x * span; tx < tinybvh_min( (x + 1) * span, w ); tx++) lo = tinybvh_min( lo, map[tx + ty * w] ), hi = tinybvh_max( hi, map[tx + ty * w] );
			mapOk = p[0] == lo && p[1] == hi;
		}
	}
	const uint32_t last = d.MipLevels() - 1;
	mapOk &= d.MipWidth( last ) == 1 && d.MipHeight( last ) == 1 && d.MapFloats() == (last ? d.MipOffset( last ) + 2 : w * h);
	Check( mapOk, "height map and min-max mips: offsets, sizes, ranges" );
	// moving the object moves what the accessors see
	const float* heights = d.GetHeightMap();
	const uint32_t patches = d.PatchCount();
	BVH_Displaced moved( std::move( d ) );
	Check( moved.GetHeightMap() == heights && d.GetHeightMap() == 0 && d.GetFaces() == 0 && d.GetHulls() == 0 && moved.GetHulls() != 0 && moved.GetPrismBVH().triCount == triCount, "accessors after a move" );
	Check( d.GetNodes() == 0 && d.GetPatches() == 0 && moved.GetNodes() != 0 && moved.PatchCount() == patches, "4-wide tree after a move" );
}

int main()
{
	const std::vector<float> map64 = Noise( 64, 4 ), map128 = Noise( 128, 5 );
	printf( "multiply-adds fused across statements: %s\n", ContractsAcrossStatements() ? "yes (exact checks become the error budget)" : "no" );
	TestAccessors( "sphere 16 x 8, 64 x 64 map", Sphere( 16, 8 ), map64, 64, 64, 0.1f );
	{
		// a 64 x 16 map: mip levels that are not square down to 1 x 1
		std::vector<float> wide( 64 * 16 );
		for (size_t i = 0; i < wide.size(); i++) wide[i] = map64[i % map64.size()];
		TestAccessors( "cube with bent normals, 64 x 16 map", Cube(), wide, 64, 16, 1.5f );
	}
	TestScene( "grid 2 x 2, 128 x 128 map, level 5", Grid( 2 ), map128, 128, 0.2f, 5, false );
	TestScene( "grid 1 x 1 (the prism BVH is one leaf), 64 x 64 map, level 5", Grid( 1 ), map64, 64, 0.2f, 5, false );
	TestScene( "sphere 16 x 8, 64 x 64 map, level 3", Sphere( 16, 8 ), map64, 64, 0.1f, 3, false );
	TestScene( "cube with bent normals, 64 x 64 map, level 3", Cube(), map64, 64, 1.5f, 3, true );
	// level 6: the degenerate faces are split into 16-cell patches
	TestAccessors( "cube with bent normals, 64 x 64 map, level 6 (patches)", Cube(), map64, 64, 64, 1.5f, 6 );
	TestScene( "cube with bent normals, 64 x 64 map, level 6 (patches)", Cube(), map64, 64, 1.5f, 6, false ); // tight eps: none degenerate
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
		Check( r.autoLevel == 5 && r.fineFaces == e.triCount && r.degenerateFaces == 0 && r.hint[0] != 0, "build report: level 7 is finer than the map on every face" );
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
