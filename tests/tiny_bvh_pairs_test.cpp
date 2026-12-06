// Validation of BVH::OverlapPairs and BVH::RefitAABB (box BVHs).
//
// Every result is compared, as a sorted set, with brute force over all box pairs. Touching counts.
// Within one tree each pair comes out once as (smaller, larger); between two trees as (this, other).
// Covered: both box builders (simdBounds on and off), serial and pooled queries, capacity smaller
// than the result, refit after small and large moves, two trees, exact touching, one box, identical
// boxes, a build with an AABB callback, and the double precision BVH.

#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace tinybvh;

static uint32_t seed = 0x12345678;
static float Rand() { seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5; return (seed >> 8) * (1.0f / 16777216.0f); }
static int failures = 0;
static void Check( const bool ok, const char* what ) { printf( "%-64s %s\n", what, ok ? "ok" : "FAILED" ); if (!ok) failures++; }

// boxes as BuildAABB takes them: bmin, bmax per box
static void RandomBoxes( std::vector<bvhvec4>& b, const uint32_t n, const float domain, const float minEdge, const float maxEdge )
{
	b.resize( (size_t)n * 2 );
	for (uint32_t i = 0; i < n; i++)
	{
		const bvhvec3 c( Rand() * domain, Rand() * domain, Rand() * domain );
		const bvhvec3 e( minEdge + Rand() * (maxEdge - minEdge), minEdge + Rand() * (maxEdge - minEdge), minEdge + Rand() * (maxEdge - minEdge) );
		b[i * 2] = bvhvec4( c - 0.5f * e, 0 ), b[i * 2 + 1] = bvhvec4( c + 0.5f * e, 0 );
	}
}

static bool Touch( const bvhvec4* a, const bvhvec4* b )
{
	return a[0].x <= b[1].x && b[0].x <= a[1].x && a[0].y <= b[1].y && b[0].y <= a[1].y && a[0].z <= b[1].z && b[0].z <= a[1].z;
}

static std::vector<uint64_t> Brute( const std::vector<bvhvec4>& a, const std::vector<bvhvec4>* b )
{
	std::vector<uint64_t> keys;
	const uint32_t na = (uint32_t)(a.size() / 2), nb = b ? (uint32_t)(b->size() / 2) : na;
	for (uint32_t i = 0; i < na; i++)
		for (uint32_t j = b ? 0 : i + 1; j < nb; j++)
			if (Touch( &a[i * 2], b ? &(*b)[j * 2] : &a[j * 2] )) keys.push_back( ((uint64_t)i << 32) | j );
	std::sort( keys.begin(), keys.end() );
	return keys;
}

// the pairs a query wrote, as sorted keys; within one tree a < b must hold for every pair
static std::vector<uint64_t> Keys( const std::vector<uint32_t>& pairs, const uint64_t count, const bool self, bool& ordered )
{
	std::vector<uint64_t> keys( count );
	ordered = true;
	for (uint64_t k = 0; k < count; k++)
	{
		if (self && pairs[k * 2] >= pairs[k * 2 + 1]) ordered = false;
		keys[k] = ((uint64_t)pairs[k * 2] << 32) | pairs[k * 2 + 1];
	}
	std::sort( keys.begin(), keys.end() );
	return keys;
}

static bool SelfPairsMatch( const BVH& bvh, const std::vector<uint64_t>& ref )
{
	const uint64_t total = bvh.OverlapPairs( 0, 0 );
	std::vector<uint32_t> pairs( (size_t)total * 2 + 2 );
	const uint64_t n = bvh.OverlapPairs( pairs.data(), total );
	bool ordered;
	return total == ref.size() && n == total && Keys( pairs, n, true, ordered ) == ref && ordered;
}

static void BuildBoxes( BVH& bvh, const std::vector<bvhvec4>& boxes, const bool simd, const bool threads )
{
	bvh.settings.simdBounds = simd, bvh.settings.enableThreading = threads;
	bvh.BuildAABB( boxes.data(), (uint32_t)(boxes.size() / 2) );
}

static std::vector<bvhvec4>* callbackBoxes = 0;
static void BoxCallback( const unsigned i, bvhvec3& bmin, bvhvec3& bmax, void* )
{
	bmin = bvhvec3( (*callbackBoxes)[i * 2] ), bmax = bvhvec3( (*callbackBoxes)[i * 2 + 1] );
}

int main()
{
	char line[128];
	// 1. both builders, serial and pooled; 3000 boxes are serial in the query, 20000 use the pool
	for (const uint32_t n : { 3000u, 20000u })
	{
		std::vector<bvhvec4> boxes;
		RandomBoxes( boxes, n, 2.0f * cbrtf( (float)n ), 0.2f, 2.0f );
		const std::vector<uint64_t> ref = Brute( boxes, 0 );
		printf( "%u boxes: %zu touching pairs (brute force)\n", n, ref.size() );
		for (int simd = 0; simd < 2; simd++) for (int threads = 0; threads < 2; threads++)
		{
			BVH bvh;
			BuildBoxes( bvh, boxes, simd == 1, threads == 1 );
			snprintf( line, sizeof( line ), "%u boxes, %s builder, %s: pairs as brute force", n, simd ? "SIMD" : "reference", threads ? "pool" : "serial" );
			Check( SelfPairsMatch( bvh, ref ), line );
		}
		// capacity smaller than the result: the total stays, the written pairs are distinct and real
		BVH bvh;
		BuildBoxes( bvh, boxes, true, true );
		const uint64_t cap = ref.size() / 3;
		std::vector<uint32_t> pairs( (size_t)cap * 2 + 2, ~0u );
		const uint64_t total = bvh.OverlapPairs( pairs.data(), cap );
		bool ordered;
		std::vector<uint64_t> got = Keys( pairs, cap, true, ordered );
		bool subset = std::adjacent_find( got.begin(), got.end() ) == got.end();
		for (const uint64_t k : got) subset &= std::binary_search( ref.begin(), ref.end(), k );
		snprintf( line, sizeof( line ), "%u boxes, capacity %llu: total %llu, written pairs real and distinct", n, (unsigned long long)cap, (unsigned long long)ref.size() );
		Check( total == ref.size() && subset && ordered && pairs[cap * 2] == ~0u, line );
		// refit after small moves, then after large ones (the tree gets worse; the result must stay exact)
		for (const float move : { 0.05f, 10.0f })
		{
			for (uint32_t i = 0; i < n; i++)
			{
				const bvhvec4 d( (Rand() - 0.5f) * move, (Rand() - 0.5f) * move, (Rand() - 0.5f) * move, 0 );
				boxes[i * 2] = boxes[i * 2] + d, boxes[i * 2 + 1] = boxes[i * 2 + 1] + d;
			}
			bvh.RefitAABB( boxes.data() );
			snprintf( line, sizeof( line ), "%u boxes, refit after moves of up to %.2f: pairs as brute force", n, move );
			Check( SelfPairsMatch( bvh, Brute( boxes, 0 ) ), line );
		}
		bvh.settings.enableThreading = false;
		bvh.RefitAABB( boxes.data() );
		snprintf( line, sizeof( line ), "%u boxes, serial refit: pairs as brute force", n );
		Check( SelfPairsMatch( bvh, Brute( boxes, 0 ) ), line );
	}
	// 2. two trees
	for (int threads = 0; threads < 2; threads++)
	{
		std::vector<bvhvec4> a, b;
		RandomBoxes( a, threads ? 9000 : 1500, 30, 0.2f, 2.0f ), RandomBoxes( b, threads ? 7000 : 1200, 30, 0.2f, 2.0f );
		const std::vector<uint64_t> ref = Brute( a, &b );
		BVH ta, tb;
		BuildBoxes( ta, a, true, threads == 1 ), BuildBoxes( tb, b, false, threads == 1 );
		const uint64_t total = ta.OverlapPairs( tb, 0, 0 );
		std::vector<uint32_t> pairs( (size_t)total * 2 + 2 );
		const uint64_t n = ta.OverlapPairs( tb, pairs.data(), total );
		bool ordered;
		snprintf( line, sizeof( line ), "two trees (%zu and %zu boxes, %s): %zu pairs as brute force", a.size() / 2, b.size() / 2, threads ? "pool" : "serial", ref.size() );
		Check( n == ref.size() && Keys( pairs, n, false, ordered ) == ref, line );
	}
	// 3. exact touching, and a gap of one float step
	{
		std::vector<bvhvec4> boxes = { bvhvec4( 0, 0, 0, 0 ), bvhvec4( 1, 1, 1, 0 ), bvhvec4( 1, 0, 0, 0 ), bvhvec4( 2, 1, 1, 0 ),
			bvhvec4( nextafterf( 2, 3 ), 0, 0, 0 ), bvhvec4( 3, 1, 1, 0 ) };
		BVH bvh;
		BuildBoxes( bvh, boxes, true, false );
		std::vector<uint32_t> pairs( 8 );
		const uint64_t n = bvh.OverlapPairs( pairs.data(), 4 );
		Check( n == 1 && pairs[0] == 0 && pairs[1] == 1, "touching faces count, a one-ulp gap does not" );
	}
	// 4. one box; identical boxes
	{
		std::vector<bvhvec4> one = { bvhvec4( 0, 0, 0, 0 ), bvhvec4( 1, 1, 1, 0 ) };
		BVH bvh;
		BuildBoxes( bvh, one, true, false );
		Check( bvh.OverlapPairs( 0, 0 ) == 0, "one box: no pairs" );
		std::vector<bvhvec4> same;
		for (int i = 0; i < 300; i++) same.push_back( bvhvec4( 0, 0, 0, 0 ) ), same.push_back( bvhvec4( 1, 1, 1, 0 ) );
		for (int simd = 0; simd < 2; simd++)
		{
			BVH s;
			BuildBoxes( s, same, simd == 1, false );
			snprintf( line, sizeof( line ), "300 identical boxes, %s builder: 44850 pairs", simd ? "SIMD" : "reference" );
			Check( SelfPairsMatch( s, Brute( same, 0 ) ) && s.OverlapPairs( 0, 0 ) == 44850, line );
		}
	}
	// 5. a build with an AABB callback
	{
		std::vector<bvhvec4> boxes;
		RandomBoxes( boxes, 2000, 25, 0.2f, 2.0f );
		callbackBoxes = &boxes;
		BVH bvh;
		bvh.Build( BoxCallback, 2000 );
		Check( SelfPairsMatch( bvh, Brute( boxes, 0 ) ), "Build with an AABB callback: pairs as brute force" );
	}
#ifdef DOUBLE_PRECISION_SUPPORT
	// 6. double precision
	{
		std::vector<bvhvec4> boxes;
		RandomBoxes( boxes, 2000, 25, 0.2f, 2.0f );
		std::vector<bvhdbl3> dboxes( boxes.size() );
		for (size_t i = 0; i < boxes.size(); i++) dboxes[i] = bvhdbl3( boxes[i].x, boxes[i].y, boxes[i].z );
		BVH_Double bvh;
		bvh.BuildAABB( dboxes.data(), 2000 );
		const uint64_t total = bvh.OverlapPairs( 0, 0 );
		std::vector<uint64_t> pairs( (size_t)total * 2 );
		bvh.OverlapPairs( pairs.data(), total );
		std::vector<uint64_t> keys;
		for (uint64_t k = 0; k < total; k++) keys.push_back( (pairs[k * 2] << 32) | pairs[k * 2 + 1] );
		std::sort( keys.begin(), keys.end() );
		Check( keys == Brute( boxes, 0 ), "double precision BVH: pairs as brute force" );
	}
#endif
	printf( failures ? "%i check(s) FAILED.\n" : "All checks passed.\n", failures );
	return failures ? 1 : 0;
}
