// The SBVH builder (BuildHQ, binnedBVH) on degenerate input, serial and threaded: zero-area triangles on a line (all
// SAH costs NaN), the same with one long segment so that the last bin holds no centroid (the keepSplitting one-sided
// fix), and identical triangles (ForceSplitHQ halves them). Every build must reference every primitive, keep leaves
// within hqLeafPrims under keepSplitting, and give the same tree serial and threaded; node counts are main's.

#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#include <cstdio>
#include <cstdint>
#include <vector>

using namespace tinybvh;

static int failures = 0;
static void Check( const bool ok, const char* what ) { printf( "%-62s %s\n", what, ok ? "ok" : "FAIL" ); if (!ok) failures++; }

// leaf contents in depth-first order, and the largest leaf
static std::vector<uint32_t> Leaves( const BVH& b, uint32_t& maxLeaf )
{
	std::vector<uint32_t> out, stack = { 0 };
	maxLeaf = 0;
	while (!stack.empty())
	{
		const BVH::BVHNode& n = b.bvhNode[stack.back()];
		stack.pop_back();
		if (!n.isLeaf()) { stack.push_back( n.leftFirst + 1 ), stack.push_back( n.leftFirst ); continue; }
		maxLeaf = n.triCount > maxLeaf ? n.triCount : maxLeaf;
		for (uint32_t i = 0; i < n.triCount; i++) out.push_back( b.primIdx[n.leftFirst + i] );
	}
	return out;
}

static void Test( const char* name, const std::vector<bvhvec4>& v, const bool keep, const uint32_t expectNodes )
{
	const uint32_t N = (uint32_t)(v.size() / 3);
	std::vector<uint32_t> leaves[2];
	uint32_t nodes[2] = {}, maxLeaf[2] = {};
	for (int t = 0; t < 2; t++)
	{
		BVH b;
		b.settings.binnedBVH = true, b.settings.enableThreading = t == 1, b.settings.keepSplitting = keep;
		if (keep) b.hqLeafPrims = 1;
		b.BuildHQ( v.data(), N );
		nodes[t] = b.usedNodes, leaves[t] = Leaves( b, maxLeaf[t] );
		std::vector<uint8_t> seen( N, 0 );
		bool inRange = true;
		for (uint32_t p : leaves[t]) if (p < N) seen[p] = 1; else inRange = false;
		bool all = inRange;
		for (uint8_t s : seen) all = all && s;
		char what[128];
		snprintf( what, sizeof( what ), "%s, %s%s: every primitive in a leaf", name, t ? "threaded" : "serial", keep ? ", keepSplitting" : "" );
		Check( all, what );
		if (keep)
		{
			snprintf( what, sizeof( what ), "%s, %s, keepSplitting: leaves of 1 (largest %u)", name, t ? "threaded" : "serial", maxLeaf[t] );
			Check( maxLeaf[t] == 1, what );
		}
		snprintf( what, sizeof( what ), "%s, %s%s: %u nodes (expected %u)", name, t ? "threaded" : "serial", keep ? ", keepSplitting" : "", nodes[t], expectNodes );
		Check( nodes[t] == expectNodes, what );
	}
	char what[128];
	snprintf( what, sizeof( what ), "%s%s: serial and threaded trees equal", name, keep ? ", keepSplitting" : "" );
	Check( nodes[0] == nodes[1] && leaves[0] == leaves[1], what );
}

// settings.usePresplitting must reach the SBVH builder: slanted slivers get split before the build.
static void TestPresplit()
{
	std::vector<bvhvec4> v;
	for (uint32_t i = 0; i < 2000; i++)
	{
		const float x = (float)(i % 40), y = (float)(i / 40);
		v.push_back( bvhvec4( x, y, 0, 0 ) );
		const float s = i % 10 ? 0.1f : 9.0f; // one in ten is large: the budget goes to those
		v.push_back( bvhvec4( x + s, y + s, s, 0 ) ), v.push_back( bvhvec4( x + s, y + s + 0.1f, s, 0 ) );
	}
	const uint32_t N = (uint32_t)(v.size() / 3);
	std::vector<uint32_t> leaves[2];
	uint32_t nodes[2] = {}, maxLeaf = 0;
	for (int p = 0; p < 2; p++)
	{
		BVH b;
		b.settings.binnedBVH = true, b.settings.usePresplitting = p == 1;
		b.BuildHQ( v.data(), N );
		nodes[p] = b.usedNodes, leaves[p] = Leaves( b, maxLeaf );
	}
	std::vector<uint8_t> seen( N, 0 );
	bool all = true;
	for (uint32_t prim : leaves[1]) if (prim < N) seen[prim] = 1; else all = false;
	for (uint8_t s : seen) all = all && s;
	Check( all, "presplit: every primitive in a leaf" );
	Check( nodes[0] != nodes[1] || leaves[0] != leaves[1], "presplit: the setting changes the tree" );
}

int main()
{
	TestPresplit();
	const uint32_t N = 60000; // above MT_BUILD_THRESHOLD, so the threaded build uses the pool
	std::vector<bvhvec4> line, longLast, same;
	for (uint32_t i = 0; i < N; i++)
	{
		const float x = (float)i;
		line.push_back( bvhvec4( x, 0, 0, 0 ) ), line.push_back( bvhvec4( x + 0.5f, 0, 0, 0 ) ), line.push_back( bvhvec4( x + 1, 0, 0, 0 ) );
		same.push_back( bvhvec4( 0, 0, 0, 0 ) ), same.push_back( bvhvec4( 1, 0, 0, 0 ) ), same.push_back( bvhvec4( 0, 1, 0, 0 ) );
	}
	longLast = line;
	longLast[0] = bvhvec4( 0, 0, 0, 0 ), longLast[1] = bvhvec4( 2.0f * N, 0, 0, 0 ), longLast[2] = bvhvec4( 4.0f * N, 0, 0, 0 );
	// all costs NaN: the sweep takes the last plane with items on both sides, down to single triangles
	Test( "collinear", line, false, 2 * N );
	Test( "collinear", line, true, 2 * N );
	// NaN costs and an empty last bin: one side empty; a leaf, or with keepSplitting the one-sided fix
	Test( "collinear with a long segment", longLast, false, 2 );
	Test( "collinear with a long segment", longLast, true, 2 * N );
	// identical triangles: no split beats a leaf; with keepSplitting ForceSplitHQ halves them
	Test( "identical", same, false, 2 );
	Test( "identical", same, true, 2 * N );
	printf( failures ? "%d tests FAILED\n" : "all tests passed\n", failures );
	return failures ? 1 : 0;
}
