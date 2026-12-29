// Regression tests for state propagation from a TLAS to a custom BLAS.
//
// Float and double variants intentionally perform the same setup and checks:
// a ray with mask 2 skips instance 0, selects instance 1, and must reach the
// BLAS callback with the selected instance ID, mask, and tmax. Each variant
// checks both occlusion and intersection traversal; the latter also verifies
// that the BLAS hit record is returned to the caller.
//
// TestPrice: a TLAS is the tree over its instance boxes with c_inst (default 4) as the price of a box; c_int
// does not matter and keeps its value. SAHCost, Optimize, MergeLeafs and the conversions use the same price, and
// a build over boxes in the same object goes back to c_int. Serial and threaded.

#define TINYBVH_IMPLEMENTATION
#define TINYBVH_NO_SIMD
#include "tiny_bvh.h"
#include <cstdio>

using namespace tinybvh;

static bool floatStateValid = false, doubleStateValid = false;
static int floatCalls = 0, doubleCalls = 0;

static void FloatAABB( const unsigned, bvhvec3& bmin, bvhvec3& bmax, void* )
{
	bmin = bvhvec3( -1, -1, 4 );
	bmax = bvhvec3( 1, 1, 6 );
}

static void DoubleAABB( const uint64_t, bvhdbl3& bmin, bvhdbl3& bmax, void* )
{
	bmin = bvhdbl3( -1, -1, 4 );
	bmax = bvhdbl3( 1, 1, 6 );
}

static bool FloatOccludes( const Ray& ray, const unsigned, void* )
{
	floatCalls++;
	return floatStateValid = ray.instIdx == (1u << INST_IDX_SHFT) && ray.mask == 2 && ray.hit.t == 3.0f;
}

static bool DoubleOccludes( const RayEx& ray, const uint64_t, void* )
{
	doubleCalls++;
	return doubleStateValid = ray.instIdx == 1 && ray.mask == 2 && ray.hit.t == 3.0;
}

static bool FloatIntersects( Ray& ray, const unsigned, void* )
{
	floatCalls++;
	if (!(floatStateValid = ray.instIdx == (1u << INST_IDX_SHFT) && ray.mask == 2 && ray.hit.t == 3.0f)) return false;
	ray.hit.t = 2.0f;
	return true;
}

static bool DoubleIntersects( RayEx& ray, const uint64_t, void* )
{
	doubleCalls++;
	if (!(doubleStateValid = ray.instIdx == 1 && ray.mask == 2 && ray.hit.t == 3.0)) return false;
	ray.hit.t = 2.0;
	return true;
}

static bool TestFloat()
{
	BVH blas, tlas;
	blas.Build( &FloatAABB, 1 );
	blas.customIsOccluded = &FloatOccludes;
	blas.customIntersect = &FloatIntersects;
	BVHBase* blases[] = { &blas };
	BLASInstance instances[] = { BLASInstance( 0 ), BLASInstance( 0 ) };
	instances[0].mask = 1;
	instances[1].mask = 2;
	tlas.Build( instances, 2, blases, 1 );

	floatCalls = 0;
	floatStateValid = false;
	const Ray shadow( bvhvec3( 0, 0, 0 ), bvhvec3( 0, 0, 1 ), 3.0f, 2 );
	if (!tlas.IsOccluded( shadow ) || floatCalls != 1 || !floatStateValid) return false;
	floatCalls = 0;
	floatStateValid = false;
	Ray probe( bvhvec3( 0, 0, 0 ), bvhvec3( 0, 0, 1 ), 3.0f, 2 );
	tlas.Intersect( probe );
	return floatCalls == 1 && floatStateValid && probe.hit.t == 2.0f;
}

static bool TestDouble()
{
	BVH_Double blas, tlas;
	blas.Build( &DoubleAABB, 1 );
	blas.customIsOccluded = &DoubleOccludes;
	blas.customIntersect = &DoubleIntersects;
	BVH_Double* blases[] = { &blas };
	BLASInstanceEx instances[] = { BLASInstanceEx( 0 ), BLASInstanceEx( 0 ) };
	instances[0].mask = 1;
	instances[1].mask = 2;
	tlas.Build( instances, 2, blases, 1 );

	doubleCalls = 0;
	doubleStateValid = false;
	const RayEx shadow( bvhdbl3( 0, 0, 0 ), bvhdbl3( 0, 0, 1 ), 3.0, 2 );
	if (!tlas.IsOccluded( shadow ) || doubleCalls != 1 || !doubleStateValid) return false;
	doubleCalls = 0;
	doubleStateValid = false;
	RayEx probe( bvhdbl3( 0, 0, 0 ), bvhdbl3( 0, 0, 1 ), 3.0, 2 );
	tlas.Intersect( probe );
	return doubleCalls == 1 && doubleStateValid && probe.hit.t == 2.0;
}

template <class Tree> static bool SameTree( const Tree& a, const Tree& b )
{
	if (a.usedNodes != b.usedNodes) return false;
	for (uint32_t i = 0; i < (uint32_t)a.usedNodes; i++) if (i != 1)
		if (a.bvhNode[i].leftFirst != b.bvhNode[i].leftFirst || a.bvhNode[i].triCount != b.bvhNode[i].triCount) return false;
	return true;
}

#define EXPECT( c ) if (!(c)) { printf( "line %i: %s\n", __LINE__, #c ); return false; }

template <class Tree, class Instance, class Vec4> static bool TestPrice( const bool threads )
{
	const int N = 20000; // enough for a threaded build
	static Instance instances[N];
	static Vec4 boxes[N * 2];
	uint32_t seed = 12345;
	for (int i = 0; i < N; i++) // overlapping boxes: the price decides how many share a leaf
	{
		float p[3];
		for (int a = 0; a < 3; a++) seed = seed * 1664525 + 1013904223, p[a] = (float)(seed >> 8) / 16777216.0f * 30;
		for (int a = 0; a < 3; a++) instances[i].aabbMin[a] = p[a], instances[i].aabbMax[a] = p[a] + 2;
		for (int a = 0; a < 3; a++) boxes[i * 2][a] = p[a], boxes[i * 2 + 1][a] = p[a] + 2;
	}
	typename Tree::BVHBase** const none = 0; // the instance boxes are ready
	Tree tlas, four, one;
	tlas.settings.enableThreading = four.settings.enableThreading = one.settings.enableThreading = threads;
	four.c_int = 4, four.BuildAABB( boxes, N ), one.BuildAABB( boxes, N );
	EXPECT( !SameTree( four, one ) ); // the scene must tell the prices apart
	for (int frame = 0; frame < 3; frame++) // rebuilt every frame
	{
		tlas.Build( instances, N, none, 0 );
		EXPECT( SameTree( tlas, four ) && tlas.SAHCost() == four.SAHCost() );
	}
	tlas.BuildAABB( boxes, N );
	EXPECT( SameTree( tlas, one ) && tlas.SAHCost() == one.SAHCost() ); // no TLAS any more
	tlas.c_int = 7, tlas.c_inst = 1, tlas.Build( instances, N, none, 0 );
	EXPECT( SameTree( tlas, one ) && tlas.SAHCost() == one.SAHCost() && tlas.c_int == 7 );
	tlas.c_inst = 4, tlas.Build( instances, N, none, 0 );
	tlas.MergeLeafs(), four.MergeLeafs();
	EXPECT( SameTree( tlas, four ) );
	tlas.Build( instances, N, none, 0 ), four.BuildAABB( boxes, N );
	tlas.Optimize( 5 ), four.Optimize( 5 );
	EXPECT( SameTree( tlas, four ) && tlas.SAHCost() == four.SAHCost() );
	tlas.Build( instances, 1, none, 0 );
	EXPECT( tlas.bvhNode[0].isLeaf() && tlas.bvhNode[0].triCount == 1 && tlas.SAHCost() == 4 );
	if constexpr (sizeof( tlas.bvhNode[0].aabbMin ) == 12) // float: BVH_GPU passes c_inst on, a wide tree uses it
	{
		BVH_GPU gpu;
		gpu.settings.enableThreading = threads;
		gpu.Build( instances, N, none, 0 ), four.BuildAABB( boxes, N );
		EXPECT( SameTree( gpu.bvh, four ) && gpu.SAHCost() == four.SAHCost() );
		gpu.c_inst = 1, gpu.Build( instances, N, none, 0 );
		EXPECT( SameTree( gpu.bvh, one ) );
		tlas.Build( instances, N, none, 0 );
		MBVH<8> a, b;
		a.ConvertFrom( tlas ), b.c_int = 4, b.ConvertFrom( four );
		EXPECT( a.usedNodes == b.usedNodes && a.SAHCost() == b.SAHCost() );
	}
	return true;
}

int main()
{
	for (int threads = 0; threads < 2; threads++)
	{
		if (!TestPrice<BVH, BLASInstance, bvhvec4>( threads )) { printf( "FAIL: float TLAS, price of an instance.\n" ); return 1; }
		if (!TestPrice<BVH_Double, BLASInstanceEx, bvhdbl3>( threads )) { printf( "FAIL: double TLAS, price of an instance.\n" ); return 1; }
	}
	if (!TestFloat()) { printf( "FAIL: float TLAS state propagation.\n" ); return 1; }
	if (!TestDouble()) { printf( "FAIL: double TLAS state propagation.\n" ); return 1; }
	printf( "TLAS state tests passed.\n" );
	return 0;
}
