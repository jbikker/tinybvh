// Validation of IntersectBatch and IsOccludedBatch.
//
// For every CPU layout, a batch must give exactly what the serial Intersect / IsOccluded calls give, ray by ray
// and byte by byte (the rest of each ray untouched), for any count and thread cap. The batch must run on the
// BVHContext's parallel_for (and serially without one), and it must work from several threads at once and from
// inside a pool job.
//
// Usage: tiny_bvh_batch_test [scene] - default ./testdata/cryteksponza.bin.

#define _CRT_SECURE_NO_WARNINGS // fopen
#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#include <cstdio>
#include <cstring>
#include <memory>
#include <thread>
#include <vector>

using namespace tinybvh;

static int failures = 0;
static void Check( const bool ok, const char* layout, const char* what )
{
	if (!ok) failures++, printf( "FAILED: %s: %s\n", layout, what );
}

static uint32_t seed = 0x12345678;
static float Rand() { seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5; return (seed >> 8) * (1.0f / 16777216.0f); }

static bool LoadScene( const char* fileName, std::vector<bvhvec4>& v )
{
	FILE* f = fopen( fileName, "rb" );
	if (!f) return false;
	uint32_t n = 0;
	bool ok = fread( &n, 4, 1, f ) == 1 && n > 0;
	if (ok) v.resize( (size_t)n * 3 ), ok = fread( v.data(), 48, n, f ) == n;
	fclose( f );
	return ok;
}

// Rays from random points in a box, in random directions or towards the centre half of a target box; a quarter
// of them with a short extent. The user data and the time get a pattern, so the comparison sees any write outside
// the hit record.
template <class R, class V> std::vector<R> MakeRays( const V& bmin, const V& ext, const uint32_t n, const float shortExtent,
	const V* aimMin = nullptr, const V* aimExt = nullptr )
{
	std::vector<R> rays( n );
	for (uint32_t i = 0; i < n; i++)
	{
		const V O( bmin.x + Rand() * ext.x, bmin.y + Rand() * ext.y, bmin.z + Rand() * ext.z );
		V D( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f );
		if (aimMin) D = V( aimMin->x + (0.25f + 0.5f * Rand()) * aimExt->x, aimMin->y + (0.25f + 0.5f * Rand()) * aimExt->y,
			aimMin->z + (0.25f + 0.5f * Rand()) * aimExt->z ) - O;
		R& r = rays[i];
		r = R( O, D );
		if ((i & 3) == 3) r.hit.t = shortExtent * Rand();
		r.time = Rand();
		r.hit.auxData = (void*)(uintptr_t)(i * 2654435761u + 1);
		for (int k = 0; k < 13; k++) r.hit.userInt32[k] = i * 13 + k;
	}
	return rays;
}

// Counting hooks: run serially, record the task counts the batch asks for.
static uint32_t hookCalls = 0, hookTasks = 0;
static void CountingParallelFor( uint32_t n, void (*fn)(uint32_t, void*), void* payload, void* )
{
	hookCalls++, hookTasks = n;
	for (uint32_t i = 0; i < n; i++) fn( i, payload );
}

template <class B, class R> void CheckLayout( const char* name, const B& bvh, const std::vector<R>& rays )
{
	const uint32_t n = (uint32_t)rays.size();
	const size_t bytes = sizeof( R ) * n;
	// serial reference
	std::vector<R> ref( n );
	memcpy( (void*)ref.data(), (const void*)rays.data(), bytes );
	for (uint32_t i = 0; i < n; i++) bvh.Intersect( ref[i] );
	std::unique_ptr<bool[]> occRef( new bool[n] ), occ( new bool[n] );
	uint32_t hits = 0, occluded = 0;
	for (uint32_t i = 0; i < n; i++)
	{
		occRef[i] = bvh.IsOccluded( rays[i] );
		hits += ref[i].hit.t < rays[i].hit.t ? 1 : 0, occluded += occRef[i] ? 1 : 0;
	}
	Check( hits > n / 20 && hits < n, name, "too few or too many hits for a meaningful test" );
	// whole batches, with several thread caps
	std::vector<R> b( n );
	for (const uint32_t maxThreads : { 0u, 1u, 2u, 3u, 1000u })
	{
		memcpy( (void*)b.data(), (const void*)rays.data(), bytes );
		bvh.IntersectBatch( b.data(), n, maxThreads );
		Check( memcmp( (const void*)b.data(), (const void*)ref.data(), bytes ) == 0, name, "IntersectBatch differs from Intersect" );
		memset( occ.get(), 2, n );
		bvh.IsOccludedBatch( rays.data(), n, occ.get(), maxThreads );
		Check( memcmp( occ.get(), occRef.get(), n ) == 0, name, "IsOccludedBatch differs from IsOccluded" );
	}
	// counts around the chunk size and the serial threshold; the ray after the batch stays untouched
	for (const uint32_t count : { 0u, 1u, 63u, 64u, 65u, 255u, 256u, 257u, 4097u })
	{
		if (count + 1 > n) continue;
		memcpy( (void*)b.data(), (const void*)rays.data(), bytes );
		bvh.IntersectBatch( b.data(), count );
		Check( memcmp( (const void*)b.data(), (const void*)ref.data(), sizeof( R ) * count ) == 0, name, "IntersectBatch( count ) differs" );
		Check( memcmp( (const void*)&b[count], (const void*)&rays[count], sizeof( R ) ) == 0, name, "IntersectBatch wrote past count" );
		memset( occ.get(), 2, n );
		bvh.IsOccludedBatch( rays.data(), count, occ.get() );
		Check( memcmp( occ.get(), occRef.get(), count ) == 0, name, "IsOccludedBatch( count ) differs" );
		Check( ((const uint8_t*)occ.get())[count] == 2, name, "IsOccludedBatch wrote past count" );
	}
	printf( "%-18s %6u rays: %6u hits, %6u occluded, batches identical\n", name, n, hits, occluded );
}

// The batch on the BVHContext's hooks: tasks, thread cap, serial without a pool, concurrent calls, nested calls.
static void CheckThreading( BVH& bvh, const std::vector<Ray>& rays )
{
	const uint32_t n = (uint32_t)rays.size(), steps = n / 32; // a task per hardware thread, each at least 32 rays
	const size_t bytes = sizeof( Ray ) * n;
	std::vector<Ray> ref( n ), b( n );
	memcpy( (void*)ref.data(), (const void*)rays.data(), bytes );
	for (uint32_t i = 0; i < n; i++) bvh.Intersect( ref[i] );
	const BVHContext saved = bvh.context;
	// counting hook
	bvh.context.parallel_for = &CountingParallelFor;
#if defined ENABLE_THREADED_BUILDS && !defined TINYBVH_NO_BUILTIN_POOL
	const uint32_t hw = tinybvh_max( 1u, (uint32_t)std::thread::hardware_concurrency() );
#else
	const uint32_t hw = 64; // the library's guess without the built-in pool
#endif
#ifdef ENABLE_THREADED_BUILDS
	const bool threading = true;
#else
	const bool threading = false; // built without threading: batches stay on the calling thread, as builds do
#endif
	struct Case { uint32_t count, maxThreads, calls, tasks; };
	const Case cases[] = {
		{ n, 0, 1, tinybvh_min( hw, steps ) }, { n, 3, 1, tinybvh_min( 3u, hw ) }, { n, 1, 0, 0 },
		{ 255, 0, 0, 0 }, { 256, 0, 1, tinybvh_min( hw, 8u ) }, { 257, 2, 1, tinybvh_min( 2u, hw ) } };
	for (const Case& c : cases)
	{
		memcpy( (void*)b.data(), (const void*)rays.data(), bytes );
		hookCalls = hookTasks = 0;
		bvh.IntersectBatch( b.data(), c.count, c.maxThreads );
		const bool serial = !threading || c.tasks < 2;
		Check( hookCalls == (serial ? 0 : c.calls) && hookTasks == (serial ? 0 : c.tasks), "hooks", "unexpected parallel_for use" );
		Check( memcmp( (const void*)b.data(), (const void*)ref.data(), sizeof( Ray ) * c.count ) == 0, "hooks", "counting hook: results differ" );
	}
	// no pool at all: serial
	bvh.context.parallel_for = nullptr;
	memcpy( (void*)b.data(), (const void*)rays.data(), bytes );
	bvh.IntersectBatch( b.data(), n );
	Check( memcmp( (const void*)b.data(), (const void*)ref.data(), bytes ) == 0, "hooks", "null parallel_for: results differ" );
	bvh.context = saved;
	if (!bvh.context.parallel_for) { printf( "no built-in pool: concurrent and nested calls skipped\n" ); return; }
	// several threads at once, each on its own copy
	const uint32_t T = 3;
	std::vector<std::vector<Ray>> copies( T, std::vector<Ray>( n ) );
	for (auto& c : copies) memcpy( (void*)c.data(), (const void*)rays.data(), bytes );
	std::vector<std::thread> threads;
	for (uint32_t t = 0; t < T; t++) threads.emplace_back( [&, t]() { bvh.IntersectBatch( copies[t].data(), n ); } );
	for (auto& t : threads) t.join();
	for (auto& c : copies) Check( memcmp( (const void*)c.data(), (const void*)ref.data(), bytes ) == 0, "threads", "concurrent batches differ" );
	// from inside pool jobs: four jobs, each a batch over a quarter of the rays
	memcpy( (void*)b.data(), (const void*)rays.data(), bytes );
	const uint32_t quarter = n / 4;
	tinybvh_parallel_for( bvh.context, 4, [&]( uint32_t k )
	{
		const uint32_t first = k * quarter, count = k == 3 ? n - first : quarter;
		bvh.IntersectBatch( b.data() + first, count );
	} );
	Check( memcmp( (const void*)b.data(), (const void*)ref.data(), bytes ) == 0, "threads", "nested batches differ" );
	printf( "hooks, thread caps, concurrent and nested batches: checked\n" );
}

// The split itself, for steps of 1, 32 (the default) and 512: every index exactly once (Intersect twice gives the same ray, so the checks above would not see
// a repeat). On the context's pool with a slow stretch, so that tasks steal, and on hooks that run the tasks one by
// one, in order and in reverse.
static void ReverseParallelFor( uint32_t n, void (*fn)(uint32_t, void*), void* payload, void* )
{
	for (uint32_t i = n; i-- > 0;) fn( i, payload );
}
static void CheckCoverage( const BVHContext& pool )
{
	uint32_t calls = 0;
	for (int h = 0; h < 3; h++)
	{
		BVHContext ctx = pool;
		if (h == 1) ctx.parallel_for = &CountingParallelFor;
		if (h == 2) ctx.parallel_for = &ReverseParallelFor;
		for (const uint32_t count : { 256u, 257u, 1000u, 4097u, 100003u }) for (const uint32_t maxThreads : { 0u, 2u, 7u }) for (const uint32_t grain : { 1u, 32u, 512u })
		{
			std::unique_ptr<std::atomic<uint32_t>[]> seen( new std::atomic<uint32_t>[count] );
			for (uint32_t i = 0; i < count; i++) seen[i].store( 0 );
			const uint32_t slow = count / 3; // 64 indices of about 10 us each
			tinybvh_batch( ctx, count, maxThreads, [&]( const uint32_t first, const uint32_t last )
			{
				for (uint32_t i = first; i < last; i++)
				{
					if (i >= slow && i < slow + 64) { volatile uint32_t x = 0; for (uint32_t k = 0; k < 20000; k++) x = x + k; }
					seen[i].fetch_add( 1, std::memory_order_relaxed );
				}
			}, grain );
			uint32_t bad = 0;
			for (uint32_t i = 0; i < count; i++) bad += seen[i].load() != 1;
			Check( bad == 0, "coverage", "an index done more or less than once" );
			calls++;
		}
	}
	printf( "split coverage: %u batches checked\n", calls );
}

int main( int argc, char** argv )
{
	const char* fileName = argc > 1 ? argv[1] : "./testdata/cryteksponza.bin";
	std::vector<bvhvec4> scene;
	if (!LoadScene( fileName, scene )) { printf( "could not load %s\n", fileName ); return 1; }
	const uint32_t triCount = (uint32_t)scene.size() / 3;
	printf( "scene: %s, %u triangles\n", fileName, triCount );
	BVH bvh;
	bvh.Build( scene.data(), triCount );
	const bvhvec3 bmin = bvh.aabbMin, ext = bvh.aabbMax - bvh.aabbMin;
	const float diag = tinybvh_length( ext );
	const uint32_t N = 16384 + 7; // not a multiple of the chunk size
	const std::vector<Ray> rays = MakeRays<Ray>( bmin, ext, N, diag * 0.05f );
	CheckLayout( "BVH", bvh, rays );
	{
		BVH4_CPU bvh4;
		bvh4.Build( scene.data(), triCount );
		CheckLayout( "BVH4_CPU", bvh4, rays );
	}
	{
		BVH8_CPU bvh8;
		bvh8.Build( scene.data(), triCount );
		CheckLayout( "BVH8_CPU", bvh8, rays );
	}
	{
		BVH_DOBB dobb;
		dobb.Build( scene.data(), triCount );
		CheckLayout( "BVH_DOBB", dobb, rays );
	}
	{
		std::vector<bvhvec4> moved( scene );
		for (auto& v : moved) v.x += diag * 0.01f;
		BVH_Motion motion;
		motion.Build( scene.data(), moved.data(), triCount );
		CheckLayout( "BVH_Motion", motion, rays );
	}
	{
		BVH tlas;
		BVHBase* blases[] = { &bvh };
		BLASInstance instances[] = { BLASInstance( 0 ), BLASInstance( 0 ) };
		instances[1].transform[3] = ext.x * 0.3f;
		tlas.Build( instances, 2, blases, 1 );
		CheckLayout( "BVH (TLAS)", tlas, rays );
	}
#ifdef ENABLE_VOXEL_SUPPORT
	{
		VoxelSet voxels; // a ball in the unit cube
		const int dim = VoxelSet::objectDim, c = dim / 2;
		for (int z = 0; z < dim; z++) for (int y = 0; y < dim; y++) for (int x = 0; x < dim; x++)
			if ((x - c) * (x - c) + (y - c) * (y - c) + (z - c) * (z - c) < (dim * dim) / 9) voxels.Set( x, y, z, 1 + ((x ^ y ^ z) & 255) );
		voxels.UpdateTopGrid();
		const bvhvec3 cubeMin( 0.0f ), cubeExt( 1.0f );
		const std::vector<Ray> vrays = MakeRays<Ray>( bvhvec3( -0.5f ), bvhvec3( 2.0f ), N, 0.5f, &cubeMin, &cubeExt );
		CheckLayout( "VoxelSet", voxels, vrays );
	}
#endif
#ifdef ENABLE_HAIR_SUPPORT
	{
		std::vector<bvhvec4> curves; // short random curves in the unit cube
		for (int i = 0; i < 2000; i++)
		{
			const bvhvec3 p( Rand(), Rand(), Rand() ), d( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f );
			for (int k = 0; k < 4; k++)
				curves.push_back( bvhvec4( p + d * (0.1f * k) + bvhvec3( Rand(), Rand(), Rand() ) * 0.01f, 0.002f + 0.004f * Rand() ) );
		}
		BVH_Hair hair;
		hair.Build( curves.data(), (uint32_t)curves.size() / 4 );
		const std::vector<Ray> hrays = MakeRays<Ray>( bvhvec3( 0 ), bvhvec3( 1 ), N, 0.2f );
		CheckLayout( "BVH_Hair", hair, hrays );
	}
#endif
#ifdef DOUBLE_PRECISION_SUPPORT
	{
		std::vector<bvhdbl3> dv( scene.size() ), dm( scene.size() );
		for (size_t i = 0; i < scene.size(); i++)
			dv[i] = bvhdbl3( scene[i].x, scene[i].y, scene[i].z ), dm[i] = dv[i] + bvhdbl3( diag * 0.01, 0, 0 );
		const std::vector<RayEx> drays = MakeRays<RayEx>( bvhdbl3( bmin.x, bmin.y, bmin.z ), bvhdbl3( ext.x, ext.y, ext.z ), N, diag * 0.05f );
		BVH_Double dbvh;
		dbvh.Build( dv.data(), (uint64_t)triCount );
		CheckLayout( "BVH_Double", dbvh, drays );
		BVH4_Double dbvh4;
		dbvh4.Build( dv.data(), (uint64_t)triCount );
		CheckLayout( "BVH4_Double", dbvh4, drays );
		BVH_Motion_Double dmotion;
		dmotion.Build( dv.data(), dm.data(), (uint64_t)triCount );
		CheckLayout( "BVH_Motion_Double", dmotion, drays );
	}
#endif
	CheckThreading( bvh, rays );
	CheckCoverage( bvh.context );
	printf( failures ?"%i check(s) FAILED.\n" : "All checks passed.\n", failures );
	return failures ? 1 : 0;
}
