// GPUTracer (tiny_bvh_ocl.h) against BVH::Intersect / IsOccluded on the CPU: the blocking batch calls (split over
// two slots, with a tail that is not a whole work group) and the asynchronous slots, for the automatic layout and
// every layout the device runs. GPU and CPU triangle tests are different float code, so a few grazing rays may
// differ; the limit (0.1% of the rays) is far above what the benchmark's hit checks see.
// Usage: tiny_bvh_ocl_test [scene [vendor]] - default ./testdata/cryteksponza.bin; skipped without an OpenCL device.

#define _CRT_SECURE_NO_WARNINGS // fopen
#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#define SKIP_MESSAGEBOXA
#define TINY_OCL_IMPLEMENTATION
#include "tiny_ocl.h"
#include "tiny_bvh_ocl.h"
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <vector>

using namespace tinybvh;

static int failures = 0;
static uint32_t seed = 0x2468ace;
static float Rand() { seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5; return (seed >> 8) * (1.0f / 16777216.0f); }
static void Check( const bool ok, const char* what ) { printf( "%-64s %s\n", what, ok ? "ok" : "FAIL" ); if (!ok) failures++; }

// rays from random points in the box, in random directions; tmax random up to the box size, or unlimited
static std::vector<Ray> Rays( const bvhvec3 lo, const bvhvec3 hi, const uint32_t count, const bool limited )
{
	std::vector<Ray> rays( count );
	const float extent = tinybvh_length( hi - lo );
	for (uint32_t i = 0; i < count; i++)
	{
		const bvhvec3 O = lo + (hi - lo) * bvhvec3( Rand(), Rand(), Rand() );
		const bvhvec3 D = tinybvh_normalize( bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) );
		rays[i] = Ray( O, D, limited ? Rand() * extent * 0.5f : BVH_FAR );
	}
	return rays;
}

// nearest hits: the same hit or miss, and the same distance up to rounding
static uint32_t NearestDiffs( const Ray* cpu, const Ray* gpu, const uint32_t count )
{
	uint32_t diffs = 0;
	for (uint32_t i = 0; i < count; i++)
	{
		const float a = cpu[i].hit.t, b = gpu[i].hit.t;
		if ((a < BVH_FAR) != (b < BVH_FAR) || fabsf( a - b ) > a * 1e-4f + 1e-5f) diffs++;
	}
	return diffs;
}

// The CPU reference for the filter hook and ray flags: every triangle in every leaf the ray's segment reaches, with
// the triangle test of BVH::Intersect, the culling of kernels/traverse_filter.cl and the hook of
// tests/tiny_bvh_ocl_filter.cl. One word per triangle in 'modes' (nullptr: no hook).
struct Reference
{
	const BVH* bvh = nullptr;
	const bvhvec4* verts = nullptr;
	const uint32_t* modes = nullptr;
	uint32_t flags = 0;
	// the triangle test; t, u, v of a hit closer than tmax that passes culling, or false
	bool Triangle( const Ray& ray, const uint32_t prim, const float tmax, float& t, float& u, float& v ) const
	{
		const bvhvec3 v0 = verts[prim * 3], e1 = bvhvec3( verts[prim * 3 + 1] ) - v0, e2 = bvhvec3( verts[prim * 3 + 2] ) - v0;
		const bvhvec3 h = tinybvh_cross( ray.D, e2 );
		const float a = tinybvh_dot( e1, h ); // -dot( D, N ): a front face has a > 0
		if (fabsf( a ) < 1e-12f) return false;
		if ((flags & RAY_FLAG_CULL_BACK) && a < 0) return false;
		if ((flags & RAY_FLAG_CULL_FRONT) && a > 0) return false;
		const float f = 1 / a;
		const bvhvec3 s = ray.O - v0;
		u = f * tinybvh_dot( s, h );
		const bvhvec3 q = tinybvh_cross( s, e1 );
		v = f * tinybvh_dot( ray.D, q );
		if (u < 0 || v < 0 || u + v > 1) return false;
		t = f * tinybvh_dot( e2, q );
		return t > 0 && t < tmax;
	}
	bool Accept( const uint32_t ray, const uint32_t prim, const float u, const float v ) const
	{
		if (!modes || (flags & RAY_FLAG_OPAQUE)) return true;
		if (modes[prim] == 1) return ((int)(u * 8) + (int)(v * 8)) % 2 == 0;
		if (modes[prim] == 2) return ray % 2 == 0;
		return true;
	}
	// nearest accepted hit (t, or tmax), or with anyHit whether there is one
	float Trace( const Ray& ray, const uint32_t index, const bool anyHit, uint32_t* hitPrim = nullptr ) const
	{
		float best = ray.hit.t;
		uint32_t stack[64], stackPtr = 0, node = 0;
		while (1)
		{
			const BVH::BVHNode& n = bvh->bvhNode[node];
			float tmin = 0, tfar = best;
			for (int k = 0; k < 3; k++)
			{
				const float r = 1 / ray.D[k], t1 = (n.aabbMin[k] - ray.O[k]) * r, t2 = (n.aabbMax[k] - ray.O[k]) * r;
				tmin = tinybvh_max( tmin, tinybvh_min( t1, t2 ) ), tfar = tinybvh_min( tfar, tinybvh_max( t1, t2 ) );
			}
			if (tmin <= tfar * 1.0001f + 1e-6f) // a little wider than the GPU's slab test: the reference visits more
			{
				if (n.isLeaf()) for (uint32_t i = 0; i < n.triCount; i++)
				{
					const uint32_t prim = bvh->primIdx[n.leftFirst + i];
					float t, u, v;
					if (!Triangle( ray, prim, best, t, u, v ) || !Accept( index, prim, u, v )) continue;
					best = t;
					if (hitPrim) *hitPrim = prim;
					if (anyHit) return best;
				}
				else { stack[stackPtr++] = n.leftFirst + 1; node = n.leftFirst; continue; }
			}
			if (stackPtr == 0) break;
			node = stack[--stackPtr];
		}
		return best;
	}
};

static const char* Name( const BVHType l )
{
	return l == LAYOUT_BVH_GPU ? "BVH_GPU" : l == LAYOUT_BVH4_GPU ? "BVH4_GPU" : l == LAYOUT_CWBVH ? "CWBVH" :
		l == LAYOUT_BVH4_AMD_HW ? "BVH4_AMD_HW" : l == LAYOUT_CWBVH8_AMD_HW ? "CWBVH8_AMD_HW" : l == LAYOUT_BVH6_INTEL_HW ? "BVH6_INTEL_HW" : "automatic";
}

int main( int argc, char** argv )
{
	setvbuf( stdout, 0, _IONBF, 0 ); // in order with tiny_ocl's messages on stderr
	if (!tinyocl::Kernel::InitCL( argc > 2 ? argv[2] : 0 ))
	{
		printf( "no OpenCL device - skipped\nall tests passed\n" );
		return 0;
	}
	const char* fileName = argc > 1 ? argv[1] : "./testdata/cryteksponza.bin";
	FILE* f = fopen( fileName, "rb" );
	uint32_t triCount = 0;
	std::vector<bvhvec4> scene;
	if (f && fread( &triCount, 4, 1, f ) == 1 && triCount > 0)
	{
		scene.resize( (size_t)triCount * 3 );
		if (fread( scene.data(), 48, triCount, f ) != triCount) scene.clear();
	}
	if (f) fclose( f );
	if (scene.empty())
	{
		printf( "could not read %s - FAILED\n", fileName );
		return 1;
	}
	BVH bvh;
	bvh.Build( scene.data(), triCount );
	const bvhvec3 lo = bvh.bvhNode[0].aabbMin, hi = bvh.bvhNode[0].aabbMax;
	const uint32_t N = 100003; // two full slots of 40000 and a tail of 20003 rays, which is not a whole work group
	const std::vector<Ray> nearestRays = Rays( lo, hi, N, false ), shadowRays = Rays( lo, hi, N, true );
	std::vector<Ray> cpu = nearestRays;
	std::vector<uint8_t> cpuOccluded( N );
	uint32_t cpuHits = 0, cpuBlocked = 0;
	for (uint32_t i = 0; i < N; i++)
	{
		bvh.Intersect( cpu[i] ), cpuHits += cpu[i].hit.t < BVH_FAR ? 1 : 0;
		cpuOccluded[i] = bvh.IsOccluded( shadowRays[i] ) ? 1 : 0, cpuBlocked += cpuOccluded[i];
	}
	printf( "%s: %u triangles; CPU: %u of %u rays hit, %u of %u shadow rays blocked\n", fileName, triCount, cpuHits, N, cpuBlocked, N );
	// the automatic pick, every layout, and Settings::intelHW (Intel ray tracing hardware where the device has it;
	// elsewhere the automatic pick)
	struct LayoutCase { BVHType layout; bool intelHW; };
	const LayoutCase layoutCases[] = { { LAYOUT_UNDEFINED, false }, { LAYOUT_BVH_GPU, false }, { LAYOUT_BVH4_GPU, false }, { LAYOUT_CWBVH, false },
		{ LAYOUT_BVH4_AMD_HW, false }, { LAYOUT_CWBVH8_AMD_HW, false }, { LAYOUT_UNDEFINED, true } };
	BVHType automatic[2] = { LAYOUT_UNDEFINED, LAYOUT_UNDEFINED };
	char label[256];
	for (const LayoutCase& lc : layoutCases)
	{
		const BVHType layout = lc.layout;
		GPUTracer tracer;
		GPUTracer::Settings settings;
		settings.layout = layout, settings.capacity = 40000, settings.intelHW = lc.intelHW;
		if (!tracer.Init( bvh, settings ))
		{
			const bool hardware = layout == LAYOUT_BVH4_AMD_HW || layout == LAYOUT_CWBVH8_AMD_HW;
			snprintf( label, sizeof( label ), "%s: Init", Name( layout ) );
			if (hardware) printf( "%-64s not on this device\n", label ); else Check( false, label );
			continue;
		}
		const char* used = lc.intelHW ? "intelHW" : layout == LAYOUT_UNDEFINED ? "automatic" : Name( layout );
		printf( "%s: nearest on %s, any hit on %s\n", used, Name( tracer.Layout( false ) ), Name( tracer.Layout( true ) ) );
		const bool onIntelHW = tracer.Layout( false ) == LAYOUT_BVH6_INTEL_HW;
		if (!lc.intelHW && layout == LAYOUT_UNDEFINED) automatic[0] = tracer.Layout( false ), automatic[1] = tracer.Layout( true );
		if (lc.intelHW && !onIntelHW) Check( tracer.Layout( false ) == automatic[0] && tracer.Layout( true ) == automatic[1], "intelHW: not on this device, the automatic layouts" );
		// blocking calls
		std::vector<Ray> gpu = nearestRays;
		tracer.IntersectBatch( gpu.data(), N );
		uint32_t diffs = NearestDiffs( cpu.data(), gpu.data(), N );
		snprintf( label, sizeof( label ), "%s: IntersectBatch, %u of %u rays differ", used, diffs, N );
		Check( diffs <= N / 1000, label );
		if (onIntelHW)
		{
			// the hardware's primitive and barycentrics, where it hits at the CPU's distance: the CPU triangle test on
			// the reported primitive gives that distance and those u, v. A coplanar duplicate may be reported instead of
			// the CPU's primitive (a tie, counted apart).
			const Reference tri = { &bvh, scene.data(), nullptr, 0 };
			uint32_t primDiffs = 0, uvDiffs = 0, ties = 0;
			for (uint32_t i = 0; i < N; i++)
			{
				const Ray& a = cpu[i], & b = gpu[i];
				if (a.hit.t >= BVH_FAR || fabsf( a.hit.t - b.hit.t ) > a.hit.t * 1e-4f + 1e-5f) continue;
				float t = 0, u = 0, v = 0;
				const bool hit = b.hit.prim < triCount && tri.Triangle( nearestRays[i], b.hit.prim, BVH_FAR, t, u, v );
				if (!hit || fabsf( t - b.hit.t ) > b.hit.t * 1e-4f + 1e-5f) { primDiffs++; continue; }
				ties += a.hit.prim != b.hit.prim ? 1 : 0;
				if (fabsf( u - b.hit.u ) > 1e-3f || fabsf( v - b.hit.v ) > 1e-3f) uvDiffs++;
			}
			snprintf( label, sizeof( label ), "%s: primitive %u and u, v %u of %u rays differ (ties %u)", used, primDiffs, uvDiffs, N, ties );
			Check( primDiffs <= N / 1000 && uvDiffs <= N / 1000, label );
		}
		std::vector<uint8_t> occluded( N, 2 );
		tracer.IsOccludedBatch( shadowRays.data(), N, (bool*)occluded.data() );
		diffs = 0;
		for (uint32_t i = 0; i < N; i++) diffs += occluded[i] != cpuOccluded[i] ? 1 : 0;
		snprintf( label, sizeof( label ), "%s: IsOccludedBatch, %u of %u rays differ", used, diffs, N );
		Check( diffs <= N / 1000, label );
		// asynchronous: nearest in slot 0 and any hit in slot 1, both in flight at once
		const uint32_t n = 40000;
		GPURay* r0 = tracer.Rays( 0 ), * r1 = tracer.Rays( 1 );
		for (uint32_t i = 0; i < n; i++)
		{
			const Ray& a = nearestRays[i], & b = shadowRays[i];
			r0[i] = { a.O, a.hit.t, a.D, a.mask }, r1[i] = { b.O, b.hit.t, b.D, b.mask };
		}
		tracer.Submit( 0, n ), tracer.Submit( 1, n, true );
		tracer.Wait( 1 ), tracer.Wait( 0 );
		const GPUHit* h = tracer.Hits( 0 );
		const bool* o = tracer.Occluded( 1 );
		uint32_t hitDiffs = 0, occDiffs = 0;
		for (uint32_t i = 0; i < n; i++)
		{
			const float a = cpu[i].hit.t, b = h[i].t;
			if ((a < BVH_FAR) != (b < BVH_FAR) || fabsf( a - b ) > a * 1e-4f + 1e-5f) hitDiffs++;
			occDiffs += (o[i] ? 1 : 0) != cpuOccluded[i] ? 1 : 0;
		}
		snprintf( label, sizeof( label ), "%s: slots in flight together, %u and %u of %u differ", used, hitDiffs, occDiffs, n );
		Check( hitDiffs <= n / 1000 && occDiffs <= n / 1000 && tracer.Ready( 0 ) && tracer.Ready( 1 ), label );
	}
	// filter hook and ray flags (kernels/traverse_filter.cl): BVH_GPU and CWBVH against the CPU reference
	std::vector<uint32_t> modes( triCount );
	for (uint32_t i = 0; i < triCount; i++) modes[i] = i % 3; // opaque, checkerboard, even rays only
	tinyocl::Buffer modeBuffer( triCount * 4, modes.data(), tinyocl::Buffer::READONLY | tinyocl::Buffer::DEVICEONLY );
	struct Case { const char* name; bool hook; uint32_t flags; };
	const Case cases[] = {
		{ "hook", true, 0 }, { "cull back", false, RAY_FLAG_CULL_BACK }, { "cull front", false, RAY_FLAG_CULL_FRONT },
		{ "hook + cull back", true, RAY_FLAG_CULL_BACK }, { "hook + opaque", true, RAY_FLAG_OPAQUE },
		{ "first hit", false, RAY_FLAG_FIRST_HIT }, { "hook + first hit", true, RAY_FLAG_FIRST_HIT }
	};
	const uint32_t M = 20011, capacity = 8191; // blocking: 2 full slots and a tail. Odd, so that a wrong ray index offset flips the parity the hook tests
	const BVHType filterLayouts[] = { LAYOUT_UNDEFINED, LAYOUT_BVH_GPU, LAYOUT_CWBVH };
	for (const Case& c : cases) for (const BVHType layout : filterLayouts)
	{
		if (layout == LAYOUT_UNDEFINED && c.flags != 0) continue; // the automatic pick: once, with the hook
		Reference ref;
		ref.bvh = &bvh, ref.verts = scene.data(), ref.modes = c.hook ? modes.data() : nullptr, ref.flags = c.flags;
		GPUTracer tracer;
		GPUTracer::Settings settings;
		settings.layout = layout, settings.capacity = capacity;
		settings.filterSource = c.hook ? "tests/tiny_bvh_ocl_filter.cl" : nullptr;
		settings.filterData = c.hook ? &modeBuffer : nullptr;
		settings.nearestFlags = settings.anyHitFlags = c.flags;
		const char* used = layout == LAYOUT_UNDEFINED ? "automatic" : Name( layout );
		if (!tracer.Init( bvh, settings ))
		{
			snprintf( label, sizeof( label ), "%s, %s: Init", used, c.name );
			Check( false, label );
			continue;
		}
		const bool firstHit = (c.flags & RAY_FLAG_FIRST_HIT) != 0;
		// blocking nearest: the reference's t; with RAY_FLAG_FIRST_HIT any accepted hit, on its own triangle
		std::vector<Ray> gpu( nearestRays.begin(), nearestRays.begin() + M );
		tracer.IntersectBatch( gpu.data(), M );
		uint32_t diffs = 0, refHits = 0, farther = 0;
		for (uint32_t i = 0; i < M; i++)
		{
			const float a = ref.Trace( nearestRays[i], i, false ), b = gpu[i].hit.t;
			refHits += a < BVH_FAR ? 1 : 0;
			if ((a < BVH_FAR) != (b < BVH_FAR)) { diffs++; continue; }
			if (!firstHit) { if (fabsf( a - b ) > a * 1e-4f + 1e-5f) diffs++; continue; }
			if (b >= BVH_FAR) continue;
			float t, u, v; // the hit must be its triangle's own, accepted, and not nearer than the nearest
			const uint32_t prim = gpu[i].hit.prim;
			const bool own = prim < triCount && ref.Triangle( nearestRays[i], prim, BVH_FAR, t, u, v ) &&
				fabsf( t - b ) <= b * 1e-4f + 1e-5f && ref.Accept( i, prim, u, v );
			if (!own || b < a * (1 - 1e-4f) - 1e-5f) diffs++;
			farther += b > a * (1 + 1e-4f) + 1e-5f ? 1 : 0;
		}
		if (firstHit) snprintf( label, sizeof( label ), "%s, %s: IntersectBatch, %u of %u rays wrong, %u not the nearest", used, c.name, diffs, M, farther );
		else snprintf( label, sizeof( label ), "%s, %s: IntersectBatch, %u of %u rays differ (%u hit)", used, c.name, diffs, M, refHits );
		Check( diffs <= M / 1000 && (!firstHit || farther > 0), label );
		// blocking any hit
		std::vector<uint8_t> occluded( M, 2 );
		tracer.IsOccludedBatch( shadowRays.data(), M, (bool*)occluded.data() );
		diffs = 0;
		for (uint32_t i = 0; i < M; i++) diffs += (ref.Trace( shadowRays[i], i, true ) < shadowRays[i].hit.t) != (occluded[i] == 1) ? 1 : 0;
		snprintf( label, sizeof( label ), "%s, %s: IsOccludedBatch, %u of %u rays differ", used, c.name, diffs, M );
		Check( diffs <= M / 1000, label );
		// asynchronous: the hook sees slot * capacity + the index in the slot
		if (firstHit) continue;
		GPURay* r0 = tracer.Rays( 0 ), * r1 = tracer.Rays( 1 );
		for (uint32_t i = 0; i < capacity; i++)
		{
			const Ray& a = nearestRays[i], & b = shadowRays[i];
			r0[i] = { a.O, a.hit.t, a.D, a.mask }, r1[i] = { b.O, b.hit.t, b.D, b.mask };
		}
		tracer.Submit( 0, capacity ), tracer.Submit( 1, capacity, true );
		tracer.Wait( 1 ), tracer.Wait( 0 );
		const GPUHit* h = tracer.Hits( 0 );
		const bool* o = tracer.Occluded( 1 );
		uint32_t hitDiffs = 0, occDiffs = 0;
		for (uint32_t i = 0; i < capacity; i++)
		{
			const float a = ref.Trace( nearestRays[i], i, false ), b = h[i].t;
			if ((a < BVH_FAR) != (b < BVH_FAR) || fabsf( a - b ) > a * 1e-4f + 1e-5f) hitDiffs++;
			occDiffs += (ref.Trace( shadowRays[i], capacity + i, true ) < shadowRays[i].hit.t) != o[i] ? 1 : 0;
		}
		snprintf( label, sizeof( label ), "%s, %s: slots, %u and %u of %u differ", used, c.name, hitDiffs, occDiffs, capacity );
		Check( hitDiffs <= capacity / 1000 && occDiffs <= capacity / 1000, label );
	}
	// layouts without the hook and flags refuse them
	{
		GPUTracer tracer;
		GPUTracer::Settings settings;
		settings.layout = LAYOUT_BVH4_GPU, settings.nearestFlags = RAY_FLAG_CULL_BACK;
		Check( !tracer.Init( bvh, settings ), "BVH4_GPU with ray flags: Init refuses" );
		settings.layout = LAYOUT_UNDEFINED, settings.nearestFlags = 0, settings.filterSource = "tests/no_such_filter.cl";
		Check( !tracer.Init( bvh, settings ), "missing filter source: Init refuses" );
	}
	if (failures) printf( "%i tests FAILED\n", failures ); else printf( "all tests passed\n" );
	return failures ? 1 : 0;
}
