#include "headers.h"
#include "cwbvh4_scratch.h"
#include <algorithm>
#include <memory>

#if defined _WIN32 && defined _MSC_VER

#define WIN32_LEAN_AND_MEAN
#include "windows.h"

#endif

#ifdef ENABLE_OPENCL
extern tinyocl::Kernel* kernel_nearest;
extern tinyocl::Kernel* kernel_any;
extern tinyocl::Kernel* gpu4way_kernel;
extern tinyocl::Kernel* gpu4way_kernel_any;
extern tinyocl::Kernel* amd4way_kernel;
extern tinyocl::Kernel* amd4way_kernel_any;
extern tinyocl::Kernel* amd8way_kernel;
extern tinyocl::Kernel* amd8way_kernel_any;
extern tinyocl::Kernel* cwbvh_kernel;
extern tinyocl::Kernel* cwbvh_kernel_any;
static tinyocl::Kernel* kernel_nearest_rotated = 0; // GPU_BVH, GPU_BVH4, CWBVH with ROTATE; created on first use
static tinyocl::Kernel* kernel_any_rotated = 0;
static tinyocl::Kernel* gpu4way_kernel_rotated = 0;
static tinyocl::Kernel* gpu4way_kernel_any_rotated = 0;
static tinyocl::Kernel* cwbvh_kernel_rotated = 0;
static tinyocl::Kernel* cwbvh_kernel_any_rotated = 0;
// ROTATE: the kernel takes the rays into the tree's frame with the top three rows of its orientation
static tinyocl::Kernel* RotatedKernel( tinyocl::Kernel*& k, const char* entry, const bvhmat4& m, bvhvec4* rows )
{
	if (!k) k = new tinyocl::Kernel( "kernels/traverse.cl", entry );
	for (int r = 0; r < 3; r++) rows[r] = bvhvec4( m[r * 4], m[r * 4 + 1], m[r * 4 + 2], 0 );
	return k;
}
cl_ulong startTime, endTime;
tinyocl::Buffer* gpuRayData = 0; // 32 bytes per ray: O.xyz, tmax; D.xyz, 0 (the _packed kernels' input)
tinyocl::Buffer* gpuHitData = 0; // 16 bytes per ray: t, u, v, prim; or an occlusion word for the _any kernels
#endif

void InitDXR();

extern FILE* csv;

namespace tinybvh
{

extern RTCScene embreeScene;

void Experiment::Init( BVHLayout layout, BuildFlags buildFlags, Scene prims, RaySet rays, ExperimentFlags expFlags, const char* view, const char* rayFile )
{
	if (layout == VULKAN_RT) expFlags = expFlags | USE_GPU; // always on the GPU
	if (rays == RaySet::UNSPECIFIED)
	{
		// Accstruc build experiment.
		primSet = prims;
		flags = expFlags;
		if (!cachedPrimSet[primSet]) cachedPrimSet[primSet] = new PrimitiveSet( primSet );
		bvh = new AccStruc( layout, buildFlags ); // actual construction is postponed until ::Run.
		// Create description.
		title = new char[1024];
		snprintf( title, 1024, "BVH BUILD%s - %s - %s (%ik tris)",
			(flags & MULTICORE) ? " (MT)" : ((flags & USE_GPU) ? " (GPU)" : ""),
			bvh->GetDescription(),
			cachedPrimSet[primSet]->GetDescription(),
			cachedPrimSet[primSet]->primCount / 1000 );
	}
	else
	{
		// Accstruc traversal experiment.
		primSet = prims;
		raySet = rays;
		flags = expFlags;
		if (!cachedPrimSet[primSet]) cachedPrimSet[primSet] = new PrimitiveSet( primSet );
		if (!cachedRaySet[primSet][raySet]) cachedRaySet[primSet][raySet] = new RayDistribution( (RaySet)raySet, cachedPrimSet[primSet] );
		bvh = new AccStruc( layout, buildFlags ); // actual construction is postponed until ::Run.
		// Create description.
		title = new char[1024];
		char features[128] = "";
		if (flags & MULTICORE) if (flags & PACKETS) strncpy( features, " (MT/packets)", 100 ); else strncpy( features, " (MT)", 100 );
		else if (flags & USE_GPU) strncpy( features, " (GPU)", 100 );
		else if (flags & PACKETS) strncpy( features, " (packets)", 100 );
		snprintf( title, 1024, "BVH TRACE%s - %s - %s (%ik tris) - %s",
			features, bvh->GetDescription(),
			cachedPrimSet[primSet]->GetDescription(),
			cachedPrimSet[primSet]->primCount / 1000,
			cachedRaySet[primSet][raySet]->GetDescription() );
		// Save a thumbnail of the scene / rayset if requested. 
		// Must be .tga, only supported for single-threaded builds.
		if (view)
		{
			tgaFile = new char[512];
			strncpy( tgaFile, view, 500 );
		}
		// Save the set of rays if requested.
		if (rayFile)
		{
			cachedRaySet[primSet][raySet]->WriteToFile( rayFile );
		}
	}
}

Experiment::Experiment( BVHLayout layout, BuildFlags buildFlags, Scene prims, RaySet rays, ExperimentFlags expFlags, const char* view, const char* rayFile )
{
	Init( layout, buildFlags, prims, rays, expFlags, view, rayFile );
}

Experiment::Experiment( BVHLayout layout, const char* baked, Scene prims, RaySet rays, ExperimentFlags expFlags, const char* view, const char* rayFile )
{
	Init(  layout, BAKED, prims, rays, expFlags, view, rayFile );
	bakedBVH = new char[strlen( baked ) + 1];
	strncpy( bakedBVH, baked, strlen( baked ) + 1 );
}

static bool lastWasTrav = false, firstExperiment = true;
static constexpr uint32_t batchAmplifier = 1;
static constexpr int ocl_runs = 50;
static std::vector<double> runSeconds; // tom-018: the seconds of each timed run of the current measurement (stats.h)
float gpuWarmup = 0.5f; // seconds of GPU time before each timed burst, OpenCL and VULKAN_RT
void (*gpuTimingHook)( int event, uint64_t value ) = 0; // tom-003 measurement mode: 0 warm-up, 1 burst (rays), 2 dispatch (ns), 3 burst done

void Experiment::Run()
{
#if defined _WIN32 && defined _MSC_VER
	// force processing to one core to improve cache coherence - TODO: gcc.
	const uint32_t hw = (uint32_t)std::thread::hardware_concurrency();
	if (hw >= 4) SetThreadAffinityMask( GetCurrentThread(), 4 );
#endif
	if (bvh->layout == VULKAN_RT && !VulkanAvailable()) { printf( "%s\nskipped: no GPU with Vulkan ray queries\n", title ); return; }
	// run actual experiment
	if (raySet != UNSPECIFIED) RunTraceExperiment(); else RunBuildExperiment();
	bvh->ReleaseGPU();
}

// ruben-005: GPU results against a CPU BVH on the same rays. nearest: 16 bytes per ray (t, u, v, prim);
// occl: one word per ray, nonzero when occluded, at occlStride words. Prints one 'hit check' line.
static void HitCheck( PrimitiveSet* ps, const int scene, const int raySet, const char* rays, const int N,
	const float* nearest, const uint32_t* occl, const int occlStride )
{
	static int refScene = -1, refRays = -1;
	static std::vector<float> refT, refTmax;
	static std::vector<uint32_t> refPrim;
	static float tol = 0;
	if (refScene != scene || refRays != raySet || (int)refT.size() != N)
	{
		BVH ref;
		ref.Build( ps->verts, ps->primCount );
		const bvhvec3 e = ref.aabbMax - ref.aabbMin;
		tol = e[tinybvh_maxdim( e )] * 1e-6f;
		refT.resize( N ), refTmax.resize( N ), refPrim.resize( N );
		for (int i = 0; i < N; i++)
		{
			Ray r = *(const Ray*)(rays + i * 64);
			refTmax[i] = r.hit.t;
			ref.Intersect( r );
			refT[i] = r.hit.t, refPrim[i] = r.hit.prim;
		}
		refScene = scene, refRays = raySet;
	}
	int hitMiss = 0, tDiff = 0, primDiff = 0, occlDiff = 0;
	for (int i = 0; i < N; i++)
	{
		const bool refHit = refT[i] < refTmax[i];
		if (nearest)
		{
			const float t = nearest[i * 4];
			const bool hit = t < refTmax[i];
			if (hit != refHit) hitMiss++;
			else if (hit && fabsf( t - refT[i] ) > 1e-3f * refT[i] + tol) tDiff++;
			else if (hit && ((const uint32_t*)nearest)[i * 4 + 3] != refPrim[i]) primDiff++;
		}
		if (occl && ((occl[i * occlStride] != 0) != refHit)) occlDiff++;
	}
	printf( "hit check: %i rays; nearest %i differ (hit/miss %i, t %i), same t other prim %i; any hit %i differ\n",
		N, nearest ? hitMiss + tDiff : -1, nearest ? hitMiss : -1, nearest ? tDiff : -1, nearest ? primDiff : -1, occl ? occlDiff : -1 );
}

void Experiment::RunTraceExperiment()
{
	// Traversal experiment.
	// - Build once - time is irrelevant;
	// - Trace on a single core;
	// - Trace one million rays several times: p50 and IQR of the runs (tom-018, stats.h).
	if (bakedBVH)
	{
		bvh->LoadBVH( bakedBVH );
	}
	else
	{
		bvh->PrepareBuild();
		bvh->Build( cachedPrimSet[primSet] );
		bvh->PostBuild();
	}
	if (bvh->layout == VULKAN_RT) bvh->GetVulkan()->ReportBuilds();
	// emit header
	if (firstExperiment || !lastWasTrav)
	{
		if (csv) fprintf( csv, "ray traversal measurements\n" );
		if (csv) fprintf( csv, "device,scene,tris,bvh,flags,ray set,nearest p50,nearest p25,nearest p75,nearest runs,any hit p50,any hit p25,any hit p75,any hit runs,unit\n" );
	}
	lastWasTrav = true;
	firstExperiment = false;
	// write experiment settings to csv
	if (csv)
	{
		if (flags & USE_GPU) fprintf( csv, bvh->layout == VULKAN_RT ? "gpu (vk)," : "gpu," );
		else if (flags & MULTICORE) fprintf( csv, (flags & PACKETS) ? "cpu (MT/packets)" : "cpu (MT)" );
		else fprintf( csv, (flags & PACKETS) ? "cpu (packets)" : "cpu," );
		fprintf( csv, "%s,%i,", cachedPrimSet[primSet]->shrt, cachedPrimSet[primSet]->primCount );
		fprintf( csv, "%s,%s,", bvh->shrt, bvh->flagShrt );
		fprintf( csv, "%s,", cachedRaySet[primSet][raySet]->shrt );
		if (csv) fflush( csv );
	}
	// setup rays
	int N = cachedRaySet[primSet][raySet]->rayCount;
	char* extensionRays = (char*)malloc64( N * 64 );
	char* shadowRays = (char*)malloc64( N * 64 );
	bvhvec3* O = cachedRaySet[primSet][raySet]->O, * D = cachedRaySet[primSet][raySet]->D;
	float* tmin = cachedRaySet[primSet][raySet]->tmin, * tmax = cachedRaySet[primSet][raySet]->tmax;
	for (int i = 0; i < N; i++)
	{
		Ray r( O[i] + D[i] * tmin[i], D[i], tmax[i] - tmin[i] );
		Ray s( O[i] + D[i] * tmin[i], D[i], tmax[i] - tmin[i] );
		memcpy( extensionRays + 64 * i, &r, 64 );
		memcpy( shadowRays + 64 * i, &s, 64 );
	}
	// albert-008: BENCH_DUMP=<dir> writes the scene's triangles (<scene>.bin: count, then 3 float4 per triangle) and the
	// nearest-hit rays as the GPU layouts get them (<scene>_<rays>.rays: O, tmax, D, 0 per ray), for other tools.
	if (const char* dir = getenv( "BENCH_DUMP" ))
	{
		char name[512];
		const PrimitiveSet* ps = cachedPrimSet[primSet];
		snprintf( name, sizeof( name ), "%s/%s.bin", dir, ps->shrt );
		if (FILE* f = fopen( name, "wb" )) fwrite( &ps->primCount, 4, 1, f ), fwrite( ps->verts, 48, ps->primCount, f ), fclose( f );
		snprintf( name, sizeof( name ), "%s/%s_%s.rays", dir, ps->shrt, cachedRaySet[primSet][raySet]->shrt );
		for (char* c = name + strlen( dir ) + 1; *c; c++) if (*c == ' ') *c = '_'; // ray set names have spaces
		if (FILE* f = fopen( name, "wb" ))
		{
			for (int i = 0; i < N; i++)
			{
				const Ray& r = *(const Ray*)(extensionRays + 64 * i);
				const float p[8] = { r.O.x, r.O.y, r.O.z, r.hit.t, r.D.x, r.D.y, r.D.z, 0 };
				fwrite( p, 4, 8, f );
			}
			fclose( f );
		}
		printf( "dumped %s (%u tris) and %i rays to %s\n", ps->shrt, ps->primCount, N, dir );
	}
	// tom-009: with BENCH_STEPS set, the per-ray work of the GPU layouts, from the CPU traversal of the same tree (its
	// return value: c_trav per node visit plus c_int per triangle test); wave32 / wave64: the sum over groups of 32 or 64
	// consecutive rays of the group's maximum, over the plain sum (what lockstep execution would cost)
	if (getenv( "BENCH_STEPS" ) && (flags & USE_GPU))
	{
		// rays with a direction component that is exactly zero (or denormal): 1 / D is inf there
		uint32_t zeroAxis[3] = {}, anyZero = 0;
		for (int i = 0; i < N; i++)
		{
			bool z = false;
			for (int a = 0; a < 3; a++) if (fabsf( D[i][a] ) < 1.17549435e-38f) zeroAxis[a]++, z = true;
			anyZero += z;
		}
		printf( "zero direction components %s: %u rays (x %u, y %u, z %u) of %d\n", cachedRaySet[primSet][raySet]->shrt, anyZero, zeroAxis[0], zeroAxis[1], zeroAxis[2], N );
		// rays that are not finite: NaN or inf in O, D or the t range
		uint32_t bad = 0, firstBad = ~0u;
		for (int i = 0; i < N; i++)
		{
			const float v[8] = { O[i].x, O[i].y, O[i].z, D[i].x, D[i].y, D[i].z, tmin[i], tmax[i] };
			bool ok = true;
			for (int a = 0; a < 8; a++) ok = ok && std::isfinite( v[a] );
			if (!ok) { bad++; if (firstBad == ~0u) firstBad = i; }
		}
		printf( "non-finite rays %s: %u of %d", cachedRaySet[primSet][raySet]->shrt, bad, N );
		if (bad) printf( " (first %u: O %g %g %g D %g %g %g t %g..%g)", firstBad, O[firstBad].x, O[firstBad].y, O[firstBad].z,
			D[firstBad].x, D[firstBad].y, D[firstBad].z, tmin[firstBad], tmax[firstBad] );
		printf( "\n" );
		BVHBase* b = bvh->GetBVH();
		std::vector<float> cost( N );
		bool known = true;
		for (int i = 0; i < N && known; i++)
		{
			Ray r = *(Ray*)(extensionRays + 64 * i);
			switch (bvh->layout)
			{
			case GPU_BVH: cost[i] = (float)((BVH_GPU*)b)->Intersect( r ); break;
			case GPU_BVH4: cost[i] = (float)((BVH4_GPU*)b)->Intersect( r ); break;
			case CWBVH: cost[i] = (float)((BVH8_CWBVH*)b)->Intersect( r ); break;
			case AMD_HWRT: cost[i] = (float)((BVH4_AMD_HW*)b)->Intersect( r ); break;
			case AMD_HWRT8: cost[i] = (float)((CWBVH8_AMD_HW*)b)->Intersect( r ); break;
			default: known = false;
			}
		}
		if (known)
		{
			double sum = 0, w32 = 0, w64 = 0;
			for (int i = 0; i < N; i++) sum += cost[i];
			for (int g = 0; g < N; g += 32) { float m = 0; for (int i = g; i < g + 32 && i < N; i++) m = tinybvh_max( m, cost[i] ); w32 += m * tinybvh_min( 32, N - g ); }
			for (int g = 0; g < N; g += 64) { float m = 0; for (int i = g; i < g + 64 && i < N; i++) m = tinybvh_max( m, cost[i] ); w64 += m * tinybvh_min( 64, N - g ); }
			std::vector<float> s = cost;
			std::sort( s.begin(), s.end() );
			double top = 0;
			for (int i = N - N / 100; i < N; i++) top += s[i];
			printf( "steps %s: mean %.1f p50 %.1f p90 %.1f p99 %.1f p99.9 %.1f max %.1f; top 1%% of rays %.1f%% of the work; wave32 %.2fx wave64 %.2fx\n",
				bvh->shrt, sum / N, s[N / 2], s[N * 9 / 10], s[N * 99 / 100], s[N - N / 1000], s[N - 1], 100 * top / sum, w32 / sum, w64 / sum );
			fflush( stdout );
		}
	}
	// trace extension rays
	Timer t;
	runSeconds.clear();
	std::vector<float> gpuNearest; // GPU layouts: nearest hits and occlusion words for HitCheck
	std::vector<uint32_t> occlWords;
	const bool gpuLayout = bvh->layout == VULKAN_RT || ((flags & USE_GPU) && (bvh->layout == GPU_BVH || bvh->layout == GPU_BVH4 ||
		bvh->layout == GPU_CWBVH4 || bvh->layout == CWBVH || bvh->layout == AMD_HWRT || bvh->layout == AMD_HWRT8));
	if (bvh->layout == VULKAN_RT)
	{
		// ocl_runs dispatches after a warm-up, as for the OpenCL kernels; each one timed
		std::vector<float> hits( (size_t)N * 4 );
		bvh->GetVulkan()->Trace( extensionRays, N, false, ocl_runs, hits.data(), &runSeconds );
		gpuNearest = hits;
		if (tgaFile) WriteImage( 0, (const char*)hits.data() );
	}
	else
#ifdef ENABLE_OPENCL
	if (flags & USE_GPU && bvh->layout == GPU_BVH)
	{
		RunGPU_BVH2( extensionRays, N, false );
		if (tgaFile) WriteImage( 0, (char*)gpuHitData->GetHostPtr() );
	}
	else if (flags & USE_GPU && bvh->layout == GPU_BVH4)
	{
		RunGPU_BVH4( extensionRays, N, false );
		if (tgaFile) WriteImage( 0, (char*)gpuHitData->GetHostPtr() );
	}
	else if (flags & USE_GPU && bvh->layout == GPU_CWBVH4)
	{
		RunGPU_CWBVH4( extensionRays, N, false );
		if (tgaFile) WriteImage( 0, (char*)gpuHitData->GetHostPtr() );
	}
	else if (flags & USE_GPU && bvh->layout == CWBVH)
	{
		RunGPU_CWBVH( extensionRays, N, false );
		if (tgaFile) WriteImage( 0, (char*)gpuHitData->GetHostPtr() );
	}
	else if (flags & USE_GPU && bvh->layout == AMD_HWRT)
	{
		RunGPU_AMD4( extensionRays, N, false );
		if (tgaFile) WriteImage( 0, (char*)gpuHitData->GetHostPtr() );
	}
	else if (flags & USE_GPU && bvh->layout == AMD_HWRT8)
	{
		RunGPU_AMD8( extensionRays, N, false );
		if (tgaFile) WriteImage( 0, (char*)gpuHitData->GetHostPtr() );
	}
	else
	#endif
	{
		if (bvh->layout == EMBREE)
		{
			// Embree needs to be handled separately: 
			// we don't want to include ray translation in the measurement.
			RTCRayHit* embreeRay = (RTCRayHit*)malloc64( N * sizeof( RTCRayHit ) );
			float* rayLength = (float*)malloc64( N * sizeof( float ) ); // each ray's own tmax (AO rays are short)
			for (int i = 0; i < N; i++)
			{
				const Ray& r = *(Ray*)(shadowRays + i * 64);
				rayLength[i] = r.hit.t;
				embreeRay[i].ray.org_x = r.O.x, embreeRay[i].ray.org_y = r.O.y, embreeRay[i].ray.org_z = r.O.z;
				embreeRay[i].ray.dir_x = r.D.x, embreeRay[i].ray.dir_y = r.D.y, embreeRay[i].ray.dir_z = r.D.z;
				embreeRay[i].ray.tnear = 0, embreeRay[i].ray.tfar = r.hit.t;
				embreeRay[i].ray.mask = ~0u, embreeRay[i].ray.flags = 0;
				embreeRay[i].hit.geomID = RTC_INVALID_GEOMETRY_ID;
				embreeRay[i].hit.instID[0] = RTC_INVALID_GEOMETRY_ID;
			}
			t.reset();
			while (runSeconds.size() < 5 || t.elapsed() < 1.5f /* at least 5 runs, or whatever fits in 1.5 seconds */)
			{
				const Timer run;
				for (int i = 0; i < N; i++)
				{
					embreeRay[i].ray.tfar = rayLength[i]; // reset
					rtcIntersect1( embreeScene, &embreeRay[i] );
				}
				runSeconds.push_back( run.elapsed() );
			}
			free64( embreeRay );
			free64( rayLength );
		}
		else
		{
			// dump image for the ray set, if requested
			if (tgaFile) WriteImage( extensionRays );
			// trace 'first hit' rays on CPU
			bvh->IntersectBatch( extensionRays, N ); // warm caches, precompute data
			t.reset();
			while (runSeconds.size() < 5 || t.elapsed() < 1.5f /* at least 5 runs, or whatever fits in 1.5 seconds */)
			{
				const Timer run;
				if (flags & MULTICORE)
				{
					if (flags & PACKETS) bvh->IntersectBatchMTPackets( extensionRays, N );
					else bvh->IntersectBatchMT( extensionRays, N );
				}
				else
				{
					if (flags & PACKETS) bvh->IntersectBatchPackets( extensionRays, N );
					else bvh->IntersectBatch( extensionRays, N );
				}
				runSeconds.push_back( run.elapsed() );
			}
		}
	}
#ifdef ENABLE_OPENCL
	if (gpuLayout && bvh->layout != VULKAN_RT)
	{
		const float* h = (const float*)gpuHitData->GetHostPtr();
		gpuNearest.assign( h, h + (size_t)N * 4 );
	}
#endif
	// tom-018: rays per second as p50 and IQR over the runs, with the run count (stats.h)
	const double work = (gpuLayout && bvh->layout != VULKAN_RT) ? (double)N * batchAmplifier : (double)N;
	const Spread nearest = Rates( runSeconds, work );
	// tom-018: BENCH_OLD also prints the statistic used before, from the same runs: the fastest dispatch on the GPU, the
	// mean time on the CPU (rays per second in the result line's unit)
	auto OldRate = [&]() {
		if (runSeconds.empty()) return 0.0;
		double sum = 0;
		for (const double x : runSeconds) sum += x;
		const double t = gpuLayout ? *std::min_element( runSeconds.begin(), runSeconds.end() ) : sum / runSeconds.size();
		return work / t / RAY_UNIT;
	};
	const double oldNearest = OldRate();
	double oldAny = -1;
	printf( "%s\nfind nearest: %s, ", title, SpreadText( nearest, RAY_UNIT, "M" ) );
	const double scale = nearest.p50 < 99000 ? 1e3 : 1e6; // K or M rays/s; the same scale for the any hit rays
	if (csv)
	{
		fprintf( csv, "%.2f,%.2f,%.2f,%i,", nearest.p50 / scale, nearest.p25 / scale, nearest.p75 / scale, nearest.n );
		fflush( csv );
	}
	// trace 'any hit' rays
	runSeconds.clear();
	if (bvh->layout == MADMANN91)
	{
		printf( "any hit: n/a\n" );
		if (csv) fprintf( csv, "n/a,n/a,n/a,0,%s\n", scale == 1e3 ? "K" : "M" );
		if (csv) fflush( csv );
	}
	else
	{
		if (bvh->layout == VULKAN_RT)
		{
			std::vector<float> occl( (size_t)N * 4 ); // t < 1e30 when occluded
			bvh->GetVulkan()->Trace( shadowRays, N, true, ocl_runs, occl.data(), &runSeconds );
			occlWords.resize( N );
			for (int i = 0; i < N; i++) occlWords[i] = occl[(size_t)i * 4] < 1e29f ? 1 : 0;
		}
		else
	#ifdef ENABLE_OPENCL
		if (flags & USE_GPU && bvh->layout == GPU_BVH)
		{
			RunGPU_BVH2( extensionRays, N, true );
		}
		else if (flags & USE_GPU && bvh->layout == GPU_BVH4)
		{
			RunGPU_BVH4( extensionRays, N, true );
		}
		else if (flags & USE_GPU && bvh->layout == GPU_CWBVH4)
		{
			RunGPU_CWBVH4( extensionRays, N, true );
		}
		else if (flags & USE_GPU && bvh->layout == CWBVH)
		{
			RunGPU_CWBVH( extensionRays, N, true );
		}
		else if (flags & USE_GPU && bvh->layout == AMD_HWRT)
		{
			RunGPU_AMD4( extensionRays, N, true );
		}
		else if (flags & USE_GPU && bvh->layout == AMD_HWRT8)
		{
			RunGPU_AMD8( extensionRays, N, true );
		}
		else
		#endif
			if (bvh->layout == EMBREE)
			{
				// Embree needs to be handled separately: 
				// we don't want to include ray translation in the measurement.
				RTCRay* embreeRay = (RTCRay*)malloc64( N * sizeof( RTCRay ) );
				float* rayLength = (float*)malloc64( N * sizeof( float ) ); // each ray's own tmax (AO rays are short)
				for (int i = 0; i < N; i++)
				{
					const Ray& r = *(Ray*)(shadowRays + i * 64);
					rayLength[i] = r.hit.t;
					embreeRay[i].org_x = r.O.x, embreeRay[i].org_y = r.O.y, embreeRay[i].org_z = r.O.z;
					embreeRay[i].dir_x = r.D.x, embreeRay[i].dir_y = r.D.y, embreeRay[i].dir_z = r.D.z;
					embreeRay[i].tnear = 0, embreeRay[i].tfar = r.hit.t;
					embreeRay[i].mask = ~0u, embreeRay[i].flags = RTC_RAY_QUERY_FLAG_COHERENT;
				}
				t.reset();
				while (runSeconds.size() < 5 || t.elapsed() < 1.5f /* at least 5 runs, or whatever fits in 1.5 seconds */)
				{
					const Timer run;
					for (int i = 0; i < N; i++)
					{
						embreeRay[i].tfar = rayLength[i]; // reset
						rtcOccluded1( embreeScene, &embreeRay[i] );
					}
					runSeconds.push_back( run.elapsed() );
				}
				free64( embreeRay );
				free64( rayLength );
			}
			else
			{
				// trace 'any hit' rays on CPU
				bvh->OcclusionBatch( shadowRays, N ); // warm caches
				t.reset();
				while (runSeconds.size() < 5 || t.elapsed() < 1.5f /* at least 5 runs, or whatever fits in 1.5 seconds */)
				{
					const Timer run;
					if (flags & MULTICORE)
					{
						if (flags & PACKETS) bvh->OcclusionBatchMTPackets( shadowRays, N );
						else bvh->OcclusionBatchMT( shadowRays, N );
					}
					else
					{
						if (flags & PACKETS) bvh->OcclusionBatchPackets( shadowRays, N );
						else bvh->OcclusionBatch( shadowRays, N );
					}
					runSeconds.push_back( run.elapsed() );
				}
			}
		const Spread any = Rates( runSeconds, work );
		oldAny = OldRate();
		printf( "any hit: %s\n", SpreadText( any, RAY_UNIT, "M" ) );
#ifdef ENABLE_OPENCL
		if (gpuLayout && bvh->layout != VULKAN_RT)
		{
			const uint32_t* w = (const uint32_t*)gpuHitData->GetHostPtr();
			occlWords.assign( w, w + N );
		}
#endif
		if (gpuLayout) HitCheck( cachedPrimSet[primSet], primSet, raySet, extensionRays, N, gpuNearest.size() == (size_t)N * 4 ? gpuNearest.data() : 0,
			occlWords.size() == (size_t)N ? occlWords.data() : 0, 1 );
		if (csv)
		{
			fprintf( csv, "%.2f,%.2f,%.2f,%i,%s\n", any.p50 / scale, any.p25 / scale, any.p75 / scale, any.n, scale == 1e3 ? "K" : "M" );
			fflush( csv );
		}
	}
	if (getenv( "BENCH_OLD" ))
	{
		if (oldAny < 0) printf( "old statistic (%s): nearest %.2fM, any hit n/a\n", gpuLayout ? "fastest dispatch" : "mean time", oldNearest );
		else printf( "old statistic (%s): nearest %.2fM, any hit %.2fM\n", gpuLayout ? "fastest dispatch" : "mean time", oldNearest, oldAny );
	}
	// cleanup
	free64( extensionRays );
	free64( shadowRays );
}

void Experiment::RunBuildExperiment()
{
	// Accstruc build experiment.
	// - Build several times: p50 and IQR of the build times (tom-018);
	// - Assess SAH and EPO.
	if (bakedBVH)
	{
		bvh->LoadBVH( bakedBVH );
	}
	else
	{
		bvh->PrepareBuild();
		bvh->Build( cachedPrimSet[primSet] ); // warm caches
		bvh->PostBuild();
	}
	// emit header
	if (firstExperiment || lastWasTrav)
	{
		if (csv) fprintf( csv, "bvh build measurements\n" );
		if (csv) fprintf( csv, "device,scene,tris,bvh,flags,time p50 (ms),time p25 (ms),time p75 (ms),sah,epo,runs\n" );
	}
	lastWasTrav = false;
	firstExperiment = false;
	// write experiment settings to csv
	if (csv)
	{
		if (flags & USE_GPU) fprintf( csv, bvh->layout == VULKAN_RT ? "gpu (vk)," : "gpu," ); else if (flags & MULTICORE) fprintf( csv, "cpu (MT)," ); else fprintf( csv, "cpu," );
		fprintf( csv, "%s,%i,", cachedPrimSet[primSet]->shrt, cachedPrimSet[primSet]->primCount );
		fprintf( csv, "%s,%s,", bvh->shrt, bvh->flagShrt );
		if (csv) fflush( csv );
	}
	bvh->PrepareBuild();
	if (bvh->layout == VULKAN_RT) bvh->GetVulkan()->ReportBuilds( false ); // not the warm-up build
	Timer t;
	const size_t minruns = 5;
	runSeconds.clear();
	while (runSeconds.size() < minruns || t.elapsed() < 1.5f /* at least 'minruns', or whatever fits in 1.5 seconds */)
	{
		const Timer run;
		bvh->Build( cachedPrimSet[primSet] );
		runSeconds.push_back( run.elapsed() );
		if (t.elapsed() > 5.0f) break; // let's stop if builds take very long.
	}
	const Spread build = Summarize( runSeconds ); // tom-018: p50 and IQR of the builds (stats.h)
	buildTime = (float)build.p50;
	bvh->PostBuild();
	// report
	if (bvh->layout == VULKAN_RT) bvh->GetVulkan()->ReportBuilds(); // GPU time of the same builds, before the result line
	printf( "%s\nbuild time: %s ", title, SpreadText( build, 1e-3, "ms" ) );
	float sahCost = bvh->SAHCost();
	float epoCost = bvh->EPOCost();
	if (bvh->layout == EMBREE || bvh->layout == VULKAN_RT) printf( "SAH: n/a, EPO: n/a\n" );
	else if (bvh->layout == MADMANN91) printf( "SAH: %.3f, EPO: n/a\n", sahCost );
	else printf( "SAH: %.3f, EPO: %.2f\n", sahCost, epoCost );
	if (getenv( "BENCH_OLD" )) // tom-018: the statistic used before, from the same builds
	{
		double sum = 0;
		for (const double x : runSeconds) sum += x;
		printf( "old statistic (mean time): build time %.3fms\n", runSeconds.empty() ? 0.0 : sum / runSeconds.size() * 1e3 );
	}
	if (csv)
	{
		fprintf( csv, "%.2f,%.2f,%.2f,", build.p50 * 1e3, build.p25 * 1e3, build.p75 * 1e3 );
		if (bvh->layout == EMBREE || bvh->layout == VULKAN_RT) fprintf( csv, "n/a,n/a,%i\n", build.n );
		else if (bvh->layout == MADMANN91) fprintf( csv, "%.3f,n/a,%i\n", sahCost, build.n );
		else fprintf( csv, "%.3f,%.3f,%i\n", sahCost, epoCost, build.n );
		fflush( csv );
	}
}

void Experiment::WriteImage( char* rays, const char* tracedHits )
{
	const int imgSize = (int)sqrtf( RAY_BATCH_SIZE );
	const int h[] = { 3 << 16, 8 << 24, 0, imgSize + (imgSize << 16), 8 };
	FILE* f = fopen( tgaFile, "wb" );
	fwrite( h, 2, 9, f ); // minimalist greyscale tga header
	const bvhvec3 sceneExtent = bvh->SceneExtent();
	float distScale = 384.0f / sceneExtent[tinybvh_maxdim( sceneExtent )], t;
	for (int i = 0; i < RAY_BATCH_SIZE; i++)
	{
		// de-tile and flip image for tga file.
		int x = i % imgSize, y = imgSize - 1 - (i / imgSize);
		int tx = x / 4, ty = y / 4, tile = tx + ty * (imgSize / 4);
		int posInTile = (x & 3) + (y & 3) * 4;
		int rayIdx = tile * 16 + posInTile;
		// trace ray for pixel (x,y) - or use provided trace results
		if (tracedHits) t = ((const float*)tracedHits)[rayIdx * 4]; else t = bvh->IntersectBatch( rays + rayIdx * 64, 1 );
		int c = (int)(255 - tinybvh_min( 255.0f, t * distScale ));
		fputc( c, f );
	}
	fclose( f );
}

#ifdef ENABLE_OPENCL

// tom-009: the node and triangle buffers. BENCH_DEVONLY=1 creates them without host access (CL_MEM_HOST_NO_ACCESS, data
// copied at creation), so the driver has to place them in device memory.
static unsigned NodeBufferFlags() { return tinyocl::Buffer::READONLY | (getenv( "BENCH_DEVONLY" ) ? tinyocl::Buffer::DEVICEONLY : 0); }

// tom-009: a node or triangle buffer for a run. By default a new one per run (freed afterwards, as before); with BENCH_KEEP
// set, one per host array and size for the whole process, created and uploaded on first use, so later rounds allocate nothing.
static std::vector<cl_mem> runMems; // the buffers of the current run, for BENCH_MIGRATE
static tinyocl::Buffer* RunBuffer( const size_t bytes, void* host, std::unique_ptr<tinyocl::Buffer>& own )
{
	static std::vector<std::pair<std::pair<void*, size_t>, tinyocl::Buffer*>> kept;
	tinyocl::Buffer* b = 0;
	if (getenv( "BENCH_KEEP" ))
	{
		for (auto& k : kept) if (k.first.first == host && k.first.second == bytes) b = k.second;
		if (!b)
		{
			b = new tinyocl::Buffer( (uint32_t)bytes, host, NodeBufferFlags() );
			b->CopyToDevice();
			kept.push_back( { { host, bytes }, b } );
		}
	}
	else
	{
		own.reset( new tinyocl::Buffer( (uint32_t)bytes, host, NodeBufferFlags() ) );
		own->CopyToDevice();
		b = own.get();
	}
	runMems.push_back( *b->GetDevicePtr() );
	return b;
}

// tom-009: with BENCH_ISA set, the sizes of the buffers a layout's kernel reads (bytes), once per layout and size
static void ReportBuffers( const char* layout, const size_t a, const size_t b = 0 )
{
	static char last[256] = "";
	char line[256];
	snprintf( line, sizeof( line ), "buffers %s: %zu + %zu bytes (%.1f MB)", layout, a, b, (a + b) / 1048576.0 );
	if (!getenv( "BENCH_ISA" ) || !strcmp( line, last )) return;
	strcpy( last, line );
	printf( "%s\n", line ), fflush( stdout );
}

void PrepareRayData( char* raySet, const int N )
{
	if (!gpuRayData)
	{
		gpuRayData = new tinyocl::Buffer( N * 32 * batchAmplifier );
		gpuHitData = new tinyocl::Buffer( N * 16 * batchAmplifier );
		gpuHitData->GetHostPtr(); // host copy for the results
	}
	// the ray set holds 64-byte records with a Ray's leading fields (O, D, rD, hit.t)
	float* dst = (float*)gpuRayData->GetHostPtr();
	for (unsigned int j = 0; j < batchAmplifier; j++) for (int i = 0; i < N; i++, dst += 8)
	{
		const Ray& r = *(const Ray*)(raySet + i * 64);
		dst[0] = r.O.x, dst[1] = r.O.y, dst[2] = r.O.z, dst[3] = r.hit.t;
		dst[4] = r.D.x, dst[5] = r.D.y, dst[6] = r.D.z, dst[7] = 0;
	}
	gpuRayData->CopyToDevice();
	runMems.push_back( *gpuRayData->GetDevicePtr() ), runMems.push_back( *gpuHitData->GetDevicePtr() );
}

// the _packed kernels leave their input untouched, so passes need no reset in between
// tom-018: every timed dispatch goes to runSeconds; traceTime is the fastest one, which is no longer reported
int ExperimentCore( tinyocl::Kernel* kernel, const int N, uint64_t& traceTime )
{
	// tom-009: with BENCH_MIGRATE set, ask the driver to move this run's buffers (nodes, triangles, rays, hits) to the device
	// before the warm-up: clEnqueueMigrateMemObjects with flags 0 (to the queue's device)
	if (getenv( "BENCH_MIGRATE" ) && !runMems.empty())
	{
		const cl_int err = clEnqueueMigrateMemObjects( kernel->GetQueue(), (cl_uint)runMems.size(), runMems.data(), 0, 0, 0, 0 );
		clFinish( kernel->GetQueue() );
		static bool told = false;
		if (!told) printf( "migrate: %zu buffers, error %d\n", runMems.size(), err ), told = true;
	}
	runMems.clear();
	// warm up for gpuWarmup (0.5 s) of GPU time: laptop GPUs need that to reach their sustained clocks (20 short passes left
	// timings 25% apart from run to run); the same rule as the VULKAN_RT layout
	if (gpuTimingHook) gpuTimingHook( 0, 0 );
	for (double warm = 0; warm < gpuWarmup;)
	{
		cl_event first = 0, last = 0;
		for (int pass = 0; pass < 20; pass++) kernel->Run( N * batchAmplifier, 64, 0, pass == 0 ? &first : pass == 19 ? &last : 0 );
		clFinish( kernel->GetQueue() );
		clGetEventProfilingInfo( first, CL_PROFILING_COMMAND_START, sizeof( cl_ulong ), &startTime, 0 );
		clGetEventProfilingInfo( last, CL_PROFILING_COMMAND_END, sizeof( cl_ulong ), &endTime, 0 );
		warm += tinybvh_max( (double)(endTime - startTime) * 1e-9, 1e-3 ); // at least 1 ms per batch: ends
		clReleaseEvent( first ), clReleaseEvent( last );
	}
	cl_event events[ocl_runs] = {};
	if (gpuTimingHook) gpuTimingHook( 1, (uint64_t)N * batchAmplifier );
	for (int pass = 0; pass < ocl_runs; pass++) kernel->Run( N * batchAmplifier, 64, 0, &events[pass] );
	clFinish( kernel->GetQueue() );
	traceTime = 0x3fffffffffffffffu;
	for (int pass = 0; pass < ocl_runs; pass++)
	{
		clGetEventProfilingInfo( events[pass], CL_PROFILING_COMMAND_START, sizeof( cl_ulong ), &startTime, 0 );
		clGetEventProfilingInfo( events[pass], CL_PROFILING_COMMAND_END, sizeof( cl_ulong ), &endTime, 0 );
		uint64_t elapsed = endTime - startTime;
		if (elapsed < traceTime) traceTime = elapsed;
		runSeconds.push_back( elapsed * 1e-9 ); // tom-018: every dispatch, for the p50 and IQR
		if (gpuTimingHook) gpuTimingHook( 2, elapsed );
		clReleaseEvent( events[pass] );
	}
	if (gpuTimingHook) gpuTimingHook( 3, 0 );
	// tom-009: with BENCH_BISECT set, once per kernel: time the kernel on the two halves of the ray range, follow the
	// slower half down to 64 rays, print the times and that range's rays; then restore the full set (and its hits)
	static std::vector<tinyocl::Kernel*> bisected;
	if (getenv( "BENCH_BISECT" ) && batchAmplifier == 1 && std::find( bisected.begin(), bisected.end(), kernel ) == bisected.end())
	{
		bisected.push_back( kernel );
		float* host = (float*)gpuRayData->GetHostPtr();
		std::vector<float> full( host, host + (size_t)N * 8 );
		auto timeRange = [&]( const int first, const int count ) -> double
		{
			memcpy( host, full.data() + (size_t)first * 8, (size_t)count * 32 );
			gpuRayData->CopyToDevice();
			std::vector<double> ms; // tom-018: p50 of 5 dispatches
			for (int pass = 0; pass < 5; pass++)
			{
				cl_event e;
				kernel->Run( count, 64, 0, &e );
				clWaitForEvents( 1, &e );
				clGetEventProfilingInfo( e, CL_PROFILING_COMMAND_START, sizeof( cl_ulong ), &startTime, 0 );
				clGetEventProfilingInfo( e, CL_PROFILING_COMMAND_END, sizeof( cl_ulong ), &endTime, 0 );
				clReleaseEvent( e );
				ms.push_back( (endTime - startTime) * 1e-6 );
			}
			return Summarize( ms ).p50;
		};
		int lo = 0, n = N;
		printf( "bisect (p50 of 5 dispatches each): all %d rays %.3f ms", N, timeRange( 0, N ) );
		while (n > 64)
		{
			const int h = n / 2;
			const double a = timeRange( lo, h ), b = timeRange( lo + h, n - h );
			printf( "; [%d +%d] %.3f / %.3f", lo, h, a, b );
			if (b > a) lo += h;
			n = (b > a) ? n - h : h;
		}
		printf( "\nbisect: slowest 64-ray range starts at ray %d\n", lo );
		for (int i = lo; i < lo + n && i < lo + 4; i++)
		{
			const float* r = full.data() + (size_t)i * 8;
			printf( "bisect ray %d: O %.9g %.9g %.9g tmax %g D %.9g %.9g %.9g\n", i, r[0], r[1], r[2], r[3], r[4], r[5], r[6] );
		}
		memcpy( host, full.data(), (size_t)N * 32 );
		gpuRayData->CopyToDevice();
		kernel->Run( N, 64 ), clFinish( kernel->GetQueue() ); // the hits of the full set again, for the hit check
		fflush( stdout );
	}
	return ocl_runs;
}

float Experiment::RunGPU_BVH2( char* rayData, const int N, bool anyHit )
{
	// trace 'first hit' rays on GPU
	BVH_GPU* bvh_gpu = (BVH_GPU*)bvh->GetBVH();
	// create OpenCL buffers for the BVH data calculated by tiny_bvh.h
	std::unique_ptr<tinyocl::Buffer> ownNodes, ownTris;
	tinyocl::Buffer* gpuNodes = RunBuffer( bvh_gpu->usedNodes * sizeof( BVH_GPU::BVHNode ), bvh_gpu->bvhNode, ownNodes );
	tinyocl::Buffer* triData = RunBuffer( bvh_gpu->idxCount * sizeof( tinybvh::bvhvec4 ) * 3, (bvhvec4*)bvh_gpu->orderedVerts.data, ownTris );
	ReportBuffers( "GPU_BVH", gpuNodes->size, triData->size );
	PrepareRayData( rayData, N );
	// start kernel on gpu
	uint64_t traceTime = 0;
	tinyocl::Kernel* kernel = anyHit ? kernel_any : kernel_nearest;
	if (bvh_gpu->isOriented())
	{
		bvhvec4 r[3];
		kernel = anyHit ? RotatedKernel( kernel_any_rotated, "batch_any_rotated_packed", bvh_gpu->orientation, r )
			: RotatedKernel( kernel_nearest_rotated, "batch_nearest_rotated_packed", bvh_gpu->orientation, r );
		kernel->SetArguments( gpuNodes, triData, gpuRayData, gpuHitData, r[0], r[1], r[2] );
	}
	else kernel->SetArguments( gpuNodes, triData, gpuRayData, gpuHitData );
	ExperimentCore( kernel, N, traceTime );
	// get results from GPU for verification
	gpuHitData->CopyFromDevice(); // after timing: nearest hits, or occlusion words, for HitCheck
	return (float)traceTime * 1e-9f;
}

float Experiment::RunGPU_BVH4( char* rayData, const int N, bool anyHit )
{
	// trace 'first hit' rays on GPU using a 4-wide BVH
	BVH4_GPU* bvh4_gpu = (BVH4_GPU*)bvh->GetBVH();
	std::unique_ptr<tinyocl::Buffer> ownNodes;
	tinyocl::Buffer* gpuNodes = RunBuffer( bvh4_gpu->usedBlocks * sizeof( tinybvh::bvhvec4 ), bvh4_gpu->bvh4Data, ownNodes );
	ReportBuffers( "GPU_BVH4", gpuNodes->size );
	PrepareRayData( rayData, N );
	// start timer and start kernel on gpu
	uint64_t traceTime = 0;
	tinyocl::Kernel* kernel = anyHit ? gpu4way_kernel_any : gpu4way_kernel;
	if (bvh4_gpu->isOriented())
	{
		bvhvec4 r[3];
		kernel = anyHit ? RotatedKernel( gpu4way_kernel_any_rotated, "batch_gpu4way_any_rotated_packed", bvh4_gpu->orientation, r )
			: RotatedKernel( gpu4way_kernel_rotated, "batch_gpu4way_rotated_packed", bvh4_gpu->orientation, r );
		kernel->SetArguments( gpuNodes, gpuRayData, gpuHitData, r[0], r[1], r[2] );
	}
	else kernel->SetArguments( gpuNodes, gpuRayData, gpuHitData );
	ExperimentCore( kernel, N, traceTime );
	// get results from GPU for verification.
	gpuHitData->CopyFromDevice(); // after timing: nearest hits, or occlusion words, for HitCheck
	return (float)traceTime * 1e-9f;
}

float Experiment::RunGPU_CWBVH4( char* rayData, const int N, bool anyHit )
{
	static tinyocl::Kernel* cw4_kernel = 0, * cw4_kernel_any = 0;
	if (!cw4_kernel) cw4_kernel = new tinyocl::Kernel( "kernels/traverse.cl", "batch_cw4_packed" );
	if (!cw4_kernel_any) cw4_kernel_any = new tinyocl::Kernel( "kernels/traverse.cl", "batch_cw4_any_packed" );
	BVH4_GPU* bvh4_gpu = (BVH4_GPU*)bvh->GetBVH();
	if (bvh4_gpu->isOriented()) { printf( "CW4: ROTATE not supported\n" ); exit( 1 ); }
	// convert before the node buffer is created, so the node buffer is the first allocation of this run
	std::vector<bvhvec4> data;
	CW4Stats stats;
	if (!ConvertCW4( bvh4_gpu->bvh4, data, stats )) { printf( "CW4: conversion failed (max leaf %u, max node tris %u)\n", stats.maxLeaf, stats.maxNodeTris ); exit( 1 ); }
	static bool reported = false;
	if (!reported) printf( "CW4: %u nodes, %u tris, %.1f MB (BVH4_GPU: %.1f MB), max leaf %u, max node tris %u\n", stats.nodes, stats.tris,
		data.size() * 16.0 / 1048576.0, bvh4_gpu->usedBlocks * 16.0 / 1048576.0, stats.maxLeaf, stats.maxNodeTris ), reported = true;
	static std::vector<std::vector<bvhvec4>*> keptData; // BENCH_KEEP: the buffer may outlive this run, so its host data does too
	std::vector<bvhvec4>* hostData = &data;
	if (getenv( "BENCH_KEEP" )) keptData.push_back( new std::vector<bvhvec4>( data ) ), hostData = keptData.back();
	std::unique_ptr<tinyocl::Buffer> ownNodes;
	tinyocl::Buffer* gpuNodes = RunBuffer( hostData->size() * sizeof( tinybvh::bvhvec4 ), hostData->data(), ownNodes );
	ReportBuffers( "GPU_CWBVH4", gpuNodes->size );
	PrepareRayData( rayData, N );
	uint64_t traceTime = 0;
	tinyocl::Kernel* kernel = anyHit ? cw4_kernel_any : cw4_kernel;
	kernel->SetArguments( gpuNodes, gpuRayData, gpuHitData );
	ExperimentCore( kernel, N, traceTime );
	gpuHitData->CopyFromDevice(); // after timing: nearest hits, or occlusion words, for HitCheck
	return (float)traceTime * 1e-9f;
}

float Experiment::RunGPU_CWBVH( char* rayData, const int N, bool anyHit )
{
	// trace 'first hit' rays on GPU using CWBVH
	BVH8_CWBVH* cwbvh = (BVH8_CWBVH*)bvh->GetBVH();
	std::unique_ptr<tinyocl::Buffer> ownNodes, ownTris;
	tinyocl::Buffer* cwbvhNodes = RunBuffer( cwbvh->usedBlocks * sizeof( tinybvh::bvhvec4 ), cwbvh->bvh8Data, ownNodes );
#ifdef CWBVH_COMPRESSED_TRIS
	tinyocl::Buffer* cwbvhTris = RunBuffer( cwbvh->idxCount * 4 * sizeof( tinybvh::bvhvec4 ), cwbvh->bvh8Tris, ownTris );
#else
	tinyocl::Buffer* cwbvhTris = RunBuffer( cwbvh->idxCount * 3 * sizeof( tinybvh::bvhvec4 ), cwbvh->bvh8Tris, ownTris );
#endif
	ReportBuffers( "CWBVH", cwbvhNodes->size, cwbvhTris->size );
	PrepareRayData( rayData, N );
	// start timer and start kernel on gpu
	uint64_t traceTime = 0;
	tinyocl::Kernel* kernel = anyHit ? cwbvh_kernel_any : cwbvh_kernel;
	if (cwbvh->isOriented())
	{
		bvhvec4 r[3];
		kernel = anyHit ? RotatedKernel( cwbvh_kernel_any_rotated, "batch_cwbvh_any_rotated_packed", cwbvh->orientation, r )
			: RotatedKernel( cwbvh_kernel_rotated, "batch_cwbvh_rotated_packed", cwbvh->orientation, r );
		kernel->SetArguments( cwbvhNodes->CWBVHNodes(), cwbvhTris, gpuRayData, gpuHitData, r[0], r[1], r[2] );
	}
	else kernel->SetArguments( cwbvhNodes->CWBVHNodes(), cwbvhTris, gpuRayData, gpuHitData );
	ExperimentCore( kernel, N, traceTime );
	// get results from GPU for verification.
	gpuHitData->CopyFromDevice(); // after timing: nearest hits, or occlusion words, for HitCheck
	return (float)traceTime * 1e-9f;
}

float Experiment::RunGPU_AMD4( char* rayData, const int N, bool anyHit )
{
	// load AMD-specific kernel
	if (!amd4way_kernel) amd4way_kernel = new tinyocl::Kernel( "kernels/traverse_amd_hw.cl", "batch_gpu4wayHW_packed" ), PrintKernelResources( amd4way_kernel, "traverse_amd_hw.cl" );
	if (!amd4way_kernel_any) amd4way_kernel_any = new tinyocl::Kernel( "kernels/traverse_amd_hw.cl", "batch_gpu4wayHW_any_packed" );
	// trace 'first hit' rays on GPU using a 4-wide BVH
	BVH4_AMD_HW* bvh4_gpu = (BVH4_AMD_HW*)bvh->GetBVH();
	std::unique_ptr<tinyocl::Buffer> ownNodes;
	tinyocl::Buffer* gpuNodes = RunBuffer( bvh4_gpu->usedBlocks * sizeof( tinybvh::bvhvec4 ), bvh4_gpu->bvh4Data, ownNodes );
	ReportBuffers( "AMD_HWRT", gpuNodes->size );
	PrepareRayData( rayData, N );
	// start timer and start kernel on gpu
	uint64_t traceTime = 0;
	tinyocl::Kernel* kernel = anyHit ? amd4way_kernel_any : amd4way_kernel;
	kernel->SetArguments( gpuNodes, gpuRayData, gpuHitData );
	ExperimentCore( kernel, N, traceTime );
	// get results from GPU for verification.
	gpuHitData->CopyFromDevice(); // after timing: nearest hits, or occlusion words, for HitCheck
	return (float)traceTime * 1e-9f;
}

float Experiment::RunGPU_AMD8( char* rayData, const int N, bool anyHit )
{
	// load AMD-specific kernel
	if (!amd8way_kernel) amd8way_kernel = new tinyocl::Kernel( "kernels/traverse_amd_hw.cl", "batch_gpu8wayHW_packed" ), PrintKernelResources( amd8way_kernel, "traverse_amd_hw.cl" );
	if (!amd8way_kernel_any) amd8way_kernel_any = new tinyocl::Kernel( "kernels/traverse_amd_hw.cl", "batch_gpu8wayHW_any_packed" );
	// trace 'first hit' rays on GPU using an 8-wide BVH
	CWBVH8_AMD_HW* bvh8_gpu = (CWBVH8_AMD_HW*)bvh->GetBVH();
	std::unique_ptr<tinyocl::Buffer> ownNodes;
	tinyocl::Buffer* gpuNodes = RunBuffer( bvh8_gpu->usedBlocks * sizeof( tinybvh::bvhvec4 ), bvh8_gpu->bvh8Data, ownNodes );
	ReportBuffers( "AMD_HWRT8", gpuNodes->size );
	PrepareRayData( rayData, N );
	// start timer and start kernel on gpu
	uint64_t traceTime = 0;
	tinyocl::Kernel* kernel = anyHit ? amd8way_kernel_any : amd8way_kernel;
	kernel->SetArguments( gpuNodes, gpuRayData, gpuHitData );
	ExperimentCore( kernel, N, traceTime );
	// get results from GPU for verification.
	gpuHitData->CopyFromDevice(); // after timing: nearest hits, or occlusion words, for HitCheck
	return (float)traceTime * 1e-9f;
}

#endif

}; // namespace tinybvh