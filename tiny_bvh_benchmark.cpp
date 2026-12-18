// Benchmark Suite for TinyBVH. Work in Progress.
// Construct experiments using:
// - BVH layout:  
//   { BVH2, BVH4, BVH4_WIVE, BVH8_WIVE, GPU_BVH, GPU_BVH4, CWBVH, AMD_HWRT, MADMANN91, EMBREE, AMD_HWRT8 } a.k.a. { 0 .. 10 };
// - Build flags: NO_FLAGS or 
//   { INDEXED, SIMDBUILD, FULLSWEEP, PRESPLIT, SPATIALSPLITS, OPTIMIZE } and combinations thereof;
// - Scene: 
//   { CRYTEK_SPONZA, BISTRO_EXTERIOR, CONFERENCE_ROOM, BUNNY_10K, STANFORD_DRAGON } a.k.a. { 0..4 };
// - Ray distribution: 
//   { PRIMARY_VIEW1/2/3, FIRST_BOUNCE, SECOND_BOUNCE, AO_RAYS  } a.k.a. { 0..5 }.
// Specify a valid tga file name as the last parameter to render scene/view to a file.
// An unspecified ray distribution will analyze the specified BVH builder:
// - Construction time (p50 and IQR over several runs);
// - SAH and EPO cost.

#include "headers.h"

Scene scene = CONFERENCE_ROOM;

// TOM (tom-002): GPU layouts use SPATIALSPLITS | OPTIMIZE, VULKAN_RT uses HIGH.
Experiment* TomExperiment( BVHLayout layout, Scene prims, RaySet rays )
{
	if (layout == VULKAN_RT) return new Experiment( VULKAN_RT, HIGH, prims, rays );
	// ruben-005: BENCH_BUILD=hq builds with the default high-quality builder (Bonsai HQ), no post-optimization
	const char* b = getenv( "BENCH_BUILD" );
	if (b && !strcmp( b, "hq" )) return new Experiment( layout, BONSAI | SPATIALSPLITS, prims, rays, USE_GPU );
	return new Experiment( layout, SPATIALSPLITS | OPTIMIZE, prims, rays, USE_GPU );
}

// TOM (tom-003): measurement mode; GPU clock, power and temperature (D3DKMT) sampled during each timed burst
#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN // no rpcndr.h 'byte', which clashes with std::byte
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <winternl.h> // NTSTATUS, used by d3dkmthk.h
#include <d3dkmthk.h>
#pragma comment( lib, "gdi32.lib" )
#endif
#include <thread>
#include <mutex>
#include <atomic>
#include <algorithm>
namespace tinybvh { extern float gpuWarmup; extern void (*gpuTimingHook)( int event, uint64_t value ); } // experiment.cpp

struct GpuSample { double t; float mhz, memMhz, power, temp; };
struct GpuMonitor
{
	std::vector<GpuSample> samples;
	std::mutex guard;
	std::atomic<bool> running{ false }, paused{ false };
	std::thread worker;
	Timer clock;
	float maxMhz = 0;
	bool ok = false; // adapter open: the sample after each burst works even without the sampling thread
	int intervalMs = 0, queryCount = 0;
	double queryTime = 0;
#ifdef _WIN32
	D3DKMT_HANDLE adapter = 0;
	bool Open( const char* vendor )
	{
		const UINT id = !vendor ? 0 : !_stricmp( vendor, "AMD" ) ? 0x1002 : !_stricmp( vendor, "NVIDIA" ) ? 0x10de : !_stricmp( vendor, "Intel" ) ? 0x8086 : 0;
		D3DKMT_ADAPTERINFO info[16] = {};
		D3DKMT_ENUMADAPTERS2 e = {};
		e.NumAdapters = 16, e.pAdapters = info;
		if (!id || D3DKMTEnumAdapters2( &e ) != 0) return false;
		for (ULONG i = 0; i < e.NumAdapters; i++)
		{
			D3DKMT_QUERY_DEVICE_IDS ids = {};
			D3DKMT_QUERYADAPTERINFO q = {};
			q.hAdapter = info[i].hAdapter, q.Type = KMTQAITYPE_PHYSICALADAPTERDEVICEIDS, q.pPrivateDriverData = &ids, q.PrivateDriverDataSize = sizeof( ids );
			if (!adapter && D3DKMTQueryAdapterInfo( &q ) == 0 && ids.DeviceIds.VendorID == id) { adapter = info[i].hAdapter; continue; }
			D3DKMT_CLOSEADAPTER c = { info[i].hAdapter };
			D3DKMTCloseAdapter( &c );
		}
		return adapter != 0;
	}
	bool Query( GpuSample& s ) // about 0.65 ms per call on the 890M, several ms on the R9700
	{
		D3DKMT_NODE_PERFDATA node = {}; // node 0; the 890M reports the same clock on all its nodes
		D3DKMT_ADAPTER_PERFDATA perf = {};
		D3DKMT_QUERYADAPTERINFO q = {};
		q.hAdapter = adapter, q.Type = KMTQAITYPE_NODEPERFDATA, q.pPrivateDriverData = &node, q.PrivateDriverDataSize = sizeof( node );
		if (D3DKMTQueryAdapterInfo( &q ) != 0) return false;
		q.Type = KMTQAITYPE_ADAPTERPERFDATA, q.pPrivateDriverData = &perf, q.PrivateDriverDataSize = sizeof( perf );
		const bool havePerf = D3DKMTQueryAdapterInfo( &q ) == 0;
		s.t = clock.elapsed(), s.mhz = (float)(node.Frequency * 1e-6);
		s.power = havePerf ? perf.Power * 0.1f : -1, s.temp = havePerf ? perf.Temperature * 0.1f : -1; // percent, Celsius
		s.memMhz = havePerf ? (float)(perf.MemoryFrequency * 1e-6) : -1;
		maxMhz = (float)(node.MaxFrequency * 1e-6);
		return true;
	}
#else
	bool Open( const char* ) { return false; }
	bool Query( GpuSample& ) { return false; }
#endif
	void Start( const char* vendor, const int interval ) // interval 0: no sampling thread
	{
		GpuSample s = {};
		if (!Open( vendor ) || !Query( s )) { printf( "monitor: no GPU perf data for vendor %s\n", vendor ? vendor : "-" ); return; }
		printf( "monitor: clock %.0f MHz (max %.0f), memory %.0f MHz, power %.1f%%, temperature %.1f C\n", s.mhz, maxMhz, s.memMhz, s.power, s.temp );
		ok = true, intervalMs = interval;
		if (interval <= 0) return;
		running = true;
		worker = std::thread( [this]() {
			GpuSample s;
			while (running)
			{
				if (!paused)
				{
					const double t0 = clock.elapsed();
					if (Query( s )) { std::lock_guard<std::mutex> lock( guard ); samples.push_back( s ); }
					queryTime += clock.elapsed() - t0, queryCount++;
				}
				std::this_thread::sleep_for( std::chrono::milliseconds( intervalMs ) );
			}
		} );
	}
	void Stop()
	{
		if (!running) return;
		running = false, worker.join();
		printf( "monitor: %i samples, %.2f ms per sample\n", queryCount, queryCount ? queryTime * 1000 / queryCount : 0.0 );
	}
};
static GpuMonitor monitor;
static float idleGap = 0; // seconds of idle GPU before each warm-up
static double warmStart = 0, burstStart = 0;
static uint64_t burstRays = 0;
static int burstCount = 0;
static std::vector<uint64_t> burstNs;
static std::string burstLog; // printed after each experiment, so the result line stays whole

static void ReportBurst()
{
	const double burstEnd = monitor.clock.elapsed();
	GpuSample after = {};
	const bool haveAfter = monitor.ok && monitor.Query( after );
	std::vector<float> mhz, power;
	float warmMhz = -1, tempStart = -1, tempEnd = -1;
	{
		std::lock_guard<std::mutex> lock( monitor.guard );
		for (const GpuSample& s : monitor.samples)
		{
			if (s.t >= warmStart && warmMhz < 0) warmMhz = s.mhz; // first sample of the warm-up
			if (s.t < burstStart || s.t > burstEnd) continue;
			if (tempStart < 0) tempStart = s.temp;
			tempEnd = s.temp, mhz.push_back( s.mhz ), power.push_back( s.power );
		}
	}
	std::sort( mhz.begin(), mhz.end() ), std::sort( power.begin(), power.end() );
	const size_t m = mhz.size();
	std::vector<double> seconds; // tom-018: the dispatches' rates as p50 and IQR, in the result line's unit (stats.h)
	for (const uint64_t ns : burstNs) seconds.push_back( ns * 1e-9 );
	const Spread rates = Rates( seconds, (double)burstRays );
	char line[512];
	const int sampling = monitor.running && !monitor.paused ? monitor.intervalMs : 0;
	snprintf( line, sizeof( line ), "burst %i %s: %s; clock MHz warm-up %.0f, burst %.0f/%.0f/%.0f (min/median/max of %zu), after %.0f; memory %.0f MHz; power %.1f%%; temperature %.1f-%.1f C, after %.1f; warm-up %.1f s, gap %.1f s, sampling %i ms\n",
		burstCount, (burstCount & 1) ? "any hit" : "nearest", SpreadText( rates, RAY_UNIT, "M" ),
		warmMhz, m ? mhz[0] : -1, m ? mhz[m / 2] : -1, m ? mhz[m - 1] : -1, m, haveAfter ? after.mhz : -1, haveAfter ? after.memMhz : -1,
		m ? power[m / 2] : -1, tempStart, tempEnd, haveAfter ? after.temp : -1, gpuWarmup, idleGap, sampling );
	burstLog += line;
	burstCount++;
}

static void BurstHook( int event, uint64_t value ) // trace experiments time nearest, then any hit
{
	if (event == 0)
	{
		if (idleGap > 0) std::this_thread::sleep_for( std::chrono::duration<float>( idleGap ) );
		warmStart = monitor.clock.elapsed();
	}
	else if (event == 1) burstStart = monitor.clock.elapsed(), burstRays = value, burstNs.clear();
	else if (event == 2) burstNs.push_back( value );
	else if (event == 3) ReportBurst();
}

// Arguments: none runs block 5 below, as before. <repeat> runs the TOM block, layouts rotated by <repeat>.
// <layout> <scene> <rays> [vendor] runs one TOM experiment; the numbers are the enum values in
// acc_struc.h (GPU_BVH4 5, CWBVH 6, VULKAN_RT 11), primitive_set.h (CRYTEK_SPONZA 0, BISTRO_EXTERIOR 1),
// ray_distribution.h (PRIMARY_VIEW1 0, FIRST_BOUNCE 3, AO_RAYS 5). vendor: "AMD" selects the 890M.
// <layouts> <scene> <rays> <vendor> <count> [warmup] [gap] [sample]: tom-003 measurement mode, count rounds in one process;
// warmup and gap in s; sample: GPU state every sample ms (default 5), 0 only after each burst, negative on in even rounds only.
int main( int argc, char** argv )
{
	if (argc == 3) { printf( "usage: %s <repeat> | <layout> <scene> <rays> [vendor [count [warmup [gap [sample]]]]]\n", argv[0] ); return 1; }
	const bool single = argc >= 4;
	const char* vendor = single && argc > 4 ? argv[4] : 0;
	const int count = single && argc > 5 ? atoi( argv[5] ) : 0; // tom-003 measurement mode
	const int sample = argc > 8 ? atoi( argv[8] ) : 5;
	size_t roundSize = 1;
	PrintHeader(); // see tools.cpp
	InitOpenCL( vendor /* 0, or "AMD" or "NVIDIA" or "Intel" */ );
	InitVulkan( vendor /* same choices; 0 prefers a discrete GPU. Pick the OpenCL GPU to compare the two. */ );
	if (count > 0)
	{
		gpuWarmup = argc > 6 ? (float)atof( argv[6] ) : 0.5f, idleGap = argc > 7 ? (float)atof( argv[7] ) : 0;
		gpuTimingHook = BurstHook;
		monitor.Start( vendor, sample < 0 ? -sample : sample );
	}
	vector<Experiment*> experiment;
	// construct list of experiments

#if 0 // run one block at a time to reduce throttling effects.

	// 1. BVH construction
	// PART 1 - TinyBVH, from ultra-fast to ultra-quality
	scene = CRYTEK_SPONZA;
	experiment.push_back( new Experiment( BVH2, HPLOC, scene ) );
	experiment.push_back( new Experiment( BVH2, HPLOC | OPTIMIZE, scene ) );
	experiment.push_back( new Experiment( BVH2, SIMDBUILD, scene ) );
	experiment.push_back( new Experiment( BVH2, BONSAI, scene ) );
	experiment.push_back( new Experiment( BVH2, BONSAI | SPATIALSPLITS, scene ) );
	experiment.push_back( new Experiment( BVH2, BONSAI | SPATIALSPLITS | OPTIMIZE, scene ) );
	// experiment.push_back( new Experiment( BVH2, PRESPLIT, scene ) );
	experiment.push_back( new Experiment( BVH2, FULLSWEEP, scene ) );
	experiment.push_back( new Experiment( BVH2, SPATIALSPLITS, scene ) );
	experiment.push_back( new Experiment( BVH2, SPATIALSPLITS | OPTIMIZE, scene ) );
	// PART 2 - Embree, low-medium-high
	experiment.push_back( new Experiment( EMBREE, LOW, scene ) );
	experiment.push_back( new Experiment( EMBREE, MEDIUM, scene ) );
	experiment.push_back( new Experiment( EMBREE, HIGH, scene ) );
	// PART 3 - Madmann91, low-medium-high
	experiment.push_back( new Experiment( MADMANN91, LOW, scene ) );
	experiment.push_back( new Experiment( MADMANN91, MEDIUM, scene ) );
	experiment.push_back( new Experiment( MADMANN91, HIGH, scene ) );
	// PART 4 - Derived layouts
	experiment.push_back( new Experiment( BVH4_WIVE, SIMDBUILD, scene ) );
	experiment.push_back( new Experiment( BVH4_WIVE, SPATIALSPLITS, scene ) );
	experiment.push_back( new Experiment( BVH8_WIVE, SIMDBUILD, scene ) );
	experiment.push_back( new Experiment( BVH8_WIVE, SPATIALSPLITS, scene ) );

#endif

#if 0

	// 2. CPU BVH traversal
	// PART 1 - TinyBVH, from default bvh via quick bvh builds to ultra-quality
	scene = CRYTEK_SPONZA;
	experiment.push_back( new Experiment( BVH2, SIMDBUILD, scene, PRIMARY_VIEW1 ) );
	experiment.push_back( new Experiment( BVH2, SIMDBUILD, scene, PRIMARY_VIEW2 ) );
	experiment.push_back( new Experiment( BVH2, SIMDBUILD, scene, PRIMARY_VIEW3 ) );
	experiment.push_back( new Experiment( BVH2, SIMDBUILD, scene, FIRST_BOUNCE ) );
	experiment.push_back( new Experiment( BVH2, SIMDBUILD, scene, AO_RAYS ) );
	experiment.push_back( new Experiment( BVH2, SIMDBUILD | SPATIALSPLITS, scene, PRIMARY_VIEW1 ) );
	experiment.push_back( new Experiment( BVH2, SIMDBUILD | SPATIALSPLITS, scene, PRIMARY_VIEW2 ) );
	experiment.push_back( new Experiment( BVH2, SIMDBUILD | SPATIALSPLITS, scene, PRIMARY_VIEW3 ) );
	experiment.push_back( new Experiment( BVH2, SIMDBUILD | SPATIALSPLITS, scene, FIRST_BOUNCE ) );
	experiment.push_back( new Experiment( BVH2, SIMDBUILD | SPATIALSPLITS, scene, AO_RAYS ) );
	experiment.push_back( new Experiment( BVH4_WIVE, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW1 ) ); // BVH for fast traversal
	experiment.push_back( new Experiment( BVH4_WIVE, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW2 ) );
	experiment.push_back( new Experiment( BVH4_WIVE, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW3 ) );
	experiment.push_back( new Experiment( BVH4_WIVE, SPATIALSPLITS | OPTIMIZE, scene, FIRST_BOUNCE ) );
	experiment.push_back( new Experiment( BVH4_WIVE, SPATIALSPLITS | OPTIMIZE, scene, AO_RAYS ) );
	experiment.push_back( new Experiment( BVH8_WIVE, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW1 ) ); // HQ BVH
	experiment.push_back( new Experiment( BVH8_WIVE, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW2 ) );
	experiment.push_back( new Experiment( BVH8_WIVE, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW3 ) );
	experiment.push_back( new Experiment( BVH8_WIVE, SPATIALSPLITS | OPTIMIZE, scene, FIRST_BOUNCE ) );
	experiment.push_back( new Experiment( BVH8_WIVE, SPATIALSPLITS | OPTIMIZE, scene, AO_RAYS ) );
	experiment.push_back( new Experiment( BVH4_WIVE, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW1, PACKETS ) );
	experiment.push_back( new Experiment( BVH4_WIVE, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW2, PACKETS ) );
	experiment.push_back( new Experiment( BVH4_WIVE, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW3, PACKETS ) );
	experiment.push_back( new Experiment( BVH4_WIVE, SPATIALSPLITS | OPTIMIZE, scene, FIRST_BOUNCE, PACKETS ) );
	experiment.push_back( new Experiment( BVH4_WIVE, SPATIALSPLITS | OPTIMIZE, scene, AO_RAYS, PACKETS ) );

#endif

#if 0

	// PART 2 - Embree: low, medium, high
	experiment.push_back( new Experiment( EMBREE, LOW, scene, PRIMARY_VIEW1 ) );
	experiment.push_back( new Experiment( EMBREE, LOW, scene, PRIMARY_VIEW2 ) );
	experiment.push_back( new Experiment( EMBREE, LOW, scene, PRIMARY_VIEW3 ) );
	experiment.push_back( new Experiment( EMBREE, LOW, scene, FIRST_BOUNCE ) );
	experiment.push_back( new Experiment( EMBREE, LOW, scene, AO_RAYS ) );
	experiment.push_back( new Experiment( EMBREE, MEDIUM, scene, PRIMARY_VIEW1 ) );
	experiment.push_back( new Experiment( EMBREE, MEDIUM, scene, PRIMARY_VIEW2 ) );
	experiment.push_back( new Experiment( EMBREE, MEDIUM, scene, PRIMARY_VIEW3 ) );
	experiment.push_back( new Experiment( EMBREE, MEDIUM, scene, FIRST_BOUNCE ) );
	experiment.push_back( new Experiment( EMBREE, MEDIUM, scene, AO_RAYS ) );
	experiment.push_back( new Experiment( EMBREE, HIGH, scene, PRIMARY_VIEW1 ) );
	experiment.push_back( new Experiment( EMBREE, HIGH, scene, PRIMARY_VIEW2 ) );
	experiment.push_back( new Experiment( EMBREE, HIGH, scene, PRIMARY_VIEW3 ) );
	experiment.push_back( new Experiment( EMBREE, HIGH, scene, FIRST_BOUNCE ) );
	experiment.push_back( new Experiment( EMBREE, HIGH, scene, AO_RAYS ) );

#endif

#if 0

	// PART 3 - Madmann91: low, medium, high
	experiment.push_back( new Experiment( MADMANN91, LOW, scene, PRIMARY_VIEW1 ) );
	experiment.push_back( new Experiment( MADMANN91, LOW, scene, PRIMARY_VIEW2 ) );
	experiment.push_back( new Experiment( MADMANN91, LOW, scene, PRIMARY_VIEW3 ) );
	experiment.push_back( new Experiment( MADMANN91, LOW, scene, FIRST_BOUNCE ) );
	experiment.push_back( new Experiment( MADMANN91, LOW, scene, AO_RAYS ) );
	experiment.push_back( new Experiment( MADMANN91, MEDIUM, scene, PRIMARY_VIEW1 ) );
	experiment.push_back( new Experiment( MADMANN91, MEDIUM, scene, PRIMARY_VIEW2 ) );
	experiment.push_back( new Experiment( MADMANN91, MEDIUM, scene, PRIMARY_VIEW3 ) );
	experiment.push_back( new Experiment( MADMANN91, MEDIUM, scene, FIRST_BOUNCE ) );
	experiment.push_back( new Experiment( MADMANN91, MEDIUM, scene, AO_RAYS ) );
	experiment.push_back( new Experiment( MADMANN91, HIGH, scene, PRIMARY_VIEW1 ) );
	experiment.push_back( new Experiment( MADMANN91, HIGH, scene, PRIMARY_VIEW2 ) );
	experiment.push_back( new Experiment( MADMANN91, HIGH, scene, PRIMARY_VIEW3 ) );
	experiment.push_back( new Experiment( MADMANN91, HIGH, scene, FIRST_BOUNCE ) );
	experiment.push_back( new Experiment( MADMANN91, HIGH, scene, AO_RAYS ) );

#endif

#if 0

	// 3. MULTI-CORE CPU TRAVERSAL
	experiment.push_back( new Experiment( BVH2, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW1, MULTICORE ) );
	experiment.push_back( new Experiment( BVH2, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW2, MULTICORE ) );
	experiment.push_back( new Experiment( BVH2, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW3, MULTICORE ) );
	experiment.push_back( new Experiment( BVH2, SPATIALSPLITS | OPTIMIZE, scene, FIRST_BOUNCE, MULTICORE ) );
	experiment.push_back( new Experiment( BVH2, SPATIALSPLITS | OPTIMIZE, scene, AO_RAYS, MULTICORE ) );
	experiment.push_back( new Experiment( BVH4_WIVE, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW1, MULTICORE ) );
	experiment.push_back( new Experiment( BVH4_WIVE, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW2, MULTICORE ) );
	experiment.push_back( new Experiment( BVH4_WIVE, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW3, MULTICORE ) );
	experiment.push_back( new Experiment( BVH4_WIVE, SPATIALSPLITS | OPTIMIZE, scene, FIRST_BOUNCE, MULTICORE ) );
	experiment.push_back( new Experiment( BVH4_WIVE, SPATIALSPLITS | OPTIMIZE, scene, AO_RAYS, MULTICORE ) );
	experiment.push_back( new Experiment( BVH8_WIVE, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW1, MULTICORE ) );
	experiment.push_back( new Experiment( BVH8_WIVE, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW2, MULTICORE ) );
	experiment.push_back( new Experiment( BVH8_WIVE, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW3, MULTICORE ) );
	experiment.push_back( new Experiment( BVH8_WIVE, SPATIALSPLITS | OPTIMIZE, scene, FIRST_BOUNCE, MULTICORE ) );
	experiment.push_back( new Experiment( BVH8_WIVE, SPATIALSPLITS | OPTIMIZE, scene, AO_RAYS, MULTICORE ) );
	experiment.push_back( new Experiment( BVH4_WIVE, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW1, MULTICORE | PACKETS ) );
	experiment.push_back( new Experiment( BVH4_WIVE, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW2, MULTICORE | PACKETS ) );
	experiment.push_back( new Experiment( BVH4_WIVE, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW3, MULTICORE | PACKETS ) );

#endif

#if 0

#ifdef ENABLE_OPENCL
	// 4. GPU TRAVERSAL
	scene = CRYTEK_SPONZA;
	experiment.push_back( new Experiment( GPU_BVH, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW1, USE_GPU ) );
	experiment.push_back( new Experiment( GPU_BVH, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW2, USE_GPU ) );
	experiment.push_back( new Experiment( GPU_BVH, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW3, USE_GPU ) );
	experiment.push_back( new Experiment( GPU_BVH, SPATIALSPLITS | OPTIMIZE, scene, FIRST_BOUNCE, USE_GPU ) );
	experiment.push_back( new Experiment( GPU_BVH, SPATIALSPLITS | OPTIMIZE, scene, AO_RAYS, USE_GPU ) );
	experiment.push_back( new Experiment( GPU_BVH4, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW1, USE_GPU ) );
	experiment.push_back( new Experiment( GPU_BVH4, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW2, USE_GPU ) );
	experiment.push_back( new Experiment( GPU_BVH4, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW3, USE_GPU ) );
	experiment.push_back( new Experiment( GPU_BVH4, SPATIALSPLITS | OPTIMIZE, scene, FIRST_BOUNCE, USE_GPU ) );
	experiment.push_back( new Experiment( GPU_BVH4, SPATIALSPLITS | OPTIMIZE, scene, AO_RAYS, USE_GPU ) );
	experiment.push_back( new Experiment( CWBVH, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW1, USE_GPU ) );
	experiment.push_back( new Experiment( CWBVH, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW2, USE_GPU ) );
	experiment.push_back( new Experiment( CWBVH, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW3, USE_GPU ) );
	experiment.push_back( new Experiment( CWBVH, SPATIALSPLITS | OPTIMIZE, scene, FIRST_BOUNCE, USE_GPU ) );
	experiment.push_back( new Experiment( CWBVH, SPATIALSPLITS | OPTIMIZE, scene, AO_RAYS, USE_GPU ) );
	if (tinyocl::Kernel::isRDNA3 || tinyocl::Kernel::isRDNA35 || tinyocl::Kernel::isRDNA4)
	{
		experiment.push_back( new Experiment( AMD_HWRT, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW1, USE_GPU ) );
		experiment.push_back( new Experiment( AMD_HWRT, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW2, USE_GPU ) );
		experiment.push_back( new Experiment( AMD_HWRT, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW3, USE_GPU ) );
		experiment.push_back( new Experiment( AMD_HWRT, SPATIALSPLITS | OPTIMIZE, scene, FIRST_BOUNCE, USE_GPU ) );
		experiment.push_back( new Experiment( AMD_HWRT, SPATIALSPLITS | OPTIMIZE, scene, AO_RAYS, USE_GPU ) );
	}
	if (tinyocl::Kernel::isRDNA4)
	{
		experiment.push_back( new Experiment( AMD_HWRT8, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW1, USE_GPU ) );
		experiment.push_back( new Experiment( AMD_HWRT8, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW2, USE_GPU ) );
		experiment.push_back( new Experiment( AMD_HWRT8, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW3, USE_GPU ) );
		experiment.push_back( new Experiment( AMD_HWRT8, SPATIALSPLITS | OPTIMIZE, scene, FIRST_BOUNCE, USE_GPU ) );
		experiment.push_back( new Experiment( AMD_HWRT8, SPATIALSPLITS | OPTIMIZE, scene, AO_RAYS, USE_GPU ) );
	}
#endif

#endif

#if 1
	if (argc == 1) // no argument: block 5 as before
	{

	// 5. GPU TRAVERSAL, REFERENCE: the driver's own BVH through Vulkan ray queries, low-medium-high
	// ROTATE: the BLAS in the frame BVH::Orient picks, the TLAS instance turns it back (Bistro: about 23 degrees).
	scene = BISTRO_EXTERIOR;
	experiment.push_back( new Experiment( GPU_BVH, SPATIALSPLITS | OPTIMIZE | ROTATE, scene, PRIMARY_VIEW1, USE_GPU ) );
	experiment.push_back( new Experiment( VULKAN_RT, HIGH, scene, PRIMARY_VIEW1 ) );
	experiment.push_back( new Experiment( GPU_BVH, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW2, USE_GPU ) );
	experiment.push_back( new Experiment( VULKAN_RT, HIGH, scene, PRIMARY_VIEW2 ) );
	experiment.push_back( new Experiment( GPU_BVH, SPATIALSPLITS | OPTIMIZE, scene, PRIMARY_VIEW3, USE_GPU ) );
	experiment.push_back( new Experiment( VULKAN_RT, HIGH, scene, PRIMARY_VIEW3 ) );
	experiment.push_back( new Experiment( GPU_BVH, SPATIALSPLITS | OPTIMIZE, scene, FIRST_BOUNCE, USE_GPU ) );
	experiment.push_back( new Experiment( VULKAN_RT, HIGH, scene, FIRST_BOUNCE ) );
	experiment.push_back( new Experiment( GPU_BVH, SPATIALSPLITS | OPTIMIZE, scene, AO_RAYS, USE_GPU ) );
	experiment.push_back( new Experiment( VULKAN_RT, HIGH, scene, AO_RAYS ) );
	
	/* experiment.push_back( new Experiment( VULKAN_RT, LOW, scene ) );
	experiment.push_back( new Experiment( VULKAN_RT, MEDIUM, scene ) );
	experiment.push_back( new Experiment( VULKAN_RT, HIGH, scene ) );
	experiment.push_back( new Experiment( VULKAN_RT, HIGH, scene, PRIMARY_VIEW1 ) );
	experiment.push_back( new Experiment( VULKAN_RT, HIGH, scene, PRIMARY_VIEW2 ) );
	experiment.push_back( new Experiment( VULKAN_RT, HIGH, scene, PRIMARY_VIEW3 ) );
	experiment.push_back( new Experiment( VULKAN_RT, HIGH, scene, FIRST_BOUNCE ) );
	experiment.push_back( new Experiment( VULKAN_RT, HIGH, scene, AO_RAYS ) );
	experiment.push_back( new Experiment( VULKAN_RT, HIGH | ROTATE, scene, PRIMARY_VIEW1 ) );
	experiment.push_back( new Experiment( VULKAN_RT, HIGH | ROTATE, scene, PRIMARY_VIEW2 ) );
	experiment.push_back( new Experiment( VULKAN_RT, HIGH | ROTATE, scene, PRIMARY_VIEW3 ) );
	experiment.push_back( new Experiment( VULKAN_RT, HIGH | ROTATE, scene, FIRST_BOUNCE ) );
	experiment.push_back( new Experiment( VULKAN_RT, HIGH | ROTATE, scene, AO_RAYS ) ); */
	}
#endif

	if (single)
	{
		vector<BVHLayout> list; // a layout list such as 6,11 runs rounds of all of them, the order rotated per round
		vector<BuildFlags> vkQuality; // albert-003: 11l, 11m, 11h pick VULKAN_RT's LOW, MEDIUM, HIGH (default HIGH)
		for (const char* p = argv[1]; *p;)
		{
			char* end;
			const long l = strtol( p, &end, 10 );
			if (end == p) break;
			list.push_back( (BVHLayout)l );
			vkQuality.push_back( *end == 'l' ? LOW : *end == 'm' ? MEDIUM : HIGH );
			if (*end == 'l' || *end == 'm' || *end == 'h') end++;
			p = *end == ',' ? end + 1 : end;
		}
		auto TomExperiment = [&]( BVHLayout l, Scene s, RaySet r, size_t k = 0 ) {
			return l == VULKAN_RT ? new Experiment( VULKAN_RT, vkQuality[k], s, r ) : ::TomExperiment( l, s, r ); };
		vector<Experiment*> first;
		for (size_t k = 0; k < list.size(); k++) first.push_back( TomExperiment( list[k], (Scene)atoi( argv[2] ), (RaySet)atoi( argv[3] ), k ) );
		roundSize = list.empty() ? 1 : list.size();
		for (int r = 0; r < (count > 1 ? count : 1); r++) for (size_t i = 0; i < list.size(); i++)
		{
			const size_t k = (i + r) % list.size(); // compute layouts are rebuilt in place; ReleaseGPU deletes VULKAN_RT's device side
			experiment.push_back( r > 0 && list[k] == VULKAN_RT ? TomExperiment( VULKAN_RT, (Scene)atoi( argv[2] ), (RaySet)atoi( argv[3] ), k ) : first[k] );
		}
	}
	else if (argc == 2) // TOM block, tom-002: {GPU_BVH4, CWBVH, VULKAN_RT} x {Sponza, Bistro} x {primary, first bounce, AO}
	{
		const int repeat = atoi( argv[1] );
		const BVHLayout layout[3] = { GPU_BVH4, CWBVH, VULKAN_RT };
		const RaySet rays[3] = { PRIMARY_VIEW1, FIRST_BOUNCE, AO_RAYS };
		for (int s = 0; s < 2; s++) for (int r = 0; r < 3; r++) for (int l = 0; l < 3; l++)
			experiment.push_back( TomExperiment( layout[(l + repeat) % 3], s ? BISTRO_EXTERIOR : CRYTEK_SPONZA, rays[r] ) );
	}

	// run experiments
	for (size_t i = 0; i < experiment.size(); i++)
	{
		monitor.paused = sample < 0 && (i / roundSize) % 2 == 1; // A/B: does sampling disturb the timing?
		experiment[i]->Run(), printf( "%s", burstLog.c_str() ), burstLog.clear();
	}
	monitor.Stop();
	// all done.
	return 0;
}