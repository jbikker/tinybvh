// tiny_bvh_ocl.h: batches of rays traced on an OpenCL device, the GPU side of IntersectBatch / IsOccludedBatch.
// Include after tiny_bvh.h and tiny_ocl.h; the implementation is compiled where TINYBVH_IMPLEMENTATION is defined.
// It uses the packed kernels in kernels/ (Settings::kernelPath) and one OpenCL device per process, as tiny_ocl does.

#ifndef TINY_BVH_OCL_H_
#define TINY_BVH_OCL_H_

#ifndef TINY_BVH_H_
#error "Include tiny_bvh.h before tiny_bvh_ocl.h."
#endif
#ifndef TINY_OCL_H_
#error "Include tiny_ocl.h before tiny_bvh_ocl.h."
#endif

// Ray flags, as on the CPU (tiny_bvh_base.h) and in kernels/traverse_filter.cl. On the GPU they are compile-time
// defaults for all rays of a query (Settings::nearestFlags, anyHitFlags), not per ray.
#ifndef RAY_FLAG_CULL_BACK
#define RAY_FLAG_CULL_BACK	0x10000		// skip triangles whose front faces away from the ray origin
#define RAY_FLAG_CULL_FRONT	0x20000		// skip triangles whose front faces the ray origin
#define RAY_FLAG_OPAQUE		0x40000		// do not call the filter hook
#define RAY_FLAG_FIRST_HIT	0x80000		// nearest-hit queries end at the first accepted hit, not the nearest
#endif

namespace tinybvh {

struct GPURay { bvhvec3 O; float tmax; bvhvec3 D; uint32_t mask; };	// 32 B, as the packed kernels read a ray
struct GPUHit { float t, u, v; uint32_t prim; };				// 16 B; on a miss, t is the ray's tmax

// GPUTracer traces batches against one BVH, converted at Init to the layout that suits the device.
// Blocking: IntersectBatch / IsOccludedBatch. Asynchronous: fill Rays( s ), Submit( s ), work on another
// slot, Wait( s ), then read Hits( s ) or Occluded( s ). A slot belongs to the GPU from Submit until Wait.
class GPUTracer
{
public:
	struct Settings
	{
		const char* kernelPath = "kernels/";	// folder of the .cl files, ending in a slash
		const char* vendor = nullptr;		// OpenCL platform by vendor name, e.g. "NVIDIA"; nullptr: the first one
		uint32_t capacity = 1 << 20;		// rays per slot; pinned and device buffers are allocated once
		uint32_t slots = 2;			// batches in flight
		BVHType layout = LAYOUT_UNDEFINED;	// picked per device and query, or LAYOUT_BVH_GPU, LAYOUT_BVH4_GPU,
							// LAYOUT_CWBVH, LAYOUT_BVH4_AMD_HW or LAYOUT_CWBVH8_AMD_HW for both queries
		// Filter hook and ray flags (kernels/traverse_filter.cl), on LAYOUT_BVH_GPU and LAYOUT_CWBVH only.
		// filterSource: a .cl file that defines tinybvh_filter (see traverse_filter.cl), read at Init and compiled
		// into both kernels. Its 'ray' argument is the ray's index in the caller's array for the blocking calls,
		// and slot * capacity + the index in the slot for Submit.
		const char* filterSource = nullptr;	// nullptr: no hook
		tinyocl::Buffer* filterData = nullptr;	// the hook's userData; may be nullptr
		uint32_t nearestFlags = 0;		// RAY_FLAG_* for every ray of the nearest-hit kernel; 0: today's kernel
		uint32_t anyHitFlags = 0;		// the same for the any-hit kernel
		// Experimental: Intel ray tracing hardware for both queries. Init converts the BVH to BVH6_INTEL_HW (leaves
		// of up to 18 triangles), allocates the ray tracing memory and traces with kernels/traverse_intel_hw.cl.
		// Used only with layout LAYOUT_UNDEFINED, without filter hook or ray flags, on Intel GPUs whose OpenCL
		// compiler supports ray queries, and only when a small batch traced at Init matches the CPU; otherwise Init
		// picks a layout as without it. Tested on one GPU and driver: Arc A770, 32.0.101.9175 (Windows).
		bool intelHW = false;
	};
	GPUTracer() = default;
	~GPUTracer();
	GPUTracer( const GPUTracer& ) = delete;
	GPUTracer& operator=( const GPUTracer& ) = delete;
	bool Init( const BVH& bvh, const Settings& settings );	// convert, upload, compile; false without a usable device
	bool Init( const BVH& bvh );				// the same with the default Settings
	BVHType Layout( const bool anyHit = false ) const { return query[anyHit ? 1 : 0].layout; }
	// blocking, like the CPU calls: returns when the hits are in rays[i].hit, or in occluded[i]
	void IntersectBatch( Ray* rays, const uint32_t count );
	void IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded );
	// asynchronous, on the slots' pinned buffers
	GPURay* Rays( const uint32_t slot );
	const GPUHit* Hits( const uint32_t slot ) const;
	const bool* Occluded( const uint32_t slot ) const;
	void Submit( const uint32_t slot, const uint32_t count, const bool anyHit = false );
	bool Ready( const uint32_t slot ) const;
	void Wait( const uint32_t slot );
#ifdef TINYBVH_OCL_TIMING
	// device times of the slot's last batch, in ms (profiling queues; for measurements only)
	void Timing( const uint32_t slot, double& uploadMs, double& kernelMs, double& readBackMs ) const;
#endif
private:
	struct Query
	{
		BVHType layout = LAYOUT_UNDEFINED;
		tinyocl::Buffer* nodes = nullptr, * tris = nullptr;
		tinyocl::Kernel* kernel = nullptr;
	};
	struct Slot
	{
		cl_mem pinned[3] = {}, device[3] = {};	// rays, hits, occluded: pinned host staging (mapped) and device buffers
		GPURay* rays = nullptr;
		GPUHit* hits = nullptr;
		bool* occluded = nullptr;
		cl_event done = nullptr;			// the read-back of the batch in flight
		uint32_t first = 0, count = 0;		// for the blocking calls: where the batch came from
	#ifdef TINYBVH_OCL_TIMING
		cl_event stage[2] = {};			// upload and kernel, profiled in Wait
		double ms[3] = {};
	#endif
	};
	bool Upload( const BVH& bvh, const BVHType layout, Query& q, const bool anyHit, const char* defines );
	bool UploadIntelHW( const BVH& bvh );
	bool SelfCheck( const BVH& bvh );
	void Launch( const uint32_t slot, const uint32_t count, const bool anyHit, const uint32_t firstRay );
	void Batch( const Ray* in, Ray* out, const uint32_t count, bool* occluded );
	void Release();
	Settings settings;
	Query query[2];				// nearest, any hit
	Slot* slot = nullptr;
	uint32_t slotCount = 0, rayCapacity = 0;	// rayCapacity: the capacity rounded up to whole work groups
	bool filtered = false;				// the kernels take the hook's two arguments
	cl_command_queue upload = nullptr, readBack = nullptr;	// copies; the kernels run on tiny_ocl's queue
	cl_program intelProgram = nullptr;			// Settings::intelHW: the program and the ray tracing memory
	cl_mem rtGlobals = nullptr, rtStacks = nullptr;
};

} // namespace tinybvh

#endif // TINY_BVH_OCL_H_

#if defined( TINYBVH_IMPLEMENTATION ) && !defined( TINY_BVH_OCL_IMPLEMENTED_ )
#define TINY_BVH_OCL_IMPLEMENTED_

#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>

namespace tinybvh {

static_assert( sizeof( GPURay ) == 32 && sizeof( GPUHit ) == 16, "GPURay and GPUHit must match the packed kernels." );

static const uint32_t TINYBVH_OCL_GROUP = 64; // work-group size of the batch kernels

GPUTracer::~GPUTracer() { Release(); }

// a separate overload: GCC and Clang do not take '= {}' for a nested struct with member initializers
bool GPUTracer::Init( const BVH& bvh ) { return Init( bvh, Settings() ); }

void GPUTracer::Release()
{
	for (uint32_t s = 0; s < slotCount; s++) Wait( s );
	cl_command_queue queue = tinyocl::Kernel::GetQueue();
	for (uint32_t s = 0; s < slotCount; s++)
	{
		Slot& sl = slot[s];
		void* mapped[3] = { sl.rays, sl.hits, sl.occluded };
		for (int i = 0; i < 3; i++) if (mapped[i]) clEnqueueUnmapMemObject( queue, sl.pinned[i], mapped[i], 0, 0, 0 );
	}
	if (slotCount) clFinish( queue );
	for (uint32_t s = 0; s < slotCount; s++) for (int i = 0; i < 3; i++)
	{
		if (slot[s].pinned[i]) clReleaseMemObject( slot[s].pinned[i] );
		if (slot[s].device[i]) clReleaseMemObject( slot[s].device[i] );
	}
	delete[] slot;
	slot = nullptr, slotCount = rayCapacity = 0, filtered = false;
	if (upload) clReleaseCommandQueue( upload );
	if (readBack) clReleaseCommandQueue( readBack );
	upload = readBack = nullptr;
	if (query[1].nodes != query[0].nodes) delete query[1].nodes;
	if (query[1].tris != query[0].tris) delete query[1].tris;
	delete query[0].nodes;
	delete query[0].tris;
	delete query[0].kernel;
	delete query[1].kernel;
	query[0] = query[1] = Query();
	if (intelProgram) clReleaseProgram( intelProgram );
	if (rtGlobals) clReleaseMemObject( rtGlobals );
	if (rtStacks) clReleaseMemObject( rtStacks );
	intelProgram = nullptr, rtGlobals = rtStacks = nullptr;
}

static tinyocl::Buffer* TinyBVHDeviceBuffer( const size_t bytes, const void* data )
{
	// read-only for the kernels, copied at creation; the host copy may go away afterwards
	return new tinyocl::Buffer( (unsigned)bytes, const_cast<void*>(data), tinyocl::Buffer::READONLY | tinyocl::Buffer::DEVICEONLY );
}

bool GPUTracer::Upload( const BVH& bvh, const BVHType layout, Query& q, const bool anyHit, const char* defines )
{
	const char* file = "traverse.cl", * entry = nullptr;
	q.layout = layout;
	if (layout == LAYOUT_BVH_GPU)
	{
		BVH_GPU gpu;
		gpu.ConvertFrom( bvh );
		q.nodes = TinyBVHDeviceBuffer( gpu.usedNodes * sizeof( BVH_GPU::BVHNode ), gpu.bvhNode );
		q.tris = TinyBVHDeviceBuffer( gpu.idxCount * 3 * sizeof( bvhvec4 ), gpu.orderedVerts.data );
		entry = anyHit ? "batch_any_packed" : "batch_nearest_packed";
	}
	else if (layout == LAYOUT_BVH4_GPU)
	{
		BVH4_GPU gpu4;
		{
			BVH_Verbose verbose; // a private copy of the tree: MBVH::ConvertFrom takes a mutable BVH
			verbose.ConvertFrom( bvh );
			gpu4.bvh4.bvh.ConvertFrom( verbose, false );
		}
		gpu4.bvh4.bvh.vertIdx = bvh.vertIdx; // the copy keeps the caller's geometry, indexed or not
		gpu4.bvh4.ConvertFrom( gpu4.bvh4.bvh );
		gpu4.ConvertFrom( gpu4.bvh4, true );
		q.nodes = TinyBVHDeviceBuffer( gpu4.usedBlocks * sizeof( bvhvec4 ), gpu4.bvh4Data );
		entry = anyHit ? "batch_gpu4way_any_packed" : "batch_gpu4way_packed";
	}
	else if (layout == LAYOUT_CWBVH)
	{
		BVH8_CWBVH cwbvh;
		{
			BVH_Verbose verbose; // a private copy of the tree, so that its leaves can be split
			verbose.ConvertFrom( bvh );
			cwbvh.bvh8.bvh.ConvertFrom( verbose, false );
		}
		cwbvh.bvh8.bvh.vertIdx = bvh.vertIdx;
		cwbvh.bvh8.bvh.SplitLeafs( 3 ); // a CWBVH leaf slot holds at most 3 triangles
		cwbvh.bvh8.leafPrimLimit = 3;
		cwbvh.bvh8.ConvertFrom( cwbvh.bvh8.bvh, true );
		cwbvh.ConvertFrom( cwbvh.bvh8, true );
		q.nodes = TinyBVHDeviceBuffer( cwbvh.usedBlocks * sizeof( bvhvec4 ), cwbvh.bvh8Data );
	#ifdef CWBVH_COMPRESSED_TRIS
		q.tris = TinyBVHDeviceBuffer( cwbvh.idxCount * 4 * sizeof( bvhvec4 ), cwbvh.bvh8Tris );
	#else
		q.tris = TinyBVHDeviceBuffer( cwbvh.idxCount * 3 * sizeof( bvhvec4 ), cwbvh.bvh8Tris );
	#endif
		entry = anyHit ? "batch_cwbvh_any_packed" : "batch_cwbvh_packed";
	}
	else if (layout == LAYOUT_BVH4_AMD_HW || layout == LAYOUT_CWBVH8_AMD_HW)
	{
		// the hardware layouts are built from the triangles by their own builders, which pair triangles that share an edge
		file = "traverse_amd_hw.cl";
		if (layout == LAYOUT_BVH4_AMD_HW)
		{
			BVH4_AMD_HW hw;
			if (bvh.vertIdx) hw.Build( bvh.verts, bvh.vertIdx, bvh.triCount ); else hw.Build( bvh.verts );
			q.nodes = TinyBVHDeviceBuffer( hw.usedBlocks * sizeof( bvhvec4 ), hw.bvh4Data );
			entry = anyHit ? "batch_gpu4wayHW_any_packed" : "batch_gpu4wayHW_packed";
		}
		else
		{
			CWBVH8_AMD_HW hw;
			if (bvh.vertIdx) hw.Build( bvh.verts, bvh.vertIdx, bvh.triCount ); else hw.Build( bvh.verts );
			q.nodes = TinyBVHDeviceBuffer( hw.usedBlocks * sizeof( bvhvec4 ), hw.bvh8Data );
			entry = anyHit ? "batch_gpu8wayHW_any_packed" : "batch_gpu8wayHW_packed";
		}
	}
	else return false;
	const std::string path = std::string( settings.kernelPath ) + file;
	q.kernel = new tinyocl::Kernel( path.c_str(), entry, defines );
	return true;
}

#ifndef CL_DEVICE_NUM_SLICES_INTEL // cl_intel_device_attribute_query
#define CL_DEVICE_NUM_SLICES_INTEL 0x4252
#define CL_DEVICE_NUM_SUB_SLICES_PER_SLICE_INTEL 0x4253
#endif

// Settings::intelHW: the program, the ray tracing memory and the structure for both queries. The program is compiled
// here rather than by tiny_ocl, so that a compiler without ray queries makes Init fall back instead of stopping.
// Ray tracing memory (the Xe dispatch-globals layout, IGC's RayDispatchGlobalData.h): a 64 KB globals block, and
// 2048 ray stacks per sub-slice of 64 + 96 * 8 bytes each (two hits, and a ray and traversal state for each of 8
// levels), growing down from the globals' base pointer.
bool GPUTracer::UploadIntelHW( const BVH& bvh )
{
	cl_context context = tinyocl::Kernel::GetContext();
	cl_device_id device = tinyocl::Kernel::GetDeviceID();
	cl_command_queue queue = tinyocl::Kernel::GetQueue();
	std::ifstream file( std::string( settings.kernelPath ) + "traverse_intel_hw.cl", std::ios::binary );
	const std::string body( (std::istreambuf_iterator<char>( file )), std::istreambuf_iterator<char>() );
	if (body.empty()) return false;
	const std::string source = "#define OCCLUDED_T uchar\n" + body;
	const char* text = source.c_str();
	const size_t length = source.size();
	cl_int error = 0;
	intelProgram = clCreateProgramWithSource( context, 1, &text, &length, &error );
	if (error != CL_SUCCESS) { intelProgram = nullptr; return false; }
	if (clBuildProgram( intelProgram, 1, &device, "-cl-std=CL2.0", 0, 0 ) != CL_SUCCESS) return false;
	cl_uint slices = 0, subSlices = 0;
	if (clGetDeviceInfo( device, CL_DEVICE_NUM_SLICES_INTEL, sizeof( slices ), &slices, 0 ) != CL_SUCCESS ||
		clGetDeviceInfo( device, CL_DEVICE_NUM_SUB_SLICES_PER_SLICE_INTEL, sizeof( subSlices ), &subSlices, 0 ) != CL_SUCCESS ||
		slices == 0 || subSlices == 0) return false;
	const size_t stacksPerSubSlice = 2048, stackBytes = 64 + 96 * 8, globalsBytes = 65536;
	const size_t stackArea = (size_t)slices * subSlices * stacksPerSubSlice * stackBytes;
	rtStacks = clCreateBuffer( context, CL_MEM_READ_WRITE, stackArea, 0, &error );
	if (error != CL_SUCCESS) { rtStacks = nullptr; return false; }
	rtGlobals = clCreateBuffer( context, CL_MEM_READ_WRITE, globalsBytes, 0, &error );
	if (error != CL_SUCCESS) { rtGlobals = nullptr; return false; }
	// the probe: ray-query support, and the device addresses of the stacks and the globals
	cl_kernel probe = clCreateKernel( intelProgram, "intelHW_probe", &error );
	if (error != CL_SUCCESS) return false;
	cl_mem out = clCreateBuffer( context, CL_MEM_READ_WRITE, 3 * sizeof( cl_ulong ), 0, &error );
	cl_ulong info[3] = {};
	if (error == CL_SUCCESS)
	{
		const size_t one = 1;
		clSetKernelArg( probe, 0, sizeof( cl_mem ), &out );
		clSetKernelArg( probe, 1, sizeof( cl_mem ), &rtStacks );
		clSetKernelArg( probe, 2, sizeof( cl_mem ), &rtGlobals );
		error = clEnqueueNDRangeKernel( queue, probe, 1, 0, &one, &one, 0, 0, 0 );
		if (error == CL_SUCCESS) error = clEnqueueReadBuffer( queue, out, CL_TRUE, 0, sizeof( info ), info, 0, 0, 0 );
		clReleaseMemObject( out );
	}
	clReleaseKernel( probe );
	if (error != CL_SUCCESS || (info[0] & 1) == 0 || info[1] == 0) return false;
	// the globals: the top of the stack area as the base pointer (bytes 0 and 144), the stacks per sub-slice (bytes
	// 20 and 108); the per-ray stack size and the level count stay 0 (0 levels: 8)
	uint8_t globals[200] = {};
	const uint64_t top = (uint64_t)info[1] + stackArea;
	const uint32_t stacks = (uint32_t)stacksPerSubSlice;
	memcpy( globals, &top, 8 ), memcpy( globals + 144, &top, 8 );
	memcpy( globals + 20, &stacks, 4 ), memcpy( globals + 108, &stacks, 4 );
	const cl_uchar zero = 0;
	error = clEnqueueFillBuffer( queue, rtGlobals, &zero, 1, 0, globalsBytes, 0, 0, 0 );
	if (error == CL_SUCCESS) error = clEnqueueWriteBuffer( queue, rtGlobals, CL_TRUE, 0, sizeof( globals ), globals, 0, 0, 0 );
	if (error != CL_SUCCESS) return false;
	// the structure: the caller's tree, its leaves split to at most 18 triangles, collapsed to 6-wide nodes that may
	// merge up to 18 triangles into one leaf node
	BVH6_INTEL_HW hw;
	{
		BVH_Verbose verbose; // a private copy of the tree, so that its leaves can be split
		verbose.ConvertFrom( bvh );
		hw.bvh6.bvh.ConvertFrom( verbose, false );
	}
	hw.bvh6.bvh.vertIdx = bvh.vertIdx;
	hw.bvh6.bvh.SplitLeafs( 18 );
	hw.bvh6.leafPrimLimit = 18, hw.bvh6.leafCostScale = 0.02f;
	hw.bvh6.ConvertFrom( hw.bvh6.bvh );
	hw.ConvertFrom( hw.bvh6 );
	query[0].layout = LAYOUT_BVH6_INTEL_HW;
	query[0].nodes = TinyBVHDeviceBuffer( (size_t)hw.usedBlocks * 64, hw.rtasData );
	query[0].kernel = new tinyocl::Kernel( intelProgram, (char*)"batch_intelHW_packed" );
	query[1] = query[0];
	query[1].kernel = new tinyocl::Kernel( intelProgram, (char*)"batch_intelHW_any_packed" );
	return true;
}

// Settings::intelHW: 1024 rays from points in the root box in fixed pseudo-random directions, nearest and any hit,
// against the CPU. A few may differ at triangle edges.
bool GPUTracer::SelfCheck( const BVH& bvh )
{
	const uint32_t n = tinybvh_min( 1024u, settings.capacity );
	Ray* cpu = new Ray[n], * gpu = new Ray[n];
	bool* occluded = new bool[n];
	const bvhvec3 lo = bvh.bvhNode[0].aabbMin, hi = bvh.bvhNode[0].aabbMax;
	uint32_t seed = 0x2545f491;
	auto rnd = [&]() { seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5; return (seed >> 8) * (1.0f / 16777216.0f); };
	for (uint32_t i = 0; i < n; i++)
	{
		const bvhvec3 O = lo + (hi - lo) * bvhvec3( rnd(), rnd(), rnd() );
		const bvhvec3 D = tinybvh_normalize( bvhvec3( rnd() - 0.5f, rnd() - 0.5f, rnd() - 0.5f ) + bvhvec3( 1e-4f ) );
		cpu[i] = gpu[i] = Ray( O, D );
	}
	IntersectBatch( gpu, n );
	IsOccludedBatch( cpu, n, occluded );
	uint32_t diffs = 0;
	for (uint32_t i = 0; i < n; i++)
	{
		diffs += occluded[i] != bvh.IsOccluded( cpu[i] ) ? 1 : 0;
		bvh.Intersect( cpu[i] );
		const float a = cpu[i].hit.t, b = gpu[i].hit.t;
		if ((a < BVH_FAR) != (b < BVH_FAR) || fabsf( a - b ) > a * 1e-4f + 1e-5f) diffs++;
	}
	delete[] cpu;
	delete[] gpu;
	delete[] occluded;
	return diffs <= n / 128;
}

// The program text in front of a query's kernel source: any hit writes one byte per ray; ray flags and the filter
// hook as Settings asks. Without flags and hook the nearest-hit program is the one the benchmark uses (no defines).
static std::string TinyBVHKernelDefines( const bool anyHit, const uint32_t flags, const std::string& filter )
{
	std::string text = anyHit ? "#define OCCLUDED_T uchar\n" : "";
	if (flags)
	{
		char line[64];
		snprintf( line, sizeof( line ), "#define TINYBVH_RAY_FLAGS 0x%x\n", flags );
		text += line;
	}
	if (!filter.empty()) text += "#define TINYBVH_FILTER\n" + filter + "\n";
	return text;
}

bool GPUTracer::Init( const BVH& bvh, const Settings& s )
{
	Release();
	settings = s;
	if (bvh.triCount == 0 || bvh.isOriented() || bvh.isTLAS() || s.capacity == 0 || s.slots == 0 || !s.kernelPath) return false;
	if (!tinyocl::Kernel::clStarted && !tinyocl::Kernel::InitCL( s.vendor )) return false;
	// AMD's own runtime compiles the hardware-intersection kernels; others (rusticl on the same GPUs) do not
	char platformVersion[256] = {};
	cl_platform_id platform = 0;
	clGetDeviceInfo( tinyocl::Kernel::GetDeviceID(), CL_DEVICE_PLATFORM, sizeof( platform ), &platform, 0 );
	if (platform) clGetPlatformInfo( platform, CL_PLATFORM_VERSION, sizeof( platformVersion ) - 1, platformVersion, 0 );
	const bool amdRuntime = tinyocl::Kernel::isAMD && strstr( platformVersion, "AMD-APP" ) != nullptr;
	const bool hw4 = amdRuntime && (tinyocl::Kernel::isRDNA3 || tinyocl::Kernel::isRDNA35 || tinyocl::Kernel::isRDNA4);
	const bool hw8 = amdRuntime && tinyocl::Kernel::isRDNA4;
	// the filter hook and ray flags exist in the BVH_GPU and CWBVH kernels only
	std::string filter;
	if (s.filterSource)
	{
		std::ifstream file( s.filterSource, std::ios::binary );
		filter.assign( std::istreambuf_iterator<char>( file ), std::istreambuf_iterator<char>() );
		if (filter.empty()) return false; // missing or empty
	}
	const bool special = !filter.empty() || s.nearestFlags || s.anyHitFlags;
	BVHType pick[2] = { LAYOUT_BVH_GPU, LAYOUT_BVH_GPU };
	if (s.layout != LAYOUT_UNDEFINED)
	{
		const BVHType l = s.layout;
		const bool supported = l == LAYOUT_BVH_GPU || l == LAYOUT_CWBVH || (!special && (l == LAYOUT_BVH4_GPU ||
			(l == LAYOUT_BVH4_AMD_HW && hw4) || (l == LAYOUT_CWBVH8_AMD_HW && hw8)));
		if (!supported) return false;
		pick[0] = pick[1] = l;
	}
	else if (hw8 && !special) pick[0] = pick[1] = LAYOUT_CWBVH8_AMD_HW; // RDNA4: hardware box and triangle tests
	else if (tinyocl::Kernel::isNVidia) pick[1] = LAYOUT_CWBVH; // NVIDIA: 2-wide nodes for nearest hits, CWBVH for any hit
	const std::string defines[2] = { TinyBVHKernelDefines( false, s.nearestFlags, filter ), TinyBVHKernelDefines( true, s.anyHitFlags, filter ) };
	filtered = !filter.empty();
	// Settings::intelHW, where it applies; anything unsupported leaves the pick above
	const bool intelHW = s.intelHW && s.layout == LAYOUT_UNDEFINED && !special && tinyocl::Kernel::isIntel;
	const bool onIntelHW = intelHW && UploadIntelHW( bvh );
	if (intelHW && !onIntelHW) Release();
	if (!onIntelHW)
	{
	if (!Upload( bvh, pick[0], query[0], false, defines[0].c_str() )) return false;
	if (pick[1] == pick[0])
	{
		// the same tree for both queries; only the kernel differs
		query[1] = query[0];
		const char* entry[] = { "batch_any_packed", "batch_gpu4way_any_packed", "batch_cwbvh_any_packed", "batch_gpu4wayHW_any_packed", "batch_gpu8wayHW_any_packed" };
		const BVHType type[] = { LAYOUT_BVH_GPU, LAYOUT_BVH4_GPU, LAYOUT_CWBVH, LAYOUT_BVH4_AMD_HW, LAYOUT_CWBVH8_AMD_HW };
		const char* file = (pick[0] == LAYOUT_BVH4_AMD_HW || pick[0] == LAYOUT_CWBVH8_AMD_HW) ? "traverse_amd_hw.cl" : "traverse.cl";
		const std::string path = std::string( s.kernelPath ) + file;
		for (int i = 0; i < 5; i++) if (type[i] == pick[0]) query[1].kernel = new tinyocl::Kernel( path.c_str(), entry[i], defines[1].c_str() );
	}
	else if (!Upload( bvh, pick[1], query[1], true, defines[1].c_str() )) return false;
	}
	// copies go through two queues of their own, so that an upload, a kernel and a read-back can overlap
	cl_int error = 0;
	cl_context context = tinyocl::Kernel::GetContext();
	cl_device_id device = tinyocl::Kernel::GetDeviceID();
#if defined( __APPLE__ ) && defined( __MACH__ )
	#ifdef TINYBVH_OCL_TIMING
	const cl_command_queue_properties props = CL_QUEUE_PROFILING_ENABLE;
	#else
	const cl_command_queue_properties props = 0;
	#endif
	upload = clCreateCommandQueue( context, device, props, &error );
	if (error == CL_SUCCESS) readBack = clCreateCommandQueue( context, device, props, &error );
#else
	#ifdef TINYBVH_OCL_TIMING
	const cl_queue_properties props[] = { CL_QUEUE_PROPERTIES, CL_QUEUE_PROFILING_ENABLE, 0 };
	#else
	const cl_queue_properties props[] = { 0 };
	#endif
	upload = clCreateCommandQueueWithProperties( context, device, props, &error );
	if (error == CL_SUCCESS) readBack = clCreateCommandQueueWithProperties( context, device, props, &error );
#endif
	if (error != CL_SUCCESS) { Release(); return false; }
	// slots: pinned host buffers (mapped for the tracer's lifetime) and device buffers, for whole work groups
	rayCapacity = (s.capacity + TINYBVH_OCL_GROUP - 1) / TINYBVH_OCL_GROUP * TINYBVH_OCL_GROUP;
	slotCount = s.slots;
	slot = new Slot[slotCount];
	const size_t bytes[3] = { (size_t)rayCapacity * sizeof( GPURay ), (size_t)rayCapacity * sizeof( GPUHit ), (size_t)rayCapacity };
	cl_command_queue queue = tinyocl::Kernel::GetQueue();
	for (uint32_t i = 0; i < slotCount; i++) for (int k = 0; k < 3; k++)
	{
		Slot& sl = slot[i];
		sl.pinned[k] = clCreateBuffer( context, CL_MEM_READ_WRITE | CL_MEM_ALLOC_HOST_PTR, bytes[k], 0, &error );
		if (error == CL_SUCCESS) sl.device[k] = clCreateBuffer( context, k == 0 ? CL_MEM_READ_ONLY : CL_MEM_WRITE_ONLY, bytes[k], 0, &error );
		void* mapped = nullptr;
		if (error == CL_SUCCESS) mapped = clEnqueueMapBuffer( queue, sl.pinned[k], CL_TRUE, CL_MAP_READ | CL_MAP_WRITE, 0, bytes[k], 0, 0, 0, &error );
		if (error != CL_SUCCESS) { Release(); return false; }
		if (k == 0) sl.rays = (GPURay*)mapped; else if (k == 1) sl.hits = (GPUHit*)mapped; else sl.occluded = (bool*)mapped;
	}
	if (onIntelHW && !SelfCheck( bvh ))
	{
		Settings fallback = s;
		fallback.intelHW = false;
		return Init( bvh, fallback );
	}
	return true;
}

GPURay* GPUTracer::Rays( const uint32_t s )
{
	BVH_FATAL_ERROR_IF( s >= slotCount, "GPUTracer::Rays( .. ), no such slot." );
	return slot[s].rays;
}

const GPUHit* GPUTracer::Hits( const uint32_t s ) const
{
	BVH_FATAL_ERROR_IF( s >= slotCount, "GPUTracer::Hits( .. ), no such slot." );
	return slot[s].hits;
}

const bool* GPUTracer::Occluded( const uint32_t s ) const
{
	BVH_FATAL_ERROR_IF( s >= slotCount, "GPUTracer::Occluded( .. ), no such slot." );
	return slot[s].occluded;
}

void GPUTracer::Submit( const uint32_t s, const uint32_t count, const bool anyHit )
{
	BVH_FATAL_ERROR_IF( s >= slotCount, "GPUTracer::Submit( .. ), no such slot." );
	BVH_FATAL_ERROR_IF( count > settings.capacity, "GPUTracer::Submit( .. ), more rays than Settings::capacity." );
	BVH_FATAL_ERROR_IF( slot[s].done != nullptr, "GPUTracer::Submit( .. ), the slot is still in flight; Wait for it first." );
	Launch( s, count, anyHit, s * settings.capacity ); // the hook sees the slot's rays as one range of indices
}

void GPUTracer::Launch( const uint32_t s, const uint32_t count, const bool anyHit, const uint32_t firstRay )
{
	Slot& sl = slot[s];
	sl.count = count;
	if (count == 0) return;
	// whole work groups: the rays past the batch start far outside the scene with tmax 0, so they end at once
	const uint32_t n = (count + TINYBVH_OCL_GROUP - 1) / TINYBVH_OCL_GROUP * TINYBVH_OCL_GROUP;
	const GPURay idle = { bvhvec3( 1e30f ), 0, bvhvec3( 0.57735f ), 0 };
	for (uint32_t i = count; i < n; i++) sl.rays[i] = idle;
	const Query& q = query[anyHit ? 1 : 0];
	cl_mem* out = &sl.device[anyHit ? 2 : 1];
	cl_event uploaded = nullptr, traced = nullptr;
	clEnqueueWriteBuffer( upload, sl.device[0], CL_FALSE, 0, (size_t)n * sizeof( GPURay ), sl.rays, 0, 0, &uploaded );
	if (q.layout == LAYOUT_BVH6_INTEL_HW) q.kernel->SetArguments( q.nodes, &sl.device[0], out, &rtGlobals, &rtStacks );
	else if (filtered) q.kernel->SetArguments( q.nodes, q.tris, &sl.device[0], out, settings.filterData, firstRay );
	else if (q.tris) q.kernel->SetArguments( q.nodes, q.tris, &sl.device[0], out ); else q.kernel->SetArguments( q.nodes, &sl.device[0], out );
	q.kernel->Run( n, TINYBVH_OCL_GROUP, &uploaded, &traced );
	const size_t bytes = anyHit ? (size_t)count : (size_t)count * sizeof( GPUHit );
	clEnqueueReadBuffer( readBack, *out, CL_FALSE, 0, bytes, anyHit ? (void*)sl.occluded : (void*)sl.hits, 1, &traced, &sl.done );
	clFlush( upload ), clFlush( tinyocl::Kernel::GetQueue() ), clFlush( readBack );
#ifdef TINYBVH_OCL_TIMING
	sl.stage[0] = uploaded, sl.stage[1] = traced; // released in Wait, after profiling
#else
	clReleaseEvent( uploaded ), clReleaseEvent( traced );
#endif
}

bool GPUTracer::Ready( const uint32_t s ) const
{
	BVH_FATAL_ERROR_IF( s >= slotCount, "GPUTracer::Ready( .. ), no such slot." );
	if (!slot[s].done) return true;
	cl_int status = CL_QUEUED;
	clGetEventInfo( slot[s].done, CL_EVENT_COMMAND_EXECUTION_STATUS, sizeof( status ), &status, 0 );
	return status == CL_COMPLETE;
}

void GPUTracer::Wait( const uint32_t s )
{
	BVH_FATAL_ERROR_IF( s >= slotCount, "GPUTracer::Wait( .. ), no such slot." );
	Slot& sl = slot[s];
	if (!sl.done) return;
	clWaitForEvents( 1, &sl.done );
#ifdef TINYBVH_OCL_TIMING
	const cl_event stage[3] = { sl.stage[0], sl.stage[1], sl.done };
	for (int i = 0; i < 3; i++)
	{
		cl_ulong t0 = 0, t1 = 0;
		clGetEventProfilingInfo( stage[i], CL_PROFILING_COMMAND_START, sizeof( t0 ), &t0, 0 );
		clGetEventProfilingInfo( stage[i], CL_PROFILING_COMMAND_END, sizeof( t1 ), &t1, 0 );
		sl.ms[i] = (double)(t1 - t0) * 1e-6;
	}
	clReleaseEvent( sl.stage[0] ), clReleaseEvent( sl.stage[1] );
	sl.stage[0] = sl.stage[1] = nullptr;
#endif
	clReleaseEvent( sl.done );
	sl.done = nullptr;
}

#ifdef TINYBVH_OCL_TIMING
void GPUTracer::Timing( const uint32_t s, double& uploadMs, double& kernelMs, double& readBackMs ) const
{
	BVH_FATAL_ERROR_IF( s >= slotCount, "GPUTracer::Timing( .. ), no such slot." );
	uploadMs = slot[s].ms[0], kernelMs = slot[s].ms[1], readBackMs = slot[s].ms[2];
}
#endif

void GPUTracer::Batch( const Ray* in, Ray* out, const uint32_t count, bool* occluded )
{
	// the batch goes through the slots in turn: while the GPU traces one part, the CPU packs the next and unpacks the last
	const bool anyHit = occluded != nullptr;
	uint32_t submitted = 0, finished = 0, head = 0, tail = 0, inFlight = 0;
	while (finished < count)
	{
		while (submitted < count && inFlight < slotCount)
		{
			Slot& sl = slot[head];
			const uint32_t n = tinybvh_min( settings.capacity, count - submitted );
			for (uint32_t i = 0; i < n; i++)
			{
				const Ray& r = in[submitted + i];
				GPURay& g = sl.rays[i];
				g.O = r.O, g.tmax = r.hit.t, g.D = r.D, g.mask = r.mask;
			}
			sl.first = submitted;
			Launch( head, n, anyHit, submitted ); // the hook sees the index in the caller's array
			submitted += n, head = (head + 1) % slotCount, inFlight++;
		}
		Slot& sl = slot[tail];
		Wait( tail );
		if (anyHit) memcpy( occluded + sl.first, sl.occluded, sl.count );
		else for (uint32_t i = 0; i < sl.count; i++)
		{
			const GPUHit& h = sl.hits[i];
			Ray& r = out[sl.first + i];
			if (h.t < r.hit.t) r.hit.t = h.t, r.hit.u = h.u, r.hit.v = h.v, r.SetHitPrim( h.prim );
		}
		finished += sl.count, tail = (tail + 1) % slotCount, inFlight--;
	}
}

void GPUTracer::IntersectBatch( Ray* rays, const uint32_t count )
{
	BVH_FATAL_ERROR_IF( !slotCount, "GPUTracer::IntersectBatch( .. ), call Init first." );
	for (uint32_t s = 0; s < slotCount; s++) BVH_FATAL_ERROR_IF( slot[s].done, "GPUTracer::IntersectBatch( .. ), a slot is in flight." );
	Batch( rays, rays, count, nullptr );
}

void GPUTracer::IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded )
{
	BVH_FATAL_ERROR_IF( !slotCount, "GPUTracer::IsOccludedBatch( .. ), call Init first." );
	for (uint32_t s = 0; s < slotCount; s++) BVH_FATAL_ERROR_IF( slot[s].done, "GPUTracer::IsOccludedBatch( .. ), a slot is in flight." );
	Batch( rays, nullptr, count, occluded );
}

} // namespace tinybvh

#endif // TINYBVH_IMPLEMENTATION
