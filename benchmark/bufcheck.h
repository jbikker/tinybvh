// BUFCHECK: the read speed of one OpenCL buffer, from a load-only pass (16 bytes per
// work-item, median of 5 timed launches after a warm-up). MEMCHECK reads only the rays, so a node or triangle buffer
// in slow memory passes it. Call it once per buffer a timed set reads, before the timings.
// Prints "BUFCHECK <name>: <MB> MB at <GB/s> GB/s", and a WARNING below minGBs: then the timings are not valid.
// Needs tiny_ocl.h's context and its profiling queue.
#pragma once
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <vector>

namespace bufcheck
{
static constexpr size_t MIN_BYTES = 1 << 20; // smaller buffers: launch time dominates, the speed says nothing
static double g_ms = 0; // wall time of all speed passes, for Summary
static int g_count = 0, g_warnings = 0;

// GB/s; 0 for an empty buffer, -1 on an OpenCL error
inline double Speed( cl_mem m )
{
	const auto t0 = std::chrono::steady_clock::now();
	static cl_kernel k = 0;
	static cl_mem out = 0;
	cl_int err = CL_SUCCESS;
	if (!k)
	{
		const char* src = "kernel void bufcheck( global const uint4* a, global uint* out, const uint n ) { const uint i = get_global_id( 0 ); "
			"if (i < n) { const uint4 v = a[i]; if ((v.x ^ v.y ^ v.z ^ v.w) == 0x9e3779b9u && v.x == 0x12345678u) out[0] = i; } }";
		cl_device_id dev = tinyocl::Kernel::GetDeviceID();
		cl_program prog = clCreateProgramWithSource( tinyocl::Kernel::GetContext(), 1, &src, 0, &err );
		if (err != CL_SUCCESS || clBuildProgram( prog, 1, &dev, "", 0, 0 ) != CL_SUCCESS) return -1;
		k = clCreateKernel( prog, "bufcheck", &err );
		out = clCreateBuffer( tinyocl::Kernel::GetContext(), CL_MEM_READ_WRITE, 16, 0, &err );
		if (!k || !out) { k = 0; return -1; }
	}
	size_t bytes = 0;
	if (clGetMemObjectInfo( m, CL_MEM_SIZE, sizeof( bytes ), &bytes, 0 ) != CL_SUCCESS) return -1;
	const cl_uint n = (cl_uint)(bytes / 16);
	if (!n) return 0;
	clSetKernelArg( k, 0, sizeof( cl_mem ), &m ), clSetKernelArg( k, 1, sizeof( cl_mem ), &out ), clSetKernelArg( k, 2, sizeof( cl_uint ), &n );
	const size_t local = 64, global = ((size_t)n + 63) / 64 * 64;
	std::vector<double> t;
	for (int i = 0; i < 6; i++)
	{
		cl_event ev;
		if (clEnqueueNDRangeKernel( tinyocl::Kernel::GetQueue(), k, 1, 0, &global, &local, 0, 0, &ev ) != CL_SUCCESS) return -1;
		clWaitForEvents( 1, &ev );
		cl_ulong s0 = 0, s1 = 0;
		clGetEventProfilingInfo( ev, CL_PROFILING_COMMAND_START, sizeof( s0 ), &s0, 0 );
		clGetEventProfilingInfo( ev, CL_PROFILING_COMMAND_END, sizeof( s1 ), &s1, 0 );
		clReleaseEvent( ev );
		if (i) t.push_back( (s1 - s0) * 1e-6 );
	}
	std::sort( t.begin(), t.end() );
	g_count++, g_ms += std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - t0 ).count();
	return n * 16.0 / (t[t.size() / 2] * 1e6);
}

// prints the BUFCHECK line (and a WARNING); false when the buffer reads below minGBs
inline bool Check( const char* name, cl_mem m, const double minGBs = 30 )
{
	if (!m) return true;
	size_t bytes = 0;
	clGetMemObjectInfo( m, CL_MEM_SIZE, sizeof( bytes ), &bytes, 0 );
	const double mb = bytes / 1048576.0;
	bool ok = true;
	if (bytes < MIN_BYTES) printf( "BUFCHECK %s: %.2f MB, not checked (under 1 MB)\n", name, mb );
	else
	{
		const double gbs = Speed( m );
		printf( "BUFCHECK %s: %.2f MB at %.0f GB/s\n", name, mb, gbs );
		if (gbs < minGBs) ok = false, g_warnings++, printf( "WARNING %s: buffer reads at %.0f GB/s, below %.0f: it is in slow memory and timings that read it are not valid\n", name, gbs, minGBs );
	}
	fflush( stdout );
	return ok;
}

// one line: buffers timed, warnings, and the cost of the speed passes
inline void Summary( const char* label )
{
	printf( "BUFCHECK %s: %d buffers timed, %d warnings, %.1f ms\n", label, g_count, g_warnings, g_ms );
	fflush( stdout );
}
} // namespace bufcheck
