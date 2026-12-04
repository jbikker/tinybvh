#include "headers.h"

#ifdef ENABLE_OPENCL
#define TINY_OCL_IMPLEMENTATION
#include "tiny_ocl.h"
tinyocl::Kernel* kernel_nearest = nullptr;
tinyocl::Kernel* kernel_any = nullptr;
tinyocl::Kernel* gpu4way_kernel = nullptr;
tinyocl::Kernel* gpu4way_kernel_any = nullptr;
tinyocl::Kernel* amd4way_kernel = nullptr;
tinyocl::Kernel* amd4way_kernel_any = nullptr;
tinyocl::Kernel* amd8way_kernel = nullptr;
tinyocl::Kernel* amd8way_kernel_any = nullptr;
tinyocl::Kernel* cwbvh_kernel = nullptr;
tinyocl::Kernel* cwbvh_kernel_any = nullptr;
#endif

FILE* csv = 0;

void PrintHeader()
{
	// open csv file for appending
	csv = fopen( "benchmark_results.csv", "a" );

	// report TinyBVH version
	int major = TINY_BVH_VERSION_MAJOR;
	int minor = TINY_BVH_VERSION_MINOR;
	int sub = TINY_BVH_VERSION_SUB;
	printf( "TINY_BVH BENCHMARK TOOL\n" );
	printf( "library version: %i.%i.%i performance statistics ", major, minor, sub );
	if (csv) fprintf( csv, "\ntinybvh,v %i.%i.%i\n", major, minor, sub );
	std::time_t time = std::time({});
	char buffer[128];
    std::strftime( std::data( buffer ), 128, "%a %b %d %H:%M:%S %Y", std::gmtime( &time ) );
	if (csv) fprintf( csv, "%s\n", buffer );
	if (csv) fflush( csv );

	// determine compiler
#ifdef _MSC_VER
	printf( "(MSVC %i build)\n", _MSC_VER );
	if (csv) fprintf( csv, "compiler:,msc,v %i\n", _MSC_VER );
#elif defined __EMSCRIPTEN__
	// EMSCRIPTEN needs to be before clang or gcc
	printf( "(emcc %i.%i build)\n", __EMSCRIPTEN_major__, __EMSCRIPTEN_minor__ );
	if (csv) fprintf( csv, "compiler:,emcc,v %i.%i\n", __EMSCRIPTEN_major__, __EMSCRIPTEN_minor__ );
#elif defined __clang__
	printf( "(clang %i.%i build)\n", __clang_major__, __clang_minor__ );
	if (csv) fprintf( csv, "compiler:,clang,v %i.%i\n", __clang_major__, __clang_minor__ );
#elif defined __GNUC__
	printf( "(gcc %i.%i build)\n", __GNUC__, __GNUC_MINOR__ );
	if (csv) fprintf( csv, "compiler:,gcc,v %i.%i\n", __GNUC__, __GNUC_MINOR__ );
#else
	printf( "\n" );
#endif

	// determine what CPU is running the tests.
#if (defined(__x86_64__) || defined(_M_X64)) && (defined (_WIN32) || defined(__GNUC__))
	char model[64]{};
	for (unsigned i = 0; i < 3; ++i)
	{
	#ifdef _WIN32
		__cpuidex( (int*)(model + i * 16), i + 0x80000002, 0 );
	#elif defined(__GNUC__)
		__get_cpuid( i + 0x80000002,
			(unsigned*)model + i * 4 + 0, (unsigned*)model + i * 4 + 1,
			(unsigned*)model + i * 4 + 2, (unsigned*)model + i * 4 + 3 );
	#endif
	}
	printf( "running on %s\n", model );
	if (csv) fprintf( csv, "cpu:,%s\n", model );
#endif
	printf( "----------------------------------------------------------------\n" );
	if (csv) fflush( csv );
}

#ifdef ENABLE_OPENCL
// tom-009: with BENCH_ISA set, print VGPR, SGPR, VGPR spill and scratch (private segment) counts of every kernel in a
// program, from the AMD code object metadata (msgpack) in the program binary; other vendors print nothing.
static uint32_t MsgpackUint( const uint8_t* p )
{
	if (p[0] < 0x80) return p[0];
	if (p[0] == 0xcc) return p[1];
	if (p[0] == 0xcd) return (p[1] << 8) | p[2];
	if (p[0] == 0xce) return ((uint32_t)p[1] << 24) | (p[2] << 16) | (p[3] << 8) | p[4];
	return ~0u;
}
void PrintKernelResources( tinyocl::Kernel* k, const char* label )
{
	if (!getenv( "BENCH_ISA" ) || !k) return;
	size_t size = 0;
	clGetProgramInfo( k->GetProgram(), CL_PROGRAM_BINARY_SIZES, sizeof( size ), &size, 0 );
	if (size == 0) return;
	std::vector<uint8_t> bin( size + 64 );
	uint8_t* ptr = bin.data();
	clGetProgramInfo( k->GetProgram(), CL_PROGRAM_BINARIES, sizeof( ptr ), &ptr, 0 );
	if (size > 2 && bin[0] == '/' && bin[1] == '/')
	{
		// NVIDIA (tom-013): the binary is PTX text. Build it again with -cl-nv-verbose: the driver's ptxas then logs
		// registers, spill stores and local memory (lmem, the private stack) per kernel. The PTX goes to cache/.
		cl_context ctx; cl_device_id dev;
		clGetProgramInfo( k->GetProgram(), CL_PROGRAM_CONTEXT, sizeof( ctx ), &ctx, 0 );
		clGetProgramInfo( k->GetProgram(), CL_PROGRAM_DEVICES, sizeof( dev ), &dev, 0 );
		char ptxName[256];
		snprintf( ptxName, sizeof( ptxName ), "cache/%s.ptx", label );
		if (FILE* f = fopen( ptxName, "wb" )) fwrite( bin.data(), 1, size, f ), fclose( f );
		const unsigned char* b = bin.data();
		cl_int status, err;
		cl_program p = clCreateProgramWithBinary( ctx, 1, &dev, &size, &b, &status, &err );
		if (err != CL_SUCCESS) { printf( "isa %s: clCreateProgramWithBinary failed (%d)\n", label, err ); return; }
		clBuildProgram( p, 1, &dev, "-cl-nv-verbose", 0, 0 );
		size_t logSize = 0;
		clGetProgramBuildInfo( p, dev, CL_PROGRAM_BUILD_LOG, 0, 0, &logSize );
		std::string log( logSize, 0 );
		clGetProgramBuildInfo( p, dev, CL_PROGRAM_BUILD_LOG, logSize, log.data(), 0 );
		clReleaseProgram( p );
		printf( "isa %s (ptxas log, PTX in %s):\n%s\n", label, ptxName, log.c_str() );
		fflush( stdout );
		return;
	}
	auto find =[&]( const char* key, size_t from ) -> size_t {
		const size_t n = strlen( key );
		for (size_t i = from; i + n + 6 < size; i++) if (bin[i] == (0xa0 | n) && !memcmp( &bin[i + 1], key, n )) return i + 1 + n;
		return size;
	};
	// each kernel map holds .symbol "<name>.kd"; keys are sorted: .private_segment_fixed_size and .sgpr_count come
	// before .symbol, .vgpr_count and .vgpr_spill_count after it
	auto lastBefore = [&]( const char* key, size_t from, size_t to ) -> uint32_t {
		size_t best = size;
		for (size_t at = find( key, from ); at < to; at = find( key, at )) best = at;
		return best < size ? MsgpackUint( &bin[best] ) : ~0u;
	};
	auto firstAfter = [&]( const char* key, size_t from, size_t to ) -> uint32_t {
		const size_t at = find( key, from );
		return at < to ? MsgpackUint( &bin[at] ) : ~0u;
	};
	size_t prevSymbol = 0;
	for (size_t pos = find( ".symbol", 0 ); pos < size; prevSymbol = pos, pos = find( ".symbol", pos ))
	{
		const uint8_t* s = &bin[pos];
		const bool fix = (s[0] & 0xe0) == 0xa0;
		const uint32_t len = fix ? (s[0] & 31) : s[0] == 0xd9 ? s[1] : 0;
		const std::string name( (const char*)s + (fix ? 1 : 2), len );
		const size_t nextSymbol = find( ".symbol", pos );
		printf( "isa %s %s: vgpr %u sgpr %u vgpr spill %u scratch %u bytes\n", label, name.c_str(),
			firstAfter( ".vgpr_count", pos, nextSymbol ), lastBefore( ".sgpr_count", prevSymbol, pos ),
			firstAfter( ".vgpr_spill_count", pos, nextSymbol ), lastBefore( ".private_segment_fixed_size", prevSymbol, pos ) );
	}
	fflush( stdout );
}
#endif

bool InitOpenCL( const char* gpuVendor )
{
	static bool clInitialized = false;
	if (clInitialized) return true;
#ifdef ENABLE_OPENCL
	// pick the GPU first: creating a kernel would start OpenCL on the default one
	if (!Kernel::InitCL( gpuVendor )) return false;
	// load and compile the OpenCL kernel code
	// packed entry points: 32-byte rays in, 16-byte hits (or an occlusion word) out
	kernel_nearest = new tinyocl::Kernel( "kernels/traverse.cl", "batch_nearest_packed" );
	kernel_any = new tinyocl::Kernel( "kernels/traverse.cl", "batch_any_packed" );
	gpu4way_kernel = new tinyocl::Kernel( "kernels/traverse.cl", "batch_gpu4way_packed" );
	gpu4way_kernel_any = new tinyocl::Kernel( "kernels/traverse.cl", "batch_gpu4way_any_packed" );
	cwbvh_kernel = new tinyocl::Kernel( "kernels/traverse.cl", "batch_cwbvh_packed" );
	cwbvh_kernel_any = new tinyocl::Kernel( "kernels/traverse.cl", "batch_cwbvh_any_packed" );
	PrintKernelResources( kernel_nearest, "traverse.cl" );
	printf( "----------------------------------------------------------------\n" );
	if (csv)
	{
		if (Kernel::isAMD) fprintf( csv, "gpu:,AMD\n" );
		else if (Kernel::isIntel) fprintf( csv, "gpu:,INTEL\n" );
		else if (Kernel::isNVidia) fprintf( csv, "gpu:,NVIDIA\n" );
		else if (Kernel::isApple) fprintf( csv, "gpu:,APPLE\n" );
		else fprintf( csv, "gpu:,UNKOWN\n" );	
		fflush( csv );
	}
	clInitialized = true;
	return true;
#else
	if (csv) fflush( csv );
	return false;
#endif
}