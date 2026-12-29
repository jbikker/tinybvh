/*
The MIT License (MIT)

Copyright (c) 2024-2026, Jacco Bikker / Breda University of Applied Sciences.

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
THE SOFTWARE.
*/

// Aug 31, '26: version 0.3.4 : Dead code removal; include and version fixes.
// Aug 31, '26: version 0.3.3 : Interop detection, buffer cleanup, leak fixes.
// Aug 29, '26: version 0.3.2 : Device query and teardown fixes.
// Aug 29, '26: version 0.3.1 : Stability fixes; synced aligned alloc with tinybvh.
// Jun 07, '26: version 0.3.0 : Upgraded to latest OpenCL version.
// Mar 03, '25: version 0.2.0 : MacOS support, by wuyakuma.
// Nov 18, '24: version 0.1.1 : Added custom alloc/free.
// Nov 15, '24: version 0.1.0 : Accidentally started another tiny lib.

//
// Use this in *one* .c or .cpp
//   #define TINY_OCL_IMPLEMENTATION
//   #include "tiny_ocl.h"
// To enable OpenGL interop, define TINY_OCL_GLINTEROP before the include:
//   #define TINY_OCL_GLINTEROP
//   #define TINY_OCL_IMPLEMENTATION
//   #include "tiny_ocl.h"
//

#ifndef TINY_OCL_H_
#define TINY_OCL_H_

#ifndef CL_TARGET_OPENCL_VERSION
// note: valid values are 100, 110, 120, 200, 210, 220 and 300.
#define CL_TARGET_OPENCL_VERSION 300
#endif
#if CL_TARGET_OPENCL_VERSION < 200
// tiny_ocl uses clCreateCommandQueueWithProperties.
#error "tiny_ocl requires CL_TARGET_OPENCL_VERSION >= 200."
#endif
#ifdef __APPLE__
#include <OpenCL/cl.h>  // use with -framework OpenCL
#elif __unix__
#include <CL/cl.h>
#else
#include <cl.h>
#endif
#include <string>
#include <vector>
#include <stdlib.h> // for posix_memalign / free
#include <stdint.h> // for SIZE_MAX
#ifdef _WIN32 // MSVC / MinGW / clang-cl: _aligned_malloc lives here.
#include <malloc.h>
#endif

// aligned memory allocation
#if defined(TINYOCL_ALIGNED_ALLOC) != defined(TINYOCL_ALIGNED_FREE)
#error "Define both TINYOCL_ALIGNED_ALLOC and TINYOCL_ALIGNED_FREE, or neither."
#endif
#ifndef ALIGNED
#ifdef _MSC_VER
#define ALIGNED( x ) __declspec( align( x ) )
#else
#define ALIGNED( x ) __attribute__( ( aligned( x ) ) )
#endif
#endif
#define TINYOCL_ALIGNED( x ) ALIGNED( x ) // prefixed alias; 'ALIGNED' may collide.
namespace tinyocl {
// Round 'x' up to a multiple of 'alignment', which must be a power of two.
inline size_t make_multiple_of( size_t x, size_t alignment )
{
	if (x > SIZE_MAX - (alignment - 1)) return 0; // would overflow
	return (x + (alignment - 1)) & ~(alignment - 1);
}
inline void* malloc64( size_t size, void* = nullptr )
{
	if (size == 0) return nullptr;
	size = make_multiple_of( size, 64 );
	if (size == 0) return nullptr; // overflowed in make_multiple_of
#ifdef TINYOCL_ALIGNED_ALLOC
	return TINYOCL_ALIGNED_ALLOC( 64, size );
#elif defined _WIN32 // MSVC / MinGW / clang-cl: the CRT provides _aligned_malloc.
	return _aligned_malloc( size, 64 );
#else // Linux, Apple, Android, Emscripten, other Unices; 32-bit and 64-bit.
	// posix_memalign rather than C11 aligned_alloc: the latter isn't declared by
	// glibc < 2.27 in strict C++ mode and is macOS 10.15+ / iOS 13+ only.
	void* ptr = nullptr;
	return posix_memalign( &ptr, 64, size ) == 0 ? ptr : nullptr;
#endif
}
inline void free64( void* ptr, void* = nullptr )
{
#ifdef TINYOCL_ALIGNED_FREE
	TINYOCL_ALIGNED_FREE( ptr );
#elif defined _WIN32
	_aligned_free( ptr );
#else
	free( ptr );
#endif
}
}; // namespace tinyocl

namespace tinyocl {

// Math classes
struct oclint2
{
	int x, y; oclint2() = default;
	oclint2( const int a, const int b ) : x( a ), y( b ) {}
	oclint2( const int a ) : x( a ), y( a ) {}
};
struct oclvec3 { float x, y, z; };

// ============================================================================
//
//        T I N Y _ O C L   I N T E R F A C E
//
// ============================================================================

// OpenCL context
// *Only!* in case you want to override the default memory allocator used by
// tinyocl::Buffer: call OpenCL::CreateInstance with OpenCLContext fields describing
// your allocator and deallocator, before using any tinyocl functionality.
// In all other cases, the first use of tinyocl (creating a buffer, loading a
// kernel) will take care of this for you transparently.
struct OpenCLContext
{
	void* (*malloc)(size_t size, void* userdata) = malloc64;
	void (*free)(void* ptr, void* userdata) = free64;
	void* userdata = nullptr;
};
class OpenCL
{
public:
	OpenCL( OpenCLContext ctx = {} ) : context( ctx ) { ocl = this; }
	OpenCLContext context;
	void* AlignedAlloc( size_t size );
	void AlignedFree( void* ptr );
	static void CreateInstance( OpenCLContext ctx ) { ocl = new OpenCL( ctx ); }
	static OpenCL* GetInstance() { return ocl; }
	inline static OpenCL* ocl = 0;
};

// The CWBVH kernels' node argument for a raw buffer of the given size (kernels/traverse_cwbvh.cl, CWBVH_TEX): on NVIDIA
// a new image1d_buffer_t view of it, which the caller releases; elsewhere the buffer itself. Buffer::CWBVHNodes does
// the same for a Buffer and keeps the view.
cl_mem CWBVHNodeView( cl_mem buffer, size_t bytes );

// OpenCL buffer
class Buffer
{
public:
	enum { DEFAULT = 0, TEXTURE = 8, TARGET = 16, READONLY = 1, WRITEONLY = 2, DEVICEONLY = 4 };
	// constructor / destructor
	Buffer() = default;
	Buffer( unsigned int N, void* ptr = 0, unsigned int t = DEFAULT );
	~Buffer();
	Buffer( const Buffer& ) = delete;
	Buffer& operator=( const Buffer& ) = delete;
	cl_mem* GetDevicePtr() { return &deviceBuffer; }
	unsigned int* GetHostPtr();
	void CopyToDevice( const bool blocking = true );
	void CopyToDevice( const int offset, const int size, const bool blocking = true );
	void CopyToDevice2( bool blocking, cl_event* e = 0, const size_t s = 0 );
	void CopyFromDevice( const bool blocking = true );
	void CopyFromDevice( const int offset, const int size, const bool blocking = true );
	void CopyTo( Buffer* buffer );
	void Clear();
	// An image1d_buffer_t view of the buffer (CL_RGBA, CL_UNSIGNED_INT32: one texel per 16 bytes), made on first use
	// and released with the buffer. CWBVHNodes: what the CWBVH kernels take as their node argument, the view on NVIDIA
	// and the buffer elsewhere (kernels/traverse_cwbvh.cl, CWBVH_TEX).
	cl_mem* ImageView();
	cl_mem* CWBVHNodes();
private:
	// data members
public:
	// note: all members are initialized here; a default-constructed Buffer used
	// to leave size/type/ownData indeterminate, which the destructor then read.
	unsigned int* hostBuffer = 0;
	cl_mem deviceBuffer = 0, imageView = 0;
	unsigned int type = DEFAULT, size = 0 /* in bytes */, textureID = 0;
	bool ownData = false;
};

// OpenCL kernel
class Kernel
{
	friend class Buffer;
public:
	// constructor / destructor
	Kernel( const char* file, const char* entryPoint, const char* defines = 0 );
	Kernel( cl_program& existingProgram, char* entryPoint );
	~Kernel();
	Kernel( const Kernel& ) = delete;
	Kernel& operator=( const Kernel& ) = delete;
	// get / set
	cl_kernel& GetKernel() { return kernel; }
	cl_program& GetProgram() { return program; }
	static cl_command_queue& GetQueue() { return queue; }
	static cl_command_queue& GetQueue2() { return queue2; }
	static cl_context& GetContext() { return context; }
	static cl_device_id& GetDevice() { return device; }
	// The text of a cl file with the files it includes pasted in, for clCreateProgramWithSource. The constructor uses it too.
	static std::string ReadSource( const char* file );
	// run methods
#if 1
	void Run( cl_event* eventToWaitFor = 0, cl_event* eventToSet = 0 );
	void Run( cl_mem* buffers, const int count = 1, cl_event* eventToWaitFor = 0, cl_event* eventToSet = 0, cl_event* acq = 0, cl_event* rel = 0 );
	void Run( Buffer* buffer, const oclint2 localSize = oclint2( 32, 2 ), cl_event* eventToWaitFor = 0, cl_event* eventToSet = 0, cl_event* acq = 0, cl_event* rel = 0 );
	void Run( Buffer* buffer, const int count = 1, cl_event* eventToWaitFor = 0, cl_event* eventToSet = 0, cl_event* acq = 0, cl_event* rel = 0 );
#endif
	void Run( const size_t count, const size_t localSize = 0, cl_event* eventToWaitFor = 0, cl_event* eventToSet = 0 );
	void Run2D( const oclint2 count, const oclint2 lsize = 0, cl_event* eventToWaitFor = 0, cl_event* eventToSet = 0 );
	// Argument passing with template trickery; up to 20 arguments in a single call;
	// each argument may be of any of the supported types. Approach borrowed from NVIDIA/CUDA.
#define T_ typename
	template<T_ A> void SetArguments( A a ) { InitArgs(); SetArgument( 0, a ); }
	template<T_ A, T_ B> void SetArguments( A a, B b ) { InitArgs(); S( 0, a ); S( 1, b ); }
	template<T_ A, T_ B, T_ C> void SetArguments( A a, B b, C c ) { InitArgs(); S( 0, a ); S( 1, b ); S( 2, c ); }
	template<T_ A, T_ B, T_ C, T_ D> void SetArguments( A a, B b, C c, D d ) { InitArgs(); S( 0, a ); S( 1, b ); S( 2, c ); S( 3, d ); }
	template<T_ A, T_ B, T_ C, T_ D, T_ E> void SetArguments( A a, B b, C c, D d, E e ) { InitArgs(); S( 0, a ); S( 1, b ); S( 2, c ); S( 3, d ); S( 4, e ); }
	template<T_ A, T_ B, T_ C, T_ D, T_ E, T_ F> void SetArguments( A a, B b, C c, D d, E e, F f )
	{
		InitArgs(); S( 0, a ); S( 1, b ); S( 2, c ); S( 3, d ); S( 4, e ); S( 5, f );
	}
	template<T_ A, T_ B, T_ C, T_ D, T_ E, T_ F, T_ G> void SetArguments( A a, B b, C c, D d, E e, F f, G g )
	{
		InitArgs(); S( 0, a ); S( 1, b ); S( 2, c ); S( 3, d ); S( 4, e ); S( 5, f ); S( 6, g );
	}
	template<T_ A, T_ B, T_ C, T_ D, T_ E, T_ F, T_ G, T_ H> void SetArguments( A a, B b, C c, D d, E e, F f, G g, H h )
	{
		InitArgs(); S( 0, a ); S( 1, b ); S( 2, c ); S( 3, d ); S( 4, e ); S( 5, f ); S( 6, g ); S( 7, h );
	}
	template<T_ A, T_ B, T_ C, T_ D, T_ E, T_ F, T_ G, T_ H, T_ I> void SetArguments( A a, B b, C c, D d, E e, F f, G g, H h, I i )
	{
		InitArgs(); S( 0, a ); S( 1, b ); S( 2, c ); S( 3, d ); S( 4, e ); S( 5, f ); S( 6, g ); S( 7, h ); S( 8, i );
	}
	template<T_ A, T_ B, T_ C, T_ D, T_ E, T_ F, T_ G, T_ H, T_ I, T_ J>
	void SetArguments( A a, B b, C c, D d, E e, F f, G g, H h, I i, J j )
	{
		InitArgs();
		S( 0, a ); S( 1, b ); S( 2, c ); S( 3, d ); S( 4, e );
		S( 5, f ); S( 6, g ); S( 7, h ); S( 8, i ); S( 9, j );
	}
	template<T_ A, T_ B, T_ C, T_ D, T_ E, T_ F, T_ G, T_ H, T_ I, T_ J, T_ K>
	void SetArguments( A a, B b, C c, D d, E e, F f, G g, H h, I i, J j, K k )
	{
		InitArgs();
		S( 0, a ); S( 1, b ); S( 2, c ); S( 3, d ); S( 4, e ); S( 5, f );
		S( 6, g ); S( 7, h ); S( 8, i ); S( 9, j ); S( 10, k );
	}
	template<T_ A, T_ B, T_ C, T_ D, T_ E, T_ F, T_ G, T_ H, T_ I, T_ J, T_ K, T_ L>
	void SetArguments( A a, B b, C c, D d, E e, F f, G g, H h, I i, J j, K k, L l )
	{
		InitArgs();
		S( 0, a ); S( 1, b ); S( 2, c ); S( 3, d ); S( 4, e ); S( 5, f );
		S( 6, g ); S( 7, h ); S( 8, i ); S( 9, j ); S( 10, k ); S( 11, l );
	}
	template<T_ A, T_ B, T_ C, T_ D, T_ E, T_ F, T_ G, T_ H, T_ I, T_ J, T_ K, T_ L, T_ M>
	void SetArguments( A a, B b, C c, D d, E e, F f, G g, H h, I i, J j, K k, L l, M m )
	{
		InitArgs();
		S( 0, a ); S( 1, b ); S( 2, c ); S( 3, d ); S( 4, e ); S( 5, f ); S( 6, g );
		S( 7, h ); S( 8, i ); S( 9, j ); S( 10, k ); S( 11, l ); S( 12, m );
	}
	template<T_ A, T_ B, T_ C, T_ D, T_ E, T_ F, T_ G, T_ H, T_ I, T_ J, T_ K, T_ L, T_ M, T_ N>
	void SetArguments( A a, B b, C c, D d, E e, F f, G g, H h, I i, J j, K k, L l, M m, N n )
	{
		InitArgs();
		S( 0, a ); S( 1, b ); S( 2, c ); S( 3, d ); S( 4, e ); S( 5, f ); S( 6, g );
		S( 7, h ); S( 8, i ); S( 9, j ); S( 10, k ); S( 11, l ); S( 12, m ), S( 13, n );
	}
	template<T_ A, T_ B, T_ C, T_ D, T_ E, T_ F, T_ G, T_ H, T_ I, T_ J, T_ K, T_ L, T_ M, T_ N, T_ O>
	void SetArguments( A a, B b, C c, D d, E e, F f, G g, H h, I i, J j, K k, L l, M m, N n, O o )
	{
		InitArgs();
		S( 0, a ); S( 1, b ); S( 2, c ); S( 3, d ); S( 4, e ); S( 5, f ); S( 6, g ); S( 7, h );
		S( 8, i ); S( 9, j ); S( 10, k ); S( 11, l ); S( 12, m ), S( 13, n ); S( 14, o );
	}
	template<T_ A, T_ B, T_ C, T_ D, T_ E, T_ F, T_ G, T_ H, T_ I, T_ J, T_ K, T_ L, T_ M, T_ N, T_ O, T_ P>
	void SetArguments( A a, B b, C c, D d, E e, F f, G g, H h, I i, J j, K k, L l, M m, N n, O o, P p )
	{
		InitArgs();
		S( 0, a ); S( 1, b ); S( 2, c ); S( 3, d ); S( 4, e ); S( 5, f ); S( 6, g ); S( 7, h );
		S( 8, i ); S( 9, j ); S( 10, k ); S( 11, l ); S( 12, m ), S( 13, n ); S( 14, o ), S( 15, p );
	}
	template<T_ A, T_ B, T_ C, T_ D, T_ E, T_ F, T_ G, T_ H, T_ I, T_ J, T_ K, T_ L, T_ M, T_ N, T_ O, T_ P, T_ Q>
	void SetArguments( A a, B b, C c, D d, E e, F f, G g, H h, I i, J j, K k, L l, M m, N n, O o, P p, Q q )
	{
		InitArgs();
		S( 0, a ); S( 1, b ); S( 2, c ); S( 3, d ); S( 4, e ); S( 5, f ); S( 6, g ); S( 7, h );
		S( 8, i ); S( 9, j ); S( 10, k ); S( 11, l ); S( 12, m ), S( 13, n ); S( 14, o ), S( 15, p );
		S( 16, q );
	}
	template<T_ A, T_ B, T_ C, T_ D, T_ E, T_ F, T_ G, T_ H, T_ I, T_ J, T_ K, T_ L, T_ M, T_ N, T_ O, T_ P, T_ Q, T_ R>
	void SetArguments( A a, B b, C c, D d, E e, F f, G g, H h, I i, J j, K k, L l, M m, N n, O o, P p, Q q, R r )
	{
		InitArgs();
		S( 0, a ); S( 1, b ); S( 2, c ); S( 3, d ); S( 4, e ); S( 5, f ); S( 6, g ); S( 7, h );
		S( 8, i ); S( 9, j ); S( 10, k ); S( 11, l ); S( 12, m ), S( 13, n ); S( 14, o ), S( 15, p );
		S( 16, q ), S( 17, r );
	}
	template<T_ A, T_ B, T_ C, T_ D, T_ E, T_ F, T_ G, T_ H, T_ I, T_ J, T_ K, T_ L, T_ M, T_ N, T_ O, T_ P, T_ Q, T_ R, T_ T>
	void SetArguments( A a, B b, C c, D d, E e, F f, G g, H h, I i, J j, K k, L l, M m, N n, O o, P p, Q q, R r, T t )
	{
		InitArgs();
		S( 0, a ); S( 1, b ); S( 2, c ); S( 3, d ); S( 4, e ); S( 5, f ); S( 6, g ); S( 7, h );
		S( 8, i ); S( 9, j ); S( 10, k ); S( 11, l ); S( 12, m ), S( 13, n ); S( 14, o ), S( 15, p );
		S( 16, q ), S( 17, r ), S( 18, t );
	}
	template<T_ A, T_ B, T_ C, T_ D, T_ E, T_ F, T_ G, T_ H, T_ I, T_ J, T_ K, T_ L, T_ M, T_ N, T_ O, T_ P, T_ Q, T_ R, T_ T, T_ U>
	void SetArguments( A a, B b, C c, D d, E e, F f, G g, H h, I i, J j, K k, L l, M m, N n, O o, P p, Q q, R r, T t, U u )
	{
		InitArgs();
		S( 0, a ); S( 1, b ); S( 2, c ); S( 3, d ); S( 4, e ); S( 5, f ); S( 6, g ); S( 7, h );
		S( 8, i ); S( 9, j ); S( 10, k ); S( 11, l ); S( 12, m ), S( 13, n ); S( 14, o ), S( 15, p );
		S( 16, q ), S( 17, r ), S( 18, t ), S( 19, u );
	}
	template<T_ A, T_ B, T_ C, T_ D, T_ E, T_ F, T_ G, T_ H, T_ I, T_ J, T_ K, T_ L, T_ M, T_ N, T_ O, T_ P, T_ Q, T_ R, T_ T, T_ U, T_ V>
	void SetArguments( A a, B b, C c, D d, E e, F f, G g, H h, I i, J j, K k, L l, M m, N n, O o, P p, Q q, R r, T t, U u, V v )
	{
		InitArgs();
		S( 0, a ); S( 1, b ); S( 2, c ); S( 3, d ); S( 4, e ); S( 5, f ); S( 6, g ); S( 7, h );
		S( 8, i ); S( 9, j ); S( 10, k ); S( 11, l ); S( 12, m ), S( 13, n ); S( 14, o ), S( 15, p );
		S( 16, q ), S( 17, r ), S( 18, t ), S( 19, u ), S( 20, v );
	}
	template<T_ A, T_ B, T_ C, T_ D, T_ E, T_ F, T_ G, T_ H, T_ I, T_ J, T_ K, T_ L, T_ M, T_ N, T_ O, T_ P, T_ Q, T_ R, T_ T, T_ U, T_ V, T_ W>
	void SetArguments( A a, B b, C c, D d, E e, F f, G g, H h, I i, J j, K k, L l, M m, N n, O o, P p, Q q, R r, T t, U u, V v, W w )
	{
		InitArgs();
		S( 0, a ); S( 1, b ); S( 2, c ); S( 3, d ); S( 4, e ); S( 5, f ); S( 6, g ); S( 7, h );
		S( 8, i ); S( 9, j ); S( 10, k ); S( 11, l ); S( 12, m ), S( 13, n ); S( 14, o ), S( 15, p );
		S( 16, q ), S( 17, r ), S( 18, t ), S( 19, u ), S( 20, v ), S( 21, w );
	}
	template<T_ A, T_ B, T_ C, T_ D, T_ E, T_ F, T_ G, T_ H, T_ I, T_ J, T_ K, T_ L, T_ M, T_ N, T_ O, T_ P, T_ Q, T_ R, T_ T, T_ U, T_ V, T_ W, T_ X>
	void SetArguments( A a, B b, C c, D d, E e, F f, G g, H h, I i, J j, K k, L l, M m, N n, O o, P p, Q q, R r, T t, U u, V v, W w, X x )
	{
		InitArgs();
		S( 0, a ); S( 1, b ); S( 2, c ); S( 3, d ); S( 4, e ); S( 5, f ); S( 6, g ); S( 7, h );
		S( 8, i ); S( 9, j ); S( 10, k ); S( 11, l ); S( 12, m ), S( 13, n ); S( 14, o ), S( 15, p );
		S( 16, q ), S( 17, r ), S( 18, t ), S( 19, u ), S( 20, v ), S( 21, w ), S( 22, x );
	}
	template<T_ A, T_ B, T_ C, T_ D, T_ E, T_ F, T_ G, T_ H, T_ I, T_ J, T_ K, T_ L, T_ M, T_ N, T_ O, T_ P, T_ Q, T_ R, T_ T, T_ U, T_ V, T_ W, T_ X, T_ Y>
	void SetArguments( A a, B b, C c, D d, E e, F f, G g, H h, I i, J j, K k, L l, M m, N n, O o, P p, Q q, R r, T t, U u, V v, W w, X x, Y y )
	{
		InitArgs();
		S( 0, a ); S( 1, b ); S( 2, c ); S( 3, d ); S( 4, e ); S( 5, f ); S( 6, g ); S( 7, h );
		S( 8, i ); S( 9, j ); S( 10, k ); S( 11, l ); S( 12, m ), S( 13, n ); S( 14, o ), S( 15, p );
		S( 16, q ), S( 17, r ), S( 18, t ), S( 19, u ), S( 20, v ), S( 21, w ), S( 22, x ), S( 23, y );
	}
	template<T_ A, T_ B, T_ C, T_ D, T_ E, T_ F, T_ G, T_ H, T_ I, T_ J, T_ K, T_ L, T_ M, T_ N, T_ O, T_ P, T_ Q, T_ R, T_ T, T_ U, T_ V, T_ W, T_ X, T_ Y, T_ Z>
	void SetArguments( A a, B b, C c, D d, E e, F f, G g, H h, I i, J j, K k, L l, M m, N n, O o, P p, Q q, R r, T t, U u, V v, W w, X x, Y y, Z z )
	{
		InitArgs();
		S( 0, a ); S( 1, b ); S( 2, c ); S( 3, d ); S( 4, e ); S( 5, f ); S( 6, g ); S( 7, h );
		S( 8, i ); S( 9, j ); S( 10, k ); S( 11, l ); S( 12, m ), S( 13, n ); S( 14, o ), S( 15, p );
		S( 16, q ), S( 17, r ), S( 18, t ), S( 19, u ), S( 20, v ), S( 21, w ), S( 22, x ), S( 23, y ), S( 24, z );
	}
	template<T_ T> void S( unsigned i, T t ) { SetArgument( i, t ); }
	void InitArgs() { acqBuffer = 0; /* nothing to acquire until told otherwise */ }
#undef T_
private:
	void SetArgument( int idx, cl_mem* buffer );
	void SetArgument( int idx, Buffer* buffer );
	void SetArgument( int idx, oclvec3 value ); // special case: vec3 needs padding to 16 bytes.
	template<class T> void SetArgument( int idx, T value )
	{
		CheckCLStarted();
		if constexpr (sizeof( T ) == 12)
		{
			// probably int3 / float3; pad to 16 bytes
			unsigned tmp[4] = {};
			memcpy( tmp, &value, 12 );
			clSetKernelArg( kernel, idx, 16, &tmp );
		}
		else
		{
			clSetKernelArg( kernel, idx, sizeof( T ), &value );
		}
	}
	// other methods
public:
	// vendor: 0 for the first capable GPU, or e.g. "AMD", "Intel", "NVIDIA".
	static bool InitCL( const char* vendor = 0 );
	static void CheckCLStarted();
	static void KillCL();
	static cl_device_id GetDeviceID() { return device; }
private:
	// data members
	char* sourceFile = 0;
	char* sourceDefines = 0;	// user defines prepended to the source
	Buffer* acqBuffer = 0;
	cl_kernel kernel = 0;
	cl_program program = 0;
	inline static cl_device_id device;
	inline static cl_context context; // simplifies some things, but limits us to one device
	inline static cl_command_queue queue, queue2;
	inline static char* log = 0;
	inline static std::vector<Kernel*> loadedKernels;
public:
	inline static bool isNVidia = false, isAMD = false, isIntel = false, isApple = false, isOther = false;
	inline static bool isAmpere = false, isTuring = false, isPascal = false;
	inline static bool isAda = false, isBlackwell = false, isRubin = false, isHopper = false;
	inline static bool isGCN = false, isCDNA = false, isRDNA1 = false;
	inline static bool isRDNA2 = false, isRDNA3 = false, isRDNA35 = false, isRDNA4 = false;
	inline static bool candoInterop = false, clStarted = false;
};

} // namespace tinyocl

#endif // TINY_OCL_H_

// ============================================================================
//
//        I M P L E M E N T A T I O N
//
// ============================================================================

#ifdef TINY_OCL_IMPLEMENTATION

#ifdef TINY_OCL_GLINTEROP
#include "cl_gl.h"
#include "cl_ext.h"
GLFWwindow* GetGLFWWindow(); // we need access to the glfw window..
#endif

using namespace tinyocl;

#include <stdarg.h>
#include <stdlib.h> // EXIT_FAILURE
#include <string.h> // memset, strlen, strstr
#include <ctype.h> // tolower
#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h> // LoadLibraryA in InitCL
#endif
#ifdef _MSC_VER
#include <direct.h>
#define getcwd _getcwd
#define chdir _chdir
#else
#include <unistd.h>
#endif
#include <fstream>

#define CHECKCL(r) CheckCL( r, __FILE__, __LINE__ )

void FatalError( const char* fmt, ... )
{
	char t[65536];
	va_list args;
	va_start( args, fmt );
	vsnprintf( t, sizeof( t ) - 2, fmt, args );
	va_end( args );
#if defined _WINDOWS_ && !defined SKIP_MESSAGEBOXA // i.e., windows.h has been included.
	MessageBoxA( NULL, t, "Fatal error", MB_OK );
#else
	fprintf( stderr, "%s\n", t );
	fflush( stderr );
#endif
	exit( EXIT_FAILURE );
}

static std::string ReadTextFile( const char* _File )
{
	std::ifstream s( _File );
	std::string str( (std::istreambuf_iterator<char>( s )), std::istreambuf_iterator<char>() );
	s.close();
	return str;
}

// IncludeName: the file of an #include "file" line, or an empty string.
static std::string IncludeName( const std::string& line )
{
	size_t p = line.find_first_not_of( " \t" );
	if (p == std::string::npos || line[p] != '#') return "";
	p = line.find_first_not_of( " \t", p + 1 );
	if (p == std::string::npos || line.compare( p, 7, "include" )) return "";
	p = line.find_first_not_of( " \t", p + 7 );
	if (p == std::string::npos || line[p] != '"') return "";
	const size_t end = line.find( '"', p + 1 );
	return end == std::string::npos ? "" : line.substr( p + 1, end - p - 1 );
}

// ExpandIncludes: paste the files that a cl file includes. Not every driver finds them, and NVIDIA's program cache does
// not see a change in one. A name is relative to the including file, or else to the working folder. A file that is not
// found keeps its #include: the compiler reports it, if it is in use. The #line directives are for error messages.
// Files may be pasted more than once: their include guards handle that, and the first one may be in an inactive #if.
static std::string ExpandIncludes( const std::string& file, const std::string& text, std::vector<std::string>& parents )
{
	if (parents.size() == 64) FatalError( "%s: #includes nested too deep.", file.c_str() );
	parents.push_back( file );
	const size_t slash = file.find_last_of( '/' );
	const std::string folder = slash == std::string::npos ? "" : file.substr( 0, slash + 1 );
	std::string out = "#line 1 \"" + file + "\"\n";
	bool comment = false; // inside a comment of more than one line
	size_t pos = 0;
	while (pos < text.size() && (unsigned char)text[pos] > 127) pos++; // skip a byte order mark
	for (int lineNr = 1; pos < text.size(); lineNr++)
	{
		const size_t end = text.find( '\n', pos );
		const std::string line = text.substr( pos, end == std::string::npos ? end : end - pos );
		pos = end == std::string::npos ? text.size() : end + 1;
		std::string name = comment ? "" : IncludeName( line ), incText;
		if (name.size())
		{
			incText = ReadTextFile( (folder + name).c_str() );
			if (incText.size()) name = folder + name; else incText = ReadTextFile( name.c_str() );
		}
		if (incText.size())
		{
			for (char& c : name) if (c == '\\') c = '/';
			bool open = false; // a file that includes itself: its guard would skip the inner one
			for (const std::string& p : parents) if (p == name) open = true;
			if (!open) out += ExpandIncludes( name, incText, parents );
			out += "#line " + std::to_string( lineNr + 1 ) + " \"" + file + "\"\n";
			continue;
		}
		out += line + "\n";
		for (size_t i = 0; i + 1 < line.size(); i++)
			if (comment) { if (line[i] == '*' && line[i + 1] == '/') comment = false, i++; }
			else if (line[i] == '/' && line[i + 1] == '/') break;
			else if (line[i] == '/' && line[i + 1] == '*') comment = true, i++;
	}
	parents.pop_back();
	return out;
}

std::string Kernel::ReadSource( const char* file )
{
	const std::string text = ReadTextFile( file );
	if (text.size() == 0) FatalError( "File %s not found", file );
	std::string name = file;
	for (char& c : name) if (c == '\\') c = '/';
	std::vector<std::string> parents;
	return ExpandIncludes( name, text, parents );
}

// CHECKCL method
// OpenCL error handling.
// ----------------------------------------------------------------------------
bool CheckCL( cl_int result, const char* file, int line )
{
	if (result == CL_SUCCESS) return true;
	if (result == CL_DEVICE_NOT_FOUND) FatalError( "Error: CL_DEVICE_NOT_FOUND\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_DEVICE_NOT_AVAILABLE) FatalError( "Error: CL_DEVICE_NOT_AVAILABLE\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_COMPILER_NOT_AVAILABLE) FatalError( "Error: CL_COMPILER_NOT_AVAILABLE\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_MEM_OBJECT_ALLOCATION_FAILURE) FatalError( "Error: CL_MEM_OBJECT_ALLOCATION_FAILURE\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_OUT_OF_RESOURCES) FatalError( "Error: CL_OUT_OF_RESOURCES\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_OUT_OF_HOST_MEMORY) FatalError( "Error: CL_OUT_OF_HOST_MEMORY\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_PROFILING_INFO_NOT_AVAILABLE) FatalError( "Error: CL_PROFILING_INFO_NOT_AVAILABLE\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_MEM_COPY_OVERLAP) FatalError( "Error: CL_MEM_COPY_OVERLAP\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_IMAGE_FORMAT_MISMATCH) FatalError( "Error: CL_IMAGE_FORMAT_MISMATCH\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_IMAGE_FORMAT_NOT_SUPPORTED) FatalError( "Error: CL_IMAGE_FORMAT_NOT_SUPPORTED\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_BUILD_PROGRAM_FAILURE) FatalError( "Error: CL_BUILD_PROGRAM_FAILURE\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_MAP_FAILURE) FatalError( "Error: CL_MAP_FAILURE\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_MISALIGNED_SUB_BUFFER_OFFSET) FatalError( "Error: CL_MISALIGNED_SUB_BUFFER_OFFSET\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_EXEC_STATUS_ERROR_FOR_EVENTS_IN_WAIT_LIST) FatalError( "Error: CL_EXEC_STATUS_ERROR_FOR_EVENTS_IN_WAIT_LIST\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_VALUE) FatalError( "Error: CL_INVALID_VALUE\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_DEVICE_TYPE) FatalError( "Error: CL_INVALID_DEVICE_TYPE\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_PLATFORM) FatalError( "Error: CL_INVALID_PLATFORM\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_DEVICE) FatalError( "Error: CL_INVALID_DEVICE\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_CONTEXT) FatalError( "Error: CL_INVALID_CONTEXT\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_QUEUE_PROPERTIES) FatalError( "Error: CL_INVALID_QUEUE_PROPERTIES\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_COMMAND_QUEUE) FatalError( "Error: CL_INVALID_COMMAND_QUEUE\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_HOST_PTR) FatalError( "Error: CL_INVALID_HOST_PTR\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_MEM_OBJECT) FatalError( "Error: CL_INVALID_MEM_OBJECT\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_IMAGE_FORMAT_DESCRIPTOR) FatalError( "Error: CL_INVALID_IMAGE_FORMAT_DESCRIPTOR\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_IMAGE_SIZE) FatalError( "Error: CL_INVALID_IMAGE_SIZE\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_SAMPLER) FatalError( "Error: CL_INVALID_SAMPLER\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_BINARY) FatalError( "Error: CL_INVALID_BINARY\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_BUILD_OPTIONS) FatalError( "Error: CL_INVALID_BUILD_OPTIONS\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_PROGRAM) FatalError( "Error: CL_INVALID_PROGRAM\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_PROGRAM_EXECUTABLE) FatalError( "Error: CL_INVALID_PROGRAM_EXECUTABLE\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_KERNEL_NAME) FatalError( "Error: CL_INVALID_KERNEL_NAME\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_KERNEL_DEFINITION) FatalError( "Error: CL_INVALID_KERNEL_DEFINITION\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_KERNEL) FatalError( "Error: CL_INVALID_KERNEL\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_ARG_INDEX) FatalError( "Error: CL_INVALID_ARG_INDEX\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_ARG_VALUE) FatalError( "Error: CL_INVALID_ARG_VALUE\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_ARG_SIZE) FatalError( "Error: CL_INVALID_ARG_SIZE\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_KERNEL_ARGS) FatalError( "Error: CL_INVALID_KERNEL_ARGS\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_WORK_DIMENSION) FatalError( "Error: CL_INVALID_WORK_DIMENSION\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_WORK_GROUP_SIZE) FatalError( "Error: CL_INVALID_WORK_GROUP_SIZE\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_WORK_ITEM_SIZE) FatalError( "Error: CL_INVALID_WORK_ITEM_SIZE\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_GLOBAL_OFFSET) FatalError( "Error: CL_INVALID_GLOBAL_OFFSET\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_EVENT_WAIT_LIST) FatalError( "Error: CL_INVALID_EVENT_WAIT_LIST\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_EVENT) FatalError( "Error: CL_INVALID_EVENT\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_OPERATION) FatalError( "Error: CL_INVALID_OPERATION\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_GL_OBJECT) FatalError( "Error: CL_INVALID_GL_OBJECT\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_BUFFER_SIZE) FatalError( "Error: CL_INVALID_BUFFER_SIZE\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_MIP_LEVEL) FatalError( "Error: CL_INVALID_MIP_LEVEL\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_GLOBAL_WORK_SIZE) FatalError( "Error: CL_INVALID_GLOBAL_WORK_SIZE\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_PROPERTY) FatalError( "Error: CL_INVALID_PROPERTY\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_IMAGE_DESCRIPTOR) FatalError( "Error: CL_INVALID_IMAGE_DESCRIPTOR\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_COMPILER_OPTIONS) FatalError( "Error: CL_INVALID_COMPILER_OPTIONS\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_LINKER_OPTIONS) FatalError( "Error: CL_INVALID_LINKER_OPTIONS\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_DEVICE_PARTITION_COUNT) FatalError( "Error: CL_INVALID_DEVICE_PARTITION_COUNT\n%s, line %i", file, line, "OpenCL error" );
#ifndef __APPLE__
	if (result == CL_INVALID_PIPE_SIZE) FatalError( "Error: CL_INVALID_PIPE_SIZE\n%s, line %i", file, line, "OpenCL error" );
	if (result == CL_INVALID_DEVICE_QUEUE) FatalError( "Error: CL_INVALID_DEVICE_QUEUE\n%s, line %i", file, line, "OpenCL error" );
#endif
	return false;
}

// getFirstDevice
// ----------------------------------------------------------------------------
static cl_device_id getFirstDevice( cl_context context )
{
	size_t dataSize;
	cl_device_id* devices;
	clGetContextInfo( context, CL_CONTEXT_DEVICES, 0, NULL, &dataSize );
	devices = (cl_device_id*)malloc( dataSize );
	clGetContextInfo( context, CL_CONTEXT_DEVICES, dataSize, devices, NULL );
	cl_device_id first = devices[0];
	free( devices );
	return first;
}

// getPlatformID
// ----------------------------------------------------------------------------
// 'needle' anywhere in 'hay', ignoring case.
static bool containsNoCase( const char* hay, const char* needle )
{
	for (; *hay; hay++)
	{
		size_t i = 0;
		while (needle[i] && hay[i] && tolower( (unsigned char)hay[i] ) == tolower( (unsigned char)needle[i] )) i++;
		if (!needle[i]) return true;
	}
	return false;
}

// vendor: 0, or part of the platform name of the GPU to use (see Kernel::InitCL).
static cl_int getPlatformID( cl_platform_id* platform, const char* vendor = 0 )
{
	char chBuffer[1024];
	cl_uint num_platforms, devCount;
	cl_platform_id* clPlatformIDs;
	cl_int error;
	*platform = NULL;
	error = clGetPlatformIDs( 0, NULL, &num_platforms ); // no ICD: CL_PLATFORM_NOT_FOUND_KHR
	if (error != CL_SUCCESS) return error;
	if (num_platforms == 0) return CL_INVALID_PLATFORM;
	clPlatformIDs = (cl_platform_id*)malloc( num_platforms * sizeof( cl_platform_id ) );
	error = clGetPlatformIDs( num_platforms, clPlatformIDs, NULL );
	cl_uint deviceType[2] = { CL_DEVICE_TYPE_GPU, CL_DEVICE_TYPE_CPU };
	const char* deviceOrder[2][3] = { { "NVIDIA", "AMD", "" }, { "", "", "" } };
	fprintf( stderr, "available OpenCL platforms:\n" );
	for (cl_uint i = 0; i < num_platforms; ++i)
	{
		CHECKCL( error = clGetPlatformInfo( clPlatformIDs[i], CL_PLATFORM_NAME, 1024, &chBuffer, NULL ) );
		printf( "#%i: %s\n", i, chBuffer );
	}
	if (vendor && vendor[0])
	{
		// a GPU platform from the requested vendor, or nothing: benchmarks should not silently use another card
		for (cl_uint i = 0; i < num_platforms && !*platform; ++i)
		{
			error = clGetDeviceIDs( clPlatformIDs[i], CL_DEVICE_TYPE_GPU, 0, NULL, &devCount );
			if ((error != CL_SUCCESS) || (devCount == 0)) continue;
			CHECKCL( error = clGetPlatformInfo( clPlatformIDs[i], CL_PLATFORM_NAME, 1024, &chBuffer, NULL ) );
			if (!containsNoCase( chBuffer, vendor )) continue;
			fprintf( stderr, "OpenCL device: %s\n", chBuffer );
			*platform = clPlatformIDs[i];
		}
		free( clPlatformIDs );
		if (!*platform) FatalError( "No OpenCL GPU platform from vendor '%s' found.", vendor );
		return CL_SUCCESS;
	}
	for (cl_uint j = 0; j < 2; j++) for (int k = 0; k < 3; k++) for (cl_uint i = 0; i < num_platforms; ++i)
	{
		error = clGetDeviceIDs( clPlatformIDs[i], deviceType[j], 0, NULL, &devCount );
		if ((error != CL_SUCCESS) || (devCount == 0)) continue;
		CHECKCL( error = clGetPlatformInfo( clPlatformIDs[i], CL_PLATFORM_NAME, 1024, &chBuffer, NULL ) );
		if (deviceOrder[j][k][0]) if (!strstr( chBuffer, deviceOrder[j][k] )) continue;
		fprintf( stderr, "OpenCL device: %s\n", chBuffer );
		*platform = clPlatformIDs[i], j = 2, k = 3;
		break;
	}
	free( clPlatformIDs );
	return CL_SUCCESS;
}

// memory management
// ----------------------------------------------------------------------------
void* OpenCL::AlignedAlloc( size_t size )
{
	return OpenCL::context.malloc ? OpenCL::context.malloc( size, OpenCL::context.userdata ) : nullptr;
}
void OpenCL::AlignedFree( void* ptr )
{
	if (OpenCL::context.free)
		OpenCL::context.free( ptr, OpenCL::context.userdata );
}

// Buffer constructor
// ----------------------------------------------------------------------------
Buffer::Buffer( unsigned int N, void* ptr, unsigned int t )
{
	if (!Kernel::clStarted && !Kernel::InitCL()) FatalError( "No OpenCL platform found." );
	type = t;
	ownData = false;
	int rwFlags = 0;
	if (t & DEVICEONLY) rwFlags |= CL_MEM_HOST_NO_ACCESS;
	if (t & READONLY) rwFlags |= CL_MEM_READ_ONLY;
	else if (t & WRITEONLY) rwFlags |= CL_MEM_WRITE_ONLY;
	else rwFlags |= CL_MEM_READ_WRITE;
	if ((t & (TEXTURE | TARGET)) == 0)
	{
		size = N;
		textureID = 0; // not representing a texture
		if (N > 0)
		{
			if (t & DEVICEONLY)
			{
				deviceBuffer = clCreateBuffer( Kernel::GetContext(), rwFlags | (ptr ? CL_MEM_COPY_HOST_PTR : 0), size, ptr, 0 );
				hostBuffer = 0; // this buffer only resides on the device.
			}
			else
			{
				deviceBuffer = clCreateBuffer( Kernel::GetContext(), rwFlags, size, 0, 0 );
				hostBuffer = (unsigned*)ptr;
			}
		}
	}
	else
	{
		size = 0; // a texture buffer has no host-side byte count
		textureID = N; // representing texture N
		if (!Kernel::candoInterop) FatalError( "Texture/target buffers require OpenGL interop;\nbuild with TINY_OCL_GLINTEROP defined." );
		int error = 0;
	#ifdef TINY_OCL_GLINTEROP
		if (t & TARGET) deviceBuffer = clCreateFromGLTexture( Kernel::GetContext(), CL_MEM_WRITE_ONLY, GL_TEXTURE_2D, 0, N, &error );
		else deviceBuffer = clCreateFromGLTexture( Kernel::GetContext(), CL_MEM_READ_ONLY, GL_TEXTURE_2D, 0, N, &error );
	#endif
		CHECKCL( error );
		hostBuffer = 0;
	}
}

// Buffer destructor
// ----------------------------------------------------------------------------
Buffer::~Buffer()
{
	if (ownData)
	{
		OpenCL::GetInstance()->AlignedFree( hostBuffer );
		hostBuffer = 0;
	}
	if (imageView) clReleaseMemObject( imageView ), imageView = 0; // before the buffer it views
	if (deviceBuffer)
	{
	clReleaseMemObject( deviceBuffer );
	deviceBuffer = 0;
	}
}

// Image view of a buffer
// ----------------------------------------------------------------------------
static cl_mem MakeImageView( cl_mem buffer, size_t bytes ) // CL_RGBA, CL_UNSIGNED_INT32: one texel per 16 bytes
{
	size_t maxTexels = 0;
	clGetDeviceInfo( Kernel::GetDevice(), CL_DEVICE_IMAGE_MAX_BUFFER_SIZE, sizeof( maxTexels ), &maxTexels, 0 );
	if (bytes / 16 > maxTexels) FatalError( "Image view: %zu bytes exceed the device's image buffer size (%zu texels).", bytes, maxTexels );
	cl_image_format format = { CL_RGBA, CL_UNSIGNED_INT32 };
	cl_image_desc desc = {};
	desc.image_type = CL_MEM_OBJECT_IMAGE1D_BUFFER, desc.image_width = bytes / 16, desc.buffer = buffer;
	cl_int error = 0;
	cl_mem view = clCreateImage( Kernel::GetContext(), CL_MEM_READ_ONLY, &format, &desc, 0, &error );
	CHECKCL( error );
	return view;
}
cl_mem* Buffer::ImageView()
{
	if (!imageView) imageView = MakeImageView( deviceBuffer, size );
	return &imageView;
}
cl_mem* Buffer::CWBVHNodes() { return Kernel::isNVidia ? ImageView() : &deviceBuffer; }
cl_mem tinyocl::CWBVHNodeView( cl_mem buffer, size_t bytes ) { return Kernel::isNVidia ? MakeImageView( buffer, bytes ) : buffer; }

// GetHostPtr method
// ----------------------------------------------------------------------------
unsigned int* Buffer::GetHostPtr()
{
	if (size == 0) return 0;
	if (!hostBuffer)
	{
		hostBuffer = (unsigned*)OpenCL::GetInstance()->AlignedAlloc( size );
		ownData = true;
	}
	return hostBuffer;
}

// CopyToDevice methods
// ----------------------------------------------------------------------------
void Buffer::CopyToDevice( const bool blocking )
{
	if (size == 0 || (type & DEVICEONLY)) return;
	cl_int error;
	if (!hostBuffer)
	{
		hostBuffer = (unsigned*)OpenCL::GetInstance()->AlignedAlloc( size );
		ownData = true;
	}
	CHECKCL( error = clEnqueueWriteBuffer( Kernel::GetQueue(), deviceBuffer, blocking, 0, size, hostBuffer, 0, 0, 0 ) );
}
void Buffer::CopyToDevice( const int offset, const int byteCount, const bool blocking )
{
	if (size == 0 || (type & DEVICEONLY)) return;
	cl_int error;
	if (!hostBuffer)
	{
		hostBuffer = (unsigned*)OpenCL::GetInstance()->AlignedAlloc( size );
		ownData = true;
	}
	CHECKCL( error = clEnqueueWriteBuffer( Kernel::GetQueue(), deviceBuffer, blocking, offset, byteCount, hostBuffer, 0, 0, 0 ) );
}

// CopyToDevice2 method (uses 2nd queue)
// ----------------------------------------------------------------------------
void Buffer::CopyToDevice2( const bool blocking, cl_event* eventToSet, const size_t s )
{
	if (size == 0 || (type & DEVICEONLY)) return;
	cl_int error;
	if (!hostBuffer)
	{
		hostBuffer = (unsigned*)OpenCL::GetInstance()->AlignedAlloc( size );
		ownData = true;
	}
	CHECKCL( error = clEnqueueWriteBuffer( Kernel::GetQueue2(), deviceBuffer, blocking ? CL_TRUE : CL_FALSE, 0, s == 0 ? size : s, hostBuffer, 0, 0, eventToSet ) );
}

// CopyFromDevice method
// ----------------------------------------------------------------------------
void Buffer::CopyFromDevice( const bool blocking )
{
	if (size == 0 || (type & DEVICEONLY)) return;
	cl_int error;
	if (!hostBuffer)
	{
		hostBuffer = (unsigned*)OpenCL::GetInstance()->AlignedAlloc( size );
		ownData = true;
	}
	CHECKCL( error = clEnqueueReadBuffer( Kernel::GetQueue(), deviceBuffer, blocking, 0, size, hostBuffer, 0, 0, 0 ) );
}
void Buffer::CopyFromDevice( const int offset, const int byteCount, const bool blocking )
{
	if (size == 0 || (type & DEVICEONLY)) return;
	cl_int error;
	if (!hostBuffer)
	{
		hostBuffer = (unsigned*)OpenCL::GetInstance()->AlignedAlloc( size );
		ownData = true;
	}
	CHECKCL( error = clEnqueueReadBuffer( Kernel::GetQueue(), deviceBuffer, blocking, offset, byteCount, hostBuffer, 0, 0, 0 ) );
}

// CopyTo
// ----------------------------------------------------------------------------
void Buffer::CopyTo( Buffer* buffer )
{
	if (size > 0)
	{
		cl_int error;
		CHECKCL( error = clEnqueueCopyBuffer( Kernel::GetQueue(), deviceBuffer, buffer->deviceBuffer, 0, 0, size, 0, 0, 0 ) );
	}
}

// Clear
// ----------------------------------------------------------------------------
void Buffer::Clear()
{
	if (size == 0) return;
	unsigned value = 0;
	cl_int error;
	CHECKCL( error = clEnqueueFillBuffer( Kernel::GetQueue(), deviceBuffer, &value, 4, 0, size, 0, 0, 0 ) );
}

// Kernel constructor
// ----------------------------------------------------------------------------
Kernel::Kernel( const char* file, const char* entryPoint, const char* defines )
{
	if (!clStarted && !InitCL()) FatalError( "No OpenCL platform found." );
	// see if we have seen this source file before
	for (int s = (int)loadedKernels.size(), i = 0; i < s; i++)
	{
		// the program is identified by its source file *and* the defines it
		// was compiled with; the same file with other defines is another program.
		const char* theirDefines = loadedKernels[i]->sourceDefines;
		if (strcmp( defines ? defines : "", theirDefines ? theirDefines : "" )) continue;
	#ifdef _MSC_VER
		if (!_stricmp( file, loadedKernels[i]->sourceFile ))
	#else
		if (!strcasecmp( file, loadedKernels[i]->sourceFile ))
	#endif
		{
			cl_int error;
			program = loadedKernels[i]->program;
			kernel = clCreateKernel( program, entryPoint, &error );
			CHECKCL( error );
			return;
		}
	}
	// backup working folder
	char dirBackup[2048];
	if (!getcwd( dirBackup, 2047 )) dirBackup[0] = 0;
	// change directory
	char* dir = new char[strlen( file ) + 1], * lastSlash, * fileName = dir;
	memcpy( dir, file, strlen( file ) + 1 );
	lastSlash = strstr( dir, "/" );
	if (!lastSlash) lastSlash = strstr( dir, "\\" );
	while (lastSlash)
	{
		char* nextSlash = strstr( lastSlash + 1, "/" );
		if (!nextSlash) nextSlash = strstr( lastSlash + 1, "\\" );
		if (!nextSlash) break;
		lastSlash = nextSlash;
	}
	if (lastSlash)
	{
		*lastSlash = 0;
		fileName = lastSlash + 1;
		if (chdir( dir )) {} // a failure shows up as "File not found" below
	}
	// load a cl file
	sourceFile = new char[strlen( file ) + 1];
	memcpy( sourceFile, file, strlen( file ) + 1 );
	const std::string topText = ReadTextFile( fileName ), topName = fileName;
	if (topText.size() == 0) FatalError( "File %s not found", file );
	std::string csText = ReadSource( fileName );
	delete[] dir; // note: fileName points into dir; neither is valid past here
	// add user defines; these end up directly above the source text, below the
	// vendor defines, so they can be written in terms of ISNVIDIA and friends.
	std::string userText;
	if (defines && *defines)
	{
		sourceDefines = new char[strlen( defines ) + 1];
		memcpy( sourceDefines, defines, strlen( defines ) + 1 );
		userText = defines;
		if (userText.back() != '\n') userText += "\n";
		csText = "#line 1 \"defines\"\n" + userText + csText;
	}
	// add vendor defines
	if (isNVidia) csText = "#define ISNVIDIA\n" + csText;
	if (isAMD) csText = "#define ISAMD\n" + csText;
	if (isIntel) csText = "#define ISINTEL\n" + csText;
	if (isApple) csText = "#define ISAPPLE\n" + csText;
	if (isOther) csText = "#define ISOTHER\n" + csText;
	if (isAmpere) csText = "#define ISAMPERE\n" + csText;
	if (isTuring) csText = "#define ISTURING\n" + csText;
	if (isPascal) csText = "#define ISPASCAL\n" + csText;
	if (isAda) csText = "#define ISADA\n" + csText;
	if (isGCN) csText = "#define ISGCN\n" + csText;
	if (isCDNA) csText = "#define ISCDNA\n" + csText;
	if (isRDNA1) csText = "#define ISRDNA1\n" + csText;
	if (isRDNA2) csText = "#define ISRDNA2\n" + csText;
	if (isRDNA3) csText = "#define ISRDNA3\n" + csText;
	if (isRDNA35) csText = "#define ISRDNA35\n" + csText;
	if (isRDNA4) csText = "#define ISRDNA4\n" + csText;
	// attempt to compile the loaded source text
	const char* source = csText.c_str();
	size_t size = strlen( source );
	cl_int error;
	program = clCreateProgramWithSource( context, 1, (const char**)&source, &size, &error );
	CHECKCL( error );
	// why does the nvidia compiler not support these:
	// -cl-nv-maxrregcount=64 not faster than leaving it out (same for 128)
	// -cl-no-subgroup-ifp ? fails on nvidia.
	// AMD-compatible compilation, thanks Rosalie de Winther
	std::string buildString = "-cl-std=CL2.0 -cl-strict-aliasing -cl-fast-relaxed-math -cl-single-precision-constant ";
	// not used: -cl-uniform-work-group-size, -cl-no-subgroup-ifp, -cl-nv-maxrregcount=32
	if (isNVidia) buildString += "-cl-nv-opt-level=9 ";
	// "#define TINYOCL_NV_MAXRREGCOUNT n" in the defines or the program file caps registers on NVIDIA. It holds for the
	// whole program, so one in an included file does not count.
	const std::string capText = userText + topText;
	if (isNVidia) for (size_t p = capText.find( "#define TINYOCL_NV_MAXRREGCOUNT " ); p != std::string::npos;
		p = capText.find( "#define TINYOCL_NV_MAXRREGCOUNT ", p + 1 ))
	{
		size_t q = p; // only a define at the start of a line, so a commented-out one is ignored
		while (q > 0 && (capText[q - 1] == ' ' || capText[q - 1] == '\t')) q--;
		if (q > 0 && capText[q - 1] != '\n') continue;
		char opt[48];
		const int n = atoi( capText.c_str() + p + 32 );
		if (n > 0) snprintf( opt, sizeof( opt ), "-cl-nv-maxrregcount=%i ", n ), buildString += opt;
		break;
	}
	error = clBuildProgram( program, 0, NULL, buildString.c_str(), NULL, NULL );
	// handle errors
	if (error == CL_SUCCESS)
	{
	#ifdef TINY_OCL_DUMP_BINARIES
		// dump PTX via: https://forums.developer.nvidia.com/t/pre-compiling-opencl-kernels-tutorial/17089
		// and: https://stackoverflow.com/questions/12868889/clgetprograminfo-cl-program-binary-sizes-incorrect-results
		cl_uint devCount = 0;
		CHECKCL( clGetProgramInfo( program, CL_PROGRAM_NUM_DEVICES, sizeof( cl_uint ), &devCount, NULL ) );
		if (devCount > 0)
		{
			size_t* sizes = new size_t[devCount]();
			CHECKCL( clGetProgramInfo( program, CL_PROGRAM_BINARY_SIZES, devCount * sizeof( size_t ), sizes, NULL ) );
			unsigned char** binaries = new unsigned char* [devCount]();
			for (cl_uint i = 0; i < devCount; i++) binaries[i] = new unsigned char[sizes[i] + 1]();
			// note: CL_PROGRAM_BINARIES receives an array of *pointers*.
			CHECKCL( clGetProgramInfo( program, CL_PROGRAM_BINARIES, devCount * sizeof( unsigned char* ), binaries, NULL ) );
			FILE* f = fopen( "binaries.bin", "wb" );
			if (f) // may fail: we chdir'ed into the kernel folder, which can be read-only.
			{
				// note: sizes[i], not sizes[i] + 1; the driver fills exactly sizes[i] bytes.
				for (cl_uint i = 0; i < devCount; i++) fwrite( binaries[i], 1, sizes[i], f );
				fclose( f );
			}
			for (cl_uint i = 0; i < devCount; i++) delete[] binaries[i];
			delete[] binaries;
			delete[] sizes;
		}
	#endif
	}
	else
	{
		// obtain the error log from the cl compiler
		size_t logSize = 0;
		clGetProgramBuildInfo( program, getFirstDevice( context ), CL_PROGRAM_BUILD_LOG, 0, 0, &logSize );
		delete[] log;
		log = new char[logSize + 4096];
		memset( log, 0, logSize + 4096 );
		if (logSize > 0)
			clGetProgramBuildInfo( program, getFirstDevice( context ), CL_PROGRAM_BUILD_LOG, logSize, log, 0 );
		log[logSize] = 0;
		// save error log for closer inspection
		std::ofstream( "errorlog.txt", std::ios::binary ).write( log, strlen( log ) ); // may fail: we chdir'ed into the kernel folder, which can be read-only.
	#if 0
		// find and display the first errormat; just dump it to a window
		log[2048] = 0; // truncate very long logs
		FatalError( "%s", log );
	#else
		// find and display the first error: "file:line:pos: error: text"
		char* errorString = strstr( log, ": error:" );
		if (errorString)
		{
			char* eol = strchr( errorString, '\n' );
			if (eol) *eol = 0;
			*errorString = 0;
			char* line = strrchr( log, '\n' ), * pos = strrchr( line = line ? line + 1 : log, ':' ), * nr = 0;
			if (pos) { *pos = 0, nr = strrchr( line, ':' ); if (nr) *nr = 0; }
			if (!nr) FatalError( "%s:%s", line, errorString + 8 );
			std::string errorFile = line;
			int lineNr = atoi( nr + 1 );
			if (csText.find( " \"" + errorFile + "\"\n" ) == std::string::npos)
			{
				// NVIDIA ignores #line: this is a line of the whole text; follow the directives up to there
				int fileLine = 0;
				size_t p = 0;
				for (int i = 1; i <= lineNr && p < csText.size(); i++, fileLine++)
				{
					const size_t end = csText.find( '\n', p );
					if (!csText.compare( p, 6, "#line " ))
					{
						const size_t name = csText.find( '"', p ) + 1;
						fileLine = atoi( csText.c_str() + p + 6 ) - 1, errorFile = csText.substr( name, end - name - 1 );
					}
					p = end == std::string::npos ? csText.size() : end + 1;
					}
				lineNr = fileLine - 1; // fileLine is one past it
				}
			// included files are relative to the folder of the program file
			if (errorFile == topName) errorFile = file;
				char t[1024];
			snprintf( t, 1024, "file %s, line %i, pos %s:\n%s", errorFile.c_str(), lineNr, pos + 1, errorString + 8 );
				FatalError( "%s", t );
			}
		else
		{
			// error string has unknown format; just dump it to a window
			log[2048] = 0; // truncate very long logs
			if (!log[0]) snprintf( log, 2048, "Failed to build entry point %s in %s", entryPoint, file );
			FatalError( "%s", log );
		}
	#endif
	}
	kernel = clCreateKernel( program, entryPoint, &error );
	if (kernel == 0) FatalError( "clCreateKernel failed: entry point not found." );
	CHECKCL( error );
	loadedKernels.push_back( this );
	// restore working directory
	if (chdir( dirBackup )) {} // best effort
}

Kernel::Kernel( cl_program& existingProgram, char* entryPoint )
{
	CheckCLStarted();
	cl_int error;
	program = existingProgram;
	kernel = clCreateKernel( program, entryPoint, &error );
	if (kernel == 0) FatalError( "clCreateKernel failed: entry point not found." );
	CHECKCL( error );
}

// Kernel destructor
// ----------------------------------------------------------------------------
Kernel::~Kernel()
{
	// remove ourselves from the source file cache before dying
	for (int s = (int)loadedKernels.size(), i = 0; i < s; i++) if (loadedKernels[i] == this)
	{
		loadedKernels.erase( loadedKernels.begin() + i );
		break;
	}
	if (kernel) clReleaseKernel( kernel );
	kernel = 0;
	delete[] sourceFile;
	sourceFile = 0;
	delete[] sourceDefines;
	sourceDefines = 0;
}

// InitCL method
// ----------------------------------------------------------------------------
bool Kernel::InitCL( const char* vendor )
{
	// prepare memory management
	if (!OpenCL::ocl) OpenCL::ocl = new OpenCL(); // use the default memory allocation functions
	// prepare OpenCL for first use
	cl_platform_id platform;
	cl_device_id* devices;
	cl_uint devCount;
	cl_int error;
#ifdef _WIN32
	if (!LoadLibraryA( "OpenCL.dll" )) return false; // no OpenCL runtime; the tests delay-load the DLL to start without it
#endif
	if (getPlatformID( &platform, vendor ) != CL_SUCCESS) return false;
	if (!CHECKCL( error = clGetDeviceIDs( platform, CL_DEVICE_TYPE_ALL, 0, NULL, &devCount ) )) return false;
	devices = new cl_device_id[devCount];
	if (!CHECKCL( error = clGetDeviceIDs( platform, CL_DEVICE_TYPE_ALL, devCount, devices, NULL ) )) return false;
	int deviceUsed = -1;
	// search a capable OpenCL device
	char device_string[1024], device_platform[1024];
	for (unsigned i = 0; i < devCount; i++)
	{
		size_t extensionSize;
		CHECKCL( error = clGetDeviceInfo( devices[i], CL_DEVICE_EXTENSIONS, 0, NULL, &extensionSize ) );
		if (extensionSize > 0)
		{
			char* extensions = (char*)malloc( extensionSize );
			CHECKCL( error = clGetDeviceInfo( devices[i], CL_DEVICE_EXTENSIONS, extensionSize, extensions, &extensionSize ) );
			// pad with spaces so the first and last name in the list match too
			std::string deviceList = " " + std::string( extensions ) + " ";
			free( extensions );
			const std::string mustHave[] = {
#if defined(__APPLE__) && defined(__MACH__)
				"cl_APPLE_gl_sharing",
#else
				"cl_khr_gl_sharing",
#endif
				"cl_khr_global_int32_base_atomics"
			};
			bool hasAll = true;
			for (size_t j = 0; j < sizeof( mustHave ) / sizeof( mustHave[0] ); j++)
				if (deviceList.find( " " + mustHave[j] + " " ) == std::string::npos) hasAll = false;
			if (hasAll)
			{
				cl_context_properties props[] =
				{
				#ifdef TINY_OCL_GLINTEROP
					CL_GL_CONTEXT_KHR, (cl_context_properties)glfwGetWGLContext( GetGLFWWindow() ),
					CL_WGL_HDC_KHR, (cl_context_properties)wglGetCurrentDC(),
				#endif
					CL_CONTEXT_PLATFORM, (cl_context_properties)platform, 0
				};
				// attempt to create a context with the requested features
			#ifdef TINY_OCL_GLINTEROP
				const bool withGL = props[1] != 0; // without a current OpenGL context: plain OpenCL
				context = clCreateContext( withGL ? props : props + 4, 1, &devices[i], NULL, NULL, &error );
			#else
				context = clCreateContext( props, 1, &devices[i], NULL, NULL, &error );
			#endif
				if (error == CL_SUCCESS)
				{
				#ifdef TINY_OCL_GLINTEROP
					candoInterop = withGL;
				#endif
					deviceUsed = i;
					break;
				}
			}
			if (deviceUsed > -1) break;
		}
	}
	if (deviceUsed == -1) FatalError( "No capable OpenCL device found." );
	device = getFirstDevice( context );
	if (!CHECKCL( error )) return false;
	// print device name
	clGetDeviceInfo( devices[deviceUsed], CL_DEVICE_NAME, 1024, &device_string, NULL );
	clGetDeviceInfo( devices[deviceUsed], CL_DEVICE_VERSION, 1024, &device_platform, NULL );
	printf( "Device # %i, %s (%s)\n", deviceUsed, device_string, device_platform );
	// print compute unit count
	cl_uint computeUnits = 0;
	clGetDeviceInfo( devices[deviceUsed], CL_DEVICE_MAX_COMPUTE_UNITS, sizeof( cl_uint ), &computeUnits, NULL );
	printf( "Compute units / SM count: %u\n", computeUnits );
	// print local memory size
	cl_ulong localMem = 0;
	clGetDeviceInfo( devices[deviceUsed], CL_DEVICE_LOCAL_MEM_SIZE, sizeof( cl_ulong ), &localMem, NULL );
	printf( "Local memory size: %uKB\n", (unsigned)(localMem >> 10) );
	// digest device string
	char* d = device_string;
	for (int l = (int)strlen( d ), i = 0; i < l; i++) if (d[i] >= 'A' && d[i] <= 'Z') d[i] -= 'A' - 'a';
	if (strstr( d, "nvidia" ))
	{
		isNVidia = true;
		if (strstr( d, "rtx" ))
		{
			// detect Blackwell
			if (strstr( d, "5050" ) || strstr( d, "5060" ) || strstr( d, "5070" ) || strstr( d, "5080" ) || strstr( d, "5090" )) isBlackwell = isAda = true;
			// detect Lovelace
			if (strstr( d, "4050" ) || strstr( d, "4060" ) || strstr( d, "4070" ) || strstr( d, "4080" ) || strstr( d, "4090" )) isAda = true;
			// detect Ampere GPUs
			if (strstr( d, "3050" ) || strstr( d, "3060" ) || strstr( d, "3070" ) || strstr( d, "3080" ) || strstr( d, "3090" )) isAmpere = true;
			if (strstr( d, "a2000" ) || strstr( d, "a3000" ) || strstr( d, "a4000" ) || strstr( d, "a5000" ) || strstr( d, "a6000" )) isAmpere = true;
			// detect Turing GPUs
			if (strstr( d, "2060" ) || strstr( d, "2070" ) || strstr( d, "2080" )) isTuring = true;
			// detect Titan RTX
			if (strstr( d, "titan rtx" )) isTuring = true;
			// detect Turing Quadro
			if (strstr( d, "quadro" ))
			{
				if (strstr( d, "3000" ) || strstr( d, "4000" ) || strstr( d, "5000" ) || strstr( d, "6000" ) || strstr( d, "8000" )) isTuring = true;
			}
		}
		else if (strstr( d, "gtx" ))
		{
			// detect Turing GPUs
			if (strstr( d, "1650" ) || strstr( d, "1660" )) isTuring = true;
			// detect Pascal GPUs
			if (strstr( d, "1010" ) || strstr( d, "1030" ) || strstr( d, "1050" ) || strstr( d, "1060" ) || strstr( d, "1070" ) || strstr( d, "1080" )) isPascal = true;
		}
		else if (strstr( d, "quadro" ))
		{
			// detect Pascal GPUs
			if (strstr( d, "p2000" ) || strstr( d, "p1000" ) || strstr( d, "p600" ) || strstr( d, "p400" ) || strstr( d, "p5000" ) || strstr( d, "p100" )) isPascal = true;
		}
		else
		{
			// detect Pascal GPUs
			if (strstr( d, "titan x" )) isPascal = true;
		}
	}
	// note: d has been lowercased above.
	else if (strstr( d, "amd" ) || strstr( d, "radeon" ) || strstr( d, "ellesmere" ) || strstr( d, "rdna" ) ||
			 strstr( d, "gfx" ) || strstr( d, "instinct" ) || strstr( d, "polaris" ) ||
			 strstr( d, "baffin" ) || strstr( d, "lexa" ) || strstr( d, "vega" ))
	{
		isAMD = true;
		if (strstr( d, "gfx" ))
		{
			// GFX11.0 is RDNA3; GFX11.5 is RDNA3.5. Other GFX11 targets stay unknown.
			isRDNA1 = strstr( d, "gfx101" );
			isRDNA2 = strstr( d, "gfx103" );
			isRDNA3 = strstr( d, "gfx110" );
			isRDNA35 = strstr( d, "gfx115" );
			isRDNA4 = strstr( d, "gfx1200" ) || strstr( d, "gfx1201" );
			isCDNA = strstr( d, "gfx908" ) || strstr( d, "gfx90a" ) || strstr( d, "gfx940" ) ||
					 strstr( d, "gfx941" ) || strstr( d, "gfx942" ) || strstr( d, "gfx950" );
			isGCN = strstr( d, "gfx6" ) || strstr( d, "gfx7" ) || strstr( d, "gfx8" ) ||
					strstr( d, "gfx900" ) || strstr( d, "gfx902" ) || strstr( d, "gfx904" ) ||
					strstr( d, "gfx906" ) || strstr( d, "gfx909" ) || strstr( d, "gfx90c" );
		}
		else if (strstr( d, "rx" ))
		{
			// Radeon RX models, including XT, XTX, M and S variants.
			if (strstr( d, "9050" ) || strstr( d, "9060" ) || strstr( d, "9070" ))
				isRDNA4 = true;
			else if (strstr( d, "7400" ) || strstr( d, "7600" ) || strstr( d, "7650" ) || strstr( d, "7700" ) ||
					 strstr( d, "7800" ) || strstr( d, "7900" ))
				isRDNA3 = true;
			else if (strstr( d, "6300" ) || strstr( d, "6400" ) || strstr( d, "6450" ) ||
					 strstr( d, "6500" ) || strstr( d, "6550" ) || strstr( d, "6600" ) || strstr( d, "6650" ) ||
					 strstr( d, "6700" ) || strstr( d, "6750" ) || strstr( d, "6800" ) || strstr( d, "6850" ) ||
					 strstr( d, "6900" ) || strstr( d, "6950" ))
				isRDNA2 = true;
			else if (strstr( d, "5300" ) || strstr( d, "5500" ) || strstr( d, "5600" ) ||
					 strstr( d, "5700" ))
				isRDNA1 = true;
			else if (strstr( d, "460" ) || strstr( d, "470" ) || strstr( d, "480" ) ||
					 strstr( d, "550" ) || strstr( d, "560" ) || strstr( d, "570" ) || strstr( d, "580" ) ||
					 strstr( d, "590" ) || strstr( d, "vega" ))
				isGCN = true;
		}
		else if (strstr( d, " w" ))
		{
			// Radeon PRO workstation models.
			if (strstr( d, "w7400" ) || strstr( d, "w7500" ) || strstr( d, "w7600" ) || strstr( d, "w7700" ) ||
				strstr( d, "w7800" ) || strstr( d, "w7900" ))
				isRDNA3 = true;
			else if (strstr( d, "w6300" ) || strstr( d, "w6400" ) || strstr( d, "w6600" ) ||
					 strstr( d, "w6800" ) || strstr( d, "w6900" ))
				isRDNA2 = true;
			else if (strstr( d, "w5500" ) || strstr( d, "w5700" ))
				isRDNA1 = true;
		}
		// Fall back to other names if no model matched; an explicit GFX target takes precedence.
		if (!strstr( d, "gfx" ) && !(isGCN || isCDNA || isRDNA1 || isRDNA2 || isRDNA3 || isRDNA35 || isRDNA4))
		{
			if (strstr( d, "890m" ) || strstr( d, "880m" ) || strstr( d, "860m" ) ||
				 strstr( d, "840m" ) || strstr( d, "820m" ) || strstr( d, "8040s" ) || strstr( d, "8050s" ) ||
				 strstr( d, "8060s" ) || strstr( d, "8065s" ) || strstr( d, "rdna3.5" ) || strstr( d, "rdna 3.5" ))
				isRDNA35 = true;
			else if (strstr( d, "r9700" ) || strstr( d, "r9600d" ) ||
					 strstr( d, "rdna4" ) || strstr( d, "rdna 4" ))
				isRDNA4 = !strstr( d, "4m" );
			else if (strstr( d, "780m" ) || strstr( d, "760m" ) || strstr( d, "740m" ) ||
					 strstr( d, "rdna3" ) || strstr( d, "rdna 3" ))
				isRDNA3 = true;
			else if (strstr( d, "680m" ) || strstr( d, "660m" ) || strstr( d, "610m" ) ||
					 strstr( d, "rdna2" ) || strstr( d, "rdna 2" ))
				isRDNA2 = true;
			else if (strstr( d, "rdna1" ) || strstr( d, "rdna 1" ))
				isRDNA1 = true;
			else if (strstr( d, "mi100" ) || strstr( d, "mi210" ) || strstr( d, "mi250" ) ||
					 strstr( d, "mi300" ) || strstr( d, "mi325" ) || strstr( d, "mi350" ) ||
					 strstr( d, "mi355" ) || strstr( d, "cdna" ))
				isCDNA = true;
			else if (strstr( d, "vega" ) || strstr( d, "radeon vii" ) || strstr( d, "radeon pro vii" ) ||
					 strstr( d, "polaris" ) || strstr( d, "ellesmere" ) || strstr( d, "baffin" ) ||
					 strstr( d, "lexa" ) || strstr( d, "mi25" ) || strstr( d, "mi50" ) ||
					 strstr( d, "mi60" ) || strstr( d, "gcn" ))
				isGCN = true;
		}
	}
	else if (strstr( d, "intel" ))
	{
		isIntel = true;
	}
	else if (strstr( d, "apple" ))
	{
		isApple = true;
	}
	else
	{
		isOther = true;
	}
	// report on findings
	printf( "hardware detected: " );
	if (isNVidia)
	{
		printf( "NVIDIA, " );
		if (isRubin) printf( "RUBIN class.\n" );
		else if (isBlackwell) printf( "BLACKWELL class.\n" );
		else if (isAda) printf( "ADA LOVELACE class.\n" );
		else if (isAmpere) printf( "AMPERE class.\n" );
		else if (isTuring) printf( "TURING class.\n" );
		else if (isPascal) printf( "PASCAL class.\n" );
		else printf( "PRE-PASCAL hardware (warning: slow).\n" );
	}
	else if (isAMD)
	{
		printf( "AMD, " );
		if (isRDNA4)
			printf( "RDNA4 class.\n" );
		else if (isRDNA35)
			printf( "RDNA3.5 class.\n" );
		else if (isRDNA3)
			printf( "RDNA3 class.\n" );
		else if (isRDNA2)
			printf( "RDNA2 class.\n" );
		else if (isRDNA1)
			printf( "RDNA1 class.\n" );
		else if (isCDNA)
			printf( "CDNA class.\n" );
		else if (isGCN)
			printf( "GCN class.\n" );
		else
			printf( "unknown architecture.\n" );
	}
	else if (isIntel)
	{
		printf( "Intel.\n" );
	}
	else if (isApple)
	{
		printf( "Apple.\n" );
	}
	else
	{
		printf( "identification failed.\n" );
	}
	// create a command-queue
#if defined(__APPLE__) && defined(__MACH__)
	// Cannot find symbol for _clCreateCommandQueueWithProperties on APPLE
	cl_command_queue_properties props = CL_QUEUE_PROFILING_ENABLE;
	queue = clCreateCommandQueue( context, devices[deviceUsed], props, &error );
	if (!CHECKCL( error )) return false;
	// create a second command queue for asynchronous copies
	queue2 = clCreateCommandQueue( context, devices[deviceUsed], props, &error );
	if (!CHECKCL( error )) return false;
#else
	cl_queue_properties props[] = { CL_QUEUE_PROPERTIES, CL_QUEUE_PROFILING_ENABLE, 0 };
	queue = clCreateCommandQueueWithProperties( context, devices[deviceUsed], props, &error );
	if (!CHECKCL( error )) return false;
	// create a second command queue for asynchronous copies
	queue2 = clCreateCommandQueueWithProperties( context, devices[deviceUsed], props, &error );
	if (!CHECKCL( error )) return false;
#endif
	// cleanup
	delete[] devices;
	clStarted = true;
	return true;
}

// KillCL method
// ----------------------------------------------------------------------------
void Kernel::KillCL()
{
	if (!clStarted) return;
	// release the cached programs
	for (int s = (int)loadedKernels.size(), i = 0; i < s; i++) clReleaseProgram( loadedKernels[i]->program );
	loadedKernels.clear();
	clReleaseCommandQueue( queue2 );
	clReleaseCommandQueue( queue );
	clReleaseContext( context );
	queue = 0, queue2 = 0, context = 0, device = 0;
	delete[] log;
	log = 0;
	// reset detection state so a subsequent InitCL starts from scratch
	isNVidia = isAMD = isIntel = isApple = isOther = false;
	isAmpere = isTuring = isPascal = false;
	isAda = isBlackwell = isRubin = isHopper = false;
	isGCN = isCDNA = isRDNA1 = isRDNA2 = isRDNA3 = isRDNA35 = isRDNA4 = false;
	candoInterop = false;
	clStarted = false;
}

// CheckCLStarted method
// ----------------------------------------------------------------------------
void Kernel::CheckCLStarted()
{
	if (!clStarted) FatalError( "Call InitCL() before using OpenCL functionality." );
}

// SetArgument methods
// ----------------------------------------------------------------------------
void Kernel::SetArgument( int idx, Buffer* buffer )
{
	CheckCLStarted();
	if (!buffer)
	{
		clSetKernelArg( kernel, idx, sizeof( cl_mem ), 0 );
	}
	else
	{
		clSetKernelArg( kernel, idx, sizeof( cl_mem ), buffer->GetDevicePtr() );
		if (buffer->type & Buffer::TARGET)
		{
			if (acqBuffer) FatalError( "Kernel can take only one texture target buffer argument." );
			acqBuffer = buffer;
		}
	}
}
void Kernel::SetArgument( int idx, tinyocl::oclvec3 value )
{
	CheckCLStarted();
	float tmp[4]{};
	memcpy( tmp, &value, 12 );
	clSetKernelArg( kernel, idx, 16, &tmp );
}
void Kernel::SetArgument( int idx, cl_mem* buffer )
{
	CheckCLStarted();
	clSetKernelArg( kernel, idx, sizeof( cl_mem ), buffer );
}

// Run method
// ----------------------------------------------------------------------------
void Kernel::Run( const size_t count, const size_t localSize, cl_event* eventToWaitFor, cl_event* eventToSet )
{
	CheckCLStarted();
	cl_int error;
	if (acqBuffer)
	{
		if (!Kernel::candoInterop) FatalError( "OpenGL interop functionality required but not available." );
	#ifdef TINY_OCL_GLINTEROP
		CHECKCL( error = clEnqueueAcquireGLObjects( queue, 1, acqBuffer->GetDevicePtr(), 0, 0, 0 ) );
		CHECKCL( error = clEnqueueNDRangeKernel( queue, kernel, 1, 0, &count, localSize == 0 ? 0 : &localSize, eventToWaitFor ? 1 : 0, eventToWaitFor, eventToSet ) );
		CHECKCL( error = clEnqueueReleaseGLObjects( queue, 1, acqBuffer->GetDevicePtr(), 0, 0, 0 ) );
	#endif
	}
	else
	{
		CHECKCL( error = clEnqueueNDRangeKernel( queue, kernel, 1, 0, &count, localSize == 0 ? 0 : &localSize, eventToWaitFor ? 1 : 0, eventToWaitFor, eventToSet ) );
	}
}

void Kernel::Run2D( const oclint2 count, const oclint2 lsize, cl_event* eventToWaitFor, cl_event* eventToSet )
{
	CheckCLStarted();
	size_t workSize[2] = { (size_t)count.x, (size_t)count.y };
	size_t localSize[2];
	if (lsize.x > 0 && lsize.y > 0)
	{
		// use specified workgroup size
		localSize[0] = (size_t)lsize.x;
		localSize[1] = (size_t)lsize.y;
	}
	else
	{
		// workgroup size not specified; use something reasonable
		localSize[0] = 32;
		localSize[1] = 4;
	}
	cl_int error;
	if (acqBuffer)
	{
		if (!Kernel::candoInterop) FatalError( "OpenGL interop functionality required but not available." );
	#ifdef TINY_OCL_GLINTEROP
		CHECKCL( error = clEnqueueAcquireGLObjects( queue, 1, acqBuffer->GetDevicePtr(), 0, 0, 0 ) );
		CHECKCL( error = clEnqueueNDRangeKernel( queue, kernel, 2, 0, workSize, localSize, eventToWaitFor ? 1 : 0, eventToWaitFor, eventToSet ) );
		CHECKCL( error = clEnqueueReleaseGLObjects( queue, 1, acqBuffer->GetDevicePtr(), 0, 0, 0 ) );
	#endif
	}
	else
	{
		CHECKCL( error = clEnqueueNDRangeKernel( queue, kernel, 2, 0, workSize, localSize, eventToWaitFor ? 1 : 0, eventToWaitFor, eventToSet ) );
	}
}

#endif // TINY_OCL_IMPLEMENTATION
