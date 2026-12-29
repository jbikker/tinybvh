// TinyBVH on the GPU: build a BVH_GPU over random triangles, trace a batch of rays with OpenCL, print the hits.
// The OpenCL kernel is in this file, as source text; tinyocl (tiny_ocl.h) moves nodes, triangles and rays to the GPU.
// Console app. Build using:
// Windows: cl /O2 /EHsc /std:c++17 /I. /I.. /I../external/OpenCL/inc minimal_gpu.cpp user32.lib
// Linux:   g++ -O2 -std=c++17 -pthread -I. -I.. minimal_gpu.cpp -o minimal_gpu -lOpenCL
//          (needs your distribution's OpenCL headers and library)
// Apple:   clang++ -O2 -std=c++17 -I. -I.. minimal_gpu.cpp -o minimal_gpu -framework OpenCL

#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"
#define TINY_OCL_IMPLEMENTATION // The same for tinyocl, the small OpenCL wrapper that comes with TinyBVH.
#include "tiny_ocl.h"
#include <cstdio> // printf
#include <cstdlib> // rand, RAND_MAX
#include <cstring> // memcpy

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

// The scene: 3 vertices per triangle, each a bvhvec4: x, y, z and a free float. Builds need this 16-byte stride.
#define TRIANGLE_COUNT 8192
static bvhvec4 vertices[TRIANGLE_COUNT * 3];
// The rays: the kernel runs one thread per ray and reads the first 64 bytes of each Ray.
#define RAY_COUNT 64
#define GPU_RAY_SIZE 64

// The kernel: one thread traverses the BVH_GPU for one ray and writes the nearest hit (t, u, v, triangle) into it.
// More efficient traversal kernels can be found in the kernels folder.
static const char* kernelSource = R"cl(
struct Ray { float4 O, D, rD, hit; };
void kernel batch_nearest( global const float4* nodes, global const float4* tris, global struct Ray* rays )
{
	// A node is 4 float4s: the boxes of its two children (min, max, min, max); in .w of the first two, the children.
	global struct Ray* ray = rays + get_global_id( 0 );
	float3 O = ray->O.xyz, D = ray->D.xyz, rD = ray->rD.xyz;
	uint stack[64] = { 0, 1 }, stackPtr = 2; // entries are node * 2 + side; start with the root's two children
	while (stackPtr > 0)
	{
		uint entry = stack[--stackPtr], side = entry & 1;
		global const float4* node = nodes + (entry >> 1) * 4;
		float3 t1 = (node[side * 2].xyz - O) * rD, t2 = (node[side * 2 + 1].xyz - O) * rD;
		float3 tn = fmin( t1, t2 ), tf = fmax( t1, t2 ); // slab test: skip the child if the ray misses its box
		if (fmax( fmax( tn.x, tn.y ), fmax( tn.z, 0.0f ) ) > fmin( fmin( tf.x, tf.y ), fmin( tf.z, ray->hit.x ) )) continue;
		uint child = as_uint( node[side].w );
		// A leaf: msb set, triangle count << 24, first triangle. A triangle is vertex 0 (index in w) and 2 edges.
		if (child & 0x80000000) for (uint i = child & 0xffffff, end = i + ((child >> 24) & 127); i < end; i++)
		{
			float4 v0 = tris[i * 3], e1 = tris[i * 3 + 1], e2 = tris[i * 3 + 2];
			float3 h = cross( D, e2.xyz ), s = O - v0.xyz, q = cross( s, e1.xyz );
			float f = 1 / dot( e1.xyz, h ), u = f * dot( s, h ), v = f * dot( D, q ), t = f * dot( e2.xyz, q );
			if (u >= 0 && v >= 0 && u + v <= 1 && t > 0 && t < ray->hit.x) ray->hit = (float4)(t, u, v, v0.w);
		}
		else stack[stackPtr++] = child * 2, stack[stackPtr++] = child * 2 + 1;
	}
}
)cl";

// Helpers: a random float in 0..1 and a random vector in the unit cube.
static float R() { return rand() / (float)RAND_MAX; }
static bvhvec3 R3() { return bvhvec3( R(), R(), R() ); }

int main()
{
	// Small random triangles: the 3 vertices of each lie in a 0.1 cube at a random position.
	for (uint32_t i = 0; i < TRIANGLE_COUNT; i++)
	{
		bvhvec3 position = R3();
		for (int v = 0; v < 3; v++) vertices[i * 3 + v] = bvhvec4( position + 0.1f * R3(), 0 );
	}
	// Build a BVH in the layout the kernel reads. It also stores the triangles in leaf order, for the GPU.
	BVH_GPU bvh;
	bvh.Build( vertices, TRIANGLE_COUNT );
	// Pick the GPU (NVIDIA, then AMD, then any other), compile the kernel source, and let tinyocl wrap the program.
	if (!tinyocl::Kernel::InitCL()) { printf( "no OpenCL GPU found\n" ); return 1; }
	cl_program program = clCreateProgramWithSource( tinyocl::Kernel::GetContext(), 1, &kernelSource, 0, 0 );
	if (clBuildProgram( program, 0, 0, 0, 0, 0 ) != CL_SUCCESS) // on an error, print the compiler's log and stop
	{
		static char log[16384];
		clGetProgramBuildInfo( program, tinyocl::Kernel::GetDevice(), CL_PROGRAM_BUILD_LOG, sizeof( log ), log, 0 );
		printf( "%s\n", log );
		return 1;
	}
	tinyocl::Kernel kernel( program, (char*)"batch_nearest" );
	// GPU buffers for the BVH: the nodes, and per triangle vertex 0 (triangle index in w) and two edges.
	tinyocl::Buffer nodes( bvh.usedNodes * sizeof( BVH_GPU::BVHNode ), bvh.bvhNode );
	tinyocl::Buffer triangles( bvh.idxCount * 3 * sizeof( bvhvec4 ), (void*)bvh.orderedVerts.data );
	// A buffer of rays from in front of the cube, fanning out vertically. Copy only the 64 bytes the GPU reads.
	tinyocl::Buffer rays( RAY_COUNT * GPU_RAY_SIZE );
	unsigned char* hostRays = (unsigned char*)rays.GetHostPtr();
	for (int i = 0; i < RAY_COUNT; i++)
	{
		Ray ray( bvhvec3( 0.5f, 0.5f, -1 ), bvhvec3( 0.1f, R() - 0.5f, 2 ) );
		memcpy( hostRays + i * GPU_RAY_SIZE, &ray, GPU_RAY_SIZE );
	}
	// Copy everything to the GPU and run one thread per ray. The kernel writes each ray's nearest hit into the ray.
	nodes.CopyToDevice();
	triangles.CopyToDevice();
	rays.CopyToDevice();
	kernel.SetArguments( &nodes, &triangles, &rays );
	kernel.Run( RAY_COUNT );
	// Copy the rays back and print their hits.
	rays.CopyFromDevice();
	for (int i = 0; i < RAY_COUNT; i++)
	{
		Ray ray;
		memcpy( &ray, hostRays + i * GPU_RAY_SIZE, GPU_RAY_SIZE );
		if (ray.hit.t < BVH_FAR) printf( "ray %i: hit triangle %u at t = %f\n", i, ray.hit.prim, ray.hit.t );
		else printf( "ray %i: no hit\n", i );
	}
	return 0;
}
