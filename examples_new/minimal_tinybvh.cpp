// TinyBVH in one ray: build a BVH over a soup of random triangles, trace a ray, print the hit.
// A triangle is 3 consecutive bvhvec4 vertices. BVH::Build( .. ) builds the tree, BVH::Intersect( .. ) traces,
// and the result is in ray.hit. Console app. Build using:
// Windows: cl /O2 /EHsc /std:c++17 /I. /I.. minimal_tinybvh.cpp
// Linux:   g++ -O2 -std=c++17 -pthread -I. -I.. minimal_tinybvh.cpp -o minimal_tinybvh
// Apple:   clang++ -O2 -std=c++17 -I. -I.. minimal_tinybvh.cpp -o minimal_tinybvh

#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"
#include <cstdio> // printf
#include <cstdlib> // rand, RAND_MAX

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

// The scene: 3 vertices per triangle, each a bvhvec4: x, y, z and a free float. Builds need this 16-byte stride.
#define TRIANGLE_COUNT 8192
static bvhvec4 vertices[TRIANGLE_COUNT * 3];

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
	// Build a BVH over the triangles. The BVH does not copy the vertices: keep them alive.
	BVH bvh; // Or e.g. BVH4_CPU: Faster rays, but slower builds.
	bvh.Build( vertices, TRIANGLE_COUNT );
	// A ray from in front of the cube, pointing into it. The direction need not be normalized.
	Ray ray( bvhvec3( 0.5f, 0.5f, -1 ), bvhvec3( 0.1f, 0, 2 ) );
	// Find the nearest hit.
	bvh.Intersect( ray );
	if (ray.hit.t < BVH_FAR) printf( "hit triangle %u at t = %f\n", ray.hit.prim, ray.hit.t );
	else printf( "no hit\n" );
	return 0;
}
