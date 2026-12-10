// TinyBVH with Eigen: minimal_glm.cpp, with Eigen instead of GLM. Eigen's types cannot become TinyBVH's vector
// types (TinyBVH reads .x members, Eigen has x() functions, and Eigen's * is a matrix product), so TinyBVH keeps its
// own types and Eigen data goes in at the API: the columns of a Matrix4Xf are bvhvec4 vertices, used without a copy.
// Console app. Build using:
// Windows: cl /O2 /EHsc /std:c++17 /I. /I.. minimal_eigen.cpp
// Linux:   g++ -O2 -std=c++17 -pthread -I. -I.. minimal_eigen.cpp -o minimal_eigen
// Apple:   clang++ -O2 -std=c++17 -I. -I.. minimal_eigen.cpp -o minimal_eigen

#include "external/eigen/Eigen/Core" // Eigen, header-only; ships with TinyBVH in external/.
#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"
#include <cstdio> // printf
#include <cstdlib> // rand, RAND_MAX

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

// The scene: one column per vertex, 3 per triangle: x, y, z and a free float. Builds need this 16-byte stride.
#define TRIANGLE_COUNT 8192
static Eigen::Matrix4Xf vertices( 4, TRIANGLE_COUNT * 3 );

// Helpers: a random float in 0..1; a random vector in the unit cube; an Eigen vector as a TinyBVH vector.
static float R() { return rand() / (float)RAND_MAX; }
static Eigen::Vector3f R3() { return Eigen::Vector3f( R(), R(), R() ); }
static bvhvec3 ToBVH( const Eigen::Vector3f& v ) { return bvhvec3( v.x(), v.y(), v.z() ); }

int main()
{
	// Small random triangles: the 3 vertices of each lie in a 0.1 cube at a random position.
	for (uint32_t i = 0; i < TRIANGLE_COUNT; i++)
	{
		Eigen::Vector3f position = R3();
		for (int v = 0; v < 3; v++) vertices.col( i * 3 + v ) << position + 0.1f * R3(), 0; // x, y, z, then w = 0
	}
	// Build a BVH over the triangles. The columns are bvhvec4s in memory, so Build reads them in place. The BVH does
	// not copy the vertices: keep them alive.
	BVH bvh; // Or e.g. BVH4_CPU: Faster rays, but slower builds.
	bvh.Build( (const bvhvec4*)vertices.data(), TRIANGLE_COUNT );
	// A ray from in front of the cube, pointing into it. The direction need not be normalized.
	const Eigen::Vector3f O( 0.5f, 0.5f, -1 ), D( 0.1f, 0, 2 );
	Ray ray( ToBVH( O ), ToBVH( D ) );
	// Find the nearest hit, and compute the hit point with Eigen.
	bvh.Intersect( ray );
	if (ray.hit.t < BVH_FAR)
	{
		Eigen::Vector3f I = O + ray.hit.t * D;
		printf( "hit triangle %u at t = %f, %f from the origin\n", ray.hit.prim, ray.hit.t, I.norm() );
	}
	else printf( "no hit\n" );
	return 0;
}
