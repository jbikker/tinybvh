// TinyBVH with GLM: minimal_tinybvh.cpp, with GLM's vector types instead of TinyBVH's own. Define
// TINYBVH_USE_CUSTOM_VECTOR_TYPES and name your types in namespace tinybvh before the include; TinyBVH then takes
// and returns glm::vec3 and glm::vec4 everywhere. Console app. Build using:
// Windows: cl /O2 /EHsc /std:c++17 /I. /I.. minimal_glm.cpp
// Linux:   g++ -O2 -std=c++17 -pthread -I. -I.. minimal_glm.cpp -o minimal_glm
// Apple:   clang++ -O2 -std=c++17 -I. -I.. minimal_glm.cpp -o minimal_glm

// Keep GLM's default (packed) types: GLM_FORCE_DEFAULT_ALIGNED_GENTYPES breaks the TinyBVH build.
#include "external/glm/glm.hpp" // GLM, header-only; ships with TinyBVH in external/.
#include <cstdio> // printf
#include <cstdlib> // rand, RAND_MAX

// TinyBVH reads a matrix as 16 floats, row by row, but glm::mat4[i] is a column. So bvhmat4 is a plain 4x4 array.
struct Mat4
{
	float cell[16] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
	float& operator[]( int i ) { return cell[i]; }
	const float& operator[]( int i ) const { return cell[i]; }
};
// The types TinyBVH uses, all from GLM except the matrix.
namespace tinybvh
{
using bvhint2 = glm::ivec2;
using bvhint3 = glm::ivec3;
using bvhuint2 = glm::uvec2;
using bvhuint3 = glm::uvec3;
using bvhuint4 = glm::uvec4;
using bvhvec2 = glm::vec2;
using bvhvec3 = glm::vec3;
using bvhvec4 = glm::vec4;
using bvhmat4 = Mat4;
}
#define TINYBVH_USE_CUSTOM_VECTOR_TYPES // Before the include: use the types above.
#define NO_DOUBLE_PRECISION_SUPPORT // Leaves out BVH_Double; it would need bvhdbl3 with double * float math.
#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

// The scene: 3 vertices per triangle, each a glm::vec4: x, y, z and a free float. Builds need this 16-byte stride.
#define TRIANGLE_COUNT 8192
static glm::vec4 vertices[TRIANGLE_COUNT * 3];

// Helpers: a random float in 0..1 and a random vector in the unit cube.
static float R() { return rand() / (float)RAND_MAX; }
static glm::vec3 R3() { return glm::vec3( R(), R(), R() ); }

int main()
{
	// Small random triangles: the 3 vertices of each lie in a 0.1 cube at a random position.
	for (uint32_t i = 0; i < TRIANGLE_COUNT; i++)
	{
		glm::vec3 position = R3();
		for (int v = 0; v < 3; v++) vertices[i * 3 + v] = glm::vec4( position + 0.1f * R3(), 0 );
	}
	// Build a BVH over the triangles. The BVH does not copy the vertices: keep them alive.
	BVH bvh; // Or e.g. BVH4_CPU: Faster rays, but slower builds.
	bvh.Build( vertices, TRIANGLE_COUNT );
	// A ray from in front of the cube, pointing into it. The direction need not be normalized.
	Ray ray( glm::vec3( 0.5f, 0.5f, -1 ), glm::vec3( 0.1f, 0, 2 ) );
	// Find the nearest hit. The hit point is a glm::vec3 too, so GLM's functions work on it.
	bvh.Intersect( ray );
	if (ray.hit.t < BVH_FAR)
	{
		glm::vec3 I = ray.O + ray.hit.t * ray.D;
		printf( "hit triangle %u at t = %f, %f from the origin\n", ray.hit.prim, ray.hit.t, glm::length( I ) );
	}
	else printf( "no hit\n" );
	return 0;
}
