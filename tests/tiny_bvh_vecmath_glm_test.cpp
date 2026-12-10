// TinyBVH with GLM's vector types (TINYBVH_USE_CUSTOM_VECTOR_TYPES) against TinyBVH's own types: BVH::Build and
// BuildHQ on Sponza must give bit-identical Intersect hits. Both builds live in this file: TinyBVH is included a
// second time with its own types, its namespace renamed to tinybvh_ref. glm::mat4 cannot be bvhmat4 (TinyBVH reads
// 16 floats row by row, glm::mat4[i] is a column), and glm::dvec3 cannot be bvhdbl3 (TinyBVH multiplies it by float).
// Usage: tiny_bvh_vecmath_glm_test [scene] - default ./testdata/cryteksponza.bin.

#define _CRT_SECURE_NO_WARNINGS // fopen
#include "external/glm/glm.hpp"
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <vector>

struct Mat4 // bvhmat4: 16 floats, row by row
{
	float cell[16] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
	float& operator[]( int i ) { return cell[i]; }
	const float& operator[]( int i ) const { return cell[i]; }
};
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
#define TINYBVH_USE_CUSTOM_VECTOR_TYPES
#define NO_DOUBLE_PRECISION_SUPPORT // bvhdbl3: see above
#define TINYBVH_IMPLEMENTATION
#if defined __GNUC__ && !defined __clang__ // gcc -O3: false "maybe uninitialized" in CWBVH8_AMD_HW::ConvertFrom with GLM's types
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#endif
#include "tiny_bvh.h"
#if defined __GNUC__ && !defined __clang__
#pragma GCC diagnostic pop
#endif

// the reference: TinyBVH again, with its own types, in namespace tinybvh_ref
#undef TINYBVH_USE_CUSTOM_VECTOR_TYPES
#undef TINY_BVH_H_
#undef TINY_BVH_BASE_H_
#undef TINY_BVH_BASE_H_IMPL
#undef TINY_BVH_X86_FLOAT_H_
#undef TINY_BVH_X86_DOUBLE_H_
#undef TINY_BVH_ARM_FLOAT_H_
#undef TINY_BVH_ARM_DOUBLE_H_
#undef TINY_BVH_GPU_H_
#undef TINY_BVH_X86_FLOAT_H_IMPL
#undef TINY_BVH_X86_DOUBLE_H_IMPL
#undef TINY_BVH_ARM_FLOAT_H_IMPL
#undef TINY_BVH_ARM_DOUBLE_H_IMPL
#undef TINY_BVH_GPU_H_IMPL
#undef TINYBVH_SORT8 // tiny_bvh_x86_float.h leaves this one defined
#define tinybvh tinybvh_ref
#include "tiny_bvh.h"
#undef tinybvh

static int failures = 0;
static uint32_t seed = 0x13579bd;
static float Rand() { seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5; return (seed >> 8) * (1.0f / 16777216.0f); }
static void Check( const bool ok, const char* what ) { printf( "%-60s %s\n", what, ok ? "ok" : "FAIL" ); if (!ok) failures++; }

int main( int argc, char** argv )
{
	const char* fileName = argc > 1 ? argv[1] : "./testdata/cryteksponza.bin";
	FILE* f = fopen( fileName, "rb" );
	uint32_t triCount = 0;
	std::vector<glm::vec4> scene;
	if (f && fread( &triCount, 4, 1, f ) == 1 && triCount > 0)
	{
		scene.resize( (size_t)triCount * 3 );
		if (fread( scene.data(), 48, triCount, f ) != triCount) scene.clear();
	}
	if (f) fclose( f );
	if (scene.empty()) { printf( "could not read %s - FAILED\n", fileName ); return 1; }
	Check( sizeof( glm::vec3 ) == sizeof( tinybvh_ref::bvhvec3 ) && sizeof( glm::vec4 ) == sizeof( tinybvh_ref::bvhvec4 ), "glm::vec3 and glm::vec4 have TinyBVH's sizes" );
	const tinybvh_ref::bvhvec4* refScene = (const tinybvh_ref::bvhvec4*)scene.data(); // the same 16-byte vertices
	// rays between random points of the scene box, and from outside it
	tinybvh::BVH probe;
	probe.Build( scene.data(), triCount );
	const glm::vec3 lo = probe.bvhNode[0].aabbMin, hi = probe.bvhNode[0].aabbMax, ext = hi - lo;
	const uint32_t N = 200000;
	std::vector<glm::vec3> O( N ), D( N );
	for (uint32_t i = 0; i < N; i++)
	{
		const glm::vec3 a = lo + ext * glm::vec3( Rand(), Rand(), Rand() ), b = lo + ext * glm::vec3( Rand(), Rand(), Rand() );
		O[i] = (i & 1) ? a : (lo + hi) * 0.5f + glm::vec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) * (2.0f * glm::length( ext ));
		D[i] = glm::normalize( b - O[i] );
	}
	for (int hq = 0; hq < 2; hq++)
	{
		tinybvh::BVH bvh;
		tinybvh_ref::BVH ref;
		if (hq) bvh.BuildHQ( scene.data(), triCount ), ref.BuildHQ( refScene, triCount );
		else bvh.Build( scene.data(), triCount ), ref.Build( refScene, triCount );
		uint32_t hits = 0, differ = 0;
		for (uint32_t i = 0; i < N; i++)
		{
			tinybvh::Ray a( O[i], D[i] );
			tinybvh_ref::Ray b( tinybvh_ref::bvhvec3( O[i].x, O[i].y, O[i].z ), tinybvh_ref::bvhvec3( D[i].x, D[i].y, D[i].z ) );
			bvh.Intersect( a ), ref.Intersect( b );
			hits += a.hit.t < BVH_FAR;
			differ += memcmp( &a.hit.t, &b.hit.t, 4 ) || memcmp( &a.hit.u, &b.hit.u, 4 ) || memcmp( &a.hit.v, &b.hit.v, 4 ) || a.hit.prim != b.hit.prim;
		}
		char what[96];
		snprintf( what, sizeof( what ), "%s: %u nodes vs %u, %u of %u rays hit, %u differ", hq ? "BuildHQ" : "Build", bvh.usedNodes, ref.usedNodes, hits, N, differ );
		Check( bvh.usedNodes == ref.usedNodes && hits > N / 4 && differ == 0, what );
	}
	printf( failures ? "%d tests FAILED\n" : "all tests passed\n", failures );
	return failures ? 1 : 0;
}
