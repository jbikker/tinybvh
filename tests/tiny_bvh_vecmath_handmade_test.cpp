// TinyBVH with HandmadeMath (external/HandmadeMath/HandmadeMath.h): BVH::Build and BVH::BuildHQ on Sponza from an
// array of HMM_Vec4, rays made from HMM_Vec3, then Intersect; every hit (t, u, v, prim) must equal the hit of TinyBVH
// on its own vertex array bit for bit (tests/tiny_bvh_vecmath_ref.cpp, the same TinyBVH in a second translation unit).
// HandmadeMath's types cannot stand in for TinyBVH's through TINYBVH_USE_CUSTOM_VECTOR_TYPES: their members are X, Y,
// Z, W (TinyBVH uses x, y, z, w), they are C unions without constructors, and there are no int, unsigned or double
// vectors. So TinyBVH keeps its own types, and the application converts at the API boundary: an HMM_Vec4 array is
// passed as is (same 16-byte layout), and two one-line functions turn HMM_Vec3 into bvhvec3 and back.
// Build: cl /O2 /EHsc /std:c++17 /I. tests/tiny_bvh_vecmath_handmade_test.cpp tests/tiny_bvh_vecmath_ref.cpp
//        g++ -O2 -std=c++17 -I. tests/tiny_bvh_vecmath_handmade_test.cpp tests/tiny_bvh_vecmath_ref.cpp
// Run from the repository root.

#define _CRT_SECURE_NO_WARNINGS // fopen
#include "external/HandmadeMath/HandmadeMath.h"
#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#include <cstdio>
#include <cstring>
#include <vector>

using namespace tinybvh;

// The glue: HandmadeMath's vertex array is TinyBVH's (x, y, z, w: 16 bytes), and vectors convert both ways.
static_assert( sizeof( HMM_Vec4 ) == sizeof( bvhvec4 ), "an HMM_Vec4 must be 16 bytes: x, y, z, w" );
static const bvhvec4* AsTinyBVH( const HMM_Vec4* v ) { return (const bvhvec4*)v; }
static bvhvec3 ToTinyBVH( const HMM_Vec3 v ) { return bvhvec3( v.X, v.Y, v.Z ); }
static HMM_Vec3 ToHMM( const bvhvec3 v ) { return HMM_V3( v.x, v.y, v.z ); }

void VecmathReference( const float* verts, const uint32_t triCount, const float* rays, const uint32_t rayCount, const bool hq,
	float* t, float* u, float* v, uint32_t* prim );

int main()
{
	// Sponza: a triangle count, then 3 vertices of 4 floats per triangle
	FILE* f = fopen( "testdata/cryteksponza.bin", "rb" );
	uint32_t tris = 0;
	if (!f || fread( &tris, 4, 1, f ) != 1) { printf( "testdata/cryteksponza.bin not found - FAILED\n" ); return 1; }
	std::vector<float> raw( (size_t)tris * 12 );
	if (fread( raw.data(), 48, tris, f ) != tris) { printf( "short read - FAILED\n" ); return 1; }
	fclose( f );
	std::vector<HMM_Vec4> verts( (size_t)tris * 3 );
	for (size_t i = 0; i < verts.size(); i++) verts[i] = HMM_V4( raw[i * 4], raw[i * 4 + 1], raw[i * 4 + 2], raw[i * 4 + 3] );
	// rays from random points in the scene box, in random directions; half with a limited tmax
	float lo[3] = { 1e30f, 1e30f, 1e30f }, hi[3] = { -1e30f, -1e30f, -1e30f };
	for (size_t i = 0; i < raw.size(); i++) if (i % 4 < 3) lo[i % 4] = tinybvh_min( lo[i % 4], raw[i] ), hi[i % 4] = tinybvh_max( hi[i % 4], raw[i] );
	const uint32_t N = 100000;
	std::vector<float> rays( (size_t)N * 8 );
	uint32_t seed = 0x2468ace;
	auto rnd = [&]() { seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5; return (seed >> 8) * (1.0f / 16777216.0f); };
	for (uint32_t i = 0; i < N; i++)
	{
		float* r = &rays[(size_t)i * 8];
		for (int k = 0; k < 3; k++) r[k] = lo[k] + (hi[k] - lo[k]) * rnd();
		const HMM_Vec3 D = HMM_NormV3( HMM_V3( rnd() - 0.5f, rnd() - 0.5f, rnd() - 0.5f ) );
		r[3] = i % 2 ? BVH_FAR : rnd() * 5, r[4] = D.X, r[5] = D.Y, r[6] = D.Z;
	}
	int failures = 0;
	for (int hq = 0; hq < 2; hq++)
	{
		std::vector<float> t( N ), u( N ), v( N );
		std::vector<uint32_t> prim( N );
		VecmathReference( raw.data(), tris, rays.data(), N, hq != 0, t.data(), u.data(), v.data(), prim.data() );
		BVH bvh;
		if (hq) bvh.BuildHQ( AsTinyBVH( verts.data() ), tris ); else bvh.Build( AsTinyBVH( verts.data() ), tris );
		uint32_t hits = 0, differ = 0;
		for (uint32_t i = 0; i < N; i++)
		{
			const float* r = &rays[(size_t)i * 8];
			const HMM_Vec3 O = HMM_V3( r[0], r[1], r[2] ), D = HMM_V3( r[4], r[5], r[6] ); // the application's vectors
			Ray ray( ToTinyBVH( O ), ToTinyBVH( D ), r[3] );
			bvh.Intersect( ray );
			const HMM_Vec3 I = ToHMM( ray.O + ray.hit.t * ray.D ); // and back, e.g. for the hit point
			(void)I;
			hits += ray.hit.t < r[3] ? 1 : 0;
			differ += memcmp( &ray.hit.t, &t[i], 4 ) || memcmp( &ray.hit.u, &u[i], 4 ) || memcmp( &ray.hit.v, &v[i], 4 ) || ray.hit.prim != prim[i];
		}
		printf( "HandmadeMath data, BVH::%s on Sponza: %u rays, %u hits, %u differ from TinyBVH's own types %s\n", hq ? "BuildHQ" : "Build", N, hits, differ, differ ? "FAIL" : "ok" );
		failures += differ ? 1 : 0;
	}
	printf( failures ? "%d tests FAILED\n" : "all tests passed\n", failures );
	return failures ? 1 : 0;
}
