// TinyBVH with Imath's vector types (external/Imath, headers only), through TINYBVH_USE_CUSTOM_VECTOR_TYPES: BVH::Build
// and BVH::BuildHQ on Sponza, then Intersect; every hit (t, u, v, prim) must equal TinyBVH's own types' hit bit for bit
// (tests/tiny_bvh_vecmath_ref.cpp, the same TinyBVH in a second translation unit).
// Imath's types work for all of TinyBVH's types but two, which need user glue (below):
// - bvhvec4: Imath's Vec3( const Vec4& ) divides x, y and z by w, and TinyBVH makes a bvhvec3 from each bvhvec4
//   vertex, whose w is free (the testdata scenes keep a colour there). A small 4-float struct takes its place.
// - bvhmat4: TinyBVH reads a matrix as 16 floats, row by row, and uses m[i] for float i; Imath's M44f[i] is a row.
// One operator TinyBVH uses is missing in Imath: float - Vec3 (VoxelSet::GetNormal); it is added to Imath's namespace.
// Build: cl /O2 /EHsc /std:c++17 /I. tests/tiny_bvh_vecmath_imath_test.cpp tests/tiny_bvh_vecmath_ref.cpp
//        g++ -O2 -std=c++17 -I. tests/tiny_bvh_vecmath_imath_test.cpp tests/tiny_bvh_vecmath_ref.cpp
// Run from the repository root; with VECMATH_PLAIN_ALIAS defined it uses Imath's V4f and M44f, to show the trap.

#define _CRT_SECURE_NO_WARNINGS // fopen
#include "external/Imath/ImathVec.h"
#include "external/Imath/ImathMatrix.h"
#include <cstdio>
#include <cstring>
#include <vector>

namespace IMATH_INTERNAL_NAMESPACE // Imath_3_2: where V3f is declared, so that TinyBVH's code finds the operator
{
inline V3f operator-( const float a, const V3f& b ) { return V3f( a - b.x, a - b.y, a - b.z ); }
}
// A vertex: x, y, z and a free float, converted to and from Imath's V3f without a divide.
struct Vertex4
{
	float x = 0, y = 0, z = 0, w = 0;
	Vertex4() = default;
	explicit Vertex4( const float a ) : x( a ), y( a ), z( a ), w( a ) {}
	Vertex4( const float a, const float b, const float c, const float d ) : x( a ), y( b ), z( c ), w( d ) {}
	Vertex4( const Imath::V3f& v, const float d = 0 ) : x( v.x ), y( v.y ), z( v.z ), w( d ) {}
	operator Imath::V3f() const { return Imath::V3f( x, y, z ); }
	float& operator[]( const int i ) { return (&x)[i]; }
	const float& operator[]( const int i ) const { return (&x)[i]; }
	// the arithmetic TinyBVH does on vertices (spatial splits, hair curves)
	Vertex4 operator+( const Vertex4& b ) const { return Vertex4( x + b.x, y + b.y, z + b.z, w + b.w ); }
	Vertex4 operator-( const Vertex4& b ) const { return Vertex4( x - b.x, y - b.y, z - b.z, w - b.w ); }
	Vertex4 operator*( const Vertex4& b ) const { return Vertex4( x * b.x, y * b.y, z * b.z, w * b.w ); }
	Vertex4 operator*( const float s ) const { return Vertex4( x * s, y * s, z * s, w * s ); }
	Vertex4 operator-() const { return Vertex4( -x, -y, -z, -w ); }
	void operator+=( const Vertex4& b ) { x += b.x, y += b.y, z += b.z, w += b.w; }
};
inline Vertex4 operator*( const float s, const Vertex4& v ) { return v * s; }
// A matrix: 16 floats, row by row.
struct Mat4
{
	float cell[16] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
	float& operator[]( const int i ) { return cell[i]; }
	const float& operator[]( const int i ) const { return cell[i]; }
};
namespace tinybvh
{
using bvhint2 = Imath::V2i;
using bvhint3 = Imath::V3i;
using bvhuint2 = Imath::Vec2<unsigned int>;
using bvhuint3 = Imath::Vec3<unsigned int>;
using bvhuint4 = Imath::Vec4<unsigned int>;
using bvhvec2 = Imath::V2f;
using bvhvec3 = Imath::V3f;
#ifdef VECMATH_PLAIN_ALIAS
using bvhvec4 = Imath::V4f;
using bvhmat4 = Imath::M44f;
#else
using bvhvec4 = Vertex4;
using bvhmat4 = Mat4;
#endif
using bvhdbl3 = Imath::V3d;
}
#define TINYBVH_USE_CUSTOM_VECTOR_TYPES
#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"

void VecmathReference( const float* verts, const uint32_t triCount, const float* rays, const uint32_t rayCount, const bool hq,
	float* t, float* u, float* v, uint32_t* prim );

using namespace tinybvh;

int main()
{
	// Sponza: a triangle count, then 3 vertices of 4 floats per triangle
	FILE* f = fopen( "testdata/cryteksponza.bin", "rb" );
	uint32_t tris = 0;
	if (!f || fread( &tris, 4, 1, f ) != 1) { printf( "testdata/cryteksponza.bin not found - FAILED\n" ); return 1; }
	std::vector<float> raw( (size_t)tris * 12 );
	if (fread( raw.data(), 48, tris, f ) != tris) { printf( "short read - FAILED\n" ); return 1; }
	fclose( f );
	std::vector<bvhvec4> verts( (size_t)tris * 3 );
	for (size_t i = 0; i < verts.size(); i++) verts[i] = bvhvec4( raw[i * 4], raw[i * 4 + 1], raw[i * 4 + 2], raw[i * 4 + 3] );
	// rays from random points in the scene box, in random directions; half with a limited tmax
	float lo[3] = { 1e30f, 1e30f, 1e30f }, hi[3] = { -1e30f, -1e30f, -1e30f };
	for (size_t i = 0; i < raw.size(); i++) if (i % 4 < 3) lo[i % 4] = std::min( lo[i % 4], raw[i] ), hi[i % 4] = std::max( hi[i % 4], raw[i] );
	const uint32_t N = 100000;
	std::vector<float> rays( (size_t)N * 8 );
	uint32_t seed = 0x2468ace;
	auto rnd = [&]() { seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5; return (seed >> 8) * (1.0f / 16777216.0f); };
	for (uint32_t i = 0; i < N; i++)
	{
		float* r = &rays[(size_t)i * 8];
		for (int k = 0; k < 3; k++) r[k] = lo[k] + (hi[k] - lo[k]) * rnd();
		const Imath::V3f D = Imath::V3f( rnd() - 0.5f, rnd() - 0.5f, rnd() - 0.5f ).normalized();
		r[3] = i % 2 ? BVH_FAR : rnd() * 5, r[4] = D.x, r[5] = D.y, r[6] = D.z;
	}
	int failures = 0;
	for (int hq = 0; hq < 2; hq++)
	{
		std::vector<float> t( N ), u( N ), v( N );
		std::vector<uint32_t> prim( N );
		VecmathReference( raw.data(), tris, rays.data(), N, hq != 0, t.data(), u.data(), v.data(), prim.data() );
		BVH bvh;
		if (hq) bvh.BuildHQ( verts.data(), tris ); else bvh.Build( verts.data(), tris );
		uint32_t hits = 0, differ = 0;
		for (uint32_t i = 0; i < N; i++)
		{
			const float* r = &rays[(size_t)i * 8];
			Ray ray( Imath::V3f( r[0], r[1], r[2] ), Imath::V3f( r[4], r[5], r[6] ), r[3] );
			bvh.Intersect( ray );
			hits += ray.hit.t < r[3] ? 1 : 0;
			differ += memcmp( &ray.hit.t, &t[i], 4 ) || memcmp( &ray.hit.u, &u[i], 4 ) || memcmp( &ray.hit.v, &v[i], 4 ) || ray.hit.prim != prim[i];
		}
		printf( "Imath types, BVH::%s on Sponza: %u rays, %u hits, %u differ from TinyBVH's own types %s\n", hq ? "BuildHQ" : "Build", N, hits, differ, differ ? "FAIL" : "ok" );
		failures += differ ? 1 : 0;
	}
	printf( failures ? "%d tests FAILED\n" : "all tests passed\n", failures );
	return failures ? 1 : 0;
}
