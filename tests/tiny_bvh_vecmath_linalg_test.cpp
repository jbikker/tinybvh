// tom-025: TinyBVH with linalg.h (v2.2, external/linalg). One source, built twice; tools/research/tom024_check.py compares
// the two outputs (python tools/research/tom024_check.py tests/tiny_bvh_vecmath_linalg_test.cpp VECMATH_LINALG .).
// - Default build: TinyBVH's own vector types; linalg's converter extension point gives implicit conversions between
//   linalg::vec<float,3/4> and bvhvec3/bvhvec4, so linalg vectors go into Ray and come out of it without casts.
// - -DVECMATH_LINALG: TINYBVH_USE_CUSTOM_VECTOR_TYPES with linalg's types. A plain alias of every type fails: TinyBVH
//   converts vec4 to vec3 implicitly (40 lines), which linalg only offers explicitly, and a converter between two linalg
//   types is ambiguous (it enables a constructor and a conversion operator at once). So bvhvec4 is a thin wrapper.
// Both builds trace the same rays on Sponza through BVH::Build, BVH::BuildHQ and a two-instance TLAS, and print a hash of
// every hit (prim, t, u, v bits) plus the sizes of TinyBVH's public structs. The hashes must be equal.
// Usage: tiny_bvh_vecmath_linalg_test [scene] - default ./testdata/cryteksponza.bin.

#define _CRT_SECURE_NO_WARNINGS // fopen
#include "external/linalg/linalg.h"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#ifdef VECMATH_LINALG

// User glue: linalg's types for TinyBVH.
namespace linalg
{
// bvhvec3( 0 ): the literal 0 also matches vec( const T* ); a converter from int makes the scalar constructor win.
template <class T, int M> struct converter<vec<T, M>, int> { constexpr vec<T, M> operator()( const int s ) const { return vec<T, M>( (T)s ); } };
}
namespace lx
{
using float3 = linalg::vec<float, 3>;
// TinyBVH converts vec4 to vec3 implicitly; linalg does not, so the 4-vector is a linalg::vec with that conversion.
struct float4 : linalg::vec<float, 4>
{
	using base = linalg::vec<float, 4>;
	using base::base;
	float4() = default;
	constexpr float4( const base& v ) : base( v ) {}
	constexpr operator float3() const { return float3( x, y, z ); }
};
// linalg's operators only match linalg::vec itself, so float4 forwards to them.
inline float4 operator-( const float4& a ) { return -(const float4::base&)a; }
inline float4 operator+( const float4& a, const float4& b ) { return (const float4::base&)a + (const float4::base&)b; }
inline float4 operator-( const float4& a, const float4& b ) { return (const float4::base&)a - (const float4::base&)b; }
inline float4 operator*( const float4& a, const float4& b ) { return (const float4::base&)a * (const float4::base&)b; }
inline float4 operator*( const float4& a, const float b ) { return (const float4::base&)a * b; }
inline float4 operator*( const float b, const float4& a ) { return b * (const float4::base&)a; }
inline float4 operator/( const float b, const float4& a ) { return b / (const float4::base&)a; }
inline void operator+=( float4& a, const float4& b ) { (float4::base&)a += (const float4::base&)b; }
inline float4 operator+( const float4& a, const float3& b ) { return float4( a.x + b.x, a.y + b.y, a.z + b.z, a.w ); }
}
// TinyBVH reads a matrix as 16 floats, row by row (translation in [3], [7], [11]), identity by default. linalg's mat is
// column-major and its operator[] returns a column, so the matrix is a plain struct.
struct Mat4
{
	float cell[16] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
	float& operator[]( int i ) { return cell[i]; }
	const float& operator[]( int i ) const { return cell[i]; }
	Mat4& operator+=( const Mat4& a ) { for (int i = 0; i < 16; i++) cell[i] += a.cell[i]; return *this; }
};
namespace tinybvh
{
using bvhint2 = linalg::vec<int32_t, 2>;
using bvhint3 = linalg::vec<int32_t, 3>;
using bvhuint2 = linalg::vec<uint32_t, 2>;
using bvhuint3 = linalg::vec<uint32_t, 3>;
using bvhuint4 = linalg::vec<uint32_t, 4>;
using bvhvec2 = linalg::vec<float, 2>;
using bvhvec3 = linalg::vec<float, 3>;
using bvhvec4 = lx::float4;
using bvhdbl3 = linalg::vec<double, 3>; // linalg's operators take double * float, as TinyBVH needs
using bvhmat4 = Mat4;
}
#define TINYBVH_USE_CUSTOM_VECTOR_TYPES

#endif // VECMATH_LINALG

#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"

#ifndef VECMATH_LINALG
// User glue for TinyBVH's own types: implicit conversions both ways, through linalg's converter extension point.
namespace linalg
{
template <> struct converter<vec<float, 3>, tinybvh::bvhvec3> { vec<float, 3> operator()( const tinybvh::bvhvec3& v ) const { return { v.x, v.y, v.z }; } };
template <> struct converter<tinybvh::bvhvec3, vec<float, 3>> { tinybvh::bvhvec3 operator()( const vec<float, 3>& v ) const { return tinybvh::bvhvec3( v.x, v.y, v.z ); } };
template <> struct converter<vec<float, 4>, tinybvh::bvhvec4> { vec<float, 4> operator()( const tinybvh::bvhvec4& v ) const { return { v.x, v.y, v.z, v.w }; } };
template <> struct converter<tinybvh::bvhvec4, vec<float, 4>> { tinybvh::bvhvec4 operator()( const vec<float, 4>& v ) const { return tinybvh::bvhvec4( v.x, v.y, v.z, v.w ); } };
}
#endif

using namespace tinybvh;
using float3 = linalg::vec<float, 3>;
using float4x4 = linalg::mat<float, 4, 4>;

static uint64_t hashValue = 14695981039346656037ull; // FNV-1a over the hit records
static void Hash( const void* p, size_t n ) { for (size_t i = 0; i < n; i++) hashValue = (hashValue ^ ((const uint8_t*)p)[i]) * 1099511628211ull; }

// rays from a fixed eye over a 256 x 256 grid, made with linalg; both builds pass linalg vectors to Ray as they are
static std::vector<Ray> MakeRays()
{
	std::vector<Ray> rays;
	const float3 eye( -40, 8, -1 ); // inside the atrium, looking down the long axis
	for (int y = 0; y < 256; y++) for (int x = 0; x < 256; x++)
	{
		const float3 D = float3( 1, 0, 0 ) + float3( 0, (y - 128) / 160.0f, (x - 128) / 160.0f );
		rays.push_back( Ray( eye, D ) );
	}
	return rays;
}

static void Report( const char* name, std::vector<Ray>& rays, BVH* bvh )
{
	hashValue = 14695981039346656037ull;
	uint32_t hits = 0, occluded = 0;
	for (Ray& r : rays)
	{
		Ray s = r;
		bvh->Intersect( r );
		if (r.hit.t < BVH_FAR) hits++;
		Hash( &r.hit.prim, 4 ), Hash( &r.hit.t, 4 ), Hash( &r.hit.u, 4 ), Hash( &r.hit.v, 4 );
		if (bvh->IsOccluded( s )) occluded++;
	}
	printf( "%s: %u rays, %u hits, %u occluded, hash %016llx\n", name, (uint32_t)rays.size(), hits, occluded, (unsigned long long)hashValue );
}

int main( int argc, char** argv )
{
#ifdef VECMATH_LINALG
	printf( "types: linalg.h (TINYBVH_USE_CUSTOM_VECTOR_TYPES)\n" );
#else
	printf( "types: TinyBVH default, linalg.h at the API boundary\n" );
#endif
	printf( "sizes: Ray %zu, Intersection %zu, BVHNode %zu, BLASInstance %zu, bvhvec2 %zu, bvhvec3 %zu, bvhvec4 %zu, bvhmat4 %zu\n",
		sizeof( Ray ), sizeof( Intersection ), sizeof( BVH::BVHNode ), sizeof( BLASInstance ),
		sizeof( bvhvec2 ), sizeof( bvhvec3 ), sizeof( bvhvec4 ), sizeof( bvhmat4 ) );
	const char* file = argc > 1 ? argv[1] : "./testdata/cryteksponza.bin";
	FILE* f = fopen( file, "rb" );
	uint32_t n = 0;
	if (!f || fread( &n, 4, 1, f ) != 1 || !n) { printf( "cannot read %s\n", file ); return 1; }
#ifdef VECMATH_LINALG
	std::vector<bvhvec4> verts( (size_t)n * 3 ); // bvhvec4 is-a linalg::vec<float,4>
	const bvhvec4* v = verts.data();
#else
	std::vector<linalg::vec<float, 4>> verts( (size_t)n * 3 ); // the application's own linalg array
	const bvhvec4* v = (const bvhvec4*)verts.data(); // same layout; the builder reads vertices without assuming alignment
#endif
	const bool ok = fread( verts.data(), 48, n, f ) == n;
	fclose( f );
	if (!ok) { printf( "short read %s\n", file ); return 1; }
	std::vector<Ray> rays = MakeRays(), rays2 = rays, rays3 = rays;
	BVH quick, hq;
	quick.Build( v, n );
	Report( "BVH::Build", rays, &quick );
	hq.BuildHQ( v, n );
	Report( "BVH::BuildHQ", rays2, &hq );
	// a TLAS over two instances of the HQ tree: one at the default (identity) transform, one moved by linalg. linalg
	// uses column vectors as TinyBVH does, but stores columns: element (row r, column c) is M[c][r].
	BLASInstance inst[2] = { BLASInstance( 0 ), BLASInstance( 0 ) };
	const float4x4 M = linalg::pose_matrix( linalg::rotation_quat( float3( 0, 1, 0 ), 0.3f ), float3( -25, 2, 3 ) );
	for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) inst[1].transform[r * 4 + c] = M[c][r];
	BVHBase* blasList[1] = { &hq };
	BVH tlas;
	tlas.Build( inst, 2, blasList, 1 );
	Report( "TLAS", rays3, &tlas );
	printf( "translation in cells 3, 7, 11: %.1f %.1f %.1f\n", inst[1].transform[3], inst[1].transform[7], inst[1].transform[11] );
	return 0;
}
