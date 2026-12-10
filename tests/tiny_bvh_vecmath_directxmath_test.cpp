// tom-024: TinyBVH with DirectXMath. One source, built twice; tools/research/tom024_check.py compares the two outputs.
// - Default build: TinyBVH's own vector types; DirectXMath only at the API boundary (XMStoreFloat3 into a Ray through a
//   cast, XMStoreFloat4x4 into a BLASInstance transform). Layouts match, so the casts are exact.
// - -DVECMATH_DXMATH: TINYBVH_USE_CUSTOM_VECTOR_TYPES with types derived from the DirectXMath storage types. Aliasing
//   XMFLOAT3 & co. directly cannot work: TinyBVH needs operator[] and constructors, which only a member can supply.
// Both builds trace the same rays on Sponza through BVH::Build, BVH::BuildHQ and a two-instance TLAS, and print a hash of
// every hit (prim, t, u, v bits) plus the sizes of TinyBVH's public structs. The hashes must be equal.
// Usage: tiny_bvh_vecmath_directxmath_test [scene] - default ./testdata/cryteksponza.bin.

// Windows: the Windows SDK's DirectXMath.h. Linux and macOS: external/DirectXMath (tag jun2026, with dotnet/runtime's sal.h),
// e.g. g++ -O2 -std=c++17 -mavx2 -mfma -I. -Iexternal/DirectXMath tests/tiny_bvh_vecmath_directxmath_test.cpp
#define _CRT_SECURE_NO_WARNINGS // fopen
// The system headers first, including the ones tiny_bvh.h uses: with GCC, sal.h's macros break libstdc++ headers that
// come after it (DirectXMath README; <chrono> fails here).
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <iterator>
#include <mutex>
#include <new>
#include <thread>
#include <utility>
#include <vector>
#include <DirectXMath.h>

#ifdef VECMATH_DXMATH

// User glue: TinyBVH's vector types on top of DirectXMath storage. Each type is-a XMFLOATn, so XMLoad / XMStore take
// its address directly; TinyBVH gets the members it needs (constructors, operator[]) and the free operators below.
namespace dxm
{
using namespace DirectX;
struct float3;
struct float4 : XMFLOAT4A
{
	float4() = default;
	constexpr float4( const float a, const float b, const float c, const float d ) : XMFLOAT4A( a, b, c, d ) {}
	constexpr float4( const float a ) : XMFLOAT4A( a, a, a, a ) {}
	float4( const float3& a, const float b = 0 );
	float& operator [] ( const int32_t i ) { return (&x)[i]; }
	const float& operator [] ( const int32_t i ) const { return (&x)[i]; }
};
struct float2 : XMFLOAT2
{
	float2() = default;
	constexpr float2( const float a, const float b ) : XMFLOAT2( a, b ) {}
	constexpr float2( const float a ) : XMFLOAT2( a, a ) {}
	constexpr float2( const float4& a ) : XMFLOAT2( a.x, a.y ) {}
	float& operator [] ( const int32_t i ) { return (&x)[i]; }
	const float& operator [] ( const int32_t i ) const { return (&x)[i]; }
};
struct float3 : XMFLOAT3
{
	float3() = default;
	constexpr float3( const float a, const float b, const float c ) : XMFLOAT3( a, b, c ) {}
	constexpr float3( const float a ) : XMFLOAT3( a, a, a ) {}
	constexpr float3( const float4& a ) : XMFLOAT3( a.x, a.y, a.z ) {}
	float& operator [] ( const int32_t i ) { return (&x)[i]; }
	const float& operator [] ( const int32_t i ) const { return (&x)[i]; }
};
inline float4::float4( const float3& a, const float b ) : XMFLOAT4A( a.x, a.y, a.z, b ) {}
struct int2 : XMINT2 { int2() = default; constexpr int2( int32_t a, int32_t b ) : XMINT2( a, b ) {} constexpr int2( int32_t a ) : XMINT2( a, a ) {}
	int32_t& operator [] ( const int32_t i ) { return (&x)[i]; } const int32_t& operator [] ( const int32_t i ) const { return (&x)[i]; } };
struct int3 : XMINT3 { int3() = default; constexpr int3( int32_t a, int32_t b, int32_t c ) : XMINT3( a, b, c ) {} constexpr int3( int32_t a ) : XMINT3( a, a, a ) {}
	int3( const float3& a ) : XMINT3( (int32_t)a.x, (int32_t)a.y, (int32_t)a.z ) {}
	int32_t& operator [] ( const int32_t i ) { return (&x)[i]; } const int32_t& operator [] ( const int32_t i ) const { return (&x)[i]; } };
struct uint2 : XMUINT2 { uint2() = default; constexpr uint2( uint32_t a, uint32_t b ) : XMUINT2( a, b ) {} constexpr uint2( uint32_t a ) : XMUINT2( a, a ) {}
	uint32_t& operator [] ( const int32_t i ) { return (&x)[i]; } const uint32_t& operator [] ( const int32_t i ) const { return (&x)[i]; } };
struct uint3 : XMUINT3 { uint3() = default; constexpr uint3( uint32_t a, uint32_t b, uint32_t c ) : XMUINT3( a, b, c ) {} constexpr uint3( uint32_t a ) : XMUINT3( a, a, a ) {}
	uint32_t& operator [] ( const int32_t i ) { return (&x)[i]; } const uint32_t& operator [] ( const int32_t i ) const { return (&x)[i]; } };
struct uint4 : XMUINT4 { uint4() = default; constexpr uint4( uint32_t a, uint32_t b, uint32_t c, uint32_t d ) : XMUINT4( a, b, c, d ) {} constexpr uint4( uint32_t a ) : XMUINT4( a, a, a, a ) {}
	uint32_t& operator [] ( const int32_t i ) { return (&x)[i]; } const uint32_t& operator [] ( const int32_t i ) const { return (&x)[i]; } };
// DirectXMath has no double vectors: a plain struct
struct double3
{
	double3() = default;
	constexpr double3( const double a, const double b, const double c ) : x( a ), y( b ), z( c ) {}
	constexpr double3( const double a ) : x( a ), y( a ), z( a ) {}
	double3( const float3& a ) : x( a.x ), y( a.y ), z( a.z ) {}
	double& operator [] ( const int32_t i ) { return (&x)[i]; }
	const double& operator [] ( const int32_t i ) const { return (&x)[i]; }
	double x, y, z;
};
// TinyBVH reads a matrix as 16 floats, row-major, translation in [3], [7], [11] (column vectors), identity by default.
// XMFLOAT4X4's default constructor leaves it uninitialized, and XMMATRIX uses row vectors (translation in _41.._43):
// store XMMatrixTranspose( M ) into it.
struct float4x4 : XMFLOAT4X4
{
	float4x4() : XMFLOAT4X4( 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 ) {}
	float& operator [] ( const int32_t i ) { return (&_11)[i]; }
	const float& operator [] ( const int32_t i ) const { return (&_11)[i]; }
	float4x4& operator += ( const float4x4& a ) { for (int i = 0; i < 16; i++) (*this)[i] += a[i]; return *this; }
};
// The free operators TinyBVH uses: the set tiny_bvh_base.h defines for its own types.
inline float2 operator-( const float2& a ) { return float2( -a.x, -a.y ); }
inline float3 operator-( const float3& a ) { return float3( -a.x, -a.y, -a.z ); }
inline float4 operator-( const float4& a ) { return float4( -a.x, -a.y, -a.z, -a.w ); }
inline float2 operator+( const float2& a, const float2& b ) { return float2( a.x + b.x, a.y + b.y ); }
inline float3 operator+( const float3& a, const float3& b ) { return float3( a.x + b.x, a.y + b.y, a.z + b.z ); }
inline float4 operator+( const float4& a, const float4& b ) { return float4( a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w ); }
inline float4 operator+( const float4& a, const float3& b ) { return float4( a.x + b.x, a.y + b.y, a.z + b.z, a.w ); }
inline float2 operator-( const float2& a, const float2& b ) { return float2( a.x - b.x, a.y - b.y ); }
inline float3 operator-( const float3& a, const float3& b ) { return float3( a.x - b.x, a.y - b.y, a.z - b.z ); }
inline float4 operator-( const float4& a, const float4& b ) { return float4( a.x - b.x, a.y - b.y, a.z - b.z, a.w - b.w ); }
inline void operator+=( float2& a, const float2& b ) { a.x += b.x; a.y += b.y; }
inline void operator+=( float3& a, const float3& b ) { a.x += b.x; a.y += b.y; a.z += b.z; }
inline void operator+=( float4& a, const float4& b ) { a.x += b.x; a.y += b.y; a.z += b.z; a.w += b.w; }
inline float2 operator*( const float2& a, const float2& b ) { return float2( a.x * b.x, a.y * b.y ); }
inline float3 operator*( const float3& a, const float3& b ) { return float3( a.x * b.x, a.y * b.y, a.z * b.z ); }
inline float4 operator*( const float4& a, const float4& b ) { return float4( a.x * b.x, a.y * b.y, a.z * b.z, a.w * b.w ); }
inline float2 operator*( const float2& a, float b ) { return float2( a.x * b, a.y * b ); }
inline float3 operator*( const float3& a, float b ) { return float3( a.x * b, a.y * b, a.z * b ); }
inline float4 operator*( const float4& a, float b ) { return float4( a.x * b, a.y * b, a.z * b, a.w * b ); }
inline float2 operator*( float b, const float2& a ) { return float2( b * a.x, b * a.y ); }
inline float3 operator*( float b, const float3& a ) { return float3( b * a.x, b * a.y, b * a.z ); }
inline float4 operator*( float b, const float4& a ) { return float4( b * a.x, b * a.y, b * a.z, b * a.w ); }
inline float2 operator/( float b, const float2& a ) { return float2( b / a.x, b / a.y ); }
inline float3 operator/( float b, const float3& a ) { return float3( b / a.x, b / a.y, b / a.z ); }
inline float4 operator/( float b, const float4& a ) { return float4( b / a.x, b / a.y, b / a.z, b / a.w ); }
inline float3 operator/( float3 b, const float3& a ) { return float3( b.x / a.x, b.y / a.y, b.z / a.z ); }
inline void operator*=( float3& a, const float b ) { a.x *= b; a.y *= b; a.z *= b; }
inline double3 operator-( const double3& a ) { return double3( -a.x, -a.y, -a.z ); }
inline double3 operator+( const double3& a, const double3& b ) { return double3( a.x + b.x, a.y + b.y, a.z + b.z ); }
inline double3 operator-( const double3& a, const double3& b ) { return double3( a.x - b.x, a.y - b.y, a.z - b.z ); }
inline void operator+=( double3& a, const double3& b ) { a.x += b.x; a.y += b.y; a.z += b.z; }
inline double3 operator*( const double3& a, const double3& b ) { return double3( a.x * b.x, a.y * b.y, a.z * b.z ); }
inline double3 operator*( const double3& a, double b ) { return double3( a.x * b, a.y * b, a.z * b ); } // also takes float
inline double3 operator*( double b, const double3& a ) { return double3( b * a.x, b * a.y, b * a.z ); }
inline double3 operator/( double b, const double3& a ) { return double3( b / a.x, b / a.y, b / a.z ); }
inline double3 operator/( double3 b, const double3& a ) { return double3( b.x / a.x, b.y / a.y, b.z / a.z ); }
inline double3& operator*=( double3& a, const double b ) { a.x *= b, a.y *= b, a.z *= b; return a; }
inline float4x4 operator*( const float s, const float4x4& a ) { float4x4 r; for (int i = 0; i < 16; i++) r[i] = a[i] * s; return r; }
inline float4x4 operator*( const float4x4& a, const float4x4& b )
{
	float4x4 r;
	for (int i = 0; i < 16; i += 4) for (int j = 0; j < 4; ++j)
		r[i + j] = (a[i + 0] * b[j + 0]) + (a[i + 1] * b[j + 4]) + (a[i + 2] * b[j + 8]) + (a[i + 3] * b[j + 12]);
	return r;
}
} // namespace dxm

namespace tinybvh
{
using bvhint2 = dxm::int2;
using bvhint3 = dxm::int3;
using bvhuint2 = dxm::uint2;
using bvhuint3 = dxm::uint3;
using bvhuint4 = dxm::uint4;
using bvhvec2 = dxm::float2;
using bvhvec3 = dxm::float3;
using bvhvec4 = dxm::float4;
using bvhdbl3 = dxm::double3;
using bvhmat4 = dxm::float4x4;
}
#define TINYBVH_USE_CUSTOM_VECTOR_TYPES

#endif // VECMATH_DXMATH

#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"

using namespace tinybvh;
using namespace DirectX;

static_assert( sizeof( bvhvec3 ) == sizeof( XMFLOAT3 ) && sizeof( bvhvec4 ) == sizeof( XMFLOAT4 ), "vector layout" );
static_assert( sizeof( bvhmat4 ) == sizeof( XMFLOAT4X4 ), "matrix layout" );

static uint64_t hashValue = 14695981039346656037ull; // FNV-1a over the hit records
static void Hash( const void* p, size_t n ) { for (size_t i = 0; i < n; i++) hashValue = (hashValue ^ ((const uint8_t*)p)[i]) * 1099511628211ull; }

// rays from a fixed eye over a 256 x 256 grid; the origin goes through XMStoreFloat3 as a user of DirectXMath would
static std::vector<Ray> MakeRays()
{
	std::vector<Ray> rays;
	const XMVECTOR eye = XMVectorSet( -40, 8, -1, 0 ); // inside the atrium, looking down the long axis
	for (int y = 0; y < 256; y++) for (int x = 0; x < 256; x++)
	{
		Ray r( bvhvec3( 0 ), bvhvec3( 1, (y - 128) / 160.0f, (x - 128) / 160.0f ) );
#ifdef VECMATH_DXMATH
		XMStoreFloat3( &r.O, eye ); // bvhvec3 is-a XMFLOAT3
#else
		XMStoreFloat3( (XMFLOAT3*)&r.O, eye ); // same layout, a cast
#endif
		rays.push_back( r );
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
#ifdef VECMATH_DXMATH
	printf( "types: DirectXMath wrappers (TINYBVH_USE_CUSTOM_VECTOR_TYPES)\n" );
#else
	printf( "types: TinyBVH default, DirectXMath at the API boundary\n" );
#endif
	printf( "sizes: Ray %zu, Intersection %zu, BVHNode %zu, BLASInstance %zu, bvhvec2 %zu, bvhvec3 %zu, bvhvec4 %zu, bvhmat4 %zu\n",
		sizeof( Ray ), sizeof( Intersection ), sizeof( BVH::BVHNode ), sizeof( BLASInstance ),
		sizeof( bvhvec2 ), sizeof( bvhvec3 ), sizeof( bvhvec4 ), sizeof( bvhmat4 ) );
	const char* file = argc > 1 ? argv[1] : "./testdata/cryteksponza.bin";
	FILE* f = fopen( file, "rb" );
	uint32_t n = 0;
	if (!f || fread( &n, 4, 1, f ) != 1 || !n) { printf( "cannot read %s\n", file ); return 1; }
#ifdef VECMATH_DXMATH
	std::vector<bvhvec4> verts( (size_t)n * 3 ); // bvhvec4 is-a XMFLOAT4A
	const bvhvec4* v = verts.data();
#else
	std::vector<XMFLOAT4A> verts( (size_t)n * 3 ); // the application's own DirectXMath array
	const bvhvec4* v = (const bvhvec4*)verts.data(); // same layout and alignment, a cast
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
	// a TLAS over two instances of the HQ tree: one at the default (identity) transform, one moved by DirectXMath
	BLASInstance inst[2] = { BLASInstance( 0 ), BLASInstance( 0 ) };
	const XMMATRIX moved = XMMatrixRotationY( 0.3f ) * XMMatrixTranslation( -25, 2, 3 ); // row vectors; in view
#ifdef VECMATH_DXMATH
	XMStoreFloat4x4( &inst[1].transform, XMMatrixTranspose( moved ) ); // TinyBVH: column vectors
#else
	XMStoreFloat4x4( (XMFLOAT4X4*)&inst[1].transform, XMMatrixTranspose( moved ) );
#endif
	BVHBase* blasList[1] = { &hq };
	BVH tlas;
	tlas.Build( inst, 2, blasList, 1 );
	Report( "TLAS", rays3, &tlas );
	return 0;
}
