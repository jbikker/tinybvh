// tiny_bvh_base.h: platform-neutral part of TinyBVH. Do not include this file
// directly; include tiny_bvh.h, which selects the platform headers.

#ifndef TINY_BVH_H_
#error "Include tiny_bvh.h instead of tiny_bvh_base.h."
#endif

#ifndef TINY_BVH_BASE_H_
#define TINY_BVH_BASE_H_

// Cache-line aligned memory allocation.
namespace tinybvh {
inline void* malloc64( size_t size, void* = nullptr )
{
	if (size == 0) return nullptr; else size = (size + 63) & ~63;
#ifdef TINYBVH_ALIGNED_ALLOC
	return TINYBVH_ALIGNED_ALLOC( 64, size );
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
#ifdef TINYBVH_ALIGNED_FREE
	TINYBVH_ALIGNED_FREE( ptr );
#elif defined _WIN32
	_aligned_free( ptr );
#else
	free( ptr );
#endif
}
}; // namespace tinybvh

// Fatal errors go through tinybvh_fatal_error, which never returns.
namespace tinybvh {
typedef void (*FatalErrorHandler)(const char* message);
// tinybvh_set_fatal_error_handler: install a reporter.
void tinybvh_set_fatal_error_handler( FatalErrorHandler handler );
[[noreturn]] void tinybvh_fatal_error( const char* file, const int line, const char* message );
} // namespace tinybvh
#define BVH_FATAL_ERROR_IF(c,s) if (c) { tinybvh::tinybvh_fatal_error( __FILE__, __LINE__, s ); }
#define BVH_FATAL_ERROR(s) BVH_FATAL_ERROR_IF(1,s)

namespace tinybvh {

// We'll use this whenever a layout has no specialized shadow ray query.
#define FALLBACK_SHADOW_QUERY( s ) { Ray r = s; float d = s.hit.t; Intersect( r ); return r.hit.t < d; }

#ifdef _MSC_VER
// Suppress a warning caused by the union of x,y,.. and cell[..] in vectors.
// The warning is re-enabled right after the definition of the vector data types.
#pragma warning ( push )
#pragma warning ( disable: 4201 /* nameless struct / union */ )
#pragma warning ( disable: 4324 /* structure padding */ )
#pragma warning ( disable: 4324 /* possible division by zero */ )
#endif

#ifndef TINYBVH_USE_CUSTOM_VECTOR_TYPES

struct bvhvec3;
struct ALIGNED( 16 ) bvhvec4
{
	// vector naming is designed to not cause any name clashes.
	bvhvec4() = default;
	constexpr bvhvec4( const float a, const float b, const float c, const float d ) : x( a ), y( b ), z( c ), w( d ) {}
	constexpr bvhvec4( const float a ) : x( a ), y( a ), z( a ), w( a ) {}
	bvhvec4( const bvhvec3 & a );
	bvhvec4( const bvhvec3 & a, float b );
	constexpr float& operator [] ( const int32_t i ) { return cell[i]; }
	const float& operator [] ( const int32_t i ) const { return cell[i]; }
	union { struct { float x, y, z, w; }; float cell[4]; };
};

struct ALIGNED( 8 ) bvhvec2
{
	bvhvec2() = default;
	constexpr bvhvec2( const float a, const float b ) : x( a ), y( b ) {}
	constexpr bvhvec2( const float a ) : x( a ), y( a ) {}
	constexpr bvhvec2( const bvhvec4 a ) : x( a.x ), y( a.y ) {}
	constexpr float& operator [] ( const int32_t i ) { return cell[i]; }
	const float& operator [] ( const int32_t i ) const { return cell[i]; }
	union { struct { float x, y; }; float cell[2]; };
};

struct bvhvec3
{
	bvhvec3() = default;
	constexpr bvhvec3( const float a, const float b, const float c ) : x( a ), y( b ), z( c ) {}
	constexpr bvhvec3( const float a ) : x( a ), y( a ), z( a ) {}
	constexpr bvhvec3( const bvhvec4 a ) : x( a.x ), y( a.y ), z( a.z ) {}
	constexpr float& operator [] ( const int32_t i ) { return cell[i]; }
	const float& operator [] ( const int32_t i ) const { return cell[i]; }
	union { struct { float x, y, z; }; float cell[3]; };
};

struct bvhint3
{
	bvhint3() = default;
	constexpr bvhint3( const int32_t a, const int32_t b, const int32_t c ) : x( a ), y( b ), z( c ) {}
	constexpr bvhint3( const int32_t a ) : x( a ), y( a ), z( a ) {}
	bvhint3( const bvhvec3& a ) { x = (int32_t)a.x, y = (int32_t)a.y, z = (int32_t)a.z; }
	constexpr int32_t& operator [] ( const int32_t i ) { return cell[i]; }
	const int32_t& operator [] ( const int32_t i ) const { return cell[i]; }
	union { struct { int32_t x, y, z; }; int32_t cell[3]; };
};

struct bvhint2
{
	bvhint2() = default;
	constexpr bvhint2( const int32_t a, const int32_t b ) : x( a ), y( b ) {}
	constexpr bvhint2( const int32_t a ) : x( a ), y( a ) {}
	constexpr int32_t& operator [] ( const int32_t i ) { return cell[i]; }
	const int32_t& operator [] ( const int32_t i ) const { return cell[i]; }
	union { struct { int32_t x, y; }; int32_t cell[2]; };
};

struct bvhuint2
{
	bvhuint2() = default;
	constexpr bvhuint2( const uint32_t a, const uint32_t b ) : x( a ), y( b ) {}
	constexpr bvhuint2( const uint32_t a ) : x( a ), y( a ) {}
	constexpr uint32_t& operator [] ( const int32_t i ) { return cell[i]; }
	const uint32_t& operator [] ( const int32_t i ) const { return cell[i]; }
	union { struct { uint32_t x, y; }; uint32_t cell[2]; };
};

struct bvhuint3
{
	bvhuint3() = default;
	constexpr bvhuint3( const uint32_t a, const uint32_t b, const uint32_t c ) : x( a ), y( b ), z( c ) {}
	constexpr bvhuint3( const uint32_t a ) : x( a ), y( a ), z( a ) {}
	constexpr uint32_t& operator [] ( const int32_t i ) { return cell[i]; }
	const uint32_t& operator [] ( const int32_t i ) const { return cell[i]; }
	union { struct { uint32_t x, y, z; }; uint32_t cell[3]; };
};

struct bvhuint4
{
	bvhuint4() = default;
	constexpr bvhuint4( const uint32_t a, const uint32_t b, const uint32_t c, const uint32_t d ) : x( a ), y( b ), z( c ), w( d ) {}
	constexpr bvhuint4( const uint32_t a ) : x( a ), y( a ), z( a ), w( a ) {}
	constexpr uint32_t& operator [] ( const int32_t i ) { return cell[i]; }
	const uint32_t& operator [] ( const int32_t i ) const { return cell[i]; }
	union { struct { uint32_t x, y, z, w; }; uint32_t cell[4]; };
};

struct bvhmat4 // exists only so we can use TinyBVH types conveniently in tinyscene.
{
	constexpr bvhmat4() = default;
	constexpr float& operator [] ( const int32_t i ) { return cell[i]; }
	constexpr const float& operator [] ( const int32_t i ) const { return cell[i]; }
	bvhmat4& operator += ( const bvhmat4& a ) { for (int i = 0; i < 16; i++) cell[i] += a.cell[i]; return *this; }
	float cell[16] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
};

#endif // TINYBVH_USE_CUSTOM_VECTOR_TYPES

struct ALIGNED( 32 ) bvhaabb
{
	bvhvec3 minBounds; uint32_t dummy1;
	bvhvec3 maxBounds; uint32_t dummy2;
};

struct bvhvec4slice
{
	bvhvec4slice() = default;
	bvhvec4slice( const bvhvec4* data, uint32_t count, uint32_t stride = sizeof( bvhvec4 ) );
	constexpr operator bool() const { return !!data; }
	const bvhvec4& operator [] ( size_t i ) const;
	const int8_t* data = nullptr;
	uint32_t count, stride;
};

// Type punning helpers
template <typename D, typename S> TINYBVH_FORCEINLINE D tinybvh_bitcast( const S& s )
{
	D d; memcpy( &d, &s, sizeof( D ) ); return d;
}
TINYBVH_FORCEINLINE float tinybvh_as_float( const uint32_t x ) { return tinybvh_bitcast<float>( x ); }
TINYBVH_FORCEINLINE float tinybvh_as_float( const int32_t x ) { return tinybvh_bitcast<float>( x ); }
TINYBVH_FORCEINLINE uint32_t tinybvh_as_uint( const float x ) { return tinybvh_bitcast<uint32_t>( x ); }
TINYBVH_FORCEINLINE int32_t tinybvh_as_int( const float x ) { return tinybvh_bitcast<int32_t>( x ); }
TINYBVH_FORCEINLINE float tinybvh_getlane_f( const void* v, const size_t lane )
{
	float f; memcpy( &f, (const char*)v + lane * 4, 4 ); return f;
}
TINYBVH_FORCEINLINE void tinybvh_setlane_f( void* v, const size_t lane, const float f )
{
	memcpy( (char*)v + lane * 4, &f, 4 );
}
TINYBVH_FORCEINLINE double tinybvh_getlane_d( const void* v, const size_t lane )
{
	double d; memcpy( &d, (const char*)v + lane * 8, 8 ); return d;
}
TINYBVH_FORCEINLINE uint32_t tinybvh_getlane_u( const void* v, const size_t lane )
{
	uint32_t u; memcpy( &u, (const char*)v + lane * 4, 4 ); return u;
}
TINYBVH_FORCEINLINE void tinybvh_setlane_u( void* v, const size_t lane, const uint32_t u )
{
	memcpy( (char*)v + lane * 4, &u, 4 );
}

// Math operations.
TINYBVH_FORCEINLINE bool tinybvh_isfinite( float f )
{
	uint32_t i;
	memcpy( &i, &f, sizeof( i ) );
	return (i & 0x7F800000) != 0x7F800000; // ieee-754: finite if not all exponent bits are 1.
}
TINYBVH_FORCEINLINE bool tinybvh_isnan( float f )
{
	uint32_t i;
	memcpy( &i, &f, sizeof( i ) );
	return (i & 0x7F800000) == 0x7F800000 && (i & 0x007FFFFF) != 0; // ieee-754
}
TINYBVH_FORCEINLINE float tinybvh_safercp( const float x )
{
#if 1
	if (!(fabsf( x ) >= 1 / BVH_RCP_FAR)) return copysignf( BVH_RCP_FAR, x );
	return 1 / x;
#else
	const float r = 1 / x;
	if (!(fabsf( r ) <= BVH_RCP_FAR)) return copysignf( BVH_RCP_FAR, x );
	return r;
#endif
}
TINYBVH_FORCEINLINE double tinybvh_safercp( const double x )
{
#if 1
	if (!(fabs( x ) >= 1 / BVH_DBL_RCP_FAR)) return copysign( BVH_DBL_RCP_FAR, x );
	return 1 / x;
#else
	const double r = 1 / x;
	if (!(fabs( r ) <= BVH_DBL_RCP_FAR)) return copysign( BVH_DBL_RCP_FAR, x );
	return r;
#endif
}
TINYBVH_FORCEINLINE bvhvec3 tinybvh_safercp( const bvhvec3 a ) { return bvhvec3( tinybvh_safercp( a.x ), tinybvh_safercp( a.y ), tinybvh_safercp( a.z ) ); }
TINYBVH_FORCEINLINE bvhvec3 tinybvh_rcp( const bvhvec3 a ) { return tinybvh_safercp( a ); /* bvhvec3( 1.0f / a.x, 1.0f / a.y, 1.0f / a.z ); */ }
TINYBVH_FORCEINLINE float tinybvh_sqrf( const float x ) { return x * x; }
TINYBVH_FORCEINLINE float tinybvh_fma( const float a, const float b, const float c ) // Madmann91
{
#ifdef FP_FAST_FMAF
	return fmaf( a, b, c );
#elif defined(__clang__)
	_Pragma( "clang diagnostic push" )
	_Pragma( "clang diagnostic ignored \"-Wunknown-pragmas\"" )
	_Pragma( "STDC FP_CONTRACT ON" )
	_Pragma( "clang diagnostic pop" )
#endif
	return a * b + c;
}
TINYBVH_FORCEINLINE float tinybvh_round( const float x ) { return roundf( x ); }
TINYBVH_FORCEINLINE float tinybvh_min( const float a, const float b ) { return a < b ? a : b; }
TINYBVH_FORCEINLINE float tinybvh_max( const float a, const float b ) { return a > b ? a : b; }
TINYBVH_FORCEINLINE double tinybvh_min( const double a, const double b ) { return a < b ? a : b; }
TINYBVH_FORCEINLINE double tinybvh_max( const double a, const double b ) { return a > b ? a : b; }
TINYBVH_FORCEINLINE int32_t tinybvh_min( const int32_t a, const int32_t b ) { return a < b ? a : b; }
TINYBVH_FORCEINLINE int32_t tinybvh_max( const int32_t a, const int32_t b ) { return a > b ? a : b; }
TINYBVH_FORCEINLINE uint32_t tinybvh_min( const uint32_t a, const uint32_t b ) { return a < b ? a : b; }
TINYBVH_FORCEINLINE uint64_t tinybvh_min( const uint64_t a, const uint64_t b ) { return a < b ? a : b; }
TINYBVH_FORCEINLINE uint32_t tinybvh_max( const uint32_t a, const uint32_t b ) { return a > b ? a : b; }
TINYBVH_FORCEINLINE uint64_t tinybvh_max( const uint64_t a, const uint64_t b ) { return a > b ? a : b; }
TINYBVH_FORCEINLINE bvhvec3 tinybvh_min( const bvhvec3& a, const bvhvec3& b ) { return bvhvec3( tinybvh_min( a.x, b.x ), tinybvh_min( a.y, b.y ), tinybvh_min( a.z, b.z ) ); }
TINYBVH_FORCEINLINE bvhvec4 tinybvh_min( const bvhvec4& a, const bvhvec4& b ) { return bvhvec4( tinybvh_min( a.x, b.x ), tinybvh_min( a.y, b.y ), tinybvh_min( a.z, b.z ), tinybvh_min( a.w, b.w ) ); }
TINYBVH_FORCEINLINE bvhvec3 tinybvh_max( const bvhvec3& a, const bvhvec3& b ) { return bvhvec3( tinybvh_max( a.x, b.x ), tinybvh_max( a.y, b.y ), tinybvh_max( a.z, b.z ) ); }
TINYBVH_FORCEINLINE bvhvec4 tinybvh_max( const bvhvec4& a, const bvhvec4& b ) { return bvhvec4( tinybvh_max( a.x, b.x ), tinybvh_max( a.y, b.y ), tinybvh_max( a.z, b.z ), tinybvh_max( a.w, b.w ) ); }
TINYBVH_FORCEINLINE float tinybvh_clamp( const float x, const float a, const float b ) { return x > a ? (x < b ? x : b) : a; /* NaN safe */ }
TINYBVH_FORCEINLINE int32_t tinybvh_clamp( const int32_t x, const int32_t a, const int32_t b ) { return x > a ? (x < b ? x : b) : a; /* NaN safe */ }
template <class T> inline static void tinybvh_swap( T& a, T& b ) { T t = a; a = b; b = t; }
// Cast to an rvalue reference
template <class T> TINYBVH_FORCEINLINE T&& tinybvh_move( T& a ) { return static_cast<T&&>( a ); }
TINYBVH_FORCEINLINE float tinybvh_halfarea( const bvhvec3& v ) { return v.x < -BVH_FAR ? 0 : (v.x * v.y + v.y * v.z + v.z * v.x); } // for SAH calculations
TINYBVH_FORCEINLINE uint32_t tinybvh_maxdim( const bvhvec3& v ) { uint32_t r = fabs( v.x ) > fabs( v.y ) ? 0 : 1; return fabs( v.z ) > fabs( v[r] ) ? 2 : r; }
TINYBVH_FORCEINLINE bool tinybvh_isfinite( double f )
{
	uint64_t i;
	memcpy( &i, &f, sizeof( i ) );
	return (i & 0x7FF0000000000000ull) != 0x7FF0000000000000ull;
}
TINYBVH_FORCEINLINE bool tinybvh_isnan( double f )
{
	uint64_t i;
	memcpy( &i, &f, sizeof( i ) );
	return (i & 0x7FF0000000000000ull) == 0x7FF0000000000000ull && (i & 0x000FFFFFFFFFFFFFull) != 0;
}
TINYBVH_FORCEINLINE double tinybvh_sqrf( const double x ) { return x * x; }
TINYBVH_FORCEINLINE double tinybvh_fma( const double a, const double b, const double c ) { return a * b + c; }
TINYBVH_FORCEINLINE double tinybvh_clamp( const double x, const double a, const double b ) { return x > a ? (x < b ? x : b) : a; /* NaN safe */ }
TINYBVH_FORCEINLINE double tinybvh_round( const double x ) { return round( x ); }

#ifndef TINYBVH_USE_CUSTOM_VECTOR_TYPES

// Operator overloads - only a minimal set is provided.
TINYBVH_FORCEINLINE bvhvec2 operator-( const bvhvec2& a ) { return bvhvec2( -a.x, -a.y ); }
TINYBVH_FORCEINLINE bvhvec3 operator-( const bvhvec3& a ) { return bvhvec3( -a.x, -a.y, -a.z ); }
TINYBVH_FORCEINLINE bvhvec4 operator-( const bvhvec4& a ) { return bvhvec4( -a.x, -a.y, -a.z, -a.w ); }
TINYBVH_FORCEINLINE bvhvec2 operator+( const bvhvec2& a, const bvhvec2& b ) { return bvhvec2( a.x + b.x, a.y + b.y ); }
TINYBVH_FORCEINLINE bvhvec3 operator+( const bvhvec3& a, const bvhvec3& b ) { return bvhvec3( a.x + b.x, a.y + b.y, a.z + b.z ); }
TINYBVH_FORCEINLINE bvhvec4 operator+( const bvhvec4& a, const bvhvec4& b ) { return bvhvec4( a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w ); }
TINYBVH_FORCEINLINE bvhvec4 operator+( const bvhvec4& a, const bvhvec3& b ) { return bvhvec4( a.x + b.x, a.y + b.y, a.z + b.z, a.w ); }
TINYBVH_FORCEINLINE bvhvec2 operator-( const bvhvec2& a, const bvhvec2& b ) { return bvhvec2( a.x - b.x, a.y - b.y ); }
TINYBVH_FORCEINLINE bvhvec3 operator-( const bvhvec3& a, const bvhvec3& b ) { return bvhvec3( a.x - b.x, a.y - b.y, a.z - b.z ); }
TINYBVH_FORCEINLINE bvhvec4 operator-( const bvhvec4& a, const bvhvec4& b ) { return bvhvec4( a.x - b.x, a.y - b.y, a.z - b.z, a.w - b.w ); }
TINYBVH_FORCEINLINE void operator+=( bvhvec2& a, const bvhvec2& b ) { a.x += b.x; a.y += b.y; }
TINYBVH_FORCEINLINE void operator+=( bvhvec3& a, const bvhvec3& b ) { a.x += b.x; a.y += b.y; a.z += b.z; }
TINYBVH_FORCEINLINE void operator+=( bvhvec4& a, const bvhvec4& b ) { a.x += b.x; a.y += b.y; a.z += b.z; a.w += b.w; }
TINYBVH_FORCEINLINE bvhvec2 operator*( const bvhvec2& a, const bvhvec2& b ) { return bvhvec2( a.x * b.x, a.y * b.y ); }
TINYBVH_FORCEINLINE bvhvec3 operator*( const bvhvec3& a, const bvhvec3& b ) { return bvhvec3( a.x * b.x, a.y * b.y, a.z * b.z ); }
TINYBVH_FORCEINLINE bvhvec4 operator*( const bvhvec4& a, const bvhvec4& b ) { return bvhvec4( a.x * b.x, a.y * b.y, a.z * b.z, a.w * b.w ); }
TINYBVH_FORCEINLINE bvhvec2 operator*( const bvhvec2& a, float b ) { return bvhvec2( a.x * b, a.y * b ); }
TINYBVH_FORCEINLINE bvhvec3 operator*( const bvhvec3& a, float b ) { return bvhvec3( a.x * b, a.y * b, a.z * b ); }
TINYBVH_FORCEINLINE bvhvec4 operator*( const bvhvec4& a, float b ) { return bvhvec4( a.x * b, a.y * b, a.z * b, a.w * b ); }
TINYBVH_FORCEINLINE bvhvec2 operator*( float b, const bvhvec2& a ) { return bvhvec2( b * a.x, b * a.y ); }
TINYBVH_FORCEINLINE bvhvec3 operator*( float b, const bvhvec3& a ) { return bvhvec3( b * a.x, b * a.y, b * a.z ); }
TINYBVH_FORCEINLINE bvhvec4 operator*( float b, const bvhvec4& a ) { return bvhvec4( b * a.x, b * a.y, b * a.z, b * a.w ); }
TINYBVH_FORCEINLINE bvhvec2 operator/( float b, const bvhvec2& a ) { return bvhvec2( b / a.x, b / a.y ); }
TINYBVH_FORCEINLINE bvhvec3 operator/( float b, const bvhvec3& a ) { return bvhvec3( b / a.x, b / a.y, b / a.z ); }
TINYBVH_FORCEINLINE bvhvec4 operator/( float b, const bvhvec4& a ) { return bvhvec4( b / a.x, b / a.y, b / a.z, b / a.w ); }
TINYBVH_FORCEINLINE bvhvec3 operator/( bvhvec3 b, const bvhvec3& a ) { return bvhvec3( b.x / a.x, b.y / a.y, b.z / a.z ); }
TINYBVH_FORCEINLINE void operator*=( bvhvec3& a, const float b ) { a.x *= b; a.y *= b; a.z *= b; }

#endif // TINYBVH_USE_CUSTOM_VECTOR_TYPES

// Vector math: common operations.
TINYBVH_FORCEINLINE bvhvec3 tinybvh_cross( const bvhvec3& a, const bvhvec3& b )
{
	return bvhvec3( a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x );
}
TINYBVH_FORCEINLINE float tinybvh_dot( const bvhvec2& a, const bvhvec2& b ) { return a.x * b.x + a.y * b.y; }
TINYBVH_FORCEINLINE float tinybvh_dot( const bvhvec3& a, const bvhvec3& b ) { return a.x * b.x + a.y * b.y + a.z * b.z; }
TINYBVH_FORCEINLINE float tinybvh_dot( const bvhvec4& a, const bvhvec4& b ) { return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w; }
TINYBVH_FORCEINLINE float tinybvh_length( const bvhvec3& a ) { return sqrtf( a.x * a.x + a.y * a.y + a.z * a.z ); }
TINYBVH_FORCEINLINE bvhvec3 tinybvh_normalize( const bvhvec3& a )
{
	float l = tinybvh_length( a ), rl = l == 0 ? 0 : (1.0f / l);
	return a * rl;
}
inline bvhvec3 tinybvh_transform_point( const bvhvec3& v, const bvhmat4& T )
{
	const float* Tcell = (const float*)&T;
	const bvhvec3 res(
		Tcell[0] * v.x + Tcell[1] * v.y + Tcell[2] * v.z + Tcell[3],
		Tcell[4] * v.x + Tcell[5] * v.y + Tcell[6] * v.z + Tcell[7],
		Tcell[8] * v.x + Tcell[9] * v.y + Tcell[10] * v.z + Tcell[11] );
	const float w = Tcell[12] * v.x + Tcell[13] * v.y + Tcell[14] * v.z + Tcell[15];
	if (w == 1) return res; else return res * (1.f / w);
}
inline bvhvec3 tinybvh_transform_vector( const bvhvec3& v, const bvhmat4& T )
{
	const float* Tcell = (const float*)&T;
	return bvhvec3( Tcell[0] * v.x + Tcell[1] * v.y + Tcell[2] * v.z, Tcell[4] * v.x +
		Tcell[5] * v.y + Tcell[6] * v.z, Tcell[8] * v.x + Tcell[9] * v.y + Tcell[10] * v.z );
}
template <typename T, typename F> TINYBVH_FORCEINLINE T tinybvh_motion_lerp( const T& a, const T& b, const F t0, const F t1 )
{
	return a * t0 + b * t1;
}

#ifdef DOUBLE_PRECISION_SUPPORT

#ifndef TINYBVH_USE_CUSTOM_VECTOR_TYPES

// Double-precision math.
struct bvhdbl3
{
	bvhdbl3() = default;
	constexpr bvhdbl3( const double a, const double b, const double c ) : x( a ), y( b ), z( c ) {}
	constexpr bvhdbl3( const double a ) : x( a ), y( a ), z( a ) {}
	bvhdbl3( const bvhvec3 a ) : x( (double)a.x ), y( (double)a.y ), z( (double)a.z ) {}
	constexpr double& operator [] ( const int32_t i ) { return cell[i]; }
	const double& operator [] ( const int32_t i ) const { return cell[i]; }
	union { struct { double x, y, z; }; double cell[3]; };
};

#endif // TINYBVH_USE_CUSTOM_VECTOR_TYPES

TINYBVH_FORCEINLINE bvhdbl3 tinybvh_min( const bvhdbl3& a, const bvhdbl3& b ) { return bvhdbl3( tinybvh_min( a.x, b.x ), tinybvh_min( a.y, b.y ), tinybvh_min( a.z, b.z ) ); }
TINYBVH_FORCEINLINE bvhdbl3 tinybvh_max( const bvhdbl3& a, const bvhdbl3& b ) { return bvhdbl3( tinybvh_max( a.x, b.x ), tinybvh_max( a.y, b.y ), tinybvh_max( a.z, b.z ) ); }

#ifndef TINYBVH_USE_CUSTOM_VECTOR_TYPES

constexpr bvhdbl3 operator-( const bvhdbl3& a ) { return bvhdbl3( -a.x, -a.y, -a.z ); }
constexpr bvhdbl3 operator+( const bvhdbl3& a, const bvhdbl3& b ) { return bvhdbl3( a.x + b.x, a.y + b.y, a.z + b.z ); }
constexpr bvhdbl3 operator-( const bvhdbl3& a, const bvhdbl3& b ) { return bvhdbl3( a.x - b.x, a.y - b.y, a.z - b.z ); }
constexpr void operator+=( bvhdbl3& a, const bvhdbl3& b ) { a.x += b.x; a.y += b.y; a.z += b.z; }
constexpr bvhdbl3 operator*( const bvhdbl3& a, const bvhdbl3& b ) { return bvhdbl3( a.x * b.x, a.y * b.y, a.z * b.z ); }
constexpr bvhdbl3 operator*( const bvhdbl3& a, double b ) { return bvhdbl3( a.x * b, a.y * b, a.z * b ); }
constexpr bvhdbl3 operator*( double b, const bvhdbl3& a ) { return bvhdbl3( b * a.x, b * a.y, b * a.z ); }
constexpr bvhdbl3 operator/( double b, const bvhdbl3& a ) { return bvhdbl3( b / a.x, b / a.y, b / a.z ); }
constexpr bvhdbl3 operator/( bvhdbl3 b, const bvhdbl3& a ) { return bvhdbl3( b.x / a.x, b.y / a.y, b.z / a.z ); }
constexpr bvhdbl3& operator*=( bvhdbl3& a, const double b ) { a.x *= b, a.y *= b, a.z *= b; return a; }

#endif // TINYBVH_USE_CUSTOM_VECTOR_TYPES

struct bvhdbl3slice
{
	bvhdbl3slice() = default;
	bvhdbl3slice( const bvhdbl3* data, uint64_t count, uint64_t stride = sizeof( bvhdbl3 ) );
	constexpr operator bool() const { return !!data; }
	const bvhdbl3& operator [] ( size_t i ) const;
	const int8_t* data = nullptr;
	uint64_t count, stride;
};

TINYBVH_FORCEINLINE double tinybvh_length( const bvhdbl3& a ) { return sqrt( a.x * a.x + a.y * a.y + a.z * a.z ); }
TINYBVH_FORCEINLINE bvhdbl3 tinybvh_normalize( const bvhdbl3& a )
{
	double l = tinybvh_length( a ), rl = l == 0 ? 0 : (1.0 / l);
	return a * rl;
}
TINYBVH_FORCEINLINE bvhdbl3 tinybvh_safercp( const bvhdbl3 a ) { return bvhdbl3( tinybvh_safercp( a.x ), tinybvh_safercp( a.y ), tinybvh_safercp( a.z ) ); }
TINYBVH_FORCEINLINE bvhdbl3 tinybvh_rcp( const bvhdbl3 a ) { return tinybvh_safercp( a ); }
inline bvhdbl3 tinybvh_transform_point( const bvhdbl3& v, const double* T )
{
	const bvhdbl3 res(
		T[0] * v.x + T[1] * v.y + T[2] * v.z + T[3],
		T[4] * v.x + T[5] * v.y + T[6] * v.z + T[7],
		T[8] * v.x + T[9] * v.y + T[10] * v.z + T[11] );
	const double w = T[12] * v.x + T[13] * v.y + T[14] * v.z + T[15];
	if (w == 1) return res; else return res * (1. / w);
}
inline bvhdbl3 tinybvh_transform_vector( const bvhdbl3& v, const double* T )
{
	return bvhdbl3( T[0] * v.x + T[1] * v.y + T[2] * v.z, T[4] * v.x +
		T[5] * v.y + T[6] * v.z, T[8] * v.x + T[9] * v.y + T[10] * v.z );
}
TINYBVH_FORCEINLINE bvhdbl3 tinybvh_cross( const bvhdbl3& a, const bvhdbl3& b )
{
	return bvhdbl3( a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x );
}
TINYBVH_FORCEINLINE double tinybvh_dot( const bvhdbl3& a, const bvhdbl3& b ) { return a.x * b.x + a.y * b.y + a.z * b.z; }
TINYBVH_FORCEINLINE double tinybvh_halfarea( const bvhdbl3& v ) { return v.x < -BVH_DBL_FAR ? 0 : (v.x * v.y + v.y * v.z + v.z * v.x); } // for SAH calculations
TINYBVH_FORCEINLINE uint32_t tinybvh_maxdim( const bvhdbl3& v ) { uint32_t r = fabs( v.x ) > fabs( v.y ) ? 0 : 1; return fabs( v.z ) > fabs( v[r] ) ? 2 : r; }

// Double-precision 4x4 matrix, the counterpart of bvhmat4 for BLASInstanceEx.
struct bvhdblmat4
{
	bvhdblmat4() = default;
	constexpr double& operator [] ( const int32_t i ) { return cell[i]; }
	constexpr const double& operator [] ( const int32_t i ) const { return cell[i]; }
	double cell[16] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
};
inline bvhdbl3 tinybvh_transform_point( const bvhdbl3& v, const bvhdblmat4& T ) { return tinybvh_transform_point( v, T.cell ); }
inline bvhdbl3 tinybvh_transform_vector( const bvhdbl3& v, const bvhdblmat4& T ) { return tinybvh_transform_vector( v, T.cell ); }

#endif // DOUBLE_PRECISION_SUPPORT

// ============================================================================
//
//        T R A I T S
//
// ============================================================================

// bvh_traits maps the scalar type of a BVH instantiation to its vector types.
// Application code may specialize this for other vector libraries.
template <typename Float> struct bvh_traits;
template <> struct bvh_traits<float>
{
	using vec3 = bvhvec3;
	using vertex = bvhvec4;		// vertex storage: 16 bytes per vertex, w unused
	using slice = bvhvec4slice;
	using mat4 = bvhmat4;
	static constexpr bool wide_layouts = true;	// BVH4_CPU and BVH8_CPU can be attached to a TLAS.
	static constexpr uint32_t leafPrims = 8;
	static constexpr float leafCostScale = 0.25f;
};
#ifdef DOUBLE_PRECISION_SUPPORT
template <> struct bvh_traits<double>
{
	using vec3 = bvhdbl3;
	using vertex = bvhdbl3;		// vertex storage: 24 bytes per vertex
	using slice = bvhdbl3slice;
	using mat4 = bvhdblmat4;
	static constexpr bool wide_layouts = true;
	static constexpr uint32_t leafPrims = 4;
	static constexpr float leafCostScale = 0.25f;
};
#endif

// 'Far' sentinel per scalar type; BVH_FAR and BVH_DBL_FAR for templated code.
template <typename Float> constexpr Float bvh_far = Float( 0 );
template <> inline constexpr float bvh_far<float> = BVH_FAR;
template <> inline constexpr double bvh_far<double> = BVH_DBL_FAR;

// ============================================================================
//
//        T I N Y _ B V H   I N T E R F A C E
//
// ============================================================================

// The templated types live in tinybvh::impl; tinybvh provides aliases for the
// single precision (BVH, Ray, ..) and double precision (BVH_Double, RayEx, ..)
// instantiations.
namespace impl {

// With INST_IDX_BITS below 32, 32-bit indices store the instance index in the top bits of
// hit.prim, shifted by INST_IDX_SHFT. 64-bit indices always use a separate field.
template <typename Index> constexpr bool bvh_packed_inst = INST_IDX_BITS != 32 && sizeof( Index ) == 4;
template <typename Index> constexpr int bvh_inst_shift = bvh_packed_inst<Index> ? INST_IDX_SHFT : 0;
template <typename Index, bool packed = bvh_packed_inst<Index>> struct IntersectionInst { Index inst; };
template <typename Index> struct IntersectionInst<Index, true> {};

// Commonly used template - macro to improve code readability.
#define TEMPLATED template <typename Float, typename Index>
#if defined(__GNUC__) || defined(__clang__)
#define TINYBVH_PREFETCH(p) __builtin_prefetch(p)
#elif defined(_MSC_VER) && (defined(_M_X64) || defined(_M_IX86))
#define TINYBVH_PREFETCH(p) _mm_prefetch((const char*)(p),_MM_HINT_T0)
#else
#define TINYBVH_PREFETCH(p)
#endif
#define TEMPLATED_M template <int M, typename Float, typename Index>
#define PER_OCTANT template <bool posX, bool posY, bool posZ>

#if defined _MSC_VER || defined __GNUC__
#pragma pack(push, 4) // is there a good alternative for Clang / EMSCRIPTEN?
#endif
TEMPLATED struct Intersection : IntersectionInst<Index>
{
	// An intersection result is designed to fit in 16 bytes / four 32-bit values.
	// Beyond t, u, v, and prim, the obvious missing result is an instance id; consider
	// squeezing this in the 'prim' field in some way.
	// Using this data and the original triangle data, all other info for shading (such
	// as normal, texture color etc.) can be reconstructed.
	Float t, u, v;	// distance along ray & barycentric coordinates of the intersection
	Index prim;		// primitive index
	// 60 bytes of custom data - For the typical case, where Intersection is a member of a
	// cache-aligned Ray, this starts at a cache line boundary; Ray::time takes the last 4 bytes.
	void* auxData;
	union
	{
		unsigned char userChar[52];
		float userFloat[13];
		uint32_t userInt32[13];
		double userDouble[6];
		uint64_t userInt64[6];
	};
};
#if defined _MSC_VER || defined __GNUC__
#pragma pack(pop) // is there a good alternative for Clang / EMSCRIPTEN?
#endif

// 16 bits of mask to tell which BLASInstance to intersect or not.
// By default the mask will be initialized to intersect all instances.
#define RAY_MASK_INTERSECT_ALL 0xFFFF

TEMPLATED struct ALIGNED( 64 ) Ray
{
	// Basic ray class. Note: For single blas traversal it is expected that Ray::rD is
	// properly initialized. For tlas/blas traversal this is typically updated for each blas.
	using Vec3 = typename bvh_traits<Float>::vec3;
	Ray() = default;
	Ray( Vec3 origin, Vec3 direction, Float t = bvh_far<Float>, uint32_t rayMask = RAY_MASK_INTERSECT_ALL, float rayTime = 0 )
	{
		O = origin;
	#ifdef NORMALIZE_RAY_DIR
		D = tinybvh_normalize( direction );
	#else
		D = direction;
	#endif
		rD = tinybvh_rcp( D );
		hit.t = t, hit.u = hit.v = 0, hit.prim = 0;
		if constexpr (!bvh_packed_inst<Index>) hit.inst = 0;
		mask = rayMask & RAY_MASK_INTERSECT_ALL;
		time = rayTime;
	}
	void Normalize()
	{
		// 1.9.x API no longer normalizes ray direction in constructor: use Normalize where needed.
		D = tinybvh_normalize( D );
		rD = tinybvh_rcp( D );
	}
	// Records the hit primitive together with the instance index of the current BLAS.
	void SetHitPrim( const Index prim )
	{
		if constexpr (bvh_packed_inst<Index>) hit.prim = (prim & PRIM_IDX_MASK) + instIdx;
		else hit.prim = prim, hit.inst = instIdx;
	}
	ALIGNED( 16 ) Vec3 O; uint32_t mask = RAY_MASK_INTERSECT_ALL;
	ALIGNED( 16 ) Vec3 D; Index instIdx = 0;
	ALIGNED( 16 ) Vec3 rD;
	// A packed 16-byte hit record starts on a 16-byte boundary.
	alignas(bvh_packed_inst<Index> ? 16 : alignof(Intersection<Float, Index>)) Intersection<Float, Index> hit;
	// Motion blur: the ray's time in the shutter interval, in [0, 1]. Type is always float.
	float time = 0;
};

} // namespace impl

template <typename Float, typename Index, typename Vec3>
inline Float tinybvh_intersect_aabb( impl::Ray<Float, Index>& ray, const Vec3& aabbMin, const Vec3& aabbMax )
{
	// "slab test" ray/AABB intersection
	Float tx1 = (aabbMin.x - ray.O.x) * ray.rD.x, tx2 = (aabbMax.x - ray.O.x) * ray.rD.x;
	Float tmin = tinybvh_min( tx1, tx2 ), tmax = tinybvh_max( tx1, tx2 );
	Float ty1 = (aabbMin.y - ray.O.y) * ray.rD.y, ty2 = (aabbMax.y - ray.O.y) * ray.rD.y;
	tmin = tinybvh_max( tmin, tinybvh_min( ty1, ty2 ) );
	tmax = tinybvh_min( tmax, tinybvh_max( ty1, ty2 ) );
	Float tz1 = (aabbMin.z - ray.O.z) * ray.rD.z, tz2 = (aabbMax.z - ray.O.z) * ray.rD.z;
	tmin = tinybvh_max( tmin, tinybvh_min( tz1, tz2 ) );
	tmax = tinybvh_min( tmax, tinybvh_max( tz1, tz2 ) );
	if (tmax >= tmin && tmin < ray.hit.t && tmax >= 0) return tmin; else return bvh_far<Float>;
}

#if defined ENABLE_THREADED_BUILDS && !defined TINYBVH_NO_BUILTIN_POOL
// Default build hooks: a process-wide std::thread pool, implemented at the end of this file.
// Define TINYBVH_NO_BUILTIN_POOL if you prefer to provide your own interface.
void tinybvh_builtin_spawn( void (*fn)(void* payload), const void* payload, uint32_t payloadSize, void* userdata );
void tinybvh_builtin_barrier( void* userdata );
void tinybvh_builtin_parallel_for( uint32_t n, void (*fn)(uint32_t index, void* payload), void* payload, void* userdata );
// tinybvh_shutdown_builtin_pool: Releases the process-wide build pool, joining its worker threads.
// Optional; the pool is released automatically at exit, and re-created on the next build if needed.
void tinybvh_shutdown_builtin_pool();
#define TINYBVH_DEFAULT_SPAWN tinybvh_builtin_spawn
#define TINYBVH_DEFAULT_BARRIER tinybvh_builtin_barrier
#define TINYBVH_DEFAULT_PARALLEL_FOR tinybvh_builtin_parallel_for
#else
#define TINYBVH_DEFAULT_SPAWN nullptr
#define TINYBVH_DEFAULT_BARRIER nullptr
#define TINYBVH_DEFAULT_PARALLEL_FOR nullptr
#endif

struct BVHContext
{
	void* (*malloc)(size_t size, void* userdata) = malloc64;
	void (*free)(void* ptr, void* userdata) = free64;
	// Parallel build hooks: 'spawn' runs fn(payload-copy) asynchronously
	void (*spawn)(void (*fn)(void* payload), const void* payload, uint32_t payloadSize, void* userdata) = TINYBVH_DEFAULT_SPAWN;
	// Wait for spawned tasks
	void (*barrier)(void* userdata) = TINYBVH_DEFAULT_BARRIER;
	// Runs fn(i, payload) for i in [0,n) and block for the results
	void (*parallel_for)(uint32_t n, void (*fn)(uint32_t index, void* payload), void* payload, void* userdata) = TINYBVH_DEFAULT_PARALLEL_FOR;
	void* userdata = nullptr;
};

#undef TINYBVH_DEFAULT_SPAWN
#undef TINYBVH_DEFAULT_BARRIER
#undef TINYBVH_DEFAULT_PARALLEL_FOR

// The functions below serialize when no thread pool is available.

// Spawn fn(payload) asynchronously
inline void tinybvh_spawn( const BVHContext& ctx, void (*fn)(void*), const void* payload, uint32_t payloadSize )
{
	if (ctx.spawn) ctx.spawn( fn, payload, payloadSize, ctx.userdata ); else fn( (void*)payload );
}
// Wait for spawned tasks to finish
inline void tinybvh_barrier( const BVHContext& ctx ) { if (ctx.barrier) ctx.barrier( ctx.userdata ); }
// tinybvh_parallel_for: run body( i ) for i in [0,n), in parallel when the context supplies a pool.
template <typename F> inline void tinybvh_parallel_for( const BVHContext& ctx, uint32_t n, const F& body )
{
	if (ctx.parallel_for) ctx.parallel_for( n, []( uint32_t i, void* p ) { (*(const F*)p)(i); },
		const_cast<void*>((const void*)&body), ctx.userdata );
	else for (uint32_t i = 0; i < n; i++) body( i );
}

// Bonsai's top tree builders, for BVHBuildSettings::bonsaiTopTree.
enum BonsaiTopTree : uint32_t
{
	BONSAI_TOP_BINNED = 0,	// the binned SIMD builder: fast, and the default
	BONSAI_TOP_FULLSWEEP,	// a full sweep: in tests usually the better top tree
	BONSAI_TOP_HPLOC,		// H-PLOC: sometimes the better one, and then by a margin
	BONSAI_TOP_CHEAPEST		// all three, keeping the lowest SAH: better trees, slower builds
};

struct BVHBuildSettings
{
	bool usePresplitting = false;	// pre-split triangles before building the BVH.
	bool useSpatialSplits = false;	// split triangles during construction: Bonsai HQ, or SBVH with binnedBVH.
	float minSpatialOverlap = 1e-3f; // for SBVH: minimal overlap; if less, a spatial split is avoided.
	bool spatialSkipSmallestAxis = true; // for SBVH: skip smallest axis for spatial splits.
	bool presplitPostPass = true;	// attempt to un-split primitives in leaves after a presplit build.
	float presplitFactor = 0.3f;	// presplit budget relative to input data size.
	bool useFullSweep = false;		// for experiments only; full-sweep SAH builder.
	// Default builders: Bonsai (Ganestam et al., 2015) and, with useSpatialSplits, Bonsai HQ (Ganestam &
	// Doggett, 2016). They run on the SIMD builder (float; AVX or NEON); without it, Build() uses the
	// reference builder, or SBVH for useSpatialSplits; as with useSIMDifavailable = false.
	bool binnedBVH = false;			// use the binned SAH builders instead: the SIMD builder, or SBVH with useSpatialSplits.
	uint32_t bonsaiGridPrims = 256;	// Bonsai: grid resolution target, in primitives per grid cell (empty cells included).
	float bonsaiPruneFactor = 0.1f;	// Bonsai, Bonsai HQ: prune mini trees larger than this fraction of the average mini tree; 0 disables.
	uint32_t bonsaiTopTree = BONSAI_TOP_BINNED; // Bonsai, Bonsai HQ: how the top tree is built; see BonsaiTopTree.
	bool useHPLOC = false;			// H-PLOC builder; builds trees identical to NexusBVH CUDA code, for comparisons.
	bool keepSplitting = false;		// subdivide regardless of what SAH prefers; see SplitLeafs.
	bool postOptimize = false;		// optimize generated BVH by parallel reinsertion; see BVH_Verbose::Optimize.
	int optimizeIterations = 25;	// default optimization iterations.
	bool useSIMDifavailable = true;	// set to false to use the scalar reference builder, or SBVH with useSpatialSplits.
#ifdef ENABLE_THREADED_BUILDS
	bool enableThreading = true;	// default to threaded builds.
#else
	bool enableThreading = false;	// build the BVH on the calling thread.
#endif
	bool discardIntermediates = false; // do not keep original BVH after conversion.
	bool minimizeMemUse = true;		// size intermediate data exactly, at a small cost in build time.
};

enum BVHType : uint32_t
{
	// Every BVH class is derived from BVHBase, but we don't use virtual functions, for
	// performance reasons. For a TLAS over a mix of BVH layouts we do however need this
	// kind of behavior when transitioning from a TLAS leaf to a BLAS root node.
	LAYOUT_UNDEFINED = 0,
	LAYOUT_BVH = 1,
	LAYOUT_BVH_VERBOSE,
	LAYOUT_BVH_GPU,
	LAYOUT_MBVH,
	LAYOUT_BVH4_CPU,
	LAYOUT_BVH4_GPU,
	LAYOUT_CWBVH,
	LAYOUT_BVH8_SIMD,
	LAYOUT_VOXELSET,
	LAYOUT_BVH4_AMD_HW,
	LAYOUT_CWBVH8_AMD_HW,
	LAYOUT_DOBB,
	LAYOUT_BVH_MOTION,
	LAYOUT_BVH6_INTEL_HW,
	LAYOUT_BVH12_NVIDIA_HW
};

namespace impl {

TEMPLATED class BVHBase;
TEMPLATED class BVH;
TEMPLATED class BVH_Verbose;
TEMPLATED class BVH_GPU;
TEMPLATED_M class MBVH;
TEMPLATED class BVH4_GPU;
TEMPLATED class BVH4_CPU;
TEMPLATED class BVH4_AMD_HW;
TEMPLATED class CWBVH8_AMD_HW;
TEMPLATED class BVH6_INTEL_HW;
TEMPLATED class BVH12_NVIDIA_HW;
TEMPLATED class BVH8_CWBVH;
TEMPLATED class BVH8_CPU;
TEMPLATED class BVH_DOBB;
TEMPLATED class BVH_Motion;
TEMPLATED class BLASInstance;
TEMPLATED struct BVHTriLeaf;

// Task trampolines of the SIMD builders in the platform headers; friends of BVH.
void BVHBuildAVXSubtree( void* payload );
void BVHBuildNEONSubtree( void* payload );

// Set by the platform headers for the instantiations that have a SIMD builder.
TEMPLATED struct BVHSIMDBuilders { static constexpr bool available = false; };

// bin bounds in a single record: the negated minimum, then the maximum.
template <typename Float> struct ALIGNED( 32 ) BVHBinBox
{
	typename bvh_traits<Float>::vec3 negMin; Float pad0;
	typename bvh_traits<Float>::vec3 bmax; Float pad1;
};

TEMPLATED class BVHBase
{
public:
	using Traits = bvh_traits<Float>;
	using Vec3 = typename Traits::vec3;
	using BinBox = BVHBinBox<Float>;
	using Vertex = typename Traits::vertex;
	using Slice = typename Traits::slice;
	using Mat4 = typename Traits::mat4;
	using Ray = impl::Ray<Float, Index>;
	using Intersection = impl::Intersection<Float, Index>;
	using BVH = impl::BVH<Float, Index>;
	using BVH_Verbose = impl::BVH_Verbose<Float, Index>;
	using BLASInstance = impl::BLASInstance<Float, Index>;
	using BVHTriLeaf = impl::BVHTriLeaf<Float, Index>;
	struct ALIGNED( 32 ) Fragment
	{
		// A fragment stores the bounds of an input primitive. The name 'Fragment' is from
		// "Parallel Spatial Splits in Bounding Volume Hierarchies", 2016, Fuetterling et al.,
		// and refers to the potential splitting of these boxes for SBVH construction.
		Vec3 bmin;					// AABB min x, y and z
		Index primIdx;				// index of the original primitive
		Vec3 bmax;					// AABB max x, y and z
		uint32_t clipped = 0;		// Fragment is the result of clipping if > 0.
		void Extend( Vec3 p ) { bmin = tinybvh_min( p, bmin ); bmax = tinybvh_max( p, bmax ); }
	};
	// BVH flags, maintained by tiny_bvh.
protected:
	bool refittable = true;			// refits are safe only if the tree has no spatial splits.
	bool rebuildable = true;		// false after ConvertFrom an external tree, for layouts that refit or optimize it in place.
	bool hasHoles = false;	// threaded builds and MergeLeafs produce BVHs with unused nodes.
	bool orderedNodes = true;		// depth-first: children follow their parents, subtree prims are contiguous. Not after Bonsai.
	bool bvhOverAabbs = false;	// a BVH over AABBs is useful for e.g. TLAS traversal.
	bool bvhOverIndices = false;	// a BVH over indices cannot translate primitive index to vertex index.
	Index leafsSplit = 0;		// leaves are known to hold at most this many primitives; 0 means unknown.
public:
	// read-only queries on the flags.
	bool isRefittable() const { return refittable; }
	bool isRebuildable() const { return rebuildable; }
	bool mayHaveHoles() const { return hasHoles; }
	bool hasOrderedNodes() const { return orderedNodes; }
	bool isOverAABBs() const { return bvhOverAabbs; }
	bool isOverIndices() const { return bvhOverIndices; }
	bool threadedBuild = true;		// will be disabled for small meshes.
	// BVH construction flags and settings.
	BVHBuildSettings settings;		// build settings: presplitting, full-sweep etc.
	float c_trav = C_TRAV;			// cost of a traversal step, used to steer SAH construction.
	float c_int = C_INT;			// cost of a primitive intersection, used to steer SAH construction.
	BVHContext context;				// context used to provide user-defined allocation functions.
	BVHType layout = LAYOUT_UNDEFINED; // BVH layout identifier.
	// Keep track of allocated buffer size to avoid repeated allocation during layout conversion.
	Index allocatedNodes = 0;		// number of nodes allocated for the BVH.
	Index usedNodes = 0;			// number of nodes used for the BVH.
	Index triCount = 0;				// number of primitives in the BVH.
	Index idxCount = 0;				// number of primitive indices; can exceed triCount for SBVH.
	bool lQuads = false;			// some layouts test a whole leaf at once; adjust SAH cost for this.
	uint32_t leafGran = bvh_traits<Float>::leafPrims;	// prims per SIMD batch in such a leaf.
	uint32_t hqbvhbins = HQBVHBINS;	// number of bins to use in SBVH construction.
	bool hqbvhoddeven = false;		// if true, odd levels will use one extra bin during construction.
	// SBVH builder: nodes of at most this many prims become leaves without being split.
	// Set to 0 to leave the decision to SAH.
	uint32_t hqLeafPrims = 0;
	Vec3 aabbMin, aabbMax;			// bounds of the root node of the BVH.
	// Opacity maps support.
	uint32_t opmapN = 0;			// opacity micro map subdivision: 0 = no maps.
	uint32_t* opmap = 0;			// opacity micro maps; opmapN^2 bits per triangle.
	bool hasOpacityMicroMaps() const { return opmapN > 0; }
	void SetOpacityMicroMaps( uint32_t* mapData, uint32_t N ) { opmap = N ? mapData : nullptr, opmapN = N; } // N = 0: no maps
	// First word of a BVH cache file: version, scalar and index width, and layout.
	uint32_t CacheHeader() const { return uint32_t( TINY_BVH_CACHE_VERSION + (sizeof( Float ) << 16) + (sizeof( Index ) << 20) + (layout << 24) ); }
protected:
	// allocation plumbing and flag propagation
	void* AlignedAlloc( size_t size ) const;
	void AlignedFree( void* ptr ) const;
	// Single-object allocation - used for the atomic build counters.
	template <class T, class V> T* ContextNew( const V& init )
	{
		void* mem = AlignedAlloc( sizeof( T ) );
		return mem ? new (mem) T( init ) : nullptr;
	}
	template <class T> void ContextDelete( T*& obj )
	{
		if (obj) obj->~T(), AlignedFree( obj ), obj = 0;
	}
	// SAH cost of a leaf counts its primitives in whole SIMD batches for the layouts that test a
	// leaf as one: a leaf of five costs the same as a leaf of eight when the batch is eight wide.
	Index LeafPrims( const Index n ) const { return lQuads ? (Index)(((uint32_t)n + leafGran - 1) / leafGran) * leafGran : n; }
	// Threading helpers. ParallelFor runs body( i ) for i in [0, n), on the pool only if 'threads';
	// enableThreading = false must keep a build on the calling thread.
	template <typename F> void ParallelFor( const bool threads, const uint32_t n, const F& body ) const
	{
		if (threads && n > 1) tinybvh_parallel_for( context, n, body ); else for (uint32_t i = 0; i < n; i++) body( i );
	}
	// Whether loops over the pool are allowed at all, and whether a build over 'prims' primitives uses it.
	bool PoolAvailable() const
	{
	#ifdef ENABLE_THREADED_BUILDS
		return settings.enableThreading && context.parallel_for;
	#else
		return false;
	#endif
	}
	bool UseThreads( const Index prims ) const
	{
	#ifdef ENABLE_THREADED_BUILDS
		return settings.enableThreading && prims >= MT_BUILD_THRESHOLD && context.spawn && context.barrier;
	#else
		return (void)prims, false;
	#endif
	}
	// Pool tasks for n items, perTask each, at most maxTasks; 1 for small inputs, or without 'threads'.
	static uint32_t TaskCount( const bool threads, const Index n, const Index perTask, const uint32_t maxTasks )
	{
		const Index t = threads ? n / perTask : 0;
		return t < 2 ? 1 : (uint32_t)tinybvh_min( (Index)maxTasks, t );
	}
	// First item of slice s of n items in 'slices' slices.
	static Index SliceStart( const Index n, const uint32_t s, const uint32_t slices ) { return (Index)(((uint64_t)n * s) / slices); }
	void CopyBasePropertiesFrom( const BVHBase& original );	// copy flags from one BVH to another
	// a layout passes its build settings on to the layout it is built from.
	void PassSettingsTo( BVHBase& dst ) const { dst.context = context, dst.settings = settings, dst.c_int = c_int, dst.c_trav = c_trav; }
	~BVHBase() {}
	TINYBVH_FORCEINLINE bool TriHit( const Ray& ray, const Slice& verts, const Index i0, const Index i1, const Index i2, Float& tHit, Float& uHit, Float& vHit ) const;
	TINYBVH_FORCEINLINE void IntersectTri( Ray& ray, const Index idx, const Slice& verts, const Index i0, const Index i1, const Index i2 ) const;
	TINYBVH_FORCEINLINE bool TriOccludes( const Ray& ray, const Slice& verts, const Index triIdx, const Index i0, const Index i1, const Index i2 ) const;
	// The same three tests on given vertices (Vertex or Vec3); BVH_Motion interpolates them first.
	template <typename V> TINYBVH_FORCEINLINE bool TriHit( const Ray& ray, const V& v0, const V& v1, const V& v2, Float& tHit, Float& uHit, Float& vHit ) const;
	template <typename V> TINYBVH_FORCEINLINE void IntersectTri( Ray& ray, const Index triIdx, const V& v0, const V& v1, const V& v2 ) const;
	template <typename V> TINYBVH_FORCEINLINE bool TriOccludes( const Ray& ray, const Index triIdx, const V& v0, const V& v1, const V& v2 ) const;
	static void PrecomputeTriangle( const Slice& vert, const Index i0, const Index i1, const Index i2, void* dst );
	static Float SA( const Vec3& aabbMin, const Vec3& aabbMax );
};

TEMPLATED class BVH : public BVHBase<Float, Index>
{
public:
	using Base = BVHBase<Float, Index>;
	using typename Base::Vec3;
	using typename Base::BinBox;
	using typename Base::Vertex;
	using typename Base::Slice;
	using typename Base::Mat4;
	using typename Base::Fragment;
	using typename Base::Ray;
	using typename Base::BVH_Verbose;
	using typename Base::BLASInstance;
	using Base::threadedBuild;
	using Base::settings;
	using Base::c_trav;
	using Base::c_int;
	using Base::context;
	using Base::layout;
	using Base::allocatedNodes;
	using Base::usedNodes;
	using Base::triCount;
	using Base::idxCount;
	using Base::lQuads;
	using Base::hqbvhbins;
	using Base::hqbvhoddeven;
	using Base::hqLeafPrims;
	using Base::leafsSplit;
	using Base::aabbMin;
	using Base::aabbMax;
	using Base::opmapN;
	using Base::opmap;
protected:
	using Base::refittable;
	using Base::hasHoles;
	using Base::orderedNodes;
	using Base::bvhOverAabbs;
	using Base::bvhOverIndices;
	using Base::AlignedAlloc;
	using Base::AlignedFree;
	using Base::ContextNew;
	using Base::ContextDelete;
	using Base::ParallelFor;
	using Base::PoolAvailable;
	using Base::UseThreads;
	using Base::LeafPrims;
	using Base::TaskCount;
	using Base::SliceStart;
	using Base::CopyBasePropertiesFrom;
	using Base::SA;
	using Base::IntersectTri;
	using Base::TriOccludes;
public:
	template <typename, typename> friend class BVH_GPU;
	template <typename, typename> friend class BVH4_CPU;
	template <typename, typename> friend class BVH8_CPU;
	template <typename, typename> friend class BVH8_CWBVH;
	template <typename, typename> friend class BVH_DOBB;
	template <int, typename, typename> friend class MBVH;
	struct SubdivTask { Index node, sliceStart, sliceEnd; uint32_t depth; };
	struct BVHNode
	{
		// 'Traditional' 32-byte BVH node layout, as proposed by Ingo Wald.
		// When aligned to a cache line boundary, two of these fit together.
		// The double precision version has 64-bit indices and is 64 bytes.
		Vec3 aabbMin; Index leftFirst; // 16 bytes
		Vec3 aabbMax; Index triCount;  // 16 bytes
		bool isLeaf() const { return triCount > 0; /* empty BVH leaves do not exist */ }
		bool Intersect( const Vec3& bmin, const Vec3& bmax ) const;
		Float SurfaceArea() const { return BVHBase<Float, Index>::SA( aabbMin, aabbMax ); }
	};
	BVH( BVHContext ctx = {} ) { layout = LAYOUT_BVH; context = ctx; }
	BVH( const BVH_Verbose& original ) { layout = LAYOUT_BVH; ConvertFrom( original ); }
	BVH( const Vertex* vertices, const Index primCount ) { layout = LAYOUT_BVH; Build( vertices, primCount ); }
	BVH( const Slice& vertices ) { layout = LAYOUT_BVH; Build( vertices ); }
	BVH( const BVH& ) = delete; // owns its allocations, so it cannot be copied.
	BVH( BVH&& ) noexcept;
	BVH& operator=( BVH&& ) noexcept;
	~BVH();
	// point this at another's data without taking ownership of it
	void ReferenceFrom( const BVH& other ) { *this = other; }
	// give up the buffers without freeing them: another object has taken them over
	void ReleaseOwnership();
	// reset to a pristine empty object, freeing nothing, with 'ctx' installed
	void DropReference( BVHContext ctx = {} );
	bool Save( const char* fileName, const bool includeGeometry = true );
	bool Load( const char* fileName, const Vertex* vertices, const Index primCount );
	bool Load( const char* fileName, const Vertex* vertices, const Index* indices, const Index primCount );
	bool Load( const char* fileName, const Slice& vertices, const Index* indices = 0, const Index primCount = 0 );
	// Load: build a BVH straight from a file saved with its geometry; see Save.
	static BVH Load( const char* fileName, BVHContext ctx = {} );
	void FreeGeometry();
	void BuildQuick( const Vertex* vertices, const Index primCount );
	void BuildQuick( const Slice& vertices );
	void Build( const Vertex* vertices, const Index primCount );
	void Build( const Slice& vertices );
	void Build( const Vertex* vertices, const Index* indices, const Index primCount );
	void Build( const Slice& vertices, const Index* indices, const Index primCount );
	void Build( BLASInstance* instances, const Index instCount, BVHBase<Float, Index>** blasses, const Index blasCount );
	void Build( BLASInstance* instances, const Index instCount, BVH** blasses, const Index blasCount );
	void Build( void (*customGetAABB)(const Index, Vec3&, Vec3&, void*), const Index primCount );
	void BuildAABB( const Vertex* aabbs, const Index primCount );
	// Leaves of one triangle pair or one triangle, for layouts that store pairs.
	void BuildPairs( const Slice& vertices, const Index* indices, const Index primCount, const Float maxGrowth = 2 );
	void BuildHQ( const Vertex* vertices, const Index primCount );
	void BuildHQ( const Slice& vertices );
	void BuildHQ( const Vertex* vertices, const Index* indices, const Index primCount );
	void BuildHQ( const Slice& vertices, const Index* indices, const Index primCount );
	// SIMD builder. Uses AVX or NEON, whichever the platform headers provide for this
	// instantiation. BVHSIMDBuilders<Float, Index>::available tells whether there is one.
	void BuildSIMD( const Vertex* vertices, const Index primCount );
	void BuildSIMD( const Slice& vertices );
	void BuildSIMD( const Vertex* vertices, const Index* indices, const Index primCount );
	void BuildSIMD( const Slice& vertices, const Index* indices, const Index primCount );
	int32_t Intersect( Ray& ray ) const;
	bool IsOccluded( const Ray& ray ) const;
	bool IntersectSphere( const Vec3& pos, const Float r ) const;
	bool IntersectCapsule( const Vec3& p0, const Vec3& p1, const Float r ) const; // segment p0-p1, radius r
	void ConvertFrom( const BVH_Verbose& original, bool compact = true );
	void SplitLeafs( const Index maxPrims );
	void FitLeafs( const Index primCount );
	Float SAHCost( const Index nodeIdx = 0, uint32_t depth = 0 ) const;
	Float EPOCost( const Index nodeIdx = 0, uint32_t depth = 0 ) const;
	Index CollectNodes( const Index root, Index* list, const Index cap ) const;
	void Refit( const Index nodeIdx = 0 );
	void Compact();
	void Optimize( const uint32_t iterations = 25, uint32_t mu = 8, Float epsilon = Float( 0.1 ) );
	void MergeLeafs( const Index maxLeafPrims = 8 );
	Index NodeCount() const;
	Index LeafCount() const;
	uint32_t Depth() const;
	Index PrimCount( const Index nodeIdx = 0 ) const;
	// BVH type identification
	bool isTLAS() const { return instList != 0; }
	bool isBLAS() const { return instList == 0; }
	bool isIndexed() const { return vertIdx != 0; }
	bool hasCustomGeom() const { return customIntersect != 0; }
private:
	// Compact's depth-first walk, and the subtrees that spread work over the pool.
	template <bool COPY, bool STOP, typename F> void CompactWalk( BVHNode* dst, Index* idx, Index node, Index& nodePtr, Index& idxPtr, const uint32_t stopDepth, F&& atStop ) const;
	uint32_t CollectSubtreeRoots( const uint32_t target, Index* roots, uint32_t& depth ) const;
	Float InteriorArea() const;
	// Recursive build entry points, scheduled via the threading hooks; the task trampolines are friends.
	void Build( Index nodeIdx = 0, uint32_t depth = 0 );
	void BuildFullSweep( Index nodeIdx = 0, uint32_t depth = 0 );
	void BuildHQTask( Index nodeIdx, uint32_t depth, Index sliceStart, Index sliceEnd, Index* triIdxB );
	void BinObjects( const Index from, const Index to, const Vec3& nmin3, const Vec3& rpd3, const uint32_t binCount, BinBox* box, Index* cnt, const uint32_t stride ) const;
	void BinSpatial( const Index from, const Index to, const int32_t a, const Float nodeMin, const Float planeDist, const uint32_t binCount, BinBox* box, Index* cntIn, Index* cntOut ) const;
	template <typename F> void SweepBins( const BinBox* box, const Index* cntL, const Index* cntR, const uint32_t binCount, const Float rSAV, const F& accept ) const;
	Index ForcedSplit( const BVHNode& node, Vec3& lMin, Vec3& lMax, Vec3& rMin, Vec3& rMax );
	void FinalizeLeaf( const BVHNode& node ) { for (Index i = node.leftFirst; i < node.leftFirst + node.triCount; i++) primIdx[i] = fragment[primIdx[i]].primIdx; }
	void BuildSIMDSubtree( Index nodeIdx = 0, uint32_t depth = 0, bool allowTasks = true, bool allowSlices = true );
	void BuildBonsai();
	void BuildBonsaiTrees( const Index cells );
	struct BonsaiHQState { Index* idxTmp; uint8_t* mask[2]; Index threshold; std::atomic<Index> cells{ 0 }; };
	struct ALIGNED( 64 ) BonsaiHQPart
	{
		// six fragment sets, [0..2] left of the plane and [3..5] right: fragments that do not straddle it, straddlers
		// whole (by centroid), and straddlers clipped to that side (whole, if clipping leaves nothing on either side).
		BinBox box[6];
		Index n[6], both, left, right, frag;
		Vec3 cmin2[2], cmax2[2];
		void Clear() { for (int k = 0; k < 6; k++) BinBoxClear( box[k] ), n[k] = 0; both = 0; }
		void Merge( const BonsaiHQPart & o ) { for (int k = 0; k < 6; k++) BinBoxMerge( box[k], o.box[k] ), n[k] += o.n[k]; both += o.both; }
	};
	struct ALIGNED( 64 ) BonsaiHQNext { BonsaiHQPart sum; Vec3 cmin2, cmax2; uint32_t axis; Float pos2; bool fused; };
	// a partition: fragments [first, first + count) at the start of its slice [first, end), and its record 'in'.
	struct BonsaiHQTask { Index first, count, end; uint32_t depth; BonsaiHQNext in; };
	static constexpr uint32_t BONSAI_HQ_MAX_DEPTH = 64;
	void BuildBonsaiHQ( const Slice& vertices, const Index* indices, const Index prims );
	void BonsaiHQPartition( BonsaiHQState& st, const BonsaiHQTask& start );
	struct BonsaiHQEmit { Vec3 cmin2[2], cmax2[2]; Index at[2], frag; };
	void BonsaiHQDistribute( BonsaiHQState& st, const uint8_t* mask, uint8_t* maskOut, const Index lo, const Index hi, const uint32_t axis,
		const Float pos2, const bool doSplit, BonsaiHQPart& p, const BonsaiHQNext* plan, BonsaiHQPart* next );
	void BonsaiHQDistributeFrag( BonsaiHQEmit& e, BonsaiHQState& st, const uint8_t* mask, uint8_t* maskOut, const Index i, const uint32_t axis,
		const Float pos2, const bool doSplit, const BonsaiHQNext* plan, BonsaiHQPart* next );
	void BonsaiHQDistributeBegin( BonsaiHQEmit& e, const BonsaiHQPart& p, const BonsaiHQNext* plan, BonsaiHQPart* next );
	static void BonsaiHQDistributeEnd( const BonsaiHQEmit& e, BonsaiHQPart& p );
	void BonsaiHQClassify( uint8_t* mask, const Index lo, const Index hi, const uint32_t axis, const Float pos2, BonsaiHQPart& p ) const;
	uint8_t BonsaiHQClassifyFrag( const Fragment& f, const uint32_t axis, const Float pos2, BonsaiHQPart& p ) const;
	void BuildBonsaiCell( const Index nodeIdx, const bool allowTasks );
	Index BonsaiPrune( const Index root, const Float threshold, BVHNode* promoted, Index* vacated ) const;
	void BuildHPLOC();
	void PrepareSIMDBuildFragSlice( const Index first, const Index last, const Index* indices,
		const int8_t* vertData, const uint32_t stride4, void* frags, Float* rootMin, Float* rootMax );
	void BuildSIMDBinTask( const Index first, const Index last, void* binbox,
		uint32_t* count, const Float* nmin4, const Float* rpd4 );
	template <typename, typename> friend void BVHBuildSubtree( void* payload );
	template <typename, typename> friend void BVHBuildFullSweepSubtree( void* payload );
	template <typename, typename> friend void BVHBuildHQSubtree( void* payload );
	template <typename, typename> friend void BVHBuildBonsaiCell( void* payload );
	template <typename, typename> friend void BVHBonsaiHQPartition( void* payload );
	template <typename, typename> friend struct BVHBonsaiHQArgs;
	friend void BVHBuildAVXSubtree( void* payload );
	friend void BVHBuildNEONSubtree( void* payload );
	BVH& operator=( const BVH& ) = default;
	void PrepareSIMDBuild( const Slice& vertices, const Index* indices, const Index primCount, const Index extraFrags = 0 );
	// presplitting for the SIMD builders; Bonsai HQ splits as it partitions instead.
	bool SIMDPresplit() const { return settings.usePresplitting && (settings.binnedBVH || !settings.useSpatialSplits); }
	void BuildSIMDFinalize();
	void PrepareHQBuild( const Slice& vertices, const Index* indices, const Index prims );
	void BuildHQ();
	void PrepareBuild( const Slice& vertices, const Index* indices, const Index primCount );
	void ReserveNodes( const Index nodes );
	void SetInput( const Slice& vertices, const Index* indices );
	template <typename F> void BuildFromBounds( const Index n, const F& bounds );
	void PairTriangles( const Index triangles, const Float maxGrowth, uint32_t* partner );
	void InitFragments( const Index first, const Index last, Vec3& bmin, Vec3& bmax );
	static void BinBoxClear( BinBox& b );
	static void BinBoxMerge( BinBox& b, const BinBox& o );
	static void BinBoxAddFrag( BinBox& b, const Fragment& f );
	static void BinBoxAdd( BinBox& b, const Vec3& mn, const Vec3& mx );
	static Vec3 BinBoxMin( const BinBox& b ) { return Vec3( -b.negMin.x, -b.negMin.y, -b.negMin.z ); }
	static Vec3 BinBoxMax( const BinBox& b ) { return b.bmax; }
	static Float BinBoxArea( const BinBox& b ) { return tinybvh_halfarea( Vec3( b.bmax.x + b.negMin.x, b.bmax.y + b.negMin.y, b.bmax.z + b.negMin.z ) ); }
	// Nodes this small are split exactly rather than binned; see SplitSmallExact. The
	// AVX2 sort in tiny_bvh_x86_float.h covers exactly this many lanes.
	static constexpr uint32_t HQ_EXACT_PRIMS = 8;
	bool SplitSmallExact( const BVHNode& node, const Vec3& minDim, Index* idxTmp, Index& A, Index& B,
		Vec3& bestLMin, Vec3& bestLMax, Vec3& bestRMin, Vec3& bestRMax ) const;
	void SortByCentroid( const Index* frag, const uint32_t n, const uint32_t axis, uint8_t* order ) const;
	void ClipFragToBins( const Fragment& orig, const int32_t bin1, const int32_t bin2, const uint32_t axis,
		const Float nodeMin, const Float planeDist, BinBox* sbinBox ) const;
	uint32_t SplitFrag( const Fragment& orig, Fragment& left, Fragment& right, const uint32_t splitAxis, const Float splitPos ) const;
	static uint32_t SplitFragMask( const Fragment& left, const Fragment& right );
	void CombineLeafs( const Index primCount );
	Float SplitPriority( const Fragment& f ) const;
	Index Presplit();
	static Float GetNodeSize( const Float extent, const Float globalSize );
	void PresplitPostPass();
	inline Float SplitCostSAH( const Float rAparent, const Float Aleft, const Index Nleft, const Float Aright, const Index Nright ) const;
	inline Float NoSplitCostSAH( const Index Nparent ) const;
	Float EPOArea( const Index subtreeRoot, const Index nodeIdx = 0 ) const;
	Float TriArea( const Index triIdx ) const;
	Float PrimArea( const Index slot ) const;
protected:
	PER_OCTANT int32_t IntersectOctant( Ray& ray ) const;
	PER_OCTANT int32_t IntersectTLASOctant( Ray& ray ) const;
	PER_OCTANT bool IsOccludedOctant( const Ray& ray ) const;
	PER_OCTANT bool IsOccludedTLASOctant( const Ray& ray ) const;
public:
	// WiVeC bundle traversal over the TLAS: TINYBVH_BUNDLE_RAYS rays at a time.
	int32_t IntersectBundle( Ray* rays ) const;
	int32_t IsOccludedBundle( Ray* rays, bool* occluded ) const;
	// Basic BVH data
	Slice verts = {};				// pointer to input primitive array: 3 vertices per tri.
	Index* vertIdx = 0;			// vertex indices, only used in case the BVH is built over indexed prims.
	bool ownsGeometry = false;	// set by Load when the geometry came out of the file rather than the caller.
	bool hasMotion = false;		// TLAS: an instance or a BLAS moves; set by the TLAS build.
	Index* primIdx = 0;				// primitive index array; capacity >= allocatedNodes / 2, see below.
	BLASInstance* instList = 0;		// instance array, for top-level acceleration structure.
	BVHBase<Float, Index>** blasList = 0; // blas array, for TLAS traversal.
	Index blasCount = 0;			// number of blasses in blasList.
	BVHNode* bvhNode = 0;			// BVH node pool, Wald 32-byte format. Root is always in node 0.
	Index newNodePtr = 0;			// used during build to keep track of next free node in pool.
	Index nextFrag = 0;				// used during SBVH build to keep track of next free fragment.
	Fragment* fragment = 0;			// input primitive bounding boxes.
	// Builders skip reallocation when allocatedNodes suffices, and then assume primIdx and
	// fragment hold allocatedNodes / 2 entries, which is what every builder allocates. Code
	// that replaces primIdx (Compact, ConvertFrom) must keep at least that capacity.
	// Custom geometry intersection callback
	bool (*customIntersect)(Ray&, const Index, void*) = 0;
	bool (*customIsOccluded)(const Ray&, const Index, void*) = 0;
	void* customUserdata = 0;
private:
#ifdef ENABLE_THREADED_BUILDS
	// Atomic counters for threaded builds
	std::atomic<Index>* atomicNewNodePtr = 0;
	std::atomic<Index>* atomicNextFrag = 0;
#endif
	// The shared node counter of a threaded build, which continues from newNodePtr. StopNodeCounter
	// waits for the spawned tasks unless the builder did, and returns the count to newNodePtr.
	void StartNodeCounter()
	{
	#ifdef ENABLE_THREADED_BUILDS
		if (threadedBuild) atomicNewNodePtr = this->template ContextNew<std::atomic<Index>>( newNodePtr );
	#endif
	}
	void StopNodeCounter( const bool barrier = true )
	{
	#ifdef ENABLE_THREADED_BUILDS
		if (!threadedBuild) return;
		if (barrier) tinybvh_barrier( context );
		newNodePtr = atomicNewNodePtr->load();
		ContextDelete( atomicNewNodePtr );
	#else
		(void)barrier;
	#endif
	}
	Index AllocNodePair()
	{
	#ifdef ENABLE_THREADED_BUILDS
		if (threadedBuild) return atomicNewNodePtr->fetch_add( 2, std::memory_order_relaxed );
	#endif
		const Index n = newNodePtr;
		newNodePtr += 2;
		return n;
	}
	Index* scratchPad = 0; // scratch index buffer; parallel partition in threaded BuildSIMD.
	// data for full sweep builder
	struct SweepBounds { Vec3 bmin, bmax; }; // 24 bytes: fragment bounds, in sorted order.
	uint8_t* flag = 0;
	Index* sortedIdx[3] = { 0 };
	SweepBounds* sortedBnds[3] = { 0 };	// per-axis fragment bounds; keeps the sweeps linear.
	SweepBounds* tmpBnds = 0;			// scratch for the stable partition of sortedBnds.
	Float* SARs = 0;
	void GatherSweepBounds( uint32_t axis );
};

TEMPLATED class BVH_GPU : public BVHBase<Float, Index>
{
public:
	using Base = BVHBase<Float, Index>;
	using typename Base::Vec3;
	using typename Base::Vertex;
	using typename Base::Slice;
	using typename Base::Ray;
	using typename Base::BVH;
	using typename Base::BLASInstance;
	using Base::settings;
	using Base::c_trav;
	using Base::c_int;
	using Base::context;
	using Base::layout;
	using Base::allocatedNodes;
	using Base::usedNodes;
	using Base::triCount;
	using Base::idxCount;
	using Base::aabbMin;
	using Base::aabbMax;
protected:
	using Base::hasHoles;
	using Base::orderedNodes;
	using Base::bvhOverAabbs;
	using Base::AlignedAlloc;
	using Base::AlignedFree;
	using Base::CopyBasePropertiesFrom;
public:
	struct BVHNode
	{
		// Alternative 64-byte BVH node layout, which specifies the bounds of
		// the children rather than the node itself. This layout is used by
		// Aila and Laine in their seminal GPU ray tracing paper.
		Vec3 lmin; uint32_t left;
		Vec3 lmax; uint32_t right;
		Vec3 rmin; uint32_t triCount;
		Vec3 rmax; uint32_t firstTri; // total: 64 bytes
		bool isLeaf() const { return triCount > 0; }
	};
	BVH_GPU( BVHContext ctx = {} ) { layout = LAYOUT_BVH_GPU; context = ctx; }
	BVH_GPU( const BVH& original ) { /* DEPRECATED */ ConvertFrom( original ); }
	BVH_GPU( const BVH_GPU& ) = delete; // owns its allocations, so it cannot be copied
	BVH_GPU( BVH_GPU&& ) noexcept;
	BVH_GPU& operator=( BVH_GPU&& ) noexcept;
	~BVH_GPU();
	void Build( const bvhvec4* vertices, const Index primCount );
	void Build( const Slice& vertices );
	void Build( const bvhvec4* vertices, const Index* indices, const Index primCount );
	void Build( const Slice& vertices, const Index* indices, const Index primCount );
	void Build( BLASInstance* instances, const Index instCount, BVHBase<Float, Index>** blasses, const Index blasCount );
	void BuildAABB( const bvhvec4* aabbs, const Index primCount );
	void BuildHQ( const bvhvec4* vertices, const Index primCount );
	void BuildHQ( const Slice& vertices );
	void BuildHQ( const bvhvec4* vertices, const Index* indices, const Index primCount );
	void BuildHQ( const Slice& vertices, const Index* indices, const Index primCount );
	void Optimize( const uint32_t iterations = 25, uint32_t mu = 8 );
	static BVH_GPU Load( const char* fileName, BVHContext ctx = {} );
	Float SAHCost( const Index nodeIdx = 0 ) { return bvh.SAHCost( nodeIdx ); }
	void ConvertFrom( const BVH& original, bool compact = true );
	int32_t Intersect( Ray& ray ) const;
	bool IsOccluded( const Ray& ray ) const { FALLBACK_SHADOW_QUERY( ray ); }
	// BVH data
	BVHNode* bvhNode = 0;			// BVH node in Aila & Laine format.
	BVH bvh;						// BVH_GPU is created from BVH and uses its data.
	Slice orderedVerts = {};		// Vertex data ordered according to triIdx.
	bool ownBVH = true;				// False when ConvertFrom receives an external bvh.
private:
	BVH_GPU& operator=( const BVH_GPU& ) = default;
};

TEMPLATED class BVH_Verbose : public BVHBase<Float, Index>
{
public:
	using Base = BVHBase<Float, Index>;
	using typename Base::Vec3;
	using typename Base::Vertex;
	using typename Base::Slice;
	using typename Base::Fragment;
	using typename Base::BVH;
	using Base::c_trav;
	using Base::c_int;
	using Base::context;
	using Base::layout;
	using Base::allocatedNodes;
	using Base::usedNodes;
	using Base::triCount;
	using Base::idxCount;
	using Base::aabbMin;
	using Base::aabbMax;
protected:
	using Base::refittable;
	using Base::hasHoles;
	using Base::orderedNodes;
	using Base::bvhOverIndices;
	using Base::AlignedAlloc;
	using Base::AlignedFree;
	using Base::CopyBasePropertiesFrom;
	using Base::SA;
	using Base::ParallelFor;
	using Base::PoolAvailable;
	using Base::SliceStart;
	using Base::TaskCount;
public:
	struct BVHNode
	{
		// This node layout has some extra data per node: It stores left and right
		// child node indices explicitly, and stores the index of the parent node.
		// This format exists primarily for the BVH optimizer.
		Vec3 aabbMin; Index left;
		Vec3 aabbMax; Index right;
		Index triCount, firstTri, parent;
		Float dummy[5]; // total: 64 bytes.
		bool isLeaf() const { return triCount > 0; }
		Float SA() const { return BVHBase<Float, Index>::SA( aabbMin, aabbMax ); }
	};
	BVH_Verbose( BVHContext ctx = {} ) { layout = LAYOUT_BVH_VERBOSE; context = ctx; }
	BVH_Verbose( const BVH& original ) { /* DEPRECATED */ layout = LAYOUT_BVH_VERBOSE; ConvertFrom( original ); }
	BVH_Verbose( const BVH_Verbose& ) = delete; // owns its allocations, so it cannot be copied
	BVH_Verbose( BVH_Verbose&& ) noexcept;
	BVH_Verbose& operator=( BVH_Verbose&& ) noexcept;
	~BVH_Verbose();
	void ConvertFrom( const BVH& original, bool compact = true );
	Float SAHCost( const Index nodeIdx = 0 ) const;
	int32_t NodeCount() const;
	void Refit( const Index nodeIdx = 0, bool skipLeafs = false );
	void CheckFit( const Index nodeIdx = 0, bool skipLeafs = false );
	void Compact();
	void SortIndices();
	void SplitLeafs( const Index maxPrims = 1 );
	Index mergeLeafCap = 8; // largest leaf MergeLeafs may form.
	void MergeLeafs();
	void Optimize( const uint32_t iterations = 25, uint32_t mu = 8, Float epsilon = Float( 0.1 ) );
private:
	void OptimizeSearch( const Index in, const Float minGain, Float& dbest, Index& outbest ) const;
	uint32_t OptimizeNodes( const Index in, const Index out, Index* node ) const;
	void OptimizeReinsert( const Index in, const Index out );
	Index CountSubtreeTris( const Index nodeIdx, Index* counters );
	void MergeSubtree( const Index nodeIdx, Index* newIdx, Index& newIdxPtr );
public:
	// BVH data
	Slice verts = {};				// pointer to input primitive array: 3 vertices per tri.
	Fragment* fragment = 0;			// input primitive bounding boxes.
	Index* primIdx = 0;				// primitive index array - pointer copied from original.
	BVHNode* bvhNode = 0;			// BVH node with additional info, for BVH optimizer.
private:
	BVH_Verbose& operator=( const BVH_Verbose& ) = default;
};

TEMPLATED_M class MBVH : public BVHBase<Float, Index>
{
public:
	using Base = BVHBase<Float, Index>;
	using typename Base::Vec3;
	using typename Base::Vertex;
	using typename Base::Slice;
	using typename Base::Ray;
	using typename Base::BVH;
	using Base::settings;
	using Base::c_trav;
	using Base::c_int;
	using Base::context;
	using Base::layout;
	using Base::allocatedNodes;
	using Base::usedNodes;
	using Base::triCount;
	using Base::lQuads;
	using Base::aabbMin;
	using Base::aabbMax;
protected:
	using Base::hasHoles;
	using Base::orderedNodes;
	using Base::AlignedAlloc;
	using Base::AlignedFree;
	using Base::CopyBasePropertiesFrom;
	using Base::SA;
public:
	struct MBVHNode
	{
		// M-wide (aka 'shallow') BVH layout.
		Vec3 aabbMin; Index firstTri;
		Vec3 aabbMax; Index triCount;
		Index child[M];
		uint32_t childCount;
		uint32_t dummy[((30 - M) & 3) + 1]; // dummies are for alignment.
		bool isLeaf() const { return triCount > 0; }
	};
	MBVH( BVHContext ctx = {} ) { layout = LAYOUT_MBVH; context = ctx; }
	MBVH( BVH& original ) { /* DEPRECATED */ layout = LAYOUT_MBVH; ConvertFrom( original ); }
	MBVH( const MBVH& ) = delete; // owns its allocations, so it cannot be copied
	MBVH( MBVH&& ) noexcept;
	MBVH& operator=( MBVH&& ) noexcept;
	~MBVH();
	// point this at another's data without taking ownership of it
	void ReferenceFrom( const MBVH& other ) { *this = other; }
	// give up the buffers without freeing them
	void ReleaseOwnership();
	// reset to a pristine empty object, freeing nothing, with 'ctx' installed.
	void DropReference( BVHContext ctx = {} );
	template <typename, typename> friend class BVH4_GPU;
	template <typename, typename> friend class BVH4_AMD_HW;
	template <typename, typename> friend class CWBVH8_AMD_HW;
	template <typename, typename> friend class BVH6_INTEL_HW;
	template <typename, typename> friend class BVH12_NVIDIA_HW;
	template <typename, typename> friend class BVH4_CPU;
	template <typename, typename> friend class BVH8_CPU;
	template <typename, typename> friend class BVH8_CWBVH;
	template <typename, typename> friend class BVH_DOBB;
	void Build( const Vertex* vertices, const Index primCount );
	void Build( const Slice& vertices );
	void Build( const Vertex* vertices, const Index* indices, const Index primCount );
	void Build( const Slice& vertices, const Index* indices, const Index primCount );
	void BuildHQ( const Vertex* vertices, const Index primCount );
	void BuildHQ( const Slice& vertices );
	void BuildHQ( const Vertex* vertices, const Index* indices, const Index primCount );
	void BuildHQ( const Slice& vertices, const Index* indices, const Index primCount );
	void Optimize( const uint32_t iterations = 25, uint32_t mu = 8 );
	void Refit( const Index nodeIdx = 0 );
	Index LeafCount( const Index nodeIdx = 0 ) const;
	static MBVH Load( const char* fileName, BVHContext ctx = {} );
	Float SAHCost( const Index nodeIdx = 0 ) const;
	void ConvertFrom( BVH& original, bool compact = true );
	// pass 3 of ConvertFrom, split so each output level can be decoded in parallel.
	uint32_t DecodeWalk( const BVH& original, const Index src, const uint8_t* dist, Index* term ) const;
	void DecodeCount( const BVH& original, const Index from, const Index to, const uint8_t* dist,
		const Index* srcNode, Index* first ) const;
	void DecodeWrite( const BVH& original, const Index from, const Index to, const uint8_t* dist,
		const uint8_t* flag, const Index* subFirst, const Index* subCount, const Index* first, Index* srcNode );
	void DecodeEmit( const BVH& original, const Index i, const Index* term, const uint32_t n, const Index firstChild,
		const uint8_t* flag, const Index* subFirst, const Index* subCount, Index* srcNode );
	// For BVH4_CPU and BVH8_CPU: collapse bvh into leaves of at most one leaf's worth of prims, and lay
	// the result out in 64-byte blocks: blocks[n] is the size of the subtree at n, base[n] its first block.
	void ConvertForCPULayout();
	Index BlockLayout( const uint32_t nodeBlocks, const uint32_t leafBlocks, uint32_t* blocks, uint32_t* base, Index* order ) const;
	Index BlockLayoutParallel( const uint32_t tasks, const uint32_t nodeBlocks, const uint32_t leafBlocks, uint32_t* blocks, uint32_t* base, Index* order ) const;
	// BVH data
	MBVHNode* mbvhNode = 0;			// BVH node for M-wide BVH.
	BVH bvh;						// MBVH<M> is created from BVH and uses its data.
	bool ownBVH = true;				// False when ConvertFrom receives an external bvh.
	// collapse settings, consumed by ConvertFrom
	Index leafPrimLimit = 0;		// max prims the collapse may merge into one leaf; 0 disables merging
	Float leafCostScale = 1;		// a leaf's price in the collapse, as a fraction of c_int; see bvh_traits
	// Visit probability per node, replacing SAH in the collapse cost model. SAH is used if 0.
	const Float* nodeProb = 0;
private:
	// ConvertFrom and its decode passes: node flags, and the marker for output nodes without a source node.
	static constexpr uint8_t USED = 1, CONTIG = 2, ASLEAF = 4;
	static constexpr Index NOTANODE = (Index)-1;
	MBVH& operator=( const MBVH& ) = default;
};

TEMPLATED class BVH4_GPU : public BVHBase<Float, Index>
{
public:
	using Base = BVHBase<Float, Index>;
	using typename Base::BVH;
	using typename Base::Vec3;
	using typename Base::Slice;
	using typename Base::Ray;
	using Base::settings;
	using Base::c_trav;
	using Base::c_int;
	using Base::context;
	using Base::layout;
	using Base::allocatedNodes;
	using Base::usedNodes;
	using Base::triCount;
protected:
	using Base::AlignedAlloc;
	using Base::AlignedFree;
	using Base::CopyBasePropertiesFrom;
	using Base::PrecomputeTriangle;
public:
	struct BVHNode // actual struct is unused; left here to show structure of data in bvh4Data.
	{
		// 4-way BVH node, optimized for GPU rendering
		struct aabb8 { uint8_t xmin, ymin, zmin, xmax, ymax, zmax; }; // quantized
		Vec3 aabbMin; uint32_t c0Info;			// 16
		Vec3 aabbExt; uint32_t c1Info;			// 16
		aabb8 c0bounds, c1bounds; uint32_t c2Info;	// 16
		aabb8 c2bounds, c3bounds; uint32_t c3Info;	// 16; total: 64 bytes
		// childInfo, 32bit:
		// msb:        0=interior, 1=leaf
		// leaf:       16 bits: relative start of triangle data, 15 bits: triangle count.
		// interior:   31 bits: child node address, in float4s from BVH data start.
		// Triangle data: directly follows nodes with leaves. Per tri:
		// - bvhvec4 vert0, vert1, vert2
		// - uint vert0.w stores original triangle index.
		// We can make the node smaller by storing child nodes sequentially, but
		// there is no way we can shave off a full 16 bytes, unless aabbExt is stored
		// as chars as well, as in CWBVH.
	};
	BVH4_GPU( BVHContext ctx = {} ) { layout = LAYOUT_BVH4_GPU; context = ctx; }
	BVH4_GPU( const MBVH<4, Float, Index>& bvh4 ) { /* DEPRECATED */ layout = LAYOUT_BVH4_GPU; ConvertFrom( bvh4 ); }
	BVH4_GPU( const BVH4_GPU& ) = delete; // owns its allocations, so it cannot be copied
	BVH4_GPU( BVH4_GPU&& ) noexcept;
	BVH4_GPU& operator=( BVH4_GPU&& ) noexcept;
	~BVH4_GPU();
	void Build( const bvhvec4* vertices, const Index primCount );
	void Build( const Slice& vertices );
	void Build( const bvhvec4* vertices, const Index* indices, const Index primCount );
	void Build( const Slice& vertices, const Index* indices, const Index primCount );
	void BuildHQ( const bvhvec4* vertices, const Index primCount );
	void BuildHQ( const Slice& vertices );
	void BuildHQ( const bvhvec4* vertices, const Index* indices, const Index primCount );
	void BuildHQ( const Slice& vertices, const Index* indices, const Index primCount );
	bool Save( const char* fileName );
	bool Load( const char* fileName, const Index expectedTris );
	static BVH4_GPU Load( const char* fileName, BVHContext ctx = {} );
	void Optimize( const uint32_t iterations = 25, uint32_t mu = 8 );
	void ConvertFrom( const MBVH<4, Float, Index>& original, bool compact = true );
	Float SAHCost( const Index nodeIdx = 0 ) const { return bvh4.SAHCost( nodeIdx ); }
	int32_t Intersect( Ray& ray ) const;
	bool IsOccluded( const Ray& ray ) const { FALLBACK_SHADOW_QUERY( ray ); }
	// BVH data
	bvhvec4* bvh4Data = 0;			// 64-byte 4-wide BVH node for efficient GPU rendering.
	uint32_t allocatedBlocks = 0;	// node data and triangles are stored in 16-byte blocks.
	uint32_t usedBlocks = 0;		// actually used storage.
	MBVH<4, Float, Index> bvh4;		// BVH4_GPU is created from BVH4 and uses its data.
	bool ownBVH4 = true;			// False when ConvertFrom receives an external bvh.
private:
	BVH4_GPU& operator=( const BVH4_GPU& ) = default;
};

TEMPLATED class BVH4_AMD_HW : public BVHBase<Float, Index>
{
public:
	using Base = BVHBase<Float, Index>;
	using typename Base::BVH;
	using Base::allocatedNodes;
	using Base::c_int;
	using Base::c_trav;
	using Base::context;
	using Base::layout;
	using Base::settings;
	using Base::triCount;
	using Base::usedNodes;
	using typename Base::Ray;
	using typename Base::Slice;
	using typename Base::Vec3;
protected:
	using Base::AlignedAlloc;
	using Base::AlignedFree;
	using Base::CopyBasePropertiesFrom;
public:
	// Layout reference: GPURT RTIP2.0 / Mesa src/amd/vulkan/bvh/bvh.h (BOX32, BOX16 and triangle nodes).
	// These structs document the packed buffer; ConvertFrom writes bvhvec4 blocks. Regions: fp32 boxes from
	// offset 0 (the root), fp16 boxes, triangle nodes, then the parent IDs of the fp16 boxes.
	struct AMDBox32Node
	{
		struct aabb32 { float xmin, ymin, zmin, xmax, ymax, zmax; };
		// Child ID = (byteOffset >> 3) | type, with 64-byte aligned offsets.
		// The low three bits hold the type: 0 = triangle, 1 = triangle pair, 4 = BOX16, 5 = BOX32.
		// Empty children use UINT32_MAX and inverted bounds (+FLT_MAX, -FLT_MAX).
		uint32_t cPointers[4];
		aabb32 c0bounds, c1bounds, c2bounds, c3bounds; // bounds in child pointer order.
		// Byte 112: box flags (zero). Root only: byte 116 the fp16 region in 64-byte units, byte 120 the
		// fp16 parent ID table in 4-byte units. Byte 124: TinyBVH parent ID; UINT32_MAX at the root.
		uint32_t reserved[4];
	}; // 128 bytes.
	struct AMDBox16Node
	{
		uint32_t cPointers[4];
		uint32_t bounds[4][3]; // per child: x | y << 16, z | X << 16, Y | Z << 16 as halfs; minima rounded down, maxima up.
	}; // 64 bytes.
	struct AMDTriangleNode
	{
		struct vertVec3 { float x, y, z; };
		vertVec3 vertices[4]; // bytes 0..47: v0..v3. A pair (type 1): tri0 over (v0, v1, v2), tri1 over (v1, v3, v2).
		uint32_t triangle_id[2]; // bytes 48, 52: primitive index of tri0 and tri1.
		uint32_t reserved1; // byte 56: TinyBVH parent ID for traversal.
		uint32_t id; // byte 60: hardware ID, one byte per triangle: I and J vertex selectors (bits 0..3), opaque (bit 7).
	}; // 64 bytes.
	BVH4_AMD_HW( BVHContext ctx = {} ) { layout = LAYOUT_BVH4_AMD_HW; context = ctx; }
	BVH4_AMD_HW( const MBVH<4, Float, Index>& bvh4 ) { /* DEPRECATED */ layout = LAYOUT_BVH4_AMD_HW; ConvertFrom( bvh4 ); }
	BVH4_AMD_HW( const BVH4_AMD_HW& ) = delete; // owns its allocations, so it cannot be copied
	BVH4_AMD_HW( BVH4_AMD_HW&& ) noexcept;
	BVH4_AMD_HW& operator=( BVH4_AMD_HW&& ) noexcept;
	~BVH4_AMD_HW();
	void Build( const bvhvec4* vertices, const Index primCount );
	void Build( const Slice& vertices );
	void Build( const bvhvec4* vertices, const Index* indices, const Index primCount );
	void Build( const Slice& vertices, const Index* indices, const Index primCount );
	void BuildHQ( const bvhvec4* vertices, const Index primCount );
	void BuildHQ( const Slice& vertices );
	void BuildHQ( const bvhvec4* vertices, const Index* indices, const Index primCount );
	void BuildHQ( const Slice& vertices, const Index* indices, const Index primCount );
	bool Save( const char* fileName );
	bool Load( const char* fileName, const Index expectedTris );
	static BVH4_AMD_HW Load( const char* fileName, BVHContext ctx = {} );
	void Optimize( const uint32_t iterations = 25, uint32_t mu = 8 );
	void ConvertFrom( const MBVH<4, Float, Index>& original );
	Float SAHCost( const Index nodeIdx = 0 ) const { return bvh4.SAHCost( nodeIdx ); }
	// CPU traversal of the packed buffer, decoding the nodes as the hardware does; for validation.
	int32_t Intersect( Ray& ray ) const;
	bool IsOccluded( const Ray& ray ) const { FALLBACK_SHADOW_QUERY( ray ); }
	// Triangle k of a triangle node (1 for the second triangle of a pair), in hardware vertex order.
	static void NodeTriangle( const void* node, const uint32_t k, Vec3& v0, Vec3& v1, Vec3& v2, uint32_t& prim );
	// BVH data in 16-byte blocks; all nodes are 64-byte aligned.
	// The kernel uses a zero descriptor base and encodes the device address in the node pointer.
	bvhvec4* bvh4Data = 0;
	uint32_t allocatedBlocks = 0; // node data and triangles are stored in 16-byte blocks.
	uint32_t usedBlocks = 0; // actually used storage.
	MBVH<4, Float, Index> bvh4; // BVH4_AMD_HW is created from BVH4 and uses its data.
	bool ownBVH4 = true; // False when ConvertFrom receives an external bvh.
	bool pairEdges = true; // Build: pair triangles that share an edge before building (BVH::BuildPairs).
	float pairGrowth = 1.5f; // Build: maximum union surface area of a pair, relative to the mean of its triangles.
	float fp16Growth = 1.1f; // ConvertFrom: fp16 box node when its child boxes grow by at most this (in surface area).
private:
	static constexpr uint32_t NODE_TRIANGLE = 0, NODE_PAIR = 1, NODE_BOX16 = 4, NODE_BOX32 = 5;
	static uint32_t PackNodeID( uint32_t offset, uint32_t type ) { return (offset >> 3) | type; }
	uint32_t EncodeLeaf( const uint32_t nodeIdx, uint32_t* dst, const uint32_t parentID ) const;
	BVH4_AMD_HW& operator=( const BVH4_AMD_HW& ) = default;
};

TEMPLATED class CWBVH8_AMD_HW : public BVHBase<Float, Index>
{
public:
	using Base = BVHBase<Float, Index>;
	using Base::allocatedNodes;
	using Base::c_int;
	using Base::c_trav;
	using Base::context;
	using Base::layout;
	using Base::settings;
	using Base::triCount;
	using Base::usedNodes;
	using typename Base::BVH;
	using typename Base::Ray;
	using typename Base::Slice;
	using typename Base::Vec3;
protected:
	using Base::AlignedAlloc;
	using Base::AlignedFree;
	using Base::CopyBasePropertiesFrom;
public:
	// Layout reference: Mesa, src/amd/vulkan/bvh/bvh_defines.h (GFX12 nodes).
	// These structs document the packed buffer; ConvertFrom writes bvhvec4 blocks.
	struct AMDBoxChild
	{
		uint32_t dword0; // 12-bit xmin, 12-bit ymin, 4-bit cull flags, 4 unused bits.
		uint32_t dword1; // 12-bit zmin, 12-bit xmax, 8-bit ray mask.
		uint32_t dword2; // 12-bit ymax, 12-bit zmax, 4-bit type (box, or pair index), 4-bit range in 128-byte records.
	}; // 12 bytes.
	struct AMDBoxNode
	{
		uint32_t internal_base_id; // byte 0: first internal child, in 8-byte units.
		uint32_t primitive_base_id; // byte 4: record of the first primitive child, in 8-byte units.
		uint32_t parent_id; // byte 8: packed parent ID; UINT32_MAX at the root.
		bvhvec3 origin; // bytes 12..23: origin of the quantized child bounds.
		uint32_t child_count_exponents; // byte 24: three biased exponents and (child count - 1) in bits 28..30.
		uint32_t obb_matrix_index; // byte 28: 0x7f disables oriented bounding boxes.
		AMDBoxChild children[8]; // bytes 32..127: internal children first, primitive children next.
	}; // 128 bytes.
	struct AMDTriangleNode
	{
		uint32_t words[32]; // 52-bit header, compressed vertices and primitive IDs, 29-bit pair descriptors.
	}; // 128 bytes; up to 8 triangle pairs, possibly shared by several box nodes.
	CWBVH8_AMD_HW( BVHContext ctx = {} ) { layout = LAYOUT_CWBVH8_AMD_HW; context = ctx; }
	CWBVH8_AMD_HW( const MBVH<8, Float, Index>& bvh8 ) { /* DEPRECATED */ layout = LAYOUT_CWBVH8_AMD_HW; ConvertFrom( bvh8 ); }
	CWBVH8_AMD_HW( const CWBVH8_AMD_HW& ) = delete; // owns its allocations, so it cannot be copied
	CWBVH8_AMD_HW( CWBVH8_AMD_HW&& ) noexcept;
	CWBVH8_AMD_HW& operator=( CWBVH8_AMD_HW&& ) noexcept;
	~CWBVH8_AMD_HW();
	void Build( const bvhvec4* vertices, const Index primCount );
	void Build( const Slice& vertices );
	void Build( const bvhvec4* vertices, const uint32_t* indices, const Index primCount );
	void Build( const Slice& vertices, const uint32_t* indices, const Index primCount );
	void BuildHQ( const bvhvec4* vertices, const Index primCount );
	void BuildHQ( const Slice& vertices );
	void BuildHQ( const bvhvec4* vertices, const uint32_t* indices, const Index primCount );
	void BuildHQ( const Slice& vertices, const uint32_t* indices, const Index primCount );
	void Optimize( const uint32_t iterations = 25, uint32_t mu = 8 );
	bool Save( const char* fileName );
	bool Load( const char* fileName, const Index expectedTris );
	static CWBVH8_AMD_HW Load( const char* fileName, BVHContext ctx = {} );
	void ConvertFrom( const MBVH<8, Float, Index>& original, bool compact = true );
	Float SAHCost( const Index nodeIdx = 0 ) const { return bvh8.SAHCost( nodeIdx ); }
	// CPU traversal of the packed buffer, decoding the nodes as the hardware does; for validation.
	int32_t Intersect( Ray& ray ) const;
	bool IsOccluded( const Ray& ray ) const { FALLBACK_SHADOW_QUERY( ray ); }
	// Triangle pair p of a primitive record: returns the triangle count (1 or 2), vertices in v[0..5].
	static uint32_t RecordPair( const AMDTriangleNode& record, const uint32_t p, Vec3* v, uint32_t* prim );
	// BVH data in 16-byte blocks: box nodes, then primitive records; all 128-byte aligned.
	// The kernel uses a zero descriptor base and encodes the device address in the node pointer.
	bvhvec4* bvh8Data = 0;
	uint32_t allocatedBlocks = 0; // node data and triangles are stored in 16-byte blocks.
	uint32_t usedBlocks = 0; // actually used storage.
	MBVH<8, Float, Index> bvh8; // CWBVH8_AMD_HW is created from BVH8 and uses its data.
	bool ownBVH8 = true; // False when ConvertFrom receives an external bvh.
	bool pairEdges = true; // Build: pair triangles that share an edge before building (BVH::BuildPairs).
	float pairGrowth = 1.5f; // Build: maximum union surface area of a pair, relative to the mean of its triangles.
	uint32_t recordLookahead = 16; // ConvertFrom: box nodes considered for continuing an open primitive record.
private:
	static constexpr uint32_t NODE_TRIANGLE = 0, NODE_BOX32 = 5;
	static uint32_t PackNodeID( uint32_t offset, uint32_t type ) { return (offset >> 3) | type; }
	// A primitive record being filled by ConvertFrom. The bit fields are masks; computeNewNodeSize turns them into widths.
	struct encodingInfo
	{
		uint32_t xPrefixBits = 0, yPrefixBits = 0, zPrefixBits = 0; // OR of (vert ^ uniqueVerts[0]), per axis
		uint32_t trailingZeroBits = 0; // OR of all vertex components
		uint32_t baseIdx = 0; // primitive ID of the record's first triangle // TODO : Can be improved by choosing best PrimIdx
		uint32_t idxDiffBits = 0; // OR of (primitive ID ^ baseIdx)
		uint32_t uniqueVertCount = 0, pairCount = 0;
		bvhuint3 uniqueVerts[15]; // 4-bit vertex indices with 0xF reserved for procedural nodes: at most 15.
	};
	bool getVertsInfo( encodingInfo& info, const uint32_t leafIdx ) const;
	static int32_t computeNewNodeSize( const encodingInfo& info );
	void EncodePrimNode( const uint32_t* leaves, const uint32_t pairCount, uint32_t& nodeDataPtr );
	CWBVH8_AMD_HW& operator=( const CWBVH8_AMD_HW& ) = default;
};

TEMPLATED class BVH6_INTEL_HW : public BVHBase<Float, Index>
{
public:
	using Base = BVHBase<Float, Index>;
	using Base::allocatedNodes;
	using Base::c_int;
	using Base::c_trav;
	using Base::context;
	using Base::layout;
	using Base::settings;
	using Base::triCount;
	using Base::usedNodes;
	using typename Base::BVH;
	using typename Base::Ray;
	using typename Base::Slice;
	using typename Base::Vec3;
protected:
	using Base::AlignedAlloc;
	using Base::AlignedFree;
	using Base::CopyBasePropertiesFrom;
public:
	// Layout reference: Intel level-zero-raytracing-support, rtbuild/qbvh6.h, qnode.h, leaf.h (format DG2:
	// Alchemist, Battlemage, Meteor Lake, Lunar Lake). All data is in 64-byte blocks; the root is at byte 128.
	struct IntelHeader
	{
		uint32_t rtasFormat, reserved1; // ZE_RTAS_FORMAT_DG2 = 1.
		float bounds[6]; // scene bounds: lower xyz, upper xyz.
		uint32_t nodeDataStart, nodeDataCur, leafDataStart, leafDataCur; // allocator cursors, in 64-byte blocks.
		uint32_t proceduralDataStart, proceduralDataCur, backPointerDataStart, backPointerDataEnd;
		uint32_t numTimeSegments, numPrims, reserved[12];
		uint64_t dispatchGlobalsPtr;
	}; // 128 bytes.
	struct IntelNode6
	{
		float lower[3]; // origin of the quantization grid.
		int32_t childOffset; // first child, in 64-byte blocks relative to this node.
		uint8_t nodeType, pad; // 0 = mixed: child types in childData; 4 = fat leaf: all children are quads.
		int8_t exp[3]; // grid size per axis is 2^exp.
		uint8_t nodeMask;
		uint8_t childData[6]; // bits 0..1: size in blocks (0 for the last child), bits 2..5: child type / start prim.
		uint8_t q[6][6]; // lower_x, upper_x, lower_y, upper_y, lower_z, upper_z; lower 0x80, upper 0 = empty.
	}; // 64 bytes.
	struct IntelQuadLeaf
	{
		uint32_t shaderGeomMask; // 24-bit shader index, 8-bit geometry mask.
		uint32_t geomIndexFlags; // 29-bit geometry index, 1-bit type, 2-bit geometry flags (1 = opaque).
		uint32_t primIndex0;
		uint32_t pairInfo; // bits 0..4: primIndex1 - primIndex0, 16..21: j0, j1, j2, 22: last quad of a child.
		float v[4][3]; // triangle 0: v0, v1, v2; triangle 1: v[j0], v[j1], v[j2].
	}; // 64 bytes; stores one or two triangles.
	BVH6_INTEL_HW( BVHContext ctx = {} ) { layout = LAYOUT_BVH6_INTEL_HW; context = ctx; }
	BVH6_INTEL_HW( const BVH6_INTEL_HW& ) = delete; // owns its allocations, so it cannot be copied
	BVH6_INTEL_HW( BVH6_INTEL_HW&& ) noexcept;
	BVH6_INTEL_HW& operator=( BVH6_INTEL_HW&& ) noexcept;
	~BVH6_INTEL_HW();
	void Build( const bvhvec4* vertices, const Index primCount );
	void Build( const Slice& vertices );
	void Build( const bvhvec4* vertices, const Index* indices, const Index primCount );
	void Build( const Slice& vertices, const Index* indices, const Index primCount );
	void BuildHQ( const bvhvec4* vertices, const Index primCount );
	void BuildHQ( const Slice& vertices );
	void BuildHQ( const bvhvec4* vertices, const Index* indices, const Index primCount );
	void BuildHQ( const Slice& vertices, const Index* indices, const Index primCount );
	bool Save( const char* fileName );
	bool Load( const char* fileName, const Index expectedTris );
	void Optimize( const uint32_t iterations = 25, uint32_t mu = 8 );
	void ConvertFrom( const MBVH<6, Float, Index>& original );
	Float SAHCost( const Index nodeIdx = 0 ) const { return bvh6.SAHCost( nodeIdx ); }
	// CPU traversal of the packed buffer, for validation; the hardware does not use this.
	int32_t Intersect( Ray& ray ) const;
	bvhvec4* rtasData = 0; // the acceleration structure, ready for upload; 64-byte aligned.
	uint32_t allocatedBlocks = 0; // in 64-byte blocks.
	uint32_t usedBlocks = 0; // actually used storage.
	MBVH<6, Float, Index> bvh6; // BVH6_INTEL_HW is created from BVH6 and uses its data.
	bool ownBVH6 = true; // False when ConvertFrom receives an external bvh.
	static constexpr uint32_t LEAF_TRIS = 9; // triangles per fat leaf, as in Intel's builder.
private:
	static constexpr uint8_t NODE_INTERNAL = 0, NODE_QUAD = 4;
	static void InitNode( IntelNode6& node, bvhvec3 bmin, bvhvec3 bmax, const uint8_t type );
	static void SetChildBounds( IntelNode6& node, const uint32_t i, bvhvec3 bmin, bvhvec3 bmax );
	static void ChildBounds( const IntelNode6& node, const uint32_t i, bvhvec3& bmin, bvhvec3& bmax );
	static bool ChildValid( const IntelNode6& node, const uint32_t i ) { return !(node.q[0][i] & 0x80) || (node.q[1][i] & 0x80); }
	uint32_t EmitFatLeaf( const uint32_t srcNode, const uint32_t dstBlock, uint32_t blockPtr );
	BVH6_INTEL_HW& operator=( const BVH6_INTEL_HW& ) = default;
};

TEMPLATED class BVH12_NVIDIA_HW : public BVHBase<Float, Index>
{
public:
	using Base = BVHBase<Float, Index>;
	using Base::allocatedNodes;
	using Base::c_int;
	using Base::c_trav;
	using Base::context;
	using Base::layout;
	using Base::settings;
	using Base::triCount;
	using Base::usedNodes;
	using typename Base::BVH;
	using typename Base::Ray;
	using typename Base::Slice;
	using typename Base::Vec3;
	using typename Base::BLASInstance;
protected:
	using Base::AlignedAlloc;
	using Base::AlignedFree;
	using Base::CopyBasePropertiesFrom;
public:
	// NVIDIA's compacted BLAS format as decoded from Vulkan dumps on an RTX 5080, driver 617.42
	// (research/nvidia_as/FINDINGS.md, step 2), with PREFER_FAST_TRACE: header, direction table, complets,
	// triangle blocks, all in 128-byte lines. Fields marked 'unknown' hold the values the driver writes.
	// The TLAS (instance nodes, header tinybvhType) is TinyBVH's own: NVIDIA's TLAS format was not probed.
	struct NVHeader
	{
		uint32_t word0, word1, size, r0; // 0x00: 0x00110003 (low half unknown, bit 16: compacted), 8, size in bytes.
		uint32_t firstBlock, r1[3]; // 0x10: offset of the first triangle block (TLAS: first instance node).
		uint32_t firstComplet, r2[7]; // 0x20: offset of the root complet.
		uint64_t primIndexTable; // 0x40: ~0 (ALLOW_UPDATE builds only).
		uint32_t dirTable, r3[3]; // 0x48: offset of the direction table, 0x180.
		uint32_t complets, r4, refBudget, r5; // 0x58: complet count; 0x60: triangle-reference budget.
		uint32_t blockLines, blockCapacity, r6, prims; // 0x68: blocks, 0x6c: reserved blocks, 0x74: primitives.
		uint32_t geometries[2]; // 0x78, 0x7c: geometry count, twice.
		uint32_t r7[10];
		uint32_t refs, inactive; // 0xa8: stored triangle references, 0xac: inactive triangles.
		uint32_t r8[6];
		uint32_t constant1, r9; // 0xc8: 1, unknown.
		uint64_t address; // 0xd0: device address of this buffer.
		uint32_t buildFlags, constant2; // 0xd8: Vulkan build flags; 0xdc: 0x01010101, unknown.
		uint8_t compatibilityUUID[16]; // 0xe0: driver-specific; left zero.
		uint32_t rf0, tinybvhType, rf8, rfc; // 0xf4: TinyBVH's own: 0 BLAS, 1 TLAS.
		uint64_t sections[7]; // 0x100: compacted size, complets, 0, 0, blocks, 0, 0.
		uint32_t r10[6];
		uint16_t moments[6]; // 0x150: bf16 sums over the root's children of e_i * e_j (xx, yy, zz, xy, yz, xz).
		uint32_t r11[9];
	}; // 384 bytes.
	struct NVDirTable
	{
		// min / max of the vertices projected on 51 directions p / 5, |px| + |py| + |pz| = 5, as order-preserving
		// float keys, pushed outward by a few ulp.
		uint32_t n, zero, minMax[51][2];
		uint32_t pad[24];
	}; // 512 bytes.
	struct NVComplet
	{
		uint8_t flags, exp[3]; // 0x40, | 0x20 with leaf children; per-axis exponent e, step 2^(e-135), 0: flat.
		float origin[3]; // exact fp32 minimum of the subtree.
		int32_t firstBlock; // bytes from this complet to its first triangle block (0: no leaf children).
		uint32_t startSlot; // bits 24..27: first triangle in that block; bits 28..31: slot in the parent (15: root).
		int32_t parent, firstChild; // in lines, relative (root: 0; no complet children: 1).
		// q: lo, hi per axis, box = origin + [lo, hi + 1] * step; used: 0xff; leaf: 0 for a complet, else
		// bits 0..2 blocks advanced, 3..6 end index in that block (15: to its end), 7 non-opaque.
		struct Child { uint8_t q[6], used, leaf; } child[12];
	}; // 128 bytes.
	// 1024-bit little-endian bitstream. Bits 0..95: vertex 0 (anchor) as fp32; then vertices 1..V-1, fields of
	// wx, wy, wz bits that replace the anchor's bits above the shift s. Downward from bit 960: triangle 0's 2 flag
	// bits (vertices 0, 1, 2), 14-bit records flags | a << 2 | b << 6 | c << 10 for triangles 1..T-1, then their
	// pw-bit primitive fields. Bits 960..991: k << 29 | key of triangle 0. Bits 992..1023: wx-1, wy-1, wz-1, pw-1
	// (5 bits each), T-1 (4), s (5), 001.
	struct NVTriBlock { uint32_t bits[32]; };
	static constexpr uint32_t BLOCK_TRIS = 16, BLOCK_VERTS = 16;
	static uint32_t BlockTris( const NVTriBlock& b );
	static uint32_t BlockVerts( const NVTriBlock& b );
	static void BlockTri( const NVTriBlock& b, const uint32_t k, Vec3& v0, Vec3& v1, Vec3& v2, uint32_t& prim );
	// Box of child i of a complet, rounded outward to fp32.
	static void ChildBounds( const NVComplet& node, const uint32_t i, bvhvec3& bmin, bvhvec3& bmax );
	struct NVInstance
	{
		float worldToObject[3][4]; // precomputed inverse, applied to the ray.
		float objectToWorld[3][4]; // for hit shaders.
		uint64_t blas; // absolute address of the BLAS buffer, as VkDeviceAddress.
		uint32_t customIndexMask; // 24-bit custom index, 8-bit mask, as VkAccelerationStructureInstanceKHR.
		uint32_t sbtOffsetFlags; // 24-bit SBT record offset, 8-bit instance flags.
		uint32_t instanceIndex; // position in the instance array.
		uint32_t reserved[3];
	}; // 128 bytes.
	BVH12_NVIDIA_HW( BVHContext ctx = {} ) { layout = LAYOUT_BVH12_NVIDIA_HW; context = ctx; }
	BVH12_NVIDIA_HW( const BVH12_NVIDIA_HW& ) = delete; // owns its allocations, so it cannot be copied
	BVH12_NVIDIA_HW( BVH12_NVIDIA_HW&& ) noexcept;
	BVH12_NVIDIA_HW& operator=( BVH12_NVIDIA_HW&& ) noexcept;
	~BVH12_NVIDIA_HW();
	void Build( const bvhvec4* vertices, const Index primCount );
	void Build( const Slice& vertices );
	void Build( const bvhvec4* vertices, const Index* indices, const Index primCount );
	void Build( const Slice& vertices, const Index* indices, const Index primCount );
	void BuildHQ( const bvhvec4* vertices, const Index primCount );
	void BuildHQ( const Slice& vertices );
	void BuildHQ( const bvhvec4* vertices, const Index* indices, const Index primCount );
	void BuildHQ( const Slice& vertices, const Index* indices, const Index primCount );
	// TLAS: instance nodes store the address of the BLAS buffers; rebuild after a BLAS is rebuilt.
	void Build( BLASInstance* instances, const Index instCount, BVH12_NVIDIA_HW** blasses, const Index blasCount );
	bool Save( const char* fileName );
	bool Load( const char* fileName, const Index expectedTris );
	void Optimize( const uint32_t iterations = 25, uint32_t mu = 8 );
	void ConvertFrom( const MBVH<12, Float, Index>& original );
	Float SAHCost( const Index nodeIdx = 0 ) const { return bvh12.SAHCost( nodeIdx ); }
	// CPU traversal of the packed buffer, for validation.
	int32_t Intersect( Ray& ray ) const { return Traverse( rtasData, ray ); }
	bvhvec4* rtasData = 0; // the acceleration structure; 128-byte aligned.
	uint32_t allocatedLines = 0; // in 128-byte lines.
	uint32_t usedLines = 0;
	MBVH<12, Float, Index> bvh12; // BVH12_NVIDIA_HW is created from BVH12 and uses its data.
	bool ownBVH12 = true; // False when ConvertFrom receives an external bvh.
	static constexpr uint32_t LEAF_TRIS = 8; // the driver's leaves hold up to 8 triangles (grid probe).
	static constexpr uint32_t FIRST_COMPLET = 7; // line of the root complet: header 3, direction table 4.
private:
	static void InitComplet( NVComplet& node, const bvhvec3& bmin, const bvhvec3& bmax );
	static void SetChildBounds( NVComplet& node, const uint32_t i, const bvhvec3& bmin, const bvhvec3& bmax );
	struct OpenBlock { uint32_t vert[16][3], key[16], T, V; uint8_t tri[16][3]; } blk = {}; // block being filled
	uint32_t blkLine = 0, keyK = 4; // line of the block being filled; key format of the whole BVH
	bool TryAdd( const uint32_t* v, const uint32_t key );
	void FlushBlock();
	void WriteTables();
	int32_t Traverse( const bvhvec4* data, Ray& ray ) const;
	BVH12_NVIDIA_HW& operator=( const BVH12_NVIDIA_HW& ) = default;
};

TEMPLATED class BVH4_CPU : public BVHBase<Float, Index>
{
public:
	using Base = BVHBase<Float, Index>;
	using typename Base::BVH;
	using Base::opmap;
	using Base::opmapN;
	using typename Base::Vec3;
	using typename Base::Vertex;
	using typename Base::Slice;
	using typename Base::Ray;
	using typename Base::BVHTriLeaf;
	using Base::settings;
	using Base::c_trav;
	using Base::c_int;
	using Base::context;
	using Base::layout;
	using Base::usedNodes;
	using Base::triCount;
	using Base::lQuads;
protected:
	using Base::AlignedAlloc;
	using Base::AlignedFree;
	using Base::ParallelFor;
	using Base::PoolAvailable;
	using Base::TaskCount;
	using Base::SliceStart;
	using Base::rebuildable;
	using Base::CopyBasePropertiesFrom;
public:
	enum { EMPTY_BIT = 1 << 31, LEAF_BIT = 1 << 30 };
	void EmitNode( MBVH<4, Float, Index>& src, const uint32_t* base, Index n );
	struct ALIGNED( 64 ) BVHNode
	{
		// 4-way BVH node, optimized for CPU rendering. The SIMD kernels load the bounds of
		// the four children as vectors; the layout is 128 bytes for float, 256 for double.
		Float xmin[4], xmax[4];
		Float ymin[4], ymax[4];
		Float zmin[4], zmax[4];
		uint32_t child[4];		// bit 30: leaf flag, bit 31: empty slot, bits 28..0: block index.
		uint32_t perm[4];		// sorted lane order per octant, see ConvertFrom.
	};
	struct ALIGNED( 64 ) CacheLine { uint8_t data[64]; };
	BVH4_CPU( BVHContext ctx = {} ) { layout = LAYOUT_BVH4_CPU; context = ctx; lQuads = true; }
	BVH4_CPU( const BVH4_CPU& ) = delete; // owns its allocations, so it cannot be copied
	BVH4_CPU( BVH4_CPU&& ) noexcept;
	BVH4_CPU& operator=( BVH4_CPU&& ) noexcept;
	~BVH4_CPU();
	bool Save( const char* fileName );
	bool Load( const char* fileName, const Index expectedTris );
	void Build( const Vertex* vertices, const Index primCount );
	void Build( const Slice& vertices );
	void Build( const Vertex* vertices, const Index* indices, const Index prims );
	void Build( const Slice& vertices, const Index* indices, Index prims );
	void BuildHQ( const Vertex* vertices, const Index primCount );
	void BuildHQ( const Slice& vertices );
	void BuildHQ( const Vertex* vertices, const Index* indices, const Index prims );
	void BuildHQ( const Slice& vertices, const Index* indices, Index prims );
	void Optimize( const uint32_t iterations, uint32_t mu );
	void Refit();
	static BVH4_CPU Load( const char* fileName, BVHContext ctx = {} );
	Float SAHCost( const Index nodeIdx ) const;
	void ConvertFrom( MBVH<4, Float, Index>& original );
	int32_t Intersect( Ray& ray ) const;
	bool IsOccluded( const Ray& ray ) const;
	// Traversal kernels specialized for the ray octant; the platform headers provide these.
	PER_OCTANT int32_t IntersectOctant( Ray& ray ) const;
	PER_OCTANT bool IsOccludedOctant( const Ray& ray ) const;
	// WiVeC bundle traversal: TINYBVH_BUNDLE_RAYS rays at a time, closest hit.
	int32_t IntersectBundle( Ray* rays ) const;
	int32_t IsOccludedBundle( Ray* rays, bool* occluded ) const;
	// BVH4 data
	CacheLine* bvh4Data = 0;		// Interleaved interior (128b) and leaf (320b) data.
	MBVH<4, Float, Index> bvh4;		// BVH4_CPU is created from BVH4 and uses its data.
	bool ownBVH4 = true;			// false when ConvertFrom receives an external bvh4.
	uint32_t allocatedBlocks = 0;	// node data and triangles are stored in 64-byte blocks.
	uint32_t usedBlocks = 0;		// the amount of data actually used.
private:
	BVH4_CPU& operator=( const BVH4_CPU& ) = default;
};

TEMPLATED class BVH8_CWBVH : public BVHBase<Float, Index>
{
public:
	using Base = BVHBase<Float, Index>;
	using typename Base::BVH;
	using typename Base::Vec3;
	using typename Base::Slice;
	using typename Base::Ray;
	using Base::settings;
	using Base::c_trav;
	using Base::c_int;
	using Base::context;
	using Base::layout;
	using Base::triCount;
	using Base::idxCount;
protected:
	using Base::AlignedAlloc;
	using Base::AlignedFree;
	using Base::CopyBasePropertiesFrom;
	using Base::PrecomputeTriangle;
public:
	BVH8_CWBVH( BVHContext ctx = {} ) { layout = LAYOUT_CWBVH; context = ctx; }
	BVH8_CWBVH( MBVH<8, Float, Index>& bvh8 ) { /* DEPRECATED */ layout = LAYOUT_CWBVH; ConvertFrom( bvh8 ); }
	BVH8_CWBVH( const BVH8_CWBVH& ) = delete; // owns its allocations, so it cannot be copied
	BVH8_CWBVH( BVH8_CWBVH&& ) noexcept;
	BVH8_CWBVH& operator=( BVH8_CWBVH&& ) noexcept;
	~BVH8_CWBVH();
	bool Save( const char* fileName );
	bool Load( const char* fileName, const Index expectedTris );
	void Build( const bvhvec4* vertices, const Index primCount );
	void Build( const Slice& vertices );
	void Build( const bvhvec4* vertices, const Index* indices, const Index primCount );
	void Build( const Slice& vertices, const Index* indices, const Index primCount );
	void BuildHQ( const bvhvec4* vertices, const Index primCount );
	void BuildHQ( const Slice& vertices );
	void BuildHQ( const bvhvec4* vertices, const Index* indices, const Index primCount );
	void BuildHQ( const Slice& vertices, const Index* indices, const Index primCount );
	static BVH8_CWBVH Load( const char* fileName, BVHContext ctx = {} );
	void Optimize( const uint32_t iterations = 25, uint32_t mu = 8 );
	void ConvertFrom( const MBVH<8, Float, Index>& original, bool compact = true );
	// Greedy octant assignment for the children of one node, used by ConvertFrom.
	// An AVX2 version of this function is in tiny_bvh_x86_float.h.
	uint32_t SlotPermutation( const MBVH<8, Float, Index>& bvh8, const Index nodeIdx,
		const Vec3& nodeLo, const float rsx, const float rsy, const float rsz, uint8_t* const qbase ) const;
	Float SAHCost( const Index nodeIdx = 0 ) const;
	int32_t Intersect( Ray& ray ) const;
	bool IsOccluded( const Ray& ray ) const { FALLBACK_SHADOW_QUERY( ray ); }
	// BVH8 data
	bvhvec4* bvh8Data = 0;			// nodes in CWBVH format.
	bvhvec4* bvh8Tris = 0;			// triangle data for CWBVH nodes.
	uint32_t allocatedBlocks = 0;	// node data is stored in blocks of 16 byte.
	uint32_t usedBlocks = 0;		// actually used blocks.
	MBVH<8, Float, Index> bvh8;		// BVH8_CWBVH is created from BVH8 and uses its data.
	bool ownBVH8 = true;			// false when ConvertFrom receives an external bvh8.
	uint32_t usedTriBlocks = 0;		// 16-byte blocks actually used in bvh8Tris
	uint32_t allocatedTris = 0;		// 16-byte blocks allocated for bvh8Tris
private:
	BVH8_CWBVH& operator=( const BVH8_CWBVH& ) = default;
};

// Opacity micro maps: the micro-triangle at barycentrics (u, v) in an N x N map, and whether it
// is opaque in the map of primitive 'prim'. SIMD kernels compute the index themselves.
template <typename Float> TINYBVH_FORCEINLINE uint32_t tinybvh_opmap_index( const Float u, const Float v, const uint32_t N )
{
	const Float fN = (Float)N;
	const int row = int( (u + v) * fN ), diag = int( (1 - u) * fN );
	return (uint32_t)((row * row) + int( v * fN ) + (diag - (N - 1 - row)));
}
TINYBVH_FORCEINLINE bool tinybvh_opmap_opaque( const uint32_t* opmap, const uint32_t N, const uint64_t prim, const uint32_t idx )
{
	const uint32_t* om = opmap + prim * ((N * N + 31) >> 5);
	return (om[idx >> 5] >> (idx & 31)) & 1;
}

TEMPLATED struct ALIGNED( 64 ) BVHTriLeaf
{
	using Vec3 = typename bvh_traits<Float>::vec3;
	static constexpr uint32_t PRIMS = bvh_traits<Float>::leafPrims;
	Float v0x[PRIMS], v0y[PRIMS], v0z[PRIMS];
	Float e1x[PRIMS], e1y[PRIMS], e1z[PRIMS];
	Float e2x[PRIMS], e2y[PRIMS], e2z[PRIMS];
	Index primIdx[PRIMS]; // total: 320 bytes for float, 640 for double (8 prims, 64-bit indices).
	inline void SetData( const Vec3 & v0, const Vec3 & e1, const Vec3 & e2, const Index pidx, const uint32_t slot )
	{
		v0x[slot] = v0.x, v0y[slot] = v0.y, v0z[slot] = v0.z;
		e1x[slot] = e1.x, e1y[slot] = e1.y, e1z[slot] = e1.z;
		e2x[slot] = e2.x, e2y[slot] = e2.y, e2z[slot] = e2.z;
		primIdx[slot] = pidx;
	}
	// Scalar counterpart of the SIMD leaf tests: Moeller-Trumbore for triangle 'slot', with the
	// opacity map applied. Returns true for a hit in (0, tmax) and sets t, u and v.
	inline bool Intersect( const uint32_t slot, const Ray<Float, Index>&ray, const Float tmax, Float & t, Float & u, Float & v, const uint32_t * opmap, const uint32_t opmapN ) const
	{
		const Vec3 e1( e1x[slot], e1y[slot], e1z[slot] ), e2( e2x[slot], e2y[slot], e2z[slot] );
		const Vec3 h = tinybvh_cross( ray.D, e2 );
		const Float det = tinybvh_dot( e1, h );
		if (det == 0) return false;
		const Float f = 1 / det;
		const Vec3 s = ray.O - Vec3( v0x[slot], v0y[slot], v0z[slot] );
		u = f * tinybvh_dot( s, h );
		const Vec3 q = tinybvh_cross( s, e1 );
		v = f * tinybvh_dot( ray.D, q );
		if (!(u >= 0 && v >= 0 && u + v <= 1)) return false;
		t = f * tinybvh_dot( e2, q );
		if (!(t > 0 && t < tmax)) return false;
		if (opmap && !tinybvh_opmap_opaque( opmap, opmapN, primIdx[slot], tinybvh_opmap_index( u, v, opmapN ) )) return false;
		return true;
	}
};

// Storage for a single triangle, for BVH8_CPU.
TEMPLATED struct BVHTri1Leaf
{
	using Vec3 = typename bvh_traits<Float>::vec3;
	Vec3 v0, e1, e2;
	Index primIdx;				// total: 40 bytes
};

TEMPLATED class BVH8_CPU : public BVHBase<Float, Index>
{
public:
	using Base = BVHBase<Float, Index>;
	using typename Base::BVH;
	using Base::opmap;
	using Base::opmapN;
	using typename Base::Vec3;
	using typename Base::Vertex;
	using typename Base::Slice;
	using typename Base::Ray;
	using typename Base::BVHTriLeaf;
	using Base::settings;
	using Base::c_trav;
	using Base::c_int;
	using Base::context;
	using Base::layout;
	using Base::usedNodes;
	using Base::triCount;
	using Base::lQuads;
protected:
	using Base::AlignedAlloc;
	using Base::AlignedFree;
	using Base::ParallelFor;
	using Base::PoolAvailable;
	using Base::TaskCount;
	using Base::SliceStart;
	using Base::rebuildable;
	using Base::CopyBasePropertiesFrom;
public:
	enum { EMPTY_BIT = 1 << 31, LEAF_BIT = 1 << 30 };
	void EmitNode( MBVH<8, Float, Index>& src, const uint32_t* base, const uint32_t nullLeafBlock, Index n );
	struct ALIGNED( 64 ) BVHNode
	{
		// 8-way BVH node, optimized for CPU rendering.
		// Based on: "Accelerated Single Ray Tracing for Wide Vector Units", Fuetterling et al., 2017,
		// and the implementation by Mathijs Molenaar, https://github.com/mathijs727/pandora
		Float xmin[8], xmax[8];
		Float ymin[8], ymax[8];
		Float zmin[8], zmax[8];
		uint32_t child[8];		// bit 30: leaf flag, bits 28..0: index of child node or leaf.
		uint32_t unused[8];		// pads the node to four cache lines.
	};
	struct BVHNodeCompact
	{
		// Novel 128-byte 8-way BVH node.
		uint32_t child[8], perm[8];									// 64
		float d0, bminx, bminy, bminz, d1, bextx, bexty, bextz;		// 32
		uint32_t cbminmaxx[4], cbminmaxy[4];						// 32, total: 128
	};
	struct ALIGNED( 64 ) CacheLine { uint8_t data[64]; };
	BVH8_CPU( BVHContext ctx = {} ) { layout = LAYOUT_BVH8_SIMD; context = ctx; lQuads = true; }
	BVH8_CPU( const BVH8_CPU& ) = delete; // owns its allocations, so it cannot be copied
	BVH8_CPU( BVH8_CPU&& ) noexcept;
	BVH8_CPU& operator=( BVH8_CPU&& ) noexcept;
	~BVH8_CPU();
	bool Save( const char* fileName );
	bool Load( const char* fileName, const Index expectedTris );
	void Build( const Vertex* vertices, const Index primCount );
	void Build( const Slice& vertices );
	void Build( const Vertex* vertices, const Index* indices, const Index prims );
	void Build( const Slice& vertices, const Index* indices, Index prims );
	void BuildHQ( const Vertex* vertices, const Index primCount );
	void BuildHQ( const Slice& vertices );
	void BuildHQ( const Vertex* vertices, const Index* indices, const Index prims );
	void BuildHQ( const Slice& vertices, const Index* indices, Index prims );
	void Optimize( const uint32_t iterations, uint32_t mu );
	void Refit();
	static BVH8_CPU Load( const char* fileName, BVHContext ctx = {} );
	Float SAHCost( const Index nodeIdx ) const;
	void ConvertFrom( MBVH<8, Float, Index>& original );
	int32_t Intersect( Ray& ray ) const;
	bool IsOccluded( const Ray& ray ) const;
	// Traversal kernels specialized for the ray octant; the platform headers provide these.
	PER_OCTANT int32_t IntersectOctant( Ray& ray ) const;
	PER_OCTANT bool IsOccludedOctant( const Ray& ray ) const;
	// BVH8 data
	CacheLine* bvh8Data = 0;		// Interleaved interior (256b) and leaf (320b) data.
	MBVH<8, Float, Index> bvh8;		// BVH8_CPU is created from BVH8 and uses its data.
	bool ownBVH8 = true;			// false when ConvertFrom receives an external bvh8.
	uint32_t allocatedBlocks = 0;	// node data and triangles are stored in 64-byte blocks.
	uint32_t usedBlocks = 0;		// the amount of data actually used.
private:
	BVH8_CPU& operator=( const BVH8_CPU& ) = default;
};

// DOBB-BVH: an 8-wide compressed BVH whose nodes store their child boxes in one of 104
// discrete rotated frames. Based on "DOBB-BVH", Kern et al., HPG 2025,
// https://arxiv.org/abs/2506.22849.
#define TINYBVH_DOBB_BUILTIN
#define DOBB_AXIS_COUNT 13			// proxy k-DOP axes; only |K| = 13 is implemented.
#define DOBB_SMALL_M 4				// rotation steps per axis and direction ('m' in the paper).
#define DOBB_ROTATION_COUNT (DOBB_AXIS_COUNT * DOBB_SMALL_M * 2) // 104 discrete rotations.
#define DOBB_MAX_ROTATION_VALUES 44	// distinct values over all rotation matrix entries.
#define DOBB_AABB_ROTATION 255		// rotation index of a node that is not rotated.
#define DOBB_STACK_SIZE 512			// stack size for conversion and traversal.
#define DOBB_PI 3.14159265358979f	// PI for DOBB, move to more generic place once multiple BVH require it
#ifndef DOBB_ALPHA
#define DOBB_ALPHA 0.9f				// rotate a node if its oriented SA < alpha * AABB SA.
#endif

static_assert( DOBB_ROTATION_COUNT < DOBB_AABB_ROTATION, "rotation indices are uint8_t and 255 means 'no rotation'" );

// Per-node data that only exists during BVH_DOBB::ConvertFrom.
struct DOBBSidebandData
{
	float kDopNegExtents[DOBB_AXIS_COUNT];	// per proxy axis: min extent
	float kDopPosExtents[DOBB_AXIS_COUNT];	// per proxy axis: max extent
	uint8_t rotation;						// candidate rotation, propagated upwards.
	float AABBSASum;						// summed child AABB surface area; interior nodes only.
};

// Lookup tables for the discrete rotations: the rotations themselves, the reprojection
// of a k-DOP onto a rotated frame, and the best rotation per (axis, angle) cell.
class DOBB_LUT
{
public:
	static constexpr uint32_t AZIMUTH_BINS = 32, POLAR_BINS = 16, ANGLE_BINS = 16;
	struct Mat3f
	{
		float m[3][3];
		bvhvec3 Column( const uint32_t columnIdx ) const { return bvhvec3( m[0][columnIdx], m[1][columnIdx], m[2][columnIdx] ); }
	};
	struct Mat3i { uint8_t m[3][3]; };	// indices into rotationValueLUT.
	struct ReprojectionEntry
	{
		// the three proxy planes whose apex point bounds a k-DOP in one direction.
		uint8_t axisIdx[3];
		int8_t sign[3];
	};
	DOBB_LUT()
	{
		BuildRotationLUT();
		BuildReprojectionLUT();
		BuildAxisAzimuthLUT();
	}
	Mat3f GetRawEntry( const uint32_t rotIdx ) const;
	uint8_t GetRotationForBasis( const bvhvec3( &basis )[3] ) const;
	// LUT data
	float rotationValueLUT[DOBB_MAX_ROTATION_VALUES];
	Mat3i rotationLUT[DOBB_ROTATION_COUNT];
	ReprojectionEntry reprojectionLUT[DOBB_ROTATION_COUNT][6];
	uint8_t axisAzimuthLUT[AZIMUTH_BINS * POLAR_BINS * ANGLE_BINS];
private:
	static Mat3f RodriguesRotMat( const bvhvec3& axis, const float angle );
	static void BasisToAxisAngle( const bvhvec3( &basis )[3], bvhvec3& axis, float& angle );
	static uint32_t ToBin( const float fraction, const uint32_t binCount );
	static uint32_t AxisAngleToCell( const bvhvec3& axis, const float angle );
	static void FindQuadSphereTriangle( const bvhvec3& direction, ReprojectionEntry& entry );
	static void QuadSpherePointToProxyAxis( const bvhvec3& quadSpherePoint, uint8_t& axisIdx, int8_t& sign );
	float Similarity( const bvhvec3( &capitalB )[3], const uint32_t rotIdx ) const;
	uint8_t BruteForceBestRotation( const bvhvec3( &basis )[3] ) const;
	void BuildRotationLUT();
	void BuildReprojectionLUT();
	void BuildAxisAzimuthLUT();
};

TEMPLATED class BVH_DOBB : public BVHBase<Float, Index>
{
public:
	using Base = BVHBase<Float, Index>;
	using typename Base::Vec3;
	using typename Base::Vertex;
	using typename Base::Slice;
	using typename Base::Ray;
	using typename Base::BVH;
	using MBVH8 = MBVH<8, Float, Index>;
	using Base::settings;
	using Base::c_trav;
	using Base::c_int;
	using Base::context;
	using Base::layout;
	using Base::allocatedNodes;
	using Base::usedNodes;
	using Base::triCount;
	using Base::idxCount;
	using Base::aabbMin;
	using Base::aabbMax;
	using Base::refittable;
	using Base::hasHoles;
	using Base::opmap;
	using Base::opmapN;
protected:
	using Base::AlignedAlloc;
	using Base::AlignedFree;
	using Base::CopyBasePropertiesFrom;
	using Base::PassSettingsTo;
public:
	// the compressed nodes, the LUT and the k-DOP projections are single precision.
	static_assert( sizeof( Float ) == 4, "BVH_DOBB supports single precision only." );
	struct ALIGNED( 16 ) BVHNode
	{
		// 80-byte compressed 8-wide node in the CWBVH layout (Ylitie et al., 2017). The top
		// byte of childBaseIndexRotation holds the rotation of the frame the child boxes
		// are stored in; DOBB_AABB_ROTATION means world space.
		bvhvec3 nodeMinPoint;				// block 0: origin of the quantization grid,
		int8_t exponent[3];					//          per axis: step size is 2^exponent,
		uint8_t iMask;						//          bit set: slot holds an interior child.
		uint32_t childBaseIndexRotation;	// block 1: bits 0..23: first child node, 24..31: rotation,
		uint32_t triBaseIndex;				//          first entry of this node in dobbTris,
		uint8_t meta[8];					//          per slot: child type and offset.
		uint8_t qLo[3][8];					// block 2..4: quantized child bounds, per axis and slot.
		uint8_t qHi[3][8];
		static constexpr uint32_t CHILD_INDEX_BITS = 24;
		static constexpr uint32_t CHILD_INDEX_MASK = (1u << CHILD_INDEX_BITS) - 1u;
		uint32_t ChildBaseIndex() const { return childBaseIndexRotation & CHILD_INDEX_MASK; }
		uint8_t Rotation() const { return (uint8_t)(childBaseIndexRotation >> CHILD_INDEX_BITS); }
		void SetChildBaseIndexRotation( const uint32_t childBaseIndex, const uint8_t rotationIndex )
		{
			childBaseIndexRotation = (childBaseIndex & CHILD_INDEX_MASK) | ((uint32_t)rotationIndex << CHILD_INDEX_BITS);
		}
		uint8_t OccupiedMask() const
		{
			uint8_t occupied = 0;
			for (uint8_t slot = 0; slot < 8; slot++) occupied |= (uint8_t)((meta[slot] != 0) << slot);
			return occupied;
		}
		uint8_t LeafMask() const { return OccupiedMask() & ~iMask; }
	};
	static_assert( sizeof( BVHNode ) == 80, "BVH_DOBB::BVHNode must be 80 bytes." );
	struct StackEntry { uint32_t nodeIdx; float entryDistance; }; // for ordered traversal.
	// Build uses Bonsai - spatial splits and presplitting are not supported for now.
	BVH_DOBB( BVHContext ctx = {} ) { layout = LAYOUT_DOBB; context = ctx; }
	BVH_DOBB( const BVH_DOBB& ) = delete; // owns its allocations, so it cannot be copied
	BVH_DOBB( BVH_DOBB&& ) noexcept;
	BVH_DOBB& operator=( BVH_DOBB&& ) noexcept;
	~BVH_DOBB();
	void Build( const Vertex* vertices, const Index primCount );
	void Build( const Slice& vertices );
	void Build( const Vertex* vertices, const Index* indices, const Index primCount );
	void Build( const Slice& vertices, const Index* indices, const Index primCount );
	void Refit();
	bool Save( const char* fileName );
	bool Load( const char* fileName, const Index expectedTris );
	void ConvertFrom( const MBVH8& original ); // leaves may hold at most 3 triangles.
	int32_t Intersect( Ray& ray ) const;
	bool IsOccluded( const Ray& ray ) const;
	TINYBVH_FORCEINLINE void IntersectDOBBTri( Ray& ray, const uint32_t dobbTriIdx ) const;
	TINYBVH_FORCEINLINE bool IsOccludedDOBBTri( const Ray& ray, const uint32_t dobbTriIdx ) const;
	// the rotation tables, built on first use.
	static const DOBB_LUT& GetLUT() { static const DOBB_LUT lut; return lut; }
	static DOBB_LUT::Mat3f GetLUTEntry( const uint32_t idx ) { return GetLUT().GetRawEntry( idx ); }
	// BVH data
	BVHNode* dobbNode = 0;				// compressed nodes. Root is always in node 0.
	bvhvec4* dobbTris = 0;				// triangle data in leaf order (as emitted by CWBVH): e2, e1, v0 (primIdx in v0.w)
	uint32_t usedTriBlocks = 0;			// 16-byte blocks actually used in dobbTris.
	uint32_t allocatedTriBlocks = 0;	// 16-byte blocks allocated for dobbTris.
	MBVH8 bvh8;							// BVH_DOBB is created from MBVH<8> and uses its data.
	bool ownBVH8 = true;				// false when ConvertFrom receives an external bvh8.
	// BVH_DOBB specific build settings
	bool forceInternalAABB = false;		// force nodes without leaf children to be unoriented AABB-s
private:
	BVH_DOBB& operator=( const BVH_DOBB& ) = default;
	void Quadify();
	void CalcLeafKDop( const typename MBVH8::MBVHNode& leafNode, DOBBSidebandData& leafSidebandEntry ) const;
	void CalcInternalKDop( const typename MBVH8::MBVHNode& internalNode, const DOBBSidebandData* sideband, DOBBSidebandData& internalSidebandEntry ) const;
	void ReprojectExtents( const DOBBSidebandData& childSidebandEntry, const uint8_t candidateRotationIdx, const bvhvec3 (&rotatedAxes)[6], bvhvec3& childMinPoint, bvhvec3& childMaxPoint ) const;
	void QuantizeNode( BVHNode& node, const bvhvec3* childMinPoint, const bvhvec3* childMaxPoint, const uint32_t childCount ) const;
	void UpdateTriangleData( const Index* triIndices, const uint32_t triCount );
	static void CalcBasisVectorsFromTri( const bvhvec3* triVerts, bvhvec3& a0, bvhvec3& a1, bvhvec3& a2 );
};

// BVH_Motion: the basic BVH layout with motion blur.
TEMPLATED class BVH_Motion : public BVHBase<Float, Index>
{
public:
	using Base = BVHBase<Float, Index>;
	using typename Base::Vec3;
	using typename Base::Vertex;
	using typename Base::Slice;
	using typename Base::Ray;
	using typename Base::BinBox;
	using Base::settings;
	using Base::c_trav;
	using Base::c_int;
	using Base::context;
	using Base::layout;
	using Base::allocatedNodes;
	using Base::usedNodes;
	using Base::triCount;
	using Base::idxCount;
	using Base::aabbMin;
	using Base::aabbMax;
	using Base::opmap;
	using Base::opmapN;
protected:
	using Base::refittable;
	using Base::hasHoles;
	using Base::orderedNodes;
	using Base::bvhOverIndices;
	using Base::AlignedAlloc;
	using Base::AlignedFree;
	using Base::IntersectTri;
	using Base::TriOccludes;
	using Base::SA;
	using Base::UseThreads;
	using Base::PoolAvailable;
	using Base::ParallelFor;
	using Base::TaskCount;
	using Base::SliceStart;
public:
	struct BVHNode
	{
		// 64-byte node (128 in double precision): the bounds at t = 0 and at t = 1. With node 1
		// unused, as in BVH, the two children of a node occupy two adjacent cache lines.
		Vec3 aabbMin0; Index leftFirst;	// bounds at t = 0
		Vec3 aabbMax0; Index triCount;
		Vec3 aabbMin1; Float tStart;	// bounds at t = 1. tStart and tEnd: the time range of the
		Vec3 aabbMax1; Float tEnd;		// node, reserved for temporal splits; [0, 1] for now.
		bool isLeaf() const { return triCount > 0; }
	};
	BVH_Motion( BVHContext ctx = {} ) { layout = LAYOUT_BVH_MOTION; context = ctx; }
	BVH_Motion( const BVH_Motion& ) = delete; // owns its allocations, so it cannot be copied
	BVH_Motion( BVH_Motion&& ) noexcept;
	BVH_Motion& operator=( BVH_Motion&& ) noexcept;
	~BVH_Motion();
	// Build over triangles at t = 0 (vertices0) and t = 1 (vertices1): three vertices per triangle,
	// or indexed, in which case both keys share the indices. The vertex data is not copied.
	void Build( const Vertex* vertices0, const Vertex* vertices1, const Index primCount );
	void Build( const Slice& vertices0, const Slice& vertices1 );
	void Build( const Vertex* vertices0, const Vertex* vertices1, const Index* indices, const Index primCount );
	void Build( const Slice& vertices0, const Slice& vertices1, const Index* indices, const Index primCount );
	// Refit to new vertex positions in the same buffers: both boxes of every node are recomputed.
	void Refit();
	int32_t Intersect( Ray& ray ) const;
	bool IsOccluded( const Ray& ray ) const;
	// SAH cost for rays whose times are spread uniformly over the shutter interval.
	Float SAHCost( const Index nodeIdx = 0 ) const;
	// BVH data
	BVHNode* bvhNode = 0;			// motion nodes; root in node 0, node 1 unused.
	Index* primIdx = 0;				// primitive indices, contiguous per leaf.
	Slice verts0 = {}, verts1 = {};	// the vertices at t = 0 and at t = 1.
	Index* vertIdx = 0;				// vertex indices, shared by both keys; 0 if not indexed.
private:
	// Construction: the boxes at t = 0 and t = 1 as BinBoxes, so merging is a max on every lane. Trivially
	// constructible, so a set of bins costs nothing to declare.
	struct MotionBox
	{
		BinBox b0, b1;
		static MotionBox Empty()
		{
			MotionBox b;
			b.b0.negMin = b.b0.bmax = b.b1.negMin = b.b1.bmax = Vec3( -bvh_far<Float> );
			b.b0.pad0 = b.b0.pad1 = b.b1.pad0 = b.b1.pad1 = 0;
			return b;
		}
		void Grow( const MotionBox& o ) { Merge( *this, o ); }
		// a primitive's bmin0 + bmax0 + bmin1 + bmax1, kept in the padding so that binning and partitioning see
		// the same value, also under -ffast-math; meaningless in merged boxes.
		Vec3 Centroid4() const { return Vec3( b0.pad0, b0.pad1, b1.pad0 ); }
	};
	static void Merge( MotionBox& b, const MotionBox& o );
	static void SetBox( BVHNode& n, const MotionBox& b ) { n.aabbMin0 = -b.b0.negMin, n.aabbMax0 = b.b0.bmax, n.aabbMin1 = -b.b1.negMin, n.aabbMax1 = b.b1.bmax; }
	PER_OCTANT int32_t IntersectOctant( Ray& ray ) const;
	PER_OCTANT bool IsOccludedOctant( const Ray& ray ) const;
	static void BinPrims( const MotionBox* prims, const Index count, const Vec3& binMin, const Vec3& scale, MotionBox* bin, Index* binCount );
	static Index PartitionPrims( MotionBox* prims, Index* idx, const Index count, const uint32_t axis, const Float binMin, const Float scale,
		const int32_t pos, MotionBox& left, MotionBox& right );
	static Float MotionSA( const Vec3& bmin0, const Vec3& bmax0, const Vec3& bmin1, const Vec3& bmax1 );
	static Float MotionSA( const MotionBox& b );
	void FinishBounds();
	static Float MotionSA( const BVHNode& n ) { return MotionSA( n.aabbMin0, n.aabbMax0, n.aabbMin1, n.aabbMax1 ); }
	TINYBVH_FORCEINLINE void TriIndices( const Index prim, Index& i0, Index& i1, Index& i2 ) const;
	TINYBVH_FORCEINLINE void TriVerts( const Index prim, const Float t0, const Float t1, Vec3& v0, Vec3& v1, Vec3& v2 ) const;
	// construction of a subtree, on the calling thread or as a task in the pool.
	struct SubtreeArgs { BVH_Motion* bvh; Index node; uint32_t depth; };
	void BuildSubtree( Index nodeIdx, uint32_t depth );
	static void BuildSubtreeTask( void* payload ) { const SubtreeArgs* a = (const SubtreeArgs*)payload; a->bvh->BuildSubtree( a->node, a->depth ); }
	Index AllocNodePair();
	MotionBox* buildPrims = 0;		// the primitives during Build, partitioned along with primIdx; kept for the next Build.
	Index buildNodePtr = 0;			// during Build: the first unused node.
	bool threadedBuild = false;
#ifdef ENABLE_THREADED_BUILDS
	std::atomic<Index>* atomicNodePtr = 0; // during a threaded Build: the first unused node.
#endif
	Index allocatedPrims = 0;		// capacity of primIdx.
	Index allocatedBuildPrims = 0;	// capacity of buildPrims.
	BVH_Motion& operator=( const BVH_Motion& ) = default;
};

// BLASInstance: A TLAS is built over BLAS instances, where a single BLAS can be
// used with multiple transforms, and multiple BLASses can be combined in a complex
// scene. The TLAS is built over the world-space AABBs of the BLAS root nodes.
TEMPLATED class ALIGNED( 64 ) BLASInstance
{
public:
	using Vec3 = typename bvh_traits<Float>::vec3;
	using Mat4 = typename bvh_traits<Float>::mat4;
	BLASInstance() = default;
	BLASInstance( Index idx ) : blasIdx( idx ) {}
	struct SRT
	{
		// SRT: A motion key, as in VkSRTDataNV and OptixSRTData. 
		// Transform T x R x S: S = [sx a b pvx; 0 sy c pvy; 0 0 sz pvz],
		// R is rotation by quaternion (qx, qy, qz, qw), T is translation (tx, ty, tz).
		Float sx = 1, a = 0, b = 0, pvx = 0, sy = 1, c = 0, pvy = 0, sz = 1, pvz = 0, qx = 0, qy = 0, qz = 0, qw = 1, tx = 0, ty = 0, tz = 0;
		Mat4 Matrix() const;
		Mat4 InverseMatrix() const;
	};
	Mat4 transform; // defaults to identity
	Mat4 invTransform; // defaults to identity
	Vec3 aabbMin = Vec3( bvh_far<Float> );
	Index blasIdx = 0;
	Vec3 aabbMax = Vec3( -bvh_far<Float> );
	uint32_t mask = (uint32_t)RAY_MASK_INTERSECT_ALL; // set to intersect with all rays by default
	const Mat4* transform1 = 0; // The transform at t=1, or 0 for an instance that does not move.
	// SRT motion: the keys at t = 0 and t = 1 (caller-owned), or 0. Scale, shear, pivot and translation are interpolated
	// linearly, the rotation with slerp, in the direction the sign of the second quaternion picks. Overrides transform1;
	// Update sets transform to the first key.
	const SRT* srt = 0;
	bool Moves() const { return transform1 || srt; }
	void Update( BVHBase<Float, Index>*blas );
	void InvertTransform();
	Mat4 TransformAt( const float time ) const;
	Mat4 InvTransformAt( const float time ) const;
private:
	static void Invert( const Mat4& T, Mat4& iT );
	static SRT SRTAt( const SRT* keys, const Float t );
};

} // namespace impl

// Single precision, 32-bit indices: the default layouts.
using Intersection = impl::Intersection<float, uint32_t>;
using Ray = impl::Ray<float, uint32_t>;
using BVHBase = impl::BVHBase<float, uint32_t>;
using BVH = impl::BVH<float, uint32_t>;
using BVH_Verbose = impl::BVH_Verbose<float, uint32_t>;
using BVH_GPU = impl::BVH_GPU<float, uint32_t>;
template <int M> using MBVH = impl::MBVH<M, float, uint32_t>;
using BVH4_GPU = impl::BVH4_GPU<float, uint32_t>;
using BVH4_AMD_HW = impl::BVH4_AMD_HW<float, uint32_t>;
using CWBVH8_AMD_HW = impl::CWBVH8_AMD_HW<float, uint32_t>;
using BVH6_INTEL_HW = impl::BVH6_INTEL_HW<float, uint32_t>;
using BVH12_NVIDIA_HW = impl::BVH12_NVIDIA_HW<float, uint32_t>;
using BVH4_CPU = impl::BVH4_CPU<float, uint32_t>;
using BVH8_CWBVH = impl::BVH8_CWBVH<float, uint32_t>;
using BVH8_CPU = impl::BVH8_CPU<float, uint32_t>;
using BVH_DOBB = impl::BVH_DOBB<float, uint32_t>;
using BVH_Motion = impl::BVH_Motion<float, uint32_t>;
using DOBB_LUT = impl::DOBB_LUT;
using BVHTriLeaf = impl::BVHTriLeaf<float, uint32_t>;
using BLASInstance = impl::BLASInstance<float, uint32_t>;
#ifdef DOUBLE_PRECISION_SUPPORT
// Double precision, 64-bit indices.
using IntersectionEx = impl::Intersection<double, uint64_t>;
using RayEx = impl::Ray<double, uint64_t>;
using BVHBaseEx = impl::BVHBase<double, uint64_t>;
using BVH_Double = impl::BVH<double, uint64_t>;
using BVH4_Double = impl::BVH4_CPU<double, uint64_t>;
using BVH_Motion_Double = impl::BVH_Motion<double, uint64_t>;
using BLASInstanceEx = impl::BLASInstance<double, uint64_t>;
#endif

#ifdef ENABLE_VOXEL_SUPPORT

class VoxelSet : public BVHBase // just so it can be attached conveniently in a TLAS
{
public:
	struct DDAState
	{
		uint32_t X, Y, Z;		// 12 bytes
		float dummy1 = 0;		// 4 bytes
		bvhvec3 tmax;			// 12 bytes
		float dummy2 = 0;		// 4 bytes; 32 bytes in total
	};
	VoxelSet();
	~VoxelSet();
	VoxelSet( const VoxelSet& ) = delete; // owns raw allocations; copying would alias them
	VoxelSet& operator=( const VoxelSet& ) = delete;
	void Set( const uint32_t x, const uint32_t y, const uint32_t z, const uint32_t v );
	void UpdateTopGrid();
	bvhvec3 GetNormal( const Ray& ray ) const;
	int32_t Intersect( Ray& ray ) const;
	bool IsOccluded( const Ray& ray ) const;
	// A VoxelSet can only be a BLAS in a single precision TLAS.
	TEMPLATED int32_t Intersect( impl::Ray<Float, Index>& ) const;
	TEMPLATED bool IsOccluded( const impl::Ray<Float, Index>& ) const;
private:
	bool Setup3DDDA( const Ray& ray, const bvhvec3& Dsign, DDAState& state, const bvhint3& step, bvhvec3& tdelta, float& t ) const;
	// lowest level: 1 32-bit value per voxel
public:
	static constexpr int objectDim = 256; // 64, 128 or 256.
private:
	static constexpr int objectSize = objectDim * objectDim * objectDim;
	// grid level: collection of bricks
	static constexpr int brickDim = 8;
	static constexpr int brickSize = brickDim * brickDim * brickDim;
	static constexpr int gridDim = objectDim / brickDim;
	static constexpr int gridSize = gridDim * gridDim * gridDim;
	// topgrid level: 1 bit for each group of bricks
	static constexpr int groupDim = 4;
	static constexpr int groupSize = groupDim * groupDim * groupDim;
	static constexpr int topGridDim = gridDim / groupDim;
	static constexpr int topGridSize = topGridDim * topGridDim * topGridDim;
	static constexpr int topGridWords = (topGridSize + 31) / 32;	// topGrid is read/written as uint32_t
	static constexpr int topGridBytes = topGridWords * 4;
	static float NudgeScale( const bvhvec3& O )
	{
		// float resolution near the evaluated point scales with the larger of |O| and t;
		// for a ray that reaches the unit-sized object, |O| is a good proxy for both.
		static constexpr float voxelEps = 4.0f * objectDim * 1.1920929e-7f;
		const float m = tinybvh_max( fabsf( O.x ), tinybvh_max( fabsf( O.y ), fabsf( O.z ) ) );
		return voxelEps * tinybvh_max( 1.0f, m );
	}
	// masks
	static constexpr uint32_t topResMask = gridDim - groupDim;
	static constexpr uint32_t superMask = topResMask + topResMask * gridDim + topResMask * gridDim * gridDim;
	// non-static data
	uint32_t* grid = 0;
	uint32_t* brick = 0;
	uint32_t brickCount = (objectDim * objectDim) / 16; // will grow as needed; scales roughly quadratically with objectDim
	uint32_t freeBrickPtr = 1; // skip 1, as 0 denotes an empty brick in the topgrid.
	uint32_t* topGrid = 0;
};

#endif

} // namespace tinybvh

#ifdef _MSC_VER
#pragma warning ( pop ) // re-enable 4201, 4324 and 4324.
#endif

#endif // TINY_BVH_BASE_H_

// ============================================================================
//
//        I M P L E M E N T A T I O N
//
// ============================================================================

#ifdef TINYBVH_IMPLEMENTATION
#ifndef TINY_BVH_BASE_H_IMPL
#define TINY_BVH_BASE_H_IMPL

#include <assert.h>			// for assert
#ifdef _MSC_VER
#include <intrin.h>			// for __lzcnt
#endif
#include <fstream>			// fstream
#include <algorithm>		// for std::sort
#if defined ENABLE_THREADED_BUILDS && !defined TINYBVH_NO_BUILTIN_POOL
#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>
#include <vector>
#endif

#ifdef TINYBVH_USE_MESSAGEBOX
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include "windows.h"
#endif

#ifdef _MSC_VER
#pragma warning ( push )
#pragma warning ( disable: 4324 /* structure padding */ )
#pragma warning ( disable: 4701 /* using possibly uninitialized variable */ )
#endif

namespace tinybvh {

static FatalErrorHandler fatalErrorHandler = nullptr;
void tinybvh_set_fatal_error_handler( FatalErrorHandler handler ) { fatalErrorHandler = handler; }
void tinybvh_fatal_error( const char* file, const int line, const char* message )
{
	char t[512];
	snprintf( t, 512, "Fatal error in %s, line %i:\n%s\n", file, line, message );
	// A handler is free to throw or to terminate; if it returns, we still exit.
	if (fatalErrorHandler) fatalErrorHandler( t );
#ifdef TINYBVH_USE_MESSAGEBOX
	else MessageBoxA( NULL, t, "Fatal error", MB_OK );
#else
	else fputs( t, stderr );
#endif
	exit( 1 );
}

// ScopedFlag: sets a flag for the lifetime of the object and restores it afterwards.
struct ScopedFlag
{
	ScopedFlag( bool& f, const bool value ) : flag( f ), saved( f ) { flag = value; }
	~ScopedFlag() { flag = saved; }
	ScopedFlag( const ScopedFlag& ) = delete;
	ScopedFlag& operator=( const ScopedFlag& ) = delete;
	bool& flag;
	const bool saved;
};

// Bit helpers; x != 0. tinybvh_bfind: highest set bit, tinybvh_ctz: lowest set bit, tinybvh_popc: set bits.
TINYBVH_FORCEINLINE uint32_t tinybvh_bfind( uint32_t x ) // https://github.com/mackron/refcode/blob/master/lzcnt.c
{
#if defined _MSC_VER && !defined __clang__
	return 31 ^ __lzcnt( x );
#elif defined __EMSCRIPTEN__
	return 31 ^ __builtin_clz( x );
#elif defined __GNUC__ || defined __clang__
#if defined __APPLE__ || __has_builtin(__builtin_clz)
	return 31 ^ __builtin_clz( x );
#else
	uint32_t r;
	__asm__ __volatile__( "lzcnt{l %1, %0| %0, %1}" : "=r"(r) : "r"(x) : "cc" );
	return 31 ^ r;
#endif
#endif
}
TINYBVH_FORCEINLINE uint32_t tinybvh_ctz( uint32_t x )
{
#if defined _MSC_VER && !defined __clang__
	unsigned long i;
	_BitScanForward( &i, x );
	return (uint32_t)i;
#else
	return (uint32_t)__builtin_ctz( x );
#endif
}
TINYBVH_FORCEINLINE uint32_t tinybvh_popc( uint32_t x )
{
#if defined _MSC_VER && !defined __clang__ && (defined _M_X64 || defined _M_IX86)
	return __popcnt( x );
#elif defined __GNUC__ || defined __clang__
	return __builtin_popcount( x );
#else
	x = x - ((x >> 1) & 0x55555555), x = (x & 0x33333333) + ((x >> 2) & 0x33333333);
	return (((x + (x >> 4)) & 0x0F0F0F0F) * 0x01010101) >> 24;
#endif
}

// array element counting; https://stackoverflow.com/questions/12784136
#define BVH_NUM_ELEMS(a) (sizeof(a)/sizeof 0[a])

// random numbers
uint32_t tinybvh_rnduint( uint32_t& s ) { s ^= s << 13, s ^= s >> 17, s ^= s << 5; return s; }
float tinybvh_rndfloat( uint32_t& s ) { return tinybvh_rnduint( s ) * 2.3283064365387e-10f; }

// random unit vector
bvhvec3 tinybvh_rndvec3( uint32_t& s )
{
	bvhvec3 R;
loop: R = bvhvec3( tinybvh_rndfloat( s ) - 0.5f, tinybvh_rndfloat( s ) - 0.5f, tinybvh_rndfloat( s ) - 0.5f );
	if (tinybvh_dot( R, R ) > 0.25f) goto loop;
	return tinybvh_normalize( R );
}

// code compaction: Moeller-Trumbore ray/tri test.
// Works for any precision: v0, e1 and e2 determine the vector type.
#define MOLLER_TRUMBORE_TEST( tmax, exit ) \
	const auto h = tinybvh_cross( ray.D, e2 );		\
	const auto a = tinybvh_dot( e1, h );			\
	if (a == 0) exit;								\
	const auto f = 1 / a;							\
	const auto s = ray.O - v0;						\
	const auto u = f * tinybvh_dot( s, h );			\
	const auto q = tinybvh_cross( s, e1 );			\
	const auto v = f * tinybvh_dot( ray.D, q );		\
	if (!(u >= 0 && v >= 0 && u + v <= 1)) exit;	\
	const auto t = f * tinybvh_dot( e2, q );		\
	if (!(t >= 0 && t < tmax)) exit;

// code compaction: fetching triangle vertices, with or without indices.
#ifdef ENABLE_INDEXED_GEOMETRY
#define GET_PRIM_INDICES_I0_I1_I2( bvh, idx ) if (bvh.vertIdx != 0) \
	i0 = bvh.vertIdx[idx * 3], i1 = bvh.vertIdx[idx * 3 + 1], i2 = bvh.vertIdx[idx * 3 + 2]; \
	else i0 = idx * 3, i1 = idx * 3 + 1, i2 = idx * 3 + 2;
#else
#define GET_PRIM_INDICES_I0_I1_I2( bvh, idx ) i0 = idx * 3, i1 = idx * 3 + 1, i2 = idx * 3 + 2;
#endif

// ray validation: throw an error if the input ray contains nans.
#define VALIDATE_RAY(r) { const auto test = (r).D.x + (r).D.y + (r).D.z + (r).hit.t + (r).O.x \
	+ (r).O.y + (r).O.z + (r).time; BVH_FATAL_ERROR_IF( tinybvh_isnan( test ), "Input ray contains NaNs." ); }

#ifndef TINYBVH_USE_CUSTOM_VECTOR_TYPES

bvhmat4 operator*( const float s, const bvhmat4& a )
{
	bvhmat4 r;
	for (uint32_t i = 0; i < 16; i++) r[i] = a[i] * s;
	return r;
}
bvhmat4 operator*( const bvhmat4& a, const bvhmat4& b )
{
	bvhmat4 r;
	for (uint32_t i = 0; i < 16; i += 4) for (uint32_t j = 0; j < 4; ++j)
		r[i + j] = (a[i + 0] * b[j + 0]) + (a[i + 1] * b[j + 4]) +
		(a[i + 2] * b[j + 8]) + (a[i + 3] * b[j + 12]);
	return r;
}
bvhvec4::bvhvec4( const bvhvec3& a ) { x = a.x; y = a.y; z = a.z; w = 0; }
bvhvec4::bvhvec4( const bvhvec3& a, float b ) { x = a.x; y = a.y; z = a.z; w = b; }

#endif

bvhvec4slice::bvhvec4slice( const bvhvec4* data, uint32_t count, uint32_t stride ) :
	data{ reinterpret_cast<const int8_t*>(data) },
	count{ count }, stride{ stride } {
}

const bvhvec4& bvhvec4slice::operator[]( size_t i ) const
{
#ifdef PARANOID
	BVH_FATAL_ERROR_IF( i >= count, "bvhvec4slice::[..], Reading outside slice." );
#endif
	return *reinterpret_cast<const bvhvec4*>(data + stride * i);
}

#ifdef DOUBLE_PRECISION_SUPPORT

bvhdbl3slice::bvhdbl3slice( const bvhdbl3* data, uint64_t count, uint64_t stride ) :
	data{ reinterpret_cast<const int8_t*>(data) },
	count{ count }, stride{ stride } {
}

const bvhdbl3& bvhdbl3slice::operator[]( size_t i ) const
{
#ifdef PARANOID
	BVH_FATAL_ERROR_IF( i >= count, "bvhdbl3slice::[..], Reading outside slice." );
#endif
	return *reinterpret_cast<const bvhdbl3*>(data + stride * i);
}

#endif // DOUBLE_PRECISION_SUPPORT

namespace impl {

// BVHBase implementation
// ----------------------------------------------------------------------------

TEMPLATED void* BVHBase<Float, Index>::AlignedAlloc( size_t size ) const
{
	if (size == 0) return nullptr;
	BVH_FATAL_ERROR_IF( !context.malloc, "BVHBase::AlignedAlloc( .. ), context has no malloc." );
	void* ptr = context.malloc( size, context.userdata );
	BVH_FATAL_ERROR_IF( !ptr, "BVHBase::AlignedAlloc( .. ), out of memory." );
	return ptr;
}

TEMPLATED void BVHBase<Float, Index>::AlignedFree( void* ptr ) const
{
	if (context.free && ptr)
		context.free( ptr, context.userdata );
}

TEMPLATED void BVHBase<Float, Index>::CopyBasePropertiesFrom( const BVHBase& original )
{
	this->refittable = original.refittable;
	this->hasHoles = original.hasHoles;
	this->orderedNodes = original.orderedNodes;
	this->bvhOverAabbs = original.bvhOverAabbs;
	this->bvhOverIndices = original.bvhOverIndices;
	this->leafsSplit = 0;		// leaf sizes are a property of this layout, not of the source
	// settings and context stay with this instance: a conversion runs with the configuration of the
	// layout it is called on, and the buffers it allocates are released with that layout's allocator.
	this->triCount = original.triCount;
	this->idxCount = original.idxCount;
	this->aabbMin = original.aabbMin, this->aabbMax = original.aabbMax;
	// opacity maps: a target without maps takes the source's. A target with maps keeps them, as in
	// the internal conversions of Build and Refit, whose source has none; different maps conflict.
	if (!this->opmap) this->opmap = original.opmap, this->opmapN = original.opmapN;
	else BVH_FATAL_ERROR_IF( original.opmap && (original.opmap != this->opmap || original.opmapN != this->opmapN),
		"CopyBasePropertiesFrom( .. ), source and target have different opacity micromaps." );
}

// BVH implementation
// ----------------------------------------------------------------------------

TEMPLATED BVH<Float, Index>::BVH( BVH&& other ) noexcept
{
	// shallow copy of parameters, options, and pointers
	*this = other;
	// exactly one of the two may free the buffers from here on
	other.ReleaseOwnership();
}

// move assignment: release what we hold, then take over 'other'.
TEMPLATED BVH<Float, Index>& BVH<Float, Index>::operator=( BVH&& other ) noexcept
{
	if (this != &other) this->~BVH(), new (this) BVH( tinybvh_move( other ) );
	return *this;
}

TEMPLATED void BVH<Float, Index>::ReleaseOwnership()
{
	bvhNode = 0, primIdx = 0, fragment = 0;
	verts = Slice( nullptr, 0, 0 ), vertIdx = 0, ownsGeometry = false; // the new owner holds these now
	allocatedNodes = usedNodes = triCount = idxCount = 0;
}

// FreeGeometry: release vertex data that came out of a file. Caller-supplied geometry is
// never ours and is left alone.
TEMPLATED void BVH<Float, Index>::FreeGeometry()
{
	if (!ownsGeometry) return;
	AlignedFree( (void*)verts.data ), AlignedFree( vertIdx );
	verts = Slice( nullptr, 0, 0 ), vertIdx = 0, ownsGeometry = false;
}

TEMPLATED void BVH<Float, Index>::DropReference( BVHContext ctx )
{
	// Deliberately no destructor call: the buffers are not ours to release.
	new (this) BVH( ctx ); // 'placement new': Call constructor on existing data (here: this).
}

TEMPLATED BVH<Float, Index>::~BVH()
{
	FreeGeometry();
	AlignedFree( bvhNode );
	bvhNode = 0;
	AlignedFree( primIdx );
	primIdx = 0;
	AlignedFree( fragment );
	fragment = 0;
}

TEMPLATED bool BVH<Float, Index>::Save( const char* fileName, const bool includeGeometry )
{
	// saving is easy, it's the loading that will be complex.
	std::fstream s{ fileName, s.binary | s.out };
	if (!s) return false;
	const uint32_t header = this->CacheHeader();
	s.write( (char*)&header, sizeof( uint32_t ) );
	s.write( (char*)&triCount, sizeof( Index ) );
	s.write( (char*)this, sizeof( BVH ) );
	s.write( (char*)bvhNode, usedNodes * sizeof( BVHNode ) );
	s.write( (char*)primIdx, idxCount * sizeof( Index ) );
	// Geometry.
	const uint32_t vertCount = (uint32_t)((includeGeometry && verts) ? verts.count : 0);
	const uint32_t idxEntries = (uint32_t)((vertCount && vertIdx) ? (uint32_t)(triCount * 3) : 0);
	s.write( (char*)&vertCount, sizeof( uint32_t ) );
	s.write( (char*)&idxEntries, sizeof( uint32_t ) );
	for (uint32_t i = 0; i < vertCount; i++)
	{
		const Vertex v = verts[i];
		s.write( (char*)&v, sizeof( Vertex ) );
	}
	if (idxEntries) s.write( (char*)vertIdx, idxEntries * sizeof( Index ) );
	// write errors may only surface when the stream is flushed
	s.close();
	return !s.fail();
}

TEMPLATED bool BVH<Float, Index>::Load( const char* f, const Vertex* v, const Index p ) { return Load( f, Slice( v, p * 3, sizeof( Vertex ) ) ); }
TEMPLATED bool BVH<Float, Index>::Load( const char* f, const Vertex* v, const Index* i, const Index p ) { return Load( f, Slice( v, p * 3, sizeof( Vertex ) ), i, p ); }
TEMPLATED bool BVH<Float, Index>::Load( const char* fileName, const Slice& vertices, const Index* indices, const Index primCount )
{
	// open file and check contents
	std::fstream s{ fileName, s.binary | s.in };
	if (!s) return false;
	BVHContext ctxBackup = context;
	uint32_t* opmapBackup = opmap, opmapNBackup = opmapN;
	bool expectIndexed = (indices != nullptr);
	const bool useFileGeometry = !vertices && !indices; // no geometry handed in: take the file's
	uint32_t header;
	Index fileTriCount;
	s.read( (char*)&header, sizeof( uint32_t ) );
	if (header != this->CacheHeader()) return false;
	s.read( (char*)&fileTriCount, sizeof( Index ) );
	if (!useFileGeometry)
	{
		if (expectIndexed && fileTriCount != primCount) return false;
		if (!expectIndexed && fileTriCount != vertices.count / 3) return false;
	}
	FreeGeometry();
	AlignedFree( bvhNode );
	AlignedFree( primIdx );
	AlignedFree( fragment );
	s.read( (char*)this, sizeof( BVH ) );
	const bool fileIsIndexed = (vertIdx != nullptr);
	const bool fileIsTLAS = (blasList != nullptr || instList != nullptr);
	bvhNode = 0, primIdx = 0, fragment = 0, ownsGeometry = false;
	verts = Slice( nullptr, 0, 0 ), vertIdx = 0;
	instList = 0, blasList = 0, blasCount = 0, hasMotion = false;
	customIntersect = 0, customIsOccluded = 0, customUserdata = 0;
#ifdef ENABLE_THREADED_BUILDS
	atomicNewNodePtr = 0, atomicNextFrag = 0;
#endif
	scratchPad = 0, flag = 0, tmpBnds = 0, SARs = 0;
	for (int32_t a = 0; a < 3; a++) sortedIdx[a] = 0, sortedBnds[a] = 0;
	context = ctxBackup; // can't load context; function pointers will differ.
	opmap = opmapBackup, opmapN = opmapNBackup; // opacity maps are caller-owned; keep what was set.
	if (useFileGeometry) expectIndexed = fileIsIndexed;
	if (expectIndexed != fileIsIndexed || fileIsTLAS)
	{
		// not the geometry we expected, or a TLAS, which we can't load/save;
		// leave *this as a valid but empty BVH rather than a half-loaded one.
		allocatedNodes = usedNodes = triCount = idxCount = 0;
		return false;
	}
	bvhNode = (BVHNode*)AlignedAlloc( allocatedNodes * sizeof( BVHNode ) );
	primIdx = (Index*)AlignedAlloc( idxCount * sizeof( Index ) );
	fragment = 0; // no need for this in a BVH that can't be rebuilt.
	s.read( (char*)bvhNode, usedNodes * sizeof( BVHNode ) );
	s.read( (char*)primIdx, idxCount * sizeof( Index ) );
	uint32_t vertCount = 0, idxEntries = 0;
	s.read( (char*)&vertCount, sizeof( uint32_t ) );
	s.read( (char*)&idxEntries, sizeof( uint32_t ) );
	if (!useFileGeometry)
	{
		// the caller's geometry wins; step over what the file carries.
		verts = vertices, vertIdx = (Index*)indices;
		s.seekg( (std::streamoff)vertCount * sizeof( Vertex ) + (std::streamoff)idxEntries * sizeof( Index ), std::ios::cur );
	}
	else
	{
		if (vertCount == 0) { allocatedNodes = usedNodes = triCount = idxCount = 0; return false; }
		Vertex* v = (Vertex*)AlignedAlloc( vertCount * sizeof( Vertex ) );
		s.read( (char*)v, vertCount * sizeof( Vertex ) );
		verts = Slice( v, vertCount, sizeof( Vertex ) );
		if (idxEntries)
		{
			vertIdx = (Index*)AlignedAlloc( idxEntries * sizeof( Index ) );
			s.read( (char*)vertIdx, idxEntries * sizeof( Index ) );
		}
		ownsGeometry = true;
	}
	// all ok.
	leafsSplit = 0; // nothing is known about the leaf sizes of a tree that came off disk.
	return true;
}

// BVH builder for triangle geometry.
TEMPLATED void BVH<Float, Index>::Build( const Slice& v ) { Build( v, 0, 0 ); }
TEMPLATED void BVH<Float, Index>::Build( const Vertex* v, const Index* i, const Index p ) { Build( Slice( v, p * 3, sizeof( Vertex ) ), i, p ); }
TEMPLATED void BVH<Float, Index>::Build( const Vertex* v, const Index p ) { Build( Slice( v, p * 3, sizeof( Vertex ) ) ); }
TEMPLATED void BVH<Float, Index>::Build( const Slice& vertices, const Index* indices, Index prims )
{
	// A rebuild from the geometry we loaded is legal, so only release what is being replaced.
	if (ownsGeometry && vertices.data != verts.data) FreeGeometry();
#ifdef SLICEDUMP
	// this code dumps the passed geometry data to a file - for debugging only.
	std::fstream df{ "dump.bin", df.binary | df.out };
	const Index vcount = (Index)vertices.count, stride = (Index)vertices.stride;
	const Index pcount = indices ? prims : (Index)(vertices.count / 3);
	const uint32_t indexed = indices == 0 ? 0 : 1;
	df.write( (char*)&pcount, sizeof( Index ) );
	df.write( (char*)&vcount, sizeof( Index ) );
	df.write( (char*)&stride, sizeof( Index ) );
	df.write( (char*)&indexed, sizeof( uint32_t ) );
	df.write( (char*)vertices.data, vertices.stride * vertices.count );
	if (indexed) df.write( (char*)indices, pcount * 3 * sizeof( Index ) );
#endif
	const bool simd = BVHSIMDBuilders<Float, Index>::available&& settings.useSIMDifavailable;
	// special builders: full-sweep, H-PLOC.
	if (settings.useFullSweep) PrepareBuild( vertices, indices, prims ), BuildFullSweep();
	else if (settings.useHPLOC) PrepareBuild( vertices, indices, prims ), BuildHPLOC();
	// spatial splits: binned SBVH if requested, or without (permission to use) the SIMD builder.
	else if (settings.useSpatialSplits && (!simd || settings.binnedBVH)) PrepareHQBuild( vertices, indices, prims ), BuildHQ();
	// default builders: Bonsai, Bonsai HQ, or the binned SIMD builder.
	else if (simd) BuildSIMD( vertices, indices, prims );
	// fall-back / reference builder.
	else PrepareBuild( vertices, indices, prims ), Build();
	// keepSplitting leaves nothing for SplitLeafs to do; record the size the build guarantees. Only
	// the SBVH builder honours hqLeafPrims, so it is an upper bound for the others - never a lie.
	leafsSplit = settings.keepSplitting ? tinybvh_max( (Index)1, (Index)hqLeafPrims ) : 0;
	if (settings.postOptimize) Optimize( settings.optimizeIterations ); // moves whole subtrees: leaves, and leafsSplit, are unchanged.
}

TEMPLATED void BVH<Float, Index>::BuildAABB( const Vertex* aabbs, const Index aabbCount )
{
	// BVH builder for a list of AABBs.
	BVH_FATAL_ERROR_IF( aabbCount == 0, "BVH::BuildAABB( .. ), aabbCount == 0." );
	SetInput( Slice( nullptr, 0, 0 ), 0 );
	BuildFromBounds( aabbCount, [&]( const Index i, Vec3& bmin, Vec3& bmax ) { bmin = Vec3( aabbs[i * 2] ), bmax = Vec3( aabbs[i * 2 + 1] ); } );
}

TEMPLATED void BVH<Float, Index>::Build( void (*customGetAABB)(const Index, Vec3&, Vec3&, void*), const Index primCount )
{
	// BVH builder for custom geometry; AABBs are obtained via a function pointer in context.
	BVH_FATAL_ERROR_IF( primCount == 0, "BVH::Build( void (*customGetAABB)( .. ), instCount ), instCount == 0." );
	SetInput( Slice( nullptr, 0, 0 ), 0 );
	BuildFromBounds( primCount, [&]( const Index i, Vec3& bmin, Vec3& bmax ) { customGetAABB( i, bmin, bmax, customUserdata ); } );
}

TEMPLATED void BVH<Float, Index>::Build( BLASInstance* instances, const Index instCount, BVHBase<Float, Index>** blasses, const Index bCount )
{
	// TLAS builder. Build a BVH over a list of BLAS instances.
	BVH_FATAL_ERROR_IF( instCount == 0, "BVH::Build( BLASInstance*, instCount ), instCount == 0." );
	SetInput( Slice( nullptr, 0, 0 ), 0 );
	instList = instances, blasList = blasses, blasCount = bCount;
	BuildFromBounds( instCount, [&]( const Index i, Vec3& bmin, Vec3& bmax )
	{
		BLASInstance& inst = instList[i];
		// if a null pointer is passed, we'll assume the BLASInstances have been updated elsewhere.
		BVHBase<Float, Index>* blas = blasList ? blasList[inst.blasIdx] : 0;
		if (blas) inst.Update( blas );
		bmin = inst.aabbMin, bmax = inst.aabbMax;
		// motion: a moving instance, a motion blur BLAS, or a TLAS with either of these below it.
		if (inst.Moves()) hasMotion = true;
		if (blas && (blas->layout == LAYOUT_BVH_MOTION || (blas->layout == LAYOUT_BVH && ((const BVH*)blas)->hasMotion))) hasMotion = true;
	} );
}

// Shared by the builders above: a BVH over n primitives that are given by their bounds only.
TEMPLATED template <typename F> void BVH<Float, Index>::BuildFromBounds( const Index n, const F& bounds )
{
	triCount = idxCount = n;
	ReserveNodes( n * 2 );
	BVHNode& root = bvhNode[0];
	root.leftFirst = 0, root.triCount = n, root.aabbMin = Vec3( bvh_far<Float> ), root.aabbMax = Vec3( -bvh_far<Float> );
	for (Index i = 0; i < n; i++)
	{
		Fragment& f = fragment[i];
		bounds( i, f.bmin, f.bmax );
		f.primIdx = i, f.clipped = 0, primIdx[i] = i;
		root.aabbMin = tinybvh_min( root.aabbMin, f.bmin ), root.aabbMax = tinybvh_max( root.aabbMax, f.bmax );
	}
	newNodePtr = 2;
	Build();
	leafsSplit = settings.keepSplitting ? 1 : 0;
}

// Greedy maximum matching on the 'shares an edge and stays compact' graph, triangles with the fewest
// candidates first (Karp-Sipser). Vertices are welded on bit-exact positions. Reads verts / vertIdx.
TEMPLATED void BVH<Float, Index>::PairTriangles( const Index triangles, const Float maxGrowth, uint32_t* partner )
{
	// the weld table (1.5 slots per corner, a power of two) must stay within 2^31 slots.
	BVH_FATAL_ERROR_IF( (uint64_t)triangles > 0x1C000000ull, "BVH::BuildPairs( .. ), too many triangles." );
	const uint32_t N = (uint32_t)triangles, NONE = 0xffffffffu;
	const uint64_t corners = (uint64_t)N * 3;
	auto vertex = [&]( const uint64_t c ) -> Vertex { return verts[vertIdx ? vertIdx[c] : (Index)c]; };
	auto key = []( const Float f ) { uint64_t b = 0; memcpy( &b, &f, sizeof( Float ) ); return b; };
	// weld: open addressing on the bit patterns; a slot holds the first corner with that position, plus one.
	uint32_t tableSize = 64;
	while (tableSize < corners + (corners >> 1)) tableSize <<= 1;
	uint32_t* table = (uint32_t*)AlignedAlloc( (size_t)tableSize * 4 );
	uint32_t* vid = (uint32_t*)AlignedAlloc( (size_t)corners * 4 ), vertCount = 0;
	memset( table, 0, (size_t)tableSize * 4 );
	for (uint32_t c = 0; c < corners; c++)
	{
		const Vertex p = vertex( c );
		const uint64_t kx = key( p.x ), ky = key( p.y ), kz = key( p.z );
		uint64_t h = (kx * 0x9E3779B97F4A7C15ull) ^ (ky * 0xC2B2AE3D27D4EB4Full) ^ (kz * 0x165667B19E3779F9ull);
		h ^= h >> 33, h *= 0xff51afd7ed558ccdull, h ^= h >> 33, h *= 0xc4ceb9fe1a85ec53ull, h ^= h >> 33; // all 64 bits reach the slot
		for (uint32_t s = (uint32_t)h & (tableSize - 1);; s = (s + 1) & (tableSize - 1))
		{
			if (table[s] == 0) { table[s] = c + 1, vid[c] = vertCount++; break; }
			const Vertex q = vertex( table[s] - 1 );
			if (key( q.x ) == kx && key( q.y ) == ky && key( q.z ) == kz) { vid[c] = vid[table[s] - 1]; break; }
		}
	}
	AlignedFree( table );
	// the triangles around each vertex
	uint32_t* vstart = (uint32_t*)AlignedAlloc( ((size_t)vertCount + 1) * 4 );
	uint32_t* vtris = (uint32_t*)AlignedAlloc( (size_t)corners * 4 );
	memset( vstart, 0, ((size_t)vertCount + 1) * 4 );
	for (uint32_t c = 0; c < corners; c++) vstart[vid[c] + 1]++;
	for (uint32_t v = 0; v < vertCount; v++) vstart[v + 1] += vstart[v];
	for (uint32_t c = 0; c < corners; c++) vtris[vstart[vid[c]]++] = c / 3; // advances vstart[v] to the next list
	for (uint32_t v = vertCount; v > 0; v--) vstart[v] = vstart[v - 1];
	vstart[0] = 0;
	// candidates of t: triangles sharing an edge with it whose union box stays compact.
	auto area = [&]( const uint32_t t, Vec3& bmin, Vec3& bmax ) {
		bmin = Vec3( bvh_far<Float> ), bmax = Vec3( -bvh_far<Float> );
		for (uint32_t k = 0; k < 3; k++)
		{
			const Vertex p = vertex( t * 3 + k );
			bmin = tinybvh_min( bmin, Vec3( p.x, p.y, p.z ) ), bmax = tinybvh_max( bmax, Vec3( p.x, p.y, p.z ) );
		}
		return SA( bmin, bmax );
	};
	auto candidates = [&]( const uint32_t t, uint32_t* out ) {
		uint32_t n = 0;
		Vec3 tmin, tmax;
		const Float st = area( t, tmin, tmax );
		for (uint32_t e = 0; e < 3; e++)
		{
			const uint32_t a = vid[t * 3 + e], b = vid[t * 3 + (e + 1) % 3];
			if (a == b) continue;
			const bool aShorter = vstart[a + 1] - vstart[a] <= vstart[b + 1] - vstart[b];
			const uint32_t from = aShorter ? a : b, other = aShorter ? b : a;
			// at most 64 entries, from a start that depends on t: on an edge shared by very many triangles,
			// the lists then differ, and the scan stays bounded.
			const uint32_t listStart = vstart[from], listSize = vstart[from + 1] - listStart, scan = tinybvh_min( listSize, 64u );
			for (uint32_t i = 0; i < scan && n < 16; i++)
			{
				const uint32_t u = vtris[listStart + (t + i) % listSize];
				if (u == t || (vid[u * 3] != other && vid[u * 3 + 1] != other && vid[u * 3 + 2] != other)) continue;
				bool seen = false;
				for (uint32_t j = 0; j < n && !seen; j++) seen = out[j] == u;
				if (seen) continue;
				Vec3 umin, umax;
				const Float su = area( u, umin, umax ), sum = st + su;
				if (sum > 0 && 2 * SA( tinybvh_min( tmin, umin ), tinybvh_max( tmax, umax ) ) > maxGrowth * sum) continue;
				out[n++] = u;
			}
		}
		return n;
	};
	// candidate lists: counted, then written, in slices over the pool.
	const uint32_t tasks = TaskCount( PoolAvailable(), N, 16384, 256 );
	uint32_t* astart = (uint32_t*)AlignedAlloc( ((size_t)N + 1) * 4 );
	ParallelFor( tasks > 1, tasks, [&]( const uint32_t s ) {
		uint32_t cand[16];
		for (uint32_t t = (uint32_t)SliceStart( N, s, tasks ); t < (uint32_t)SliceStart( N, s + 1, tasks ); t++) astart[t + 1] = candidates( t, cand );
	} );
	astart[0] = 0;
	for (uint32_t t = 0; t < N; t++) astart[t + 1] += astart[t];
	uint32_t* adj = (uint32_t*)AlignedAlloc( (size_t)tinybvh_max( astart[N], 1u ) * 4 );
	ParallelFor( tasks > 1, tasks, [&]( const uint32_t s ) {
		for (uint32_t t = (uint32_t)SliceStart( N, s, tasks ); t < (uint32_t)SliceStart( N, s + 1, tasks ); t++) candidates( t, adj + astart[t] );
	} );
	AlignedFree( vid ), AlignedFree( vstart ), AlignedFree( vtris );
	// matching: degree-1 triangles take their only candidate; otherwise the lowest degree goes first and
	// takes the candidate with the fewest options left.
	uint32_t* deg = (uint32_t*)AlignedAlloc( (size_t)N * 4 ), * order = (uint32_t*)AlignedAlloc( (size_t)N * 4 );
	uint32_t* queue = (uint32_t*)AlignedAlloc( (size_t)N * 4 ), queued = 0, bucket[18] = {};
	for (uint32_t t = 0; t < N; t++) partner[t] = NONE, deg[t] = astart[t + 1] - astart[t], bucket[deg[t] + 1]++;
	for (uint32_t d = 0; d < 17; d++) bucket[d + 1] += bucket[d];
	for (uint32_t t = 0; t < N; t++) order[bucket[deg[t]]++] = t;
	for (uint32_t t = 0; t < N; t++) if (deg[t] == 1) queue[queued++] = t;
	auto take = [&]( const uint32_t v ) {
		for (uint32_t i = astart[v]; i < astart[v + 1]; i++)
			if (partner[adj[i]] == NONE && deg[adj[i]] > 0 && --deg[adj[i]] == 1) queue[queued++] = adj[i]; // > 0: lists need not be symmetric
	};
	auto match = [&]( const uint32_t v ) {
		uint32_t best = NONE, bestDeg = 0xffffffffu;
		for (uint32_t i = astart[v]; i < astart[v + 1]; i++)
			if (partner[adj[i]] == NONE && deg[adj[i]] < bestDeg) best = adj[i], bestDeg = deg[adj[i]];
		if (best == NONE) return;
		partner[v] = best, partner[best] = v;
		take( v ), take( best );
	};
	for (uint32_t k = 0; k <= N; k++)
	{
		while (queued > 0)
		{
			const uint32_t v = queue[--queued];
			if (partner[v] == NONE) match( v );
		}
		if (k < N && partner[order[k]] == NONE) match( order[k] );
	}
	AlignedFree( astart ), AlignedFree( adj ), AlignedFree( deg ), AlignedFree( order ), AlignedFree( queue );
}

TEMPLATED void BVH<Float, Index>::BuildPairs( const Slice& vertices, const Index* indices, const Index prims, const Float maxGrowth )
{
	if (ownsGeometry && vertices.data != verts.data) FreeGeometry();
	const Index N = prims > 0 ? prims : vertices.count / 3;
	BVH_FATAL_ERROR_IF( N == 0, "BVH::BuildPairs( .. ), primCount == 0." );
	BVH_FATAL_ERROR_IF( !indices && prims != 0, "BVH::BuildPairs( .. ), indices == 0." );
	BVH_FATAL_ERROR_IF( indices && prims == 0, "BVH::BuildPairs( .. ), prims == 0." );
	SetInput( vertices, indices );
	ReserveNodes( N * 2 ); // the pool and primIdx / fragment capacity a triangle build would have
	const uint32_t NONE = 0xffffffffu;
	uint32_t* partner = (uint32_t*)AlignedAlloc( (size_t)N * 4 );
	PairTriangles( N, maxGrowth, partner );
	// one primitive per pair (its lower triangle index) or single triangle
	uint32_t* first = (uint32_t*)AlignedAlloc( (size_t)N * 4 ), P = 0;
	for (uint32_t t = 0; t < (uint32_t)N; t++) if (partner[t] == NONE || partner[t] > t) first[P++] = t;
	auto grow = [&]( const uint32_t t, Vec3& bmin, Vec3& bmax ) {
		for (uint32_t k = 0; k < 3; k++)
		{
			const Vertex p = verts[vertIdx ? vertIdx[t * 3 + k] : (Index)t * 3 + k];
			bmin = tinybvh_min( bmin, Vec3( p.x, p.y, p.z ) ), bmax = tinybvh_max( bmax, Vec3( p.x, p.y, p.z ) );
		}
	};
	{
		ScopedFlag keep( settings.keepSplitting, true ), noPresplit( settings.usePresplitting, false );
		BuildFromBounds( P, [&]( const Index i, Vec3& bmin, Vec3& bmax ) {
			bmin = Vec3( bvh_far<Float> ), bmax = Vec3( -bvh_far<Float> );
			grow( first[i], bmin, bmax );
			if (partner[first[i]] != NONE) grow( partner[first[i]], bmin, bmax );
		} );
	}
	// keepSplitting still leaves a few larger leaves where the builder's task stack is full: one primitive per leaf.
	const Index nodesBuilt = usedNodes;
	leafsSplit = 0, SplitLeafs( 1 );
	const bool splitLeaves = usedNodes != nodesBuilt; // split leaves carry their parent's box: refit below
	// The reference builder can go deeper than Compact and MBVH::ConvertFrom walk (hairball: 142 levels);
	// then build one triangle per leaf instead.
	auto shallow = [&]( const uint32_t limit ) {
		Index stack[TINYBVH_STACK_SIZE], nodeIdx = 0;
		uint32_t depthStack[TINYBVH_STACK_SIZE], stackPtr = 0, depth = 0;
		while (1)
		{
			const BVHNode& node = bvhNode[nodeIdx];
			if (!node.isLeaf())
			{
				if (++depth >= limit) return false;
				stack[stackPtr] = node.leftFirst + 1, depthStack[stackPtr++] = depth, nodeIdx = node.leftFirst;
				continue;
			}
			if (stackPtr == 0) return true;
			nodeIdx = stack[--stackPtr], depth = depthStack[stackPtr];
		}
	};
	if (!shallow( TINYBVH_STACK_SIZE - 4 ))
	{
		AlignedFree( partner ), AlignedFree( first );
		ScopedFlag keep( settings.keepSplitting, true );
		Build( vertices, indices, prims );
		return;
	}
	// back to triangles: the primitive range of a leaf becomes a range of one or two triangles.
	Index* tris = (Index*)AlignedAlloc( (size_t)N * sizeof( Index ) );
	uint32_t* start = (uint32_t*)AlignedAlloc( ((size_t)P + 1) * 4 ), pos = 0;
	for (uint32_t k = 0; k < P; k++)
	{
		const uint32_t t = first[primIdx[k]];
		start[k] = pos, tris[pos++] = t;
		if (partner[t] != NONE) tris[pos++] = partner[t];
	}
	start[P] = pos;
	Index stack[TINYBVH_STACK_SIZE * 2], stackPtr = 0, nodeIdx = 0;
	while (1)
	{
		BVHNode& node = bvhNode[nodeIdx];
		if (node.isLeaf())
		{
			const Index from = start[node.leftFirst];
			node.triCount = start[node.leftFirst + node.triCount] - from, node.leftFirst = from;
			if (stackPtr == 0) break;
			nodeIdx = stack[--stackPtr];
			continue;
		}
		BVH_FATAL_ERROR_IF( stackPtr >= TINYBVH_STACK_SIZE * 2, "BVH::BuildPairs( .. ), stack overflow." );
		stack[stackPtr++] = node.leftFirst + 1, nodeIdx = node.leftFirst;
	}
	memcpy( primIdx, tris, (size_t)N * sizeof( Index ) ); // primIdx and fragment hold >= N entries: ReserveNodes above
	for (Index t = 0; t < N; t++)
	{
		Fragment& f = fragment[t];
		f.bmin = Vec3( bvh_far<Float> ), f.bmax = Vec3( -bvh_far<Float> ), f.primIdx = t, f.clipped = 0;
		grow( (uint32_t)t, f.bmin, f.bmax );
	}
	triCount = idxCount = N, bvhOverIndices = indices != nullptr, bvhOverAabbs = false;
	AlignedFree( tris ), AlignedFree( partner ), AlignedFree( first ), AlignedFree( start );
	if (splitLeaves)
	{
		if (hasHoles) Compact(); // Refit needs a tree without unused nodes
		Refit();
	}
	leafsSplit = 2;
	if (settings.postOptimize) Optimize( settings.optimizeIterations ); // moves whole subtrees: leaves are unchanged
}

// (Re)allocate the node pool, with room for nodes / 2 primitives in primIdx and fragment (see
// BVH::fragment): when it is too small, or after Load(), which keeps no fragments.
TEMPLATED void BVH<Float, Index>::ReserveNodes( const Index nodes )
{
	if (allocatedNodes >= nodes && primIdx && fragment) return;
	AlignedFree( bvhNode ), AlignedFree( primIdx ), AlignedFree( fragment );
	bvhNode = (BVHNode*)AlignedAlloc( nodes * sizeof( BVHNode ) );
	primIdx = (Index*)AlignedAlloc( (nodes / 2) * sizeof( Index ) );
	fragment = (Fragment*)AlignedAlloc( (nodes / 2) * sizeof( Fragment ) );
	allocatedNodes = nodes;
	memset( &bvhNode[1], 0, sizeof( BVHNode ) ); // node 1 remains unused, for cache line alignment.
}

// The input of the next build; any TLAS input of an earlier build on this object is dropped.
TEMPLATED void BVH<Float, Index>::SetInput( const Slice& vertices, const Index* indices )
{
	verts = vertices, vertIdx = (Index*)indices;
	instList = 0, blasList = 0, blasCount = 0, hasMotion = false;
	if (vertices) customIntersect = 0, customIsOccluded = 0, customUserdata = 0;
}

// TLAS over BLASses of the same layout. BVH derives from BVHBase without offset, which makes the cast of the array safe.
TEMPLATED void BVH<Float, Index>::Build( BLASInstance* instances, const Index instCount, BVH** blasses, const Index bCount )
{
	Build( instances, instCount, (BVHBase<Float, Index>**)blasses, bCount );
}

TEMPLATED void BVH<Float, Index>::BuildQuick( const Vertex* v, const Index p ) { BuildQuick( Slice( v, p * 3, sizeof( Vertex ) ) ); }
TEMPLATED void BVH<Float, Index>::BuildQuick( const Slice& vertices )
{
	// Basic single-function BVH builder, using mid-point splits.
	BVH_FATAL_ERROR_IF( vertices.count < 3, "BVH::BuildQuick( .. ), primCount == 0." );
	const Index primCount = vertices.count / 3;
	ReserveNodes( primCount * 2 );
	SetInput( vertices, 0 ); // note: we're not copying this data; don't delete.
	bvhOverIndices = false, bvhOverAabbs = false;
	idxCount = triCount = primCount, newNodePtr = 2;
	// assign all triangles to the root node
	BVHNode& root = bvhNode[0];
	root.leftFirst = 0, root.triCount = triCount, root.aabbMin = Vec3( bvh_far<Float> ), root.aabbMax = Vec3( -bvh_far<Float> );
	// initialize fragments and initialize root node bounds
	for (Index i = 0; i < triCount; i++)
		fragment[i].bmin = tinybvh_min( tinybvh_min( verts[i * 3], verts[i * 3 + 1] ), verts[i * 3 + 2] ),
		fragment[i].bmax = tinybvh_max( tinybvh_max( verts[i * 3], verts[i * 3 + 1] ), verts[i * 3 + 2] ),
		fragment[i].primIdx = i, fragment[i].clipped = 0,
		root.aabbMin = tinybvh_min( root.aabbMin, fragment[i].bmin ),
		root.aabbMax = tinybvh_max( root.aabbMax, fragment[i].bmax ), primIdx[i] = i;
	// subdivide recursively
	Index task[TINYBVH_STACK_SIZE], taskCount = 0, nodeIdx = 0;
	while (1)
	{
		while (1)
		{
			BVHNode& node = bvhNode[nodeIdx];
			// in-place partition against midpoint on longest axis
			Index j = node.leftFirst + node.triCount, src = node.leftFirst;
			uint32_t axis = 0;
			Vec3 extent = node.aabbMax - node.aabbMin;
			if (extent.y > extent.x && extent.y > extent.z) axis = 1;
			if (extent.z > extent.x && extent.z > extent.y) axis = 2;
			Float splitPos = node.aabbMin[axis] + extent[axis] * 0.5f, centroid;
			Vec3 lbmin( bvh_far<Float> ), lbmax( -bvh_far<Float> ), rbmin( bvh_far<Float> ), rbmax( -bvh_far<Float> ), fmin, fmax;
			for (Index fi, i = 0; i < node.triCount; i++)
			{
				fi = primIdx[src], fmin = fragment[fi].bmin, fmax = fragment[fi].bmax;
				centroid = (fmin[axis] + fmax[axis]) * 0.5f;
				if (centroid < splitPos)
				{
					lbmin = tinybvh_min( lbmin, fmin ), lbmax = tinybvh_max( lbmax, fmax ), src++;
					continue;
				}
				rbmin = tinybvh_min( rbmin, fmin ), rbmax = tinybvh_max( rbmax, fmax );
				tinybvh_swap( primIdx[src], primIdx[--j] );
			}
			// create child nodes
			Index leftCount = src - node.leftFirst, rightCount = node.triCount - leftCount, right = j;
			if ((leftCount == 0 || rightCount == 0) && settings.keepSplitting && node.triCount > 1)
				leftCount = ForcedSplit( node, lbmin, lbmax, rbmin, rbmax ),
				rightCount = node.triCount - leftCount, right = node.leftFirst + leftCount;
			if (leftCount == 0 || rightCount == 0 || taskCount == BVH_NUM_ELEMS( task )) break; // split did not work out.
			const Index lci = newNodePtr++, rci = newNodePtr++;
			bvhNode[lci].aabbMin = lbmin, bvhNode[lci].aabbMax = lbmax;
			bvhNode[lci].leftFirst = node.leftFirst, bvhNode[lci].triCount = leftCount;
			bvhNode[rci].aabbMin = rbmin, bvhNode[rci].aabbMax = rbmax;
			bvhNode[rci].leftFirst = right, bvhNode[rci].triCount = rightCount;
			node.leftFirst = lci, node.triCount = 0;
			task[taskCount++] = rci, nodeIdx = lci;
		}
		// fetch subdivision task from stack
		if (taskCount == 0) break; else nodeIdx = task[--taskCount];
	}
	// all done.
	aabbMin = bvhNode[0].aabbMin, aabbMax = bvhNode[0].aabbMax, usedNodes = newNodePtr;
	refittable = true; // not using spatial splits: can refit this BVH
	hasHoles = false, orderedNodes = true; // the reference builder produces a continuous list of nodes
	leafsSplit = settings.keepSplitting ? 1 : 0;
}

// Fragments and primIdx for primitives [first, last) from verts and vertIdx, and their bounds.
TEMPLATED void BVH<Float, Index>::InitFragments( const Index first, const Index last, Vec3& bmin, Vec3& bmax )
{
	bmin = Vec3( bvh_far<Float> ), bmax = Vec3( -bvh_far<Float> );
	auto init = [&]( const Index i, const Vertex& v0, const Vertex& v1, const Vertex& v2 )
	{
		Fragment& f = fragment[i];
		f.bmin = tinybvh_min( v0, tinybvh_min( v1, v2 ) ), f.bmax = tinybvh_max( v0, tinybvh_max( v1, v2 ) );
		f.primIdx = i, f.clipped = 0, primIdx[i] = i;
		bmin = tinybvh_min( bmin, f.bmin ), bmax = tinybvh_max( bmax, f.bmax );
	};
	// the indexed test stays out of the inner loops.
	if (!vertIdx) for (Index i = first; i < last; i++) init( i, verts[i * 3], verts[i * 3 + 1], verts[i * 3 + 2] );
	else for (Index i = first; i < last; i++) init( i, verts[vertIdx[i * 3]], verts[vertIdx[i * 3 + 1]], verts[vertIdx[i * 3 + 2]] );
}

TEMPLATED void BVH<Float, Index>::PrepareBuild( const Slice& vertices, const Index* indices, const Index prims )
{
	// Allocate memory and prepare a list of fragments to build a BVH over.
	const Index primCount = prims > 0 ? prims : vertices.count / 3;
	const Index splitBudget = settings.usePresplitting ? ((int)(primCount * settings.presplitFactor)) : 0;
	ReserveNodes( (primCount + splitBudget) * 2 );
	triCount = primCount;
	SetInput( vertices, indices );
	// prepare root node
	BVHNode& root = bvhNode[0];
	root.aabbMin = Vec3( bvh_far<Float> ), root.aabbMax = Vec3( -bvh_far<Float> );
	// prepare fragments
	BVH_FATAL_ERROR_IF( vertices.count == 0, "BVH::PrepareBuild( .. ), empty vertex slice." );
	BVH_FATAL_ERROR_IF( !indices && prims != 0, "BVH::PrepareBuild( .. ), indices == 0." );
	BVH_FATAL_ERROR_IF( indices && prims == 0, "BVH::PrepareBuild( .. ), prims == 0." );
	InitFragments( 0, primCount, root.aabbMin, root.aabbMax );
	// presplitting
	Index fragCount = settings.usePresplitting ? Presplit() : primCount;
	// finalize root node
	root.leftFirst = 0, root.triCount = idxCount = triCount = fragCount;
	// reset node pool
	newNodePtr = 2;
	bvhOverIndices = indices != nullptr;
	// all set; actual build happens in BVH::Build.
}

// Helper function to build a subtree via the thread pool. Only the SIMD builders read allowSlices.
TEMPLATED struct BVHBuildSubtreeArgs { BVH<Float, Index>* bvh; Index node; uint32_t depth; bool allowSlices = true; };
TEMPLATED void BVHBuildSubtree( void* payload )
{
	BVHBuildSubtreeArgs<Float, Index>* a = (BVHBuildSubtreeArgs<Float, Index>*)payload;
	a->bvh->Build( a->node, a->depth );
}

// ForcedSplit: Fallback for settings.keepSplitting.
TEMPLATED Index BVH<Float, Index>::ForcedSplit( const BVHNode& node, Vec3& lMin, Vec3& lMax, Vec3& rMin, Vec3& rMax )
{
	const Index first = node.leftFirst, count = node.triCount;
	const uint32_t axis = tinybvh_maxdim( node.aabbMax - node.aabbMin );
	const Float pos2 = node.aabbMin[axis] + node.aabbMax[axis]; // doubled midpoint, for doubled centroids
	Index left = 0;
	for (Index i = 0; i < count; i++)
	{
		const Fragment& f = fragment[primIdx[first + i]];
		if (f.bmin[axis] + f.bmax[axis] < pos2) tinybvh_swap( primIdx[first + i], primIdx[first + left] ), left++;
	}
	if (left == 0 || left == count) left = count >> 1; // degenerate node: halve the range instead
	lMin = rMin = Vec3( bvh_far<Float> ), lMax = rMax = Vec3( -bvh_far<Float> );
	for (Index i = 0; i < left; i++)
	{
		const Fragment& f = fragment[primIdx[first + i]];
		lMin = tinybvh_min( lMin, f.bmin ), lMax = tinybvh_max( lMax, f.bmax );
	}
	for (Index i = left; i < count; i++)
	{
		const Fragment& f = fragment[primIdx[first + i]];
		rMin = tinybvh_min( rMin, f.bmin ), rMax = tinybvh_max( rMax, f.bmax );
	}
	return left;
}

TEMPLATED void BVH<Float, Index>::Build( Index nodeIdx, uint32_t depth )
{
	// Reference builder: Binned, threaded SAH BVH builder. Not using SIMD.
	if (depth == 0) threadedBuild = UseThreads( triCount ), StartNodeCounter();
	// subdivide root node recursively
	Index task[TINYBVH_STACK_SIZE], taskCount = 0;
	BVHNode& root = bvhNode[0];
	Vec3 minDim = (root.aabbMax - root.aabbMin) * 1e-20f;
	Vec3 bestLMin( 0 ), bestLMax( 0 ), bestRMin( 0 ), bestRMax( 0 );
	while (1)
	{
		while (1)
		{
			BVHNode& node = bvhNode[nodeIdx];
			if (node.triCount < 2) break; // a single primitive is always a leaf.
			const Float SA = node.SurfaceArea();
			if (SA == 0 && !settings.keepSplitting) break; // can't split an infinitely small node.
			// find optimal object split
			Vec3 binMin[3][BVHBINS], binMax[3][BVHBINS];
			for (uint32_t a = 0; a < 3; a++) for (uint32_t i = 0; i < BVHBINS; i++)
				binMin[a][i] = Vec3( bvh_far<Float> ), binMax[a][i] = Vec3( -bvh_far<Float> );
			Index count[3][BVHBINS] = {};
			const Vec3 extent = node.aabbMax - node.aabbMin;
			const Vec3 nmin3 = node.aabbMin, rpd3 = Vec3(
				extent.x > minDim.x ? (BVHBINS / extent.x) : 0,
				extent.y > minDim.y ? (BVHBINS / extent.y) : 0,
				extent.z > minDim.z ? (BVHBINS / extent.z) : 0
			);
			const Index* nodeFragIdx = primIdx + node.leftFirst;
			for (Index i = 0; i < node.triCount; i++) // process all tris for x,y and z at once
			{
				const Fragment& frag = fragment[nodeFragIdx[i]];
				const Vec3 fbmin = frag.bmin, fbmax = frag.bmax;
				const Vec3 fbi = ((fbmin + fbmax) * 0.5f - nmin3) * rpd3;
				bvhint3 bi( (int32_t)fbi.x, (int32_t)fbi.y, (int32_t)fbi.z );
				bi.x = tinybvh_clamp( bi.x, 0, BVHBINS - 1 );
				bi.y = tinybvh_clamp( bi.y, 0, BVHBINS - 1 );
				bi.z = tinybvh_clamp( bi.z, 0, BVHBINS - 1 );
				binMin[0][bi.x] = tinybvh_min( binMin[0][bi.x], fbmin );
				binMax[0][bi.x] = tinybvh_max( binMax[0][bi.x], fbmax ), count[0][bi.x]++;
				binMin[1][bi.y] = tinybvh_min( binMin[1][bi.y], fbmin );
				binMax[1][bi.y] = tinybvh_max( binMax[1][bi.y], fbmax ), count[1][bi.y]++;
				binMin[2][bi.z] = tinybvh_min( binMin[2][bi.z], fbmin );
				binMax[2][bi.z] = tinybvh_max( binMax[2][bi.z], fbmax ), count[2][bi.z]++;
			}
			// calculate per-split totals
			Float splitCost = bvh_far<Float>;
			uint32_t bestAxis = 0, bestPos = 0;
			bool found = false; // no candidate below bvh_far: degenerate, or a huge (~1e30) cost
			for (int32_t a = 0; a < 3; a++) if (extent[a] > minDim[a])
			{
				Vec3 lBMin[BVHBINS - 1], rBMin[BVHBINS - 1], l1( bvh_far<Float> ), l2( -bvh_far<Float> );
				Vec3 lBMax[BVHBINS - 1], rBMax[BVHBINS - 1], r1( bvh_far<Float> ), r2( -bvh_far<Float> );
				Float ANL[BVHBINS - 1], ANR[BVHBINS - 1];
				for (Index lN = 0, rN = 0, i = 0; i < BVHBINS - 1; i++)
				{
					lBMin[i] = l1 = tinybvh_min( l1, binMin[a][i] );
					rBMin[BVHBINS - 2 - i] = r1 = tinybvh_min( r1, binMin[a][BVHBINS - 1 - i] );
					lBMax[i] = l2 = tinybvh_max( l2, binMax[a][i] );
					rBMax[BVHBINS - 2 - i] = r2 = tinybvh_max( r2, binMax[a][BVHBINS - 1 - i] );
					lN += count[a][i], rN += count[a][BVHBINS - 1 - i];
					ANL[i] = lN == 0 ? bvh_far<Float> : (tinybvh_halfarea( l2 - l1 ) * (Float)lN);
					ANR[BVHBINS - 2 - i] = rN == 0 ? bvh_far<Float> : (tinybvh_halfarea( r2 - r1 ) * (Float)rN);
				}
				// evaluate bin totals to find best position for object split
				for (uint32_t i = 0; i < BVHBINS - 1; i++)
				{
					const Float C = ANL[i] + ANR[i];
					if (C < splitCost)
					{
						splitCost = C, bestAxis = a, bestPos = i, found = true;
						bestLMin = lBMin[i], bestRMin = rBMin[i], bestLMax = lBMax[i], bestRMax = rBMax[i];
					}
				}
			}
			splitCost = c_trav + c_int * splitCost / SA;
			const Float noSplitCost = (Float)node.triCount * c_int;
			bool forced = false;
			if (!found || splitCost >= noSplitCost)
			{
				if (!settings.keepSplitting)
				{
				#ifdef _DEBUG
					if (node.triCount > 512) fprintf( stderr, "failed to split large node (%llu tris).\n", (unsigned long long)node.triCount );
				#endif
					break; // not splitting is better.
				}
				forced = true; // keepSplitting: subdivide anyway, and take the bounds from the partition.
			}
			// in-place partition
			Index j = node.leftFirst + node.triCount, src = node.leftFirst, leftCount = 0, rightCount = 0;
			if (!forced)
			{
				const Float rpd = rpd3[bestAxis], nmin = nmin3[bestAxis];
				for (Index i = 0; i < node.triCount; i++)
				{
					const Index fi = primIdx[src];
					int32_t bi = (uint32_t)(((fragment[fi].bmin[bestAxis] + fragment[fi].bmax[bestAxis]) * 0.5f - nmin) * rpd);
					bi = tinybvh_clamp( bi, 0, BVHBINS - 1 );
					if ((uint32_t)bi <= bestPos) src++; else tinybvh_swap( primIdx[src], primIdx[--j] );
				}
				leftCount = src - node.leftFirst, rightCount = node.triCount - leftCount;
				forced = (leftCount == 0 || rightCount == 0) && settings.keepSplitting;
			}
			if (forced) // no usable SAH split: split the node down the middle instead.
				leftCount = ForcedSplit( node, bestLMin, bestLMax, bestRMin, bestRMax ),
				rightCount = node.triCount - leftCount, j = node.leftFirst + leftCount;
			// create child nodes
			if (leftCount == 0 || rightCount == 0 || taskCount == BVH_NUM_ELEMS( task )) break; // should not happen.
			const Index n = AllocNodePair();
			bvhNode[n].aabbMin = bestLMin, bvhNode[n].aabbMax = bestLMax;
			bvhNode[n].leftFirst = node.leftFirst, bvhNode[n].triCount = leftCount;
			bvhNode[n + 1].aabbMin = bestRMin, bvhNode[n + 1].aabbMax = bestRMax;
			bvhNode[n + 1].leftFirst = j, bvhNode[n + 1].triCount = rightCount;
			node.leftFirst = n, node.triCount = 0;
		#ifdef ENABLE_THREADED_BUILDS
			// only hand work to the pool if the subtrees are large enough to pay for the task overhead.
			if (threadedBuild && depth < MT_SPAWN_DEPTH &&
				tinybvh_max( leftCount, rightCount ) > MT_SPAWN_MIN_PRIMS)
			{
				// spawn the larger subtree, continue with the small one; root barrier joins.
				BVHBuildSubtreeArgs<Float, Index> a = { this, leftCount > rightCount ? (Index)n : (Index)n + 1, depth + 1 };
				tinybvh_spawn( context, &BVHBuildSubtree<Float, Index>, &a, sizeof( a ) );
				nodeIdx = leftCount > rightCount ? ((Index)n + 1) : (Index)n;
				continue;
			}
		#endif
			task[taskCount++] = n + 1, nodeIdx = n;
		}
		// fetch subdivision task from stack
		if (taskCount == 0) break; else nodeIdx = task[--taskCount];
	}
	// all done.
	if (depth == 0)
	{
		StopNodeCounter();
		usedNodes = newNodePtr;
		aabbMin = bvhNode[0].aabbMin, aabbMax = bvhNode[0].aabbMax;
		refittable = settings.usePresplitting ? false : true; // only if not using spatial splits
		hasHoles = false, orderedNodes = true; // the reference builder produces a continuous list of nodes
		bvhOverAabbs = (verts == 0); // bvh over aabbs is suitable as TLAS
		if (settings.usePresplitting)
		{
			// finalize indices in index array
			for (Index i = 0; i < triCount; i++) primIdx[i] = fragment[primIdx[i]].primIdx;
			if (settings.presplitPostPass) PresplitPostPass();
		}
	}
}

// radix sort
template <typename Index> static void RadixSort( Index* input, Index* output, const uint32_t* keys, const Index len )
{
	// http://stereopsis.com/radix.html - Beats std::sort unless for small inputs (say len <= ~64)
	// Note: the bins hold element counts and offsets, so they are Index-sized, not int.
	constexpr uint32_t binSize = 1 << 11, mask = binSize - 1;
	Index prefixSum[binSize * 3] = { 0 };
	for (Index i = 0; i < len; i++) // compute histogram for all passes
	{
		const uint32_t key = keys[input[i]];
		prefixSum[key & mask]++, prefixSum[((key >> 11) & mask) + binSize]++;
		prefixSum[((key >> 22) & mask) + 2 * binSize]++;
	}
	// compute prefix sum for all passes
	Index sum0 = 0, sum1 = 0, sum2 = 0;
	for (uint32_t i = 0; i < binSize; i++)
	{
		const Index temp0 = prefixSum[i], temp1 = prefixSum[i + binSize], temp2 = prefixSum[i + 2 * binSize];
		prefixSum[i] = sum0, sum0 += temp0, prefixSum[i + binSize] = sum1, sum1 += temp1;
		prefixSum[i + 2 * binSize] = sum2, sum2 += temp2;
	}
	for (uint32_t i = 0; i < 3; i++) // sort from LSB to MSB in radix-sized steps
	{
		for (Index j = 0; j < len; j++)
		{
			const Index element = input[j];
			const uint32_t key = keys[element];
			output[prefixSum[((key >> (i * 11)) & mask) + i * binSize]++] = element;
		}
		tinybvh_swap( input, output );
	}
}

// static helper function to build a subtree via the thread pool
TEMPLATED void BVHBuildFullSweepSubtree( void* payload )
{
	BVHBuildSubtreeArgs<Float, Index>* a = (BVHBuildSubtreeArgs<Float, Index>*)payload;
	a->bvh->BuildFullSweep( a->node, a->depth );
}

// Gather the fragment bounds for one axis into sorted order. Scheduled via parallel_for.
TEMPLATED void BVH<Float, Index>::GatherSweepBounds( uint32_t axis )
{
	const Index* idx = sortedIdx[axis];
	SweepBounds* bnd = sortedBnds[axis];
	for (Index i = 0; i < triCount; i++)
	{
		const Fragment& f = fragment[idx[i]];
		bnd[i].bmin = f.bmin, bnd[i].bmax = f.bmax;
	}
}

TEMPLATED void BVH<Float, Index>::BuildFullSweep( Index nodeIdx, uint32_t depth )
{
	// Full-sweep SAH builder. Instead of using binning, this builder evaluates all possible split
	// plane candidates for each axis. Works well with triangle presplitting.
	if (depth == 0)
	{
		if (triCount < 2)
		{
			// Trivial input: the root node is a leaf. Handled here separately.
			BVHNode& root = bvhNode[0];
			root.aabbMin = Vec3( bvh_far<Float> ), root.aabbMax = Vec3( -bvh_far<Float> );
			for (Index i = 0; i < triCount; i++)
				root.aabbMin = tinybvh_min( root.aabbMin, fragment[primIdx[i]].bmin ),
				root.aabbMax = tinybvh_max( root.aabbMax, fragment[primIdx[i]].bmax );
			root.leftFirst = 0, root.triCount = triCount;
			aabbMin = root.aabbMin, aabbMax = root.aabbMax, usedNodes = newNodePtr;
			refittable = true, hasHoles = false, orderedNodes = true, bvhOverAabbs = (verts == 0);
			if (settings.usePresplitting)
			{
				for (Index i = 0; i < triCount; i++) primIdx[i] = fragment[primIdx[i]].primIdx;
				if (settings.presplitPostPass) PresplitPostPass();
			}
			return;
		}
		// prepare threading
		threadedBuild = UseThreads( triCount ), StartNodeCounter();
		// create 32-bit integer sorting keys from fragment centroids, normalized to the root box.
		uint32_t* sortKey[3];
		for (int a = 0; a < 3; a++) sortKey[a] = (uint32_t*)(bvhNode + 2) + a * triCount;
		Float keyScale[3], keyBias[3];
		for (int a = 0; a < 3; a++)
		{
			const Float ext = (bvhNode->aabbMax[a] - bvhNode->aabbMin[a]) * 2;
			keyBias[a] = bvhNode->aabbMin[a] * 2, keyScale[a] = ext > 0 ? (Float)0xffffffffu / ext : 0;
		}
		for (Index i = 0; i < triCount; i++) for (int a = 0; a < 3; a++)
		{
			const Float t = (fragment[i].bmin[a] + fragment[i].bmax[a] - keyBias[a]) * keyScale[a];
			// note: 0xffffffff is not representable in float and rounds up to 2^32, which does
			// not survive the cast; 0xffffff00 is exact and leaves the ordering intact.
			sortKey[a][i] = (uint32_t)tinybvh_clamp( t, (Float)0, (Float)0xffffff00u );
		}
		// allocate data for O(N) stable partition
		flag = (uint8_t*)AlignedAlloc( triCount );
		for (int a = 0; a < 3; a++) sortedIdx[a] = (Index*)AlignedAlloc( triCount * sizeof( Index ) );
	#ifdef ENABLE_THREADED_BUILDS
		// the index scratch follows the three key arrays, aligned to the index size.
		Index* primTmp1 = (Index*)(bvhNode + 2) + (3 * triCount * sizeof( uint32_t ) + sizeof( Index ) - 1) / sizeof( Index );
		Index* primTmp2 = primTmp1 + triCount;
		memcpy( primTmp1, primIdx, triCount * sizeof( Index ) );
		memcpy( primTmp2, primIdx, triCount * sizeof( Index ) );
		// sort the three axes at once; each has its own input, output and key array.
		Index* sortSrc[3] = { primIdx, primTmp1, primTmp2 };
		ParallelFor( threadedBuild, 3, [&]( uint32_t a ) { RadixSort( sortSrc[a], sortedIdx[a], sortKey[a], triCount ); } );
	#else
		for (uint32_t a = 0; a < 3; a++) RadixSort( primIdx, sortedIdx[a], sortKey[a], triCount );
	#endif
		// allocate space for right sweep. The buffer doubles as index scratch for the
		// stable partition and is sized for the wider of the two types.
		SARs = (Float*)AlignedAlloc( triCount * (sizeof( Index ) > sizeof( Float ) ? sizeof( Index ) : sizeof( Float )) );
		// per-axis copies of the fragment bounds, in sorted order.
		// cost: 3x24 bytes per fragment, plus 24 for the partition scratch.
		for (int a = 0; a < 3; a++) sortedBnds[a] = (SweepBounds*)AlignedAlloc( triCount * sizeof( SweepBounds ) );
		tmpBnds = (SweepBounds*)AlignedAlloc( triCount * sizeof( SweepBounds ) );
		ParallelFor( threadedBuild, 3, [&]( uint32_t axis ) { GatherSweepBounds( axis ); } );
	}
	// subdivide root node recursively
	Index task[TINYBVH_STACK_SIZE], taskCount = 0;
	Vec3 minDim = (bvhNode->aabbMax - bvhNode->aabbMin) * 1e-20f;
	const Float cratio = c_int > 0 ? (c_trav / c_int) : 0;
	while (1)
	{
		while (1)
		{
			BVHNode& node = bvhNode[nodeIdx];
			// update node bounds
			node.aabbMin = Vec3( bvh_far<Float> ), node.aabbMax = Vec3( -bvh_far<Float> );
			const SweepBounds* nodeBnd = sortedBnds[0] + node.leftFirst;
			for (Index i = 0; i < node.triCount; i++)
			{
				node.aabbMin = tinybvh_min( node.aabbMin, nodeBnd[i].bmin );
				node.aabbMax = tinybvh_max( node.aabbMax, nodeBnd[i].bmax );
			}
			if (node.triCount == 1) break; // can't split one triangle.
			const Vec3 extent = node.aabbMax - node.aabbMin;
			// keepSplitting takes the best candidate regardless of cost, so it starts from infinity.
			Float splitCost = settings.keepSplitting ? bvh_far<Float> : ((Float)node.triCount - cratio) * node.SurfaceArea();
			uint32_t splitAxis = 0;
			Index splitPos = 0;
			for (uint32_t a = 0; a < 3; a++) if (extent[a] > minDim[a])
			{
				const SweepBounds* bnd = sortedBnds[a] + node.leftFirst;
				Float* sar = SARs + node.leftFirst;
				Index firstRightTri = 1;
				Vec3 Rmin( bvh_far<Float> ), Rmax( -bvh_far<Float> );
				// sweep from right to left
				for (Index i = 0; i < node.triCount; i++)
				{
					const Index j = node.triCount - i - 1;
					const Float SAR = (Float)i * tinybvh_halfarea( Rmax - Rmin );
					sar[j] = SAR;
					Rmin = tinybvh_min( Rmin, bnd[j].bmin );
					Rmax = tinybvh_max( Rmax, bnd[j].bmax );
					if (SAR >= splitCost)
					{
						// right side's cost is already greater than lowest cost and will only increase. Stop early
						firstRightTri = j + 1;
						break;
					}
				}
				// sweep from left to right
				Vec3 Lmin( bvh_far<Float> ), Lmax( -bvh_far<Float> );
				for (Index i = 0; i < firstRightTri - 1; i++)
				{
					Lmin = tinybvh_min( Lmin, bnd[i].bmin );
					Lmax = tinybvh_max( Lmax, bnd[i].bmax );
				}
				for (Index i = firstRightTri - 1; i < node.triCount - 1; i++)
				{
					Lmin = tinybvh_min( Lmin, bnd[i].bmin );
					Lmax = tinybvh_max( Lmax, bnd[i].bmax );
					const Float SAL = (Float)(i + 1) * tinybvh_halfarea( Lmax - Lmin );
					const Float C = SAL + sar[i];
					if (C < splitCost) splitCost = C, splitPos = i + 1, splitAxis = a;
					else if (SAL >= splitCost) break;
				}
			}
			if (splitPos == 0)
			{
				if (!settings.keepSplitting) break; // no split beats not splitting; make this node a leaf.
				// keepSplitting: no usable candidate; halve the range, which is sorted on every axis.
				splitAxis = tinybvh_maxdim( extent ), splitPos = node.triCount >> 1;
			}
			// partition
			for (Index i = 0; i < splitPos; i++) flag[sortedIdx[splitAxis][node.leftFirst + i]] = 0; // "left"
			for (Index i = splitPos; i < node.triCount; i++) flag[sortedIdx[splitAxis][node.leftFirst + i]] = 1; // "right"
			// stable partition needs temp buffer, let's reuse memory
			Index* tmp = (Index*)SARs;
			for (uint32_t a = 0; a < 3; a++) if (a != splitAxis)
			{
				// the bounds travel with the indices, so the sweeps stay linear at every level.
				Index* idx = sortedIdx[a] + node.leftFirst;
				SweepBounds* bnd = sortedBnds[a] + node.leftFirst;
				Index* tmpIdx = tmp + node.leftFirst;
				SweepBounds* tmpBnd = tmpBnds + node.leftFirst;
				Index p0 = 0, p1 = 0;
				for (Index i = 0; i < node.triCount; i++)
				{
					const Index fi = idx[i];
					if (flag[fi]) tmpIdx[p1] = fi, tmpBnd[p1] = bnd[i], p1++;
					else idx[p0] = fi, bnd[p0] = bnd[i], p0++;
				}
				memcpy( idx + p0, tmpIdx, p1 * sizeof( Index ) );
				memcpy( bnd + p0, tmpBnd, p1 * sizeof( SweepBounds ) );
			}
			// create child nodes
			Index leftCount = splitPos, rightCount = node.triCount - leftCount;
			if (leftCount >= node.triCount || rightCount >= node.triCount || taskCount == BVH_NUM_ELEMS( task )) break;
			memcpy( primIdx + node.leftFirst, sortedIdx[splitAxis] + node.leftFirst, node.triCount * sizeof( Index ) );
			const Index n = AllocNodePair();
			bvhNode[n].leftFirst = node.leftFirst;
			bvhNode[n].triCount = leftCount;
			bvhNode[n + 1].leftFirst = node.leftFirst + leftCount;
			bvhNode[n + 1].triCount = rightCount;
			node.leftFirst = n, node.triCount = 0;
		#ifdef ENABLE_THREADED_BUILDS
			if (threadedBuild && depth < MT_SPAWN_DEPTH &&
				tinybvh_max( leftCount, rightCount ) > MT_SPAWN_MIN_PRIMS)
			{
				// spawn the larger subtree, continue with the smaller one; root barrier joins.
				BVHBuildSubtreeArgs<Float, Index> a = { this, leftCount > rightCount ? (Index)n : (Index)n + 1, depth + 1 };
				tinybvh_spawn( context, &BVHBuildFullSweepSubtree<Float, Index>, &a, sizeof( a ) );
				nodeIdx = leftCount > rightCount ? ((Index)n + 1) : (Index)n;
				continue;
			}
		#endif
			// recurse: push the larger child and continue with the smaller one.
			if (leftCount > rightCount) task[taskCount++] = n, nodeIdx = n + 1;
			else task[taskCount++] = n + 1, nodeIdx = n;
		}
		// fetch subdivision task from stack
		if (taskCount == 0) break; else nodeIdx = task[--taskCount];
	}
	// cleanup allocated buffers when done
	if (depth == 0)
	{
		StopNodeCounter();
		for (int a = 0; a < 3; a++) AlignedFree( sortedIdx[a] ), sortedIdx[a] = 0;
		for (int a = 0; a < 3; a++) AlignedFree( sortedBnds[a] ), sortedBnds[a] = 0;
		AlignedFree( tmpBnds ), tmpBnds = 0;
		AlignedFree( SARs ), SARs = 0;
		AlignedFree( flag ), flag = 0;
		aabbMin = bvhNode[0].aabbMin, aabbMax = bvhNode[0].aabbMax;
		refittable = true; // not using spatial splits: can refit this BVH
		hasHoles = false, orderedNodes = true; // this builder produces a continuous list of nodes
		bvhOverAabbs = (verts == 0); // bvh over aabbs is suitable as TLAS
		usedNodes = newNodePtr;
		if (settings.usePresplitting)
		{
			// finalize indices in index array
			for (Index i = 0; i < triCount; i++) primIdx[i] = fragment[primIdx[i]].primIdx;
			if (settings.presplitPostPass) PresplitPostPass();
		}
	}
}

// SBVH builder. This builder introduces spatial splits during construction,
// improving tree quality at the expense of construction time.
TEMPLATED void BVH<Float, Index>::BuildHQ( const Vertex* v, const Index p ) { BuildHQ( Slice( v, p * 3, sizeof( Vertex ) ) ); }
TEMPLATED void BVH<Float, Index>::BuildHQ( const Vertex* v, const Index* i, const Index p ) { BuildHQ( Slice( v, p * 3, sizeof( Vertex ) ), i, p ); }
TEMPLATED void BVH<Float, Index>::BuildHQ( const Slice& v ) { BuildHQ( v, 0, 0 ); }
TEMPLATED void BVH<Float, Index>::BuildHQ( const Slice& v, const Index* i, Index p ) { ScopedFlag hq( settings.useSpatialSplits, true ); Build( v, i, p ); }
// Parallel fragment setup for the SBVH builder.
// Bounds of one slice of a threaded pass, a cache line each so that slices share none.
template <typename V> struct ALIGNED( 64 ) BVHSliceBounds { V bmin, bmax; };
TEMPLATED void BVH<Float, Index>::PrepareHQBuild( const Slice& vertices, const Index* indices, const Index prims )
{
	BVH_FATAL_ERROR_IF( vertices.count == 0, "BVH::PrepareHQBuild( .. ), zero primitives." );
	Index primCount = prims > 0 ? prims : vertices.count / 3;
	const Index slack = primCount >> 1; // for split prims
	ReserveNodes( primCount * 3 ); // room for primCount + slack fragments
	SetInput( vertices, indices ); // note: we're not copying this data; don't delete.
	idxCount = primCount + slack, triCount = primCount;
	// threading; decided here because fragment setup below is threaded too.
	threadedBuild = UseThreads( primCount );
	// prepare fragments
	BVH_FATAL_ERROR_IF( !indices && prims != 0, "BVH::PrepareHQBuild( .. ), indices == 0." );
	BVH_FATAL_ERROR_IF( indices && prims == 0, "BVH::PrepareHQBuild( .. ), prims == 0." );
	const uint32_t tasks = TaskCount( threadedBuild, triCount, MT_PREP_TASK_PRIMS, MT_PREP_MAX_TASKS );
	BVHSliceBounds<Vec3> bounds[MT_PREP_MAX_TASKS];
	ParallelFor( threadedBuild, tasks, [&]( uint32_t t )
	{
		InitFragments( SliceStart( triCount, t, tasks ), SliceStart( triCount, t + 1, tasks ), bounds[t].bmin, bounds[t].bmax );
	} );
	BVHNode& root = bvhNode[0];
	root.leftFirst = 0, root.triCount = triCount, root.aabbMin = bounds[0].bmin, root.aabbMax = bounds[0].bmax;
	for (uint32_t t = 1; t < tasks; t++)
		root.aabbMin = tinybvh_min( root.aabbMin, bounds[t].bmin ), root.aabbMax = tinybvh_max( root.aabbMax, bounds[t].bmax );
	// clear remainder of index array
	memset( primIdx + triCount, 0, slack * sizeof( Index ) );
	bvhOverIndices = indices != nullptr;
	// all set; actual build happens in BVH::BuildHQ.
}

TEMPLATED void BVH<Float, Index>::BuildHQ()
{
	// Threaded SBVH builder entry point.
	const Index slack = triCount >> 1; // for split prims
	Index* idxTmp = (Index*)AlignedAlloc( (triCount + slack) * sizeof( Index ) );
	// reset node pool
	newNodePtr = 2, nextFrag = triCount;
	StartNodeCounter();
#ifdef ENABLE_THREADED_BUILDS
	if (threadedBuild) atomicNextFrag = this->template ContextNew<std::atomic<Index>>( triCount );
#endif
	// subdivide recursively
	Index nodeIdx = 0, sliceStart = 0, sliceEnd = triCount + slack;
	uint32_t depth = 0;
	BuildHQTask( nodeIdx, depth, sliceStart, sliceEnd, idxTmp );
	// all done.
	AlignedFree( idxTmp );
	aabbMin = bvhNode[0].aabbMin, aabbMax = bvhNode[0].aabbMax;
	refittable = false; // can't refit an SBVH
	hasHoles = false, orderedNodes = true; // there may be holes in the index list, but not in the node list; Compact removes them
	StopNodeCounter( false ); // BuildHQTask waited for the spawned tasks
#ifdef ENABLE_THREADED_BUILDS
	if (threadedBuild) nextFrag = atomicNextFrag->load(), ContextDelete( atomicNextFrag );
#endif
	usedNodes = newNodePtr;
	Compact();
}

// Helper function to build a subtree via the thread pool
TEMPLATED struct BVHBuildHQArgs { BVH<Float, Index>* bvh; Index node; uint32_t depth; Index sliceStart, sliceEnd; Index* idxTmp; };
TEMPLATED void BVHBuildHQSubtree( void* payload )
{
	BVHBuildHQArgs<Float, Index>* a = (BVHBuildHQArgs<Float, Index>*)payload;
	a->bvh->BuildHQTask( a->node, a->depth, a->sliceStart, a->sliceEnd, a->idxTmp );
}

// Generic BinBox helpers. The platform headers replace these with AVX / NEON versions;
// the arithmetic is identical, since negating is exact and -min(a,b) == max(-a,-b).
TEMPLATED void BVH<Float, Index>::BinBoxClear( BinBox& b )
{
	b.negMin = Vec3( -bvh_far<Float> ), b.bmax = Vec3( -bvh_far<Float> );
}
TEMPLATED void BVH<Float, Index>::BinBoxMerge( BinBox& b, const BinBox& o )
{
	b.negMin = tinybvh_max( b.negMin, o.negMin ), b.bmax = tinybvh_max( b.bmax, o.bmax );
}
TEMPLATED void BVH<Float, Index>::BinBoxAddFrag( BinBox& b, const Fragment& f )
{
	b.negMin = tinybvh_max( b.negMin, Vec3( -f.bmin.x, -f.bmin.y, -f.bmin.z ) );
	b.bmax = tinybvh_max( b.bmax, f.bmax );
}
TEMPLATED void BVH<Float, Index>::BinBoxAdd( BinBox& b, const Vec3& mn, const Vec3& mx )
{
	b.negMin = tinybvh_max( b.negMin, Vec3( -mn.x, -mn.y, -mn.z ) ), b.bmax = tinybvh_max( b.bmax, mx );
}

// ClipFragToBins: accumulate one fragment's bounds into every bin it spans along one axis.
TEMPLATED void BVH<Float, Index>::ClipFragToBins( const Fragment& orig, const int32_t bin1, const int32_t bin2,
	const uint32_t axis, const Float nodeMin, const Float planeDist, BinBox* sbinBox ) const
{
	Vec3 poly[4], left[5], right[4];
	uint32_t n = 3;
	const Index vidx = orig.primIdx * 3;
	if (!vertIdx) poly[0] = verts[vidx], poly[1] = verts[vidx + 1], poly[2] = verts[vidx + 2];
	else poly[0] = verts[vertIdx[vidx]], poly[1] = verts[vertIdx[vidx + 1]], poly[2] = verts[vertIdx[vidx + 2]];
	for (int32_t j = bin1 - 1; j <= bin2 && n > 0; j++)
	{
		// split poly[0..n) at 'pos' into left[0..nl) and right[0..nr).
		const Float pos = nodeMin + planeDist * (j + 1);
		uint32_t nl = 0, nr = 0;
		for (uint32_t k = 0; k < n; k++)
		{
			const Vec3& a = poly[k]; const Vec3& b = poly[k + 1 == n ? 0 : k + 1];
			const bool ina = a[axis] <= pos, inb = b[axis] <= pos;
			if (ina) left[nl++] = a; else right[nr++] = a;
			if (ina == inb) continue;
			Vec3 c = a + (pos - a[axis]) / (b[axis] - a[axis]) * (b - a);
			c[axis] = pos; // exactly on the split plane
			left[nl++] = c, right[nr++] = c;
		}
		if (j >= bin1 && nl > 0)
		{
			// close bin j with the bounds of the part behind the plane.
			Vec3 bmin( bvh_far<Float> ), bmax( -bvh_far<Float> );
			for (uint32_t k = 0; k < nl; k++) bmin = tinybvh_min( bmin, left[k] ), bmax = tinybvh_max( bmax, left[k] );
			// a fragment that was split earlier is confined to its own box.
			if (orig.clipped) bmin = tinybvh_max( bmin, orig.bmin ), bmax = tinybvh_min( bmax, orig.bmax );
			if (tinybvh_halfarea( bmax - bmin ) > 0) BinBoxAdd( sbinBox[j], bmin, bmax );
		}
		if (j == bin2) break;
		for (uint32_t k = 0; k < nr; k++) poly[k] = right[k];
		n = nr;
	}
}

// Order-preserving integer key for a centroid, with the fragment's slot packed into the
// low 3 bits, so the sorted keys carry the permutation. The 3 bits come out of the
// mantissa, which can only reorder centroids within a few ulps of each other.
static inline int64_t tinybvh_centroid_key( const float c, const uint32_t slot )
{
	int32_t b; memcpy( &b, &c, 4 );
	b ^= (b >> 31) & 0x7fffffff; // negative floats sort in reverse; flip them
	return (int64_t)((b & ~7) | (int32_t)slot);
}
static inline int64_t tinybvh_centroid_key( const double c, const uint32_t slot )
{
	int64_t b; memcpy( &b, &c, 8 );
	b ^= (b >> 63) & 0x7fffffffffffffffll;
	return (b & ~(int64_t)7) | (int64_t)slot;
}

// SortByCentroid: order the n <= HQ_EXACT_PRIMS fragments of a small node by centroid
// along one axis. tiny_bvh_x86_float.h replaces this with a sorting network for AVX2.
TEMPLATED void BVH<Float, Index>::SortByCentroid( const Index* frag, const uint32_t n, const uint32_t axis, uint8_t* order ) const
{
	int64_t key[HQ_EXACT_PRIMS];
	for (uint32_t i = 0; i < n; i++)
	{
		// twice the centroid: the same order, one multiply fewer.
		const Fragment& f = fragment[frag[i]];
		const int64_t k = tinybvh_centroid_key( f.bmin[axis] + f.bmax[axis], i );
		uint32_t j = i;
		while (j > 0 && key[j - 1] > k) key[j] = key[j - 1], j--;
		key[j] = k;
	}
	for (uint32_t i = 0; i < n; i++) order[i] = (uint8_t)(key[i] & 7);
}

// SplitSmallExact: exact SAH object split for a node of at most HQ_EXACT_PRIMS fragments.
TEMPLATED bool BVH<Float, Index>::SplitSmallExact( const BVHNode& node, const Vec3& minDim, Index* idxTmp,
	Index& A, Index& B, Vec3& bestLMin, Vec3& bestLMax, Vec3& bestRMin, Vec3& bestRMax ) const
{
	const uint32_t n = (uint32_t)node.triCount;
	const Index* frag = primIdx + node.leftFirst;
	const Float rSAV = 1.0f / node.SurfaceArea();
	Float bestCost = NoSplitCostSAH( node.triCount );
	uint32_t bestK = 0;
	uint8_t bestOrder[HQ_EXACT_PRIMS];
	for (uint32_t a = 0; a < 3; a++) if ((node.aabbMax[a] - node.aabbMin[a]) > minDim[a])
	{
		uint8_t order[HQ_EXACT_PRIMS];
		SortByCentroid( frag, n, a, order );
		// right side first, staged; the left side is then scored as it accumulates.
		BinBox rB[HQ_EXACT_PRIMS], l, r;
		BinBoxClear( r );
		for (uint32_t k = n; --k > 0; ) BinBoxAddFrag( r, fragment[frag[order[k]]] ), rB[k] = r;
		BinBoxClear( l );
		for (uint32_t k = 1; k < n; k++)
		{
			BinBoxAddFrag( l, fragment[frag[order[k - 1]]] );
			const Float C = SplitCostSAH( rSAV, BinBoxArea( l ), k, BinBoxArea( rB[k] ), n - k );
			if (C >= bestCost) continue;
			bestCost = C, bestK = k;
			bestLMin = BinBoxMin( l ), bestLMax = BinBoxMax( l );
			bestRMin = BinBoxMin( rB[k] ), bestRMax = BinBoxMax( rB[k] );
			memcpy( bestOrder, order, n );
		}
	}
	if (bestK == 0) return false;
	for (uint32_t k = 0; k < bestK; k++) idxTmp[A++] = frag[bestOrder[k]];
	for (uint32_t k = bestK; k < n; k++) idxTmp[--B] = frag[bestOrder[k]];
	return true;
}

// SBVH helpers. Object binning of primIdx[from, to), into box and cnt at [axis * stride + bin].
TEMPLATED void BVH<Float, Index>::BinObjects( const Index from, const Index to, const Vec3& nmin3, const Vec3& rpd3,
	const uint32_t binCount, BinBox* box, Index* cnt, const uint32_t stride ) const
{
	for (uint32_t a = 0; a < 3; a++) for (uint32_t i = 0; i < binCount; i++) BinBoxClear( box[a * stride + i] ), cnt[a * stride + i] = 0;
	for (Index i = from; i < to; i++) // process all tris for x, y and z at once
	{
		const Fragment& f = fragment[primIdx[i]];
		const Vec3 fbi = ((f.bmin + f.bmax) * 0.5f - nmin3) * rpd3;
		const uint32_t b0 = (uint32_t)tinybvh_clamp( (int32_t)fbi.x, 0, binCount - 1 );
		const uint32_t b1 = stride + (uint32_t)tinybvh_clamp( (int32_t)fbi.y, 0, binCount - 1 );
		const uint32_t b2 = 2 * stride + (uint32_t)tinybvh_clamp( (int32_t)fbi.z, 0, binCount - 1 );
		BinBoxAddFrag( box[b0], f ), cnt[b0]++;
		BinBoxAddFrag( box[b1], f ), cnt[b1]++;
		BinBoxAddFrag( box[b2], f ), cnt[b2]++;
	}
}

// Spatial binning of primIdx[from, to) along axis a: fragments clipped to the bins they overlap.
TEMPLATED void BVH<Float, Index>::BinSpatial( const Index from, const Index to, const int32_t a, const Float nodeMin, const Float planeDist,
	const uint32_t binCount, BinBox* box, Index* cntIn, Index* cntOut ) const
{
	for (uint32_t i = 0; i < binCount; i++) BinBoxClear( box[i] ), cntIn[i] = cntOut[i] = 0;
	const Float rPlaneDist = 1.0f / planeDist;
	for (Index i = from; i < to; i++)
	{
		const Fragment& f = fragment[primIdx[i]];
		const int bin1 = tinybvh_clamp( (int32_t)((f.bmin[a] - nodeMin) * rPlaneDist), 0, binCount - 1 );
		const int bin2 = tinybvh_clamp( (int32_t)((f.bmax[a] - nodeMin) * rPlaneDist), 0, binCount - 1 );
		cntIn[bin1]++, cntOut[bin2]++;
		if (bin2 == bin1) BinBoxAddFrag( box[bin1], f ); // fragment fits in a single bin
		else ClipFragToBins( f, bin1, bin2, a, nodeMin, planeDist, box ); // clip across the bins it overlaps, in one walk
	}
}

// SAH sweep over the bins of one axis. Plane i has bins [0, i] on its left: accept( i, left box,
// left count, right box, right count, cost ) sees each plane once, left to right.
TEMPLATED template <typename F> void BVH<Float, Index>::SweepBins( const BinBox* box, const Index* cntL, const Index* cntR, const uint32_t binCount,
	const Float rSAV, const F& accept ) const
{
	// stage the right side, then score the left side as it accumulates.
	BinBox rB[MAXHQBINS - 1], l, r;
	Float AR[MAXHQBINS - 1];
	Index NR[MAXHQBINS - 1];
	BinBoxClear( r );
	for (Index rN = 0, j = binCount - 1; j-- > 0; )
	{
		BinBoxMerge( r, box[j + 1] ), rB[j] = r;
		rN += cntR[j + 1], NR[j] = rN;
		AR[j] = rN == 0 ? bvh_far<Float> : BinBoxArea( r );
	}
	BinBoxClear( l );
	Index lN = 0;
	for (uint32_t i = 0; i < binCount - 1; i++)
	{
		BinBoxMerge( l, box[i] ), lN += cntL[i];
		const Float AL = lN == 0 ? bvh_far<Float> : BinBoxArea( l );
		accept( i, l, lN, rB[i], NR[i], SplitCostSAH( rSAV, AL, lN, AR[i], NR[i] ) );
	}
}

TEMPLATED void BVH<Float, Index>::BuildHQTask( Index nodeIdx, uint32_t depth, Index sliceStart, Index sliceEnd, Index* idxTmp )
{
	// prepare subdivision
	ALIGNED( 64 ) SubdivTask localTask[TINYBVH_STACK_SIZE];
	uint32_t localTasks = 0;
	Vec3 bestLMin( 0 ), bestLMax( 0 ), bestRMin( 0 ), bestRMax( 0 );
	BVHNode& root = bvhNode[0];
	const Float rootArea = tinybvh_halfarea( root.aabbMax - root.aabbMin );
	const Vec3 minDim = (root.aabbMax - root.aabbMin) * 1e-7f /* don't touch, carefully picked */;
	const bool rootTask = (depth == 0);
	// keepSplitting: subdivide a node that SAH would leave alone.
	auto ForceSplitHQ = [&]( const BVHNode& n, Index& A, Index& B )
	{
		const Index first = n.leftFirst, count = n.triCount;
		const uint32_t axis = tinybvh_maxdim( n.aabbMax - n.aabbMin );
		const Float pos2 = n.aabbMin[axis] + n.aabbMax[axis]; // doubled midpoint, for doubled centroids
		Index left = 0;
		for (Index i = 0; i < count; i++)
		{
			const Fragment& f = fragment[primIdx[first + i]];
			if (f.bmin[axis] + f.bmax[axis] < pos2) left++;
		}
		const bool byAxis = left > 0 && left < count;
		if (!byAxis) left = count >> 1;
		bestLMin = bestRMin = Vec3( bvh_far<Float> ), bestLMax = bestRMax = Vec3( -bvh_far<Float> );
		for (Index i = 0; i < count; i++)
		{
			const Index fi = primIdx[first + i];
			const Fragment& f = fragment[fi];
			if (byAxis ? (f.bmin[axis] + f.bmax[axis] < pos2) : (i < left))
				idxTmp[A++] = fi, bestLMin = tinybvh_min( bestLMin, f.bmin ), bestLMax = tinybvh_max( bestLMax, f.bmax );
			else idxTmp[--B] = fi, bestRMin = tinybvh_min( bestRMin, f.bmin ), bestRMax = tinybvh_max( bestRMax, f.bmax );
		}
	};
	// Scratch for horizontal binning, laid out as [slice][axis][bin].
	const uint32_t maxSliceBins = MT_HQ_MAX_SLICES * 3 * (hqbvhbins + 1);
	BinBox* sliceBox = 0; Index* sliceCnt = 0, * sliceOut = 0; // sliceCnt: object counts, then spatial 'in' counts
	// subdivide
	uint32_t binCount = hqbvhbins;
	while (1)
	{
		while (1)
		{
			// fetch node to subdivide
			BVHNode& node = bvhNode[nodeIdx];
			if (node.triCount == 1 || node.triCount <= (Index)hqLeafPrims) { FinalizeLeaf( node ); break; }
			Index A = sliceStart, B = sliceEnd;
			if (node.triCount <= (Index)HQ_EXACT_PRIMS)
			{
				// small node: exact sweep over the sorted fragments instead of bins.
				if (!SplitSmallExact( node, minDim, idxTmp, A, B, bestLMin, bestLMax, bestRMin, bestRMax ))
				{
					if (!settings.keepSplitting)
					{
						FinalizeLeaf( node );
						break; // not splitting is better.
					}
					ForceSplitHQ( node, A, B ); // keepSplitting: subdivide anyway.
				}
			}
			else
			{
				// alternating bin counts for optimizer.
				if (hqbvhoddeven) binCount = hqbvhbins + (depth & 1); // odd levels get one more
				// find optimal object split
				BinBox binBox[3][MAXHQBINS];
				Index count[3][MAXHQBINS];
				const Vec3 rpd3 = Vec3( Vec3( (Float)binCount ) / (node.aabbMax - node.aabbMin) ), nmin3 = node.aabbMin;
				// horizontal binning for large nodes: one slice of the fragment range per task.
				const uint32_t slices = TaskCount( threadedBuild && node.triCount >= (Index)MT_HQ_BIN_THRESHOLD, node.triCount, MT_HQ_SLICE_PRIMS, MT_HQ_MAX_SLICES );
				if (slices > 1 && !sliceBox)
				{
					sliceBox = (BinBox*)AlignedAlloc( maxSliceBins * sizeof( BinBox ) );
					sliceCnt = (Index*)AlignedAlloc( maxSliceBins * sizeof( Index ) );
					sliceOut = (Index*)AlignedAlloc( maxSliceBins * sizeof( Index ) );
				}
				const Index first0 = node.leftFirst, count0 = node.triCount; // slice s: [first0 + SliceStart( count0, s, slices ), ..)
				if (slices == 1) BinObjects( first0, first0 + count0, nmin3, rpd3, binCount, binBox[0], count[0], MAXHQBINS );
				else
				{
					ParallelFor( true, slices, [&]( uint32_t s )
					{
						const size_t slot = (size_t)s * 3 * binCount;
						BinObjects( first0 + SliceStart( count0, s, slices ), first0 + SliceStart( count0, s + 1, slices ), nmin3, rpd3, binCount, sliceBox + slot, sliceCnt + slot, binCount );
					} );
					// reduce in slice order.
					for (uint32_t a = 0; a < 3; a++) for (uint32_t i = 0; i < binCount; i++) BinBoxClear( binBox[a][i] ), count[a][i] = 0;
					for (uint32_t s = 0; s < slices; s++) for (uint32_t a = 0; a < 3; a++) for (uint32_t i = 0; i < binCount; i++)
					{
						const size_t k = ((size_t)s * 3 + a) * binCount + i;
						BinBoxMerge( binBox[a][i], sliceBox[k] ), count[a][i] += sliceCnt[k];
					}
				}
				// calculate per-split totals
				Float noSplitCost = NoSplitCostSAH( node.triCount );
				Float splitCost = noSplitCost, rSAV = 1.0f / node.SurfaceArea();
				uint32_t bestAxis = 0, bestPos = 0;
				for (int32_t a = 0; a < 3; a++) if ((node.aabbMax[a] - node.aabbMin[a]) > minDim[a])
					SweepBins( binBox[a], count[a], count[a], binCount, rSAV, [&]( uint32_t i, const BinBox& l, Index, const BinBox& r, Index, Float C )
					{
						if (C >= splitCost) return;
						splitCost = C, bestAxis = a, bestPos = i;
						bestLMin = BinBoxMin( l ), bestRMin = BinBoxMin( r );
						bestLMax = BinBoxMax( l ), bestRMax = BinBoxMax( r );
					} );
				// consider a spatial split
				bool spatial = false;
				Index bestNL = 0, bestNR = 0, budget = sliceEnd - sliceStart;
				Vec3 spatialUnion = bestLMax - bestRMin;
				Float spatialOverlap = (tinybvh_halfarea( spatialUnion )) / rootArea;
				if (budget > node.triCount && (spatialOverlap > settings.minSpatialOverlap || splitCost >= noSplitCost))
				{
					Float minSplitCost = splitCost * 0.985f; // don't accept a spatial split for minimal gain
					uint32_t axisMask = 0;
					for (int a = 0; a < 3; a++) if ((node.aabbMax[a] - node.aabbMin[a]) > minDim[a]) axisMask |= 1u << a;
					// Skip smallest axis; winning spatial splits almost never lie on it.
					const Vec3 extent = node.aabbMax - node.aabbMin;
					const uint32_t smallest = extent.x < extent.y ? (extent.x < extent.z ? 0 : 2) : (extent.y < extent.z ? 1 : 2);
					if (settings.spatialSkipSmallestAxis) if (axisMask & ~(1u << smallest)) axisMask &= ~(1u << smallest);
					auto planeDist = [&]( int32_t a ) { return (node.aabbMax[a] - node.aabbMin[a]) / (binCount * 0.9999f); };
					if (slices > 1) ParallelFor( true, slices * 3, [&]( uint32_t task )
					{
						const uint32_t s = task / 3;
						const int32_t a = (int32_t)(task % 3);
						const size_t slot = (size_t)task * binCount; // == (s * 3 + a) * binCount
						if (axisMask & (1u << a)) BinSpatial( first0 + SliceStart( count0, s, slices ), first0 + SliceStart( count0, s + 1, slices ),
							a, node.aabbMin[a], planeDist( a ), binCount, sliceBox + slot, sliceCnt + slot, sliceOut + slot );
					} );
					for (int32_t a = 0; a < 3; a++) if (axisMask & (1u << a))
					{
						BinBox sbinBox[MAXHQBINS];
						Index countIn[MAXHQBINS], countOut[MAXHQBINS];
						if (slices == 1) BinSpatial( first0, first0 + count0, a, node.aabbMin[a], planeDist( a ), binCount, sbinBox, countIn, countOut );
						else
						{
							// gather this axis' slices.
							for (uint32_t i = 0; i < binCount; i++) BinBoxClear( sbinBox[i] ), countIn[i] = countOut[i] = 0;
							for (uint32_t s = 0; s < slices; s++) for (uint32_t i = 0; i < binCount; i++)
							{
								const size_t k = ((size_t)s * 3 + a) * binCount + i;
								BinBoxMerge( sbinBox[i], sliceBox[k] ), countIn[i] += sliceCnt[k], countOut[i] += sliceOut[k];
							}
						}
						SweepBins( sbinBox, countIn, countOut, binCount, rSAV, [&]( uint32_t i, const BinBox& l, Index lN, const BinBox& r, Index rN, Float C )
						{
							if (!(C < minSplitCost && lN + rN < budget && lN > 0 && rN > 0)) return;
							spatial = true, minSplitCost = splitCost = C, bestAxis = a, bestPos = i;
							bestLMin = BinBoxMin( l ), bestLMax = BinBoxMax( l );
							bestRMin = BinBoxMin( r ), bestRMax = BinBoxMax( r );
							bestNL = lN, bestNR = rN; // for unsplitting
							bestLMax[a] = bestRMin[a]; // accurate
						} );
					}
				}
				// evaluate best split cost
				const bool forced = splitCost >= noSplitCost;
				if (forced && !settings.keepSplitting)
				{
					FinalizeLeaf( node );
					break; // not splitting is better.
				}
				// double-buffered partition
				Index src = node.leftFirst;
				if (forced) ForceSplitHQ( node, A, B ); // keepSplitting: no split beats a leaf; split anyway.
				else if (spatial)
				{
					// spatial partitioning
					const Float planeDist = (node.aabbMax[bestAxis] - node.aabbMin[bestAxis]) / (binCount * 0.9999f);
					const Float rPlaneDist = 1.0f / planeDist, nodeMin = node.aabbMin[bestAxis];
					for (Index i = 0; i < node.triCount; i++)
					{
						const Index fragIdx = primIdx[src++];
						const uint32_t bin1 = (uint32_t)tinybvh_max( (fragment[fragIdx].bmin[bestAxis] - nodeMin) * rPlaneDist, Float( 0 ) );
						const uint32_t bin2 = (uint32_t)tinybvh_max( (fragment[fragIdx].bmax[bestAxis] - nodeMin) * rPlaneDist, Float( 0 ) );
						if (bin2 <= bestPos) idxTmp[A++] = fragIdx; else if (bin1 > bestPos) idxTmp[--B] = fragIdx; else
						{
							// unsplitting: 1. Calculate what happens if we add this primitive entirely to the left side
							if (bestNR > 1)
							{
								Vec3 unsplitLMin = tinybvh_min( bestLMin, fragment[fragIdx].bmin );
								Vec3 unsplitLMax = tinybvh_max( bestLMax, fragment[fragIdx].bmax );
								Float AL = tinybvh_halfarea( unsplitLMax - unsplitLMin );
								Float AR = tinybvh_halfarea( bestRMax - bestRMin );
								Float CunsplitLeft = SplitCostSAH( rSAV, AL, bestNL, AR, bestNR - 1 );
								if (CunsplitLeft <= splitCost)
								{
									bestNR--, splitCost = CunsplitLeft, idxTmp[A++] = fragIdx;
									bestLMin = unsplitLMin, bestLMax = unsplitLMax;
									continue;
								}
							}
							// 2. Calculate what happens if we add this primitive entirely to the right side
							if (bestNL > 1)
							{
								const Vec3 unsplitRMin = tinybvh_min( bestRMin, fragment[fragIdx].bmin );
								const Vec3 unsplitRMax = tinybvh_max( bestRMax, fragment[fragIdx].bmax );
								const Float AL = tinybvh_halfarea( bestLMax - bestLMin );
								const Float AR = tinybvh_halfarea( unsplitRMax - unsplitRMin );
								const Float CunsplitRight = SplitCostSAH( rSAV, AL, bestNL - 1, AR, bestNR );
								if (CunsplitRight <= splitCost)
								{
									bestNL--, splitCost = CunsplitRight, idxTmp[--B] = fragIdx;
									bestRMin = unsplitRMin, bestRMax = unsplitRMax;
									continue;
								}
							}
							// split straddler
							ALIGNED( 64 ) Fragment part1, part2; // keep all clipping in a single cacheline.
							Float splitPos = bestLMax[bestAxis];
							const uint32_t valid = SplitFrag( fragment[fragIdx], part1, part2, bestAxis, splitPos );
							if (valid == 3)
							{
							#ifdef ENABLE_THREADED_BUILDS
								Index newFragIdx = threadedBuild ? atomicNextFrag->fetch_add( 1, std::memory_order_relaxed ) : nextFrag++;
							#else
								Index newFragIdx = nextFrag++;
							#endif
								fragment[fragIdx] = part1, idxTmp[A++] = fragIdx;
								fragment[newFragIdx] = part2, idxTmp[--B] = newFragIdx;
							}
							else if (valid & 1) idxTmp[A++] = fragIdx; // didn't work out: keep it whole, on a non-empty side.
							else idxTmp[--B] = fragIdx;
						}
					}
					// for spatial splits, we fully refresh the bounds: clipping is never fully stable..
					bestLMin = bestRMin = Vec3( bvh_far<Float> ), bestLMax = bestRMax = Vec3( -bvh_far<Float> );
					for (Index i = sliceStart; i < A; i++)
						bestLMin = tinybvh_min( bestLMin, fragment[idxTmp[i]].bmin ),
						bestLMax = tinybvh_max( bestLMax, fragment[idxTmp[i]].bmax );
					for (Index i = B; i < sliceEnd; i++)
						bestRMin = tinybvh_min( bestRMin, fragment[idxTmp[i]].bmin ),
						bestRMax = tinybvh_max( bestRMax, fragment[idxTmp[i]].bmax );
				}
				else
				{
					// object partitioning
					const Float rpd = rpd3[bestAxis], nmin = nmin3[bestAxis];
					for (Index i = 0; i < node.triCount; i++)
					{
						const Index fr = primIdx[src + i];
						int32_t bi = (int32_t)(((fragment[fr].bmin[bestAxis] + fragment[fr].bmax[bestAxis]) * 0.5f - nmin) * rpd);
						bi = tinybvh_clamp( bi, 0, binCount - 1 );
						if (bi <= (int32_t)bestPos) idxTmp[A++] = fr; else idxTmp[--B] = fr;
					}
				}
			}
			// create child nodes
			Index leftCount = A - sliceStart, rightCount = sliceEnd - B;
			if ((leftCount == 0 || rightCount == 0) && settings.keepSplitting && leftCount + rightCount > 1)
			{
				// everything ended up on one side; move half of it across, so the node still splits.
				if (rightCount == 0) for (Index i = leftCount >> 1; i > 0; i--) idxTmp[--B] = idxTmp[--A];
				else for (Index i = rightCount >> 1; i > 0; i--) idxTmp[A++] = idxTmp[B++];
				leftCount = A - sliceStart, rightCount = sliceEnd - B;
				bestLMin = bestRMin = Vec3( bvh_far<Float> ), bestLMax = bestRMax = Vec3( -bvh_far<Float> );
				for (Index i = sliceStart; i < A; i++)
					bestLMin = tinybvh_min( bestLMin, fragment[idxTmp[i]].bmin ),
					bestLMax = tinybvh_max( bestLMax, fragment[idxTmp[i]].bmax );
				for (Index i = B; i < sliceEnd; i++)
					bestRMin = tinybvh_min( bestRMin, fragment[idxTmp[i]].bmin ),
					bestRMax = tinybvh_max( bestRMax, fragment[idxTmp[i]].bmax );
			}
			// copy back slice data
			memcpy( primIdx + sliceStart, idxTmp + sliceStart, (sliceEnd - sliceStart) * sizeof( Index ) );
			if (leftCount == 0 || rightCount == 0)
			{
				// spatial split failed. We shouldn't get here, but we do sometimes..
				FinalizeLeaf( node );
				node.aabbMin = tinybvh_min( bestLMin, bestRMin );
				node.aabbMax = tinybvh_max( bestLMax, bestRMax );
				break;
			}
			const Index leftChildIdx = AllocNodePair();
			const Index rightChildIdx = leftChildIdx + 1;
			bvhNode[leftChildIdx].aabbMin = bestLMin, bvhNode[leftChildIdx].aabbMax = bestLMax;
			bvhNode[leftChildIdx].leftFirst = sliceStart, bvhNode[leftChildIdx].triCount = leftCount;
			bvhNode[rightChildIdx].aabbMin = bestRMin, bvhNode[rightChildIdx].aabbMax = bestRMax;
			bvhNode[rightChildIdx].leftFirst = B, bvhNode[rightChildIdx].triCount = rightCount;
			node.leftFirst = leftChildIdx, node.triCount = 0;
			// recurse
			const Index mid = (A + B) >> 1;
		#ifdef ENABLE_THREADED_BUILDS
			// Only hand work to the pool if the subtrees are large enough to pay for the task overhead.
			if (threadedBuild && depth < MT_SPAWN_DEPTH && tinybvh_max( leftCount, rightCount ) > MT_SPAWN_MIN_PRIMS)
			{
				const bool spawnLeft = leftCount > rightCount;
				BVHBuildHQArgs<Float, Index> a = { this,
					spawnLeft ? (Index)leftChildIdx : (Index)rightChildIdx, depth + 1,
					spawnLeft ? sliceStart : mid, spawnLeft ? mid : sliceEnd, idxTmp };
				tinybvh_spawn( context, &BVHBuildHQSubtree<Float, Index>, &a, sizeof( a ) );
				// continue with the sibling; the root barrier joins the spawned subtrees.
				nodeIdx = spawnLeft ? rightChildIdx : leftChildIdx;
				if (spawnLeft) sliceStart = mid; else sliceEnd = mid;
				depth++;
				continue;
			}
		#endif
			// Proceed with left child, push right child on the local stack.
			BVH_FATAL_ERROR_IF( localTasks == BVH_NUM_ELEMS( localTask ), "BVH::BuildHQTask( .. ), task stack overflow; tree too deep." );
			localTask[localTasks].node = rightChildIdx, localTask[localTasks].depth = depth + 1;
			localTask[localTasks].sliceStart = mid, localTask[localTasks++].sliceEnd = sliceEnd;
			nodeIdx = leftChildIdx, sliceEnd = mid, depth++;
		}
		// pop a local task, if any are left
		if (localTasks == 0) break;
		nodeIdx = localTask[--localTasks].node, depth = localTask[localTasks].depth;
		sliceStart = localTask[localTasks].sliceStart, sliceEnd = localTask[localTasks].sliceEnd;
	}
	// all done; release the horizontal binning scratch, if this task allocated any.
	AlignedFree( sliceBox ), AlignedFree( sliceCnt ), AlignedFree( sliceOut );
	// wait for all spawned subtrees at the root. 'depth' has been advanced by the
	// descent above, so the entry-depth latch decides this, not depth itself.
	if (rootTask && threadedBuild) tinybvh_barrier( context );
}

TEMPLATED Float BVH<Float, Index>::SplitCostSAH( const Float rAparent, const Float Aleft, const Index Nleft, const Float Aright, const Index Nright ) const
{
	return c_trav + c_int * rAparent * (Aleft * (Float)LeafPrims( Nleft ) + Aright * (Float)LeafPrims( Nright ));
}

TEMPLATED Float BVH<Float, Index>::NoSplitCostSAH( const Index Nparent ) const
{
	return (Float)LeafPrims( Nparent ) * c_int;
}

// BVH TOOLS

#define BVH_METRIC_TASKS 256 // reduction tasks for tree quality metrics.
#define OPTIMIZE_TASKS 256 // upper bound on slices of the node list per phase of BVH_Verbose::Optimize.
#define OPTIMIZE_NODES_PER_TASK 8192 // ..and the work each slice should hold.

TEMPLATED Index BVH<Float, Index>::PrimCount( const Index nodeIdx ) const
{
	// determine the total number of primitives / fragments in leaf nodes.
	const BVHNode& n = bvhNode[nodeIdx];
	return n.isLeaf() ? n.triCount : (PrimCount( n.leftFirst ) + PrimCount( n.leftFirst + 1 ));
}

TEMPLATED Index BVH<Float, Index>::CollectNodes( const Index root, Index* list, const Index cap ) const
{
	// iterative pre-order walk, storing the indices of the nodes reachable from 'root'.
	Index count = 0, nodeIdx = root, stack[TINYBVH_STACK_SIZE], stackPtr = 0;
	while (1)
	{
		BVH_FATAL_ERROR_IF( count == cap, "BVH::CollectNodes, node list overflow; malformed tree?" );
		list[count++] = nodeIdx;
		const BVHNode& n = bvhNode[nodeIdx];
		if (!n.isLeaf())
		{
			BVH_FATAL_ERROR_IF( stackPtr == TINYBVH_STACK_SIZE, "BVH::CollectNodes, tree too deep." );
			stack[stackPtr++] = n.leftFirst + 1, nodeIdx = n.leftFirst;
			continue;
		}
		if (stackPtr == 0) break;
		nodeIdx = stack[--stackPtr];
	}
	return count;
}

TEMPLATED Float BVH<Float, Index>::SAHCost( const Index nodeIdx, uint32_t ) const
{
	BVH_FATAL_ERROR_IF( bvhNode == 0, "BVH::SAHCost( .. ), bvhNode == 0." );
	const BVHNode& root = bvhNode[nodeIdx];
	if (root.isLeaf()) return c_int * root.SurfaceArea() * root.triCount;
	double cost = 0;
	Index idx = nodeIdx, stack[TINYBVH_STACK_SIZE], stackPtr = 0;
	while (1)
	{
		const BVHNode& n = bvhNode[idx];
		if (n.isLeaf()) cost += (double)c_int * n.triCount * n.SurfaceArea();
		else
		{
			cost += (double)c_trav * n.SurfaceArea();
			BVH_FATAL_ERROR_IF( stackPtr == TINYBVH_STACK_SIZE, "BVH::SAHCost, tree too deep." );
			stack[stackPtr++] = n.leftFirst + 1, idx = n.leftFirst;
			continue;
		}
		if (stackPtr == 0) break;
		idx = stack[--stackPtr];
	}
	if (nodeIdx != 0) return (Float)cost;
	const Float rootArea = root.SurfaceArea();
	return rootArea > 0 ? (Float)(cost / rootArea) : 0.0f;
}

TEMPLATED void BVH<Float, Index>::ConvertFrom( const BVH_Verbose& original, bool compact )
{
	// allocate space
	const Index spaceNeeded = compact ? original.usedNodes : original.allocatedNodes;
	CopyBasePropertiesFrom( original );
	if (allocatedNodes < spaceNeeded)
	{
		AlignedFree( bvhNode );
		bvhNode = (BVHNode*)AlignedAlloc( spaceNeeded * sizeof( BVHNode ) );
		allocatedNodes = spaceNeeded;
	}
	memset( bvhNode, 0, sizeof( BVHNode ) * spaceNeeded );
	this->verts = original.verts;
	// correctly handle ownership of primIdx: make a fresh copy of the indices, unless
	// we're converting back our own data (when primIdx == original.primIdx).
	if (primIdx != original.primIdx)
	{
		AlignedFree( primIdx ); // whatever we owned before is about to be replaced
		primIdx = 0;
		if (original.primIdx != 0 && original.idxCount > 0)
		{
			// capacity as a builder would allocate it (see the note at BVH::fragment).
			primIdx = (Index*)AlignedAlloc( tinybvh_max( original.idxCount, allocatedNodes / 2 ) * sizeof( Index ) );
			memcpy( primIdx, original.primIdx, original.idxCount * sizeof( Index ) );
		}
	}
	// start conversion
	Index srcNodeIdx = 0, dstNodeIdx = 0;
	newNodePtr = 2;
	Index srcStack[1024], dstStack[1024], stackPtr = 0;
	while (1)
	{
		const typename BVH_Verbose::BVHNode& orig = original.bvhNode[srcNodeIdx];
		bvhNode[dstNodeIdx].aabbMin = orig.aabbMin;
		bvhNode[dstNodeIdx].aabbMax = orig.aabbMax;
		if (orig.isLeaf())
		{
			bvhNode[dstNodeIdx].triCount = orig.triCount;
			bvhNode[dstNodeIdx].leftFirst = orig.firstTri;
			if (stackPtr == 0) break;
			srcNodeIdx = srcStack[--stackPtr];
			dstNodeIdx = dstStack[stackPtr];
		}
		else
		{
			bvhNode[dstNodeIdx].leftFirst = newNodePtr;
			Index srcRightIdx = orig.right;
			srcNodeIdx = orig.left, dstNodeIdx = newNodePtr++;
			srcStack[stackPtr] = srcRightIdx;
			dstStack[stackPtr++] = newNodePtr++;
		}
	}
	// The node list was rebuilt depth-first from the reachable nodes only, so whatever holes the
	// source had are gone, and the nodes in use are the ones written.
	usedNodes = newNodePtr;
	hasHoles = false;
	orderedNodes = true;
}

TEMPLATED Float BVH<Float, Index>::TriArea( const Index triIdx ) const
{
	const Index vidx = triIdx * 3;
	Vec3 v0, v1, v2;
	if (vertIdx) v0 = verts[vertIdx[vidx]], v1 = verts[vertIdx[vidx + 1]], v2 = verts[vertIdx[vidx + 2]];
	else v0 = verts[vidx], v1 = verts[vidx + 1], v2 = verts[vidx + 2];
	return 0.5f * tinybvh_length( tinybvh_cross( v1 - v0, v2 - v0 ) );
}

TEMPLATED Float BVH<Float, Index>::PrimArea( const Index slot ) const
{
	return TriArea( primIdx[slot] );
}

template <typename Node> inline bool tinybvh_aabbs_overlap( const Node& node1, const Node& node2 )
{
	const auto bmin1 = node1.aabbMin, bmin2 = node2.aabbMin;
	const auto bmax1 = node1.aabbMax, bmax2 = node2.aabbMax;
	return bmin1.x <= bmax2.x && bmax1.x >= bmin2.x && bmin1.y <= bmax2.y &&
		bmax1.y >= bmin2.y && bmin1.z <= bmax2.z && bmax1.z >= bmin2.z;
}

template <typename Vertex, typename Vec3> inline bool tinybvh_tri_inside_box( const Vertex& v0, const Vertex& v1, const Vertex& v2, const Vec3& bmin, const Vec3& bmax )
{
	bool allin = v0.x >= bmin.x && v0.x <= bmax.x && v0.y >= bmin.y && v0.y <= bmax.y && v0.z >= bmin.z && v0.z <= bmax.z;
	allin &= v1.x >= bmin.x && v1.x <= bmax.x && v1.y >= bmin.y && v1.y <= bmax.y && v1.z >= bmin.z && v1.z <= bmax.z;
	allin &= v2.x >= bmin.x && v2.x <= bmax.x && v2.y >= bmin.y && v2.y <= bmax.y && v2.z >= bmin.z && v2.z <= bmax.z;
	return allin;
}

// Area of the part of triangle v0, v1, v2 inside the box, by clipping against its six planes.
template <typename Float, typename Vec3> Float tinybvh_clipped_tri_area( const Vec3& v0, const Vec3& v1, const Vec3& v2, const Vec3& bmin, const Vec3& bmax )
{
	uint32_t Nin = 3;
	Vec3 vin[10] = { v0, v1, v2 }, vout[10], C;
	for (uint32_t a = 0; a < 3; a++)
	{
		uint32_t Nout = 0;
		const Float l = bmin[a], r = bmax[a];
		for (uint32_t v = 0; v < Nin; v++)
		{
			Vec3 vert0 = vin[v], vert1 = vin[(v + 1) % Nin];
			const bool v0in = vert0[a] >= l, v1in = vert1[a] >= l;
			if (!(v0in || v1in)) continue; else if (v0in ^ v1in)
				C = vert0 + (l - vert0[a]) / (vert1[a] - vert0[a]) * (vert1 - vert0),
				C[a] = l /* accurate */, vout[Nout++] = C;
			if (v1in) vout[Nout++] = vert1;
		}
		Nin = 0;
		for (uint32_t v = 0; v < Nout; v++)
		{
			Vec3 vert0 = vout[v], vert1 = vout[(v + 1) % Nout];
			const bool v0in = vert0[a] <= r, v1in = vert1[a] <= r;
			if (!(v0in || v1in)) continue; else if (v0in ^ v1in)
				C = vert0 + (r - vert0[a]) / (vert1[a] - vert0[a]) * (vert1 - vert0),
				C[a] = r /* accurate */, vin[Nin++] = C;
			if (v1in) vin[Nin++] = vert1;
		}
	}
	if (Nin < 3) return 0;
	// area of the remaining convex polygon
	Float area = 0;
	const Vec3 p0 = vin[0];
	for (uint32_t j = 0; j < Nin - 2; j++) area += Float( 0.5 ) * tinybvh_length( tinybvh_cross( vin[j + 1] - p0, vin[j + 2] - p0 ) );
	return area;
}

// Area of the primitives in the leaves below nodeIdx that lies inside the subtree's box.
// tiny_bvh_x86_float.h overloads the two box tests with SSE versions for float.
TEMPLATED Float BVH<Float, Index>::EPOArea( const Index subtreeRoot, const Index nodeIdx ) const
{
	// abort if we reached the subtree
	if (nodeIdx == subtreeRoot) return 0;
	const BVHNode& n = bvhNode[nodeIdx];
	const BVHNode& subtree = bvhNode[subtreeRoot];
	// handle case where n is a leaf node
	Float area = 0;
	if (n.isLeaf())
	{
		const Vec3 bmin = subtree.aabbMin, bmax = subtree.aabbMax;
		for (Index i = 0; i < n.triCount; i++)
		{
			const Index vidx = primIdx[n.leftFirst + i] * 3;
			Vertex v0, v1, v2;
			if (vertIdx) v0 = verts[vertIdx[vidx]], v1 = verts[vertIdx[vidx + 1]], v2 = verts[vertIdx[vidx + 2]];
			else v0 = verts[vidx], v1 = verts[vidx + 1], v2 = verts[vidx + 2];
			// Early out: triangle fully inside the subtree AABB?
			if (tinybvh_tri_inside_box( v0, v1, v2, bmin, bmax )) area += Float( 0.5 ) * tinybvh_length( tinybvh_cross( Vec3( v1 - v0 ), Vec3( v2 - v0 ) ) );
			else area += tinybvh_clipped_tri_area<Float>( Vec3( v0 ), Vec3( v1 ), Vec3( v2 ), bmin, bmax );
		}
		return area;
	}
	// recurse if n is an inner node
	const BVHNode& left = bvhNode[n.leftFirst], & right = bvhNode[n.leftFirst + 1];
	if (tinybvh_aabbs_overlap( left, subtree )) area += EPOArea( subtreeRoot, n.leftFirst );
	if (tinybvh_aabbs_overlap( right, subtree )) area += EPOArea( subtreeRoot, n.leftFirst + 1 );
	return area;
}

TEMPLATED Float BVH<Float, Index>::EPOCost( const Index nodeIdx, uint32_t ) const
{
	BVH_FATAL_ERROR_IF( bvhNode == 0, "BVH::EPOCost( .. ), bvhNode == 0." );
	BVH_FATAL_ERROR_IF( verts == 0, "BVH::EPOCost( .. ), bvh has no vertex data." );
	Index* list = (Index*)AlignedAlloc( (size_t)usedNodes * sizeof( Index ) );
	const Index count = CollectNodes( nodeIdx, list, usedNodes );
	const uint32_t tasks = (uint32_t)tinybvh_min( (Index)BVH_METRIC_TASKS, count );
	ALIGNED( 64 ) double epo[BVH_METRIC_TASKS] = {}, sah[BVH_METRIC_TASKS] = {}, area[BVH_METRIC_TASKS] = {};
	const auto scoreSlice = [&]( uint32_t task )
	{
		// score a contiguous slice of the node list
		double e = 0, s = 0;
		const Index first = SliceStart( count, task, tasks ), last = SliceStart( count, task + 1, tasks );
		for (Index i = first; i < last; i++)
		{
			const Index idx = list[i];
			const BVHNode& n = bvhNode[idx];
			const double w = n.isLeaf() ? ((double)c_int * n.triCount) : (double)c_trav;
			s += w * (double)n.SurfaceArea();
			e += w * (double)EPOArea( idx );
		}
		epo[task] = e, sah[task] = s;
		// the SAH term and the total primitive area are sums over the same index
		// ranges, so they ride along in the same pass instead of costing a second one.
		double ar = 0;
		const Index p0 = SliceStart( triCount, task, tasks ), p1 = SliceStart( triCount, task + 1, tasks );
		for (Index i = p0; i < p1; i++) ar += (double)PrimArea( i );
		area[task] = ar;
	};
	ParallelFor( PoolAvailable(), tasks, scoreSlice );
	double epoSum = 0, sahSum = 0, areaSum = 0;
	for (uint32_t i = 0; i < tasks; i++)
		epoSum += epo[i], sahSum += sah[i], areaSum += area[i];
	AlignedFree( list );
	// EPO is only defined for a whole tree - for a subtree we return the raw sum.
	if (nodeIdx != 0) return (Float)epoSum;
	const Float rootArea = bvhNode[0].SurfaceArea();
	const Float sahCost = rootArea > 0 ? (Float)(sahSum / rootArea) : 0.0f;
	if (!(areaSum > 0)) return sahCost; // degenerate geometry: no EPO term
	return (1.0f - W_EPO) * sahCost + W_EPO * (Float)(epoSum / areaSum);
}

TEMPLATED void BVH<Float, Index>::SplitLeafs( const Index maxPrims )
{
	if (!orderedNodes) Compact(); // the reachability sweep below requires children to follow their parents
	if (leafsSplit && leafsSplit <= maxPrims) return; // the leaves are already this small
	const Index origNodes = newNodePtr;
	if (origNodes == 0) { usedNodes = 0; return; }
	uint8_t* reachable = (uint8_t*)AlignedAlloc( (size_t)origNodes );
	memset( reachable, 0, (size_t)origNodes );
	reachable[0] = 1;
	for (Index n = 0; n < newNodePtr; n++)
	{
		if (n < origNodes && !reachable[n]) continue; // orphaned, or never allocated
		BVHNode& node = bvhNode[n];
		if (!node.isLeaf())
		{
			// children of appended nodes need no marking; they are appended too.
			if (node.leftFirst < origNodes)
				reachable[node.leftFirst] = reachable[node.leftFirst + 1] = 1;
			continue;
		}
		if (node.triCount <= maxPrims) continue;
		// Split in two halves of whole groups of 'maxPrims'.
		const Index groups = (node.triCount + maxPrims - 1) / maxPrims, leftCount = groups / 2 * maxPrims;
		BVHNode& left = bvhNode[newNodePtr], & right = bvhNode[newNodePtr + 1];
		left = node, right = node;
		right.leftFirst = node.leftFirst + leftCount;
		right.triCount = node.triCount - leftCount;
		left.triCount = leftCount, node.leftFirst = newNodePtr, node.triCount = 0, newNodePtr += 2;
	}
	AlignedFree( reachable );
	usedNodes = newNodePtr, leafsSplit = maxPrims;
}

TEMPLATED Float BVH<Float, Index>::SplitPriority( const Fragment& f ) const
{
	auto fastCbrt = []( float x )
	{
		uint32_t i;
		memcpy( &i, &x, sizeof( i ) );
		i = 0x2A51067Fu + i / 3u;
		Float y = tinybvh_as_float( i );
		y = (2.0f * y + x / (y * y)) * (1.0f / 3.0f); // refine with Newton-Raphson iterations.
		return y;
	};
	const Vec3 extent = f.bmax - f.bmin;
	const Float extentPrio = tinybvh_sqrf( extent[tinybvh_maxdim( extent )] );
	const Float boxArea = tinybvh_halfarea( extent );
	const Float triArea = TriArea( f.primIdx );
	const Float emptyAreaPrio = tinybvh_max( boxArea - triArea, Float( 0 ) );
	return fastCbrt( (float)(extentPrio * emptyAreaPrio) );
}

TEMPLATED Float BVH<Float, Index>::GetNodeSize( const Float extent, const Float globalSize )
{
	// transform into [0.0, 1.0]
	const float alpha = (float)(extent / globalSize);
	// compute 2^(floor(log2(alpha)))
	uint32_t exponentBits;
	std::memcpy( &exponentBits, &alpha, sizeof( exponentBits ) );
	exponentBits &= 255u << 23;
	float nodeSize;
	std::memcpy( &nodeSize, &exponentBits, sizeof( nodeSize ) );
	// transform back into global space
	const Float scaled = (Float)nodeSize * globalSize;
	return scaled > 0 ? scaled : extent * (Float)0.5;
}

TEMPLATED Index BVH<Float, Index>::Presplit()
{
	// Based on Section 5 of "Fast Parallel Construction of High-Quality Bounding
	// Volume Hierarchies", Karras and Aila, 2013, and BoyBaykiller's implementation,
	// which is in turn based on code by MadMann91.
	Index fragCount = triCount;
	const Float factor = settings.presplitFactor;
	const Index splitBudget = (Index)(triCount * settings.presplitFactor);
	Float* prio = (Float*)AlignedAlloc( triCount * sizeof( Float ) );
	int* splits = (int*)AlignedAlloc( (triCount + splitBudget) * sizeof( int ) );
	double summedPrio = 0;
	for (Index i = 0; i < triCount; i++)
		prio[i] = SplitPriority( fragment[i] ), summedPrio += prio[i];
	// hand out the budget in a single pass.
	if (summedPrio > 0)
	{
		const Float scale = (Float)((double)triCount * (double)factor / summedPrio);
		for (Index i = 0, remaining = splitBudget; i < triCount; i++)
		{
			const Float share = prio[i] * scale;
			// '> 0' rather than '>= 0' so that a NaN share yields no extra splits.
			Index extra = share > 0 ? (Index)tinybvh_min( share, (Float)remaining ) : 0;
			if (extra > remaining) extra = remaining; // (Float)remaining may round up
			splits[i] = 1 + (int)extra, remaining -= extra;
		}
	}
	else for (Index i = 0; i < triCount; i++) splits[i] = 1; // fully degenerate input
	// do actual splitting.
	const BVHNode& root = bvhNode[0];
	const Vec3 rootExtent = root.aabbMax - root.aabbMin;
	ALIGNED( 64 ) Fragment part1, part2; // keep all clipping in a single cacheline.
	for (Index i = 0; i < fragCount; ) if (splits[i] == 1) i++; else
	{
		const Fragment& f = fragment[i];
		const Vec3 extent = f.bmax - f.bmin;
		const uint32_t splitAxis = tinybvh_maxdim( extent );
		if (!(extent[splitAxis] > 0)) { splits[i] = 1; continue; }
		const Float nodeSize = GetNodeSize( extent[splitAxis], rootExtent[splitAxis] );
		// snap mid position to nearest split plane
		const Float midPos = (f.bmin[splitAxis] + f.bmax[splitAxis]) * 0.5f;
		const Float index = tinybvh_round( (midPos - root.aabbMin[splitAxis]) / nodeSize );
		const Float splitPos = root.aabbMin[splitAxis] + index * nodeSize;
		if (!(splitPos > f.bmin[splitAxis] && splitPos < f.bmax[splitAxis])) { splits[i] = 1; continue; }
		if (SplitFrag( fragment[i], part1, part2, splitAxis, splitPos ) != 3) { splits[i] = 1; continue; }
		fragment[i] = part1, fragment[fragCount] = part2;
		// distribute available splits over part1 and part2
		const int toDivide = splits[i];
		const Vec3 p1Extent = part1.bmax - part1.bmin, p2Extent = part2.bmax - part2.bmin;
		const Float p1Size = p1Extent[tinybvh_maxdim( p1Extent )];
		const Float p2Size = p2Extent[tinybvh_maxdim( p2Extent )];
		const Float sumSize = p1Size + p2Size;
		// sumSize is zero only if both halves are points; split the budget evenly.
		const int p1Count = sumSize > 0 ? (int)((Float)toDivide * p1Size / sumSize) : (toDivide / 2);
		splits[i] = tinybvh_clamp( p1Count, 1, toDivide - 1 );
		splits[fragCount] = toDivide - splits[i];
		primIdx[fragCount] = fragCount;
		fragCount++;
	}
	// cleanup
	AlignedFree( prio );
	AlignedFree( splits );
	// all done.
	return fragCount;
}

TEMPLATED void BVH<Float, Index>::PresplitPostPass()
{
	// see if we have any leaves that reference the same primitive multiple times
	for (Index i = 2; i < usedNodes; i++) if (bvhNode[i].isLeaf())
	{
		Index first = bvhNode[i].leftFirst, & count = bvhNode[i].triCount;
		for (Index j = 0; j < count; j++) for (Index p0 = primIdx[first + j], k = j + 1; k < count; k++)
		{
			const Index p1 = primIdx[first + k];
			if (p0 == p1) primIdx[first + k] = primIdx[first + --count];
		}
	}
}

TEMPLATED void BVH<Float, Index>::Optimize( const uint32_t iterations, uint32_t mu, Float epsilon )
{
	BVH_FATAL_ERROR_IF( bvhNode == 0, "BVH::Optimize( .. ), bvhNode == 0." );
	BVH_Verbose verbose; // ~BVH_Verbose only releases its own node pool
	this->PassSettingsTo( verbose );
	verbose.ConvertFrom( *this );
	verbose.Optimize( iterations, mu, epsilon );
	verbose.SortIndices();
	ConvertFrom( verbose );
}

TEMPLATED void BVH<Float, Index>::MergeLeafs( const Index maxLeafPrims )
{
	BVH_Verbose verbose; // ~BVH_Verbose only releases its own node pool
	this->PassSettingsTo( verbose );
	verbose.ConvertFrom( *this );
	verbose.mergeLeafCap = maxLeafPrims;
	verbose.MergeLeafs();
	ConvertFrom( verbose );
	leafsSplit = 0; // leaves grew; their size is no longer known.
}

// Refitting -For animated meshes, where the topology remains unchanged.
TEMPLATED void BVH<Float, Index>::Refit( const Index /* unused */ )
{
	BVH_FATAL_ERROR_IF( !refittable, "BVH::Refit( .. ), refitting an SBVH or pre-splitted BVH." );
	BVH_FATAL_ERROR_IF( bvhNode == 0, "BVH::Refit( .. ), bvhNode == 0." );
	BVH_FATAL_ERROR_IF( hasHoles, "BVH::Refit( .. ), bvh may have holes." );
	BVH_FATAL_ERROR_IF( isTLAS(), "BVH::Refit( .. ), do not refit a TLAS, use Build(..)." );
	BVH_FATAL_ERROR_IF( !verts, "BVH::Refit( .. ), bvh has no vertex data." );
	if (!orderedNodes) Compact(); // the backward sweep below requires children to follow their parents
	for (int64_t i = (int64_t)usedNodes - 1; i >= 0; i--) if (i != 1)
	{
		BVHNode& node = bvhNode[i];
		if (node.isLeaf()) // leaf: adjust to current triangle vertex positions
		{
			Vertex bmin( bvh_far<Float> ), bmax( -bvh_far<Float> );
			if (vertIdx) for (Index first = node.leftFirst, j = 0; j < node.triCount; j++)
			{
				const Index vidx = primIdx[first + j] * 3;
				const Index i0 = vertIdx[vidx], i1 = vertIdx[vidx + 1], i2 = vertIdx[vidx + 2];
				const Vertex v0 = verts[i0], v1 = verts[i1], v2 = verts[i2];
				const Vertex t1 = tinybvh_min( v0, bmin ), t2 = tinybvh_max( v0, bmax );
				const Vertex t3 = tinybvh_min( v1, v2 ), t4 = tinybvh_max( v1, v2 );
				bmin = tinybvh_min( t1, t3 ), bmax = tinybvh_max( t2, t4 );
			}
			else for (Index first = node.leftFirst, j = 0; j < node.triCount; j++)
			{
				const Index vidx = primIdx[first + j] * 3;
				const Vertex v0 = verts[vidx], v1 = verts[vidx + 1], v2 = verts[vidx + 2];
				const Vertex t1 = tinybvh_min( v0, bmin ), t2 = tinybvh_max( v0, bmax );
				const Vertex t3 = tinybvh_min( v1, v2 ), t4 = tinybvh_max( v1, v2 );
				bmin = tinybvh_min( t1, t3 ), bmax = tinybvh_max( t2, t4 );
			}
			node.aabbMin = bmin, node.aabbMax = bmax;
			continue;
		}
		// interior node: adjust to child bounds
		const BVHNode& left = bvhNode[node.leftFirst], & right = bvhNode[node.leftFirst + 1];
		node.aabbMin = tinybvh_min( left.aabbMin, right.aabbMin );
		node.aabbMax = tinybvh_max( left.aabbMax, right.aabbMax );
	}
	aabbMin = bvhNode[0].aabbMin, aabbMax = bvhNode[0].aabbMax;
}

// CombineLeafs: Collapse subtrees if the summed leaf prim count does not
// exceed the specified number. For BVH8_CPU construction.
TEMPLATED void BVH<Float, Index>::CombineLeafs( const Index primCount )
{
	// merging two leaves requires the primitives of each subtree to be contiguous in primIdx.
	if (!orderedNodes) Compact();
	const Index nodes = tinybvh_max( newNodePtr, usedNodes );
	if (nodes == 0) return;
	Index* subtreePrims = (Index*)AlignedAlloc( (size_t)nodes * sizeof( Index ) );
	if (nodes > 1) subtreePrims[1] = 0; // node 1 is never part of the tree: the root has no sibling.
	for (Index i = nodes; i-- > 0; )
	{
		if (i == 1) continue;
		BVHNode& node = bvhNode[i];
		if (node.isLeaf()) { subtreePrims[i] = node.triCount; continue; }
		const Index first = node.leftFirst;
		// Nodes that were never allocated, or that an earlier collapse orphaned, are not
		// necessarily well-formed; their child pointer is only trusted if it can be one.
		if (first <= i || first + 1 >= nodes) { subtreePrims[i] = 0; continue; }
		const Index total = subtreePrims[first] + subtreePrims[first + 1];
		subtreePrims[i] = total;
		if (total == 0 || total > primCount) continue;
		// A subtree small enough to merge has both children merged already, so their 'leftFirst'
		// is the first primitive of each, not a child pointer.
		node.leftFirst = tinybvh_min( bvhNode[first].leftFirst, bvhNode[first + 1].leftFirst ), node.triCount = total;
	}
	AlignedFree( subtreePrims );
	leafsSplit = 0; // leaves grew; their size is no longer known.
}

// FitLeafs: CombineLeafs( primCount ) followed by SplitLeafs( primCount ), fused, parallel.
TEMPLATED void BVH<Float, Index>::FitLeafs( const Index primCount )
{
	if (!orderedNodes || hasHoles) Compact();
	const Index nodes = tinybvh_max( newNodePtr, usedNodes );
	if (nodes == 0) { usedNodes = 0; return; }
	const uint32_t slices = TaskCount( PoolAvailable() && nodes >= (Index)MT_CONVERT_MIN_NODES,
		nodes, MT_CONVERT_TASK_NODES, MT_CONVERT_MAX_TASKS );
	Index pendFirst[MT_CONVERT_MAX_TASKS], pendLast[MT_CONVERT_MAX_TASKS], slicePairs[MT_CONVERT_MAX_TASKS];
	uint32_t pendCount[MT_CONVERT_MAX_TASKS];
	const Index pending = (Index)-1; // no subtree holds this many primitives.
	// 1. Collapse.
	Index* subtreePrims = (Index*)AlignedAlloc( (size_t)nodes * sizeof( Index ) );
	Index* pendList = (Index*)AlignedAlloc( (size_t)slices * MT_FIT_PENDING * sizeof( Index ) );
	// Counts for (i, limit) must be final; returns false if the node has to wait for a later slice.
	auto Collapse = [&]( const Index i, const Index limit )
	{
		BVHNode& node = bvhNode[i];
		if (node.isLeaf()) { subtreePrims[i] = node.triCount; return true; }
		const Index first = node.leftFirst;
		// Nodes that were never allocated, or that an earlier collapse orphaned, are not
		// necessarily well-formed; their child pointer is only trusted if it can be one.
		if (first <= i || first + 1 >= nodes) { subtreePrims[i] = 0; return true; }
		if (first + 1 >= limit) { subtreePrims[i] = pending; return false; }
		const Index l = subtreePrims[first], r = subtreePrims[first + 1];
		if (l == pending || r == pending) { subtreePrims[i] = pending; return false; }
		const Index total = l + r;
		subtreePrims[i] = total;
		if (total == 0 || total > primCount) return true;
		// A subtree small enough to merge has both children merged already, so their 'leftFirst'
		// is the first primitive of each, not a child pointer.
		node.leftFirst = tinybvh_min( bvhNode[first].leftFirst, bvhNode[first + 1].leftFirst ), node.triCount = total;
		return true;
	};
	ParallelFor( true, slices, [&]( uint32_t s )
	{
		const Index start = SliceStart( nodes, s, slices ), end = SliceStart( nodes, s + 1, slices );
		Index* list = pendList + (size_t)s * MT_FIT_PENDING, lo = end, hi = start, pairs = 0;
		uint32_t count = 0;
		for (Index i = end; i-- > start; )
		{
			if (i == 1) { subtreePrims[1] = 0; continue; } // node 1 is never part of the tree.
			const Index leafPrims = bvhNode[i].isLeaf() ? bvhNode[i].triCount : 0;
			if (leafPrims > primCount) pairs += (leafPrims + primCount - 1) / primCount - 1;
			if (Collapse( i, end )) continue;
			if (count < MT_FIT_PENDING) list[count] = i;
			if (lo == end) hi = i;
			lo = i, count++;
		}
		pendFirst[s] = lo, pendLast[s] = hi, pendCount[s] = count, slicePairs[s] = pairs;
	} );
	for (uint32_t s = slices; s-- > 0; ) // resolve what the slices left, from the back
	{
		if (pendCount[s] == 0) continue;
		if (pendCount[s] <= MT_FIT_PENDING)
		{
			// the list is in descending order, which is the order these have to be resolved in.
			const Index* list = pendList + (size_t)s * MT_FIT_PENDING;
			for (uint32_t p = 0; p < pendCount[s]; p++) Collapse( list[p], nodes );
		}
		else for (Index i = pendLast[s] + 1; i-- > pendFirst[s]; ) if (subtreePrims[i] == pending) Collapse( i, nodes );
	}
	AlignedFree( pendList );
	AlignedFree( subtreePrims );
	// 2. Split.
	Index pairs = 0;
	for (uint32_t s = 0; s < slices; s++) { const Index n = slicePairs[s]; slicePairs[s] = pairs, pairs += n; }
	if (pairs == 0) { newNodePtr = usedNodes = nodes, leafsSplit = primCount; return; }
	BVH_FATAL_ERROR_IF( nodes + 2 * pairs > allocatedNodes, "BVH::FitLeafs( .. ), node pool too small." );
	ParallelFor( true, slices, [&]( uint32_t s )
	{
		const Index end = SliceStart( nodes, s + 1, slices );
		Index at = nodes + 2 * slicePairs[s];
		for (Index i = SliceStart( nodes, s, slices ); i < end; i++) if (i != 1)
		{
			BVHNode* node = &bvhNode[i];
			if (!node->isLeaf() || node->triCount <= primCount) continue;
			// Split off 'primCount' primitives at a time into a left child, the rest into a right
			// one, which is split further until it fits. Children inherit the bounds of the leaf.
			for (Index first = node->leftFirst, count = node->triCount; count > primCount; count -= primCount)
			{
				BVHNode& left = bvhNode[at], & right = bvhNode[at + 1];
				left = right = *node;
				left.leftFirst = first, left.triCount = primCount;
				right.leftFirst = first += primCount, right.triCount = count - primCount;
				node->leftFirst = at, node->triCount = 0;
				node = &right, at += 2;
			}
		}
	} );
	newNodePtr = usedNodes = nodes + 2 * pairs, leafsSplit = primCount;
}

TEMPLATED bool BVH<Float, Index>::IntersectSphere( const Vec3& pos, const Float r ) const
{
	const Vec3 bmin = pos - Vec3( r ), bmax = pos + Vec3( r );
	BVHNode* node = &bvhNode[0], * stack[TINYBVH_STACK_SIZE];
	Index stackPtr = 0;
	const Float r2 = r * r;
	while (1)
	{
		if (node->isLeaf())
		{
			// check if the leaf aabb overlaps the sphere: https://gamedev.stackexchange.com/a/156877
			Float dist2 = 0;
			if (pos.x < node->aabbMin.x) dist2 += (node->aabbMin.x - pos.x) * (node->aabbMin.x - pos.x);
			if (pos.x > node->aabbMax.x) dist2 += (pos.x - node->aabbMax.x) * (pos.x - node->aabbMax.x);
			if (pos.y < node->aabbMin.y) dist2 += (node->aabbMin.y - pos.y) * (node->aabbMin.y - pos.y);
			if (pos.y > node->aabbMax.y) dist2 += (pos.y - node->aabbMax.y) * (pos.y - node->aabbMax.y);
			if (pos.z < node->aabbMin.z) dist2 += (node->aabbMin.z - pos.z) * (node->aabbMin.z - pos.z);
			if (pos.z > node->aabbMax.z) dist2 += (pos.z - node->aabbMax.z) * (pos.z - node->aabbMax.z);
			if (dist2 <= r2)
			{
				// tri/sphere test: https://gist.github.com/yomotsu/d845f21e2e1eb49f647f#file-gistfile1-js-L223
				for (Index i = 0; i < node->triCount; i++)
				{
					Index idx = primIdx[node->leftFirst + i];
					Vec3 a, b, c;
					if (!vertIdx) idx *= 3, a = verts[idx], b = verts[idx + 1], c = verts[idx + 2]; else
					{
						const Index i0 = vertIdx[idx * 3], i1 = vertIdx[idx * 3 + 1], i2 = vertIdx[idx * 3 + 2];
						a = verts[i0], b = verts[i1], c = verts[i2];
					}
					const Vec3 A = a - pos, B = b - pos, C = c - pos;
					const Float rr = r * r;
					const Vec3 V = tinybvh_cross( B - A, C - A );
					const Float d = tinybvh_dot( A, V ), e = tinybvh_dot( V, V );
					if (d * d > rr * e) continue;
					const Float aa = tinybvh_dot( A, A ), ab = tinybvh_dot( A, B ), ac = tinybvh_dot( A, C );
					const Float bb = tinybvh_dot( B, B ), bc = tinybvh_dot( B, C ), cc = tinybvh_dot( C, C );
					if ((aa > rr && ab > aa && ac > aa) || (bb > rr && ab > bb && bc > bb) ||
						(cc > rr && ac > cc && bc > cc)) continue;
					const Vec3 AB = B - A, BC = C - B, CA = A - C;
					const Float d1 = ab - aa, d2 = bc - bb, d3 = ac - cc;
					const Float e1 = tinybvh_dot( AB, AB ), e2 = tinybvh_dot( BC, BC ), e3 = tinybvh_dot( CA, CA );
					const Vec3 Q1 = A * e1 - AB * d1, Q2 = B * e2 - BC * d2, Q3 = C * e3 - CA * d3;
					const Vec3 QC = C * e1 - Q1, QA = A * e2 - Q2, QB = B * e3 - Q3;
					if ((tinybvh_dot( Q1, Q1 ) > rr * e1 * e1 && tinybvh_dot( Q1, QC ) >= 0) ||
						(tinybvh_dot( Q2, Q2 ) > rr * e2 * e2 && tinybvh_dot( Q2, QA ) >= 0) ||
						(tinybvh_dot( Q3, Q3 ) > rr * e3 * e3 && tinybvh_dot( Q3, QB ) >= 0)) continue;
					// const Float dist = sqrtf( d * d / e ) - r; // we're not using this.
					return true;
				}
			}
			if (stackPtr == 0) break; else node = stack[--stackPtr];
			continue;
		}
		BVHNode* child1 = &bvhNode[node->leftFirst], * child2 = &bvhNode[node->leftFirst + 1];
		bool hit1 = child1->Intersect( bmin, bmax ), hit2 = child2->Intersect( bmin, bmax );
		if (hit1 && hit2) stack[stackPtr++] = child2, node = child1;
		else if (hit1) node = child1; else if (hit2) node = child2;
		else { if (stackPtr == 0) break; node = stack[--stackPtr]; }
	}
	return false;
}

// Squared distance between point p and triangle abc. Ericson, Real-Time Collision Detection, 5.1.5.
template <typename V, typename F> static F tinybvh_point_tri_dist2( const V& p, const V& a, const V& b, const V& c )
{
	const V ab = b - a, ac = c - a, ap = p - a;
	const F d1 = tinybvh_dot( ab, ap ), d2 = tinybvh_dot( ac, ap );
	V q;
	if (d1 <= 0 && d2 <= 0) q = a; else
	{
		const V bp = p - b;
		const F d3 = tinybvh_dot( ab, bp ), d4 = tinybvh_dot( ac, bp );
		if (d3 >= 0 && d4 <= d3) q = b; else
		{
			const V cp = p - c;
			const F d5 = tinybvh_dot( ab, cp ), d6 = tinybvh_dot( ac, cp );
			const F vc = d1 * d4 - d3 * d2, vb = d5 * d2 - d1 * d6, va = d3 * d6 - d5 * d4;
			if (d6 >= 0 && d5 <= d6) q = c;
			else if (vc <= 0 && d1 >= 0 && d3 <= 0) { const F den = d1 - d3; q = a + ab * (den > 0 ? d1 / den : F( 0 )); }
			else if (vb <= 0 && d2 >= 0 && d6 <= 0) { const F den = d2 - d6; q = a + ac * (den > 0 ? d2 / den : F( 0 )); }
			else if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0)
			{
				const F den = (d4 - d3) + (d5 - d6);
				q = b + (c - b) * (den > 0 ? (d4 - d3) / den : F( 0 ));
			}
			else
			{
				const F den = va + vb + vc;
				if (den > 0) q = a + ab * (vb / den) + ac * (vc / den); else q = a; // degenerate: edges cover it
			}
		}
	}
	const V d = p - q;
	return tinybvh_dot( d, d );
}

// Squared distance between segments p0-p1 and q0-q1. Ericson, Real-Time Collision Detection, 5.1.9.
template <typename V, typename F> static F tinybvh_seg_seg_dist2( const V& p0, const V& p1, const V& q0, const V& q1 )
{
	const V d1 = p1 - p0, d2 = q1 - q0, w = p0 - q0;
	const F a = tinybvh_dot( d1, d1 ), e = tinybvh_dot( d2, d2 ), f = tinybvh_dot( d2, w );
	F s = 0, t = 0;
	if (a <= 0 && e <= 0) s = t = 0; else 
	if (a <= 0) t = tinybvh_clamp( f / e, F( 0 ), F( 1 ) ); else
	{
		const F c = tinybvh_dot( d1, w );
		if (e <= 0) s = tinybvh_clamp( -c / a, F( 0 ), F( 1 ) ); else
		{
			const F b = tinybvh_dot( d1, d2 ), den = a * e - b * b;
			s = den > 0 ? tinybvh_clamp( (b * f - c * e) / den, F( 0 ), F( 1 ) ) : F( 0 );
			t = (b * s + f) / e;
			if (t < 0) t = 0, s = tinybvh_clamp( -c / a, F( 0 ), F( 1 ) );
			else if (t > 1) t = 1, s = tinybvh_clamp( (b - c) / a, F( 0 ), F( 1 ) );
		}
	}
	const V d = (p0 + d1 * s) - (q0 + d2 * t);
	return tinybvh_dot( d, d );
}

TEMPLATED bool BVH<Float, Index>::IntersectCapsule( const Vec3& p0, const Vec3& p1, const Float r ) const
{
	const Vec3 bmin = tinybvh_min( p0, p1 ) - Vec3( r ), bmax = tinybvh_max( p0, p1 ) + Vec3( r );
	const Vec3 D = p1 - p0;
	const Float r2 = r * r;
	// per-axis reciprocals for the slab test; tiny components fall back to an interval overlap test
	const bool slabX = fabs( D.x ) > Float( 1e-20 ), slabY = fabs( D.y ) > Float( 1e-20 ), slabZ = fabs( D.z ) > Float( 1e-20 );
	const Vec3 rD( slabX ? 1 / D.x : 0, slabY ? 1 / D.y : 0, slabZ ? 1 / D.z : 0 );
	// conservative: segment vs node box grown by r
	auto overlaps = [&]( const BVHNode* n ) -> bool
		{
			if (!n->Intersect( bmin, bmax )) return false;
			const Vec3 lo = n->aabbMin - Vec3( r ), hi = n->aabbMax + Vec3( r );
			Float tmin = 0, tmax = 1, t1, t2;
			if (slabX)
				t1 = (lo.x - p0.x) * rD.x, t2 = (hi.x - p0.x) * rD.x,
				tmin = tinybvh_max( tmin, tinybvh_min( t1, t2 ) ), tmax = tinybvh_min( tmax, tinybvh_max( t1, t2 ) );
			if (slabY)
				t1 = (lo.y - p0.y) * rD.y, t2 = (hi.y - p0.y) * rD.y,
				tmin = tinybvh_max( tmin, tinybvh_min( t1, t2 ) ), tmax = tinybvh_min( tmax, tinybvh_max( t1, t2 ) );
			if (slabZ)
				t1 = (lo.z - p0.z) * rD.z, t2 = (hi.z - p0.z) * rD.z,
				tmin = tinybvh_max( tmin, tinybvh_min( t1, t2 ) ), tmax = tinybvh_min( tmax, tinybvh_max( t1, t2 ) );
			return tmin <= tmax;
		};
	BVHNode* node = &bvhNode[0], * stack[TINYBVH_STACK_SIZE];
	Index stackPtr = 0;
	while (1)
	{
		if (node->isLeaf())
		{
			for (Index i = 0; i < node->triCount; i++)
			{
				Index idx = primIdx[node->leftFirst + i];
				Vec3 a, b, c;
				if (!vertIdx) idx *= 3, a = verts[idx], b = verts[idx + 1], c = verts[idx + 2]; else
				{
					const Index i0 = vertIdx[idx * 3], i1 = vertIdx[idx * 3 + 1], i2 = vertIdx[idx * 3 + 2];
					a = verts[i0], b = verts[i1], c = verts[i2];
				}
				// reject if both endpoints are more than r away on the same side of the plane
				const Vec3 N = tinybvh_cross( b - a, c - a );
				const Float nn = tinybvh_dot( N, N ), s0 = tinybvh_dot( N, p0 - a ), s1 = tinybvh_dot( N, p1 - a );
				if (s0 * s1 > 0 && s0 * s0 > r2 * nn && s1 * s1 > r2 * nn) continue;
				// segment crosses the triangle
				if (s0 * s1 <= 0 && s0 != s1)
				{
					const Vec3 x = p0 + D * (s0 / (s0 - s1));
					if (tinybvh_dot( tinybvh_cross( b - a, x - a ), N ) >= 0 &&
						tinybvh_dot( tinybvh_cross( c - b, x - b ), N ) >= 0 &&
						tinybvh_dot( tinybvh_cross( a - c, x - c ), N ) >= 0) return true;
				}
				// otherwise the closest points involve a segment endpoint or a triangle edge
				if (tinybvh_point_tri_dist2<Vec3, Float>( p0, a, b, c ) <= r2) return true;
				if (tinybvh_point_tri_dist2<Vec3, Float>( p1, a, b, c ) <= r2) return true;
				if (tinybvh_seg_seg_dist2<Vec3, Float>( p0, p1, a, b ) <= r2) return true;
				if (tinybvh_seg_seg_dist2<Vec3, Float>( p0, p1, b, c ) <= r2) return true;
				if (tinybvh_seg_seg_dist2<Vec3, Float>( p0, p1, c, a ) <= r2) return true;
			}
			if (stackPtr == 0) break; else node = stack[--stackPtr];
			continue;
		}
		BVHNode* child1 = &bvhNode[node->leftFirst], * child2 = &bvhNode[node->leftFirst + 1];
		bool hit1 = overlaps( child1 ), hit2 = overlaps( child2 );
		if (hit1 && hit2) stack[stackPtr++] = child2, node = child1;
		else if (hit1) node = child1; else if (hit2) node = child2;
		else { if (stackPtr == 0) break; node = stack[--stackPtr]; }
	}
	return false;
}

// Slab test for the boxes of two siblings; sets dist1 / dist2 for the boxes the ray enters.
#define SLAB_TEST_TWO_BOXES( min1, max1, min2, max2 ) \
	Float tx1a = tinybvh_fma( posX ? (min1).x : (max1).x, ray.rD.x, -rox ); \
	Float ty1a = tinybvh_fma( posY ? (min1).y : (max1).y, ray.rD.y, -roy ); \
	Float tz1a = tinybvh_fma( posZ ? (min1).z : (max1).z, ray.rD.z, -roz ); \
	Float tx1b = tinybvh_fma( posX ? (min2).x : (max2).x, ray.rD.x, -rox ); \
	Float ty1b = tinybvh_fma( posY ? (min2).y : (max2).y, ray.rD.y, -roy ); \
	Float tz1b = tinybvh_fma( posZ ? (min2).z : (max2).z, ray.rD.z, -roz ); \
	Float tx2a = tinybvh_fma( posX ? (max1).x : (min1).x, ray.rD.x, -rox ); \
	Float ty2a = tinybvh_fma( posY ? (max1).y : (min1).y, ray.rD.y, -roy ); \
	Float tz2a = tinybvh_fma( posZ ? (max1).z : (min1).z, ray.rD.z, -roz ); \
	Float tx2b = tinybvh_fma( posX ? (max2).x : (min2).x, ray.rD.x, -rox ); \
	Float ty2b = tinybvh_fma( posY ? (max2).y : (min2).y, ray.rD.y, -roy ); \
	Float tz2b = tinybvh_fma( posZ ? (max2).z : (min2).z, ray.rD.z, -roz ); \
	Float tmina = tinybvh_max( tinybvh_max( tx1a, ty1a ), tinybvh_max( tz1a, Float( 0 ) ) ); \
	Float tminb = tinybvh_max( tinybvh_max( tx1b, ty1b ), tinybvh_max( tz1b, Float( 0 ) ) ); \
	Float tmaxa = tinybvh_min( tinybvh_min( tx2a, ty2a ), tinybvh_min( tz2a, ray.hit.t ) ); \
	Float tmaxb = tinybvh_min( tinybvh_min( tx2b, ty2b ), tinybvh_min( tz2b, ray.hit.t ) ); \
	if (tmaxa >= tmina) dist1 = tmina; \
	if (tmaxb >= tminb) dist2 = tminb;
#define SLAB_TEST_TWO_NODES SLAB_TEST_TWO_BOXES( child1->aabbMin, child1->aabbMax, child2->aabbMin, child2->aabbMax )

#define OCTANT_DISPATCH( kernel, ray ) \
	{ \
		const bool posX = ray.rD.x >= 0, posY = ray.rD.y >= 0, posZ = ray.rD.z >= 0; \
		if (posX) \
		{ \
			if (posY) return posZ ? kernel<true, true, true>( ray ) : kernel<true, true, false>( ray ); \
			return posZ ? kernel<true, false, true>( ray ) : kernel<true, false, false>( ray ); \
		} \
		if (posY) return posZ ? kernel<false, true, true>( ray ) : kernel<false, true, false>( ray ); \
		return posZ ? kernel<false, false, true>( ray ) : kernel<false, false, false>( ray ); \
	}

TEMPLATED int32_t BVH<Float, Index>::Intersect( Ray& ray ) const
{
	VALIDATE_RAY( ray );
#ifdef PARANOID
	BVH_FATAL_ERROR_IF( !isTLAS() && !verts && !customIntersect, "BVH::Intersect( .. ), no triangles and no customIntersect callback." );
#endif
	if (isTLAS()) OCTANT_DISPATCH( IntersectTLASOctant, ray )
	else OCTANT_DISPATCH( IntersectOctant, ray )
}

TEMPLATED PER_OCTANT int32_t BVH<Float, Index>::IntersectOctant( Ray& ray ) const
{
	BVHNode* node = &bvhNode[0], * stack[TINYBVH_STACK_SIZE];
	Index stackPtr = 0;
	Float cost = 0;
	const Float rox = ray.O.x * ray.rD.x;
	const Float roy = ray.O.y * ray.rD.y;
	const Float roz = ray.O.z * ray.rD.z;
#ifdef ENABLE_INDEXED_GEOMETRY
	static constexpr bool indexedEnabled = true;
#else
	static constexpr bool indexedEnabled = false;
#endif
#ifdef ENABLE_CUSTOM_GEOMETRY
	static constexpr bool customEnabled = true;
#else
	static constexpr bool customEnabled = false;
#endif
	while (1)
	{
		cost += c_trav;
		if (node->isLeaf()) ISUNLIKELY
		{
			// Performance note: if indexed primitives (ENABLE_INDEXED_GEOMETRY) and custom
			// geometry (ENABLE_CUSTOM_GEOMETRY) are both disabled, this leaf code reduces
			// to a regular loop over triangles. Otherwise, the extra flexibility comes at
			// a small performance cost.
			if (indexedEnabled && vertIdx != 0) for (Index i = 0; i < node->triCount; i++, cost += c_int)
			{
				const Index pi = primIdx[node->leftFirst + i];
				const Index i0 = vertIdx[pi * 3], i1 = vertIdx[pi * 3 + 1], i2 = vertIdx[pi * 3 + 2];
				IntersectTri( ray, pi, verts, i0, i1, i2 );
			}
			else if (customEnabled && customIntersect != 0) for (Index i = 0; i < node->triCount; i++, cost += c_int)
			{
				if ((*customIntersect)(ray, primIdx[node->leftFirst + i], customUserdata)) ray.SetHitPrim( ray.hit.prim );
			}
			else for (Index i = 0; i < node->triCount; i++, cost += c_int)
			{
				const Index pi = primIdx[node->leftFirst + i];
				IntersectTri( ray, pi, verts, pi * 3, pi * 3 + 1, pi * 3 + 2 );
			}
			if (stackPtr == 0) break; else node = stack[--stackPtr];
			continue;
		}
		BVHNode* child1 = &bvhNode[node->leftFirst], * child2 = &bvhNode[node->leftFirst + 1];
		Float dist1 = bvh_far<Float>, dist2 = bvh_far<Float>;
		SLAB_TEST_TWO_NODES;
		if (dist1 > dist2) { tinybvh_swap( dist1, dist2 ); tinybvh_swap( child1, child2 ); }
		if (dist1 == bvh_far<Float> /* missed both child nodes */)
		{
			if (stackPtr == 0) break; else node = stack[--stackPtr];
		}
		else /* hit at least one node */
		{
			node = child1; /* continue with the nearest */
			if (dist2 != bvh_far<Float>) stack[stackPtr++] = child2; /* push far child */
		}
	}
	return (int32_t)cost; // cast to not break interface.
}

// Trace a ray through a BLAS of any layout; the ray is in the BLAS' space.
TEMPLATED int32_t tinybvh_blas_intersect( const BVHBase<Float, Index>* blas, Ray<Float, Index>& ray )
{
	if (blas->layout == LAYOUT_BVH) return ((const BVH<Float, Index>*)blas)->Intersect( ray );
	if (blas->layout == LAYOUT_BVH_MOTION) return ((const BVH_Motion<Float, Index>*)blas)->Intersect( ray );
#ifdef ENABLE_VOXEL_SUPPORT
	if (blas->layout == LAYOUT_VOXELSET) return ((const VoxelSet*)blas)->Intersect( ray );
#endif
	if constexpr (bvh_traits<Float>::wide_layouts)
	{
		if (blas->layout == LAYOUT_BVH4_CPU) return ((const BVH4_CPU<Float, Index>*)blas)->Intersect( ray );
		if (blas->layout == LAYOUT_BVH8_SIMD) return ((const BVH8_CPU<Float, Index>*)blas)->Intersect( ray );
	}
	if constexpr (sizeof(Float) == 4)
	{
		if (blas->layout == LAYOUT_DOBB) return ((const BVH_DOBB<Float, Index>*)blas)->Intersect(ray);
	}
	assert( !"unsupported BLAS layout" );
	return 0;
}
TEMPLATED bool tinybvh_blas_occluded( const BVHBase<Float, Index>* blas, const Ray<Float, Index>& ray )
{
	if (blas->layout == LAYOUT_BVH) return ((const BVH<Float, Index>*)blas)->IsOccluded( ray );
	if (blas->layout == LAYOUT_BVH_MOTION) return ((const BVH_Motion<Float, Index>*)blas)->IsOccluded( ray );
#ifdef ENABLE_VOXEL_SUPPORT
	if (blas->layout == LAYOUT_VOXELSET) return ((const VoxelSet*)blas)->IsOccluded( ray );
#endif
	if constexpr (bvh_traits<Float>::wide_layouts)
	{
		if (blas->layout == LAYOUT_BVH4_CPU) return ((const BVH4_CPU<Float, Index>*)blas)->IsOccluded( ray );
		if (blas->layout == LAYOUT_BVH8_SIMD) return ((const BVH8_CPU<Float, Index>*)blas)->IsOccluded( ray );
	}
	if constexpr (sizeof(Float) == 4)
	{
		if (blas->layout == LAYOUT_DOBB) return ((const BVH_DOBB<Float, Index>*)blas)->IsOccluded(ray);
	}
	assert( !"unsupported BLAS layout" );
	return false;
}

TEMPLATED PER_OCTANT int32_t BVH<Float, Index>::IntersectTLASOctant( Ray& ray ) const
{
	BVHNode* node = &bvhNode[0], * stack[TINYBVH_STACK_SIZE];
	Index stackPtr = 0;
	Float cost = 0;
	Mat4 invAtTime; // the inverse transform of a moving instance, at the ray's time
	const Float rox = ray.O.x * ray.rD.x;
	const Float roy = ray.O.y * ray.rD.y;
	const Float roz = ray.O.z * ray.rD.z;
	while (1)
	{
		cost += c_trav;
		if (node->isLeaf()) ISUNLIKELY
		{
			Ray tmpRay;
			for (Index i = 0; i < node->triCount; i++)
			{
				// BLAS traversal
				const Index instIdx = primIdx[node->leftFirst + i];
				const BLASInstance& inst = instList[instIdx];
				// Check if the ray should intersect this BLAS Instance, otherwise skip it
				if (!(inst.mask & ray.mask)) continue;
				const BVHBase<Float, Index>* blas = blasList[inst.blasIdx];
				const Mat4& invT = inst.Moves() ? (invAtTime = inst.InvTransformAt( ray.time )) : inst.invTransform;
				if constexpr (bvh_traits<Float>::wide_layouts)
				{
					if (blas->layout == LAYOUT_BVH4_CPU || blas->layout == LAYOUT_BVH8_SIMD)
					{
						const Vec3 O = ray.O, D = ray.D, rD = ray.rD;
						const Index rayInstIdx = ray.instIdx;
						ray.O = tinybvh_transform_point( O, invT );
						ray.D = tinybvh_transform_vector( D, invT );
						ray.rD = tinybvh_rcp( ray.D );
						ray.instIdx = instIdx << bvh_inst_shift<Index>;
						cost += tinybvh_blas_intersect( blas, ray );
						ray.O = O, ray.D = D, ray.rD = rD, ray.instIdx = rayInstIdx;
						continue;
					}
				}
				// 1. Transform ray with the inverse of the instance transform
				tmpRay.O = tinybvh_transform_point( ray.O, invT );
				tmpRay.D = tinybvh_transform_vector( ray.D, invT );
				tmpRay.instIdx = instIdx << bvh_inst_shift<Index>;
				tmpRay.mask = ray.mask;
				tmpRay.hit = ray.hit;
				tmpRay.time = ray.time;
				tmpRay.rD = tinybvh_rcp( tmpRay.D );
				// 2. Traverse BLAS with the transformed ray. When all BLASses are of the same
				// layout this reduces to nearly zero cost for a small set of predictable branches.
				cost += tinybvh_blas_intersect( blas, tmpRay );
				// 3. Restore ray
				ray.hit = tmpRay.hit;
			}
			if (stackPtr == 0) break; else node = stack[--stackPtr];
			continue;
		}
		BVHNode* child1 = &bvhNode[node->leftFirst], * child2 = &bvhNode[node->leftFirst + 1];
		Float dist1 = bvh_far<Float>, dist2 = bvh_far<Float>;
		SLAB_TEST_TWO_NODES;
		if (dist1 > dist2) { tinybvh_swap( dist1, dist2 ); tinybvh_swap( child1, child2 ); }
		if (dist1 == bvh_far<Float> /* missed both child nodes */)
		{
			if (stackPtr == 0) break; else node = stack[--stackPtr];
		}
		else /* hit at least one node */
		{
			node = child1; /* continue with the nearest */
			if (dist2 != bvh_far<Float>) stack[stackPtr++] = child2; /* push far child */
		}
	}
	return (int32_t)cost;
}

TEMPLATED bool BVH<Float, Index>::IsOccluded( const Ray& ray ) const
{
	VALIDATE_RAY( ray );
#ifdef PARANOID
	BVH_FATAL_ERROR_IF( !isTLAS() && !verts && !customIsOccluded, "BVH::IsOccluded( .. ), no triangles and no customIsOccluded callback." );
#endif
	if (isTLAS()) OCTANT_DISPATCH( IsOccludedTLASOctant, ray )
	else OCTANT_DISPATCH( IsOccludedOctant, ray )
}

TEMPLATED PER_OCTANT bool BVH<Float, Index>::IsOccludedOctant( const Ray& ray ) const
{
	BVHNode* node = &bvhNode[0], * stack[TINYBVH_STACK_SIZE];
	Index stackPtr = 0;
	const Float rox = ray.O.x * ray.rD.x;
	const Float roy = ray.O.y * ray.rD.y;
	const Float roz = ray.O.z * ray.rD.z;
#ifdef ENABLE_INDEXED_GEOMETRY
	static constexpr bool indexedEnabled = true;
#else
	static constexpr bool indexedEnabled = false;
#endif
#ifdef ENABLE_CUSTOM_GEOMETRY
	static constexpr bool customEnabled = true;
#else
	static constexpr bool customEnabled = false;
#endif
	while (1)
	{
		if (node->isLeaf()) ISUNLIKELY
		{
			if (indexedEnabled && vertIdx != 0) for (Index i = 0; i < node->triCount; i++)
			{
				const Index pi = primIdx[node->leftFirst + i], vi0 = pi * 3;
				const Index i0 = vertIdx[vi0], i1 = vertIdx[vi0 + 1], i2 = vertIdx[vi0 + 2];
				if (TriOccludes( ray, verts, pi, i0, i1, i2 )) return true;
			}
			else if (customEnabled && customIsOccluded != 0)
			{
				for (Index i = 0; i < node->triCount; i++)
					if ((*customIsOccluded)(ray, primIdx[node->leftFirst + i], customUserdata)) return true;
			}
			else for (Index i = 0; i < node->triCount; i++)
			{
				const Index pi = primIdx[node->leftFirst + i], vi0 = pi * 3;
				if (TriOccludes( ray, verts, pi, vi0, vi0 + 1, vi0 + 2 )) return true;
			}
			if (stackPtr == 0) break; else node = stack[--stackPtr];
			continue;
		}
		BVHNode* child1 = &bvhNode[node->leftFirst];
		BVHNode* child2 = &bvhNode[node->leftFirst + 1];
		Float dist1 = bvh_far<Float>, dist2 = bvh_far<Float>;
		SLAB_TEST_TWO_NODES;
		if (dist1 > dist2) { tinybvh_swap( dist1, dist2 ); tinybvh_swap( child1, child2 ); }
		if (dist1 == bvh_far<Float> /* missed both child nodes */)
		{
			if (stackPtr == 0) break; else node = stack[--stackPtr];
		}
		else /* hit at least one node */
		{
			node = child1; /* continue with the nearest */
			if (dist2 != bvh_far<Float>) stack[stackPtr++] = child2; /* push far child */
		}
	}
	return false;
}

TEMPLATED PER_OCTANT bool BVH<Float, Index>::IsOccludedTLASOctant( const Ray& ray ) const
{
	BVHNode* node = &bvhNode[0], * stack[TINYBVH_STACK_SIZE];
	Index stackPtr = 0;
	Ray tmpRay;
	Mat4 invAtTime; // the inverse transform of a moving instance, at the ray's time
	const Float rox = ray.O.x * ray.rD.x;
	const Float roy = ray.O.y * ray.rD.y;
	const Float roz = ray.O.z * ray.rD.z;
	while (1)
	{
		if (node->isLeaf()) ISUNLIKELY
		{
			for (Index i = 0; i < node->triCount; i++)
			{
				// BLAS traversal
				const Index instIdx = primIdx[node->leftFirst + i];
				BLASInstance& inst = instList[instIdx];
				// Check if the ray should intersect this BLAS Instance, otherwise skip it
				if (!(inst.mask & ray.mask)) continue;
				const BVHBase<Float, Index>* blas = blasList[inst.blasIdx];
				const Mat4& invT = inst.Moves() ? (invAtTime = inst.InvTransformAt( ray.time )) : inst.invTransform;
				// 1. Transform ray with the inverse of the instance transform
				tmpRay.O = tinybvh_transform_point( ray.O, invT );
				tmpRay.D = tinybvh_transform_vector( ray.D, invT );
				tmpRay.instIdx = instIdx << bvh_inst_shift<Index>;
				tmpRay.mask = ray.mask;
				tmpRay.hit = ray.hit;
				tmpRay.time = ray.time;
				tmpRay.rD = tinybvh_rcp( tmpRay.D );
				// 2. Traverse BLAS with the transformed ray
				if (tinybvh_blas_occluded( blas, tmpRay )) return true;
			}
			if (stackPtr == 0) break; else node = stack[--stackPtr];
			continue;
		}
		BVHNode* child1 = &bvhNode[node->leftFirst], * child2 = &bvhNode[node->leftFirst + 1];
		Float dist1 = bvh_far<Float>, dist2 = bvh_far<Float>;
		SLAB_TEST_TWO_NODES;
		if (dist1 > dist2) { tinybvh_swap( dist1, dist2 ); tinybvh_swap( child1, child2 ); }
		if (dist1 == bvh_far<Float> /* missed both child nodes */)
		{
			if (stackPtr == 0) break; else node = stack[--stackPtr];
		}
		else /* hit at least one node */
		{
			node = child1; /* continue with the nearest */
			if (dist2 != bvh_far<Float>) stack[stackPtr++] = child2; /* push far child */
		}
	}
	return false;
}

TEMPLATED Index BVH<Float, Index>::NodeCount() const
{
	Index retVal = 0, nodeIdx = 0, stack[TINYBVH_STACK_SIZE * 2], stackPtr = 0;
	while (1)
	{
		const BVHNode& n = bvhNode[nodeIdx];
		retVal++;
		if (n.isLeaf()) { if (stackPtr == 0) break; else nodeIdx = stack[--stackPtr]; continue; }
		BVH_FATAL_ERROR_IF( stackPtr == TINYBVH_STACK_SIZE * 2, "BVH::NodeCount(), tree too deep." );
		nodeIdx = n.leftFirst, stack[stackPtr++] = n.leftFirst + 1;
	}
	return retVal;
}

TEMPLATED Index BVH<Float, Index>::LeafCount() const
{
	Index retVal = 0, nodeIdx = 0, stack[TINYBVH_STACK_SIZE * 2], stackPtr = 0;
	while (1)
	{
		const BVHNode& n = bvhNode[nodeIdx];
		if (n.isLeaf()) { retVal++; if (stackPtr == 0) break; else nodeIdx = stack[--stackPtr]; continue; }
		BVH_FATAL_ERROR_IF( stackPtr == TINYBVH_STACK_SIZE * 2, "BVH::LeafCount(), tree too deep." );
		nodeIdx = n.leftFirst, stack[stackPtr++] = n.leftFirst + 1;
	}
	return retVal;
}

TEMPLATED uint32_t BVH<Float, Index>::Depth() const
{
	BVH_FATAL_ERROR_IF( bvhNode == 0, "BVH::Depth(), bvhNode == 0." );
	uint32_t retVal = 0, depth = 0, depthStack[TINYBVH_STACK_SIZE];
	Index nodeIdx = 0, stack[TINYBVH_STACK_SIZE], stackPtr = 0;
	while (1)
	{
		const BVHNode& n = bvhNode[nodeIdx];
		if (n.isLeaf())
		{
			if (depth > retVal) retVal = depth;
			if (stackPtr == 0) break;
			stackPtr--, nodeIdx = stack[stackPtr], depth = depthStack[stackPtr];
		}
		else
		{
			BVH_FATAL_ERROR_IF( stackPtr == TINYBVH_STACK_SIZE, "BVH::Depth(), tree too deep." );
			stack[stackPtr] = n.leftFirst + 1, depthStack[stackPtr++] = ++depth;
			nodeIdx = n.leftFirst;
		}
	}
	return retVal;
}

// Compact: Reduce the size of a BVH by removing any unused nodes.
// This is useful after an SBVH build or multi-threaded build, but also after calling MergeLeafs.
// Some operations, such as Refit, *require* a compacted tree to work correctly.
TEMPLATED void BVH<Float, Index>::Compact()
{
	BVH_FATAL_ERROR_IF( bvhNode == 0, "BVH::Compact(), bvhNode == 0." );
	orderedNodes = true; // depth-first, below; a single leaf is ordered too.
	if (bvhNode[0].isLeaf()) return; // nothing to compact.
	BVHNode* tmpNodes = (BVHNode*)AlignedAlloc( sizeof( BVHNode ) * allocatedNodes /* do *not* trim */ );
	// don't trim primIdx either: a rebuild that fits allocatedNodes reuses it (see BVH::fragment).
	Index* idx = (Index*)AlignedAlloc( sizeof( Index ) * tinybvh_max( idxCount, allocatedNodes / 2 ) );
	memcpy( tmpNodes, bvhNode, 2 * sizeof( BVHNode ) );
	Index nodePtr = 2, idxPtr = 0;
	auto none = []( Index, Index&, Index& ) {};
	const uint32_t tasks = TaskCount( PoolAvailable() && usedNodes >= (Index)MT_CONVERT_MIN_NODES, usedNodes, MT_CONVERT_TASK_NODES, MT_CONVERT_MAX_TASKS );
	const uint32_t target = tasks * 64, cap = 2 * target; // many subtrees per task, as they differ in size
	Index* sub = tasks > 1 ? (Index*)AlignedAlloc( (size_t)cap * 5 * sizeof( Index ) ) : 0;
	uint32_t count = 0, depth = 0;
	if (sub) count = CollectSubtreeRoots( target, sub, depth );
	if (count < 2) CompactWalk<true, false>( tmpNodes, idx, 0, nodePtr, idxPtr, 0, none );
	else
	{
		// per subtree: its root (source index), its size in nodes and primitives (a walk that writes
		// nothing counts), then where it goes: its root's new index, its first node and primitive.
		Index* nodes = sub + cap, * prims = nodes + cap, * firstNode = prims + cap, * firstIdx = firstNode + cap;
		ParallelFor( true, count, [&]( uint32_t k ) { nodes[k] = prims[k] = 0, CompactWalk<false, false>( 0, 0, sub[k], nodes[k], prims[k], 0, none ); } );
		uint32_t k = 0; // the walk meets the subtree roots in the order CollectSubtreeRoots listed them
		CompactWalk<true, true>( tmpNodes, idx, 0, nodePtr, idxPtr, depth, [&]( Index at, Index& n, Index& i )
		{
			sub[k] = at, firstNode[k] = n, firstIdx[k] = i;
			n += nodes[k], i += prims[k++];
		} );
		ParallelFor( true, count, [&]( uint32_t k ) { CompactWalk<true, false>( tmpNodes, idx, sub[k], firstNode[k], firstIdx[k], 0, none ); } );
	}
	if (sub) AlignedFree( sub );
	AlignedFree( bvhNode );
	AlignedFree( primIdx );
	newNodePtr = usedNodes = nodePtr, bvhNode = tmpNodes, primIdx = idx;
	idxCount = idxPtr; // the entries the leaves reference; any beyond were never written.
	hasHoles = false; // the relocated node list is contiguous.
}

// CompactWalk: Compact's depth-first walk from 'node', appending its descendants to dst from nodePtr
// on, and its primitives to idx from idxPtr on. With COPY, 'node' is in dst already, with its source
// child index; without, the walk reads the source and writes nothing, which counts. With STOP, an
// interior node at stopDepth is not entered: atStop( node, nodePtr, idxPtr ) gets it, with the two
// counters where it goes. The counters are kept in locals: as references into arrays, every write
// to idx could change them, for all the compiler knows.
TEMPLATED template <bool COPY, bool STOP, typename F> void BVH<Float, Index>::CompactWalk( BVHNode* dst, Index* idx, Index node, Index& nodePtr, Index& idxPtr, const uint32_t stopDepth, F&& atStop ) const
{
	Index stack[TINYBVH_STACK_SIZE], stackPtr = 0, np = nodePtr, ip = idxPtr;
	uint32_t depthStack[STOP ? TINYBVH_STACK_SIZE : 1], depth = 0;
	while (1)
	{
		const BVHNode& n = COPY ? dst[node] : bvhNode[node];
		if (n.isLeaf() || (STOP && depth == stopDepth))
		{
			if (!n.isLeaf()) atStop( node, np, ip );
			else if constexpr (!COPY) ip += n.triCount;
		else
		{
				const Index first = n.leftFirst;
				dst[node].leftFirst = ip;
				for (Index i = 0; i < n.triCount; i++) idx[ip++] = primIdx[first + i];
	}
			if (!stackPtr) break;
			node = stack[--stackPtr];
			if constexpr (STOP) depth = depthStack[stackPtr];
			continue;
		}
			BVH_FATAL_ERROR_IF( stackPtr == TINYBVH_STACK_SIZE, "BVH::Compact(), stack overflow; the tree is too deep." );
		Index left = n.leftFirst;
		if constexpr (COPY) dst[np] = bvhNode[left], dst[np + 1] = bvhNode[left + 1], dst[node].leftFirst = left = np;
		if constexpr (STOP) depthStack[stackPtr] = ++depth;
		stack[stackPtr++] = left + 1, node = left, np += 2;
		}
	nodePtr = np, idxPtr = ip;
}

// CollectSubtreeRoots: subtrees to spread work over the pool: the interior nodes at the first depth
// that has at least 'target' of them, in the order of Compact's walk; 'roots' must hold 2 * target
// entries. A depth holds at most twice the interior nodes of the one above, so the search starts
// where 'target' fits, and gives up where the tree stops widening, or at depth 24. Returns how many,
// and their depth; fewer than 2 means the tree is too narrow to split this way.
TEMPLATED uint32_t BVH<Float, Index>::CollectSubtreeRoots( const uint32_t target, Index* roots, uint32_t& depth ) const
{
	uint32_t count = 0, previous = 0;
	for (depth = 1; (1u << depth) < target; depth++);
	for (; depth <= 24; depth++, previous = count)
		{
		Index n = 0, i = 0;
		count = 0;
		CompactWalk<false, true>( 0, 0, 0, n, i, depth, [&]( Index node, Index&, Index& ) { if (count < 2 * target) roots[count++] = node; } );
		if (count >= target || count <= previous) break;
	}
	return count;
}

// BVH_Verbose implementation
// ----------------------------------------------------------------------------

TEMPLATED BVH_Verbose<Float, Index>::BVH_Verbose( BVH_Verbose&& other ) noexcept
{
	*this = other;
	// bvhNode is the only buffer we own; verts / fragment / primIdx are borrowed
	// from the source BVH, so clearing them just stops 'other' referencing them.
	other.bvhNode = 0, other.fragment = 0, other.primIdx = 0;
	other.allocatedNodes = other.usedNodes = 0;
}

// move assignment: release what we hold, then take over 'other'.
TEMPLATED BVH_Verbose<Float, Index>& BVH_Verbose<Float, Index>::operator=( BVH_Verbose&& other ) noexcept
{
	if (this != &other) this->~BVH_Verbose(), new (this) BVH_Verbose( tinybvh_move( other ) );
	return *this;
}

TEMPLATED BVH_Verbose<Float, Index>::~BVH_Verbose()
{
	AlignedFree( bvhNode );
}

TEMPLATED void BVH_Verbose<Float, Index>::ConvertFrom( const BVH& original, bool /* unused here */ )
{
	// allocate space
	Index spaceNeeded = original.triCount * (original.isRefittable() ? 2 : 3);
	CopyBasePropertiesFrom( original );
	if (allocatedNodes < spaceNeeded)
	{
		AlignedFree( bvhNode );
		bvhNode = (BVHNode*)AlignedAlloc( sizeof( BVHNode ) * spaceNeeded );
		allocatedNodes = spaceNeeded;
	}
	memset( bvhNode, 0, sizeof( BVHNode ) * spaceNeeded );
	this->verts = original.verts;
	this->fragment = original.fragment;
	this->primIdx = original.primIdx;
	bvhNode[0].parent = (Index)-1; // root sentinel
	Index nodeIdx = 0, parent = (Index)-1, stack[2 * TINYBVH_STACK_SIZE], stackPtr = 0;
	while (1)
	{
		const typename BVH::BVHNode& orig = original.bvhNode[nodeIdx];
		bvhNode[nodeIdx].aabbMin = orig.aabbMin, bvhNode[nodeIdx].aabbMax = orig.aabbMax;
		bvhNode[nodeIdx].triCount = orig.triCount, bvhNode[nodeIdx].parent = parent;
		if (orig.isLeaf())
		{
			bvhNode[nodeIdx].firstTri = orig.leftFirst;
			if (stackPtr == 0) break;
			nodeIdx = stack[--stackPtr];
			parent = stack[--stackPtr];
		}
		else
		{
			bvhNode[nodeIdx].left = orig.leftFirst;
			bvhNode[nodeIdx].right = orig.leftFirst + 1;
			BVH_FATAL_ERROR_IF( stackPtr == 2 * TINYBVH_STACK_SIZE, "BVH_Verbose::ConvertFrom( .. ), tree too deep." );
			stack[stackPtr++] = nodeIdx;
			stack[stackPtr++] = orig.leftFirst + 1;
			parent = nodeIdx;
			nodeIdx = orig.leftFirst;
		}
	}
	usedNodes = original.usedNodes;
}

TEMPLATED int32_t BVH_Verbose<Float, Index>::NodeCount() const
{
	Index retVal = 0, nodeIdx = 0, stack[TINYBVH_STACK_SIZE * 2], stackPtr = 0;
	while (1)
	{
		const BVHNode& n = bvhNode[nodeIdx];
		retVal++;
		if (n.isLeaf()) { if (stackPtr == 0) break; else nodeIdx = stack[--stackPtr]; continue; }
		BVH_FATAL_ERROR_IF( stackPtr == TINYBVH_STACK_SIZE * 2, "BVH_Verbose::NodeCount(), tree too deep." );
		nodeIdx = n.left, stack[stackPtr++] = n.right;
	}
	return (int32_t)retVal;
}

TEMPLATED Float BVH_Verbose<Float, Index>::SAHCost( const Index nodeIdx ) const
{
	const BVHNode& n = bvhNode[nodeIdx];
	const Float SAn = SA( n.aabbMin, n.aabbMax );
	if (n.isLeaf()) return c_int * SAn * n.triCount;
	Float cost = c_trav * SAn + SAHCost( n.left ) + SAHCost( n.right );
	return nodeIdx == 0 ? (cost / SAn) : cost;
}

TEMPLATED void BVH_Verbose<Float, Index>::Refit( const Index nodeIdx, bool skipLeafs )
{
	BVH_FATAL_ERROR_IF( !refittable && !skipLeafs, "BVH_Verbose::Refit( .. ), refitting an SBVH." );
	BVH_FATAL_ERROR_IF( bvhNode == 0, "BVH_Verbose::Refit( .. ), bvhNode == 0." );
	BVH_FATAL_ERROR_IF( bvhOverIndices && !skipLeafs, "BVH_Verbose::Refit( .. ), bvh used indexed tris." );
	BVHNode& node = bvhNode[nodeIdx];
	if (node.isLeaf()) // leaf: adjust to current triangle vertex positions
	{
		if (skipLeafs) return;
		Vec3 bmin( bvh_far<Float> ), bmax( -bvh_far<Float> );
		for (Index first = node.firstTri, j = 0; j < node.triCount; j++)
		{
			const Index vertIdx = primIdx[first + j] * 3;
			const Vec3 v0 = verts[vertIdx];
			const Vec3 v1 = verts[vertIdx + 1];
			const Vec3 v2 = verts[vertIdx + 2];
			bmin = tinybvh_min( bmin, v0 ), bmax = tinybvh_max( bmax, v0 );
			bmin = tinybvh_min( bmin, v1 ), bmax = tinybvh_max( bmax, v1 );
			bmin = tinybvh_min( bmin, v2 ), bmax = tinybvh_max( bmax, v2 );
		}
		node.aabbMin = bmin, node.aabbMax = bmax;
	}
	else
	{
		Refit( node.left, skipLeafs );
		Refit( node.right, skipLeafs );
		node.aabbMin = tinybvh_min( bvhNode[node.left].aabbMin, bvhNode[node.right].aabbMin );
		node.aabbMax = tinybvh_max( bvhNode[node.left].aabbMax, bvhNode[node.right].aabbMax );
	}
	if (nodeIdx == 0) aabbMin = node.aabbMin, aabbMax = node.aabbMax;
}

TEMPLATED void BVH_Verbose<Float, Index>::CheckFit( const Index nodeIdx, bool skipLeafs )
{
	BVHNode& node = bvhNode[nodeIdx];
	Vec3 bmin( bvh_far<Float> ), bmax( -bvh_far<Float> );
	if (node.isLeaf()) // leaf: adjust to current triangle vertex positions
	{
		if (skipLeafs) return;
		for (Index first = node.firstTri, j = 0; j < node.triCount; j++)
		{
			const Index vertIdx = primIdx[first + j] * 3;
			const Vec3 v0 = verts[vertIdx];
			const Vec3 v1 = verts[vertIdx + 1];
			const Vec3 v2 = verts[vertIdx + 2];
			bmin = tinybvh_min( bmin, v0 ), bmax = tinybvh_max( bmax, v0 );
			bmin = tinybvh_min( bmin, v1 ), bmax = tinybvh_max( bmax, v1 );
			bmin = tinybvh_min( bmin, v2 ), bmax = tinybvh_max( bmax, v2 );
		}
	}
	else
	{
		CheckFit( node.left, skipLeafs );
		CheckFit( node.right, skipLeafs );
		bmin = tinybvh_min( bvhNode[node.left].aabbMin, bvhNode[node.right].aabbMin );
		bmax = tinybvh_max( bvhNode[node.left].aabbMax, bvhNode[node.right].aabbMax );
	}
}

TEMPLATED void BVH_Verbose<Float, Index>::Compact()
{
	BVH_FATAL_ERROR_IF( bvhNode == 0, "BVH_Verbose::Compact(), bvhNode == 0." );
	if (bvhNode[0].isLeaf()) return; // nothing to compact.
	hasHoles = false; // by definition: the sweep below only copies reachable nodes.
	const Index capacity = usedNodes;
	BVHNode* tmp = (BVHNode*)AlignedAlloc( sizeof( BVHNode ) * capacity );
	memcpy( tmp, bvhNode, 2 * sizeof( BVHNode ) );
	Index newNodePtr = 2, nodeIdx = 0, stack[TINYBVH_STACK_SIZE], stackPtr = 0;
	while (1)
	{
		BVHNode& node = tmp[nodeIdx];
		const BVHNode& left = bvhNode[node.left];
		const BVHNode& right = bvhNode[node.right];
		const Index todo1 = newNodePtr, todo2 = newNodePtr + 1;
		tmp[todo1] = left, tmp[todo2] = right;
		tmp[todo1].parent = tmp[todo2].parent = nodeIdx;
		node.left = todo1, node.right = todo2, newNodePtr += 2;
		if (!left.isLeaf())
		{
			if (!right.isLeaf())
			{
				BVH_FATAL_ERROR_IF( stackPtr == TINYBVH_STACK_SIZE, "BVH_Verbose::Compact(), stack overflow." );
				stack[stackPtr++] = todo2;
			}
			nodeIdx = todo1;
			continue;
		}
		if (!right.isLeaf()) { nodeIdx = todo2; continue; }
		if (!stackPtr) break;
		nodeIdx = stack[--stackPtr];
	}
	usedNodes = newNodePtr;
	AlignedFree( bvhNode );
	bvhNode = tmp, allocatedNodes = capacity;
	hasHoles = false; // the relocated node list is contiguous again.
}

TEMPLATED void BVH_Verbose<Float, Index>::SortIndices()
{
	// create a new primIdx array which has the primitive indices sorted by depth-first traversal order.
	if (bvhNode == 0 || idxCount == 0) return;
	Index* tmp = (Index*)AlignedAlloc( idxCount * sizeof( Index ) );
	Index* stack = (Index*)AlignedAlloc( usedNodes * sizeof( Index ) );
	Index nodeIdx = 0, stackPtr = 0, nextIdx = 0;
	while (1)
	{
		BVHNode& node = bvhNode[nodeIdx];
		if (node.isLeaf())
		{
			const Index tmpFirst = nextIdx;
			for (Index i = 0; i < node.triCount; i++) tmp[nextIdx++] = primIdx[node.firstTri + i];
			node.firstTri = tmpFirst;
			if (stackPtr == 0) break; else nodeIdx = stack[--stackPtr];
			continue;
		}
		nodeIdx = node.left;
		stack[stackPtr++] = node.right;
	}
	memcpy( primIdx, tmp, nextIdx * sizeof( Index ) );
	AlignedFree( stack );
	AlignedFree( tmp );
}

// Optimize: parallel insertion-based optimization, after Meister & Bittner, "Parallel
// Reinsertion for Bounding Volume Hierarchy Optimization", EG 2018.
TEMPLATED void BVH_Verbose<Float, Index>::Optimize( const uint32_t iterations, uint32_t mu, const Float epsilon )
{
	BVH_FATAL_ERROR_IF( bvhNode == 0, "BVH_Verbose::Optimize( .. ), bvhNode == 0." );
	if (iterations == 0 || usedNodes < 6 || bvhNode[0].isLeaf()) return;
	Compact();
	memset( (void*)&bvhNode[1], 0, sizeof( BVHNode ) ), bvhNode[1].parent = (Index)-1;
	const Index nodeCount = usedNodes;
	Float* decrease = (Float*)AlignedAlloc( nodeCount * sizeof( Float ) );
	Index* outNode = (Index*)AlignedAlloc( nodeCount * sizeof( Index ) );
	std::atomic<uint64_t>* lock = (std::atomic<uint64_t>*)AlignedAlloc( nodeCount * sizeof( std::atomic<uint64_t> ) );
	std::atomic<Index>* arrived = (std::atomic<Index>*)AlignedAlloc( nodeCount * sizeof( std::atomic<Index> ) );
	uint8_t* moving = (uint8_t*)AlignedAlloc( nodeCount );
	Index* jump = (Index*)AlignedAlloc( nodeCount * sizeof( Index ) );
	Index* winner = (Index*)AlignedAlloc( nodeCount * sizeof( Index ) ); // per slice, from its first index
	memset( moving, 0, nodeCount );
	Index* leafList = (Index*)AlignedAlloc( nodeCount * sizeof( Index ) );
	Index leafCount = 0;
	for (Index i = 0; i < nodeCount; i++) if (bvhNode[i].isLeaf()) leafList[leafCount++] = i;
	for (Index i = 0; i < nodeCount; i++) new (lock + i) std::atomic<uint64_t>( 0 ), new (arrived + i) std::atomic<Index>( 0 );
	const bool threads = PoolAvailable();
	// Tasks are sized by the work in them, not by the node count: a round is only milliseconds,
	// and at 512 slices each task was microseconds of work with a queue push and a wake behind
	// it. TaskCount also collapses to 1 when the pool is unavailable.
	const uint32_t tasks = TaskCount( threads, nodeCount, OPTIMIZE_NODES_PER_TASK, OPTIMIZE_TASKS );
	const uint32_t leafTasks = TaskCount( threads, leafCount, OPTIMIZE_NODES_PER_TASK, OPTIMIZE_TASKS );
	double* partial = (double*)AlignedAlloc( tasks * sizeof( double ) );
	Index* winners = (Index*)AlignedAlloc( tasks * sizeof( Index ) );
	const Float rootArea = bvhNode[0].SA(), minGain = Float( 1e-6 ) * rootArea;
	if (mu == 0) mu = 1;
	// The cost of the tree as the previous round left it, summed by the search pass rather than
	// by a separate serial walk: it rides along for free, and the schedule only needs to compare
	// one round against the last.
	Float prevCost = 0; // round 0 has nothing to compare against
	for (uint32_t iter = 0; iter < iterations; iter++)
	{
		// 1. search, and claim: every selected node looks for the position that would gain the
		// most, then stakes the six nodes whose topology the move would change. Six nodes per
		// move - the input, its sibling, parent and grandparent, the output and its parent - each
		// taken by atomic maximum on (decrease, index), so the most valuable move wins and the
		// losers stand down. A claim only needs this node's own search, so the two fuse.
		ParallelFor( threads, tasks, [&]( const uint32_t t )
		{
			double sum = 0;
			for (Index i = SliceStart( nodeCount, t, tasks ), e = SliceStart( nodeCount, t + 1, tasks ); i < e; i++)
			{
				const BVHNode& n = bvhNode[i];
				sum += (double)(n.isLeaf() ? (c_int * (Float)n.triCount) : c_trav) * (double)n.SA();
				decrease[i] = 0, outNode[i] = 0;
				if (i % mu != iter % mu) continue; // sparse search: round-robin over the nodes
				OptimizeSearch( i, minGain, decrease[i], outNode[i] );
				if (!(decrease[i] > 0)) continue;
				Index node[6];
				const uint32_t n6 = OptimizeNodes( i, outNode[i], node );
				if (n6 == 0) { decrease[i] = 0; continue; }
				// positive floats compare the same as their bit patterns, so a single atomic max
				// on (decrease, index) picks the better move and breaks ties on the index.
				const float gain = (float)decrease[i];
				uint32_t bits;
				memcpy( &bits, &gain, 4 );
				const uint64_t claim = ((uint64_t)bits << 32) | (uint64_t)i;
				for (uint32_t k = 0; k < 6; k++)
				{
					uint64_t held = lock[node[k]].load( std::memory_order_relaxed );
					while (held < claim && !lock[node[k]].compare_exchange_weak( held, claim,
						std::memory_order_relaxed, std::memory_order_relaxed )) { /* retry */
					}
				}
			}
			partial[t] = sum;
		} );
		// 2. verify: a move proceeds only if it holds every node it needs. Separate from the move
		// below, which rewrites the pointers this reads.
		ParallelFor( threads, tasks, [&]( const uint32_t t )
		{
			const Index first = SliceStart( nodeCount, t, tasks );
			Index count = 0;
			for (Index i = first, e = SliceStart( nodeCount, t + 1, tasks ); i < e; i++)
			{
				if (!(decrease[i] > 0)) continue;
				Index node[6];
				const uint32_t n6 = OptimizeNodes( i, outNode[i], node );
				for (uint32_t k = 0; k < n6; k++) if ((lock[node[k]].load( std::memory_order_relaxed ) & 0xffffffffu) != i)
				{
					decrease[i] = 0;
					break;
				}
				if (decrease[i] > 0) moving[i] = 1, winner[first + count++] = i;
			}
			winners[t] = count;
		} );
		// 2b. disjoint claims do not stop winners from each landing inside a subtree another one moves
		// away, which closes a loop off from the root. After the moves, a winner sits below the
		// nearest winner above its output, so a loop in that chain is a loop in the tree; one move
		// per loop, the cheapest, stands down. Loops are rare, so the repeat after a drop almost
		// never runs.
		for (bool dropped = true; dropped; )
		{
			ParallelFor( threads, tasks, [&]( const uint32_t t )
			{
				const Index* list = winner + SliceStart( nodeCount, t, tasks );
				for (Index k = 0; k < winners[t]; k++) if (moving[list[k]])
				{
					const Index i = list[k];
					Index w = bvhNode[outNode[i]].parent;
					while (w != (Index)-1 && !moving[w]) w = bvhNode[w].parent;
					jump[i] = w;
				}
			} );
			dropped = false; // moving: 1 = winner, 2 = on this walk, 3 = walked
			for (uint32_t t = 0; t < tasks; t++) for (Index k = 0, *list = winner + SliceStart( nodeCount, t, tasks ); k < winners[t]; k++)
			{
				const Index i = list[k];
				if (moving[i] != 1) continue;
				Index x = i, d = (Index)-1;
				while (x != (Index)-1 && moving[x] == 1) moving[x] = 2, x = jump[x];
				if (x != (Index)-1 && moving[x] == 2)
				{
					d = x;
					for (Index y = jump[x]; y != x; y = jump[y]) if (decrease[y] < decrease[d]) d = y;
				}
				for (Index y = i; y != (Index)-1 && moving[y] == 2; y = jump[y]) moving[y] = 3;
				if (d != (Index)-1) decrease[d] = 0, moving[d] = 0, dropped = true;
			}
			if (dropped) for (uint32_t t = 0; t < tasks; t++) for (Index k = 0, *list = winner + SliceStart( nodeCount, t, tasks ); k < winners[t]; k++)
				if (moving[list[k]]) moving[list[k]] = 1;
		}
		// 3. move, and clear the claims for the next round: the winners are disjoint in the six
		// nodes they touch, so they can run at once, and nothing reads the locks any more.
		ParallelFor( threads, tasks, [&]( const uint32_t t )
		{
			for (Index i = SliceStart( nodeCount, t, tasks ), e = SliceStart( nodeCount, t + 1, tasks ); i < e; i++)
			{
				if (decrease[i] > 0) OptimizeReinsert( i, outNode[i] );
				lock[i].store( 0, std::memory_order_relaxed ), arrived[i].store( 0, std::memory_order_relaxed ), moving[i] = 0;
			}
		} );
		// 4. refit, bottom-up: a thread climbing from a leaf stops at the first node it reaches
		// alone and the second arrival carries on, so every box is built from finished children.
		ParallelFor( threads, leafTasks, [&]( const uint32_t t )
		{
			for (Index j = SliceStart( leafCount, t, leafTasks ), e = SliceStart( leafCount, t + 1, leafTasks ); j < e; j++)
			{
				Index node = bvhNode[leafList[j]].parent;
				while (node != (Index)-1)
				{
					if (arrived[node].fetch_add( 1, std::memory_order_acq_rel ) == 0) break;
					BVHNode& n = bvhNode[node];
					n.aabbMin = tinybvh_min( bvhNode[n.left].aabbMin, bvhNode[n.right].aabbMin );
					n.aabbMax = tinybvh_max( bvhNode[n.left].aabbMax, bvhNode[n.right].aabbMax );
					if (node == 0) break;
					node = n.parent;
				}
			}
		} );
		// 5. schedule: once a round stops paying, search denser; at the densest, stop. The cost
		// here is the one the search pass summed, so it lags the tree by one round - which is all
		// a comparison against the previous round needs.
		double sum = 0;
		for (uint32_t t = 0; t < tasks; t++) sum += partial[t];
		const Float newCost = rootArea > 0 ? (Float)(sum / (double)rootArea) : Float( 0 );
		if (prevCost - newCost < epsilon && iter > 0)
		{
			if (mu == 1) break;
			mu--;
		}
		prevCost = newCost;
	}
	AlignedFree( winners ), AlignedFree( partial );
	AlignedFree( winner ), AlignedFree( jump ), AlignedFree( moving ), AlignedFree( leafList ), AlignedFree( arrived ), AlignedFree( lock );
	AlignedFree( outNode ), AlignedFree( decrease );
}

TEMPLATED uint32_t BVH_Verbose<Float, Index>::OptimizeNodes( const Index in, const Index out, Index* node ) const
{
	if (in == 0 || out == 0 || in == out) return 0;
	const Index parent = bvhNode[in].parent;
	if (parent == (Index)-1 || parent == 0) return 0; // the input needs a grandparent
	const Index grandparent = bvhNode[parent].parent;
	if (grandparent == (Index)-1) return 0;
	const Index sibling = bvhNode[parent].left == in ? bvhNode[parent].right : bvhNode[parent].left;
	const Index outParent = bvhNode[out].parent;
	if (outParent == (Index)-1 || out == parent || out == sibling || outParent == parent) return 0;
	// walking up from the output must not pass through the input: that would be a cycle.
	for (Index w = out; w != (Index)-1; w = bvhNode[w].parent) if (w == in) return 0;
	node[0] = in, node[1] = sibling, node[2] = parent, node[3] = grandparent, node[4] = out, node[5] = outParent;
	return 6;
}

// OptimizeReinsert: lift the input node and its parent out, close the gap with the sibling,
// then re-hang the pair beside the output node. Boxes are left to the refit that follows.
TEMPLATED void BVH_Verbose<Float, Index>::OptimizeReinsert( const Index in, const Index out )
{
	const Index parent = bvhNode[in].parent;
	const Index grandparent = bvhNode[parent].parent;
	const Index sibling = bvhNode[parent].left == in ? bvhNode[parent].right : bvhNode[parent].left;
	const Index outParent = bvhNode[out].parent;
	// removal: the sibling takes the parent's place.
	if (bvhNode[grandparent].left == parent) bvhNode[grandparent].left = sibling; else bvhNode[grandparent].right = sibling;
	bvhNode[sibling].parent = grandparent;
	// insertion: the parent becomes the common parent of the input and the output.
	if (bvhNode[outParent].left == out) bvhNode[outParent].left = parent; else bvhNode[outParent].right = parent;
	bvhNode[parent].parent = outParent;
	bvhNode[parent].left = in, bvhNode[parent].right = out;
	bvhNode[in].parent = parent, bvhNode[out].parent = parent;
}

// OptimizeSearch: Algorithm 1 of the paper. Walk every position the input node could be
// reinserted at, accumulating what the move would gain, without touching the tree.
TEMPLATED void BVH_Verbose<Float, Index>::OptimizeSearch( const Index in, const Float minGain, Float& dbest, Index& outbest ) const
{
	dbest = 0, outbest = 0;
	if (in == 0) return;
	const Index parentIdx = bvhNode[in].parent;
	if (parentIdx == (Index)-1 || parentIdx == 0) return; // the move needs a grandparent
	const Vec3 bInMin = bvhNode[in].aabbMin, bInMax = bvhNode[in].aabbMax;
	const Float saParent = bvhNode[parentIdx].SA();
	// the common parent can gain at most this much: its box can shrink no further than the input.
	const Float dBound = saParent - SA( bInMin, bInMax );
	Vec3 bPivotMin( bvh_far<Float> ), bPivotMax( -bvh_far<Float> );
	Index pivot = parentIdx;
	Index out = bvhNode[parentIdx].left == in ? bvhNode[parentIdx].right : bvhNode[parentIdx].left;
	// a move must gain at least minGain: starting the bound there prunes every descent that cannot.
	dbest = minGain;
	bool down = true;
	Float d = 0;
	while (1)
	{
		const BVHNode& o = bvhNode[out];
		const Vec3 mMin = tinybvh_min( bInMin, o.aabbMin ), mMax = tinybvh_max( bInMax, o.aabbMax );
		const Float saOut = o.SA(), saMerged = SA( mMin, mMax );
		if (down)
		{
			const Float total = d + (saParent - saMerged);
			if (total > dbest) dbest = total, outbest = out;
			d += saOut - saMerged; // to go deeper, this node must grow to hold the input
			if (d + dBound <= dbest || o.isLeaf()) down = false; else { out = o.left; continue; }
		}
		d -= saOut - saMerged; // and shrinks back as we leave it
		if (o.parent == pivot)
		{
			// the sibling subtree is exhausted: fold it into what the pivot keeps after removal
			bPivotMin = tinybvh_min( bPivotMin, o.aabbMin ), bPivotMax = tinybvh_max( bPivotMax, o.aabbMax );
			if (pivot != parentIdx)
			{
				if (pivot != 0)
				{
					// inserting beside the pivot sees the subtree it is left with, not its box now.
					const Vec3 pMin = tinybvh_min( bInMin, bPivotMin ), pMax = tinybvh_max( bInMax, bPivotMax );
					const Float total = d + (saParent - SA( pMin, pMax ));
					if (total > dbest) dbest = total, outbest = pivot;
				}
				// this ancestor shrinks once the input is gone. The input's own parent is not
				// one of them: it is reused as the common parent, and the whole of its box is
				// already accounted for by the saParent term in every candidate above.
				d += bvhNode[pivot].SA() - SA( bPivotMin, bPivotMax );
			}
			if (pivot == 0) break;
			const Index up = bvhNode[pivot].parent;
			if (up == (Index)-1) break;
			out = bvhNode[up].left == pivot ? bvhNode[up].right : bvhNode[up].left;
			pivot = up, down = true;
		}
		else
		{
			const Index p = o.parent;
			if (bvhNode[p].left == out) out = bvhNode[p].right, down = true; else out = p;
		}
	}
	if (outbest == 0) dbest = 0;
}

TEMPLATED void BVH_Verbose<Float, Index>::SplitLeafs( const Index maxPrims )
{
	if (bvhNode == 0 || usedNodes == 0) return;
	Index nodeIdx = 0;
	// stackless descent
	while (1)
	{
		if (!bvhNode[nodeIdx].isLeaf()) { nodeIdx = bvhNode[nodeIdx].left; continue; }
		const Index subRoot = nodeIdx;
		Index c = subRoot;
		while (1)
		{
			BVHNode& node = bvhNode[c];
			if (node.triCount > maxPrims)
			{
				const Index newIdx1 = usedNodes++, newIdx2 = usedNodes++;
				BVHNode& new1 = bvhNode[newIdx1], & new2 = bvhNode[newIdx2];
				new1.firstTri = node.firstTri, new1.triCount = node.triCount / 2;
				new1.parent = new2.parent = c, new1.left = new1.right = 0;
				new2.firstTri = node.firstTri + new1.triCount;
				new2.triCount = node.triCount - new1.triCount, new2.left = new2.right = 0;
				node.left = newIdx1, node.right = newIdx2, node.triCount = 0;
				new1.aabbMin = new2.aabbMin = Vec3( bvh_far<Float> ), new1.aabbMax = new2.aabbMax = Vec3( -bvh_far<Float> );
				for (Index fi, i = 0; i < new1.triCount; i++)
					fi = primIdx[new1.firstTri + i],
					new1.aabbMin = tinybvh_min( new1.aabbMin, fragment[fi].bmin ),
					new1.aabbMax = tinybvh_max( new1.aabbMax, fragment[fi].bmax );
				for (Index fi, i = 0; i < new2.triCount; i++)
					fi = primIdx[new2.firstTri + i],
					new2.aabbMin = tinybvh_min( new2.aabbMin, fragment[fi].bmin ),
					new2.aabbMax = tinybvh_max( new2.aabbMax, fragment[fi].bmax );
				c = newIdx2; // descend into the right half first
				continue;
			}
			// this half is small enough; climb to the next unvisited left sibling.
			while (c != subRoot)
			{
				const Index p = bvhNode[c].parent;
				if (bvhNode[p].right == c) { c = bvhNode[p].left; break; }
				c = p; // arrived from the left: this subtree is finished
			}
			if (c == subRoot) break; // back at the leaf we started from
		}
		// climb the tree proper: from a left child, continue into its sibling.
		while (1)
		{
			if (nodeIdx == 0) return; // back at the root; the whole tree is done
			const Index p = bvhNode[nodeIdx].parent;
			if (bvhNode[p].left == nodeIdx) { nodeIdx = bvhNode[p].right; break; }
			nodeIdx = p;
		}
	}
}

// MergeLeafs: After optimizing a BVH, merge single-primitive leaves using SAH.
TEMPLATED void BVH_Verbose<Float, Index>::MergeLeafs()
{
	// allocate some working space
	if (bvhNode == 0 || idxCount == 0) return;
	Index* subtreeTriCount = (Index*)AlignedAlloc( usedNodes * sizeof( Index ) );
	Index* newIdx = (Index*)AlignedAlloc( idxCount * sizeof( Index ) );
	memset( subtreeTriCount, 0, usedNodes * sizeof( Index ) );
	CountSubtreeTris( 0, subtreeTriCount );
	Index stack[TINYBVH_STACK_SIZE], stackPtr = 0, nodeIdx = 0, newIdxPtr = 0;
	while (1)
	{
		BVHNode& node = bvhNode[nodeIdx];
		if (node.isLeaf())
		{
			Index start = newIdxPtr;
			MergeSubtree( nodeIdx, newIdx, newIdxPtr );
			node.firstTri = start;
			// pop new task
			if (stackPtr == 0) break;
			nodeIdx = stack[--stackPtr];
		}
		else
		{
			const Index leftCount = subtreeTriCount[node.left];
			const Index rightCount = subtreeTriCount[node.right];
			const Index mergedCount = leftCount + rightCount;
			BVHNode& left = bvhNode[node.left];
			BVHNode& right = bvhNode[node.right];
			// cost of unsplit
			const Float area = SA( node.aabbMin, node.aabbMax );
			Float Cunsplit = area * mergedCount * c_int;
			Float Ckeepsplit = c_trav * area + c_int * (left.SA() * leftCount + right.SA() * rightCount);
			if (Cunsplit <= Ckeepsplit && mergedCount <= mergeLeafCap)
			{
				// collapse the subtree
				Index start = newIdxPtr;
				MergeSubtree( nodeIdx, newIdx, newIdxPtr );
				node.firstTri = start, node.triCount = mergedCount;
				node.left = node.right = 0;
				// pop new task
				if (stackPtr == 0) break;
				nodeIdx = stack[--stackPtr];
			}
			else /* recurse */ nodeIdx = node.left, stack[stackPtr++] = node.right;
		}
	}
	// cleanup
	memcpy( primIdx, newIdx, newIdxPtr * sizeof( Index ) );
	AlignedFree( newIdx );
	AlignedFree( subtreeTriCount );
	hasHoles = true; // all over the place, in fact
}

// BVH_GPU implementation
// ----------------------------------------------------------------------------

TEMPLATED BVH_GPU<Float, Index>::BVH_GPU( BVH_GPU&& other ) noexcept
{
	*this = other;
	// The embedded bvh must let go too: owned or not, this object now refers to
	// the same buffers, and only one of the two may release them.
	other.bvh.ReleaseOwnership();
	other.bvhNode = 0;
	other.orderedVerts = Slice( nullptr, 0, 0 );
}

// move assignment: release what we hold, then take over 'other'.
TEMPLATED BVH_GPU<Float, Index>& BVH_GPU<Float, Index>::operator=( BVH_GPU&& other ) noexcept
{
	if (this != &other) this->~BVH_GPU(), new (this) BVH_GPU( tinybvh_move( other ) );
	return *this;
}

TEMPLATED BVH_GPU<Float, Index>::~BVH_GPU()
{
	if (!ownBVH) bvh.ReleaseOwnership(); // clear out pointers we don't own.
	AlignedFree( bvhNode );
	bvhNode = 0;
	AlignedFree( (void*)orderedVerts.data ); // allocated by ConvertFrom; we own it.
	orderedVerts = Slice( nullptr, 0, 0 );
}

// forwarders
TEMPLATED void BVH_GPU<Float, Index>::Build( const bvhvec4* v, const Index p ) { Build( Slice( v, p * 3, sizeof( bvhvec4 ) ) ); }
TEMPLATED void BVH_GPU<Float, Index>::Build( const Slice& v ) { Build( v, 0, 0 ); }
TEMPLATED void BVH_GPU<Float, Index>::Build( const bvhvec4* v, const Index* i, const Index p ) { Build( Slice( v, p * 3, sizeof( bvhvec4 ) ), i, p ); }
TEMPLATED void BVH_GPU<Float, Index>::BuildHQ( const bvhvec4* v, const Index p ) { BuildHQ( Slice( v, p * 3, sizeof( bvhvec4 ) ) ); }
TEMPLATED void BVH_GPU<Float, Index>::BuildHQ( const bvhvec4* v, const Index* i, const Index p ) { BuildHQ( Slice( v, p * 3, sizeof( bvhvec4 ) ), i, p ); }
TEMPLATED void BVH_GPU<Float, Index>::BuildHQ( const Slice& v, const Index* i, Index p ) { ScopedFlag hq( settings.useSpatialSplits, true ); Build( v, i, p ); }
TEMPLATED void BVH_GPU<Float, Index>::BuildHQ( const Slice& v ) { ScopedFlag hq( settings.useSpatialSplits, true ); Build( v ); }

TEMPLATED void BVH_GPU<Float, Index>::Build( const Slice& vertices, const Index* indices, Index prims )
{
	// a tree received through ConvertFrom is not ours to rebuild: drop the reference, start afresh.
	if (!ownBVH) bvh.DropReference( context ), ownBVH = true;
	// propagate settings for this layout to the underlying layout
	this->PassSettingsTo( bvh );
	// build underlying layout
	bvh.Build( vertices, indices, prims );
	// convert to BVH_GPU layout
	ConvertFrom( bvh, false );
}

TEMPLATED void BVH_GPU<Float, Index>::BuildAABB( const bvhvec4* aabbs, const Index primCount )
{
	// a tree received through ConvertFrom is not ours to rebuild: drop the reference, start afresh.
	if (!ownBVH) bvh.DropReference( context ), ownBVH = true;
	// build a TLAS based on the array of BLASInstance records.
	this->PassSettingsTo( bvh );
	// build underlying layout
	bvh.BuildAABB( aabbs, primCount );
	// convert to BVH_GPU layout
	ConvertFrom( bvh );
}

TEMPLATED void BVH_GPU<Float, Index>::Build( BLASInstance* instances, const Index instCount, BVHBase<Float, Index>** blasses, const Index blasCount )
{
	// a tree received through ConvertFrom is not ours to rebuild: drop the reference, start afresh.
	if (!ownBVH) bvh.DropReference( context ), ownBVH = true;
	// build a TLAS based on the array of BLASInstance records.
	this->PassSettingsTo( bvh );
	// build underlying layout
	bvh.Build( instances, instCount, blasses, blasCount );
	// the GPU kernels see the instances through invTransform only.
	BVH_FATAL_ERROR_IF( bvh.hasMotion, "BVH_GPU::Build( BLASInstance*, .. ), no motion blur on the GPU yet." );
	// convert to BVH_GPU layout
	ConvertFrom( bvh, false );
}

TEMPLATED void BVH_GPU<Float, Index>::Optimize( const uint32_t iterations, uint32_t mu )
{
	bvh.Optimize( iterations, mu );
	ConvertFrom( bvh, false );
}

// Encode a BVH2 leaf as a compact child reference for the BVH_GPU layout:
// msb marks leaf, 24..30 hold triangle count and 0..23 the offset into primIdx.
template <typename Node> static uint32_t CompactLeafRef( const Node& leaf )
{
	return 0x80000000u | (tinybvh_min( 127u, (uint32_t)leaf.triCount ) << 24) | ((uint32_t)leaf.leftFirst & 0xffffff);
}

TEMPLATED void BVH_GPU<Float, Index>::ConvertFrom( const BVH& original, bool compact )
{
	// get a copy of the original bvh
	if (&original != &bvh) ownBVH = false; // bvh isn't ours; don't delete in destructor.
	bvh.ReferenceFrom( original );
	const uint32_t sourceNodes = (uint32_t)(compact ? original.usedNodes : original.allocatedNodes);
	const uint32_t spaceNeeded = (sourceNodes >> 1) + 1; // the +1 covers a leaf-only bvh
	CopyBasePropertiesFrom( original );
	if (allocatedNodes < spaceNeeded)
	{
		AlignedFree( bvhNode );
		bvhNode = (BVHNode*)AlignedAlloc( sizeof( BVHNode ) * spaceNeeded );
		allocatedNodes = spaceNeeded;
	}
	memset( bvhNode, 0, sizeof( BVHNode ) * spaceNeeded );
	this->hasHoles = false;
	// a bvh consisting of a single leaf: traversal always starts at an interior
	// node, so wrap the leaf in one. The second child is an empty leaf, which is
	// harmless to 'hit' - it intersects nothing and pops immediately.
	if (original.bvhNode[0].isLeaf())
	{
		BVHNode& root = this->bvhNode[0];
		root.lmin = original.bvhNode[0].aabbMin, root.lmax = original.bvhNode[0].aabbMax;
		root.rmin = root.rmax = original.bvhNode[0].aabbMin;
		root.left = CompactLeafRef( original.bvhNode[0] );
		root.right = 0x80000000u; // triCount 0, firstTri 0
		usedNodes = 1;
		return;
	}
	// depth-first conversion
	uint32_t stack[TINYBVH_STACK_SIZE], stackPtr = 0, newNodePtr = 1, nodeIdx = 0, slot = 0;
	while (1)
	{
		const typename BVH::BVHNode& orig = original.bvhNode[nodeIdx];
		uint32_t leftIdx = (uint32_t)orig.leftFirst, rightIdx = leftIdx + 1;
		const typename BVH::BVHNode& c0 = original.bvhNode[leftIdx];
		const typename BVH::BVHNode& c1 = original.bvhNode[rightIdx];
		// put the larger node to the left to improve cache coherence during traversal
		if (tinybvh_halfarea( c0.aabbMax - c0.aabbMin ) <= tinybvh_halfarea( c1.aabbMax - c1.aabbMin ))
			tinybvh_swap( leftIdx, rightIdx );
		const typename BVH::BVHNode& left = original.bvhNode[leftIdx];
		const typename BVH::BVHNode& right = original.bvhNode[rightIdx];
		BVHNode& node = this->bvhNode[slot];
		node.lmin = left.aabbMin, node.lmax = left.aabbMax;
		node.rmin = right.aabbMin, node.rmax = right.aabbMax;
		node.triCount = 0, node.firstTri = 0; // unused: leaves live in left / right
		const bool leftLeaf = left.isLeaf(), rightLeaf = right.isLeaf();
		uint32_t leftSlot = 0, rightSlot = 0;
		if (leftLeaf) node.left = CompactLeafRef( left ); else node.left = leftSlot = newNodePtr++;
		if (rightLeaf) node.right = CompactLeafRef( right ); else node.right = rightSlot = newNodePtr++;
		// defer the right subtree, then descend into the left one
		if (!rightLeaf) stack[stackPtr++] = rightIdx, stack[stackPtr++] = rightSlot;
		if (!leftLeaf) { nodeIdx = leftIdx, slot = leftSlot; continue; }
		if (!stackPtr) break;
		slot = stack[--stackPtr], nodeIdx = stack[--stackPtr];
	}
	usedNodes = newNodePtr;
	// reorder triangle data to avoid the idx array indirection - release the buffer from a previous
	// conversion; this object owns it.
	AlignedFree( (void*)orderedVerts.data );
	orderedVerts = Slice( nullptr, 0, 0 );
	if (bvhOverAabbs) return; // skip for TLAS builds.
	bvhvec4* vertexData = (bvhvec4*)AlignedAlloc( sizeof( bvhvec4 ) * 3 * idxCount );
	orderedVerts = Slice( vertexData, 3 * idxCount );
	for (Index i = 0; i < idxCount; i++)
	{
		Index primIdx = bvh.primIdx[i], i0, i1, i2;
		if (primIdx >= triCount) continue; // TODO: can this actually happen?
		GET_PRIM_INDICES_I0_I1_I2( bvh, primIdx );
		vertexData[i * 3 + 0] = bvh.verts[i0];
		vertexData[i * 3 + 1] = bvh.verts[i1] - vertexData[i * 3 + 0];
		vertexData[i * 3 + 2] = bvh.verts[i2] - vertexData[i * 3 + 0];
		vertexData[i * 3 + 0].w = tinybvh_as_float( primIdx ); // store original primitive index.
		vertexData[i * 3 + 1].w = bvh.verts[i1].w; // keep; may contain triangle color.
	}
}

TEMPLATED int32_t BVH_GPU<Float, Index>::Intersect( Ray& ray ) const
{
	VALIDATE_RAY( ray );
	uint32_t nodeIdx = 0, stack[TINYBVH_STACK_SIZE], stackPtr = 0;
	float cost = 0;
	while (1)
	{
		cost += c_trav;
		if (nodeIdx & 0x80000000u)
		{
			uint32_t primCount = (nodeIdx >> 24) & 127, firstTri = nodeIdx & 0xffffff;
			for (uint32_t i = 0; i < primCount; i++, cost += c_int)
			{
				const uint32_t pi = (firstTri + i) * 3;
				const bvhvec4 v0_ = orderedVerts[pi];
				const Vec3 v0 = v0_, e1 = orderedVerts[pi + 1], e2 = orderedVerts[pi + 2];
				MOLLER_TRUMBORE_TEST( ray.hit.t, continue );
				// register a hit: ray is shortened to t.
				ray.hit.t = t, ray.hit.u = u, ray.hit.v = v;
				ray.SetHitPrim( tinybvh_as_uint( v0_.w ) );
			}
			if (stackPtr == 0) break; else nodeIdx = stack[--stackPtr];
			continue;
		}
		// not a leaf; nodeIdx contains the index of an interior node.
		BVHNode& node = bvhNode[nodeIdx];
		float dist1 = bvh_far<Float>, dist2 = bvh_far<Float>;
		const Vec3 t1a = (node.lmin - ray.O) * ray.rD, t2a = (node.lmax - ray.O) * ray.rD;
		const Vec3 t1b = (node.rmin - ray.O) * ray.rD, t2b = (node.rmax - ray.O) * ray.rD;
		const float tmina = tinybvh_max( tinybvh_max( tinybvh_min( t1a.x, t2a.x ), tinybvh_min( t1a.y, t2a.y ) ), tinybvh_min( t1a.z, t2a.z ) );
		const float tmaxa = tinybvh_min( tinybvh_min( tinybvh_max( t1a.x, t2a.x ), tinybvh_max( t1a.y, t2a.y ) ), tinybvh_max( t1a.z, t2a.z ) );
		const float tminb = tinybvh_max( tinybvh_max( tinybvh_min( t1b.x, t2b.x ), tinybvh_min( t1b.y, t2b.y ) ), tinybvh_min( t1b.z, t2b.z ) );
		const float tmaxb = tinybvh_min( tinybvh_min( tinybvh_max( t1b.x, t2b.x ), tinybvh_max( t1b.y, t2b.y ) ), tinybvh_max( t1b.z, t2b.z ) );
		if (tmaxa >= tmina && tmina < ray.hit.t && tmaxa >= 0) dist1 = tmina;
		if (tmaxb >= tminb && tminb < ray.hit.t && tmaxb >= 0) dist2 = tminb;
		uint32_t lidx = node.left, ridx = node.right;
		if (dist1 > dist2)
		{
			float t = dist1; dist1 = dist2; dist2 = t;
			uint32_t i = lidx; lidx = ridx; ridx = i;
		}
		if (dist1 == bvh_far<Float>)
		{
			if (stackPtr == 0) break; else nodeIdx = stack[--stackPtr];
		}
		else
		{
			nodeIdx = lidx;
			if (dist2 != bvh_far<Float>) stack[stackPtr++] = ridx;
		}
	}
	return (int32_t)cost; // cast to not break interface.
}

// Generic (templated) MBVH implementation
// ----------------------------------------------------------------------------

TEMPLATED_M MBVH<M, Float, Index>::MBVH( MBVH<M, Float, Index>&& other ) noexcept
{
	*this = other;
	other.ReleaseOwnership();
}

// move assignment: release what we hold, then take over 'other'.
TEMPLATED_M MBVH<M, Float, Index>& MBVH<M, Float, Index>::operator=( MBVH&& other ) noexcept
{
	if (this != &other) this->~MBVH(), new (this) MBVH( tinybvh_move( other ) );
	return *this;
}

TEMPLATED_M void MBVH<M, Float, Index>::ReleaseOwnership()
{
	mbvhNode = 0;
	allocatedNodes = usedNodes = triCount = this->idxCount = 0;
	bvh.ReleaseOwnership(); // cascade: the source BVH may be ours as well
}

TEMPLATED_M void MBVH<M, Float, Index>::DropReference( BVHContext ctx )
{
	// deliberately no destructor call: the buffers are not ours to release.
	new (this) MBVH( ctx ); // 'placement new': call constructor on this.
	bvh.DropReference( ctx ); // the nested tree gets the same context
}

TEMPLATED_M MBVH<M, Float, Index>::~MBVH()
{
	if (!ownBVH) bvh.ReleaseOwnership(); // clear out pointers we don't own.
	AlignedFree( mbvhNode );
}

// forwarders
TEMPLATED_M void MBVH<M, Float, Index>::Build( const Vertex* v, const Index p ) { Build( Slice( v, p * 3, sizeof( Vertex ) ) ); }
TEMPLATED_M void MBVH<M, Float, Index>::Build( const Vertex* v, const Index* i, const Index p ) { Build( Slice( v, p * 3, sizeof( Vertex ) ), i, p ); }
TEMPLATED_M void MBVH<M, Float, Index>::Build( const Slice& v ) { Build( v, 0, 0 ); }
TEMPLATED_M void MBVH<M, Float, Index>::BuildHQ( const Vertex* v, const Index p ) { BuildHQ( Slice( v, p * 3, sizeof( Vertex ) ) ); }
TEMPLATED_M void MBVH<M, Float, Index>::BuildHQ( const Vertex* v, const Index* indices, const Index p ) { BuildHQ( Slice( v, p * 3, sizeof( Vertex ) ), indices, p ); }
TEMPLATED_M void MBVH<M, Float, Index>::BuildHQ( const Slice& v ) { BuildHQ( v, 0, 0 ); }
TEMPLATED_M void MBVH<M, Float, Index>::BuildHQ( const Slice& v, const Index* i, Index p ) { ScopedFlag hq( settings.useSpatialSplits, true ); Build( v, i, p ); }

TEMPLATED_M void MBVH<M, Float, Index>::Build( const Slice& vertices, const Index* indices, Index prims )
{
	// a tree received through ConvertFrom is not ours to rebuild: drop the reference, start afresh.
	if (!ownBVH) bvh.DropReference( context ), ownBVH = true;
	// propagate settings for this layout to the underlying layout
	this->PassSettingsTo( bvh );
	// build underlying layout
	bvh.Build( vertices, indices, prims );
	// convert to MBVH layout
	ConvertFrom( bvh, true );
}

TEMPLATED_M void MBVH<M, Float, Index>::Optimize( const uint32_t iterations, uint32_t mu )
{
	bvh.Optimize( iterations, mu );
	ConvertFrom( bvh, true );
}

#define MBVH_WALK_STACK ((M - 1) * TINYBVH_STACK_SIZE + M)

TEMPLATED_M Index MBVH<M, Float, Index>::LeafCount( const Index nodeIdx ) const
{
	BVH_FATAL_ERROR_IF( mbvhNode == 0, "MBVH::LeafCount( .. ), mbvhNode == 0." );
	if (nodeIdx == 0 && !hasHoles)
	{
		Index count = 0;
		for (Index i = 0; i < usedNodes; i++)
		{
			const MBVHNode& node = mbvhNode[i];
			if (node.isLeaf()) { count++; continue; }
			BVH_FATAL_ERROR_IF( node.childCount > M, "MBVH::LeafCount( .. ), corrupt node: childCount > M." );
			for (uint32_t j = 0; j < node.childCount; j++)
				BVH_FATAL_ERROR_IF( node.child[j] <= i || node.child[j] >= usedNodes,
					"MBVH::LeafCount( .. ), corrupt node: child index out of range." );
		}
		return count;
	}
	// A subtree, or a node pool with holes: walk it with an explicit stack.
	Index stack[MBVH_WALK_STACK], stackPtr = 0, count = 0, n = nodeIdx;
	while (1)
	{
		const MBVHNode& node = mbvhNode[n];
		if (node.isLeaf()) count++; else
		{
			BVH_FATAL_ERROR_IF( node.childCount > M, "MBVH::LeafCount( .. ), corrupt node: childCount > M." );
			BVH_FATAL_ERROR_IF( stackPtr + node.childCount > MBVH_WALK_STACK, "MBVH::LeafCount( .. ), tree too deep." );
			for (uint32_t j = 0; j < node.childCount; j++)
			{
				BVH_FATAL_ERROR_IF( node.child[j] >= usedNodes, "MBVH::LeafCount( .. ), corrupt node: child index out of range." );
				stack[stackPtr++] = node.child[j];
			}
		}
		if (!stackPtr) break;
		n = stack[--stackPtr];
	}
	return count;
}

TEMPLATED_M void MBVH<M, Float, Index>::Refit( const Index /* unused */ )
{
	BVH_FATAL_ERROR_IF( mbvhNode == 0, "MBVH::Refit( .. ), mbvhNode == 0." );
	BVH_FATAL_ERROR_IF( hasHoles, "MBVH::Refit( .. ), mbvh may have holes." );
	BVH_FATAL_ERROR_IF( !bvh.verts, "MBVH::Refit( .. ), mbvh has no vertex data." );
	for (Index i = usedNodes; i-- > 0; )
	{
		MBVHNode& node = mbvhNode[i];
		if (node.isLeaf())
		{
			Vec3 bmin( bvh_far<Float> ), bmax( -bvh_far<Float> );
			if (bvh.vertIdx) for (Index first = node.firstTri, j = 0; j < node.triCount; j++)
			{
				const Index vidx = bvh.primIdx[first + j] * 3;
				const Index i0 = bvh.vertIdx[vidx], i1 = bvh.vertIdx[vidx + 1], i2 = bvh.vertIdx[vidx + 2];
				const Vec3 v0 = bvh.verts[i0], v1 = bvh.verts[i1], v2 = bvh.verts[i2];
				bmin = tinybvh_min( bmin, tinybvh_min( tinybvh_min( v0, v1 ), v2 ) );
				bmax = tinybvh_max( bmax, tinybvh_max( tinybvh_max( v0, v1 ), v2 ) );
			}
			else for (Index first = node.firstTri, j = 0; j < node.triCount; j++)
			{
				const Index vidx = bvh.primIdx[first + j] * 3;
				const Vec3 v0 = bvh.verts[vidx], v1 = bvh.verts[vidx + 1], v2 = bvh.verts[vidx + 2];
				bmin = tinybvh_min( bmin, tinybvh_min( tinybvh_min( v0, v1 ), v2 ) );
				bmax = tinybvh_max( bmax, tinybvh_max( tinybvh_max( v0, v1 ), v2 ) );
			}
			node.aabbMin = bmin, node.aabbMax = bmax;
			continue;
		}
		// interior node: adjust to child bounds, which this sweep already did.
		BVH_FATAL_ERROR_IF( node.childCount == 0 || node.childCount > M, "MBVH::Refit( .. ), corrupt node: childCount." );
		BVH_FATAL_ERROR_IF( node.child[0] <= i || node.child[0] >= usedNodes, "MBVH::Refit( .. ), corrupt node: child index." );
		const MBVHNode& firstChild = mbvhNode[node.child[0]];
		Vec3 bmin = firstChild.aabbMin, bmax = firstChild.aabbMax;
		for (uint32_t j = 1; j < node.childCount; j++)
		{
			BVH_FATAL_ERROR_IF( node.child[j] <= i || node.child[j] >= usedNodes, "MBVH::Refit( .. ), corrupt node: child index." );
			const MBVHNode& child = mbvhNode[node.child[j]];
			bmin = tinybvh_min( bmin, child.aabbMin );
			bmax = tinybvh_max( bmax, child.aabbMax );
		}
		node.aabbMin = bmin, node.aabbMax = bmax;
	}
	aabbMin = mbvhNode[0].aabbMin, aabbMax = mbvhNode[0].aabbMax;
}

TEMPLATED_M Float MBVH<M, Float, Index>::SAHCost( const Index nodeIdx ) const
{
	BVH_FATAL_ERROR_IF( mbvhNode == 0, "MBVH::SAHCost( .. ), mbvhNode == 0." );
	double cost = 0;
	if (nodeIdx == 0 && !hasHoles) // flat scan if done for root node.
	{
		for (Index i = 0; i < usedNodes; i++)
		{
			const MBVHNode& n = mbvhNode[i];
			const double sa = (double)BVH::SA( n.aabbMin, n.aabbMax );
			cost += n.isLeaf() ? ((double)c_int * sa * (double)n.triCount) : ((double)c_trav * sa);
		}
		return (Float)(cost / (double)BVH::SA( mbvhNode[0].aabbMin, mbvhNode[0].aabbMax ));
	}
	// subtree SAH: walk tree.
	Index stack[MBVH_WALK_STACK], stackPtr = 0, n = nodeIdx;
	while (1)
	{
		const MBVHNode& node = mbvhNode[n];
		const double sa = (double)BVH::SA( node.aabbMin, node.aabbMax );
		if (node.isLeaf()) cost += (double)c_int * sa * (double)node.triCount; else
		{
			cost += (double)c_trav * sa;
			for (uint32_t j = 0; j < node.childCount; j++) stack[stackPtr++] = node.child[j];
		}
		if (!stackPtr) break;
		n = stack[--stackPtr];
	}
	return (Float)(nodeIdx == 0 ? cost / (double)BVH::SA( mbvhNode[0].aabbMin, mbvhNode[0].aabbMax ) : cost);
}

// Collapse a BVH2 into an M-wide BVH. Based on "Efficient Incoherent Ray Traversal on GPUs
// Through Compressed Wide BVHs", Ylitie et al. 2017, section 4.2.
// DecodeWalk: the binary-tree nodes that become the children of output node 'src',
// in slot order, following the slot distribution the dynamic program tabulated.
TEMPLATED_M uint32_t MBVH<M, Float, Index>::DecodeWalk( const BVH& original, const Index src, const uint8_t* dist, Index* term ) const
{
	Index task[M + 2];
	int32_t taskSlots[M + 2], tasks = 1;
	uint32_t n = 0;
	task[0] = src, taskSlots[0] = M;
	while (tasks > 0)
	{
		const Index c = task[--tasks];
		const int32_t slots = taskSlots[tasks];
		const typename BVH::BVHNode& child = original.bvhNode[c];
		if (slots > 1 && !child.isLeaf() && dist[(size_t)c * M + slots - 1] != 0)
		{
			const int32_t k = dist[(size_t)c * M + slots - 1];
			task[tasks] = child.leftFirst + 1, taskSlots[tasks++] = slots - k; // right first,
			task[tasks] = child.leftFirst, taskSlots[tasks++] = k; // so that left pops first.
			continue;
		}
		term[n++] = c;
	}
	return n;
}

// DecodeCount: number of children of each output node in [from, to); leaves have none.
TEMPLATED_M void MBVH<M, Float, Index>::DecodeCount( const BVH& original, const Index from, const Index to,
	const uint8_t* dist, const Index* srcNode, Index* first ) const
{
	Index term[M];
	for (Index i = from; i < to; i++)
		first[i] = srcNode[i] == NOTANODE ? 0 : DecodeWalk( original, srcNode[i], dist, term );
}

// DecodeEmit: write output node i, whose children are the binary nodes term[0..n),
// placed from firstChild on. Writes only node i and its own children, so disjoint
// ranges of a level can run in parallel; this level's srcNode entries are read, the
// next level's are written.
TEMPLATED_M void MBVH<M, Float, Index>::DecodeEmit( const BVH& original, const Index i, const Index* term,
	const uint32_t n, const Index firstChild, const uint8_t* flag, const Index* subFirst, const Index* subCount, Index* srcNode )
{
	MBVHNode& node = this->mbvhNode[i];
	memset( &node, 0, sizeof( MBVHNode ) ); // unused child slots must read as 0
	const typename BVH::BVHNode& orig = original.bvhNode[srcNode[i]];
	node.aabbMin = orig.aabbMin, node.aabbMax = orig.aabbMax;
	node.triCount = 0, node.childCount = 0;
	for (uint32_t j = 0; j < n; j++)
	{
		const Index c = term[j], childIdx = firstChild + j;
		const typename BVH::BVHNode& child = original.bvhNode[c];
		node.child[node.childCount++] = childIdx;
		if (flag[c] & ASLEAF)
		{
			MBVHNode& leaf = this->mbvhNode[childIdx];
			memset( &leaf, 0, sizeof( MBVHNode ) );
			leaf.aabbMin = child.aabbMin, leaf.aabbMax = child.aabbMax;
			leaf.firstTri = subFirst[c], leaf.triCount = subCount[c], leaf.childCount = 0;
			srcNode[childIdx] = NOTANODE;
		}
		else srcNode[childIdx] = c;
	}
}

// DecodeWrite: walk and emit each output node in [from, to); first[i] is the offset of
// node i's children, computed beforehand from DecodeCount.
TEMPLATED_M void MBVH<M, Float, Index>::DecodeWrite( const BVH& original, const Index from, const Index to,
	const uint8_t* dist, const uint8_t* flag, const Index* subFirst, const Index* subCount, const Index* first, Index* srcNode )
{
	Index term[M];
	for (Index i = from; i < to; i++) if (srcNode[i] != NOTANODE)
		DecodeEmit( original, i, term, DecodeWalk( original, srcNode[i], dist, term ), first[i], flag, subFirst, subCount, srcNode );
}

TEMPLATED_M void MBVH<M, Float, Index>::ConvertFrom( BVH& original, bool compact )
{
	// the collapse sweeps the nodes in index order, which requires children to follow their parents.
	// Compact reorders the node list of the original in place; it keeps the tree it describes, but
	// not the node numbering that nodeProb is indexed by.
	BVH_FATAL_ERROR_IF( nodeProb && !original.orderedNodes, "MBVH::ConvertFrom( .. ), nodeProb set for an unordered BVH; Compact() it before computing nodeProb." );
	if (!original.orderedNodes) original.Compact();
	// get a copy of the original bvh
	if (&original != &bvh) ownBVH = false; // bvh isn't ours; don't delete in destructor.
	bvh.ReferenceFrom( original );
	// node pool size: the collapse emits at most one node per bvh2 node, and the 'root is a
	// leaf' case below needs one extra. With minimizeMemUse, the exact size is counted instead.
	const Index N = original.usedNodes;
	const Index spaceBound = (compact ? N : original.allocatedNodes) + 2;
	CopyBasePropertiesFrom( original );
	const bool exact = compact && this->settings.minimizeMemUse;
	// special case where root is leaf: add extra level - cwbvh needs this.
	if (original.bvhNode[0].isLeaf())
	{
		const Index spaceNeeded = exact ? 2 : spaceBound;
		if (allocatedNodes < spaceNeeded)
		{
			AlignedFree( mbvhNode );
			mbvhNode = (MBVHNode*)AlignedAlloc( spaceNeeded * sizeof( MBVHNode ) );
			allocatedNodes = spaceNeeded;
		}
		MBVHNode& root = this->mbvhNode[0], & leaf = this->mbvhNode[1];
		memset( &root, 0, sizeof( MBVHNode ) ), memset( &leaf, 0, sizeof( MBVHNode ) );
		root.aabbMin = leaf.aabbMin = original.bvhNode[0].aabbMin;
		root.aabbMax = leaf.aabbMax = original.bvhNode[0].aabbMax;
		leaf.firstTri = original.bvhNode[0].leftFirst, leaf.triCount = original.bvhNode[0].triCount;
		root.child[0] = 1, root.childCount = 1, root.triCount = 0;
		usedNodes = 2, this->hasHoles = false;
		return;
	}
	// scratch data for the collapse
	Float* cost = (Float*)AlignedAlloc( (size_t)N * M * sizeof( Float ) );
	uint8_t* dist = (uint8_t*)AlignedAlloc( (size_t)N * M );
	Index* subFirst = (Index*)AlignedAlloc( (size_t)N * sizeof( Index ) );
	Index* subCount = (Index*)AlignedAlloc( (size_t)N * sizeof( Index ) );
	uint8_t* flag = (uint8_t*)AlignedAlloc( (size_t)N );
	memset( flag, 0, N );
	// for the exact node count: per node and slot count, the output nodes that choice produces,
	// tallied with the costs, children first. The total is 1 + outNodes[M - 1] of the root.
	Index* outNodes = exact ? (Index*)AlignedAlloc( (size_t)N * M * sizeof( Index ) ) : 0;
	// the cost of node n, from those of its children: bottom-up dynamic programming.
	// a leaf's prims, and the fixed cost on top of them, at the price leafCostScale sets.
	const Float c_prim = c_int * leafCostScale;
	const Float c_leaf = Float( 0.8 ) * c_prim; // fixed cost of a leaf, on top of its primitives
	auto collapseNode = [&]( const Index n )
	{
		const typename BVH::BVHNode& node = original.bvhNode[n];
		const size_t base = (size_t)n * M;
		const Float sa = nodeProb ? nodeProb[n] : tinybvh_max( Float( 0 ), SA( node.aabbMin, node.aabbMax ) );
		if (node.isLeaf())
		{
			// a leaf takes a single slot, no matter how many it is offered.
			subFirst[n] = node.leftFirst, subCount[n] = node.triCount;
			flag[n] |= CONTIG | ASLEAF;
			const Float c = sa * (c_leaf + c_prim * (Float)this->LeafPrims( node.triCount ));
			for (int32_t i = 0; i < M; i++) cost[base + i] = c;
			if (outNodes) for (int32_t i = 0; i < M; i++) outNodes[base + i] = 1; // a leaf takes one slot, as one node
			return;
		}
		const size_t L = (size_t)node.leftFirst * M, R = L + M;
		const Index li = node.leftFirst, ri = li + 1;
		subCount[n] = subCount[li] + subCount[ri];
		subFirst[n] = tinybvh_min( subFirst[li], subFirst[ri] );
		// a subtree can only become one leaf if it owns a contiguous index range.
		if ((flag[li] & flag[ri] & CONTIG) && subFirst[n] + subCount[n] ==
			tinybvh_max( subFirst[li] + subCount[li], subFirst[ri] + subCount[ri] )) flag[n] |= CONTIG;
		// cost of spreading this subtree over i slots: best split over the children.
		for (int32_t i = 2; i <= M; i++)
		{
			Float best = bvh_far<Float>;
			uint8_t bestK = 1;
			for (int32_t k = 1; k < i; k++)
			{
				const Float c = cost[L + k - 1] + cost[R + (i - k) - 1];
				if (c < best) best = c, bestK = (uint8_t)k;
			}
			cost[base + i - 1] = best, dist[base + i - 1] = bestK;
			if (outNodes) outNodes[base + i - 1] = outNodes[L + bestK - 1] + outNodes[R + (i - bestK) - 1];
		}
		// cost in a single slot: a new wide node, or the whole subtree as one leaf.
		const Float cNode = sa * c_trav + cost[base + M - 1];
		Float cLeaf = bvh_far<Float>;
		if ((flag[n] & CONTIG) && subCount[n] <= leafPrimLimit)
			cLeaf = sa * (c_leaf + c_prim * (Float)this->LeafPrims( subCount[n] ));
		if (cLeaf < cNode) cost[base] = cLeaf, flag[n] |= ASLEAF; else cost[base] = cNode;
		// in one slot: a leaf, or a new wide node over its split into M.
		if (outNodes) outNodes[base] = (flag[n] & ASLEAF) ? 1 : 1 + outNodes[base + M - 1];
		// a subtree may always use fewer slots than it is offered; dist == 0 then
		// means 'this subtree occupies a single slot'.
		for (int32_t i = 2; i <= M; i++) if (cost[base] < cost[base + i - 1])
		{
			cost[base + i - 1] = cost[base], dist[base + i - 1] = 0;
			if (outNodes) outNodes[base + i - 1] = outNodes[base];
		}
		// a wide node must split: only a subtree that becomes a leaf may stay in one slot when
		// offered M. Otherwise it would decode into itself, and the decode would not end.
		BVH_FATAL_ERROR_IF( !(flag[n] & ASLEAF) && dist[base + M - 1] == 0, "MBVH::ConvertFrom( .. ), a node would decode into itself; are its costs negative?" );
	};
	// the costs of all nodes of the tree, children before parents. With the pool, subtrees are done
	// in parallel, each by a walk that visits only reachable nodes, then the levels above them; each
	// node's cost depends on its children only, so the result is the same as the serial sweeps.
	const uint32_t tasks = this->TaskCount( this->PoolAvailable() && N >= (Index)MT_CONVERT_MIN_NODES, N, MT_CONVERT_TASK_NODES, MT_CONVERT_MAX_TASKS );
	uint32_t rootCount = 0, rootDepth = 0;
	Index* roots = 0;
	if (tasks > 1)
	{
		const uint32_t target = tasks * 64;
		roots = (Index*)AlignedAlloc( (2 * (size_t)target + 2) * sizeof( Index ) );
		rootCount = original.CollectSubtreeRoots( target, roots, rootDepth );
	}
	if (rootCount > 1)
	{
		// a children-first walk from 'start'; an interior node at 'stopDepth' is a subtree root, done already.
		auto walk = [&]( const Index start, const uint32_t stopDepth )
		{
			constexpr uint32_t STACK = 2 * TINYBVH_STACK_SIZE + 4;
			Index stack[STACK];
			uint32_t stackDepth[STACK], stackPtr = 0;
			stack[stackPtr] = start, stackDepth[stackPtr++] = 0;
			while (stackPtr)
			{
				const Index n = stack[--stackPtr];
				const uint32_t d = stackDepth[stackPtr] & 0x7fffffff, expanded = stackDepth[stackPtr] >> 31;
				const typename BVH::BVHNode& node = original.bvhNode[n];
				if (node.isLeaf() || expanded) { flag[n] |= USED, collapseNode( n ); continue; }
				if (d == stopDepth) continue;
				BVH_FATAL_ERROR_IF( stackPtr + 3 > STACK, "MBVH::ConvertFrom( .. ), tree too deep." );
				stack[stackPtr] = n, stackDepth[stackPtr++] = d | 0x80000000; // back to n after its children
				stack[stackPtr] = node.leftFirst + 1, stackDepth[stackPtr++] = d + 1;
				stack[stackPtr] = node.leftFirst, stackDepth[stackPtr++] = d + 1;
			}
		};
		this->ParallelFor( true, rootCount, [&]( uint32_t k ) { walk( roots[k], ~0u ); } );
		walk( 0, rootDepth );
	}
	else
	{
		// pass 1: mark the nodes that are actually part of the tree. A child always
		// has a higher index than its parent, so one forward sweep suffices.
		flag[0] = USED;
		for (Index n = 0; n < N; n++) if (flag[n] & USED)
		{
			const typename BVH::BVHNode& node = original.bvhNode[n];
			if (!node.isLeaf()) flag[node.leftFirst] |= USED, flag[node.leftFirst + 1] |= USED;
		}
		// pass 2: the costs; same ordering argument, reversed.
		for (int64_t n = (int64_t)N - 1; n >= 0; n--) if (flag[n] & USED) collapseNode( (Index)n );
	}
	if (roots) AlignedFree( roots );
	AlignedFree( cost ); // pass 3 does not need it.
	// the exact node count: the root, and what its split into M slots produces.
	const Index spaceNeeded = exact ? 1 + outNodes[M - 1] : spaceBound;
	if (outNodes) AlignedFree( outNodes );
	if (allocatedNodes < spaceNeeded)
	{
		AlignedFree( mbvhNode );
		mbvhNode = (MBVHNode*)AlignedAlloc( spaceNeeded * sizeof( MBVHNode ) );
		allocatedNodes = spaceNeeded;
	}
	// pass 3: decode, breadth-first, so the children end up in consecutive entries of the node pool.
	Index* srcNode = (Index*)AlignedAlloc( (size_t)spaceNeeded * sizeof( Index ) );
	Index* first = (Index*)AlignedAlloc( (size_t)spaceNeeded * sizeof( Index ) );
	srcNode[0] = 0;
	Index lvlStart = 0, lvlEnd = 1;
	while (lvlStart < lvlEnd)
	{
		const Index count = lvlEnd - lvlStart;
		const uint32_t tasks = this->TaskCount( this->PoolAvailable(), count, MT_CONVERT_TASK_NODES, MT_CONVERT_MAX_TASKS );
		Index next = lvlEnd;
		if (tasks > 1)
		{
			auto from = [&]( uint32_t task ) { return lvlStart + this->SliceStart( count, task, tasks ); };
			this->ParallelFor( true, tasks, [&]( uint32_t task ) { DecodeCount( original, from( task ), from( task + 1 ), dist, srcNode, first ); } );
			// the only serial step per level: child counts become first-child offsets.
			for (Index i = lvlStart; i < lvlEnd; i++) { const Index c = first[i]; first[i] = next, next += c; }
			this->ParallelFor( true, tasks, [&]( uint32_t task ) { DecodeWrite( original, from( task ), from( task + 1 ), dist, flag, subFirst, subCount, first, srcNode ); } );
		}
		else
		{
			// a level too small to split, or a single-threaded build: one walk per node,
			// with offsets assigned as it goes. This is the sequential decode exactly.
			Index term[M];
			for (Index i = lvlStart; i < lvlEnd; i++) if (srcNode[i] != NOTANODE)
			{
				const uint32_t n = DecodeWalk( original, srcNode[i], dist, term );
				DecodeEmit( original, i, term, n, next, flag, subFirst, subCount, srcNode );
				next += n;
			}
		}
		lvlStart = lvlEnd, lvlEnd = next;
	}
	BVH_FATAL_ERROR_IF( exact && lvlEnd != spaceNeeded, "MBVH::ConvertFrom( .. ), output node count mismatch." );
	usedNodes = lvlEnd;
	AlignedFree( first );
	// finalize
	AlignedFree( dist ), AlignedFree( subFirst );
	AlignedFree( subCount ), AlignedFree( srcNode ), AlignedFree( flag );
	this->hasHoles = false; // the collapse produces a continuous list of nodes.
}

// BVH4_GPU implementation
// ----------------------------------------------------------------------------

TEMPLATED BVH4_GPU<Float, Index>::BVH4_GPU( BVH4_GPU&& other ) noexcept
{
	*this = other;
	// The embedded bvh4 must let go too: owned or not, this object now refers to
	// the same buffers, and only one of the two may release them.
	other.bvh4.ReleaseOwnership();
	other.bvh4Data = 0;
}

// move assignment: release what we hold, then take over 'other'.
TEMPLATED BVH4_GPU<Float, Index>& BVH4_GPU<Float, Index>::operator=( BVH4_GPU&& other ) noexcept
{
	if (this != &other) this->~BVH4_GPU(), new (this) BVH4_GPU( tinybvh_move( other ) );
	return *this;
}

TEMPLATED BVH4_GPU<Float, Index>::~BVH4_GPU()
{
	if (!ownBVH4) bvh4.ReleaseOwnership(); // clear out pointers we don't own.
	AlignedFree( bvh4Data );
}

// forwarders
TEMPLATED void BVH4_GPU<Float, Index>::Build( const bvhvec4* v, const Index p ) { Build( Slice( v, p * 3, sizeof( bvhvec4 ) ) ); }
TEMPLATED void BVH4_GPU<Float, Index>::Build( const bvhvec4* v, const Index* i, const Index p ) { Build( Slice( v, p * 3, sizeof( bvhvec4 ) ), i, p ); }
TEMPLATED void BVH4_GPU<Float, Index>::Build( const Slice& v ) { Build( v, 0, 0 ); }
TEMPLATED void BVH4_GPU<Float, Index>::BuildHQ( const bvhvec4* v, const Index p ) { BuildHQ( Slice( v, p * 3, sizeof( bvhvec4 ) ) ); }
TEMPLATED void BVH4_GPU<Float, Index>::BuildHQ( const bvhvec4* v, const Index* i, const Index p ) { BuildHQ( Slice( v, p * 3, sizeof( bvhvec4 ) ), i, p ); }
TEMPLATED void BVH4_GPU<Float, Index>::BuildHQ( const Slice& v ) { BuildHQ( v, 0, 0 ); }
TEMPLATED void BVH4_GPU<Float, Index>::BuildHQ( const Slice& v, const Index* i, Index p ) { ScopedFlag hq( settings.useSpatialSplits, true ); Build( v, i, p ); }

TEMPLATED void BVH4_GPU<Float, Index>::Build( const Slice& vertices, const Index* indices, Index prims )
{
	// a tree received through ConvertFrom is not ours to rebuild: drop the reference, start afresh.
	if (!ownBVH4) bvh4.DropReference( context ), ownBVH4 = true;
	// propagate settings for this layout to the underlying layout
	this->PassSettingsTo( bvh4 ), this->PassSettingsTo( bvh4.bvh );
	// build underlying layout
	bvh4.Build( vertices, indices, prims );
	// convert to BVH4_GPU layout
	ConvertFrom( bvh4, true );
}

TEMPLATED void BVH4_GPU<Float, Index>::Optimize( const uint32_t iterations, uint32_t mu )
{
	bvh4.Optimize( iterations, mu );
	ConvertFrom( bvh4, true );
}

TEMPLATED bool BVH4_GPU<Float, Index>::Save( const char* fileName )
{
	std::fstream s{ fileName, s.binary | s.out };
	if (!s) return false;
	const uint32_t header = this->CacheHeader();
	s.write( (char*)&header, sizeof( uint32_t ) );
	s.write( (char*)&triCount, sizeof( Index ) );
	s.write( (char*)this, sizeof( BVH4_GPU ) );
	s.write( (char*)bvh4Data, (size_t)usedBlocks * 16 );
	// write errors may only surface when the stream is flushed
	s.close();
	return !s.fail();
}

TEMPLATED bool BVH4_GPU<Float, Index>::Load( const char* fileName, const Index expectedTris )
{
	// open file and check contents
	std::fstream s{ fileName, s.binary | s.in };
	if (!s) return false;
	BVHContext tmp = context;
	uint32_t header;
	Index fileTriCount;
	s.read( (char*)&header, sizeof( uint32_t ) );
	if (header != this->CacheHeader()) return false;
	s.read( (char*)&fileTriCount, sizeof( Index ) );
	if (fileTriCount != expectedTris) return false;
	// all checks passed: release what *this holds, then overwrite it with the file's image.
	uint32_t* opmapKeep = this->opmap, opmapNKeep = this->opmapN; // opacity maps are caller-owned; keep what was set.
	*this = BVH4_GPU( tmp );
	s.read( (char*)this, sizeof( BVH4_GPU ) );
	context = tmp; // can't load context; function pointers will differ.
	this->opmap = opmapKeep, this->opmapN = opmapNKeep;
	bvh4Data = (bvhvec4*)AlignedAlloc( (size_t)usedBlocks * 16 );
	allocatedBlocks = usedBlocks;
	s.read( (char*)bvh4Data, (size_t)usedBlocks * 16 );
	bvh4.DropReference( context ); // holds raw file data: reset, don't free.
	return true;
}

TEMPLATED void BVH4_GPU<Float, Index>::ConvertFrom( const MBVH<4, Float, Index>& original, bool compact )
{
	// get a copy of the original bvh4
	if (&original != &bvh4) ownBVH4 = false; // bvh isn't ours; don't delete in destructor.
	bvh4.ReferenceFrom( original );
	// Convert a 4-wide BVH to a format suitable for GPU traversal. Layout:
	// offs 0:   aabbMin (12 bytes), 4x quantized child xmin (4 bytes)
	// offs 16:  aabbMax (12 bytes), 4x quantized child xmax (4 bytes)
	// offs 32:  4x child ymin, then ymax, zmax, zmax (total 16 bytes)
	// offs 48:  4x child node info: leaf if MSB set.
	//           Leaf: 15 bits for tri count, 16 for offset
	//           Interior: 32 bits for position of child node.
	// Triangle data ('by value') immediately follows each leaf node.
	Index blocksNeeded = compact ? (bvh4.usedNodes * 4) : (bvh4.allocatedNodes * 4); // here, 'block' is 16 bytes.
	blocksNeeded += 6 * bvh4.triCount; // this layout stores tris in the same buffer.
	if (allocatedBlocks < blocksNeeded)
	{
		AlignedFree( bvh4Data );
		bvh4Data = (bvhvec4*)AlignedAlloc( blocksNeeded * 16 );
		allocatedBlocks = blocksNeeded;
	}
	memset( bvh4Data, 0, 16 * blocksNeeded );
	CopyBasePropertiesFrom( bvh4 );
	// start conversion
	uint32_t nodeIdx = 0, newAlt4Ptr = 0, stack[TINYBVH_STACK_SIZE], stackPtr = 0, retValPos = 0;
	while (1)
	{
		const typename MBVH<4, Float, Index>::MBVHNode& orig = bvh4.mbvhNode[nodeIdx];
		// convert BVH4 node - must be an interior node.
		assert( !orig.isLeaf() );
		bvhvec4* nodeBase = bvh4Data + newAlt4Ptr;
		uint32_t baseAlt4Ptr = newAlt4Ptr;
		newAlt4Ptr += 4;
		nodeBase[0] = bvhvec4( orig.aabbMin, 0 );
		nodeBase[1] = bvhvec4( (orig.aabbMax - orig.aabbMin) * (1.0f / 255.0f), 0 );
		typename MBVH<4, Float, Index>::MBVHNode* childNode[4] = {
			&bvh4.mbvhNode[orig.child[0]], &bvh4.mbvhNode[orig.child[1]],
			&bvh4.mbvhNode[orig.child[2]], &bvh4.mbvhNode[orig.child[3]]
		};
		// start with leaf child node conversion
		uint32_t childInfo[4] = { 0, 0, 0, 0 }; // will store in final fields later
		for (int32_t i = 0; i < 4; i++) if (childNode[i]->isLeaf())
		{
			childInfo[i] = newAlt4Ptr - baseAlt4Ptr;
			childInfo[i] |= childNode[i]->triCount << 16;
			childInfo[i] |= 0x80000000;
			for (Index j = 0; j < childNode[i]->triCount; j++)
			{
				Index primIdx = bvh4.bvh.primIdx[childNode[i]->firstTri + j], i0, i1, i2;
				GET_PRIM_INDICES_I0_I1_I2( bvh4.bvh, primIdx );
			#ifdef BVH4_GPU_COMPRESSED_TRIS
				PrecomputeTriangle( bvh4.bvh.verts, i0, i1, i2, &bvh4Data[newAlt4Ptr] );
				bvh4Data[newAlt4Ptr + 3] = bvhvec4( 0, 0, 0, tinybvh_as_float( t ) );
				newAlt4Ptr += 4;
			#else
				bvhvec4 v0 = bvh4.bvh.verts[i0];
				bvh4Data[newAlt4Ptr + 1] = bvh4.bvh.verts[i1] - v0;
				bvh4Data[newAlt4Ptr + 2] = bvh4.bvh.verts[i2] - v0;
				v0.w = tinybvh_as_float( primIdx );
				bvh4Data[newAlt4Ptr + 0] = v0;
				newAlt4Ptr += 3;
			#endif
			}
		}
		// process interior nodes
		for (int32_t i = 0; i < 4; i++) if (!childNode[i]->isLeaf())
		{
			// childInfo[i] = node.child[i] == 0 ? 0 : GPUFormatBVH4( node.child[i] );
			if (orig.child[i] == 0) childInfo[i] = 0; else
			{
				stack[stackPtr++] = (uint32_t)(((const char*)&nodeBase[3] - (const char*)bvh4Data) / 4 + i);
				stack[stackPtr++] = orig.child[i];
			}
		}
		// store child node bounds, quantized
		const Vec3 extent = orig.aabbMax - orig.aabbMin;
		Vec3 scale;
		scale.x = extent.x > 1e-10f ? (254.999f / extent.x) : 0;
		scale.y = extent.y > 1e-10f ? (254.999f / extent.y) : 0;
		scale.z = extent.z > 1e-10f ? (254.999f / extent.z) : 0;
		uint8_t* slot0 = (uint8_t*)&nodeBase[0] + 12;	// 4 chars
		uint8_t* slot1 = (uint8_t*)&nodeBase[1] + 12;	// 4 chars
		uint8_t* slot2 = (uint8_t*)&nodeBase[2];		// 16 chars
		if (orig.child[0])
		{
			const Vec3 relBMin = childNode[0]->aabbMin - orig.aabbMin, relBMax = childNode[0]->aabbMax - orig.aabbMin;
			slot0[0] = (uint8_t)floorf( relBMin.x * scale.x ), slot1[0] = (uint8_t)ceilf( relBMax.x * scale.x );
			slot2[0] = (uint8_t)floorf( relBMin.y * scale.y ), slot2[4] = (uint8_t)ceilf( relBMax.y * scale.y );
			slot2[8] = (uint8_t)floorf( relBMin.z * scale.z ), slot2[12] = (uint8_t)ceilf( relBMax.z * scale.z );
		}
		if (orig.child[1])
		{
			const Vec3 relBMin = childNode[1]->aabbMin - orig.aabbMin, relBMax = childNode[1]->aabbMax - orig.aabbMin;
			slot0[1] = (uint8_t)floorf( relBMin.x * scale.x ), slot1[1] = (uint8_t)ceilf( relBMax.x * scale.x );
			slot2[1] = (uint8_t)floorf( relBMin.y * scale.y ), slot2[5] = (uint8_t)ceilf( relBMax.y * scale.y );
			slot2[9] = (uint8_t)floorf( relBMin.z * scale.z ), slot2[13] = (uint8_t)ceilf( relBMax.z * scale.z );
		}
		if (orig.child[2])
		{
			const Vec3 relBMin = childNode[2]->aabbMin - orig.aabbMin, relBMax = childNode[2]->aabbMax - orig.aabbMin;
			slot0[2] = (uint8_t)floorf( relBMin.x * scale.x ), slot1[2] = (uint8_t)ceilf( relBMax.x * scale.x );
			slot2[2] = (uint8_t)floorf( relBMin.y * scale.y ), slot2[6] = (uint8_t)ceilf( relBMax.y * scale.y );
			slot2[10] = (uint8_t)floorf( relBMin.z * scale.z ), slot2[14] = (uint8_t)ceilf( relBMax.z * scale.z );
		}
		if (orig.child[3])
		{
			const Vec3 relBMin = childNode[3]->aabbMin - orig.aabbMin, relBMax = childNode[3]->aabbMax - orig.aabbMin;
			slot0[3] = (uint8_t)floorf( relBMin.x * scale.x ), slot1[3] = (uint8_t)ceilf( relBMax.x * scale.x );
			slot2[3] = (uint8_t)floorf( relBMin.y * scale.y ), slot2[7] = (uint8_t)ceilf( relBMax.y * scale.y );
			slot2[11] = (uint8_t)floorf( relBMin.z * scale.z ), slot2[15] = (uint8_t)ceilf( relBMax.z * scale.z );
		}
		// finalize node
		nodeBase[3] = bvhvec4(
			tinybvh_as_float( childInfo[0] ), tinybvh_as_float( childInfo[1] ),
			tinybvh_as_float( childInfo[2] ), tinybvh_as_float( childInfo[3] )
		);
		// pop new work from the stack
		if (retValPos > 0) tinybvh_setlane_u( bvh4Data, retValPos, baseAlt4Ptr );
		if (stackPtr == 0) break;
		nodeIdx = stack[--stackPtr];
		retValPos = stack[--stackPtr];
	}
	usedBlocks = newAlt4Ptr;
}

// IntersectAlt4Nodes. For testing the converted data only; not efficient.
// This code replicates how traversal on GPU happens.
#define SWAP(A,B,C,D) tmp=A,A=B,B=tmp,tmp2=C,C=D,D=tmp2;
struct uchar4 { uint8_t x, y, z, w; };
static uchar4 as_uchar4( const float v ) { return tinybvh_bitcast<uchar4>( v ); }
static uint32_t as_uint( const float v ) { uint32_t t; memcpy( &t, &v, sizeof( t ) ); return t; }
TEMPLATED int32_t BVH4_GPU<Float, Index>::Intersect( Ray& ray ) const
{
	// traverse a blas
	VALIDATE_RAY( ray );
	uint32_t offset = 0, stack[TINYBVH_STACK_SIZE], stackPtr = 0, tmp2 /* for SWAP macro */;
	float cost = 0;
	while (1)
	{
		cost += c_trav;
		// fetch the node
		const bvhvec4 data0 = bvh4Data[offset + 0], data1 = bvh4Data[offset + 1];
		const bvhvec4 data2 = bvh4Data[offset + 2], data3 = bvh4Data[offset + 3];
		// extract aabb
		const Vec3 bmin = data0, extent = data1; // pre-scaled by 1/255
		// reconstruct conservative child aabbs
		const uchar4 d0 = as_uchar4( data0.w ), d1 = as_uchar4( data1.w ), d2 = as_uchar4( data2.x );
		const uchar4 d3 = as_uchar4( data2.y ), d4 = as_uchar4( data2.z ), d5 = as_uchar4( data2.w );
		const Vec3 c0min = bmin + extent * Vec3( d0.x, d2.x, d4.x ), c0max = bmin + extent * Vec3( d1.x, d3.x, d5.x );
		const Vec3 c1min = bmin + extent * Vec3( d0.y, d2.y, d4.y ), c1max = bmin + extent * Vec3( d1.y, d3.y, d5.y );
		const Vec3 c2min = bmin + extent * Vec3( d0.z, d2.z, d4.z ), c2max = bmin + extent * Vec3( d1.z, d3.z, d5.z );
		const Vec3 c3min = bmin + extent * Vec3( d0.w, d2.w, d4.w ), c3max = bmin + extent * Vec3( d1.w, d3.w, d5.w );
		// intersect child aabbs
		const Vec3 t1a = (c0min - ray.O) * ray.rD, t2a = (c0max - ray.O) * ray.rD;
		const Vec3 t1b = (c1min - ray.O) * ray.rD, t2b = (c1max - ray.O) * ray.rD;
		const Vec3 t1c = (c2min - ray.O) * ray.rD, t2c = (c2max - ray.O) * ray.rD;
		const Vec3 t1d = (c3min - ray.O) * ray.rD, t2d = (c3max - ray.O) * ray.rD;
		const Vec3 minta = tinybvh_min( t1a, t2a ), maxta = tinybvh_max( t1a, t2a );
		const Vec3 mintb = tinybvh_min( t1b, t2b ), maxtb = tinybvh_max( t1b, t2b );
		const Vec3 mintc = tinybvh_min( t1c, t2c ), maxtc = tinybvh_max( t1c, t2c );
		const Vec3 mintd = tinybvh_min( t1d, t2d ), maxtd = tinybvh_max( t1d, t2d );
		const float tmina = tinybvh_max( tinybvh_max( tinybvh_max( minta.x, minta.y ), minta.z ), 0.0f );
		const float tminb = tinybvh_max( tinybvh_max( tinybvh_max( mintb.x, mintb.y ), mintb.z ), 0.0f );
		const float tminc = tinybvh_max( tinybvh_max( tinybvh_max( mintc.x, mintc.y ), mintc.z ), 0.0f );
		const float tmind = tinybvh_max( tinybvh_max( tinybvh_max( mintd.x, mintd.y ), mintd.z ), 0.0f );
		const float tmaxa = tinybvh_min( tinybvh_min( tinybvh_min( maxta.x, maxta.y ), maxta.z ), ray.hit.t );
		const float tmaxb = tinybvh_min( tinybvh_min( tinybvh_min( maxtb.x, maxtb.y ), maxtb.z ), ray.hit.t );
		const float tmaxc = tinybvh_min( tinybvh_min( tinybvh_min( maxtc.x, maxtc.y ), maxtc.z ), ray.hit.t );
		const float tmaxd = tinybvh_min( tinybvh_min( tinybvh_min( maxtd.x, maxtd.y ), maxtd.z ), ray.hit.t );
		float dist0 = tmina > tmaxa ? bvh_far<Float> : tmina, dist1 = tminb > tmaxb ? bvh_far<Float> : tminb;
		float dist2 = tminc > tmaxc ? bvh_far<Float> : tminc, dist3 = tmind > tmaxd ? bvh_far<Float> : tmind, tmp;
		// get child node info fields
		uint32_t c0info = as_uint( data3.x ), c1info = as_uint( data3.y );
		uint32_t c2info = as_uint( data3.z ), c3info = as_uint( data3.w );
		if (dist0 < dist2) SWAP( dist0, dist2, c0info, c2info );
		if (dist1 < dist3) SWAP( dist1, dist3, c1info, c3info );
		if (dist0 < dist1) SWAP( dist0, dist1, c0info, c1info );
		if (dist2 < dist3) SWAP( dist2, dist3, c2info, c3info );
		if (dist1 < dist2) SWAP( dist1, dist2, c1info, c2info );
		// process results, starting with farthest child, so nearest ends on top of stack
		uint32_t nextNode = 0;
		uint32_t leaf[4] = { 0, 0, 0, 0 }, leaves = 0;
		if (dist0 < bvh_far<Float>)
		{
			if (c0info & 0x80000000) leaf[leaves++] = c0info; else if (c0info) stack[stackPtr++] = c0info;
		}
		if (dist1 < bvh_far<Float>)
		{
			if (c1info & 0x80000000) leaf[leaves++] = c1info; else if (c1info) stack[stackPtr++] = c1info;
		}
		if (dist2 < bvh_far<Float>)
		{
			if (c2info & 0x80000000) leaf[leaves++] = c2info; else if (c2info) stack[stackPtr++] = c2info;
		}
		if (dist3 < bvh_far<Float>)
		{
			if (c3info & 0x80000000) leaf[leaves++] = c3info; else if (c3info) stack[stackPtr++] = c3info;
		}
		// process encountered leaves, if any
		for (uint32_t i = 0; i < leaves; i++)
		{
			const uint32_t N = (leaf[i] >> 16) & 0x7fff;
			uint32_t triStart = offset + (leaf[i] & 0xffff);
			for (uint32_t j = 0; j < N; j++, triStart += 3)
			{
				cost += c_int;
				const Vec3 e2 = Vec3( bvh4Data[triStart + 2] );
				const Vec3 e1 = Vec3( bvh4Data[triStart + 1] );
				const Vec3 v0 = bvh4Data[triStart + 0];
				MOLLER_TRUMBORE_TEST( ray.hit.t, continue );
				ray.hit.t = t, ray.hit.u = u, ray.hit.v = v;
				ray.hit.prim = as_uint( bvh4Data[triStart + 0].w );
			}
		}
		// continue with nearest node or first node on the stack
		if (nextNode) offset = nextNode; else
		{
			if (!stackPtr) break;
			offset = stack[--stackPtr];
		}
	}
	return (int32_t)cost; // cast to not break interface.
}

// BVH4_AMD_HW implementation
// ----------------------------------------------------------------------------

TEMPLATED BVH4_AMD_HW<Float, Index>::BVH4_AMD_HW( BVH4_AMD_HW&& other ) noexcept
{
	*this = other;
	// The embedded bvh4 must let go too: owned or not, this object now refers to
	// the same buffers, and only one of the two may release them.
	other.bvh4.ReleaseOwnership();
	other.bvh4Data = 0;
	other.allocatedBlocks = other.usedBlocks = 0;
}

// move assignment: release what we hold, then take over 'other'.
TEMPLATED BVH4_AMD_HW<Float, Index>& BVH4_AMD_HW<Float, Index>::operator=( BVH4_AMD_HW&& other ) noexcept
{
	if (this != &other) this->~BVH4_AMD_HW(), new (this) BVH4_AMD_HW( tinybvh_move( other ) );
	return *this;
}

TEMPLATED BVH4_AMD_HW<Float, Index>::~BVH4_AMD_HW()
{
	if (!ownBVH4) bvh4.ReleaseOwnership(); // clear out pointers we don't own.
	AlignedFree( bvh4Data );
}

// forwarders
TEMPLATED void BVH4_AMD_HW<Float, Index>::Build( const bvhvec4* v, const Index p ) { Build( Slice( v, p * 3, sizeof( bvhvec4 ) ) ); }
TEMPLATED void BVH4_AMD_HW<Float, Index>::Build( const bvhvec4* v, const Index* i, const Index p ) { Build( Slice( v, p * 3, sizeof( bvhvec4 ) ), i, p ); }
TEMPLATED void BVH4_AMD_HW<Float, Index>::Build( const Slice& v ) { Build( v, 0, 0 ); }
TEMPLATED void BVH4_AMD_HW<Float, Index>::BuildHQ( const bvhvec4* v, const Index p ) { BuildHQ( Slice( v, p * 3, sizeof( bvhvec4 ) ) ); }
TEMPLATED void BVH4_AMD_HW<Float, Index>::BuildHQ( const bvhvec4* v, const Index* i, const Index p ) { BuildHQ( Slice( v, p * 3, sizeof( bvhvec4 ) ), i, p ); }
TEMPLATED void BVH4_AMD_HW<Float, Index>::BuildHQ( const Slice& v ) { BuildHQ( v, 0, 0 ); }
TEMPLATED void BVH4_AMD_HW<Float, Index>::BuildHQ( const Slice& v, const Index* i, Index p ) { ScopedFlag hq( settings.useSpatialSplits, true ); Build( v, i, p ); }

TEMPLATED void BVH4_AMD_HW<Float, Index>::Build( const Slice& vertices, const Index* indices, Index prims )
{
	// a tree received through ConvertFrom is not ours to rebuild: drop the reference, start afresh.
	if (!ownBVH4) bvh4.DropReference( context ), ownBVH4 = true;
	// propagate settings for this layout to the underlying layout
	this->PassSettingsTo( bvh4 ), this->PassSettingsTo( bvh4.bvh );
	// leaves of one triangle, or of two that share an edge (one triangle node holds such a pair). Spatial
	// splits cannot clip a pair: that build keeps one triangle per leaf.
	if (pairEdges && !settings.useSpatialSplits) bvh4.bvh.BuildPairs( vertices, indices, prims, pairGrowth ); else
	{
		bvh4.bvh.settings.keepSplitting = true; // one triangle per leaf; the build delivers it
	bvh4.bvh.Build( vertices, indices, prims );
		bvh4.bvh.SplitLeafs( 1 ); // a no-op after the build above; returns at once when leaves are this small
	}
	bvh4.leafPrimLimit = 0; // the collapse keeps the leaves as they are
	bvh4.ConvertFrom( bvh4.bvh ); // Convert to 4 Wide
	// convert to AMD format
	ConvertFrom( bvh4 );
}

TEMPLATED void BVH4_AMD_HW<Float, Index>::Optimize( const uint32_t iterations, uint32_t mu )
{
	// a tree received through ConvertFrom is optimized where it is, as in every other layout: the
	// source BVH is the basis for this layout, not a product in its own right.
	bvh4.Optimize( iterations, mu );
	ConvertFrom( bvh4 );
}

TEMPLATED bool BVH4_AMD_HW<Float, Index>::Save( const char* fileName )
{
	std::fstream s{ fileName, s.binary | s.out };
	if (!s) return false;
	const uint32_t header = this->CacheHeader();
	s.write( (char*)&header, sizeof( uint32_t ) );
	s.write( (char*)&triCount, sizeof( Index ) );
	s.write( (char*)this, sizeof( BVH4_AMD_HW ) );
	s.write( (char*)bvh4Data, (size_t)usedBlocks * 16 );
	// write errors may only surface when the stream is flushed
	s.close();
	return !s.fail();
}

TEMPLATED bool BVH4_AMD_HW<Float, Index>::Load( const char* fileName, const Index expectedTris )
{
	// open file and check contents
	std::fstream s{ fileName, s.binary | s.in };
	if (!s) return false;
	BVHContext tmp = context;
	uint32_t header;
	Index fileTriCount;
	s.read( (char*)&header, sizeof( uint32_t ) );
	if (header != this->CacheHeader()) return false;
	s.read( (char*)&fileTriCount, sizeof( Index ) );
	if (fileTriCount != expectedTris) return false;
	// all checks passed: release what *this holds, then overwrite it with the file's image.
	uint32_t* opmapKeep = this->opmap, opmapNKeep = this->opmapN; // opacity maps are caller-owned; keep what was set.
	*this = BVH4_AMD_HW( tmp );
	s.read( (char*)this, sizeof( BVH4_AMD_HW ) );
	context = tmp; // can't load context; function pointers will differ.
	this->opmap = opmapKeep, this->opmapN = opmapNKeep;
	bvh4Data = (bvhvec4*)AlignedAlloc( (size_t)usedBlocks * 16 );
	allocatedBlocks = usedBlocks;
	s.read( (char*)bvh4Data, (size_t)usedBlocks * 16 );
	bvh4.DropReference( context ); // holds raw file data: reset, don't free.
	return true;
}

static inline float tinybvh_half_to_float( const uint32_t h )
{
	const uint32_t s = (h & 0x8000u) << 16, e = (h >> 10) & 31, m = h & 1023;
	if (e == 31) return tinybvh_as_float( s | 0x7f800000u | (m << 13) );
	if (e == 0) return (s ? -5.9604644775390625e-8f : 5.9604644775390625e-8f) * (float)m; // m * 2^-24
	return tinybvh_as_float( s | ((e + 112) << 23) | (m << 13) );
}

// A half within 1 ulp of f, |f| <= 65504; then one step outwards if needed, so the bound stays conservative.
static inline uint32_t tinybvh_half_bound( const float f, const bool up )
{
	const uint32_t b = tinybvh_as_uint( f ), s = (b >> 16) & 0x8000u, a = b & 0x7fffffffu;
	uint32_t h = s;
	if (a >= 0x38800000u) h |= (((a >> 23) - 112) << 10) + ((a >> 13) & 1023) + ((a >> 12) & 1); // normal
	else h |= (uint32_t)(tinybvh_as_float( a ) * 16777216.0f + 0.5f); // denormal: |f| / 2^-24
	const float back = tinybvh_half_to_float( h );
	const bool neg = s != 0, zero = (h & 0x7fffu) == 0;
	if (up && back < f) h = neg ? (zero ? 0x0001u : h - 1) : h + 1;
	if (!up && back > f) h = neg ? h + 1 : (zero ? 0x8001u : h - 1);
	return h;
}

// Triangle node for a leaf: one triangle (type 0), or two that share an edge (type 1). For a pair, v1 and v2
// are the shared vertices; the I and J selectors rotate each triangle back to its original vertex order.
TEMPLATED uint32_t BVH4_AMD_HW<Float, Index>::EncodeLeaf( const uint32_t nodeIdx, uint32_t* dst, const uint32_t parentID ) const
{
	const typename MBVH<4, Float, Index>::MBVHNode& leaf = bvh4.mbvhNode[nodeIdx];
	const BVH& src = bvh4.bvh;
	BVH_FATAL_ERROR_IF( leaf.triCount > 2, "BVH4_AMD_HW::ConvertFrom expected one triangle or one pair per leaf." );
	uint32_t tri[2] = { (uint32_t)src.primIdx[leaf.firstTri], 0 };
	if (leaf.triCount == 2) tri[1] = (uint32_t)src.primIdx[leaf.firstTri + 1];
	Vec3 v[2][3];
	for (uint32_t t = 0; t < leaf.triCount; t++) for (uint32_t k = 0; k < 3; k++)
		v[t][k] = src.verts[src.vertIdx ? src.vertIdx[tri[t] * 3 + k] : tri[t] * 3 + k];
	auto same = []( const Vec3& p, const Vec3& q ) {
		return tinybvh_as_uint( p.x ) == tinybvh_as_uint( q.x ) && tinybvh_as_uint( p.y ) == tinybvh_as_uint( q.y ) && tinybvh_as_uint( p.z ) == tinybvh_as_uint( q.z );
	};
	auto store = [&]( const uint32_t slot, const Vec3& p ) { memcpy( dst + slot * 3, &p.x, 4 ), memcpy( dst + slot * 3 + 1, &p.y, 4 ), memcpy( dst + slot * 3 + 2, &p.z, 4 ); };
	memset( dst, 0, 64 );
	dst[12] = tri[0], dst[14] = parentID;
	if (leaf.triCount == 1)
	{
		for (uint32_t k = 0; k < 3; k++) store( k, v[0][k] );
		dst[15] = 0x89; // I = 1, J = 2: the stored order; opaque
		return NODE_TRIANGLE;
	}
	for (uint32_t i0 = 0; i0 < 3; i0++) for (uint32_t j0 = 0; j0 < 3; j0++)
	{
		const Vec3& e1 = v[0][(i0 + 1) % 3], & e2 = v[0][(i0 + 2) % 3], & f1 = v[1][(j0 + 1) % 3], & f2 = v[1][(j0 + 2) % 3];
		const bool direct = same( f1, e1 ) && same( f2, e2 );
		if (!direct && !(same( f1, e2 ) && same( f2, e1 ))) continue;
		store( 0, v[0][i0] ), store( 1, e1 ), store( 2, e2 ), store( 3, v[1][j0] );
		// tri0 over (v0, v1, v2): vertex x of tri0 is in slot (x - i0) mod 3. The hardware order is (slot 3 - I - J, slot I, slot J).
		const uint32_t i0Sel = (4 - i0) % 3, j0Sel = (5 - i0) % 3;
		// tri1 over (v1, v3, v2): its vertex j0 is v3 (selector 1); the other two are v1 (0) and v2 (2).
		uint32_t sel[3];
		sel[j0] = 1, sel[(j0 + 1) % 3] = direct ? 0 : 2, sel[(j0 + 2) % 3] = direct ? 2 : 0;
		dst[13] = tri[1];
		dst[15] = (i0Sel | (j0Sel << 2) | 0x80) | ((sel[1] | (sel[2] << 2) | 0x80) << 8);
		return NODE_PAIR;
	}
	BVH_FATAL_ERROR_IF( true, "BVH4_AMD_HW::ConvertFrom, a leaf holds two triangles that share no edge." );
	return NODE_TRIANGLE;
}

TEMPLATED void BVH4_AMD_HW<Float, Index>::ConvertFrom( const MBVH<4, Float, Index>& original )
{
	// get a copy of the original bvh4
	if (&original != &bvh4)
	{
		if (ownBVH4) bvh4 = MBVH<4, Float, Index>( context ); else bvh4.DropReference( context );
		ownBVH4 = false; // bvh isn't ours; don't delete in destructor.
	}
	bvh4.ReferenceFrom( original );
	CopyBasePropertiesFrom( bvh4 );
	typedef typename MBVH<4, Float, Index>::MBVHNode Node;
	const Node* node = bvh4.mbvhNode;
	const uint32_t nodeCount = (uint32_t)bvh4.usedNodes, NONE = 0xffffffffu;
	BVH_FATAL_ERROR_IF( node[0].isLeaf(), "BVH4_AMD_HW::ConvertFrom expects an interior root." );
	// 1. Depth first: each node's kind and address. An interior node becomes an fp16 box node (64 B) when
	// half precision barely grows its child boxes, else an fp32 box node (128 B; the root always); a leaf
	// becomes a triangle node (64 B). Each kind has its own region, so nothing needs padding.
	uint32_t* addr = (uint32_t*)AlignedAlloc( (size_t)nodeCount * 4 ); // in 16-byte blocks
	uint32_t* parent = (uint32_t*)AlignedAlloc( (size_t)nodeCount * 4 );
	uint32_t* order = (uint32_t*)AlignedAlloc( (size_t)nodeCount * 4 ), orderCount = 0;
	uint32_t* stack = (uint32_t*)AlignedAlloc( (size_t)nodeCount * 4 ), stackPtr = 1;
	uint8_t* kind = (uint8_t*)AlignedAlloc( nodeCount );
	uint32_t count[6] = {};
	stack[0] = 0, parent[0] = NONE;
	while (stackPtr > 0)
	{
		const uint32_t idx = stack[--stackPtr];
		order[orderCount++] = idx;
		const Node& n = node[idx];
		if (n.isLeaf()) { kind[idx] = n.triCount == 2 ? NODE_PAIR : NODE_TRIANGLE, count[kind[idx]]++; continue; }
		bool half = idx != 0; // each child box may grow by fp16Growth at most: a small one hides in a sum
		for (int i = 0; i < 4; i++) if (n.child[i] != 0)
		{
			parent[n.child[i]] = idx, stack[stackPtr++] = (uint32_t)n.child[i];
			const Vec3 lo = node[n.child[i]].aabbMin, hi = node[n.child[i]].aabbMax;
			for (int a = 0; a < 3; a++) half = half && lo[a] >= -65504 && hi[a] <= 65504;
			if (!half) continue;
			Vec3 lo16, hi16;
			for (int a = 0; a < 3; a++)
				lo16[a] = tinybvh_half_to_float( tinybvh_half_bound( (float)lo[a], false ) ), hi16[a] = tinybvh_half_to_float( tinybvh_half_bound( (float)hi[a], true ) );
			half = Base::SA( lo16, hi16 ) <= fp16Growth * Base::SA( lo, hi );
		}
		kind[idx] = half ? NODE_BOX16 : NODE_BOX32, count[kind[idx]]++;
	}
	AlignedFree( stack );
	const uint32_t box16Base = count[NODE_BOX32] * 8, triBase = box16Base + count[NODE_BOX16] * 4;
	const uint32_t tableBase = triBase + (count[NODE_TRIANGLE] + count[NODE_PAIR]) * 4;
	const uint64_t blocks64 = (uint64_t)tableBase + (count[NODE_BOX16] + 3) / 4;
	// Node IDs hold 32-bit byte offsets, so the tree must stay below 4 GB (2^28 blocks).
	BVH_FATAL_ERROR_IF( blocks64 > (1ull << 28), "BVH4_AMD_HW::ConvertFrom, BVH exceeds the 4 GB addressable by node IDs." );
	uint32_t next[6] = { triBase, 0, 0, 0, box16Base, 0 };
	for (uint32_t i = 0; i < orderCount; i++)
	{
		const uint32_t k = kind[order[i]], region = k == NODE_PAIR ? NODE_TRIANGLE : k;
		addr[order[i]] = next[region], next[region] += k == NODE_BOX32 ? 8 : 4;
	}
	if (allocatedBlocks < (uint32_t)blocks64)
	{
		AlignedFree( bvh4Data );
		bvh4Data = (bvhvec4*)AlignedAlloc( (size_t)blocks64 * 16 );
		allocatedBlocks = (uint32_t)blocks64;
	}
	usedBlocks = (uint32_t)blocks64;
	memset( bvh4Data + tableBase, 0, ((size_t)usedBlocks - tableBase) * 16 );
	// 2. Write the nodes. An fp16 box node has no spare bytes for TinyBVH's parent ID, used by the kernels to
	// recover from a stack overflow: those go in a table after the triangle nodes, found through the root.
	uint32_t* table = (uint32_t*)(bvh4Data + tableBase);
	const uint32_t tasks = Base::TaskCount( this->PoolAvailable(), orderCount, 4096, 256 );
	this->ParallelFor( tasks > 1, tasks, [&]( const uint32_t s ) {
		for (uint32_t i = (uint32_t)Base::SliceStart( orderCount, s, tasks ); i < (uint32_t)Base::SliceStart( orderCount, s + 1, tasks ); i++)
	{
			const uint32_t idx = order[i], k = kind[idx];
			uint32_t* w = (uint32_t*)(bvh4Data + addr[idx]);
			const uint32_t parentID = idx == 0 ? NONE : PackNodeID( addr[parent[idx]] * 16, kind[parent[idx]] );
			if (k == NODE_TRIANGLE || k == NODE_PAIR) { EncodeLeaf( idx, w, parentID ); continue; }
			const Node& n = node[idx];
			for (int c = 0; c < 4; c++)
		{
				const uint32_t child = (uint32_t)n.child[c];
				w[c] = child == 0 ? NONE : PackNodeID( addr[child] * 16, kind[child] );
				const Vec3 lo = child == 0 ? Vec3( 3.4028235e38f ) : Vec3( node[child].aabbMin ); // empty: inverted
				const Vec3 hi = child == 0 ? Vec3( -3.4028235e38f ) : Vec3( node[child].aabbMax );
				if (k == NODE_BOX32) for (int a = 0; a < 3; a++) memcpy( w + 4 + c * 6 + a, &lo[a], 4 ), memcpy( w + 7 + c * 6 + a, &hi[a], 4 );
			else
				{
					uint32_t h[6] = { 0x7bffu, 0x7bffu, 0x7bffu, 0xfbffu, 0xfbffu, 0xfbffu }; // empty: +65504, -65504
					if (child != 0) for (int a = 0; a < 3; a++) h[a] = tinybvh_half_bound( (float)lo[a], false ), h[a + 3] = tinybvh_half_bound( (float)hi[a], true );
					w[4 + c * 3] = h[0] | (h[1] << 16), w[5 + c * 3] = h[2] | (h[3] << 16), w[6 + c * 3] = h[4] | (h[5] << 16);
				}
			}
			if (k == NODE_BOX16) { table[(addr[idx] - box16Base) / 4] = parentID; continue; }
			w[28] = 0, w[29] = idx == 0 ? box16Base / 4 : 0, w[30] = idx == 0 ? tableBase * 4 : 0, w[31] = parentID;
		}
	} );
	AlignedFree( addr ), AlignedFree( parent ), AlignedFree( order ), AlignedFree( kind );
}

// Vertex order per GPURT: type k selects the slots (v0, v1, v2) or (v1, v3, v2); the I and J selectors
// in byte k of the hardware ID at byte 60 rotate them. The primitive ID of triangle k is at byte 48 + 4k.
TEMPLATED void BVH4_AMD_HW<Float, Index>::NodeTriangle( const void* node, const uint32_t k, Vec3& v0, Vec3& v1, Vec3& v2, uint32_t& prim )
{
	const float* f = (const float*)node;
	const uint32_t* w = (const uint32_t*)node, slots = k ? 0x231u : 0x210u;
	const uint32_t i = (w[15] >> (8 * k)) & 3, j = (w[15] >> (8 * k + 2)) & 3, order[3] = { 3 - i - j, i, j };
	Vec3* out[3] = { &v0, &v1, &v2 };
	for (int c = 0; c < 3; c++)
	{
		const uint32_t s = (slots >> (order[c] * 4)) & 15;
		*out[c] = Vec3( f[s * 3], f[s * 3 + 1], f[s * 3 + 2] );
		}
	prim = w[12 + k];
}

TEMPLATED int32_t BVH4_AMD_HW<Float, Index>::Intersect( Ray& ray ) const
{
	struct Entry { uint32_t id; float t; } stack[TINYBVH_STACK_SIZE * 4], hit[4];
	const uint8_t* base = (const uint8_t*)bvh4Data;
	uint32_t stackPtr = 0, id = PackNodeID( 0, NODE_BOX32 ), steps = 0;
	while (1)
	{
		const uint32_t type = id & 7;
		const uint8_t* node = base + ((size_t)(id & ~7u) << 3);
		steps++;
		if (type == NODE_BOX32 || type == NODE_BOX16)
		{
			const uint32_t* w = (const uint32_t*)node;
			uint32_t hits = 0;
			for (uint32_t c = 0; c < 4; c++)
			{
				if (w[c] == 0xffffffffu) continue;
				Vec3 bmin, bmax;
				if (type == NODE_BOX32)
		{
					const float* b = (const float*)(node + 16 + c * 24);
					bmin = Vec3( b[0], b[1], b[2] ), bmax = Vec3( b[3], b[4], b[5] );
				}
				else
			{
					const uint32_t* h = w + 4 + c * 3; // x, y, z min, then x, y, z max, as halfs
					bmin = Vec3( tinybvh_half_to_float( h[0] & 0xffff ), tinybvh_half_to_float( h[0] >> 16 ), tinybvh_half_to_float( h[1] & 0xffff ) );
					bmax = Vec3( tinybvh_half_to_float( h[1] >> 16 ), tinybvh_half_to_float( h[2] & 0xffff ), tinybvh_half_to_float( h[2] >> 16 ) );
			}
				const float t = tinybvh_intersect_aabb( ray, bmin, bmax );
				if (t >= BVH_FAR) continue;
				uint32_t j = hits++;
				for (; j > 0 && hit[j - 1].t > t; j--) hit[j] = hit[j - 1];
				hit[j] = { w[c], t };
			}
			BVH_FATAL_ERROR_IF( stackPtr + hits > TINYBVH_STACK_SIZE * 4, "BVH4_AMD_HW::Intersect, stack overflow." );
			while (hits > 0) stack[stackPtr++] = hit[--hits]; // nearest on top
		}
		else for (uint32_t k = 0; k <= type; k++) // a pair (type 1) is tested as type 1, then as type 0
		{
			Vec3 v0, v1, v2;
			uint32_t prim;
			NodeTriangle( node, k, v0, v1, v2, prim );
			this->IntersectTri( ray, (Index)prim, v0, v1, v2 );
		}
		while (stackPtr > 0 && stack[stackPtr - 1].t >= ray.hit.t) stackPtr--;
		if (stackPtr == 0) break;
		id = stack[--stackPtr].id;
	}
	return (int32_t)steps;
}

// BVH6_INTEL_HW implementation
// ----------------------------------------------------------------------------

TEMPLATED BVH6_INTEL_HW<Float, Index>::BVH6_INTEL_HW( BVH6_INTEL_HW&& other ) noexcept
{
	*this = other;
	other.bvh6.ReleaseOwnership();
	other.rtasData = 0;
	other.allocatedBlocks = other.usedBlocks = 0;
}

TEMPLATED BVH6_INTEL_HW<Float, Index>& BVH6_INTEL_HW<Float, Index>::operator=( BVH6_INTEL_HW&& other ) noexcept
{
	if (this != &other) this->~BVH6_INTEL_HW(), new (this) BVH6_INTEL_HW( tinybvh_move( other ) );
	return *this;
}

TEMPLATED BVH6_INTEL_HW<Float, Index>::~BVH6_INTEL_HW()
{
	if (!ownBVH6) bvh6.ReleaseOwnership(); // clear out pointers we don't own.
	AlignedFree( rtasData );
}

// forwarders
TEMPLATED void BVH6_INTEL_HW<Float, Index>::Build( const bvhvec4* v, const Index p ) { Build( Slice( v, p * 3, sizeof( bvhvec4 ) ) ); }
TEMPLATED void BVH6_INTEL_HW<Float, Index>::Build( const bvhvec4* v, const Index* i, const Index p ) { Build( Slice( v, p * 3, sizeof( bvhvec4 ) ), i, p ); }
TEMPLATED void BVH6_INTEL_HW<Float, Index>::Build( const Slice& v ) { Build( v, 0, 0 ); }
TEMPLATED void BVH6_INTEL_HW<Float, Index>::BuildHQ( const bvhvec4* v, const Index p ) { BuildHQ( Slice( v, p * 3, sizeof( bvhvec4 ) ) ); }
TEMPLATED void BVH6_INTEL_HW<Float, Index>::BuildHQ( const bvhvec4* v, const Index* i, const Index p ) { BuildHQ( Slice( v, p * 3, sizeof( bvhvec4 ) ), i, p ); }
TEMPLATED void BVH6_INTEL_HW<Float, Index>::BuildHQ( const Slice& v ) { BuildHQ( v, 0, 0 ); }
TEMPLATED void BVH6_INTEL_HW<Float, Index>::BuildHQ( const Slice& v, const Index* i, Index p ) { ScopedFlag hq( settings.useSpatialSplits, true ); Build( v, i, p ); }

TEMPLATED void BVH6_INTEL_HW<Float, Index>::Build( const Slice& vertices, const Index* indices, Index prims )
{
	if (!ownBVH6) bvh6.DropReference( context ), ownBVH6 = true;
	this->PassSettingsTo( bvh6 ), this->PassSettingsTo( bvh6.bvh );
	bvh6.bvh.Build( vertices, indices, prims );
	bvh6.bvh.SplitLeafs( LEAF_TRIS );
	bvh6.leafPrimLimit = LEAF_TRIS; // the collapse may merge small subtrees into one fat leaf,
	bvh6.leafCostScale = (Float)0.1; // which is cheap: its children are culled per quad group
	bvh6.ConvertFrom( bvh6.bvh );
	ConvertFrom( bvh6 );
}

TEMPLATED void BVH6_INTEL_HW<Float, Index>::Optimize( const uint32_t iterations, uint32_t mu )
{
	bvh6.Optimize( iterations, mu );
	ConvertFrom( bvh6 );
}

TEMPLATED bool BVH6_INTEL_HW<Float, Index>::Save( const char* fileName )
{
	std::fstream s{ fileName, s.binary | s.out };
	if (!s) return false;
	const uint32_t header = this->CacheHeader();
	s.write( (char*)&header, sizeof( uint32_t ) );
	s.write( (char*)&triCount, sizeof( Index ) );
	s.write( (char*)this, sizeof( BVH6_INTEL_HW ) );
	s.write( (char*)rtasData, (size_t)usedBlocks * 64 );
	s.close();
	return !s.fail();
}

TEMPLATED bool BVH6_INTEL_HW<Float, Index>::Load( const char* fileName, const Index expectedTris )
{
	std::fstream s{ fileName, s.binary | s.in };
	if (!s) return false;
	BVHContext tmp = context;
	uint32_t header;
	Index fileTriCount;
	s.read( (char*)&header, sizeof( uint32_t ) );
	if (header != this->CacheHeader()) return false;
	s.read( (char*)&fileTriCount, sizeof( Index ) );
	if (fileTriCount != expectedTris) return false;
	uint32_t* opmapKeep = this->opmap, opmapNKeep = this->opmapN;
	*this = BVH6_INTEL_HW( tmp );
	s.read( (char*)this, sizeof( BVH6_INTEL_HW ) );
	context = tmp;
	this->opmap = opmapKeep, this->opmapN = opmapNKeep;
	rtasData = (bvhvec4*)AlignedAlloc( (size_t)usedBlocks * 64 );
	allocatedBlocks = usedBlocks;
	s.read( (char*)rtasData, (size_t)usedBlocks * 64 );
	bvh6.DropReference( context ); // holds raw file data: reset, don't free.
	return true;
}

// Quantization as in Intel's InternalNode6: grow the box by an ulp of its largest coordinate,
// then fit a grid of 256 steps of 2^(exp-8) per axis.
static inline void tinybvh_intel_conservative( bvhvec3& bmin, bvhvec3& bmax )
{
	const float a = tinybvh_max( tinybvh_max( fabsf( bmin.x ), fabsf( bmin.y ) ), fabsf( bmin.z ) );
	const float b = tinybvh_max( tinybvh_max( fabsf( bmax.x ), fabsf( bmax.y ) ), fabsf( bmax.z ) );
	const float err = 1.1920929e-7f * tinybvh_max( a, b );
	bmin = bmin - bvhvec3( err ), bmax = bmax + bvhvec3( err );
}

TEMPLATED void BVH6_INTEL_HW<Float, Index>::InitNode( IntelNode6& node, bvhvec3 bmin, bvhvec3 bmax, const uint8_t type )
{
	memset( &node, 0, sizeof( IntelNode6 ) );
	node.nodeType = type, node.nodeMask = 0xff;
	for (int i = 0; i < 6; i++) node.q[0][i] = node.q[2][i] = node.q[4][i] = 0x80; // all children empty
	tinybvh_intel_conservative( bmin, bmax );
	const bvhvec3 len = (bmax - bmin) * (1.0f + 1.1920929e-7f);
	for (int a = 0; a < 3; a++)
	{
		int e;
		const float m = frexpf( len[a], &e );
		e += m > 255.0f / 256.0f;
		node.exp[a] = (int8_t)tinybvh_clamp( e, -128, 127 );
		node.lower[a] = bmin[a];
	}
}

TEMPLATED void BVH6_INTEL_HW<Float, Index>::SetChildBounds( IntelNode6& node, const uint32_t i, bvhvec3 bmin, bvhvec3 bmax )
{
	tinybvh_intel_conservative( bmin, bmax );
	for (int a = 0; a < 3; a++)
	{
		const float lo = ldexpf( bmin[a] - node.lower[a], 8 - node.exp[a] );
		const float hi = ldexpf( bmax[a] - node.lower[a], 8 - node.exp[a] );
		node.q[a * 2][i] = (uint8_t)tinybvh_clamp( floorf( lo ), 0.0f, 255.0f );
		node.q[a * 2 + 1][i] = (uint8_t)tinybvh_clamp( ceilf( hi ), 0.0f, 255.0f );
	}
}

TEMPLATED void BVH6_INTEL_HW<Float, Index>::ChildBounds( const IntelNode6& node, const uint32_t i, bvhvec3& bmin, bvhvec3& bmax )
{
	for (int a = 0; a < 3; a++)
		bmin[a] = node.lower[a] + ldexpf( (float)node.q[a * 2][i], node.exp[a] - 8 ),
		bmax[a] = node.lower[a] + ldexpf( (float)node.q[a * 2 + 1][i], node.exp[a] - 8 );
}

// Writes a fat-leaf node at dstBlock: triangles are paired into quads, which are spread over
// up to 6 children of at most 3 contiguous quads each. Returns the next free block.
TEMPLATED uint32_t BVH6_INTEL_HW<Float, Index>::EmitFatLeaf( const uint32_t srcNode, const uint32_t dstBlock, uint32_t blockPtr )
{
	const typename MBVH<6, Float, Index>::MBVHNode& leaf = bvh6.mbvhNode[srcNode];
	const BVH& src = bvh6.bvh;
	const uint32_t n = (uint32_t)leaf.triCount;
	BVH_FATAL_ERROR_IF( n > 18, "BVH6_INTEL_HW::ConvertFrom, leaf exceeds 18 triangles." );
	uint32_t prim[18], vi[18][3];
	for (uint32_t i = 0; i < n; i++)
	{
		uint32_t p = (uint32_t)src.primIdx[leaf.firstTri + i], j = i;
		for (; j > 0 && prim[j - 1] > p; j--) prim[j] = prim[j - 1];
		prim[j] = p; // ascending, so the second triangle of a pair has the larger index
	}
	for (uint32_t i = 0; i < n; i++) for (uint32_t k = 0; k < 3; k++)
		vi[i][k] = src.vertIdx ? (uint32_t)src.vertIdx[prim[i] * 3 + k] : prim[i] * 3 + k;
	auto same = [&]( const uint32_t x, const uint32_t y ) {
		if (src.vertIdx) return x == y;
		const bvhvec4 p = src.verts[x], q = src.verts[y];
		return tinybvh_as_uint( p.x ) == tinybvh_as_uint( q.x ) && tinybvh_as_uint( p.y ) == tinybvh_as_uint( q.y ) &&
			tinybvh_as_uint( p.z ) == tinybvh_as_uint( q.z );
	};
	// pair triangles sharing an edge; the hardware stores the second index as a 5-bit delta.
	struct Quad { uint32_t a, b, fresh; uint8_t j[3]; } quad[18];
	bool used[18] = {};
	uint32_t Q = 0;
	for (uint32_t i = 0; i < n; i++) if (!used[i])
	{
		Quad& qd = quad[Q++];
		qd.a = qd.b = i, qd.fresh = 0, qd.j[0] = qd.j[1] = qd.j[2] = 0, used[i] = true;
		for (uint32_t k = i + 1; k < n; k++)
		{
			if (used[k] || prim[k] == prim[i] || prim[k] - prim[i] > 31) continue;
			uint8_t j[3];
			uint32_t freshCount = 0, fresh = 0;
			for (uint32_t c = 0; c < 3; c++)
			{
				j[c] = 3;
				for (uint8_t d = 0; d < 3; d++) if (same( vi[k][c], vi[i][d] )) { j[c] = d; break; }
				if (j[c] == 3) freshCount++, fresh = c;
			}
			if (freshCount != 1) continue;
			qd.b = k, qd.fresh = fresh, qd.j[0] = j[0], qd.j[1] = j[1], qd.j[2] = j[2], used[k] = true;
			break;
		}
	}
	// quad bounds, clipped to the leaf: with spatial splits the leaf box covers part of a triangle.
	bvhvec3 qmin[18], qmax[18], qc[18];
	const bvhvec3 lmin = leaf.aabbMin, lmax = leaf.aabbMax;
	for (uint32_t i = 0; i < Q; i++)
	{
		bvhvec3 bmin( BVH_FAR ), bmax( -BVH_FAR );
		for (uint32_t k = 0; k < 3; k++) bmin = tinybvh_min( bmin, bvhvec3( src.verts[vi[quad[i].a][k]] ) ), bmax = tinybvh_max( bmax, bvhvec3( src.verts[vi[quad[i].a][k]] ) );
		if (quad[i].b != quad[i].a)
		{
			const bvhvec3 v3 = src.verts[vi[quad[i].b][quad[i].fresh]];
			bmin = tinybvh_min( bmin, v3 ), bmax = tinybvh_max( bmax, v3 );
		}
		const bvhvec3 cmin = tinybvh_max( bmin, lmin ), cmax = tinybvh_min( bmax, lmax );
		const bool empty = cmin.x > cmax.x || cmin.y > cmax.y || cmin.z > cmax.z;
		qmin[i] = empty ? lmin : cmin, qmax[i] = empty ? lmax : cmax, qc[i] = (qmin[i] + qmax[i]) * 0.5f;
	}
	// more quads than children: group them along the longest axis.
	uint32_t order[18];
	for (uint32_t i = 0; i < Q; i++) order[i] = i;
	if (Q > 6)
	{
		const bvhvec3 e = lmax - lmin;
		const int axis = e.x > e.y && e.x > e.z ? 0 : (e.y > e.z ? 1 : 2);
		for (uint32_t i = 1; i < Q; i++)
		{
			const uint32_t o = order[i];
			uint32_t j = i;
			for (; j > 0 && qc[order[j - 1]][axis] > qc[o][axis]; j--) order[j] = order[j - 1];
			order[j] = o;
		}
	}
	const uint32_t groups = tinybvh_min( Q, 6u );
	uint32_t gFirst[6], gCount[6], gOrder[6];
	bvhvec3 gmin[6], gmax[6], nmin( BVH_FAR ), nmax( -BVH_FAR );
	float gArea[6];
	for (uint32_t g = 0, first = 0; g < groups; g++)
	{
		gFirst[g] = first, gCount[g] = Q / groups + (g < Q % groups ? 1 : 0), first += gCount[g];
		gmin[g] = bvhvec3( BVH_FAR ), gmax[g] = bvhvec3( -BVH_FAR );
		for (uint32_t k = 0; k < gCount[g]; k++)
			gmin[g] = tinybvh_min( gmin[g], qmin[order[gFirst[g] + k]] ), gmax[g] = tinybvh_max( gmax[g], qmax[order[gFirst[g] + k]] );
		nmin = tinybvh_min( nmin, gmin[g] ), nmax = tinybvh_max( nmax, gmax[g] );
		gArea[g] = tinybvh_halfarea( gmax[g] - gmin[g] );
		uint32_t j = g; // largest child first, as in Intel's builder
		for (; j > 0 && gArea[gOrder[j - 1]] < gArea[g]; j--) gOrder[j] = gOrder[j - 1];
		gOrder[j] = g;
	}
	IntelNode6& node = *(IntelNode6*)(rtasData + (size_t)dstBlock * 4);
	InitNode( node, nmin, nmax, NODE_QUAD );
	node.childOffset = (int32_t)(blockPtr - dstBlock);
	for (uint32_t c = 0; c < groups; c++)
	{
		const uint32_t g = gOrder[c];
		node.childData[c] = (uint8_t)(c == groups - 1 ? 0 : gCount[g]);
		SetChildBounds( node, c, gmin[g], gmax[g] );
		for (uint32_t k = 0; k < gCount[g]; k++)
		{
			const Quad& qd = quad[order[gFirst[g] + k]];
			IntelQuadLeaf& ql = *(IntelQuadLeaf*)(rtasData + (size_t)blockPtr++ * 4);
			const bool paired = qd.b != qd.a, last = k == gCount[g] - 1;
			ql.shaderGeomMask = 0xffu << 24;
			ql.geomIndexFlags = 1u << 30; // opaque
			ql.primIndex0 = prim[qd.a];
			// an unpaired triangle uses delta 1: delta 0 selects the hardware's quad UV mode.
			ql.pairInfo = (paired ? prim[qd.b] - prim[qd.a] : 1u) | ((uint32_t)qd.j[0] << 16) |
				((uint32_t)qd.j[1] << 18) | ((uint32_t)qd.j[2] << 20) | ((uint32_t)last << 22);
			for (uint32_t v = 0; v < 4; v++)
			{
				const bvhvec4 p = src.verts[v < 3 ? vi[qd.a][v] : (paired ? vi[qd.b][qd.fresh] : vi[qd.a][2])];
				ql.v[v][0] = p.x, ql.v[v][1] = p.y, ql.v[v][2] = p.z;
			}
		}
	}
	return blockPtr;
}

TEMPLATED void BVH6_INTEL_HW<Float, Index>::ConvertFrom( const MBVH<6, Float, Index>& original )
{
	if (&original != &bvh6)
	{
		if (ownBVH6) bvh6 = MBVH<6, Float, Index>( context ); else bvh6.DropReference( context );
		ownBVH6 = false; // bvh isn't ours; don't delete in destructor.
	}
	bvh6.ReferenceFrom( original );
	CopyBasePropertiesFrom( bvh6 );
	// one block per node, one per quad at most, plus the 128-byte header.
	uint64_t blocks64 = 3 + (uint64_t)bvh6.usedNodes;
	for (Index i = 0; i < bvh6.usedNodes; i++) if (bvh6.mbvhNode[i].isLeaf()) blocks64 += bvh6.mbvhNode[i].triCount;
	BVH_FATAL_ERROR_IF( blocks64 > (1ull << 31), "BVH6_INTEL_HW::ConvertFrom, BVH exceeds the range of child offsets." );
	const uint32_t blocksNeeded = (uint32_t)blocks64;
	if (allocatedBlocks < blocksNeeded)
	{
		AlignedFree( rtasData );
		rtasData = (bvhvec4*)AlignedAlloc( (size_t)blocksNeeded * 64 );
		allocatedBlocks = blocksNeeded;
	}
	memset( rtasData, 0, (size_t)blocksNeeded * 64 );
	IntelHeader& header = *(IntelHeader*)rtasData;
	header.rtasFormat = 1; // ZE_RTAS_FORMAT_DG2
	header.nodeDataStart = header.nodeDataCur = header.leafDataStart = header.leafDataCur = 2;
	header.proceduralDataStart = header.proceduralDataCur = header.backPointerDataStart = header.backPointerDataEnd = 2;
	header.numTimeSegments = 1;
	if (bvh6.usedNodes == 0 || bvh6.triCount == 0)
	{
		InitNode( *(IntelNode6*)(rtasData + 8), bvhvec3( 0 ), bvhvec3( 0 ), NODE_INTERNAL );
		usedBlocks = 3;
		return;
	}
	const bvhvec3 rmin = bvh6.mbvhNode[0].aabbMin, rmax = bvh6.mbvhNode[0].aabbMax;
	for (int a = 0; a < 3; a++) header.bounds[a] = rmin[a], header.bounds[a + 3] = rmax[a];
	// depth-first; the children of a node are written as one contiguous run.
	uint32_t stack[1024], stackPtr = 0, blockPtr = 3;
	stack[stackPtr++] = 0, stack[stackPtr++] = 2;
	while (stackPtr > 0)
	{
		const uint32_t dstBlock = stack[--stackPtr], srcNode = stack[--stackPtr];
		const typename MBVH<6, Float, Index>::MBVHNode& orig = bvh6.mbvhNode[srcNode];
		if (orig.isLeaf()) { blockPtr = EmitFatLeaf( srcNode, dstBlock, blockPtr ); continue; }
		uint32_t child[6], k = 0;
		bvhvec3 bmin( BVH_FAR ), bmax( -BVH_FAR );
		for (uint32_t i = 0; i < 6; i++) if (orig.child[i] != 0)
		{
			const typename MBVH<6, Float, Index>::MBVHNode& c = bvh6.mbvhNode[orig.child[i]];
			child[k++] = (uint32_t)orig.child[i];
			bmin = tinybvh_min( bmin, bvhvec3( c.aabbMin ) ), bmax = tinybvh_max( bmax, bvhvec3( c.aabbMax ) );
		}
		IntelNode6& node = *(IntelNode6*)(rtasData + (size_t)dstBlock * 4);
		InitNode( node, bmin, bmax, NODE_INTERNAL );
		node.childOffset = (int32_t)(blockPtr - dstBlock);
		BVH_FATAL_ERROR_IF( stackPtr + 2 * k > 1024, "BVH6_INTEL_HW::ConvertFrom, conversion stack overflow." );
		for (uint32_t j = 0; j < k; j++)
		{
			const typename MBVH<6, Float, Index>::MBVHNode& c = bvh6.mbvhNode[child[j]];
			node.childData[j] = (uint8_t)(j == k - 1 ? 0 : 1); // child type 0: internal
			SetChildBounds( node, j, c.aabbMin, c.aabbMax );
			stack[stackPtr++] = child[j], stack[stackPtr++] = blockPtr + j;
		}
		blockPtr += k;
	}
	usedBlocks = blockPtr;
}

TEMPLATED int32_t BVH6_INTEL_HW<Float, Index>::Intersect( Ray& ray ) const
{
	struct Entry { uint32_t block; float t; } stack[256], hit[6];
	uint32_t stackPtr = 0, block = 2, steps = 0;
	while (1)
	{
		const IntelNode6& node = *(const IntelNode6*)(rtasData + (size_t)block * 4);
		uint32_t childBlock = (uint32_t)((int64_t)block + node.childOffset), hits = 0;
		steps++;
		for (uint32_t i = 0; i < 6; childBlock += node.childData[i++] & 3)
		{
			if (!ChildValid( node, i )) continue;
			bvhvec3 bmin, bmax;
			ChildBounds( node, i, bmin, bmax );
			const float t = tinybvh_intersect_aabb( ray, bmin, bmax );
			if (t >= BVH_FAR) continue;
			const uint32_t type = node.nodeType == NODE_INTERNAL ? (node.childData[i] >> 2) & 15 : node.nodeType;
			if (type != NODE_QUAD)
			{
				uint32_t j = hits++;
				for (; j > 0 && hit[j - 1].t > t; j--) hit[j] = hit[j - 1];
				hit[j] = { childBlock, t };
				continue;
			}
			for (const IntelQuadLeaf* ql = (const IntelQuadLeaf*)(rtasData + (size_t)childBlock * 4);; ql++)
			{
				const Vec3 v[4] = { Vec3( ql->v[0][0], ql->v[0][1], ql->v[0][2] ), Vec3( ql->v[1][0], ql->v[1][1], ql->v[1][2] ),
					Vec3( ql->v[2][0], ql->v[2][1], ql->v[2][2] ), Vec3( ql->v[3][0], ql->v[3][1], ql->v[3][2] ) };
				const uint32_t info = ql->pairInfo, j0 = (info >> 16) & 3, j1 = (info >> 18) & 3, j2 = (info >> 20) & 3;
				this->IntersectTri( ray, (Index)ql->primIndex0, v[0], v[1], v[2] );
				if (j0 | j1 | j2) this->IntersectTri( ray, (Index)(ql->primIndex0 + (info & 31)), v[j0], v[j1], v[j2] );
				if (info & (1u << 22)) break;
			}
		}
		BVH_FATAL_ERROR_IF( stackPtr + hits > 256, "BVH6_INTEL_HW::Intersect, stack overflow." );
		while (hits > 0) stack[stackPtr++] = hit[--hits]; // nearest on top
		while (stackPtr > 0 && stack[stackPtr - 1].t >= ray.hit.t) stackPtr--;
		if (stackPtr == 0) break;
		block = stack[--stackPtr].block;
	}
	return (int32_t)steps;
}

// BVH12_NVIDIA_HW implementation
// ----------------------------------------------------------------------------

TEMPLATED BVH12_NVIDIA_HW<Float, Index>::BVH12_NVIDIA_HW( BVH12_NVIDIA_HW&& other ) noexcept
{
	*this = other;
	other.bvh12.ReleaseOwnership();
	other.rtasData = 0;
	other.allocatedLines = other.usedLines = 0;
}

TEMPLATED BVH12_NVIDIA_HW<Float, Index>& BVH12_NVIDIA_HW<Float, Index>::operator=( BVH12_NVIDIA_HW&& other ) noexcept
{
	if (this != &other) this->~BVH12_NVIDIA_HW(), new (this) BVH12_NVIDIA_HW( tinybvh_move( other ) );
	return *this;
}

TEMPLATED BVH12_NVIDIA_HW<Float, Index>::~BVH12_NVIDIA_HW()
{
	if (!ownBVH12) bvh12.ReleaseOwnership(); // clear out pointers we don't own.
	AlignedFree( rtasData );
}

// forwarders
TEMPLATED void BVH12_NVIDIA_HW<Float, Index>::Build( const bvhvec4* v, const Index p ) { Build( Slice( v, p * 3, sizeof( bvhvec4 ) ) ); }
TEMPLATED void BVH12_NVIDIA_HW<Float, Index>::Build( const bvhvec4* v, const Index* i, const Index p ) { Build( Slice( v, p * 3, sizeof( bvhvec4 ) ), i, p ); }
TEMPLATED void BVH12_NVIDIA_HW<Float, Index>::Build( const Slice& v ) { Build( v, 0, 0 ); }
TEMPLATED void BVH12_NVIDIA_HW<Float, Index>::BuildHQ( const bvhvec4* v, const Index p ) { BuildHQ( Slice( v, p * 3, sizeof( bvhvec4 ) ) ); }
TEMPLATED void BVH12_NVIDIA_HW<Float, Index>::BuildHQ( const bvhvec4* v, const Index* i, const Index p ) { BuildHQ( Slice( v, p * 3, sizeof( bvhvec4 ) ), i, p ); }
TEMPLATED void BVH12_NVIDIA_HW<Float, Index>::BuildHQ( const Slice& v ) { BuildHQ( v, 0, 0 ); }
TEMPLATED void BVH12_NVIDIA_HW<Float, Index>::BuildHQ( const Slice& v, const Index* i, Index p ) { ScopedFlag hq( settings.useSpatialSplits, true ); Build( v, i, p ); }

TEMPLATED void BVH12_NVIDIA_HW<Float, Index>::Build( const Slice& vertices, const Index* indices, Index prims )
{
	if (!ownBVH12) bvh12.DropReference( context ), ownBVH12 = true;
	this->PassSettingsTo( bvh12 ), this->PassSettingsTo( bvh12.bvh );
	bvh12.bvh.Build( vertices, indices, prims );
	bvh12.bvh.SplitLeafs( LEAF_TRIS );
	bvh12.leafPrimLimit = LEAF_TRIS;
	bvh12.leafCostScale = (Float)0.1; // leaves share blocks, whose triangles are tested together
	bvh12.ConvertFrom( bvh12.bvh );
	ConvertFrom( bvh12 );
}

TEMPLATED void BVH12_NVIDIA_HW<Float, Index>::Build( BLASInstance* instances, const Index instCount, BVH12_NVIDIA_HW** blasses, const Index blasCount )
{
	for (Index i = 0; i < instCount; i++)
		BVH_FATAL_ERROR_IF( instances[i].Moves(), "BVH12_NVIDIA_HW::Build, moving instances are not supported." );
	for (Index i = 0; i < blasCount; i++)
		BVH_FATAL_ERROR_IF( blasses[i]->layout != LAYOUT_BVH12_NVIDIA_HW, "BVH12_NVIDIA_HW::Build, BLAS of another layout." );
	if (!ownBVH12) bvh12.DropReference( context ), ownBVH12 = true;
	this->PassSettingsTo( bvh12 ), this->PassSettingsTo( bvh12.bvh );
	bvh12.bvh.Build( instances, instCount, (BVHBase<Float, Index>**)blasses, blasCount );
	bvh12.bvh.SplitLeafs( 1 ); // one instance per leaf: the 12-wide complets absorb the rest
	bvh12.leafPrimLimit = 1;
	bvh12.leafCostScale = 1;
	bvh12.ConvertFrom( bvh12.bvh );
	ConvertFrom( bvh12 );
}

TEMPLATED void BVH12_NVIDIA_HW<Float, Index>::Optimize( const uint32_t iterations, uint32_t mu )
{
	bvh12.Optimize( iterations, mu );
	ConvertFrom( bvh12 );
}

TEMPLATED bool BVH12_NVIDIA_HW<Float, Index>::Save( const char* fileName )
{
	// a TLAS holds BLAS addresses, which a file can't keep
	if (!rtasData || usedLines <= FIRST_COMPLET || ((const NVHeader*)rtasData)->tinybvhType == 1) return false;
	std::fstream s{ fileName, s.binary | s.out };
	if (!s) return false;
	const uint32_t header = this->CacheHeader();
	s.write( (char*)&header, sizeof( uint32_t ) );
	s.write( (char*)&triCount, sizeof( Index ) );
	s.write( (char*)this, sizeof( BVH12_NVIDIA_HW ) );
	s.write( (char*)rtasData, (size_t)usedLines * 128 );
	s.close();
	return !s.fail();
}

TEMPLATED bool BVH12_NVIDIA_HW<Float, Index>::Load( const char* fileName, const Index expectedTris )
{
	std::fstream s{ fileName, s.binary | s.in };
	if (!s) return false;
	BVHContext tmp = context;
	uint32_t header;
	Index fileTriCount;
	s.read( (char*)&header, sizeof( uint32_t ) );
	if (header != this->CacheHeader()) return false;
	s.read( (char*)&fileTriCount, sizeof( Index ) );
	if (fileTriCount != expectedTris) return false;
	uint32_t* opmapKeep = this->opmap, opmapNKeep = this->opmapN;
	*this = BVH12_NVIDIA_HW( tmp );
	s.read( (char*)this, sizeof( BVH12_NVIDIA_HW ) );
	context = tmp;
	this->opmap = opmapKeep, this->opmapN = opmapNKeep;
	bvh12.DropReference( context ); // holds raw file data: reset, don't free.
	rtasData = 0, allocatedLines = 0;
	if (usedLines <= FIRST_COMPLET) { usedLines = 0, triCount = 0; return false; }
	rtasData = (bvhvec4*)AlignedAlloc( (size_t)usedLines * 128 );
	allocatedLines = usedLines;
	s.read( (char*)rtasData, (size_t)usedLines * 128 );
	if (s.fail() || ((const NVHeader*)rtasData)->tinybvhType == 1) { AlignedFree( rtasData ), rtasData = 0, allocatedLines = usedLines = 0, triCount = 0; return false; }
	((NVHeader*)rtasData)->address = (uint64_t)(uintptr_t)rtasData; // the buffer moved
	return true;
}

TEMPLATED void BVH12_NVIDIA_HW<Float, Index>::InitComplet( NVComplet& node, const bvhvec3& bmin, const bvhvec3& bmax )
{
	memset( &node, 0, sizeof( NVComplet ) );
	node.flags = 0x40;
	for (int a = 0; a < 3; a++)
	{
		node.origin[a] = bmin[a];
		// smallest e with 2^(e-127) >= extent, so 256 steps of 2^(e-135) cover it; 0 for a flat axis
		const double extent = (double)bmax[a] - (double)bmin[a];
		int x = 0;
		const double m = frexp( extent, &x );
		const int e = 127 + x - (m == 0.5 ? 1 : 0);
		BVH_FATAL_ERROR_IF( extent > 0 && e > 254, "BVH12_NVIDIA_HW::ConvertFrom, scene extent exceeds 2^127." );
		node.exp[a] = extent > 0 ? (uint8_t)tinybvh_max( e, 1 ) : 0;
	}
	for (int i = 0; i < 12; i++) node.child[i].q[4] = 0xff; // empty slot: z lo > hi
}

TEMPLATED void BVH12_NVIDIA_HW<Float, Index>::SetChildBounds( NVComplet& node, const uint32_t i, const bvhvec3& bmin, const bvhvec3& bmax )
{
	auto& c = node.child[i];
	for (int a = 0; a < 3; a++)
	{
		if (node.exp[a] == 0) { c.q[a * 2] = 0, c.q[a * 2 + 1] = 0xff; continue; }
		const double step = ldexp( 1.0, node.exp[a] - 135 ), org = node.origin[a];
		int lo = tinybvh_clamp( (int)floor( ((double)bmin[a] - org) / step ), 0, 255 );
		// lo - 1: a plane on a step; not below 0, as 0xff would decode to the full range
		int hi = tinybvh_clamp( (int)ceil( ((double)bmax[a] - org) / step ) - 1, tinybvh_max( lo - 1, 0 ), 255 );
		while (lo > 0 && org + lo * step > (double)bmin[a]) lo--;
		while (hi < 255 && org + (hi + 1) * step < (double)bmax[a]) hi++;
		c.q[a * 2] = (uint8_t)lo, c.q[a * 2 + 1] = (uint8_t)hi;
	}
	c.used = 0xff;
}

TEMPLATED void BVH12_NVIDIA_HW<Float, Index>::ChildBounds( const NVComplet& node, const uint32_t i, bvhvec3& bmin, bvhvec3& bmax )
{
	const auto& c = node.child[i];
	for (int a = 0; a < 3; a++)
	{
		// one ulp outward, unconditionally: fast-math compilers may fold a (double)(float)x > x test
		const double step = ldexp( 1.0, node.exp[a] - 135 ), lo = node.origin[a] + c.q[a * 2] * step, hi = node.origin[a] + (c.q[a * 2 + 1] + 1.0) * step;
		bmin[a] = nextafterf( (float)lo, -3.0e38f ), bmax[a] = nextafterf( (float)hi, 3.0e38f );
	}
}

// Bit access for NVTriBlock; fields are at most 32 bits wide.
static inline uint32_t tinybvh_nv_key( const float f ) { const uint32_t b = tinybvh_as_uint( f ); return (b & 0x80000000u) ? ~b : b | 0x80000000u; }
static inline uint32_t tinybvh_nv_bitsfor( const uint32_t v ) { uint32_t n = 0; while (n < 32 && (v >> n)) n++; return n; }
static inline uint32_t tinybvh_nv_mask( const uint32_t n ) { return n >= 32 ? 0xffffffffu : (1u << n) - 1; }
static inline uint32_t tinybvh_nv_get( const uint32_t* w, const uint32_t pos, const uint32_t n )
{
	if (n == 0) return 0;
	const uint64_t lo = w[pos >> 5], hi = (pos >> 5) + 1 < 32 ? w[(pos >> 5) + 1] : 0;
	return (uint32_t)(((lo | (hi << 32)) >> (pos & 31)) & tinybvh_nv_mask( n ));
}
static inline void tinybvh_nv_put( uint32_t* w, const uint32_t pos, const uint32_t n, const uint32_t v )
{
	for (uint32_t i = 0; i < n; i++) if ((v >> i) & 1) w[(pos + i) >> 5] |= 1u << ((pos + i) & 31);
}

// Minimal block parameters, as the driver stores them: shift s = trailing zeros of all vertex bits that differ
// from the anchor, per-axis width of the remaining differing bits, width of the differing primitive key bits.
static inline uint32_t tinybvh_nv_params( const uint32_t (*v)[3], const uint32_t V, const uint32_t* key, const uint32_t T, uint32_t* w, uint32_t& s, uint32_t& pw )
{
	uint32_t ored[3] = { 0, 0, 0 }, kx = 0;
	for (uint32_t i = 1; i < V; i++) for (int a = 0; a < 3; a++) ored[a] |= v[i][a] ^ v[0][a];
	const uint32_t all = ored[0] | ored[1] | ored[2];
	s = 0;
	if (all) while (!((all >> s) & 1)) s++;
	for (int a = 0; a < 3; a++) w[a] = tinybvh_max( 1u, tinybvh_nv_bitsfor( ored[a] >> s ) );
	for (uint32_t t = 1; t < T; t++) kx |= key[t] ^ key[0];
	pw = tinybvh_max( 1u, tinybvh_nv_bitsfor( kx ) );
	return 64 + 96 + (V - 1) * (w[0] + w[1] + w[2]) + 2 + (T - 1) * (14 + pw); // used bits
}

// Adds a triangle (9 fp32 bit patterns) to the open block, if it fits.
TEMPLATED bool BVH12_NVIDIA_HW<Float, Index>::TryAdd( const uint32_t* v, const uint32_t key )
{
	if (blk.T == BLOCK_TRIS) return false;
	OpenBlock b = blk;
	for (uint32_t j = 0; j < 3; j++)
	{
		const uint32_t* p = v + j * 3;
		uint32_t idx = b.V;
		// the driver reuses a vertex only for the first 32 corners of a block; triangle 0 is always 0, 1, 2
		if (b.T > 0 && b.T * 3 + j < 32) for (uint32_t i = 0; i < b.V; i++)
			if (b.vert[i][0] == p[0] && b.vert[i][1] == p[1] && b.vert[i][2] == p[2]) { idx = i; break; }
		if (idx == b.V)
		{
			if (b.V == BLOCK_VERTS) return false;
			memcpy( b.vert[b.V++], p, 12 );
		}
		b.tri[b.T][j] = (uint8_t)idx;
	}
	b.key[b.T++] = key;
	uint32_t w[3], s, pw;
	if (tinybvh_nv_params( b.vert, b.V, b.key, b.T, w, s, pw ) > 1024) return false;
	blk = b;
	return true;
}

TEMPLATED void BVH12_NVIDIA_HW<Float, Index>::FlushBlock()
{
	if (blk.T == 0) return;
	uint32_t* d = ((NVTriBlock*)(rtasData + (size_t)blkLine * 8))->bits;
	memset( d, 0, sizeof( NVTriBlock ) );
	uint32_t w[3], s, pw;
	tinybvh_nv_params( blk.vert, blk.V, blk.key, blk.T, w, s, pw );
	d[0] = blk.vert[0][0], d[1] = blk.vert[0][1], d[2] = blk.vert[0][2];
	uint32_t pos = 96;
	for (uint32_t i = 1; i < blk.V; i++) for (int a = 0; a < 3; a++)
		tinybvh_nv_put( d, pos, w[a], (blk.vert[i][a] >> s) & tinybvh_nv_mask( w[a] ) ), pos += w[a];
	pos = 958; // triangle 0: 2 flag bits, zero (opaque)
	for (uint32_t t = 1; t < blk.T; t++)
		pos -= 14, tinybvh_nv_put( d, pos, 14, (uint32_t)blk.tri[t][0] << 2 | (uint32_t)blk.tri[t][1] << 6 | (uint32_t)blk.tri[t][2] << 10 );
	for (uint32_t t = 1; t < blk.T; t++) pos -= pw, tinybvh_nv_put( d, pos, pw, blk.key[t] & tinybvh_nv_mask( pw ) );
	d[30] = keyK << 29 | blk.key[0];
	d[31] = (w[0] - 1) | (w[1] - 1) << 5 | (w[2] - 1) << 10 | (pw - 1) << 15 | (blk.T - 1) << 20 | s << 24 | 1u << 29;
}

TEMPLATED uint32_t BVH12_NVIDIA_HW<Float, Index>::BlockTris( const NVTriBlock& b ) { return ((b.bits[31] >> 20) & 15) + 1; }

TEMPLATED uint32_t BVH12_NVIDIA_HW<Float, Index>::BlockVerts( const NVTriBlock& b )
{
	uint32_t V = 3;
	for (uint32_t t = 1, T = BlockTris( b ); t < T; t++)
	{
		const uint32_t r = tinybvh_nv_get( b.bits, 958 - 14 * t, 14 );
		V = tinybvh_max( V, tinybvh_max( (r >> 2) & 15, tinybvh_max( (r >> 6) & 15, (r >> 10) & 15 ) ) + 1 );
	}
	return V;
}

TEMPLATED void BVH12_NVIDIA_HW<Float, Index>::BlockTri( const NVTriBlock& b, const uint32_t k, Vec3& v0, Vec3& v1, Vec3& v2, uint32_t& prim )
{
	const uint32_t* d = b.bits, trailer = d[31], T = ((trailer >> 20) & 15) + 1, s = (trailer >> 24) & 31, pw = ((trailer >> 15) & 31) + 1;
	const uint32_t w[3] = { (trailer & 31) + 1, ((trailer >> 5) & 31) + 1, ((trailer >> 10) & 31) + 1 };
	const uint32_t r = k == 0 ? (0 | 1 << 6 | 2 << 10) : tinybvh_nv_get( d, 958 - 14 * k, 14 );
	const uint32_t key0 = d[30] & 0x1fffffffu, keyK_ = d[30] >> 29;
	const uint32_t key = k == 0 ? key0 : (key0 & ~tinybvh_nv_mask( pw )) | tinybvh_nv_get( d, 958 - 14 * (T - 1) - pw * k, pw );
	prim = keyK_ <= 4 ? key & tinybvh_nv_mask( 28 - 4 * keyK_ ) : key;
	Vec3* out[3] = { &v0, &v1, &v2 };
	for (int c = 0; c < 3; c++)
	{
		const uint32_t i = (r >> (2 + 4 * c)) & 15;
		if (i == 0) { for (int a = 0; a < 3; a++) (*out[c])[a] = tinybvh_as_float( d[a] ); continue; }
		uint32_t pos = 96 + (i - 1) * (w[0] + w[1] + w[2]);
		for (int a = 0; a < 3; a++)
		{
			const uint32_t keep = ~tinybvh_nv_mask( w[a] + s ) | tinybvh_nv_mask( s );
			(*out[c])[a] = tinybvh_as_float( (d[a] & keep) | (tinybvh_nv_get( d, pos, w[a] ) << s) ), pos += w[a];
		}
	}
}

// Directions of the 0x180 table, in the driver's order: integer points p, |px| + |py| + |pz| = 5, one per opposite pair.
static const int8_t tinybvh_nv_dirs[51][3] = {
	{ 5, 0, 0 }, { 0, 5, 0 }, { 0, 0, 5 }, { 1, 0, 4 }, { 0, 1, 4 }, { 1, 1, 3 }, { 2, 0, 3 }, { 2, 1, 2 }, { 3, 0, 2 }, { 3, 1, 1 },
	{ 4, 0, 1 }, { 4, 1, 0 }, { 0, 2, 3 }, { 1, 2, 2 }, { 2, 2, 1 }, { 3, 2, 0 }, { 0, 3, 2 }, { 1, 3, 1 }, { 2, 3, 0 }, { 0, 4, 1 },
	{ 1, 4, 0 }, { -1, 0, 4 }, { -1, 1, 3 }, { -2, 0, 3 }, { -2, 1, 2 }, { -3, 0, 2 }, { -3, 1, 1 }, { -4, 0, 1 }, { -4, 1, 0 },
	{ -1, 2, 2 }, { -2, 2, 1 }, { -3, 2, 0 }, { -1, 3, 1 }, { -2, 3, 0 }, { -1, 4, 0 }, { 0, -1, 4 }, { 1, -1, 3 }, { 2, -1, 2 },
	{ 3, -1, 1 }, { 0, -2, 3 }, { 1, -2, 2 }, { 2, -2, 1 }, { 0, -3, 2 }, { 1, -3, 1 }, { 0, -4, 1 }, { -1, -1, 3 }, { -2, -1, 2 },
	{ -3, -1, 1 }, { -1, -2, 2 }, { -2, -2, 1 }, { -1, -3, 1 } };

// Header, direction table and root moments, once complets and blocks are in place.
TEMPLATED void BVH12_NVIDIA_HW<Float, Index>::WriteTables()
{
	NVHeader& h = *(NVHeader*)rtasData;
	const bool tlas = bvh12.bvh.isTLAS();
	h.word0 = 0x00110003, h.word1 = 8, h.size = usedLines * 128;
	h.firstComplet = FIRST_COMPLET * 128, h.primIndexTable = ~0ull, h.dirTable = 0x180;
	h.prims = (uint32_t)bvh12.triCount, h.geometries[0] = h.geometries[1] = 1;
	h.constant1 = 1, h.constant2 = 0x01010101, h.address = (uint64_t)(uintptr_t)rtasData;
	h.buildFlags = 6; // PREFER_FAST_TRACE | ALLOW_COMPACTION
	h.tinybvhType = tlas ? 1 : 0;
	h.sections[0] = h.size, h.sections[1] = h.firstComplet, h.sections[4] = h.firstBlock;
	// root moments: products of the child extents, fp32 without denormals, truncated to bf16
	const NVComplet& root = *(const NVComplet*)(rtasData + FIRST_COMPLET * 8);
	float e[12][3], sum[6] = {};
	uint32_t children = 0;
	auto ftz = []( const float f ) { return fabsf( f ) < 1.17549435e-38f ? 0.0f : f; };
	for (uint32_t i = 0; i < 12 && root.child[i].used; i++, children++) for (int a = 0; a < 3; a++)
	{
		const int lo = root.child[i].q[a * 2], hi = root.child[i].q[a * 2 + 1], n = (lo > 0 && hi == lo - 1) ? 0 : hi - lo + 1;
		e[i][a] = ftz( (float)ldexp( (double)n, root.exp[a] - 135 ) );
	}
	static const int pairs[6][2] = { { 0, 0 }, { 1, 1 }, { 2, 2 }, { 0, 1 }, { 1, 2 }, { 0, 2 } };
	for (int k = 0; k < 6; k++)
		{
		for (uint32_t i = 0; i < children; i++) sum[k] = ftz( sum[k] + ftz( e[i][pairs[k][0]] * e[i][pairs[k][1]] ) );
		h.moments[k] = (uint16_t)(tinybvh_as_uint( sum[k] ) >> 16);
	}
	// direction table over all vertices (TLAS: instance box corners), pushed out by 3 * 2^-23 * the largest coordinate
	NVDirTable& dt = *(NVDirTable*)(rtasData + 3 * 8);
	double lo[51], hi[51], maxAbs = 0;
	for (int k = 0; k < 51; k++) lo[k] = 1e300, hi[k] = -1e300;
	auto addPoint = [&]( const double x, const double y, const double z ) {
		maxAbs = tinybvh_max( maxAbs, tinybvh_max( fabs( x ), tinybvh_max( fabs( y ), fabs( z ) ) ) );
		for (int k = 0; k < 51; k++)
		{
			const double p = (tinybvh_nv_dirs[k][0] * x + tinybvh_nv_dirs[k][1] * y + tinybvh_nv_dirs[k][2] * z) * 0.2;
			lo[k] = tinybvh_min( lo[k], p ), hi[k] = tinybvh_max( hi[k], p );
	}
	};
	const BVH& src = bvh12.bvh;
	if (tlas) for (uint32_t i = 0; i < (uint32_t)src.triCount; i++)
		{
		const BLASInstance& bi = src.instList[i];
		for (int c = 0; c < 8; c++) addPoint( (c & 1) ? bi.aabbMax.x : bi.aabbMin.x, (c & 2) ? bi.aabbMax.y : bi.aabbMin.y, (c & 4) ? bi.aabbMax.z : bi.aabbMin.z );
		}
	else for (uint32_t p = 0; p < (uint32_t)src.triCount; p++) for (uint32_t k = 0; k < 3; k++)
		{
		const bvhvec4 v = src.verts[src.vertIdx ? (uint32_t)src.vertIdx[p * 3 + k] : p * 3 + k];
		addPoint( v.x, v.y, v.z );
		}
	const double margin = 3 * maxAbs * (1.0 / 8388608.0);
	dt.n = 5;
	for (int k = 0; k < 51; k++)
	{
		if (lo[k] > hi[k]) lo[k] = hi[k] = 0; // no vertices
		float flo = (float)(lo[k] - margin), fhi = (float)(hi[k] + margin);
		if ((double)flo > lo[k] - margin) flo = nextafterf( flo, -3.0e38f );
		if ((double)fhi < hi[k] + margin) fhi = nextafterf( fhi, 3.0e38f );
		dt.minMax[k][0] = tinybvh_nv_key( flo ), dt.minMax[k][1] = tinybvh_nv_key( fhi );
	}
}

TEMPLATED void BVH12_NVIDIA_HW<Float, Index>::ConvertFrom( const MBVH<12, Float, Index>& original )
{
	if (&original != &bvh12)
	{
		if (ownBVH12) bvh12 = MBVH<12, Float, Index>( context ); else bvh12.DropReference( context );
		ownBVH12 = false; // bvh isn't ours; don't delete in destructor.
	}
	bvh12.ReferenceFrom( original );
	CopyBasePropertiesFrom( bvh12 );
	const bool tlas = bvh12.bvh.isTLAS();
	// count reachable complets and leaf references
	uint64_t complets = 0, refs = 0;
	uint32_t stack[4096], stackPtr = 0;
	if (bvh12.usedNodes > 0 && bvh12.triCount > 0) stack[stackPtr++] = 0;
	while (stackPtr > 0)
	{
		const typename MBVH<12, Float, Index>::MBVHNode& node = bvh12.mbvhNode[stack[--stackPtr]];
		if (node.isLeaf()) { refs += node.triCount; continue; }
		complets++;
		BVH_FATAL_ERROR_IF( stackPtr + 12 > 4096, "BVH12_NVIDIA_HW::ConvertFrom, stack overflow." );
		for (uint32_t i = 0; i < 12; i++) if (node.child[i] != 0) stack[stackPtr++] = (uint32_t)node.child[i];
	}
	// primitive keys: 12 bits up to 4096 primitives, then 16, 20, 24, 28 (one geometry)
	const uint64_t prims = (uint64_t)bvh12.triCount;
	BVH_FATAL_ERROR_IF( prims > (1ull << 28), "BVH12_NVIDIA_HW::ConvertFrom, more than 2^28 primitives." );
	keyK = prims <= 4096 ? 4 : prims <= 65536 ? 3 : prims <= (1u << 20) ? 2 : prims <= (1u << 24) ? 1 : 0;
	// every block but the last holds at least 3 triangles (9 raw vertices fit)
	const uint64_t lines64 = FIRST_COMPLET + tinybvh_max( complets, (uint64_t)1 ) + (tlas ? refs : refs / 3 + 2);
	BVH_FATAL_ERROR_IF( lines64 > (1ull << 24), "BVH12_NVIDIA_HW::ConvertFrom, BVH exceeds 2 GB." ); // int32 byte offsets
	const uint32_t linesNeeded = (uint32_t)lines64;
	if (allocatedLines < linesNeeded)
	{
		AlignedFree( rtasData );
		rtasData = (bvhvec4*)AlignedAlloc( (size_t)linesNeeded * 128 );
		allocatedLines = linesNeeded;
	}
	memset( rtasData, 0, (size_t)linesNeeded * 128 );
	NVHeader& header = *(NVHeader*)rtasData;
	const uint32_t firstBlock = FIRST_COMPLET + (uint32_t)tinybvh_max( complets, (uint64_t)1 );
	header.firstBlock = firstBlock * 128;
	if (complets == 0)
	{
		InitComplet( *(NVComplet*)(rtasData + FIRST_COMPLET * 8), bvhvec3( 0 ), bvhvec3( 0 ) );
		NVComplet& root = *(NVComplet*)(rtasData + FIRST_COMPLET * 8);
		root.startSlot = 15u << 28, root.firstChild = 1;
		header.complets = 1, usedLines = FIRST_COMPLET + 1;
		WriteTables();
		return;
	}
	// complets: one array, root first, children of a complet contiguous. Triangle blocks (TLAS: instance nodes)
	// form one stream in depth-first preorder of the complets: a complet's own leaves, then its child subtrees.
	// Leaves take consecutive triangles; each ends at (block + advance, end index), its successor starts there.
	struct Pending { uint32_t complet, slot, startLine, endIdx; bool last; } pending[BLOCK_TRIS];
	uint32_t pendingCount = 0, completPtr = FIRST_COMPLET + 1, instPtr = firstBlock;
	auto resolve = [&]() { // the open block is complete: fix the leaves that end in it
		for (uint32_t i = 0; i < pendingCount; i++)
		{
			const Pending& p = pending[i];
			// a leaf that ends a block continues at the next one; the driver writes end index 15 (to the end of
			// this block) instead for a complet's last leaf when that leaf spans several blocks
			const bool atEnd = p.endIdx == blk.T, use15 = atEnd && p.last && blkLine > p.startLine;
			const uint32_t endLine = atEnd && !use15 ? blkLine + 1 : blkLine, endIdx = use15 ? 15 : atEnd ? 0 : p.endIdx;
			BVH_FATAL_ERROR_IF( endLine - p.startLine > 7, "BVH12_NVIDIA_HW::ConvertFrom, leaf spans too many blocks." );
			((NVComplet*)(rtasData + (size_t)p.complet * 8))->child[p.slot].leaf = (uint8_t)((endLine - p.startLine) | endIdx << 3);
		}
		pendingCount = 0;
	};
	blkLine = firstBlock, blk.T = blk.V = 0;
	const BVH& src = bvh12.bvh;
	stack[stackPtr++] = 0, stack[stackPtr++] = FIRST_COMPLET, stack[stackPtr++] = FIRST_COMPLET, stack[stackPtr++] = 15;
	while (stackPtr > 0)
	{
		const uint32_t slotInParent = stack[--stackPtr], parentLine = stack[--stackPtr], line = stack[--stackPtr], srcNode = stack[--stackPtr];
		const typename MBVH<12, Float, Index>::MBVHNode& orig = bvh12.mbvhNode[srcNode];
		uint32_t child[12], k = 0, inner = 0;
		bvhvec3 bmin( BVH_FAR ), bmax( -BVH_FAR );
		for (uint32_t i = 0; i < 12; i++) if (orig.child[i] != 0)
		{
			const typename MBVH<12, Float, Index>::MBVHNode& c = bvh12.mbvhNode[orig.child[i]];
			child[k++] = (uint32_t)orig.child[i], inner += !c.isLeaf();
			bmin = tinybvh_min( bmin, bvhvec3( c.aabbMin ) ), bmax = tinybvh_max( bmax, bvhvec3( c.aabbMax ) );
		}
		NVComplet& node = *(NVComplet*)(rtasData + (size_t)line * 8);
		InitComplet( node, bmin, bmax );
		if (inner < k) node.flags |= 0x20;
		node.parent = (int32_t)parentLine - (int32_t)line, node.startSlot = slotInParent << 28;
		node.firstChild = inner ? (int32_t)(completPtr - line) : 1;
		const uint32_t childLine = completPtr;
		completPtr += inner;
		BVH_FATAL_ERROR_IF( stackPtr + 4 * inner > 4096, "BVH12_NVIDIA_HW::ConvertFrom, conversion stack overflow." );
		bool firstLeaf = true;
		uint32_t lastLeaf = 0;
		for (uint32_t j = 0; j < k; j++) if (bvh12.mbvhNode[child[j]].isLeaf()) lastLeaf = j;
		for (uint32_t j = 0; j < k; j++)
		{
			const typename MBVH<12, Float, Index>::MBVHNode& c = bvh12.mbvhNode[child[j]];
			SetChildBounds( node, j, c.aabbMin, c.aabbMax );
			if (!c.isLeaf()) continue;
			const uint32_t n = (uint32_t)c.triCount;
			BVH_FATAL_ERROR_IF( n > 16, "BVH12_NVIDIA_HW::ConvertFrom, leaf exceeds 16 triangles." );
			if (tlas)
			{
				BVH_FATAL_ERROR_IF( n > 7, "BVH12_NVIDIA_HW::ConvertFrom, TLAS leaf exceeds 7 instances." );
				if (firstLeaf) node.firstBlock = (int32_t)(instPtr - line) * 128, firstLeaf = false;
				for (uint32_t i = 0; i < n; i++)
				{
					const uint32_t idx = (uint32_t)src.primIdx[c.firstTri + i];
					const BLASInstance& bi = src.instList[idx];
					const BVHBase<Float, Index>* blas = src.blasList[bi.blasIdx];
					BVH_FATAL_ERROR_IF( blas->layout != LAYOUT_BVH12_NVIDIA_HW, "BVH12_NVIDIA_HW::ConvertFrom, BLAS of another layout." );
					NVInstance& inst = *(NVInstance*)(rtasData + (size_t)instPtr++ * 8);
					for (int e = 0; e < 12; e++)
						inst.worldToObject[e >> 2][e & 3] = (float)bi.invTransform[e], inst.objectToWorld[e >> 2][e & 3] = (float)bi.transform[e];
					inst.blas = (uint64_t)(uintptr_t)((const BVH12_NVIDIA_HW*)blas)->rtasData;
					inst.customIndexMask = (idx & 0xffffff) | ((bi.mask & 0xff) << 24); // the hardware mask is 8 bits
					inst.instanceIndex = idx;
				}
				node.child[j].leaf = (uint8_t)n; // advance by n instance nodes
				continue;
			}
			uint32_t startLine = 0;
			for (uint32_t i = 0; i < n; i++)
			{
				const uint32_t p = (uint32_t)src.primIdx[c.firstTri + i];
				uint32_t v[9];
				for (uint32_t e = 0; e < 3; e++)
				{
					const bvhvec4 vert = src.verts[src.vertIdx ? (uint32_t)src.vertIdx[p * 3 + e] : p * 3 + e];
					v[e * 3] = tinybvh_as_uint( vert.x ), v[e * 3 + 1] = tinybvh_as_uint( vert.y ), v[e * 3 + 2] = tinybvh_as_uint( vert.z );
				}
				if (!TryAdd( v, p ))
				{
					FlushBlock(), resolve();
					blkLine++, blk.T = blk.V = 0;
					TryAdd( v, p ); // always fits an empty block
				}
				if (i > 0) continue;
				startLine = blkLine;
				if (firstLeaf) node.firstBlock = (int32_t)(blkLine - line) * 128, node.startSlot |= (blk.T - 1) << 24, firstLeaf = false;
			}
			pending[pendingCount++] = { line, j, startLine, blk.T, j == lastLeaf };
		}
		for (uint32_t j = k, i = inner; j-- > 0;) if (!bvh12.mbvhNode[child[j]].isLeaf()) // children in slot order, the first on top
			i--, stack[stackPtr++] = child[j], stack[stackPtr++] = childLine + i, stack[stackPtr++] = line, stack[stackPtr++] = j;
	}
	if (tlas) usedLines = instPtr; else FlushBlock(), resolve(), usedLines = blk.T ? blkLine + 1 : blkLine;
	header.complets = (uint32_t)complets;
	header.blockLines = header.blockCapacity = usedLines - firstBlock;
	header.refBudget = header.refs = (uint32_t)refs;
	WriteTables();
}

// Traverses the buffer at 'data', which is this structure, or a BLAS reached through an instance node.
TEMPLATED int32_t BVH12_NVIDIA_HW<Float, Index>::Traverse( const bvhvec4* data, Ray& ray ) const
{
	const uint8_t* base = (const uint8_t*)data;
	const NVHeader& header = *(const NVHeader*)base;
	const bool tlas = header.tinybvhType == 1;
	struct Entry { uint64_t offset; float t; } stack[256], hit[12];
	uint32_t stackPtr = 0, steps = 0;
	uint64_t offset = header.firstComplet;
	while (1)
	{
		const NVComplet& node = *(const NVComplet*)(base + offset);
		uint32_t hits = 0, inner = 0, idx = (node.startSlot >> 24) & 15;
		uint64_t block = (uint64_t)((int64_t)offset + node.firstBlock); // leaf cursor
		steps++;
		for (uint32_t i = 0; i < 12 && node.child[i].used; i++)
		{
			const uint32_t leaf = node.child[i].leaf;
			bvhvec3 bmin, bmax;
			ChildBounds( node, i, bmin, bmax );
			const float t = tinybvh_intersect_aabb( ray, bmin, bmax );
			if (leaf == 0)
			{
				const uint64_t child = (uint64_t)((int64_t)offset + ((int64_t)node.firstChild + inner++) * 128);
			if (t >= BVH_FAR) continue;
				uint32_t j = hits++;
				for (; j > 0 && hit[j - 1].t > t; j--) hit[j] = hit[j - 1];
				hit[j] = { child, t };
				continue;
			}
			// leaf: from the cursor to (block + advance, end index); end index 15: to the end of that block
			const uint64_t endBlock = block + (uint64_t)(leaf & 7) * 128;
			const uint32_t endIdx = (leaf >> 3) & 15;
			if (tlas)
			{
				for (; block < endBlock; block += 128) if (t < BVH_FAR)
				{
					const NVInstance* inst = (const NVInstance*)(base + block);
					if (!((inst->customIndexMask >> 24) & ray.mask)) continue;
					const float* M = inst->worldToObject[0];
					Ray tmp;
					tmp.O = Vec3( M[0] * ray.O.x + M[1] * ray.O.y + M[2] * ray.O.z + M[3], M[4] * ray.O.x + M[5] * ray.O.y + M[6] * ray.O.z + M[7],
						M[8] * ray.O.x + M[9] * ray.O.y + M[10] * ray.O.z + M[11] );
					tmp.D = Vec3( M[0] * ray.D.x + M[1] * ray.D.y + M[2] * ray.D.z, M[4] * ray.D.x + M[5] * ray.D.y + M[6] * ray.D.z,
						M[8] * ray.D.x + M[9] * ray.D.y + M[10] * ray.D.z );
					tmp.rD = tinybvh_rcp( tmp.D );
					tmp.mask = ray.mask, tmp.time = ray.time, tmp.hit = ray.hit;
					tmp.instIdx = (Index)inst->instanceIndex << bvh_inst_shift<Index>;
					// the BLAS object supplies its own opacity map
					const BVH12_NVIDIA_HW* owner = bvh12.bvh.blasList ? (const BVH12_NVIDIA_HW*)bvh12.bvh.blasList[bvh12.bvh.instList[inst->instanceIndex].blasIdx] : this;
					steps += owner->Traverse( (const bvhvec4*)(uintptr_t)inst->blas, tmp );
					ray.hit = tmp.hit;
				}
				block = endBlock, idx = 0;
				continue;
			}
			while (block <= endBlock && (endIdx == 15 || block != endBlock || idx != endIdx))
			{
				const NVTriBlock& tb = *(const NVTriBlock*)(base + block);
				if (idx >= BlockTris( tb )) { block += 128, idx = 0; continue; }
				if (t < BVH_FAR)
			{
				Vec3 v0, v1, v2;
				uint32_t prim;
					BlockTri( tb, idx, v0, v1, v2, prim );
				this->IntersectTri( ray, (Index)prim, v0, v1, v2 );
			}
				idx++;
			}
		}
		BVH_FATAL_ERROR_IF( stackPtr + hits > 256, "BVH12_NVIDIA_HW::Traverse, stack overflow." );
		while (hits > 0) stack[stackPtr++] = hit[--hits]; // nearest on top
		while (stackPtr > 0 && stack[stackPtr - 1].t >= ray.hit.t) stackPtr--;
		if (stackPtr == 0) break;
		offset = stack[--stackPtr].offset;
	}
	return (int32_t)steps;
}

// CWBVH8_AMD_HW implementation
// ----------------------------------------------------------------------------

// Two single-triangle leaves under one node become one leaf of two triangles, so they share a pair slot.
TEMPLATED static void tinybvh_pair_siblings( BVH<Float, Index>& bvh )
{
	typename BVH<Float, Index>::BVHNode* node = bvh.bvhNode;
	Index stack[TINYBVH_STACK_SIZE * 2], stackPtr = 0, nodeIdx = 0;
	bool merged = false;
	while (1)
	{
		typename BVH<Float, Index>::BVHNode& n = node[nodeIdx];
		if (!n.isLeaf())
		{
			const typename BVH<Float, Index>::BVHNode& l = node[n.leftFirst], & r = node[n.leftFirst + 1];
			if (l.triCount == 1 && r.triCount == 1 && (r.leftFirst == l.leftFirst + 1 || l.leftFirst == r.leftFirst + 1))
				n.leftFirst = tinybvh_min( l.leftFirst, r.leftFirst ), n.triCount = 2, merged = true;
			else
			{
				BVH_FATAL_ERROR_IF( stackPtr >= TINYBVH_STACK_SIZE * 2, "CWBVH8_AMD_HW::Build, stack overflow." );
				stack[stackPtr++] = n.leftFirst + 1, nodeIdx = n.leftFirst;
				continue;
			}
		}
		if (stackPtr == 0) break;
		nodeIdx = stack[--stackPtr];
	}
	if (merged) bvh.Compact(); // drop the orphaned leaves
}

TEMPLATED CWBVH8_AMD_HW<Float, Index>::CWBVH8_AMD_HW( CWBVH8_AMD_HW&& other ) noexcept
{
	*this = other;
	// The embedded bvh8 must let go too: owned or not, this object now refers to
	// the same buffers, and only one of the two may release them.
	other.bvh8.ReleaseOwnership();
	other.bvh8Data = 0;
	other.allocatedBlocks = other.usedBlocks = 0;
}

// move assignment: release what we hold, then take over 'other'.
TEMPLATED CWBVH8_AMD_HW<Float, Index>& CWBVH8_AMD_HW<Float, Index>::operator=( CWBVH8_AMD_HW&& other ) noexcept
{
	if (this != &other) this->~CWBVH8_AMD_HW(), new (this) CWBVH8_AMD_HW( tinybvh_move( other ) );
	return *this;
}

TEMPLATED CWBVH8_AMD_HW<Float, Index>::~CWBVH8_AMD_HW()
{
	if (!ownBVH8) bvh8.ReleaseOwnership(); // clear out pointers we don't own.
	AlignedFree( bvh8Data );
}

// forwarders
TEMPLATED void CWBVH8_AMD_HW<Float, Index>::Build( const bvhvec4* v, const Index p ) { Build( Slice( v, p * 3, sizeof( bvhvec4 ) ) ); }
TEMPLATED void CWBVH8_AMD_HW<Float, Index>::Build( const bvhvec4* v, const uint32_t* i, const Index p ) { Build( Slice( v, p * 3, sizeof( bvhvec4 ) ), i, p ); }
TEMPLATED void CWBVH8_AMD_HW<Float, Index>::Build( const Slice& v ) { Build( v, 0, 0 ); }
TEMPLATED void CWBVH8_AMD_HW<Float, Index>::BuildHQ( const bvhvec4* v, const Index p ) { BuildHQ( Slice( v, p * 3, sizeof( bvhvec4 ) ) ); }
TEMPLATED void CWBVH8_AMD_HW<Float, Index>::BuildHQ( const bvhvec4* v, const uint32_t* i, const Index p ) { BuildHQ( Slice( v, p * 3, sizeof( bvhvec4 ) ), i, p ); }
TEMPLATED void CWBVH8_AMD_HW<Float, Index>::BuildHQ( const Slice& v ) { BuildHQ( v, 0, 0 ); }
TEMPLATED void CWBVH8_AMD_HW<Float, Index>::BuildHQ( const Slice& v, const uint32_t* i, Index p ) { ScopedFlag hq( settings.useSpatialSplits, true ); Build( v, i, p ); }

TEMPLATED void CWBVH8_AMD_HW<Float, Index>::Build( const Slice& vertices, const uint32_t* indices, Index prims )
{
	if (!ownBVH8)
	{
		bvh8.DropReference( context );
		ownBVH8 = true;
	}
	// propagate settings for this layout to the underlying layout
	bvh8.context = bvh8.bvh.context = context, bvh8.settings = bvh8.bvh.settings = settings;
	bvh8.c_int = bvh8.bvh.c_int = c_int, bvh8.c_trav = bvh8.bvh.c_trav = c_trav;
	// leaves of one triangle pair: edge-sharing pairs found before the build, or (spatial splits, which
	// cannot clip a pair) leaves of one triangle with exact boxes. Sibling triangles become pairs as well.
	if (pairEdges && !settings.useSpatialSplits) bvh8.bvh.BuildPairs( vertices, indices, prims, pairGrowth );
	else
	{
		ScopedFlag keep( bvh8.bvh.settings.keepSplitting, true );
	bvh8.bvh.Build( vertices, indices, prims );
	}
	tinybvh_pair_siblings( bvh8.bvh );
	bvh8.leafPrimLimit = 2; // the collapse may merge single triangles into a pair leaf
	bvh8.ConvertFrom( bvh8.bvh );
	// convert to AMD format
	ConvertFrom( bvh8 );
}

TEMPLATED void CWBVH8_AMD_HW<Float, Index>::Optimize( const uint32_t iterations, uint32_t mu )
{
	// a tree received through ConvertFrom is optimized where it is, as in every other layout: the
	// source BVH is the basis for this layout, not a product in its own right.
	bvh8.Optimize( iterations, mu );
	ConvertFrom( bvh8 );
}

// Sequential bit writer for GFX12 primitive records, following Mesa's
struct AMDBitWriter
{
	uint8_t* data;
	uint32_t capacityBits;
	uint32_t position = 0;
	explicit AMDBitWriter( void* destination, uint32_t bytes = 128 ) : data( (uint8_t*)destination ), capacityBits( bytes * 8 )
	{
		memset( data, 0, bytes );
	}
	void Write( uint32_t value, uint32_t bitCount )
	{
		assert( bitCount <= 32 );
		assert( position <= capacityBits );
		assert( bitCount <= capacityBits - position );
		// A 64-bit temporary makes shifting by 32 safe.
		uint64_t remaining = value;
		while (bitCount)
		{
			const uint32_t shift = position & 31, available = 32 - shift;
			const uint32_t count = tinybvh_min( bitCount, available );
			const uint32_t mask = count == 32 ? UINT32_MAX : ((1u << count) - 1u);
			uint8_t* destination = data + (position / 32) * 4;
			uint32_t word;
			memcpy( &word, destination, sizeof( word ) );
			word = (word & ~(mask << shift)) | ((uint32_t( remaining ) & mask) << shift);
			memcpy( destination, &word, sizeof( word ) );
			remaining >>= count, position += count, bitCount -= count;
		}
	}
	void SkipTo( uint32_t targetBit )
	{
		assert( targetBit >= position );
		assert( targetBit <= capacityBits );
		position = targetBit;
	}
};

// Round the extent up to a power of two for 12-bit conservative child bounds.
static int32_t AMDQuantExp( const double extent )
{
	if (!(extent > 0)) return -115;
	uint32_t roundedBits = (tinybvh_as_uint( float( extent ) ) + 0x7fffffu) & 0x7f800000u;
	if (double( tinybvh_as_float( roundedBits ) ) < extent) roundedBits += 1u << 23;
	return int32_t( roundedBits >> 23 ) - 127;
}

// Encode leaves (one triangle pair each, grouped by ConvertFrom) as one primitive record at nodeDataPtr.
TEMPLATED void CWBVH8_AMD_HW<Float, Index>::EncodePrimNode( const uint32_t* leaves, const uint32_t pairCount, uint32_t& nodeDataPtr )
{
	const uint32_t recTris = pairCount * 2; // triangle slots: pair i's tri0 at i * 2, tri1 at i * 2 + 1
	const uint32_t leafNodeAddr = nodeDataPtr;
	// Primitive IDs per slot. A single triangle's missing tri1 repeats tri0's ID, as Mesa does (always
	// 2 * pairCount - 1 payloads); its vertices then deduplicate onto tri0's.
	uint32_t recIds[16];
	bool hasTri1[8];
	for (uint32_t i = 0; i < pairCount; i++)
	{
		const typename MBVH<8, Float, Index>::MBVHNode* const leaf = &bvh8.mbvhNode[leaves[i]];
		hasTri1[i] = leaf->triCount == 2;
		recIds[i * 2] = (uint32_t)bvh8.bvh.primIdx[leaf->firstTri];
		recIds[i * 2 + 1] = (uint32_t)bvh8.bvh.primIdx[leaf->firstTri + (hasTri1[i] ? 1 : 0)];
	}
	// TODO :: Not well optimized
	// Vertex soup and deduplication
	bvhuint3 vertSoup[16 * 3]; // Set to max
	uint32_t idxAssign[16 * 3];
	for (uint32_t i = 0; i < recTris; i++)
	{
		const uint32_t triIdx = recIds[i];
		uint32_t ti0, ti1, ti2;
		if (bvh8.bvh.vertIdx)
			ti0 = bvh8.bvh.vertIdx[triIdx * 3],
			ti1 = bvh8.bvh.vertIdx[triIdx * 3 + 1],
			ti2 = bvh8.bvh.vertIdx[triIdx * 3 + 2];
		else
			ti0 = triIdx * 3, ti1 = triIdx * 3 + 1, ti2 = triIdx * 3 + 2;
		int v = i * 3;
		bvhvec3 currentVert = bvh8.bvh.verts[ti0];
		vertSoup[v] = bvhuint3( tinybvh_as_uint( currentVert.x ), tinybvh_as_uint( currentVert.y ), tinybvh_as_uint( currentVert.z ) );
		currentVert = bvh8.bvh.verts[ti1];
		vertSoup[v + 1] = bvhuint3( tinybvh_as_uint( currentVert.x ), tinybvh_as_uint( currentVert.y ), tinybvh_as_uint( currentVert.z ) );
		currentVert = bvh8.bvh.verts[ti2];
		vertSoup[v + 2] = bvhuint3( tinybvh_as_uint( currentVert.x ), tinybvh_as_uint( currentVert.y ), tinybvh_as_uint( currentVert.z ) );
	}
	// Dedup
	bvhuint3 uniqueVerts[16 * 3];
	uint32_t uniqueVertCount = 0;
	bool found = false;
	for (uint32_t i = 0; i < recTris * 3; i++)
	{
		found = false;
		bvhuint3 currentVert = vertSoup[i];
		for (uint32_t j = 0; j < uniqueVertCount; j++)
		{
			if (currentVert.x == uniqueVerts[j].x && currentVert.y == uniqueVerts[j].y && currentVert.z == uniqueVerts[j].z)
			{
				idxAssign[i] = j, found = true;
				break;
			}
		}
		if (!found)
		{
			idxAssign[i] = uniqueVertCount;
			uniqueVerts[uniqueVertCount++] = currentVert;
		}
	}
	// 4-bit vertex indices with 0xF reserved for procedural nodes: at most 15 unique vertices. ConvertFrom checked this.
	BVH_FATAL_ERROR_IF( uniqueVertCount > 15, "CWBVH8_AMD_HW::ConvertFrom( .. ), triangle pairs do not fit in a primitive record." );
	// Compute Header Bit Widths and trailing zeroes
	uint32_t xPrefixBits = 0, yPrefixBits = 0, zPrefixBits = 0;
	const bvhuint3 refVert = uniqueVerts[0];
	uint32_t trailingZeroBits = refVert.x | refVert.y | refVert.z;
	for (uint32_t i = 1; i < uniqueVertCount; i++)
	{
		const bvhuint3 testVert = uniqueVerts[i];
		xPrefixBits |= refVert.x ^ testVert.x;
		yPrefixBits |= refVert.y ^ testVert.y;
		zPrefixBits |= refVert.z ^ testVert.z;
		// Trailing zeroes ( shared across all axis)
		trailingZeroBits |= testVert.x | testVert.y | testVert.z;
	}
	uint32_t trailingZeroes = trailingZeroBits != 0 ? tinybvh_ctz( trailingZeroBits ) : 31;
	// Axis where all verts are equal: everything goes in the prefix, leaving a 1-bit payload.
	xPrefixBits = xPrefixBits != 0 ? (31 - tinybvh_bfind( xPrefixBits )) : 31 - trailingZeroes;
	yPrefixBits = yPrefixBits != 0 ? (31 - tinybvh_bfind( yPrefixBits )) : 31 - trailingZeroes;
	zPrefixBits = zPrefixBits != 0 ? (31 - tinybvh_bfind( zPrefixBits )) : 31 - trailingZeroes;
	// Payload Widths
	const uint32_t xBitWidth = 31 - trailingZeroes - xPrefixBits;
	const uint32_t yBitWidth = 31 - trailingZeroes - yPrefixBits;
	const uint32_t zBitWidth = 31 - trailingZeroes - zPrefixBits;
	const uint32_t geomBaseIdx = 0;
	const uint32_t geomIdx = 0; // TODO : Currently No TLAS Support.
	// Find prim idx widths
	const uint32_t baseIdx = recIds[0];
	uint32_t primBaseIdx = baseIdx ? tinybvh_bfind( baseIdx ) + 1 : 0; // TODO : Can be improved by choosing best PrimIdx
	uint32_t primIdx = 0;
	for (uint32_t i = 1; i < recTris; i++)
	{
		const uint32_t testIdx = recIds[i];
		uint32_t testIdxWidth = baseIdx != testIdx ? tinybvh_bfind( baseIdx ^ testIdx ) + 1 : 0;
		if (testIdxWidth > primIdx) primIdx = testIdxWidth;
	}
	int dataBits = 1024 - 52 - xPrefixBits - yPrefixBits - zPrefixBits - 29 * pairCount - uniqueVertCount * (xBitWidth + yBitWidth + zBitWidth + 3) - primBaseIdx - primIdx * (2 * pairCount - 1);
	BVH_FATAL_ERROR_IF( dataBits < 0, "CWBVH8_AMD_HW::ConvertFrom( .. ), triangle pairs do not fit in a primitive record." ); // ConvertFrom checked this.
	const uint32_t midpointOffset = 52 + (xPrefixBits + yPrefixBits + zPrefixBits) + uniqueVertCount * (xBitWidth + yBitWidth + zBitWidth + 3) + (geomBaseIdx << 1) + (geomIdx << 1) * (2 * pairCount - 1);
	AMDBitWriter writer( &bvh8Data[leafNodeAddr] );
	// x bits | y bits | z bits | trailing bits | geom base | geom | pair count | vertex type
	writer.Write( xBitWidth, 5 );
	writer.Write( yBitWidth, 5 );
	writer.Write( zBitWidth, 5 );
	writer.Write( trailingZeroes, 5 );
	writer.Write( geomBaseIdx, 4 );
	writer.Write( geomIdx, 4 );
	writer.Write( pairCount - 1, 3 );
	writer.Write( 0, 1 );
	// Primitive ID widths and bit offset of the first primitive ID.
	writer.Write( primBaseIdx, 5 );
	writer.Write( primIdx, 5 );
	writer.Write( midpointOffset, 10 );
	// Write prefixes
	if (xPrefixBits) writer.Write( refVert.x >> (xBitWidth + 1 + trailingZeroes), xPrefixBits );
	if (yPrefixBits) writer.Write( refVert.y >> (yBitWidth + 1 + trailingZeroes), yPrefixBits );
	if (zPrefixBits) writer.Write( refVert.z >> (zBitWidth + 1 + trailingZeroes), zPrefixBits );
	for (uint32_t i = 0; i < uniqueVertCount; i++) // Write verts
	{
		bvhuint3 testVert = uniqueVerts[i];
		writer.Write( testVert.x >> trailingZeroes, xBitWidth + 1 );
		writer.Write( testVert.y >> trailingZeroes, yBitWidth + 1 );
		writer.Write( testVert.z >> trailingZeroes, zBitWidth + 1 );

	}
	// Geometry ID fields have zero width; primitive IDs follow the vertices.
	writer.SkipTo( midpointOffset );
	writer.Write( recIds[0], primBaseIdx ); // Original ID of the first triangle.
	for (uint32_t j = 1; j < recTris; j++) writer.Write( recIds[j], primIdx );
	writer.SkipTo( 1024 - 29 * pairCount );
	for (int i = pairCount - 1; i >= 0; i--)
	{
		writer.Write( 1, 1 ); // prim_range_stop
		writer.Write( 0, 1 ); // tri1_double_sided
		writer.Write( hasTri1[i] ? 1 : 0, 1 ); // tri1_opaque; no geometry flags in tinybvh, so all opaque.
		for (int j = 0; j < 3; j++) writer.Write( hasTri1[i] ? idxAssign[(i * 2 + 1) * 3 + j] : 0, 4 );
		writer.Write( 0, 1 ); // tri0_double_sided
		writer.Write( 1, 1 ); // tri0_opaque
		for (int j = 0; j < 3; j++) writer.Write( idxAssign[(i * 2) * 3 + j], 4 );
	}
	nodeDataPtr += 8;
}

// Add a leaf (one triangle pair) to a record: deduplicate its vertices and update the masks.
// Returns false if the record would exceed 15 unique vertices, leaving info half-updated.
TEMPLATED bool CWBVH8_AMD_HW<Float, Index>::getVertsInfo( encodingInfo& info, const uint32_t leafIdx ) const
{
	const typename MBVH<8, Float, Index>::MBVHNode* const leaf = &bvh8.mbvhNode[leafIdx];
	BVH_FATAL_ERROR_IF( leaf->triCount == 0 || leaf->triCount > 2,
		"CWBVH8_AMD_HW::ConvertFrom( .. ), leaf is not a triangle pair; set triangle limit to 2 first." );
	// A single triangle's missing tri1 repeats tri0's ID: no new ID bits.
	for (uint32_t tri = 0; tri < leaf->triCount; tri++)
	{
		const uint32_t triIdx = (uint32_t)bvh8.bvh.primIdx[leaf->firstTri + tri];
		if (info.pairCount == 0 && tri == 0) info.baseIdx = triIdx;
		info.idxDiffBits |= info.baseIdx ^ triIdx;
		for (uint32_t i = 0; i < 3; i++)
		{
			uint32_t ti;
			if (bvh8.bvh.vertIdx) ti = bvh8.bvh.vertIdx[triIdx * 3 + i]; else ti = triIdx * 3 + i;
			const bvhvec3 vF = bvh8.bvh.verts[ti];
			const bvhuint3 currentVert( tinybvh_as_uint( vF.x ), tinybvh_as_uint( vF.y ), tinybvh_as_uint( vF.z ) );
			bool found = false;
			for (uint32_t j = 0; j < info.uniqueVertCount && !found; j++)
				found = currentVert.x == info.uniqueVerts[j].x && currentVert.y == info.uniqueVerts[j].y && currentVert.z == info.uniqueVerts[j].z;
			if (found) continue;
			if (info.uniqueVertCount == 15) return false;
			info.uniqueVerts[info.uniqueVertCount++] = currentVert;
			const bvhuint3 refVert = info.uniqueVerts[0];
			info.xPrefixBits |= refVert.x ^ currentVert.x;
			info.yPrefixBits |= refVert.y ^ currentVert.y;
			info.zPrefixBits |= refVert.z ^ currentVert.z;
			// Trailing zeroes ( shared across all axis)
			info.trailingZeroBits |= currentVert.x | currentVert.y | currentVert.z;
		}
	}
	info.pairCount++;
	return true;
}

// Bits left in a record holding info's pairs, negative if they do not fit; same layout as EncodePrimNode.
TEMPLATED int32_t CWBVH8_AMD_HW<Float, Index>::computeNewNodeSize( const encodingInfo& info )
{
	const uint32_t trailingZeroes = info.trailingZeroBits != 0 ? tinybvh_ctz( info.trailingZeroBits ) : 31;
	// Axis where all verts are equal: everything goes in the prefix, leaving a 1-bit payload.
	const uint32_t xPrefixBits = info.xPrefixBits != 0 ? (31 - tinybvh_bfind( info.xPrefixBits )) : 31 - trailingZeroes;
	const uint32_t yPrefixBits = info.yPrefixBits != 0 ? (31 - tinybvh_bfind( info.yPrefixBits )) : 31 - trailingZeroes;
	const uint32_t zPrefixBits = info.zPrefixBits != 0 ? (31 - tinybvh_bfind( info.zPrefixBits )) : 31 - trailingZeroes;
	const uint32_t xBitWidth = 31 - trailingZeroes - xPrefixBits;
	const uint32_t yBitWidth = 31 - trailingZeroes - yPrefixBits;
	const uint32_t zBitWidth = 31 - trailingZeroes - zPrefixBits;
	const uint32_t primBaseIdx = info.baseIdx ? tinybvh_bfind( info.baseIdx ) + 1 : 0;
	const uint32_t primIdx = info.idxDiffBits ? tinybvh_bfind( info.idxDiffBits ) + 1 : 0;
	const int32_t pairCount = (int32_t)info.pairCount;
	return 1024 - 52 - (int32_t)(xPrefixBits + yPrefixBits + zPrefixBits) - 29 * pairCount - (int32_t)(info.uniqueVertCount * (xBitWidth + yBitWidth + zBitWidth + 3)) - (int32_t)primBaseIdx - (int32_t)primIdx * (2 * pairCount - 1);
}

TEMPLATED bool CWBVH8_AMD_HW<Float, Index>::Save( const char* fileName )
{
	std::fstream s{ fileName, s.binary | s.out };
	if (!s) return false;
	const uint32_t header = this->CacheHeader();
	s.write( (char*)&header, sizeof( uint32_t ) );
	s.write( (char*)&triCount, sizeof( Index ) );
	s.write( (char*)this, sizeof( CWBVH8_AMD_HW ) );
	s.write( (char*)bvh8Data, (size_t)usedBlocks * 16 );
	// write errors may only surface when the stream is flushed
	s.close();
	return !s.fail();
}

TEMPLATED bool CWBVH8_AMD_HW<Float, Index>::Load( const char* fileName, const Index expectedTris )
{
	// open file and check contents
	std::fstream s{ fileName, s.binary | s.in };
	if (!s) return false;
	BVHContext tmp = context;
	uint32_t header;
	Index fileTriCount;
	s.read( (char*)&header, sizeof( uint32_t ) );
	if (header != this->CacheHeader()) return false;
	s.read( (char*)&fileTriCount, sizeof( Index ) );
	if (fileTriCount != expectedTris) return false;
	// all checks passed: release what *this holds, then overwrite it with the file's image.
	uint32_t* opmapKeep = this->opmap, opmapNKeep = this->opmapN; // opacity maps are caller-owned; keep what was set.
	*this = CWBVH8_AMD_HW( tmp );
	s.read( (char*)this, sizeof( CWBVH8_AMD_HW ) );
	context = tmp; // can't load context; function pointers will differ.
	this->opmap = opmapKeep, this->opmapN = opmapNKeep;
	bvh8Data = (bvhvec4*)AlignedAlloc( (size_t)usedBlocks * 16 );
	allocatedBlocks = usedBlocks;
	s.read( (char*)bvh8Data, (size_t)usedBlocks * 16 );
	bvh8.DropReference( context ); // holds raw file data: reset, don't free.
	return true;
}

TEMPLATED void CWBVH8_AMD_HW<Float, Index>::ConvertFrom( const MBVH<8, Float, Index>& original, bool /* compact: allocations are exact */ )
{
	// get a copy of the original bvh8
	if (&original != &bvh8)
	{
		if (ownBVH8) bvh8 = MBVH<8, Float, Index>( context ); else bvh8.DropReference( context );
		ownBVH8 = false; // bvh isn't ours; don't delete in destructor.
	}
	bvh8.ReferenceFrom( original );
	CopyBasePropertiesFrom( bvh8 );
	typedef typename MBVH<8, Float, Index>::MBVHNode Node;
	const Node* node = bvh8.mbvhNode;
	const uint32_t NONE = 0xffffffffu;
	// the leaf children of a box node (one triangle pair each); a root that is a leaf is its own box's child.
	auto leavesOf = [&]( const uint32_t idx, uint32_t* leaf ) {
		if (node[idx].isLeaf()) { leaf[0] = idx; return 1u; }
		uint32_t n = 0;
		for (int i = 0; i < 8; i++) if (node[idx].child[i] != 0 && node[node[idx].child[i]].isLeaf()) leaf[n++] = (uint32_t)node[idx].child[i];
		return n;
	};
	// 1. Box nodes, depth first. The box children of a node are consecutive: they share internal_base_id.
	uint32_t boxCount = 1;
	{
		uint32_t* stack = (uint32_t*)AlignedAlloc( (size_t)tinybvh_max( (uint32_t)bvh8.usedNodes, 1u ) * 4 ), stackPtr = 0;
		if (!node[0].isLeaf()) stack[stackPtr++] = 0, boxCount = 0;
		while (stackPtr > 0)
	{
			const Node& n = node[stack[--stackPtr]];
			boxCount++;
			for (int i = 0; i < 8; i++) if (n.child[i] != 0 && !node[n.child[i]].isLeaf()) stack[stackPtr++] = (uint32_t)n.child[i];
		}
		AlignedFree( stack );
	}
	uint32_t* boxSrc = (uint32_t*)AlignedAlloc( (size_t)boxCount * 4 ), * boxFirst = (uint32_t*)AlignedAlloc( (size_t)boxCount * 4 );
	uint32_t* boxParent = (uint32_t*)AlignedAlloc( (size_t)boxCount * 4 ), * boxPlaced = (uint32_t*)AlignedAlloc( (size_t)boxCount * 4 );
	uint32_t* boxLeafBase = (uint32_t*)AlignedAlloc( ((size_t)boxCount + 1) * 4 ); // first leaf of each box in the stream
	uint32_t* stack = (uint32_t*)AlignedAlloc( (size_t)boxCount * 4 ), stackPtr = 1, allocated = 1;
	boxSrc[0] = 0, boxParent[0] = NONE, stack[0] = 0, boxLeafBase[0] = 0;
	while (stackPtr > 0)
	{
		const uint32_t b = stack[--stackPtr];
		const Node& n = node[boxSrc[b]];
		uint32_t leaf[8];
		boxLeafBase[b + 1] = leavesOf( boxSrc[b], leaf );
		boxFirst[b] = NONE;
		if (!n.isLeaf()) for (int i = 0; i < 8; i++) if (n.child[i] != 0 && !node[n.child[i]].isLeaf())
		{
			if (boxFirst[b] == NONE) boxFirst[b] = allocated;
			boxSrc[allocated] = (uint32_t)n.child[i], boxParent[allocated] = PackNodeID( b * 128, NODE_BOX32 );
			stack[stackPtr++] = allocated++;
		}
	}
	AlignedFree( stack );
	for (uint32_t b = 0; b < boxCount; b++) boxLeafBase[b + 1] += boxLeafBase[b];
	const uint32_t leafTotal = boxLeafBase[boxCount];
	// 2. Records. The leaves go into one stream of records, box by box: the record a box leaves open is
	// continued by the next box, picked from the next few as the one with the best fitting leaf. A box's
	// leaves stay consecutive in the stream, so its primitive children step through them from one base,
	// starting at any pair of a record (GPURT DecodeChildrenOffsets: base | pair type, plus range steps).
	// Groups of boxes are packed in parallel, each into its own stream; their number depends on the box
	// count only, so the result does not depend on the thread count.
	uint32_t* placed = (uint32_t*)AlignedAlloc( (size_t)leafTotal * 4 ); // leaves in stream order
	uint32_t* placedRecord = (uint32_t*)AlignedAlloc( (size_t)leafTotal * 4 );
	uint32_t* groupStart = (uint32_t*)AlignedAlloc( ((size_t)leafTotal + 1) * 4 ); // record starts, per group from its first leaf
	uint8_t* done = (uint8_t*)AlignedAlloc( boxCount );
	memset( done, 0, boxCount );
	const uint32_t groups = tinybvh_min( tinybvh_max( boxCount / 4096u, 1u ), 256u );
	uint32_t groupRecords[256];
	// free bits after adding a leaf to info, negative if it does not fit
	auto fit = [&]( const encodingInfo& info, const uint32_t leaf, encodingInfo& out ) {
		if (info.pairCount == 8) return -1; // 3-bit pair count
		out = info;
		return getVertsInfo( out, leaf ) ? computeNewNodeSize( out ) : -1;
	};
	this->ParallelFor( groups > 1 && this->PoolAvailable(), groups, [&]( const uint32_t g ) {
		const uint32_t lastBox = (uint32_t)Base::SliceStart( boxCount, g + 1, groups );
		uint32_t placedCount = boxLeafBase[Base::SliceStart( boxCount, g, groups )], recordCount = 0, * recordStart = groupStart + placedCount;
		encodingInfo open;
		bool isOpen = false;
		for (uint32_t nextBox = (uint32_t)Base::SliceStart( boxCount, g, groups );;)
		{
			while (nextBox < lastBox && done[nextBox]) nextBox++;
			if (nextBox == lastBox) break;
			uint32_t pick = nextBox, left[8];
			if (isOpen) for (uint32_t b = nextBox, seen = 0, bestBits = 0; b < lastBox && seen < recordLookahead; b++) if (!done[b])
			{
				const uint32_t n = leavesOf( boxSrc[b], left );
				if (n > 0) seen++;
				for (uint32_t i = 0; i < n; i++)
				{
					encodingInfo tmp;
					const int32_t bits = fit( open, left[i], tmp );
					if (bits >= (int32_t)bestBits) bestBits = (uint32_t)bits + 1, pick = b; // + 1: zero bits left still fits
				}
			}
			done[pick] = 1, boxPlaced[pick] = placedCount;
			uint32_t leftCount = leavesOf( boxSrc[pick], left );
			while (leftCount > 0)
			{
				uint32_t best = 0;
				if (!isOpen)
		{
					open = encodingInfo();
					BVH_FATAL_ERROR_IF( !getVertsInfo( open, left[0] ) || computeNewNodeSize( open ) < 0,
						"CWBVH8_AMD_HW::ConvertFrom( .. ), triangle pair does not fit in a primitive record." );
					recordStart[recordCount++] = placedCount, isOpen = true;
		}
				else
				{
					int32_t bestBits = -1;
					encodingInfo bestInfo, tmp;
					for (uint32_t i = 0; i < leftCount; i++)
		{
						const int32_t bits = fit( open, left[i], tmp );
						if (bits > bestBits) bestBits = bits, best = i, bestInfo = tmp;
					}
					if (bestBits < 0) { isOpen = false; continue; } // nothing fits: close the record
					open = bestInfo;
				}
				placedRecord[placedCount] = recordCount - 1, placed[placedCount++] = left[best];
				left[best] = left[--leftCount];
			}
		}
		groupRecords[g] = recordCount;
	} );
	AlignedFree( done );
	// number the records of all groups in one sequence
	uint32_t recordCount = 0;
	for (uint32_t g = 0; g < groups; g++) recordCount += groupRecords[g];
	uint32_t* recordStart = (uint32_t*)AlignedAlloc( ((size_t)recordCount + 1) * 4 ); // first placed leaf per record
	for (uint32_t g = 0, firstRecord = 0; g < groups; firstRecord += groupRecords[g++])
			{
		const uint32_t firstLeaf = boxLeafBase[Base::SliceStart( boxCount, g, groups )], endLeaf = boxLeafBase[Base::SliceStart( boxCount, g + 1, groups )];
		for (uint32_t r = 0; r < groupRecords[g]; r++) recordStart[firstRecord + r] = groupStart[firstLeaf + r];
		for (uint32_t p = firstLeaf; p < endLeaf; p++) placedRecord[p] += firstRecord;
			}
	recordStart[recordCount] = leafTotal;
	AlignedFree( groupStart ), AlignedFree( boxLeafBase );
	// 3. Write: box nodes first, then the record stream. Node IDs hold 32-bit byte offsets: below 4 GB.
	const uint64_t blocks64 = (uint64_t)(boxCount + recordCount) * 8;
	BVH_FATAL_ERROR_IF( blocks64 > (1ull << 28), "CWBVH8_AMD_HW::ConvertFrom, BVH exceeds the 4 GB addressable by node IDs." );
	if (allocatedBlocks != (uint32_t)blocks64)
			{
		AlignedFree( bvh8Data );
		bvh8Data = (bvhvec4*)AlignedAlloc( (size_t)blocks64 * 16 );
		allocatedBlocks = (uint32_t)blocks64;
			}
	usedBlocks = (uint32_t)blocks64;
	const uint32_t recordBase = boxCount * 8, recordTasks = Base::TaskCount( this->PoolAvailable(), recordCount, 2048, 256 );
	this->ParallelFor( recordTasks > 1, recordTasks, [&]( const uint32_t s ) {
		for (uint32_t r = (uint32_t)Base::SliceStart( recordCount, s, recordTasks ); r < (uint32_t)Base::SliceStart( recordCount, s + 1, recordTasks ); r++)
		{
			uint32_t ptr = recordBase + r * 8;
			EncodePrimNode( placed + recordStart[r], recordStart[r + 1] - recordStart[r], ptr );
		}
	} );
	const uint32_t boxTasks = Base::TaskCount( this->PoolAvailable(), boxCount, 2048, 256 );
	this->ParallelFor( boxTasks > 1, boxTasks, [&]( const uint32_t s ) {
		for (uint32_t b = (uint32_t)Base::SliceStart( boxCount, s, boxTasks ); b < (uint32_t)Base::SliceStart( boxCount, s + 1, boxTasks ); b++)
		{
			const Node& orig = node[boxSrc[b]];
			const uint32_t addr = b * 8;
			memset( &bvh8Data[addr], 0, 128 );
			const Vec3 nodeLo = orig.aabbMin, nodeHi = orig.aabbMax;
		const int32_t ex = AMDQuantExp( double( nodeHi.x ) - double( nodeLo.x ) );
		const int32_t ey = AMDQuantExp( double( nodeHi.y ) - double( nodeLo.y ) );
		const int32_t ez = AMDQuantExp( double( nodeHi.z ) - double( nodeLo.z ) );
			const double extent[3] = { tinybvh_as_float( uint32_t( ex + 127 ) << 23 ), tinybvh_as_float( uint32_t( ey + 127 ) << 23 ), tinybvh_as_float( uint32_t( ez + 127 ) << 23 ) };
			// 12-bit child bounds: minima rounded down, maxima rounded up (stored minus one, clamped at zero).
			uint32_t* childInfo = (uint32_t*)&bvh8Data[addr] + 8, slotsUsed = 0;
			auto quantize = [&]( const bvhvec3& bmin, const bvhvec3& bmax, const uint32_t typeAndSize ) {
				uint32_t q[6];
				for (int a = 0; a < 3; a++)
			{
					q[a] = tinybvh_min( (uint32_t)tinybvh_max( floor( (double( bmin[a] ) - double( nodeLo[a] )) / extent[a] * 4096.0 ), 0.0 ), 4095u );
					q[a + 3] = tinybvh_min( (uint32_t)tinybvh_max( ceil( (double( bmax[a] ) - double( nodeLo[a] )) / extent[a] * 4096.0 ) - 1.0, 0.0 ), 4095u );
			}
				childInfo[0] = q[0] | (q[1] << 12);
				childInfo[1] = q[2] | (q[3] << 12) | (0xffu << 24); // all ray mask bits enabled
				childInfo[2] = q[4] | (q[5] << 12) | typeAndSize;
				childInfo += 3, slotsUsed++;
			};
			if (!orig.isLeaf()) for (int i = 0; i < 8; i++) if (orig.child[i] != 0 && !node[orig.child[i]].isLeaf())
				quantize( node[orig.child[i]].aabbMin, node[orig.child[i]].aabbMax, (NODE_BOX32 << 24) | (1u << 28) ); // one 128-byte box node
			uint32_t leaf[8];
			const uint32_t leafCount = leavesOf( boxSrc[b], leaf );
			for (uint32_t j = 0; j < leafCount; j++)
		{
				const uint32_t p = boxPlaced[b] + j, r = placedRecord[p], pair = p - recordStart[r];
				const Node& child = node[placed[p]];
				// the pair's box comes from its triangles: split leaves may carry their parent's box.
				bvhvec3 pairMin( BVH_FAR ), pairMax( -BVH_FAR );
				for (uint32_t t = 0; t < child.triCount; t++)
				{
					const uint32_t triIdx = (uint32_t)bvh8.bvh.primIdx[child.firstTri + t];
					for (uint32_t k = 0; k < 3; k++)
					{
						const bvhvec3 v = bvh8.bvh.verts[bvh8.bvh.vertIdx ? bvh8.bvh.vertIdx[triIdx * 3 + k] : triIdx * 3 + k];
						pairMin = tinybvh_min( pairMin, v ), pairMax = tinybvh_max( pairMax, v );
					}
				}
				// With spatial splits a triangle can reach beyond its leaf; the leaf box clips it.
				pairMin = tinybvh_max( pairMin, bvhvec3( child.aabbMin ) ), pairMax = tinybvh_min( pairMax, bvhvec3( child.aabbMax ) );
				// range: records to step to the next child of this box; 1 for the last child, as GPURT writes it.
				const uint32_t range = j + 1 < leafCount ? placedRecord[p + 1] - r : 1u;
				quantize( pairMin, pairMax, (((pair & 3) | (pair >= 4 ? 8 : 0)) << 24) | (range << 28) ); // pair index as the type
			}
			for (uint32_t i = slotsUsed; i < 8; i++, childInfo += 3) childInfo[0] = 0xffffffffu, childInfo[1] = 0xfffu, childInfo[2] = 0; // empty
			uint32_t* header = (uint32_t*)&bvh8Data[addr];
			header[0] = boxFirst[b] == NONE ? 0 : boxFirst[b] * 16; // internal_base_id: 8-byte units
			header[1] = leafCount == 0 ? 0 : (recordBase + placedRecord[boxPlaced[b]] * 8) * 2; // primitive_base_id
			header[2] = boxParent[b]; // packed parent ID, for traversal stack overflow recovery
			memcpy( header + 3, &nodeLo.x, 4 ), memcpy( header + 4, &nodeLo.y, 4 ), memcpy( header + 5, &nodeLo.z, 4 ); // origin
			header[6] = uint32_t( ex + 127 ) | (uint32_t( ey + 127 ) << 8) | (uint32_t( ez + 127 ) << 16) | ((slotsUsed - 1) << 28); // exponents, child count - 1
			header[7] = 0x7f; // disable oriented bounding boxes
		}
	} );
	AlignedFree( boxSrc ), AlignedFree( boxFirst ), AlignedFree( boxParent ), AlignedFree( boxPlaced );
	AlignedFree( placed ), AlignedFree( placedRecord ), AlignedFree( recordStart );
}

// n <= 32 bits at bit pos of a 1024-bit record, LSB first.
static inline uint32_t tinybvh_record_bits( const uint32_t* w, const uint32_t pos, const uint32_t n )
{
	if (n == 0) return 0;
	const uint64_t lo = w[pos >> 5], hi = (pos >> 5) + 1 < 32 ? w[(pos >> 5) + 1] : 0;
	return (uint32_t)(((lo | (hi << 32)) >> (pos & 31)) & (n == 32 ? 0xffffffffull : (1ull << n) - 1));
}

// Decoding per GPURT primitiveNode.hlsli: ReadVertex, ReadPrimIdPayload, ReadTrianglePairDesc, Tri1Valid.
TEMPLATED uint32_t CWBVH8_AMD_HW<Float, Index>::RecordPair( const AMDTriangleNode& record, const uint32_t p, Vec3* v, uint32_t* prim )
{
	const uint32_t* w = record.words;
	const uint32_t tz = tinybvh_record_bits( w, 15, 5 ), anchorBits = tinybvh_record_bits( w, 32, 5 );
	const uint32_t payloadBits = tinybvh_record_bits( w, 37, 5 ), mid = tinybvh_record_bits( w, 42, 10 );
	uint32_t width[3], prefix[3], pos = 52;
	for (int a = 0; a < 3; a++)
	{
		width[a] = tinybvh_record_bits( w, a * 5, 5 ) + 1;
		const uint32_t prefixBits = 32 - tz - width[a];
		prefix[a] = prefixBits ? tinybvh_record_bits( w, pos, prefixBits ) << (32 - prefixBits) : 0;
		pos += prefixBits;
			}
	const uint32_t stride = width[0] + width[1] + width[2];
	const uint32_t desc = tinybvh_record_bits( w, 1024 - 29 * (p + 1), 29 );
	const uint32_t idx[2][3] = { { (desc >> 17) & 15, (desc >> 21) & 15, (desc >> 25) & 15 }, { (desc >> 3) & 15, (desc >> 7) & 15, (desc >> 11) & 15 } };
	const uint32_t tris = (idx[1][0] | idx[1][1] | idx[1][2]) ? 2 : 1;
	const uint32_t anchor = tinybvh_record_bits( w, mid, anchorBits );
	for (uint32_t t = 0; t < tris; t++)
	{
		for (int c = 0; c < 3; c++)
		{
			uint32_t vpos = pos + idx[t][c] * stride, bits[3];
			for (int a = 0; a < 3; a++) bits[a] = prefix[a] | (tinybvh_record_bits( w, vpos, width[a] ) << tz), vpos += width[a];
			v[t * 3 + c] = Vec3( tinybvh_as_float( bits[0] ), tinybvh_as_float( bits[1] ), tinybvh_as_float( bits[2] ) );
		}
		const uint32_t slot = p * 2 + t;
		if (slot == 0) prim[t] = anchor; else
		{
			const uint32_t payload = tinybvh_record_bits( w, mid + anchorBits + (slot - 1) * payloadBits, payloadBits );
			prim[t] = payloadBits >= anchorBits ? payload : (anchor & ~((1u << payloadBits) - 1u)) | payload;
		}
	}
	return tris;
}

// Child pointers per GPURT QuantizedBVH8BoxNode::DecodeChildrenOffsets: box children and primitive children
// have separate running offsets, each advanced by the child's range (in 128-byte units); a primitive child's
// pointer holds the 4-bit pair type.
TEMPLATED int32_t CWBVH8_AMD_HW<Float, Index>::Intersect( Ray& ray ) const
{
	struct Entry { uint32_t id; float t; } stack[TINYBVH_STACK_SIZE * 8], hit[8];
	const uint8_t* base = (const uint8_t*)bvh8Data;
	uint32_t stackPtr = 0, id = PackNodeID( 0, NODE_BOX32 ), steps = 0;
	while (1)
	{
		const uint32_t* w = (const uint32_t*)(base + ((size_t)(id & ~15u) << 3));
		steps++;
		if ((id & 15) == NODE_BOX32)
		{
			const uint32_t childCount = ((w[6] >> 28) & 7) + 1;
			const double origin[3] = { tinybvh_as_float( w[3] ), tinybvh_as_float( w[4] ), tinybvh_as_float( w[5] ) };
			double step[3];
			for (int a = 0; a < 3; a++) step[a] = double( tinybvh_as_float( ((w[6] >> (a * 8)) & 255) << 23 ) ) / 4096.0;
			uint32_t internalOffset = w[0], primitiveOffset = w[1], hits = 0;
			for (uint32_t c = 0; c < childCount; c++)
			{
				const uint32_t* ci = w + 8 + c * 3, type = (ci[2] >> 24) & 15, range = ci[2] >> 28;
				const uint32_t child = type == NODE_BOX32 ? (internalOffset | NODE_BOX32) : (primitiveOffset | type);
				(type == NODE_BOX32 ? internalOffset : primitiveOffset) += range << 4;
				const uint32_t q[6] = { ci[0] & 4095, (ci[0] >> 12) & 4095, ci[1] & 4095, (ci[1] >> 12) & 4095, ci[2] & 4095, (ci[2] >> 12) & 4095 };
				const double lo[3] = { origin[0] + q[0] * step[0], origin[1] + q[1] * step[1], origin[2] + q[2] * step[2] };
				const double hi[3] = { origin[0] + (q[3] + 1) * step[0], origin[1] + (q[4] + 1) * step[1], origin[2] + (q[5] + 1) * step[2] };
				Vec3 bmin, bmax;
				for (int a = 0; a < 3; a++) // round outwards, so the decoded box stays conservative
				{
					bmin[a] = (float)lo[a], bmax[a] = (float)hi[a];
					if ((double)bmin[a] > lo[a]) bmin[a] = nextafterf( (float)bmin[a], -BVH_FAR );
					if ((double)bmax[a] < hi[a]) bmax[a] = nextafterf( (float)bmax[a], BVH_FAR );
				}
				const float t = tinybvh_intersect_aabb( ray, bmin, bmax );
				if (t >= BVH_FAR) continue;
				uint32_t j = hits++;
				for (; j > 0 && hit[j - 1].t > t; j--) hit[j] = hit[j - 1];
				hit[j] = { child, t };
			}
			BVH_FATAL_ERROR_IF( stackPtr + hits > TINYBVH_STACK_SIZE * 8, "CWBVH8_AMD_HW::Intersect, stack overflow." );
			while (hits > 0) stack[stackPtr++] = hit[--hits]; // nearest on top
		}
		else
	{
			Vec3 v[6];
			uint32_t prim[2];
			const uint32_t tris = RecordPair( *(const AMDTriangleNode*)w, (id & 3) | ((id & 8) ? 4 : 0), v, prim );
			for (uint32_t t = 0; t < tris; t++) this->IntersectTri( ray, (Index)prim[t], v[t * 3], v[t * 3 + 1], v[t * 3 + 2] );
		}
		while (stackPtr > 0 && stack[stackPtr - 1].t >= ray.hit.t) stackPtr--;
		if (stackPtr == 0) break;
		id = stack[--stackPtr].id;
	}
	return (int32_t)steps;
}

// BVH4_CPU implementation
// ----------------------------------------------------------------------------

TEMPLATED BVH4_CPU<Float, Index>::BVH4_CPU( BVH4_CPU&& other ) noexcept
{
	*this = other;
	// The embedded bvh4 must let go too: owned or not, this object now refers to
	// the same buffers, and only one of the two may release them.
	other.bvh4.ReleaseOwnership();
	other.bvh4Data = 0;
}

// move assignment: release what we hold, then take over 'other'.
TEMPLATED BVH4_CPU<Float, Index>& BVH4_CPU<Float, Index>::operator=( BVH4_CPU&& other ) noexcept
{
	if (this != &other) this->~BVH4_CPU(), new (this) BVH4_CPU( tinybvh_move( other ) );
	return *this;
}

TEMPLATED BVH4_CPU<Float, Index>::~BVH4_CPU()
{
	if (!ownBVH4) bvh4.ReleaseOwnership(); // clear out pointers we don't own.
	AlignedFree( bvh4Data );
}

// forwarders
TEMPLATED void BVH4_CPU<Float, Index>::Build( const Vertex* v, const Index* i, const Index p ) { Build( Slice( v, p * 3, sizeof( Vertex ) ), i, p ); }
TEMPLATED void BVH4_CPU<Float, Index>::Build( const Vertex* v, const Index p ) { Build( Slice( v, p * 3, sizeof( Vertex ) ) ); }
TEMPLATED void BVH4_CPU<Float, Index>::Build( const Slice& v ) { Build( v, 0, 0 ); }
TEMPLATED void BVH4_CPU<Float, Index>::BuildHQ( const Vertex* v, const Index p ) { BuildHQ( Slice( v, p * 3, sizeof( Vertex ) ) ); }
TEMPLATED void BVH4_CPU<Float, Index>::BuildHQ( const Vertex* v, const Index* i, const Index p ) { BuildHQ( Slice( v, p * 3, sizeof( Vertex ) ), i, p ); }
TEMPLATED void BVH4_CPU<Float, Index>::BuildHQ( const Slice& v ) { BuildHQ( v, 0, 0 ); }
TEMPLATED void BVH4_CPU<Float, Index>::BuildHQ( const Slice& v, const Index* i, Index p ) { ScopedFlag hq( settings.useSpatialSplits, true ); Build( v, i, p ); }

TEMPLATED void BVH4_CPU<Float, Index>::Build( const Slice& vertices, const Index* indices, Index prims )
{
	// a tree received through ConvertFrom is not ours to rebuild: drop the reference, start afresh.
	if (!ownBVH4) bvh4.DropReference( context ), ownBVH4 = true;
	// propagate settings for this layout to the underlying layout
	this->PassSettingsTo( bvh4 ), this->PassSettingsTo( bvh4.bvh );
	bvh4.bvh.hqLeafPrims = (Index)BVHTriLeaf::PRIMS; // the SBVH builder stops at the leaf's size
	bvh4.bvh.settings.keepSplitting = true; // small leaves: the collapse in ConvertForCPULayout groups them
	// build underlying layout
	bvh4.bvh.Build( vertices, indices, prims );
	if (settings.discardIntermediates && ownBVH4 && bvh4.ownBVH) AlignedFree( bvh4.bvh.fragment ), bvh4.bvh.fragment = 0;
	// convert to BVH4_CPU layout
	ConvertFrom( bvh4 );
}

TEMPLATED bool BVH4_CPU<Float, Index>::Save( const char* fileName )
{
	std::fstream s{ fileName, s.binary | s.out };
	if (!s) return false;
	const uint32_t header = this->CacheHeader();
	s.write( (char*)&header, sizeof( uint32_t ) );
	s.write( (char*)&triCount, sizeof( Index ) );
	s.write( (char*)this, sizeof( BVH4_CPU ) );
	s.write( (char*)bvh4Data, (size_t)usedBlocks * 64 );
	// write errors may only surface when the stream is flushed
	s.close();
	return !s.fail();
}

TEMPLATED bool BVH4_CPU<Float, Index>::Load( const char* fileName, const Index expectedTris )
{
	// open file and check contents
	std::fstream s{ fileName, s.binary | s.in };
	if (!s) return false;
	BVHContext tmp = context;
	uint32_t header;
	Index fileTriCount;
	s.read( (char*)&header, sizeof( uint32_t ) );
	if (header != this->CacheHeader()) return false;
	s.read( (char*)&fileTriCount, sizeof( Index ) );
	if (fileTriCount != expectedTris) return false;
	// all checks passed: release what *this holds, then overwrite it with the file's image.
	uint32_t* opmapKeep = this->opmap, opmapNKeep = this->opmapN; // opacity maps are caller-owned; keep what was set.
	*this = BVH4_CPU( tmp );
	s.read( (char*)this, sizeof( BVH4_CPU ) );
	context = tmp; // can't load context; function pointers will differ.
	this->opmap = opmapKeep, this->opmapN = opmapNKeep;
	bvh4Data = (CacheLine*)AlignedAlloc( (size_t)usedBlocks * 64 );
	allocatedBlocks = usedBlocks;
	s.read( (char*)bvh4Data, (size_t)usedBlocks * 64 );
	bvh4.DropReference( context ); // holds raw file data: reset, don't free.
	return true;
}

TEMPLATED void BVH4_CPU<Float, Index>::Optimize( const uint32_t iterations, uint32_t mu )
{
	BVH_FATAL_ERROR_IF( bvh4.mbvhNode == 0, "BVH4_CPU::Optimize( .. ), no BVH4 to optimize (discarded, or loaded from file)." );
	bvh4.bvh.Optimize( iterations, mu ); // the conversion below does the one collapse
	ConvertFrom( bvh4 ); // as in Build
}

TEMPLATED void BVH4_CPU<Float, Index>::Refit()
{
	// refit the binary tree: the conversion below collapses from it, not from the bvh4 nodes.
	bvh4.bvh.Refit();
	ConvertFrom( bvh4 );
}

TEMPLATED Float BVH4_CPU<Float, Index>::SAHCost( const Index nodeIdx ) const
{
	return bvh4.SAHCost( nodeIdx );
}

#define SORT(a,b) { if ((int32_t)idist[a] < (int32_t)idist[b]) \
	{ const uint32_t h = idist[a]; idist[a] = idist[b], idist[b] = h; } }

// Write one node of the BVH4_CPU layout, plus the leaf blocks of its leaf children.
// Everything this touches is either read-only input or memory owned exclusively by
// this node, so the nodes may be written in any order and from any thread.
// Shared by the BVH4_CPU and BVH8_CPU EmitNode: the children of MBVH node 'orig' in slots 0.., with
// their bounds; interior children by address, leaves as triangle blocks written directly behind
// the node, in child order, as BlockLayout accounted for them. Returns the number of slots used.
template <class Node, int M, typename Float, typename Index> int32_t tinybvh_emit_children( Node* newNode, const MBVH<M, Float, Index>& src,
	const typename MBVH<M, Float, Index>::MBVHNode& orig, const uint32_t* base, uint32_t leafBlock, char* data, const uint32_t leafBit )
{
	constexpr uint32_t LEAF_BLOCKS = sizeof( BVHTriLeaf<Float, Index> ) / 64;
	constexpr uint32_t LEAF_PRIMS = BVHTriLeaf<Float, Index>::PRIMS;
	int32_t cidx = 0;
	for (int32_t i = 0; i < M; i++) if (orig.child[i])
	{
		const typename MBVH<M, Float, Index>::MBVHNode& child = src.mbvhNode[orig.child[i]];
		newNode->xmin[cidx] = child.aabbMin.x, newNode->xmax[cidx] = child.aabbMax.x;
		newNode->ymin[cidx] = child.aabbMin.y, newNode->ymax[cidx] = child.aabbMax.y;
		newNode->zmin[cidx] = child.aabbMin.z, newNode->zmax[cidx] = child.aabbMax.z;
		if (child.isLeaf())
		{
			BVH_FATAL_ERROR_IF( child.triCount > (Index)LEAF_PRIMS, "MBVH::ConvertForCPULayout( .. ), leaf holds more prims than the layout's leaf." );
			newNode->child[cidx] = leafBlock + leafBit;
			BVHTriLeaf<Float, Index>* leaf = (BVHTriLeaf<Float, Index>*)(data + (size_t)leafBlock * 64);
			leafBlock += LEAF_BLOCKS;
			for (uint32_t l = 0; l < LEAF_PRIMS; l++)
			{
				const Index primIdx = src.bvh.primIdx[child.firstTri + tinybvh_min( (Index)l, child.triCount - 1 )];
				Index i0, i1, i2;
				GET_PRIM_INDICES_I0_I1_I2( src.bvh, primIdx );
				const auto v0 = src.bvh.verts[i0], e1 = src.bvh.verts[i1] - v0, e2 = src.bvh.verts[i2] - v0;
				leaf->SetData( v0, e1, e2, primIdx, l );
			}
		}
		else newNode->child[cidx] = base[orig.child[i]]; // address is already known
		cidx++;
	}
	return cidx;
}

TEMPLATED void BVH4_CPU<Float, Index>::EmitNode( MBVH<4, Float, Index>& src, const uint32_t* base, Index n )
{
	const typename MBVH<4, Float, Index>::MBVHNode& orig = src.mbvhNode[n];
	if (orig.isLeaf()) return; // leaves are emitted as part of their parent
	BVHNode* newNode = (BVHNode*)(bvh4Data + base[n]);
	memset( newNode, 0, sizeof( BVHNode ) );
	// calculate the permutation offsets for the node
	for (uint32_t q = 0; q < 8; q++)
	{
		const Vec3 D( q & 1 ? 1.0f : -1.0f, q & 2 ? 1.0f : -1.0f, q & 4 ? 1.0f : -1.0f );
		uint32_t idist[4];
		for (int i = 0; i < 4; i++) if (orig.child[i] == 0)
			idist[i] = (tinybvh_as_uint( 1e30f ) & 0xfffffffc) + i;
		else
		{
			const typename MBVH<4, Float, Index>::MBVHNode& c = src.mbvhNode[orig.child[i]];
			const Vec3 p( q & 1 ? c.aabbMin.x : c.aabbMax.x, q & 2 ? c.aabbMin.y : c.aabbMax.y, q & 4 ? c.aabbMin.z : c.aabbMax.z );
			idist[i] = (tinybvh_as_uint( (float)tinybvh_dot( D, p ) ) & 0xfffffff8) + i;
		}
		for (int i = 0; i < 4; i++) idist[i] ^= (uint32_t)((int32_t)idist[i] >> 31) & 0x7fffffff;
		// apply sorting network - https://bertdobbelaere.github.io/sorting_networks.html#N4L5D3
		SORT( 0, 2 ); SORT( 1, 3 ); SORT( 0, 1 ); SORT( 2, 3 ); SORT( 1, 2 );
		for (int i = 0; i < 4; i++) newNode->perm[i] += ((idist[i] ^ (uint32_t)((int32_t)idist[i] >> 31)) & 3) << (q * 2);
	}
	// fill remaining fields.
	constexpr uint32_t NODE_BLOCKS = sizeof( BVHNode ) / 64;
	int32_t cidx = tinybvh_emit_children<BVHNode, 4, Float, Index>( newNode, src, orig, base, base[n] + NODE_BLOCKS, (char*)bvh4Data, LEAF_BIT );
	for (; cidx < 4; cidx++)
		newNode->xmin[cidx] = bvh_far<Float>, newNode->xmax[cidx] = -bvh_far<Float>,
		newNode->ymin[cidx] = bvh_far<Float>, newNode->ymax[cidx] = -bvh_far<Float>,
		newNode->zmin[cidx] = bvh_far<Float>, newNode->zmax[cidx] = -bvh_far<Float>,
		newNode->child[cidx] |= EMPTY_BIT;
}

#undef SORT

// ConvertForCPULayout: leaves too large for the layout's leaf are split first; SplitLeafs knows
// from leafsSplit whether there are any. The collapse then groups prims into leaves of up to that
// size by its cost model, rather than taking every small enough subtree as a leaf, as FitLeafs
// would: a better tree, for a little more conversion time.
TEMPLATED_M void MBVH<M, Float, Index>::ConvertForCPULayout()
{
	constexpr Index LEAF_PRIMS = (Index)impl::BVHTriLeaf<Float, Index>::PRIMS;
	bvh.SplitLeafs( LEAF_PRIMS );
	leafPrimLimit = LEAF_PRIMS; // one leaf of these layouts holds this many prims,
	leafCostScale = (Float)bvh_traits<Float>::leafCostScale; // and costs less than that many intersections
	ConvertFrom( bvh, true );
}

// BlockLayout: the block offset of every interior node (base) and the blocks of its subtree (blocks),
// for layouts that store a node, then its leaves, then its interior children's subtrees. 'order'
// receives the interior nodes in the order of their blocks; returns how many there are.
TEMPLATED_M Index MBVH<M, Float, Index>::BlockLayout( const uint32_t nodeBlocks, const uint32_t leafBlocks, uint32_t* blocks, uint32_t* base, Index* order ) const
{
	const uint32_t tasks = this->TaskCount( this->PoolAvailable() && usedNodes >= (Index)MT_CONVERT_MIN_NODES, usedNodes, MT_CONVERT_TASK_NODES, MT_CONVERT_MAX_TASKS );
	if (tasks > 1) { const Index count = BlockLayoutParallel( tasks, nodeBlocks, leafBlocks, blocks, base, order ); if (count) return count; }
	// sweep 1, backward: a child always has a higher index than its parent. Leaves get no blocks
	// of their own; they are emitted with their parent.
	for (int64_t n = (int64_t)usedNodes - 1; n >= 0; n--)
	{
		const MBVHNode& orig = mbvhNode[n];
		if (orig.isLeaf()) { blocks[n] = 0; continue; }
		uint32_t total = nodeBlocks;
		for (int32_t i = 0; i < M; i++) if (orig.child[i]) total += mbvhNode[orig.child[i]].isLeaf() ? leafBlocks : blocks[orig.child[i]];
		blocks[n] = total;
	}
	// sweep 2, depth-first: each node's leaves follow it, then its interior children, each with its
	// subtree. Visiting the nodes in this order, rather than by index, lists them in block order, so
	// they can be written front to back.
	Index* stack = (Index*)AlignedAlloc( (size_t)usedNodes * sizeof( Index ) ), stackPtr = 0, count = 0;
	base[0] = 0, stack[stackPtr++] = 0;
	while (stackPtr)
	{
		const Index n = stack[--stackPtr];
		const MBVHNode& orig = mbvhNode[n];
		order[count++] = n;
		uint32_t cursor = base[n] + nodeBlocks;
		for (int32_t i = 0; i < M; i++) if (orig.child[i] && mbvhNode[orig.child[i]].isLeaf()) cursor += leafBlocks;
		for (int32_t i = 0; i < M; i++) if (orig.child[i] && !mbvhNode[orig.child[i]].isLeaf())
			base[orig.child[i]] = cursor, cursor += blocks[orig.child[i]];
		for (int32_t i = M - 1; i >= 0; i--) if (orig.child[i] && !mbvhNode[orig.child[i]].isLeaf())
			stack[stackPtr++] = orig.child[i]; // the first child is visited first
	}
	AlignedFree( stack );
	return count;
}

// BlockLayoutParallel: BlockLayout with the pool, with the same result. The tree is cut into the
// subtrees of the first level that has enough interior nodes for the tasks. Sweep 1 runs over the
// subtrees in parallel, each by a children-first walk that also counts its interior nodes, then over
// the levels above them. Sweep 2 runs over the levels above first, which gives each subtree its first
// block and its stretch of 'order', then over the subtrees in parallel. Returns 0 for a tree too
// narrow to split this way, which leaves the work to the serial sweeps.
TEMPLATED_M Index MBVH<M, Float, Index>::BlockLayoutParallel( const uint32_t tasks, const uint32_t nodeBlocks, const uint32_t leafBlocks, uint32_t* blocks, uint32_t* base, Index* order ) const
{
	const uint32_t target = tasks * 16; // fewer than for the binary tree: wide trees have fewer nodes, and the levels above stay serial
	static constexpr uint32_t maxDepth = 16, STACK = M * TINYBVH_STACK_SIZE + M + 1; // a walk keeps up to M entries per level
	auto interior = [&]( const Index c ) { return c != 0 && !mbvhNode[c].isLeaf(); };
	// the subtrees: the interior nodes of the first level that has enough of them, in block order.
	const uint32_t levelCap = M * target + M;
	Index* levelMem = (Index*)AlignedAlloc( 2 * (size_t)levelCap * sizeof( Index ) ), * level = levelMem, * next = levelMem + levelCap;
	uint32_t levelSize = 1, interiorCount = 1, depth = 0;
	level[0] = 0;
	while (interiorCount < target && depth < maxDepth)
	{
		uint32_t m = 0;
		for (uint32_t i = 0; i < levelSize; i++) for (int32_t j = 0; j < M; j++) if (interior( mbvhNode[level[i]].child[j] )) next[m++] = mbvhNode[level[i]].child[j];
		Index* t = level;
		level = next, next = t, levelSize = interiorCount = m, depth++;
		if (m == 0 || (size_t)m * M > levelCap) break;
	}
	AlignedFree( levelMem );
	if (interiorCount < 2) return 0;
	Index* mem = (Index*)AlignedAlloc( (size_t)interiorCount * 3 * sizeof( Index ) );
	Index* root = mem, * inner = mem + interiorCount, * rank = mem + 2 * (size_t)interiorCount;
	uint32_t count = 0;
	{
		// depth-first, children in slot order: the order of their blocks.
		Index stack[2 * STACK];
		uint32_t stackDepth[2 * STACK], stackPtr = 0;
		stack[stackPtr] = 0, stackDepth[stackPtr++] = 0;
		while (stackPtr)
		{
			--stackPtr;
			const Index n = stack[stackPtr];
			const uint32_t d = stackDepth[stackPtr];
			if (d == depth) { root[count++] = n; continue; }
			for (int32_t j = M - 1; j >= 0; j--) if (interior( mbvhNode[n].child[j] ))
				stack[stackPtr] = mbvhNode[n].child[j], stackDepth[stackPtr++] = d + 1;
		}
	}
	// sweep 1: a children-first walk from 'start' sets blocks[], and returns the interior nodes it
	// visited; an interior node at 'stopDepth' is a subtree root, done already, which counts as 'skip'.
	auto sweep1 = [&]( const Index start, const uint32_t stopDepth, const Index* skip )
	{
		Index stack[STACK], visited = 0;
		uint32_t stackDepth[STACK], stackPtr = 0, k = 0;
		stack[stackPtr] = start, stackDepth[stackPtr++] = 0;
		while (stackPtr)
		{
			const Index n = stack[--stackPtr];
			const uint32_t d = stackDepth[stackPtr] & 0x7fffffff, expanded = stackDepth[stackPtr] >> 31;
			const MBVHNode& orig = mbvhNode[n];
			if (expanded)
			{
				uint32_t total = nodeBlocks;
				for (int32_t i = 0; i < M; i++) if (orig.child[i]) total += mbvhNode[orig.child[i]].isLeaf() ? leafBlocks : blocks[orig.child[i]];
				blocks[n] = total, visited++;
				continue;
			}
			if (d == stopDepth) { visited += skip[k++]; continue; } // in block order, as the roots
			BVH_FATAL_ERROR_IF( stackPtr + M + 1 > STACK, "MBVH::BlockLayout(), tree too deep." );
			stack[stackPtr] = n, stackDepth[stackPtr++] = d | 0x80000000; // back to n after its children
			for (int32_t i = M - 1; i >= 0; i--) if (orig.child[i])
			{
				if (mbvhNode[orig.child[i]].isLeaf()) blocks[orig.child[i]] = 0;
				else stack[stackPtr] = orig.child[i], stackDepth[stackPtr++] = d + 1;
			}
		}
		return visited;
	};
	this->ParallelFor( true, count, [&]( uint32_t k ) { inner[k] = sweep1( root[k], ~0u, 0 ); } );
	const Index total = sweep1( 0, depth, inner );
	// sweep 2: a depth-first walk from 'start' assigns base[] to its children and lists the interior
	// nodes in order[] from 'first' on; a subtree root at 'stopDepth' gets its stretch of order[] instead.
	auto sweep2 = [&]( const Index start, const uint32_t stopDepth, Index first )
	{
		Index stack[STACK];
		uint32_t stackDepth[STACK], stackPtr = 0, k = 0;
		stack[stackPtr] = start, stackDepth[stackPtr++] = 0;
		while (stackPtr)
		{
			--stackPtr;
			const Index n = stack[stackPtr];
			const uint32_t d = stackDepth[stackPtr];
			if (d == stopDepth) { rank[k] = first, first += inner[k], k++; continue; }
			const MBVHNode& orig = mbvhNode[n];
			order[first++] = n;
			uint32_t cursor = base[n] + nodeBlocks;
			for (int32_t i = 0; i < M; i++) if (orig.child[i] && mbvhNode[orig.child[i]].isLeaf()) cursor += leafBlocks;
			for (int32_t i = 0; i < M; i++) if (interior( orig.child[i] )) base[orig.child[i]] = cursor, cursor += blocks[orig.child[i]];
			BVH_FATAL_ERROR_IF( stackPtr + M > STACK, "MBVH::BlockLayout(), tree too deep." );
			for (int32_t i = M - 1; i >= 0; i--) if (interior( orig.child[i] )) stack[stackPtr] = orig.child[i], stackDepth[stackPtr++] = d + 1;
		}
	};
	base[0] = 0;
	sweep2( 0, depth, 0 );
	this->ParallelFor( true, count, [&]( uint32_t k ) { sweep2( root[k], ~0u, rank[k] ); } );
	AlignedFree( mem );
	return total;
}

TEMPLATED void BVH4_CPU<Float, Index>::ConvertFrom( MBVH<4, Float, Index>& original )
{
	// get a copy of the input bvh4; as BVH8_CPU, with fewer lanes and without the null leaf.
	if (&original != &bvh4) ownBVH4 = false; // bvh isn't ours; don't delete in destructor.
	rebuildable = ownBVH4; // false: Refit and Optimize modify the external tree in place
	bvh4.ReferenceFrom( original );
	const bool discard = settings.discardIntermediates && ownBVH4;
	bvh4.lQuads = lQuads, bvh4.c_int = c_int, bvh4.c_trav = c_trav;
	bvh4.ConvertForCPULayout();
	if (&original != &bvh4) original = bvh4; // avoid caller holding freed pointer.
	// from here on only bvh4.bvh.primIdx is read; the binary nodes can go.
	if (discard && bvh4.ownBVH) AlignedFree( bvh4.bvh.bvhNode ), bvh4.bvh.bvhNode = 0;
	// allocate if needed
	// leaves are stored only as leaf blocks: they get no node record.
	const Index leavesNeeded = bvh4.LeafCount(), nodesNeeded = bvh4.usedNodes - leavesNeeded;
	const Index blocksNeeded = nodesNeeded * (sizeof( BVHNode ) / 64) + leavesNeeded * (sizeof( BVHTriLeaf ) / 64); // here, block = cacheline.
	// Child slots store the block index in 29 bits; refuse to build beyond that.
	BVH_FATAL_ERROR_IF( blocksNeeded > 0x1fffffff, "BVH4_CPU::ConvertFrom, BVH does not fit in 29-bit block indices." );
	if (allocatedBlocks < blocksNeeded)
	{
		AlignedFree( bvh4Data );
		bvh4Data = (CacheLine*)AlignedAlloc( (size_t)blocksNeeded * 64 );
		allocatedBlocks = (uint32_t)blocksNeeded;
	}
	CopyBasePropertiesFrom( bvh4 );
	// start conversion.
	const Index nodeCount = bvh4.usedNodes;
	constexpr uint32_t NODE_BLOCKS = sizeof( BVHNode ) / 64, LEAF_BLOCKS = sizeof( BVHTriLeaf ) / 64;
	uint32_t* blocks = (uint32_t*)AlignedAlloc( (size_t)nodeCount * sizeof( uint32_t ) );
	uint32_t* base = (uint32_t*)AlignedAlloc( (size_t)nodeCount * sizeof( uint32_t ) );
	Index* order = (Index*)AlignedAlloc( (size_t)nodeCount * sizeof( Index ) );
	const Index interior = bvh4.BlockLayout( NODE_BLOCKS, LEAF_BLOCKS, blocks, base, order );
	// sweep 3: every node's address and its children's addresses are now known, so the nodes no
	// longer depend on each other. They are written in block order, so each task writes one
	// contiguous stretch of the output, front to back.
	const uint32_t tasks = TaskCount( PoolAvailable() && nodeCount >= (Index)MT_CONVERT_MIN_NODES, nodeCount, MT_CONVERT_TASK_NODES, MT_CONVERT_MAX_TASKS );
	ParallelFor( true, tasks, [&]( uint32_t task )
	{
		for (Index j = SliceStart( interior, task, tasks ), last = SliceStart( interior, task + 1, tasks ); j < last; j++) EmitNode( bvh4, base, order[j] );
	} );
	usedBlocks = blocks[0];
	AlignedFree( blocks ), AlignedFree( base ), AlignedFree( order );
	// the layout is self-contained: release the MBVH and the rest of the BVH2, leaving bvh4 empty, as Load() leaves it.
	if (discard) bvh4 = MBVH<4, Float, Index>( context );
}

// BVH8_CPU implementation
// ----------------------------------------------------------------------------

TEMPLATED BVH8_CPU<Float, Index>::BVH8_CPU( BVH8_CPU&& other ) noexcept
{
	*this = other;
	// The embedded bvh8 must let go too: owned or not, this object now refers to
	// the same buffers, and only one of the two may release them.
	other.bvh8.ReleaseOwnership();
	other.bvh8Data = 0;
}

// move assignment: release what we hold, then take over 'other'.
TEMPLATED BVH8_CPU<Float, Index>& BVH8_CPU<Float, Index>::operator=( BVH8_CPU&& other ) noexcept
{
	if (this != &other) this->~BVH8_CPU(), new (this) BVH8_CPU( tinybvh_move( other ) );
	return *this;
}

TEMPLATED BVH8_CPU<Float, Index>::~BVH8_CPU()
{
	if (!ownBVH8) bvh8.ReleaseOwnership(); // clear out pointers we don't own.
	AlignedFree( bvh8Data );
}

// forwarders
TEMPLATED void BVH8_CPU<Float, Index>::Build( const Vertex* v, const Index p ) { Build( Slice( v, p * 3, sizeof( Vertex ) ) ); }
TEMPLATED void BVH8_CPU<Float, Index>::Build( const Slice& vertices ) { Build( vertices, 0, 0 ); }
TEMPLATED void BVH8_CPU<Float, Index>::Build( const Vertex* v, const Index* i, const Index p ) { Build( Slice( v, p * 3, sizeof( Vertex ) ), i, p ); }
TEMPLATED void BVH8_CPU<Float, Index>::BuildHQ( const Vertex* v, const Index p ) { BuildHQ( Slice( v, p * 3, sizeof( Vertex ) ) ); }
TEMPLATED void BVH8_CPU<Float, Index>::BuildHQ( const Slice& vertices ) { BuildHQ( vertices, 0, 0 ); }
TEMPLATED void BVH8_CPU<Float, Index>::BuildHQ( const Vertex* v, const Index* i, const Index p ) { BuildHQ( Slice( v, p * 3, sizeof( Vertex ) ), i, p ); }
TEMPLATED void BVH8_CPU<Float, Index>::BuildHQ( const Slice& v, const Index* i, Index p ) { ScopedFlag hq( settings.useSpatialSplits, true ); Build( v, i, p ); }

TEMPLATED void BVH8_CPU<Float, Index>::Build( const Slice& vertices, const Index* indices, Index prims )
{
	// a tree received through ConvertFrom is not ours to rebuild: drop the reference, start afresh.
	if (!ownBVH8) bvh8.DropReference( context ), ownBVH8 = true;
	// propagate settings for this layout to the underlying layout
	this->PassSettingsTo( bvh8 ), this->PassSettingsTo( bvh8.bvh );
	// as for BVH4_CPU: the SBVH builder stops at the size of one leaf.
	bvh8.bvh.hqLeafPrims = (Index)BVHTriLeaf::PRIMS;
	bvh8.bvh.settings.keepSplitting = true; // small leaves: the collapse in ConvertForCPULayout groups them
	// build underlying layout
	bvh8.bvh.Build( vertices, indices, prims );
	if (settings.discardIntermediates && ownBVH8 && bvh8.ownBVH) AlignedFree( bvh8.bvh.fragment ), bvh8.bvh.fragment = 0;
	// convert to BVH8_CPU layout
	// as for BVH4_CPU: only the SBVH path sizes its leaves here; the others need the collapse.
	ConvertFrom( bvh8 );
}

TEMPLATED bool BVH8_CPU<Float, Index>::Save( const char* fileName )
{
	std::fstream s{ fileName, s.binary | s.out };
	if (!s) return false;
	const uint32_t header = this->CacheHeader();
	s.write( (char*)&header, sizeof( uint32_t ) );
	s.write( (char*)&triCount, sizeof( Index ) );
	s.write( (char*)this, sizeof( BVH8_CPU ) );
	s.write( (char*)bvh8Data, (size_t)usedBlocks * 64 );
	// write errors may only surface when the stream is flushed
	s.close();
	return !s.fail();
}

TEMPLATED bool BVH8_CPU<Float, Index>::Load( const char* fileName, const Index expectedTris )
{
	// open file and check contents
	std::fstream s{ fileName, s.binary | s.in };
	if (!s) return false;
	BVHContext tmp = context;
	uint32_t header;
	Index fileTriCount;
	s.read( (char*)&header, sizeof( uint32_t ) );
	if (header != this->CacheHeader()) return false;
	s.read( (char*)&fileTriCount, sizeof( Index ) );
	if (fileTriCount != expectedTris) return false;
	// all checks passed: release what *this holds, then overwrite it with the file's image.
	uint32_t* opmapKeep = this->opmap, opmapNKeep = this->opmapN; // opacity maps are caller-owned; keep what was set.
	*this = BVH8_CPU( tmp );
	s.read( (char*)this, sizeof( BVH8_CPU ) );
	context = tmp; // can't load context; function pointers will differ.
	this->opmap = opmapKeep, this->opmapN = opmapNKeep;
	bvh8Data = (CacheLine*)AlignedAlloc( (size_t)usedBlocks * 64 );
	allocatedBlocks = usedBlocks;
	s.read( (char*)bvh8Data, (size_t)usedBlocks * 64 );
	bvh8.DropReference( context ); // holds raw file data: reset, don't free.
	return true;
}

TEMPLATED void BVH8_CPU<Float, Index>::Optimize( const uint32_t iterations, uint32_t mu )
{
	BVH_FATAL_ERROR_IF( bvh8.mbvhNode == 0, "BVH8_CPU::Optimize( .. ), no BVH8 to optimize (discarded, or loaded from file)." );
	bvh8.bvh.Optimize( iterations, mu ); // the conversion below does the one collapse
	ConvertFrom( bvh8 ); // as in Build
}

TEMPLATED void BVH8_CPU<Float, Index>::Refit()
{
	// refit the binary tree: the conversion below collapses from it, not from the bvh8 nodes.
	bvh8.bvh.Refit();
	ConvertFrom( bvh8 );
}

TEMPLATED Float BVH8_CPU<Float, Index>::SAHCost( const Index nodeIdx ) const
{
	return bvh8.SAHCost( nodeIdx );
}

// Write one node of the BVH8_CPU layout, plus the leaf blocks of its leaf children.
// Everything this touches is either read-only input or memory owned exclusively by
// this node, so the nodes may be written in any order and from any thread.
TEMPLATED void BVH8_CPU<Float, Index>::EmitNode( MBVH<8, Float, Index>& src, const uint32_t* base, const uint32_t nullLeafBlock, Index n )
{
	const typename MBVH<8, Float, Index>::MBVHNode& orig = src.mbvhNode[n];
	if (orig.isLeaf()) return; // leaves are emitted as part of their parent
	BVHNode* newNode = (BVHNode*)(bvh8Data + base[n]);
	memset( newNode, 0, sizeof( BVHNode ) );
	constexpr uint32_t NODE_BLOCKS = sizeof( BVHNode ) / 64;
	int32_t cidx = tinybvh_emit_children<BVHNode, 8, Float, Index>( newNode, src, orig, base, base[n] + NODE_BLOCKS, (char*)bvh8Data, LEAF_BIT );
	// unused child slots point at the shared degenerate 'null leaf'.
	for (; cidx < 8; cidx++)
	{
		newNode->xmin[cidx] = bvh_far<Float>, newNode->xmax[cidx] = -bvh_far<Float>;
		newNode->ymin[cidx] = bvh_far<Float>, newNode->ymax[cidx] = -bvh_far<Float>;
		newNode->zmin[cidx] = bvh_far<Float>, newNode->zmax[cidx] = -bvh_far<Float>;
		newNode->child[cidx] = nullLeafBlock + LEAF_BIT;
	}
}

TEMPLATED void BVH8_CPU<Float, Index>::ConvertFrom( MBVH<8, Float, Index>& original )
{
	// get a copy of the input bvh8
	if (&original != &bvh8) ownBVH8 = false; // bvh isn't ours; don't delete in destructor.
	rebuildable = ownBVH8; // false: Refit and Optimize modify the external tree in place
	bvh8.ReferenceFrom( original );
	const bool discard = settings.discardIntermediates && ownBVH8;
	bvh8.lQuads = lQuads, bvh8.c_int = c_int, bvh8.c_trav = c_trav;
	bvh8.ConvertForCPULayout();
	if (&original != &bvh8) original = bvh8; // avoid caller from holding freed pointer.
	if (discard && bvh8.ownBVH) AlignedFree( bvh8.bvh.bvhNode ), bvh8.bvh.bvhNode = 0;
	// allocate if needed - leaves are stored only as leaf blocks: they get no node record.
	const Index leavesNeeded = bvh8.LeafCount(), nodesNeeded = bvh8.usedNodes - leavesNeeded;
	Index blocksNeeded = nodesNeeded * (sizeof( BVHNode ) / 64) + leavesNeeded * (sizeof( BVHTriLeaf ) / 64); // here, block = cacheline.
	// reserve one extra leaf at the end; a degenerate 'null leaf' that unused child slots point to.
	const uint32_t nullLeafBlock = (uint32_t)blocksNeeded;
	blocksNeeded += sizeof( BVHTriLeaf ) / 64;
	// Child slots store the block index in 29 bits; refuse to build beyond that.
	BVH_FATAL_ERROR_IF( blocksNeeded > 0x1fffffff, "BVH8_CPU::ConvertFrom, BVH does not fit in 29-bit block indices." );
	if (allocatedBlocks < blocksNeeded)
	{
		AlignedFree( bvh8Data );
		bvh8Data = (CacheLine*)AlignedAlloc( (size_t)blocksNeeded * 64 );
		allocatedBlocks = (uint32_t)blocksNeeded;
	}
	CopyBasePropertiesFrom( bvh8 );
	memset( bvh8Data + nullLeafBlock, 0, sizeof( BVHTriLeaf ) );
	// start conversion.
	const Index nodeCount = bvh8.usedNodes;
	constexpr uint32_t NODE_BLOCKS = sizeof( BVHNode ) / 64, LEAF_BLOCKS = sizeof( BVHTriLeaf ) / 64;
	uint32_t* blocks = (uint32_t*)AlignedAlloc( (size_t)nodeCount * sizeof( uint32_t ) );
	uint32_t* base = (uint32_t*)AlignedAlloc( (size_t)nodeCount * sizeof( uint32_t ) );
	Index* order = (Index*)AlignedAlloc( (size_t)nodeCount * sizeof( Index ) );
	const Index interior = bvh8.BlockLayout( NODE_BLOCKS, LEAF_BLOCKS, blocks, base, order );
	// sweep 3: every node's address and its children's addresses are now known, so the nodes no
	// longer depend on each other. They are written in block order, so each task writes one
	// contiguous stretch of the output, front to back.
	const uint32_t tasks = TaskCount( PoolAvailable() && nodeCount >= (Index)MT_CONVERT_MIN_NODES, nodeCount, MT_CONVERT_TASK_NODES, MT_CONVERT_MAX_TASKS );
	ParallelFor( true, tasks, [&]( uint32_t task )
	{
		for (Index j = SliceStart( interior, task, tasks ), last = SliceStart( interior, task + 1, tasks ); j < last; j++) EmitNode( bvh8, base, nullLeafBlock, order[j] );
	} );
	BVH_FATAL_ERROR_IF( blocks[0] > nullLeafBlock, "BVH8_CPU::ConvertFrom, block count underestimated." );
	usedBlocks = nullLeafBlock + sizeof( BVHTriLeaf ) / 64;
	AlignedFree( blocks ), AlignedFree( base ), AlignedFree( order );
	// the layout is self-contained: release the MBVH and the rest of the BVH2, leaving bvh8 empty, as Load() leaves it.
	if (discard) bvh8 = MBVH<8, Float, Index>( context );
}

// BVH8_CWBVH implementation
// ----------------------------------------------------------------------------

TEMPLATED BVH8_CWBVH<Float, Index>::BVH8_CWBVH( BVH8_CWBVH&& other ) noexcept
{
	*this = other;
	// The embedded bvh8 must let go too: owned or not, this object now refers to
	// the same buffers, and only one of the two may release them.
	other.bvh8.ReleaseOwnership();
	other.bvh8Data = 0;
	other.bvh8Tris = 0;
}

// move assignment: release what we hold, then take over 'other'.
TEMPLATED BVH8_CWBVH<Float, Index>& BVH8_CWBVH<Float, Index>::operator=( BVH8_CWBVH&& other ) noexcept
{
	if (this != &other) this->~BVH8_CWBVH(), new (this) BVH8_CWBVH( tinybvh_move( other ) );
	return *this;
}

TEMPLATED BVH8_CWBVH<Float, Index>::~BVH8_CWBVH()
{
	if (!ownBVH8) bvh8.ReleaseOwnership(); // clear out pointers we don't own.
	AlignedFree( bvh8Data );
	AlignedFree( bvh8Tris );
}

// forwarders
TEMPLATED void BVH8_CWBVH<Float, Index>::Build( const bvhvec4* v, const Index p ) { Build( Slice( v, p * 3, sizeof( bvhvec4 ) ) ); }
TEMPLATED void BVH8_CWBVH<Float, Index>::Build( const Slice& v ) { Build( v, 0, 0 ); }
TEMPLATED void BVH8_CWBVH<Float, Index>::Build( const bvhvec4* v, const Index* i, const Index p ) { Build( Slice( v, p * 3, sizeof( bvhvec4 ) ), i, p ); }
TEMPLATED void BVH8_CWBVH<Float, Index>::BuildHQ( const bvhvec4* v, const Index p ) { BuildHQ( Slice( v, p * 3, sizeof( bvhvec4 ) ) ); }
TEMPLATED void BVH8_CWBVH<Float, Index>::BuildHQ( const Slice& vertices ) { BuildHQ( vertices, 0, 0 ); }
TEMPLATED void BVH8_CWBVH<Float, Index>::BuildHQ( const bvhvec4* v, const Index* i, const Index p ) { BuildHQ( Slice( v, p * 3, sizeof( bvhvec4 ) ), i, p ); }
TEMPLATED void BVH8_CWBVH<Float, Index>::BuildHQ( const Slice& v, const Index* i, Index p ) { ScopedFlag hq( settings.useSpatialSplits, true ); Build( v, i, p ); }

TEMPLATED void BVH8_CWBVH<Float, Index>::Build( const Slice& vertices, const Index* indices, Index prims )
{
	// a tree received through ConvertFrom is not ours to rebuild: drop the reference, start afresh.
	if (!ownBVH8) bvh8.DropReference( context ), ownBVH8 = true;
	// propagate settings for this layout to the underlying layout
	this->PassSettingsTo( bvh8 ), this->PassSettingsTo( bvh8.bvh );
	// build underlying layout
	bvh8.bvh.Build( vertices, indices, prims );
	// split leaves larger than a leaf slot; the collapse decides which small subtrees become leaves,
	// rather than FitLeafs taking each one that fits. Not keepSplitting, unlike BVH4_CPU: leaves
	// here are priced per prim, and from one-prim leaves the collapse makes leaves too small to pay.
	bvh8.bvh.SplitLeafs( 3 );
	// convert to BVH8_CWBVH layout
	bvh8.leafPrimLimit = 3; // a cwbvh leaf slot holds at most 3 prims
	bvh8.ConvertFrom( bvh8.bvh, true );
	ConvertFrom( bvh8, true );
}

TEMPLATED void BVH8_CWBVH<Float, Index>::Optimize( const uint32_t iterations, uint32_t mu )
{
	bvh8.Optimize( iterations, mu );
	ConvertFrom( bvh8, true );
}

TEMPLATED Float BVH8_CWBVH<Float, Index>::SAHCost( const Index nodeIdx ) const
{
	return bvh8.SAHCost( nodeIdx );
}

TEMPLATED bool BVH8_CWBVH<Float, Index>::Save( const char* fileName )
{
	std::fstream s{ fileName, s.binary | s.out };
	if (!s) return false;
	const uint32_t header = this->CacheHeader();
	s.write( (char*)&header, sizeof( uint32_t ) );
	s.write( (char*)&triCount, sizeof( Index ) );
	s.write( (char*)this, sizeof( BVH8_CWBVH ) );
	s.write( (char*)bvh8Data, (size_t)usedBlocks * 16 );
	s.write( (char*)bvh8Tris, (size_t)usedTriBlocks * 16 );
	// write errors may only surface when the stream is flushed
	s.close();
	return !s.fail();
}

TEMPLATED bool BVH8_CWBVH<Float, Index>::Load( const char* fileName, const Index expectedTris )
{
	// open file and check contents
	std::fstream s{ fileName, s.binary | s.in };
	if (!s) return false;
	BVHContext tmp = context;
	uint32_t header;
	Index fileTriCount;
	s.read( (char*)&header, sizeof( uint32_t ) );
	if (header != this->CacheHeader()) return false;
	s.read( (char*)&fileTriCount, sizeof( Index ) );
	if (fileTriCount != expectedTris) return false;
	// all checks passed: release what *this holds, then overwrite it with the file's image.
	uint32_t* opmapKeep = this->opmap, opmapNKeep = this->opmapN; // opacity maps are caller-owned; keep what was set.
	*this = BVH8_CWBVH( tmp );
	s.read( (char*)this, sizeof( BVH8_CWBVH ) );
	context = tmp; // can't load context; function pointers will differ.
	this->opmap = opmapKeep, this->opmapN = opmapNKeep;
	bvh8Data = (bvhvec4*)AlignedAlloc( (size_t)usedBlocks * 16 );
	bvh8Tris = (bvhvec4*)AlignedAlloc( (size_t)usedTriBlocks * 16 );
	allocatedBlocks = usedBlocks, allocatedTris = usedTriBlocks;
	s.read( (char*)bvh8Data, (size_t)usedBlocks * 16 );
	s.read( (char*)bvh8Tris, (size_t)usedTriBlocks * 16 );
	bvh8.DropReference( context ); // holds raw file data: reset, don't free.
	return true;
}

// quantization exponent, guarded against zero / denormal / NaN extents.
static int32_t CWBVHQuantExp( const float extent )
{
	if (!(extent > 0)) return -126; // zero, denormal or NaN extent
	// ceil( log2( x ) ) for positive x is its unbiased exponent, plus one unless
	// the mantissa is exactly 1; no need to call out to log2f for that.
	const uint32_t b = tinybvh_as_uint( extent * (1.0f / 255.0f) );
	const int32_t e = (int32_t)((b >> 23) & 255) - 127;
	if (e < -126) return -126;	// subnormal product
	if (e > 125) return 126;	// inf, or an exponent that would clamp anyway
	return (b & 0x7FFFFF) ? e + 1 : e;
}

// SlotPermutation: greedy child node ordering from "Efficient Incoherent Ray
// Traversal on GPUs Through Compressed Wide BVHs", Ylitie et al. 2017.
TEMPLATED uint32_t BVH8_CWBVH<Float, Index>::SlotPermutation( const MBVH<8, Float, Index>& bvh8, const Index nodeIdx,
	const Vec3& nodeLo, const float rsx, const float rsy, const float rsz, uint8_t* const qbase ) const
{
	const typename MBVH<8, Float, Index>::MBVHNode* const orig = &bvh8.mbvhNode[nodeIdx];
	const Vec3 nodeCentroid = (orig->aabbMin + orig->aabbMax) * 0.5f;
	float cost[8][8];
	int32_t assignment[8];
	bool isSlotEmpty[8];
	for (int32_t s = 0; s < 8; s++) isSlotEmpty[s] = true, assignment[s] = -1;
	for (int32_t i = 0; i < 8; i++)
	{
		if (orig->child[i] == 0) { for (int32_t s = 0; s < 8; s++) cost[s][i] = bvh_far<float>; continue; }
		const typename MBVH<8, Float, Index>::MBVHNode* const child = &bvh8.mbvhNode[orig->child[i]];
		const Vec3 d = (child->aabbMin + child->aabbMax) * 0.5f - nodeCentroid;
		for (int32_t s = 0; s < 8; s++)
			cost[s][i] = (float)(((s & 4) ? -d.x : d.x) + ((s & 2) ? -d.y : d.y) + ((s & 1) ? -d.z : d.z));
	}
	while (1)
	{
		float minCost = bvh_far<float>;
		int32_t minEntryx = -1, minEntryy = -1;
		for (int32_t s = 0; s < 8; s++) if (isSlotEmpty[s]) for (int32_t i = 0; i < 8; i++)
			if (assignment[i] == -1 && cost[s][i] < minCost)
				minCost = cost[s][i], minEntryx = s, minEntryy = i;
		if (minEntryx == -1) break;
		isSlotEmpty[minEntryx] = false, assignment[minEntryy] = minEntryx;
	}
	// An absent child is never assigned: the nibble of a slot it would have taken
	// stays 0xF, which the caller reads as an empty slot.
	uint32_t perm = 0xFFFFFFFF;
	for (uint32_t i = 0; i < 8; i++) if (assignment[i] != -1) perm ^= (0xF ^ i) << (assignment[i] * 4);
	// quantize the child bounds into the slots they were just assigned to. An
	// empty slot gets an inverted box, which no ray can enter.
	for (uint32_t i = 0; i < 8; i++)
	{
		const uint32_t c = (perm >> (i * 4)) & 15;
		if (c == 15)
		{
			qbase[i + 0] = qbase[i + 8] = qbase[i + 16] = 255;
			qbase[i + 24] = qbase[i + 32] = qbase[i + 40] = 0;
			continue;
		}
		const typename MBVH<8, Float, Index>::MBVHNode* const child = &bvh8.mbvhNode[orig->child[c]];
		qbase[i + 0] = (uint8_t)tinybvh_clamp( (int32_t)floorf( (float)(child->aabbMin.x - nodeLo.x) * rsx ), 0, 255 );
		qbase[i + 8] = (uint8_t)tinybvh_clamp( (int32_t)floorf( (float)(child->aabbMin.y - nodeLo.y) * rsy ), 0, 255 );
		qbase[i + 16] = (uint8_t)tinybvh_clamp( (int32_t)floorf( (float)(child->aabbMin.z - nodeLo.z) * rsz ), 0, 255 );
		qbase[i + 24] = (uint8_t)tinybvh_clamp( (int32_t)ceilf( (float)(child->aabbMax.x - nodeLo.x) * rsx ), 0, 255 );
		qbase[i + 32] = (uint8_t)tinybvh_clamp( (int32_t)ceilf( (float)(child->aabbMax.y - nodeLo.y) * rsy ), 0, 255 );
		qbase[i + 40] = (uint8_t)tinybvh_clamp( (int32_t)ceilf( (float)(child->aabbMax.z - nodeLo.z) * rsz ), 0, 255 );
	}
	return perm;
}

// Convert a BVH8 to the format specified in: "Efficient Incoherent Ray Traversal on GPUs Through
// Compressed Wide BVHs", Ylitie et al. 2017. Adapted from code by "AlanWBFT".
TEMPLATED void BVH8_CWBVH<Float, Index>::ConvertFrom( const MBVH<8, Float, Index>& original, bool compact )
{
	// get a copy of the original bvh8
	if (&original != &bvh8) ownBVH8 = false; // bvh isn't ours; don't delete in destructor.
	bvh8.ReferenceFrom( original );
	BVH_FATAL_ERROR_IF( bvh8.mbvhNode[0].isLeaf(), "BVH8_CWBVH::ConvertFrom( .. ), converting a single-node bvh." );
	CopyBasePropertiesFrom( bvh8 );
	uint32_t nodeCap = tinybvh_max( 128u, bvh8.triCount >> 1 );
	if (bvh8Data == 0 || nodeCap > allocatedBlocks)
	{
		AlignedFree( bvh8Data );
		bvh8Data = (bvhvec4*)AlignedAlloc( nodeCap * 16 );
		allocatedBlocks = nodeCap;
	}
#ifdef CWBVH_COMPRESSED_TRIS
	const uint32_t triCap = bvh8.idxCount * 4;
#else
	const uint32_t triCap = bvh8.idxCount * 3;
#endif
	if (bvh8Tris == 0 || triCap > allocatedTris)
	{
		AlignedFree( bvh8Tris );
		bvh8Tris = (bvhvec4*)AlignedAlloc( triCap * 16 );
		allocatedTris = triCap;
	}
	uint32_t stackCap = TINYBVH_STACK_SIZE, stackPtr = 1;
	uint32_t* stackNodeIdx = (uint32_t*)AlignedAlloc( stackCap * 4 );
	uint32_t* stackNodeAddr = (uint32_t*)AlignedAlloc( stackCap * 4 );
	stackNodeIdx[0] = 0, stackNodeAddr[0] = 0;
	uint32_t nodeDataPtr = 5, triDataPtr = 0;
	uint32_t slotsUsed = 0, nodeBlocks = 0, leafPrims = 0, leafBlocks = 0;
	// prim indices in output order; the triangle data itself is written after the walk.
	uint32_t* triPrim = (uint32_t*)AlignedAlloc( (size_t)tinybvh_max( 1u, (uint32_t)bvh8.idxCount ) * 4 );
	uint32_t nTris = 0;
	while (stackPtr > 0)
	{
		const uint32_t origIdx = stackNodeIdx[--stackPtr];
		const typename MBVH<8, Float, Index>::MBVHNode* orig = &bvh8.mbvhNode[origIdx];
		const uint32_t currentNodeAddr = stackNodeAddr[stackPtr];
		if (nodeDataPtr + 45 > allocatedBlocks)
		{
			const uint32_t newCap = tinybvh_max( allocatedBlocks + (allocatedBlocks >> 1), nodeDataPtr + 45 );
			bvhvec4* newData = (bvhvec4*)AlignedAlloc( newCap * 16 );
			memcpy( newData, bvh8Data, nodeDataPtr * 16 );
			AlignedFree( bvh8Data );
			bvh8Data = newData, allocatedBlocks = newCap;
		}
		const Vec3 nodeLo = orig->aabbMin, nodeHi = orig->aabbMax;
		const int32_t ex = CWBVHQuantExp( nodeHi.x - nodeLo.x );
		const int32_t ey = CWBVHQuantExp( nodeHi.y - nodeLo.y );
		const int32_t ez = CWBVHQuantExp( nodeHi.z - nodeLo.z );
		const uint32_t bx = (uint32_t)(127 - ex) << 23, by = (uint32_t)(127 - ey) << 23, bz = (uint32_t)(127 - ez) << 23;
		const float rsx = tinybvh_as_float( bx ), rsy = tinybvh_as_float( by ), rsz = tinybvh_as_float( bz ); // 2^-e, exact
		uint8_t* const qbase = (uint8_t*)&bvh8Data[currentNodeAddr + 2];
		uint8_t* const metaField = ((uint8_t*)&bvh8Data[currentNodeAddr + 1]) + 8;
		// greedy child node ordering, with the child bounds quantized into their
		// slots while they are still in registers.
		const uint32_t perm = SlotPermutation( bvh8, origIdx, nodeLo, rsx, rsy, rsz, qbase );
		uint32_t slotChild[8] = {};
		for (uint32_t i = 0; i < 8; i++)
		{
			const uint32_t c = (perm >> (i * 4)) & 15;
			if (c != 15) slotChild[i] = orig->child[c];
		}
		// every byte of the record is written below, so no clearing is needed.
		*(uint64_t*)metaField = 0;
		int32_t internalChildCount = 0, leafChildTriCount = 0, childBaseIndex = 0, triangleBaseIndex = 0;
		uint8_t imask = 0;
		for (int32_t i = 0; i < 8; i++)
		{
			if (slotChild[i] == 0) continue;
			const typename MBVH<8, Float, Index>::MBVHNode* const child = &bvh8.mbvhNode[slotChild[i]];
			slotsUsed++;
			if (!child->isLeaf())
			{
				// interior node, set params and push onto stack
				const uint32_t childNodeAddr = nodeDataPtr;
				if (internalChildCount++ == 0) childBaseIndex = childNodeAddr / 5;
				nodeDataPtr += 5, imask |= 1 << i;
				metaField[i] = (uint8_t)((1 << 5) | (24 + i));
				if (stackPtr == stackCap)
				{
					const uint32_t newCap = stackCap * 2;
					uint32_t* ni = (uint32_t*)AlignedAlloc( newCap * 4 );
					uint32_t* na = (uint32_t*)AlignedAlloc( newCap * 4 );
					memcpy( ni, stackNodeIdx, stackCap * 4 ), memcpy( na, stackNodeAddr, stackCap * 4 );
					AlignedFree( stackNodeIdx ), AlignedFree( stackNodeAddr );
					stackNodeIdx = ni, stackNodeAddr = na, stackCap = newCap;
				}
				stackNodeIdx[stackPtr] = slotChild[i], stackNodeAddr[stackPtr++] = childNodeAddr;
				continue;
			}
			// leaf node
			const uint32_t tcount = child->triCount;
			BVH_FATAL_ERROR_IF( tcount == 0 || tcount > 3,
				"BVH8_CWBVH::ConvertFrom( .. ), leaf with unsupported triangle count; call BVH::SplitLeafs( 3 ) first." );
			if (leafChildTriCount == 0) triangleBaseIndex = triDataPtr;
			const int32_t unaryEncodedTriCount = tcount == 1 ? 0b001 : tcount == 2 ? 0b011 : 0b111;
			metaField[i] = (uint8_t)((unaryEncodedTriCount << 5) | leafChildTriCount);
			leafChildTriCount += tcount;
			leafPrims += tcount, leafBlocks++;
			for (uint32_t j = 0; j < tcount; j++)
				triPrim[nTris + j] = (uint32_t)bvh8.bvh.primIdx[child->firstTri + j];
		#ifdef CWBVH_COMPRESSED_TRIS
			nTris += tcount, triDataPtr += tcount * 4;
		#else
			nTris += tcount, triDataPtr += tcount * 3;
		#endif
		}
		nodeBlocks++;
		const uint8_t exyzAndimask[4] = { (uint8_t)(ex + 127), (uint8_t)(ey + 127), (uint8_t)(ez + 127), imask };
		bvh8Data[currentNodeAddr + 0] = bvhvec4( nodeLo, tinybvh_bitcast<float>( exyzAndimask ) );
		bvh8Data[currentNodeAddr + 1].x = tinybvh_as_float( childBaseIndex );
		bvh8Data[currentNodeAddr + 1].y = tinybvh_as_float( triangleBaseIndex );
	}
	AlignedFree( stackNodeIdx ), AlignedFree( stackNodeAddr );
	// Triangle data, in output order. Pulled out of the walk: there the vertex
	// fetch sits behind a second scattered load and has nothing to overlap with,
	// here it is one flat loop that keeps many misses in flight.
	{
		const int8_t* const vbase = bvh8.bvh.verts.data;
		const size_t vstride = bvh8.bvh.verts.stride;
		bvhvec4* const out = bvh8Tris;
		for (uint32_t k = 0; k < nTris; k++)
		{
			const uint32_t pf = k + 64 < nTris ? k + 64 : k;
			TINYBVH_PREFETCH( vbase + (size_t)triPrim[pf] * 3 * vstride );
			const uint32_t primIdx = triPrim[k];
			Index i0, i1, i2;
			GET_PRIM_INDICES_I0_I1_I2( bvh8.bvh, primIdx );
		#ifdef CWBVH_COMPRESSED_TRIS
			PrecomputeTriangle( bvh8.bvh.verts, i0, i1, i2, &out[k * 4] );
			out[k * 4 + 3] = bvhvec4( 0, 0, 0, tinybvh_as_float( primIdx ) );
		#else
			bvhvec4 v0, v1, v2;
			memcpy( &v0, vbase + (size_t)i0 * vstride, 16 );
			memcpy( &v1, vbase + (size_t)i1 * vstride, 16 );
			memcpy( &v2, vbase + (size_t)i2 * vstride, 16 );
			out[k * 3 + 0] = v2 - v0, out[k * 3 + 1] = v1 - v0;
			v0.w = tinybvh_as_float( primIdx );
			out[k * 3 + 2] = v0;
		#endif
		}
	}
	AlignedFree( triPrim );
	usedBlocks = nodeDataPtr;
	usedTriBlocks = triDataPtr;
	if (compact && allocatedBlocks > usedBlocks)
	{
		bvhvec4* trimmed = (bvhvec4*)AlignedAlloc( (size_t)usedBlocks * 16 );
		memcpy( trimmed, bvh8Data, (size_t)usedBlocks * 16 );
		AlignedFree( bvh8Data );
		bvh8Data = trimmed, allocatedBlocks = usedBlocks;
	}
#ifdef CWBVH_REPORT_FULLNESS
	// The two fullness numbers Haydel et al. report for every build: how much of
	// each 8-slot node block and each 3-triangle leaf the collapse actually filled.
	printf( "CWBVH: %.2f children/node (max 8), %.2f prims/leaf (max 3), %.1f bytes/tri\n",
		nodeBlocks ? (float)slotsUsed / (float)nodeBlocks : 0.0f,
		leafBlocks ? (float)leafPrims / (float)leafBlocks : 0.0f,
		triCount ? (float)(usedBlocks + usedTriBlocks) * 16.0f / (float)triCount : 0.0f );
#else
	(void)slotsUsed, (void)nodeBlocks, (void)leafPrims, (void)leafBlocks;
#endif
}

TEMPLATED int32_t BVH4_CPU<Float, Index>::Intersect( Ray& ray ) const
{
	VALIDATE_RAY( ray );
	OCTANT_DISPATCH( IntersectOctant, ray )
}

TEMPLATED bool BVH4_CPU<Float, Index>::IsOccluded( const Ray& ray ) const
{
	VALIDATE_RAY( ray );
	OCTANT_DISPATCH( IsOccludedOctant, ray )
}

TEMPLATED int32_t BVH8_CPU<Float, Index>::Intersect( Ray& ray ) const
{
	VALIDATE_RAY( ray );
	OCTANT_DISPATCH( IntersectOctant, ray )
}

TEMPLATED bool BVH8_CPU<Float, Index>::IsOccluded( const Ray& ray ) const
{
	VALIDATE_RAY( ray );
	OCTANT_DISPATCH( IsOccludedOctant, ray )
}

// Intersect_CWBVH:
// Intersect a compressed 8-wide BVH with a ray. For debugging only, not efficient.
// This is here to test data before it goes to the GPU.
#define STACK_POP() { ngroup = traversalStack[--stackPtr]; }
#define STACK_PUSH() { traversalStack[stackPtr++] = ngroup; }
TINYBVH_FORCEINLINE uint32_t extract_byte( const uint32_t i, const uint32_t n ) { return (i >> (n * 8)) & 0xFF; }
TINYBVH_FORCEINLINE uint32_t sign_extend_s8x4( const uint32_t i )
{
	// asm("prmt.b32 %0, %1, 0x0, 0x0000BA98;" : "=r"(v) : "r"(i)); // BA98: 1011`1010`1001`1000
	// with the given parameters, prmt will extend the sign to all bits in a byte.
	uint32_t b0 = (i & 0b10000000000000000000000000000000) ? 0xff000000 : 0;
	uint32_t b1 = (i & 0b00000000100000000000000000000000) ? 0x00ff0000 : 0;
	uint32_t b2 = (i & 0b00000000000000001000000000000000) ? 0x0000ff00 : 0;
	uint32_t b3 = (i & 0b00000000000000000000000010000000) ? 0x000000ff : 0;
	return b0 + b1 + b2 + b3; // probably can do better than this.
}
TEMPLATED int32_t BVH8_CWBVH<Float, Index>::Intersect( Ray& ray ) const
{
	bvhuint2 traversalStack[TINYBVH_STACK_SIZE * 4 /* wide trees push more nodes per step */];
	uint32_t hitAddr = 0, stackPtr = 0;
	bvhvec2 triangleuv( 0, 0 );
	const bvhvec4* blasNodes = bvh8Data, * blasTris = bvh8Tris;
	float tmin = 0, tmax = ray.hit.t;
	const uint32_t octinv = (7 - ((ray.D.x < 0 ? 4 : 0) | (ray.D.y < 0 ? 2 : 0) | (ray.D.z < 0 ? 1 : 0))) * 0x1010101;
	bvhuint2 ngroup = bvhuint2( 0, 0b10000000000000000000000000000000 ), tgroup = bvhuint2( 0 );
	do
	{
		if (ngroup.y > 0x00FFFFFF)
		{
			const uint32_t hits = ngroup.y, imask = ngroup.y;
			const uint32_t child_bit_index = tinybvh_bfind( hits ), child_node_base_index = ngroup.x;
			ngroup.y &= ~(1 << child_bit_index);
			if (ngroup.y > 0x00FFFFFF) { STACK_PUSH( /* nodeGroup */ ); }
			{
				const uint32_t slot_index = (child_bit_index - 24) ^ (octinv & 255);
				const uint32_t relative_index = tinybvh_popc( imask & ~(0xFFFFFFFF << slot_index) );
				const uint32_t child_node_index = child_node_base_index + relative_index;
				const bvhvec4 n0 = blasNodes[child_node_index * 5 + 0], n1 = blasNodes[child_node_index * 5 + 1];
				const bvhvec4 n2 = blasNodes[child_node_index * 5 + 2], n3 = blasNodes[child_node_index * 5 + 3];
				const bvhvec4 n4 = blasNodes[child_node_index * 5 + 4], p = n0;
				// n0.w holds three 127-biased quantization exponents plus imask.
				const uint32_t e4 = as_uint( n0.w );
				ngroup.x = as_uint( n1.x ), tgroup.x = as_uint( n1.y ), tgroup.y = 0;
				uint32_t hitmask = 0;
				const uint32_t vx = (e4 & 255) << 23u; const float adjusted_idirx = tinybvh_as_float( vx ) * ray.rD.x;
				const uint32_t vy = ((e4 >> 8) & 255) << 23u; const float adjusted_idiry = tinybvh_as_float( vy ) * ray.rD.y;
				const uint32_t vz = ((e4 >> 16) & 255) << 23u; const float adjusted_idirz = tinybvh_as_float( vz ) * ray.rD.z;
				const float origx = -(ray.O.x - p.x) * ray.rD.x;
				const float origy = -(ray.O.y - p.y) * ray.rD.y;
				const float origz = -(ray.O.z - p.z) * ray.rD.z;
				{	// First 4
					const uint32_t meta4 = tinybvh_as_uint( n1.z ), is_inner4 = (meta4 & (meta4 << 1)) & 0x10101010;
					const uint32_t inner_mask4 = sign_extend_s8x4( is_inner4 << 3 );
					const uint32_t bit_index4 = (meta4 ^ (octinv & inner_mask4)) & 0x1F1F1F1F;
					const uint32_t child_bits4 = (meta4 >> 5) & 0x07070707;
					uint32_t swizzledLox = (ray.rD.x < 0) ? tinybvh_as_uint( n3.z ) : tinybvh_as_uint( n2.x ), swizzledHix = (ray.rD.x < 0) ? tinybvh_as_uint( n2.x ) : tinybvh_as_uint( n3.z );
					uint32_t swizzledLoy = (ray.rD.y < 0) ? tinybvh_as_uint( n4.x ) : tinybvh_as_uint( n2.z ), swizzledHiy = (ray.rD.y < 0) ? tinybvh_as_uint( n2.z ) : tinybvh_as_uint( n4.x );
					uint32_t swizzledLoz = (ray.rD.z < 0) ? tinybvh_as_uint( n4.z ) : tinybvh_as_uint( n3.x ), swizzledHiz = (ray.rD.z < 0) ? tinybvh_as_uint( n3.x ) : tinybvh_as_uint( n4.z );
					float tminx[4], tminy[4], tminz[4], tmaxx[4], tmaxy[4], tmaxz[4];
					tminx[0] = ((swizzledLox >> 0) & 0xFF) * adjusted_idirx + origx, tminx[1] = ((swizzledLox >> 8) & 0xFF) * adjusted_idirx + origx, tminx[2] = ((swizzledLox >> 16) & 0xFF) * adjusted_idirx + origx;
					tminx[3] = ((swizzledLox >> 24) & 0xFF) * adjusted_idirx + origx, tminy[0] = ((swizzledLoy >> 0) & 0xFF) * adjusted_idiry + origy, tminy[1] = ((swizzledLoy >> 8) & 0xFF) * adjusted_idiry + origy;
					tminy[2] = ((swizzledLoy >> 16) & 0xFF) * adjusted_idiry + origy, tminy[3] = ((swizzledLoy >> 24) & 0xFF) * adjusted_idiry + origy, tminz[0] = ((swizzledLoz >> 0) & 0xFF) * adjusted_idirz + origz;
					tminz[1] = ((swizzledLoz >> 8) & 0xFF) * adjusted_idirz + origz, tminz[2] = ((swizzledLoz >> 16) & 0xFF) * adjusted_idirz + origz, tminz[3] = ((swizzledLoz >> 24) & 0xFF) * adjusted_idirz + origz;
					tmaxx[0] = ((swizzledHix >> 0) & 0xFF) * adjusted_idirx + origx, tmaxx[1] = ((swizzledHix >> 8) & 0xFF) * adjusted_idirx + origx, tmaxx[2] = ((swizzledHix >> 16) & 0xFF) * adjusted_idirx + origx;
					tmaxx[3] = ((swizzledHix >> 24) & 0xFF) * adjusted_idirx + origx, tmaxy[0] = ((swizzledHiy >> 0) & 0xFF) * adjusted_idiry + origy, tmaxy[1] = ((swizzledHiy >> 8) & 0xFF) * adjusted_idiry + origy;
					tmaxy[2] = ((swizzledHiy >> 16) & 0xFF) * adjusted_idiry + origy, tmaxy[3] = ((swizzledHiy >> 24) & 0xFF) * adjusted_idiry + origy, tmaxz[0] = ((swizzledHiz >> 0) & 0xFF) * adjusted_idirz + origz;
					tmaxz[1] = ((swizzledHiz >> 8) & 0xFF) * adjusted_idirz + origz, tmaxz[2] = ((swizzledHiz >> 16) & 0xFF) * adjusted_idirz + origz, tmaxz[3] = ((swizzledHiz >> 24) & 0xFF) * adjusted_idirz + origz;
					for (int32_t i = 0; i < 4; i++)
					{
						// Use VMIN, VMAX to compute the slabs
						const float cmin = tinybvh_max( tinybvh_max( tinybvh_max( tminx[i], tminy[i] ), tminz[i] ), tmin );
						const float cmax = tinybvh_min( tinybvh_min( tinybvh_min( tmaxx[i], tmaxy[i] ), tmaxz[i] ), tmax );
						if (cmin <= cmax) hitmask |= extract_byte( child_bits4, i ) << extract_byte( bit_index4, i );
					}
				}
				{	// Second 4
					const uint32_t meta4 = tinybvh_as_uint( n1.w ), is_inner4 = (meta4 & (meta4 << 1)) & 0x10101010;
					const uint32_t inner_mask4 = sign_extend_s8x4( is_inner4 << 3 );
					const uint32_t bit_index4 = (meta4 ^ (octinv & inner_mask4)) & 0x1F1F1F1F;
					const uint32_t child_bits4 = (meta4 >> 5) & 0x07070707;
					uint32_t swizzledLox = (ray.rD.x < 0) ? tinybvh_as_uint( n3.w ) : tinybvh_as_uint( n2.y ), swizzledHix = (ray.rD.x < 0) ? tinybvh_as_uint( n2.y ) : tinybvh_as_uint( n3.w );
					uint32_t swizzledLoy = (ray.rD.y < 0) ? tinybvh_as_uint( n4.y ) : tinybvh_as_uint( n2.w ), swizzledHiy = (ray.rD.y < 0) ? tinybvh_as_uint( n2.w ) : tinybvh_as_uint( n4.y );
					uint32_t swizzledLoz = (ray.rD.z < 0) ? tinybvh_as_uint( n4.w ) : tinybvh_as_uint( n3.y ), swizzledHiz = (ray.rD.z < 0) ? tinybvh_as_uint( n3.y ) : tinybvh_as_uint( n4.w );
					float tminx[4], tminy[4], tminz[4], tmaxx[4], tmaxy[4], tmaxz[4];
					tminx[0] = ((swizzledLox >> 0) & 0xFF) * adjusted_idirx + origx, tminx[1] = ((swizzledLox >> 8) & 0xFF) * adjusted_idirx + origx, tminx[2] = ((swizzledLox >> 16) & 0xFF) * adjusted_idirx + origx;
					tminx[3] = ((swizzledLox >> 24) & 0xFF) * adjusted_idirx + origx, tminy[0] = ((swizzledLoy >> 0) & 0xFF) * adjusted_idiry + origy, tminy[1] = ((swizzledLoy >> 8) & 0xFF) * adjusted_idiry + origy;
					tminy[2] = ((swizzledLoy >> 16) & 0xFF) * adjusted_idiry + origy, tminy[3] = ((swizzledLoy >> 24) & 0xFF) * adjusted_idiry + origy, tminz[0] = ((swizzledLoz >> 0) & 0xFF) * adjusted_idirz + origz;
					tminz[1] = ((swizzledLoz >> 8) & 0xFF) * adjusted_idirz + origz, tminz[2] = ((swizzledLoz >> 16) & 0xFF) * adjusted_idirz + origz, tminz[3] = ((swizzledLoz >> 24) & 0xFF) * adjusted_idirz + origz;
					tmaxx[0] = ((swizzledHix >> 0) & 0xFF) * adjusted_idirx + origx, tmaxx[1] = ((swizzledHix >> 8) & 0xFF) * adjusted_idirx + origx, tmaxx[2] = ((swizzledHix >> 16) & 0xFF) * adjusted_idirx + origx;
					tmaxx[3] = ((swizzledHix >> 24) & 0xFF) * adjusted_idirx + origx, tmaxy[0] = ((swizzledHiy >> 0) & 0xFF) * adjusted_idiry + origy, tmaxy[1] = ((swizzledHiy >> 8) & 0xFF) * adjusted_idiry + origy;
					tmaxy[2] = ((swizzledHiy >> 16) & 0xFF) * adjusted_idiry + origy, tmaxy[3] = ((swizzledHiy >> 24) & 0xFF) * adjusted_idiry + origy, tmaxz[0] = ((swizzledHiz >> 0) & 0xFF) * adjusted_idirz + origz;
					tmaxz[1] = ((swizzledHiz >> 8) & 0xFF) * adjusted_idirz + origz, tmaxz[2] = ((swizzledHiz >> 16) & 0xFF) * adjusted_idirz + origz, tmaxz[3] = ((swizzledHiz >> 24) & 0xFF) * adjusted_idirz + origz;
					for (int32_t i = 0; i < 4; i++)
					{
						const float cmin = tinybvh_max( tinybvh_max( tinybvh_max( tminx[i], tminy[i] ), tminz[i] ), tmin );
						const float cmax = tinybvh_min( tinybvh_min( tinybvh_min( tmaxx[i], tmaxy[i] ), tmaxz[i] ), tmax );
						if (cmin <= cmax) hitmask |= extract_byte( child_bits4, i ) << extract_byte( bit_index4, i );
					}
				}
				ngroup.y = (hitmask & 0xFF000000) | (as_uint( n0.w ) >> 24), tgroup.y = hitmask & 0x00FFFFFF;
			}
		}
		else tgroup = ngroup, ngroup = bvhuint2( 0 );
		while (tgroup.y != 0)
		{
		#ifdef CWBVH_COMPRESSED_TRIS
			// "Fast Ray-Triangle Intersections by Coordinate Transformation", Baldwin & Weber, 2016.
			const uint32_t triangleIndex = tinybvh_bfind( tgroup.y );
			const int32_t triAddr = tgroup.x + triangleIndex * 4;
			tgroup.y -= 1 << triangleIndex;
			const bvhvec4 T2 = blasTris[triAddr + 2];
			const float transD = T2.x * ray.D.x + T2.y * ray.D.y + T2.z * ray.D.z;
			if (transD == 0) continue; // ray parallel to the triangle plane
			const float transS = T2.x * ray.O.x + T2.y * ray.O.y + T2.z * ray.O.z + T2.w;
			const float d = -transS / transD;
			if (!(d > 0 && d < tmax)) continue; // also rejects NaN
			const bvhvec4 T0 = blasTris[triAddr + 0], T1 = blasTris[triAddr + 1];
			const Vec3 I = ray.O + d * ray.D;
			const float u = T0.x * I.x + T0.y * I.y + T0.z * I.z + T0.w;
			const float v = T1.x * I.x + T1.y * I.y + T1.z * I.z + T1.w;
			if (!(u >= 0 && v >= 0 && u + v <= 1)) continue;
			triangleuv = bvhvec2( u, v ), tmax = d;
			hitAddr = as_uint( blasTris[triAddr + 3].w );
		#else
			// Moeller-Trumbore intersection.
			uint32_t triangleIndex = tinybvh_bfind( tgroup.y );
			tgroup.y -= 1 << triangleIndex;
			int32_t triAddr = tgroup.x + triangleIndex * 3;
			const Vec3 e2 = Vec3( blasTris[triAddr + 0] ), e1 = Vec3( blasTris[triAddr + 1] );
			const Vec3 v0 = blasTris[triAddr + 2];
			MOLLER_TRUMBORE_TEST( tmax, continue );
			triangleuv = bvhvec2( u, v ), tmax = t;
			hitAddr = as_uint( blasTris[triAddr + 2].w );
		#endif
		}
		if (ngroup.y > 0x00FFFFFF) continue;
		if (stackPtr > 0) { STACK_POP( /* nodeGroup */ ); }
		else
		{
			ray.hit.t = tmax;
			if (tmax < bvh_far<Float>) ray.hit.u = triangleuv.x, ray.hit.v = triangleuv.y, ray.hit.prim = hitAddr;
			break;
		}
	} while (true);
	return 0;
}

// DOBB_LUT implementation
// ----------------------------------------------------------------------------

// Proxy k-DOP axes: 3 coordinate axes, 6 edge diagonals, 4 cube-corner diagonals.
static const bvhvec3 proxyKDopAxes[DOBB_AXIS_COUNT] = {
	// coordinate axes
	bvhvec3( 1.0f, 0.0f, 0.0f ),
	bvhvec3( 0.0f, 1.0f, 0.0f ),
	bvhvec3( 0.0f, 0.0f, 1.0f ),
	// edge diagonals
	tinybvh_normalize( bvhvec3( 1.0f, 1.0f, 0.0f ) ),
	tinybvh_normalize( bvhvec3( 1.0f, -1.0f, 0.0f ) ),
	tinybvh_normalize( bvhvec3( 1.0f, 0.0f, 1.0f ) ),
	tinybvh_normalize( bvhvec3( 1.0f, 0.0f, -1.0f ) ),
	tinybvh_normalize( bvhvec3( 0.0f, 1.0f, 1.0f ) ),
	tinybvh_normalize( bvhvec3( 0.0f, 1.0f, -1.0f ) ),
	// cube-corner diagonals, pointing towards the vertices of the unit cube
	tinybvh_normalize( bvhvec3( 1.0f, 1.0f, 1.0f ) ),
	tinybvh_normalize( bvhvec3( 1.0f, 1.0f, -1.0f ) ),
	tinybvh_normalize( bvhvec3( 1.0f, -1.0f, 1.0f ) ),
	tinybvh_normalize( bvhvec3( 1.0f, -1.0f, -1.0f ) ),
};

DOBB_LUT::Mat3f DOBB_LUT::GetRawEntry( const uint32_t rotIdx ) const
{
	// expand an indexed rotation into a float matrix.
	Mat3f ret;
	const Mat3i& rotMat = rotationLUT[rotIdx];
	for (uint32_t rowIdx = 0; rowIdx < 3; rowIdx++) for (uint32_t colIdx = 0; colIdx < 3; colIdx++)
		ret.m[rowIdx][colIdx] = rotationValueLUT[rotMat.m[rowIdx][colIdx]];
	return ret;
}

uint8_t DOBB_LUT::GetRotationForBasis( const bvhvec3( &basis )[3] ) const
{
	bvhvec3 axis;
	float angle;
	BasisToAxisAngle( basis, axis, angle );
	return axisAzimuthLUT[AxisAngleToCell( axis, angle )];
}

// Rodrigues' rotation formula, https://en.wikipedia.org/wiki/Rodrigues%27_rotation_formula.
// Axis must be normalized.
DOBB_LUT::Mat3f DOBB_LUT::RodriguesRotMat( const bvhvec3& axis, const float angle )
{
	const float cs = cosf( angle ), sn = sinf( angle ), oneMinusCos = 1 - cs;
	Mat3f ret;
	ret.m[0][0] = cs + oneMinusCos * axis.x * axis.x;
	ret.m[0][1] = oneMinusCos * axis.x * axis.y - sn * axis.z;
	ret.m[0][2] = oneMinusCos * axis.x * axis.z + sn * axis.y;
	ret.m[1][0] = oneMinusCos * axis.x * axis.y + sn * axis.z;
	ret.m[1][1] = cs + oneMinusCos * axis.y * axis.y;
	ret.m[1][2] = oneMinusCos * axis.y * axis.z - sn * axis.x;
	ret.m[2][0] = oneMinusCos * axis.x * axis.z - sn * axis.y;
	ret.m[2][1] = oneMinusCos * axis.y * axis.z + sn * axis.x;
	ret.m[2][2] = cs + oneMinusCos * axis.z * axis.z;
	return ret;
}

void DOBB_LUT::BuildRotationLUT()
{
	// rotations by i * delta, i = 1..m, in both directions, about each proxy axis.
	const float delta = DOBB_PI / (2.0f * DOBB_SMALL_M);
	Mat3f rawRotations[DOBB_ROTATION_COUNT];
	uint32_t rotationsIdx = 0;
	for (uint32_t axisIdx = 0; axisIdx < DOBB_AXIS_COUNT; axisIdx++) for (int i = 1; i <= DOBB_SMALL_M; i++)
	{
		rawRotations[rotationsIdx++] = RodriguesRotMat( proxyKDopAxes[axisIdx], i * delta );
		rawRotations[rotationsIdx++] = RodriguesRotMat( proxyKDopAxes[axisIdx], i * -delta );
	}
	// store each matrix entry as an index into a table of distinct values.
	uint8_t rotValUsed = 0;
	for (uint32_t rotIdx = 0; rotIdx < DOBB_ROTATION_COUNT; rotIdx++)
		for (uint32_t rowIdx = 0; rowIdx < 3; rowIdx++) for (uint32_t colIdx = 0; colIdx < 3; colIdx++)
		{
			const float currRawValue = rawRotations[rotIdx].m[rowIdx][colIdx];
			bool found = false;
			for (uint8_t rotValIdx = 0; rotValIdx < rotValUsed; rotValIdx++)
				if (fabsf( rotationValueLUT[rotValIdx] - currRawValue ) < 0.000001f)
				{
					found = true;
					rotationLUT[rotIdx].m[rowIdx][colIdx] = rotValIdx;
					break;
				}
			if (found) continue;
			BVH_FATAL_ERROR_IF( rotValUsed >= DOBB_MAX_ROTATION_VALUES, "DOBB_LUT::BuildRotationLUT(), more distinct rotation values than DOBB_MAX_ROTATION_VALUES." );
			rotationValueLUT[rotValUsed] = currRawValue;
			rotationLUT[rotIdx].m[rowIdx][colIdx] = rotValUsed++;
		}
}

void DOBB_LUT::BuildReprojectionLUT()
{
	// for each rotation and each signed local axis: the proxy planes to reproject with.
	for (uint32_t rotationIdx = 0; rotationIdx < DOBB_ROTATION_COUNT; rotationIdx++)
	{
		const Mat3f rotation = GetRawEntry( rotationIdx );
		for (uint32_t candidateRotAxisIdx = 0; candidateRotAxisIdx < 3; candidateRotAxisIdx++)
		{
			const bvhvec3 candidateAxis = rotation.Column( candidateRotAxisIdx );
			FindQuadSphereTriangle( candidateAxis, reprojectionLUT[rotationIdx][candidateRotAxisIdx * 2] );
			FindQuadSphereTriangle( -candidateAxis, reprojectionLUT[rotationIdx][candidateRotAxisIdx * 2 + 1] );
		}
	}
}

void DOBB_LUT::BasisToAxisAngle( const bvhvec3( &basis )[3], bvhvec3& axis, float& angle )
{
	// angle from the trace ("reverse Rodrigues").
	const float trace = basis[0].x + basis[1].y + basis[2].z;
	angle = acosf( tinybvh_clamp( (trace - 1.0f) * 0.5f, -1.0f, 1.0f ) );
	const float sinAngle = sinf( angle );
	if (sinAngle > 1e-4f)
	{
		// general case: axis from the antisymmetric part.
		axis = tinybvh_normalize( bvhvec3( basis[1].z - basis[2].y, basis[2].x - basis[0].z, basis[0].y - basis[1].x ) );
	}
	else if (angle < 1.0f)
	{
		// angle is roughly 0: the axis is arbitrary.
		axis = bvhvec3( 0.0f, 0.0f, 1.0f );
	}
	else
	{
		// angle is roughly PI: axis from the symmetric part.
		const float diagonal[3] = { basis[0].x, basis[1].y, basis[2].z };
		uint32_t largestIdx = 0;
		if (diagonal[1] > diagonal[largestIdx]) largestIdx = 1;
		if (diagonal[2] > diagonal[largestIdx]) largestIdx = 2;
		bvhvec3 components;
		components[largestIdx] = sqrtf( tinybvh_max( (diagonal[largestIdx] + 1.0f) * 0.5f, 0.0f ) );
		for (uint32_t componentIdx = 0; componentIdx < 3; componentIdx++)
		{
			if (componentIdx == largestIdx) continue;
			// m[largest][k] + m[k][largest]
			const float symmetricSum = basis[componentIdx][largestIdx] + basis[largestIdx][componentIdx];
			components[componentIdx] = symmetricSum / (4.0f * components[largestIdx]);
		}
		axis = tinybvh_normalize( components );
	}
}

uint32_t DOBB_LUT::ToBin( const float fraction, const uint32_t binCount )
{
	return (uint32_t)tinybvh_clamp( fraction * binCount, 0.0f, (float)(binCount - 1) );
}

uint32_t DOBB_LUT::AxisAngleToCell( const bvhvec3& axis, const float angle )
{
	// slot an (axis, angle) combination into the quantized cells.
	const float azimuth = atan2f( axis.y, axis.x );
	const float polar = acosf( tinybvh_clamp( axis.z, -1.0f, 1.0f ) );
	const uint32_t azimuthBin = ToBin( (azimuth + DOBB_PI) / (2.0f * DOBB_PI), AZIMUTH_BINS );
	const uint32_t polarBin = ToBin( polar / DOBB_PI, POLAR_BINS );
	const uint32_t angleBin = ToBin( angle / DOBB_PI, ANGLE_BINS );
	return (angleBin * POLAR_BINS + polarBin) * AZIMUTH_BINS + azimuthBin;
}

float DOBB_LUT::Similarity( const bvhvec3( &capitalB )[3], const uint32_t rotIdx ) const
{
	// absolute dot products of all axis pairs; the best permutation gives the similarity.
	const Mat3f rotMat = GetRawEntry( rotIdx );
	Mat3f dotMat;
	for (uint32_t i = 0; i < 3; i++)
	{
		const bvhvec3 r = rotMat.Column( i );
		for (uint32_t j = 0; j < 3; j++) dotMat.m[i][j] = fabsf( tinybvh_dot( r, capitalB[j] ) );
	}
	static const int Perms[6][3] = { { 0, 1, 2 }, { 0, 2, 1 }, { 1, 0, 2 }, { 1, 2, 0 }, { 2, 0, 1 }, { 2, 1, 0 } };
	float maxSim = 0.0f;
	for (uint32_t i = 0; i < 6; i++)
		maxSim = tinybvh_max( maxSim, dotMat.m[0][Perms[i][0]] + dotMat.m[1][Perms[i][1]] + dotMat.m[2][Perms[i][2]] );
	return maxSim;
}

uint8_t DOBB_LUT::BruteForceBestRotation( const bvhvec3( &basis )[3] ) const
{
	float bestSim = -1.0f;
	uint8_t bestRot = 0;
	for (uint8_t rotationIdx = 0; rotationIdx < DOBB_ROTATION_COUNT; rotationIdx++)
	{
		const float sim = Similarity( basis, rotationIdx );
		if (sim > bestSim) bestSim = sim, bestRot = rotationIdx;
	}
	return bestRot;
}

void DOBB_LUT::BuildAxisAzimuthLUT()
{
	// best rotation for the center of each (angle, polar, azimuth) cell.
	for (uint32_t angleBin = 0; angleBin < ANGLE_BINS; angleBin++)
		for (uint32_t polarBin = 0; polarBin < POLAR_BINS; polarBin++)
			for (uint32_t azimuthBin = 0; azimuthBin < AZIMUTH_BINS; azimuthBin++)
			{
				const float angle = (angleBin + 0.5f) / ANGLE_BINS * DOBB_PI;
				const float polar = (polarBin + 0.5f) / POLAR_BINS * DOBB_PI;
				const float azimuth = (azimuthBin + 0.5f) / AZIMUTH_BINS * 2.0f * DOBB_PI - DOBB_PI;
				const bvhvec3 axis( sinf( polar ) * cosf( azimuth ), sinf( polar ) * sinf( azimuth ), cosf( polar ) );
				const Mat3f cellRotation = RodriguesRotMat( axis, angle );
				const bvhvec3 basis[3] = { cellRotation.Column( 0 ), cellRotation.Column( 1 ), cellRotation.Column( 2 ) };
				const uint32_t cellIdx = (angleBin * POLAR_BINS + polarBin) * AZIMUTH_BINS + azimuthBin;
				axisAzimuthLUT[cellIdx] = BruteForceBestRotation( basis );
			}
}

// Each triangle of the quad sphere corresponds to a face center, an edge midpoint and
// a corner of the unit cube.
void DOBB_LUT::FindQuadSphereTriangle( const bvhvec3& direction, ReprojectionEntry& entry )
{
	// face center
	bvhvec3 faceCenter( 0.0f );
	uint8_t majorAxis = 0;
	if (fabsf( direction[1] ) > fabsf( direction[majorAxis] )) majorAxis = 1;
	if (fabsf( direction[2] ) > fabsf( direction[majorAxis] )) majorAxis = 2;
	faceCenter[majorAxis] = direction[majorAxis] >= 0.0f ? 1.0f : -1.0f;
	QuadSpherePointToProxyAxis( faceCenter, entry.axisIdx[0], entry.sign[0] );
	// cube corner
	bvhvec3 cubeCorner = faceCenter;
	const int minorAxisFirst = (majorAxis + 1) % 3, minorAxisSecond = (majorAxis + 2) % 3;
	const float minorAxisFirstSign = direction[minorAxisFirst] >= 0.0f ? 1.0f : -1.0f;
	const float minorAxisSecondSign = direction[minorAxisSecond] >= 0.0f ? 1.0f : -1.0f;
	cubeCorner[minorAxisFirst] = minorAxisFirstSign;
	cubeCorner[minorAxisSecond] = minorAxisSecondSign;
	QuadSpherePointToProxyAxis( cubeCorner, entry.axisIdx[1], entry.sign[1] );
	// edge midpoint
	bvhvec3 edgeMidPoint = faceCenter;
	if (fabsf( direction[minorAxisFirst] ) >= fabsf( direction[minorAxisSecond] ))
		edgeMidPoint[minorAxisFirst] = minorAxisFirstSign;
	else
		edgeMidPoint[minorAxisSecond] = minorAxisSecondSign;
	QuadSpherePointToProxyAxis( edgeMidPoint, entry.axisIdx[2], entry.sign[2] );
}

void DOBB_LUT::QuadSpherePointToProxyAxis( const bvhvec3& quadSpherePoint, uint8_t& axisIdx, int8_t& sign )
{
	const bvhvec3 pointDirection = tinybvh_normalize( quadSpherePoint );
	for (uint8_t proxyAxisIdx = 0; proxyAxisIdx < DOBB_AXIS_COUNT; proxyAxisIdx++)
	{
		const float alignment = tinybvh_dot( proxyKDopAxes[proxyAxisIdx], pointDirection );
		if (alignment > 0.999f) { axisIdx = proxyAxisIdx, sign = 1; return; }
		if (alignment < -0.999f) { axisIdx = proxyAxisIdx, sign = -1; return; }
	}
}

// BVH_DOBB implementation
// ----------------------------------------------------------------------------

TEMPLATED BVH_DOBB<Float, Index>::~BVH_DOBB()
{
	if (!ownBVH8) bvh8.ReleaseOwnership(); // clear out pointers we don't own.
	AlignedFree( dobbNode );
	AlignedFree( dobbTris );
}

TEMPLATED BVH_DOBB<Float, Index>::BVH_DOBB( BVH_DOBB&& other ) noexcept
{
	*this = other;
	// both objects now refer to the same buffers; only this one may release them.
	other.bvh8.ReleaseOwnership();
	other.dobbNode = 0;
	other.dobbTris = 0;
}

// move assignment: release what we hold, then take over 'other'.
TEMPLATED BVH_DOBB<Float, Index>& BVH_DOBB<Float, Index>::operator=( BVH_DOBB&& other ) noexcept
{
	if (this != &other) this->~BVH_DOBB(), new (this) BVH_DOBB( tinybvh_move( other ) );
	return *this;
}

// forwarders
TEMPLATED void BVH_DOBB<Float, Index>::Build( const Vertex* vertices, const Index primCount ) { Build( Slice( vertices, primCount * 3, sizeof( Vertex ) ), 0, 0 ); }
TEMPLATED void BVH_DOBB<Float, Index>::Build( const Slice& vertices ) { Build( vertices, 0, 0 ); }
TEMPLATED void BVH_DOBB<Float, Index>::Build( const Vertex* vertices, const Index* indices, const Index primCount ) { Build( Slice( vertices, primCount * 3, sizeof( Vertex ) ), indices, primCount ); }

TEMPLATED void BVH_DOBB<Float, Index>::Build( const Slice& vertices, const Index* indices, const Index primCount )
{
	// a tree received through ConvertFrom is not ours to rebuild: drop the reference, start afresh.
	if (!ownBVH8) bvh8.DropReference( context ), ownBVH8 = true;
	BVH_FATAL_ERROR_IF( settings.useSpatialSplits, "BVH_DOBB::Build( .. ), spatial splits are not supported." );
	BVH_FATAL_ERROR_IF( settings.usePresplitting, "BVH_DOBB::Build( .. ), presplitting is not supported." );
	// propagate settings for this layout to the underlying layout
	this->PassSettingsTo( bvh8 ), this->PassSettingsTo( bvh8.bvh );
	// build the binary BVH: Bonsai, or the reference builder without the SIMD builders.
	bvh8.bvh.Build( vertices, indices, primCount );
	bvh8.bvh.Compact();
	// leaves with at most 2 triangles (a no-op if that is already true)
	Quadify();
	// Build 8-wide BVH using SAH-optimal widening
	bvh8.leafPrimLimit = 2;
	bvh8.ConvertFrom( bvh8.bvh );
	// create the oriented tree
	ConvertFrom( bvh8 );
}

// Quadify: split leaves until they hold at most 2 triangles. The first triangle of a leaf
// is paired with the triangle that minimizes the surface area of the pair's AABB.
TEMPLATED void BVH_DOBB<Float, Index>::Quadify()
{
	BVH& bvh = bvh8.bvh;
	// room for the new nodes: a leaf of n > 2 triangles becomes ceil( n / 2 ) leaves. Builds without
	// spatial splits allocate 2 nodes per triangle, which always suffices.
	Index extra = 0;
	for (Index i = 0; i < bvh.usedNodes; i++)
		if (i != 1 && bvh.bvhNode[i].isLeaf() && bvh.bvhNode[i].triCount > 2) extra += 2 * ((bvh.bvhNode[i].triCount + 1) / 2 - 1);
	BVH_FATAL_ERROR_IF( bvh.usedNodes + extra > bvh.allocatedNodes, "BVH_DOBB::Quadify(), the node pool has no room for the split leaves." );
	Index stack[DOBB_STACK_SIZE], stackIdx = 0;
	stack[stackIdx++] = 0;
	while (stackIdx > 0)
	{
		typename BVH::BVHNode& currNode = bvh.bvhNode[stack[--stackIdx]];
		if (currNode.triCount <= 2)
		{
			// interior node, or leaf with at most 2 triangles: nothing to split.
			if (currNode.isLeaf()) continue;
			BVH_FATAL_ERROR_IF( stackIdx + 2 > DOBB_STACK_SIZE, "BVH_DOBB::Quadify(), stack overflow; the tree is too deep." );
			stack[stackIdx++] = currNode.leftFirst, stack[stackIdx++] = currNode.leftFirst + 1;
			continue;
		}
		// leaf with more than 2 triangles: bounds of the first triangle
		const Index firstTri = currNode.leftFirst;
		Index i0, i1, i2;
		GET_PRIM_INDICES_I0_I1_I2( bvh, bvh.primIdx[firstTri] );
		const bvhvec3 vert0 = bvh.verts[i0], vert1 = bvh.verts[i1], vert2 = bvh.verts[i2];
		const bvhvec3 firstTriMin = tinybvh_min( vert0, tinybvh_min( vert1, vert2 ) );
		const bvhvec3 firstTriMax = tinybvh_max( vert0, tinybvh_max( vert1, vert2 ) );
		// find the best partner
		float minSA = BVH_FAR;
		Index minPairIdx = firstTri + 1;
		for (Index candidateIdx = firstTri + 1; candidateIdx < firstTri + currNode.triCount; candidateIdx++)
		{
			GET_PRIM_INDICES_I0_I1_I2( bvh, bvh.primIdx[candidateIdx] );
			const bvhvec3 candidateVert0 = bvh.verts[i0], candidateVert1 = bvh.verts[i1], candidateVert2 = bvh.verts[i2];
			const bvhvec3 extent =
				tinybvh_max( firstTriMax, tinybvh_max( candidateVert0, tinybvh_max( candidateVert1, candidateVert2 ) ) ) -
				tinybvh_min( firstTriMin, tinybvh_min( candidateVert0, tinybvh_min( candidateVert1, candidateVert2 ) ) );
			const float candidateSA = extent.x * extent.y + extent.y * extent.z + extent.z * extent.x;
			if (candidateSA < minSA) minSA = candidateSA, minPairIdx = candidateIdx;
		}
		// move the partner next to the first triangle
		tinybvh_swap( bvh.primIdx[firstTri + 1], bvh.primIdx[minPairIdx] );
		// split: left = the pair, right = the remainder; same scheme as BVH::SplitLeafs
		const Index leftIdx = bvh.newNodePtr;
		typename BVH::BVHNode& left = bvh.bvhNode[leftIdx], & right = bvh.bvhNode[leftIdx + 1];
		left = currNode, right = currNode;
		left.triCount = 2, right.triCount = currNode.triCount - 2;
		right.leftFirst = currNode.leftFirst + 2;
		currNode.leftFirst = leftIdx, currNode.triCount = 0;
		bvh.newNodePtr += 2;
		// the remainder may need further splitting
		stack[stackIdx++] = leftIdx + 1;
	}
	bvh.usedNodes = bvh.newNodePtr, bvh.leafsSplit = 2;
	bvh.Refit(); // the split nodes copied the bounds of their parent.
}

// Refit: extents only. Topology, slot layout and the per-node rotations stay as they are; the
// k-DOPs are recomputed from the current vertices and the child boxes requantized in each
// node's stored frame. Unlike BVH8_CPU::Refit, this does not convert again from the source.
TEMPLATED void BVH_DOBB<Float, Index>::Refit()
{
	BVH_FATAL_ERROR_IF(!refittable, "BVH_DOBB::Refit( .. ), refitting a tree with spatial splits.");
	BVH_FATAL_ERROR_IF(dobbNode == 0, "BVH_DOBB::Refit( .. ), dobbNode == 0.");
	BVH_FATAL_ERROR_IF(hasHoles, "BVH_DOBB::Refit( .. ), bvh may have holes.");
	BVH_FATAL_ERROR_IF(bvh8.usedNodes == 0, "BVH_DOBB::Refit( .. ), the source MBVH is gone.");
	BVH_FATAL_ERROR_IF(!bvh8.bvh.verts, "BVH_DOBB::Refit( .. ), no vertex data.");
	BVH_FATAL_ERROR_IF(dobbTris == 0, "BVH_DOBB::Refit(), no triangle data; call Build or ConvertFrom first.");
	// proxy k-DOPs, per MBVH node
	DOBBSidebandData* sideband = (DOBBSidebandData*)AlignedAlloc( bvh8.usedNodes * sizeof(DOBBSidebandData) );
	const DOBB_LUT& lut = GetLUT();
	// pass 1: bottom-up; a child always has a higher index than its parent.
	for (int64_t nodeIdx = (int64_t)bvh8.usedNodes - 1; nodeIdx >= 0; nodeIdx--)
	{
		// start from an empty k-DOP
		for (uint32_t axisIdx = 0; axisIdx < DOBB_AXIS_COUNT; axisIdx++)
		{
			sideband[nodeIdx].kDopPosExtents[axisIdx] = -BVH_FAR;
			sideband[nodeIdx].kDopNegExtents[axisIdx] = BVH_FAR;
		}
		const typename MBVH8::MBVHNode& currNode = bvh8.mbvhNode[nodeIdx];
		if (currNode.isLeaf()) CalcLeafKDop( currNode, sideband[nodeIdx] );
		else CalcInternalKDop( currNode, sideband, sideband[nodeIdx] );
	}
	// pass 2: top-down. Reproject the k-DOPs into each node's stored frame and requantize.
	Index stackBvhNodes[DOBB_STACK_SIZE], stackDobbNodes[DOBB_STACK_SIZE];
	stackBvhNodes[0] = 0, stackDobbNodes[0] = 0;
	Index stackIdx = 1;
	while (stackIdx > 0)
	{
		// pop the next (MBVH node, DOBB node) pair
		stackIdx--;
		const Index currBvhIdx = stackBvhNodes[stackIdx], currDobbIdx = stackDobbNodes[stackIdx];
		const typename MBVH8::MBVHNode& currBvhNode = bvh8.mbvhNode[currBvhIdx];
		BVHNode& currDobbNode = dobbNode[currDobbIdx];
		// child boxes in the node's stored frame
		const uint8_t rotationIdx = currDobbNode.Rotation();
		bvhvec3 childMinPoint[8], childMaxPoint[8];
		if (rotationIdx != DOBB_AABB_ROTATION)
		{
			const DOBB_LUT::Mat3f rotation = lut.GetRawEntry( rotationIdx );
			const bvhvec3 rotatedAxes[6] = {
				rotation.Column( 0 ), -rotation.Column( 0 ),
				rotation.Column( 1 ), -rotation.Column( 1 ),
				rotation.Column( 2 ), -rotation.Column( 2 )
			};
			// reproject the children's k-DOPs onto the signed axes of the frame
			for (uint32_t childIdx = 0; childIdx < currBvhNode.childCount; childIdx++)
				ReprojectExtents( sideband[currBvhNode.child[childIdx]], rotationIdx, rotatedAxes, childMinPoint[childIdx], childMaxPoint[childIdx] );
		}
		else for (uint32_t childIdx = 0; childIdx < currBvhNode.childCount; childIdx++)
		{
			// unrotated: the child boxes are the AABB part of the k-DOPs
			const float* childNegExtents = sideband[currBvhNode.child[childIdx]].kDopNegExtents;
			const float* childPosExtents = sideband[currBvhNode.child[childIdx]].kDopPosExtents;
			childMinPoint[childIdx] = bvhvec3( childNegExtents[0], childNegExtents[1], childNegExtents[2] );
			childMaxPoint[childIdx] = bvhvec3( childPosExtents[0], childPosExtents[1], childPosExtents[2] );
		}
		// quantization grid and quantized child bounds; slots, child base and rotation stay as they are
		QuantizeNode( currDobbNode, childMinPoint, childMaxPoint, currBvhNode.childCount );
		// interior children: their DOBB nodes follow the child base in slot order
		for (uint32_t childIdx = 0; childIdx < currBvhNode.childCount; childIdx++)
		{
			if (!(currDobbNode.iMask & (1u << childIdx))) continue;
			BVH_FATAL_ERROR_IF(stackIdx >= DOBB_STACK_SIZE, "BVH_DOBB::Refit( .. ), stack overflow; the tree is too deep.");
			stackBvhNodes[stackIdx] = currBvhNode.child[childIdx];
			stackDobbNodes[stackIdx++] = currDobbNode.ChildBaseIndex() + tinybvh_popc( currDobbNode.iMask & ((1u << childIdx) - 1) );
		}
	}
	// root bounds, for a TLAS over this BLAS
	aabbMin = bvhvec3( sideband[0].kDopNegExtents[0], sideband[0].kDopNegExtents[1], sideband[0].kDopNegExtents[2] );
	aabbMax = bvhvec3( sideband[0].kDopPosExtents[0], sideband[0].kDopPosExtents[1], sideband[0].kDopPosExtents[2] );
	// the triangle copies in dobbTris follow the moved vertices; order and count are unchanged,
	// so each triangle's index comes from its own v0.w.
	UpdateTriangleData( nullptr, usedTriBlocks / 3 );
	// cleanup
	AlignedFree( sideband );
}

TEMPLATED bool BVH_DOBB<Float, Index>::Save( const char* fileName ) 
{
	std::fstream s{ fileName, s.binary | s.out };
	if (!s) return false;
	const uint32_t header = this->CacheHeader();
	s.write( (char*)&header, sizeof( uint32_t ) );
	s.write( (char*)&triCount, sizeof( Index ) );
	s.write( (char*)this, sizeof( BVH_DOBB ) );
	s.write( (char*)dobbNode, (size_t)usedNodes * sizeof( BVHNode ) );
	s.write( (char*)dobbTris, (size_t)usedTriBlocks * 16 );
	// write errors may only surface when the stream is flushed
	s.close();
	return !s.fail();
}

TEMPLATED bool BVH_DOBB<Float, Index>::Load( const char* fileName, const Index expectedTris )
{
	// open file and check contents
	std::fstream s{ fileName, s.binary | s.in };
	if (!s) return false;
	BVHContext tmp = context;
	uint32_t header;
	Index fileTriCount;
	s.read( (char*)&header, sizeof( uint32_t ) );
	if (header != this->CacheHeader()) return false;
	s.read( (char*)&fileTriCount, sizeof( Index ) );
	if (fileTriCount != expectedTris) return false;
	// all checks passed: release what *this holds, then overwrite it with the file's image.
	uint32_t* opmapKeep = this->opmap, opmapNKeep = this->opmapN; // opacity maps are caller-owned; keep what was set.
	*this = BVH_DOBB( tmp );
	s.read( (char*)this, sizeof( BVH_DOBB ) );
	context = tmp; // can't load context; function pointers will differ.
	this->opmap = opmapKeep, this->opmapN = opmapNKeep;
	dobbNode = (BVHNode*)AlignedAlloc( (size_t)usedNodes * sizeof( BVHNode ) );
	dobbTris = (bvhvec4*)AlignedAlloc( (size_t)usedTriBlocks * 16 );
	allocatedNodes = usedNodes, allocatedTriBlocks = usedTriBlocks;
	s.read( (char*)dobbNode, (size_t)usedNodes * sizeof( BVHNode ) );
	s.read( (char*)dobbTris, (size_t)usedTriBlocks * 16 );
	bvh8.DropReference( context ); // holds raw file data: reset, don't free.
	ownBVH8 = true, refittable = false;
	return true;
}

// Convert an MBVH<8> with at most 2 triangles per leaf to the DOBB layout. Pass 1 builds
// proxy k-DOPs and candidate rotations bottom-up; pass 2 emits compressed nodes top-down.
TEMPLATED void BVH_DOBB<Float, Index>::ConvertFrom( const MBVH8& original )
{
	// an external tree is referenced, not copied: bvh8 then isn't ours to delete.
	if (&original != &bvh8)
	{
		if (ownBVH8) bvh8 = MBVH8( context ); else bvh8.DropReference( context );
		bvh8.ReferenceFrom( original );
		ownBVH8 = false;
	}
	BVH_FATAL_ERROR_IF( bvh8.usedNodes == 0, "BVH_DOBB::ConvertFrom( .. ), source MBVH is empty." );
	BVH_FATAL_ERROR_IF( bvh8.mbvhNode[0].isLeaf(), "BVH_DOBB::ConvertFrom( .. ), root is a leaf (scene has 2 triangles or fewer)." );
	BVH_FATAL_ERROR_IF( bvh8.mayHaveHoles(), "BVH_DOBB::ConvertFrom( .. ), source MBVH may have holes." );
	BVH_FATAL_ERROR_IF( bvh8.bvh.isOverAABBs(), "BVH_DOBB::ConvertFrom( .. ), source is a BVH over AABBs; triangles required." );
	// what the encoding and the passes below require of the source
	for (Index nodeIdx = 0; nodeIdx < bvh8.usedNodes; nodeIdx++)
	{
		const typename MBVH8::MBVHNode& node = bvh8.mbvhNode[nodeIdx];
		// a node slot holds up to 3 triangles ('meta' counts them in unary)
		BVH_FATAL_ERROR_IF( node.isLeaf() && node.triCount > 3, "BVH_DOBB::ConvertFrom( .. ), a leaf holds more than 3 triangles." );
		if (!node.isLeaf()) for (uint32_t childIdx = 0; childIdx < node.childCount; childIdx++)
			BVH_FATAL_ERROR_IF( node.child[childIdx] <= nodeIdx, "BVH_DOBB::ConvertFrom( .. ), a child precedes its parent in the node list." );
	}
	CopyBasePropertiesFrom( bvh8 );
	const DOBB_LUT& lut = GetLUT();
	// proxy k-DOPs and rotations, per MBVH node
	DOBBSidebandData* sideband = (DOBBSidebandData*)AlignedAlloc( bvh8.usedNodes * sizeof( DOBBSidebandData ) );
	// every interior MBVH node becomes one DOBB node
	Index nodesNeeded = 0;
	// pass 1: bottom-up; a child always has a higher index than its parent.
	for (int64_t nodeIdx = (int64_t)bvh8.usedNodes - 1; nodeIdx >= 0; nodeIdx--)
	{
		for (uint32_t axisIdx = 0; axisIdx < DOBB_AXIS_COUNT; axisIdx++) {
			sideband[nodeIdx].kDopPosExtents[axisIdx] = -BVH_FAR;
			sideband[nodeIdx].kDopNegExtents[axisIdx] = BVH_FAR;
		}
		const typename MBVH8::MBVHNode& currNode = bvh8.mbvhNode[nodeIdx];
		if (currNode.isLeaf())
		{
			// leaf: gather vertices and determine the leaf frame B = (a0, a1, a2)
			bvhvec3 leafVerts[6];
			Index i0, i1, i2; // for GET_PRIM_INDICES_I0_I1_I2
			bvhvec3 a0, a1, a2;
			if (currNode.triCount == 1)
			{
				const Index prim = bvh8.bvh.primIdx[currNode.firstTri];
				GET_PRIM_INDICES_I0_I1_I2( bvh8.bvh, prim );
				leafVerts[0] = bvh8.bvh.verts[i0], leafVerts[1] = bvh8.bvh.verts[i1], leafVerts[2] = bvh8.bvh.verts[i2];
				CalcBasisVectorsFromTri( leafVerts, a0, a1, a2 );
			}
			else // leaf has 2 triangles (or 3, from an external MBVH: the frame is that of the first two)
			{
				const Index prim0 = bvh8.bvh.primIdx[currNode.firstTri];
				GET_PRIM_INDICES_I0_I1_I2( bvh8.bvh, prim0 );
				leafVerts[0] = bvh8.bvh.verts[i0], leafVerts[1] = bvh8.bvh.verts[i1], leafVerts[2] = bvh8.bvh.verts[i2];
				const Index prim1 = bvh8.bvh.primIdx[currNode.firstTri + 1];
				GET_PRIM_INDICES_I0_I1_I2( bvh8.bvh, prim1 );
				leafVerts[3] = bvh8.bvh.verts[i0], leafVerts[4] = bvh8.bvh.verts[i1], leafVerts[5] = bvh8.bvh.verts[i2];
				// find shared vertices; 6 = none
				uint32_t sharedVert1[2] = { 6, 6 }, sharedVert2[2] = { 6, 6 };
				for (uint32_t tri1VertIdx = 0; tri1VertIdx < 3; tri1VertIdx++)
					for (uint32_t tri2VertIdx = 3; tri2VertIdx < 6; tri2VertIdx++)
					{
						if (leafVerts[tri1VertIdx].x != leafVerts[tri2VertIdx].x ||
							leafVerts[tri1VertIdx].y != leafVerts[tri2VertIdx].y ||
							leafVerts[tri1VertIdx].z != leafVerts[tri2VertIdx].z) continue;
						if (sharedVert1[0] == 6) sharedVert1[0] = tri1VertIdx, sharedVert1[1] = tri2VertIdx;
						else if (tri1VertIdx != sharedVert1[0] && tri2VertIdx != sharedVert1[1]) sharedVert2[0] = tri1VertIdx, sharedVert2[1] = tri2VertIdx;
					}
				if (sharedVert2[0] == 6)
				{
					// no shared edge: frame of the first triangle
					CalcBasisVectorsFromTri( leafVerts, a0, a1, a2 );
				}
				else
				{
					// shared edge: order the 4 vertices so the shared edge is in slots 1 and 2
					bvhvec3 tmpLeafVerts[6];
					for (uint32_t i = 0; i < 6; i++) tmpLeafVerts[i] = leafVerts[i];
					for (uint32_t i = 0; i < 3; i++)
					{
						if (i != sharedVert1[0] && i != sharedVert2[0]) leafVerts[0] = tmpLeafVerts[i];
						if (i == sharedVert1[0]) leafVerts[1] = tmpLeafVerts[i];
						if (i == sharedVert2[0]) leafVerts[2] = tmpLeafVerts[i];
					}
					for (uint32_t i = 3; i < 6; i++)
						if (i != sharedVert1[1] && i != sharedVert2[1]) leafVerts[3] = tmpLeafVerts[i];
					// a0 and a1 from the unshared vertices to a vertex on the shared edge;
					// their lengths don't matter.
					a0 = leafVerts[0] - leafVerts[1];
					a1 = leafVerts[3] - leafVerts[1];
					a0 = tinybvh_normalize( a0 );
					a2 = tinybvh_normalize( tinybvh_cross( a0, a1 ) );
					a1 = tinybvh_normalize( tinybvh_cross( a2, a0 ) ); // normalized for safety
				}
			}
			// best rotation candidate for the leaf frame
			sideband[nodeIdx].rotation = lut.GetRotationForBasis( { a0, a1, a2 } );
			// Calculate proxy k-DOP for leaf node
			CalcLeafKDop( currNode, sideband[nodeIdx] );
			continue;
		}
		// internal node
		nodesNeeded++;
		// Calculate proxy k-DOP for internal node
		CalcInternalKDop( currNode, sideband, sideband[nodeIdx] );
		// candidate rotation: that of the child with the largest AABB surface area
		float AABBSAMax = 0.0f;
		uint8_t candidateRotationIdx = 0;
		sideband[nodeIdx].AABBSASum = 0.0f;
		for (uint32_t childIdx = 0; childIdx < currNode.childCount; childIdx++)
		{
			const Index currChildIdx = currNode.child[childIdx];
			// child AABB from the coordinate axes of its k-DOP
			const float a = fabsf( sideband[currChildIdx].kDopPosExtents[0] - sideband[currChildIdx].kDopNegExtents[0] );
			const float b = fabsf( sideband[currChildIdx].kDopPosExtents[1] - sideband[currChildIdx].kDopNegExtents[1] );
			const float c = fabsf( sideband[currChildIdx].kDopPosExtents[2] - sideband[currChildIdx].kDopNegExtents[2] );
			const float childAABBSA = 2.0f * (a * b + b * c + c * a);
			sideband[nodeIdx].AABBSASum += childAABBSA;
			if (childAABBSA > AABBSAMax) AABBSAMax = childAABBSA, candidateRotationIdx = sideband[currChildIdx].rotation;
		}
		sideband[nodeIdx].rotation = candidateRotationIdx;
	}
	// the encoding addresses BVHNode::CHILD_INDEX_BITS worth of nodes
	BVH_FATAL_ERROR_IF( nodesNeeded > BVHNode::CHILD_INDEX_MASK, "BVH_DOBB::ConvertFrom( .. ), too many nodes for the child index field." );
	// allocate nodes
	if (allocatedNodes < nodesNeeded)
	{
		AlignedFree( dobbNode );
		dobbNode = (BVHNode*)AlignedAlloc( nodesNeeded * sizeof( BVHNode ) );
		allocatedNodes = nodesNeeded;
	}
	// allocate temporary triangle index array
	Index* triPrim = (Index*)AlignedAlloc( idxCount * sizeof( Index ) );
	// pass 2: top-down. Interior children get consecutive output indices when their
	// parent is emitted; a node is written at its reserved index when popped.
	Index stackBvhNodes[DOBB_STACK_SIZE], stackDobbNodes[DOBB_STACK_SIZE];
	stackBvhNodes[0] = 0, stackDobbNodes[0] = 0;
	Index stackIdx = 1, dobbNodeIdx = 1, dobbTriIdx = 0;
	while (stackIdx > 0)
	{
		// pop the next (MBVH node, reserved DOBB node) pair
		stackIdx--;
		const Index currBvhIdx = stackBvhNodes[stackIdx], currDobbIdx = stackDobbNodes[stackIdx];
		const typename MBVH8::MBVHNode& currBvhNode = bvh8.mbvhNode[currBvhIdx];
		BVHNode& currDobbNode = dobbNode[currDobbIdx];
		memset( &currDobbNode, 0, sizeof( BVHNode ) );
		// signed axes of the candidate frame
		const uint8_t candidateRotationIdx = sideband[currBvhIdx].rotation;
		const DOBB_LUT::Mat3f candidateRotation = lut.GetRawEntry( candidateRotationIdx );
		const bvhvec3 rotatedAxes[6] = {
			candidateRotation.Column( 0 ), -candidateRotation.Column( 0 ),
			candidateRotation.Column( 1 ), -candidateRotation.Column( 1 ),
			candidateRotation.Column( 2 ), -candidateRotation.Column( 2 )
		};
		bool hasLeafSlot = false;
		// child boxes in the candidate frame, and their summed surface area
		float DOBBSASum = 0.0f;
		bvhvec3 childMinPoint[8], childMaxPoint[8];
		for (uint32_t childIdx = 0; childIdx < currBvhNode.childCount; childIdx++)
		{
			const Index currChildIdx = currBvhNode.child[childIdx];
			// reproject the child's extents onto the candidate orientation frame
			ReprojectExtents( sideband[currChildIdx], candidateRotationIdx, rotatedAxes, childMinPoint[childIdx], childMaxPoint[childIdx] );
			// Calculate DOBBSA and hasLeafSlot
			const float a = childMaxPoint[childIdx].x - childMinPoint[childIdx].x;
			const float b = childMaxPoint[childIdx].y - childMinPoint[childIdx].y;
			const float c = childMaxPoint[childIdx].z - childMinPoint[childIdx].z;
			DOBBSASum += 2 * (a * b + a * c + b * c);
			if (bvh8.mbvhNode[currChildIdx].isLeaf()) hasLeafSlot = true;
		}
		// rotation decision; without rotation, the child boxes are their exact AABBs
		uint8_t chosenRotation;
		const bool shouldBeAABB = forceInternalAABB && !hasLeafSlot;
		if (!shouldBeAABB && DOBBSASum < DOBB_ALPHA * sideband[currBvhIdx].AABBSASum) chosenRotation = candidateRotationIdx; else
		{
			chosenRotation = DOBB_AABB_ROTATION;
			for (uint32_t childIdx = 0; childIdx < currBvhNode.childCount; childIdx++)
			{
				const float* childNegExtents = sideband[currBvhNode.child[childIdx]].kDopNegExtents;
				const float* childPosExtents = sideband[currBvhNode.child[childIdx]].kDopPosExtents;
				childMinPoint[childIdx] = bvhvec3( childNegExtents[0], childNegExtents[1], childNegExtents[2] );
				childMaxPoint[childIdx] = bvhvec3( childPosExtents[0], childPosExtents[1], childPosExtents[2] );
			}
		}
		// quantization grid and quantized child bounds
		QuantizeNode( currDobbNode, childMinPoint, childMaxPoint, currBvhNode.childCount );
		// fill the slots: interior children or leaf triangles
		Index currDobbNodeChildBaseIdx = 0, currDobbNodeInternalChildCount = 0, currDobbNodeTriCount = 0;
		for (uint32_t childIdx = 0; childIdx < currBvhNode.childCount; childIdx++)
		{
			const Index currChildIdx = currBvhNode.child[childIdx];
			const typename MBVH8::MBVHNode& currChild = bvh8.mbvhNode[currChildIdx];
			if (!currChild.isLeaf())
			{
				// interior child: reserve the next output node; the first one is the child base.
				BVH_FATAL_ERROR_IF( stackIdx >= DOBB_STACK_SIZE, "BVH_DOBB::ConvertFrom( .. ), stack overflow; the tree is too deep." );
				if (currDobbNodeInternalChildCount++ == 0) currDobbNodeChildBaseIdx = dobbNodeIdx;
				stackBvhNodes[stackIdx] = currChildIdx;
				stackDobbNodes[stackIdx++] = dobbNodeIdx++;
				currDobbNode.iMask |= (uint8_t)(1 << childIdx);
				currDobbNode.meta[childIdx] = (uint8_t)(0b00100000 | (24 + childIdx));
				continue;
			}
			// leaf child: append its triangles to this node's run in triPrim
			if (currDobbNodeTriCount == 0) currDobbNode.triBaseIndex = (uint32_t)dobbTriIdx;
			const uint8_t unaryTriCount = (uint8_t)((1u << currChild.triCount) - 1); // 1, 2 or 3 triangles
			currDobbNode.meta[childIdx] = (uint8_t)((unaryTriCount << 5) | currDobbNodeTriCount);
			currDobbNodeTriCount += currChild.triCount;
			for (Index triIdx = 0; triIdx < currChild.triCount; triIdx++)
				triPrim[dobbTriIdx++] = bvh8.bvh.primIdx[currChild.firstTri + triIdx];
		}
		currDobbNode.SetChildBaseIndexRotation( (uint32_t)currDobbNodeChildBaseIdx, chosenRotation );
	}
	usedNodes = dobbNodeIdx;
	UpdateTriangleData( triPrim, (uint32_t)dobbTriIdx );
	// cleanup
	AlignedFree( triPrim );
	AlignedFree( sideband );
	sideband = 0;
}

TEMPLATED void BVH_DOBB<Float, Index>::CalcLeafKDop( const typename MBVH8::MBVHNode& leafNode, DOBBSidebandData& leafSidebandEntry ) const
{
	// proxy k-DOP, to propagate upwards: over every vertex of every triangle in the leaf
	for (Index triIdx = 0; triIdx < leafNode.triCount; triIdx++)
	{
		Index i0, i1, i2; // for GET_PRIM_INDICES_I0_I1_I2
		GET_PRIM_INDICES_I0_I1_I2( bvh8.bvh, bvh8.bvh.primIdx[leafNode.firstTri + triIdx] );
		const bvhvec3 triVerts[3] = { bvh8.bvh.verts[i0], bvh8.bvh.verts[i1], bvh8.bvh.verts[i2] };
		for (uint32_t vertIdx = 0; vertIdx < 3; vertIdx++)
			for (uint32_t axisIdx = 0; axisIdx < DOBB_AXIS_COUNT; axisIdx++)
			{
				const float projection = tinybvh_dot( proxyKDopAxes[axisIdx], triVerts[vertIdx] );
				leafSidebandEntry.kDopNegExtents[axisIdx] = tinybvh_min( projection, leafSidebandEntry.kDopNegExtents[axisIdx] );
				leafSidebandEntry.kDopPosExtents[axisIdx] = tinybvh_max( projection, leafSidebandEntry.kDopPosExtents[axisIdx] );
			}
	}
}

TEMPLATED void BVH_DOBB<Float, Index>::CalcInternalKDop( const typename MBVH8::MBVHNode& internalNode, const DOBBSidebandData* sideband, DOBBSidebandData& internalSidebandEntry ) const
{
	// k-DOP: union of the children's k-DOPs
	for (uint32_t childIdx = 0; childIdx < internalNode.childCount; childIdx++)
	{
		const DOBBSidebandData& currChildSidebandEntry = sideband[internalNode.child[childIdx]];
		for (uint32_t axisIdx = 0; axisIdx < DOBB_AXIS_COUNT; axisIdx++)
		{
			internalSidebandEntry.kDopNegExtents[axisIdx] = tinybvh_min( currChildSidebandEntry.kDopNegExtents[axisIdx], internalSidebandEntry.kDopNegExtents[axisIdx] );
			internalSidebandEntry.kDopPosExtents[axisIdx] = tinybvh_max( currChildSidebandEntry.kDopPosExtents[axisIdx], internalSidebandEntry.kDopPosExtents[axisIdx] );
		}
	}
}

TEMPLATED void BVH_DOBB<Float, Index>::CalcBasisVectorsFromTri(const bvhvec3* triVerts, bvhvec3& a0, bvhvec3& a1, bvhvec3& a2)
{
	// a0 and a1 are the two shorter edges, from the vertex they share.
	const bvhvec3 edges[3] = {
		triVerts[1] - triVerts[0], // (v0, v1) = e0
		triVerts[2] - triVerts[1], // (v1, v2) = e1
		triVerts[0] - triVerts[2]  // (v2, v0) = e2
	};
	const float lengthsSqd[3] = { tinybvh_dot(edges[0], edges[0]), tinybvh_dot(edges[1], edges[1]), tinybvh_dot(edges[2], edges[2]) };
	uint32_t longestIdx = lengthsSqd[0] > lengthsSqd[1] ? 0 : 1;
	if (lengthsSqd[2] > lengthsSqd[longestIdx]) longestIdx = 2;
	const uint32_t midPointIdx = (longestIdx + 2) % 3;
	if (lengthsSqd[midPointIdx] < lengthsSqd[(midPointIdx + 2) % 3])
		a0 = edges[midPointIdx], a1 = -edges[(midPointIdx + 2) % 3];
	else
		a0 = -edges[(midPointIdx + 2) % 3], a1 = edges[midPointIdx];
	// orthonormal basis B
	a0 = tinybvh_normalize(a0);
	a2 = tinybvh_normalize(tinybvh_cross(a0, a1));
	a1 = tinybvh_normalize(tinybvh_cross(a2, a0)); // normalized for safety
}

TEMPLATED void BVH_DOBB<Float, Index>::ReprojectExtents(const DOBBSidebandData& childSidebandEntry, const uint8_t candidateRotationIdx, const bvhvec3(&rotatedAxes)[6], bvhvec3& childMinPoint, bvhvec3& childMaxPoint) const
{
	float rotatedAxesExtents[6];
	const DOBB_LUT& lut = GetLUT();
	// reproject the child's k-DOP onto each signed axis of the candidate frame
	for (uint32_t rotatedAxesIdx = 0; rotatedAxesIdx < 6; rotatedAxesIdx++)
	{
		const DOBB_LUT::ReprojectionEntry& reprojection = lut.reprojectionLUT[candidateRotationIdx][rotatedAxesIdx];
		// normals of the selected planes
		const bvhvec3 v0 = proxyKDopAxes[reprojection.axisIdx[0]] * (float)reprojection.sign[0];
		const bvhvec3 v1 = proxyKDopAxes[reprojection.axisIdx[1]] * (float)reprojection.sign[1];
		const bvhvec3 v2 = proxyKDopAxes[reprojection.axisIdx[2]] * (float)reprojection.sign[2];
		// distances of the selected planes
		const float* childNegExtents = childSidebandEntry.kDopNegExtents;
		const float* childPosExtents = childSidebandEntry.kDopPosExtents;
		const float h0 = reprojection.sign[0] == 1 ? childPosExtents[reprojection.axisIdx[0]] : -childNegExtents[reprojection.axisIdx[0]];
		const float h1 = reprojection.sign[1] == 1 ? childPosExtents[reprojection.axisIdx[1]] : -childNegExtents[reprojection.axisIdx[1]];
		const float h2 = reprojection.sign[2] == 1 ? childPosExtents[reprojection.axisIdx[2]] : -childNegExtents[reprojection.axisIdx[2]];
		// apex point: intersection of the three planes
		const bvhvec3 c0 = tinybvh_cross(v1, v2);
		const bvhvec3 apexPoint = (c0 * h0 + tinybvh_cross(v2, v0) * h1 + tinybvh_cross(v0, v1) * h2) / tinybvh_dot(v0, c0);
		// axis extent: projection of the apex point onto the axis
		rotatedAxesExtents[rotatedAxesIdx] = tinybvh_dot(rotatedAxes[rotatedAxesIdx], apexPoint);
	}
	// rotatedAxesExtents: even = extent along +axis (max), odd = extent along -axis (-min)
	childMinPoint = bvhvec3(-rotatedAxesExtents[1], -rotatedAxesExtents[3], -rotatedAxesExtents[5]);
	childMaxPoint = bvhvec3(rotatedAxesExtents[0], rotatedAxesExtents[2], rotatedAxesExtents[4]);
}

TEMPLATED void BVH_DOBB<Float, Index>::QuantizeNode(BVHNode& node, const bvhvec3* childMinPoint, const bvhvec3* childMaxPoint, const uint32_t childCount) const
{
	// quantization frame: union of the child boxes
	bvhvec3 minPoint(BVH_FAR), maxPoint(-BVH_FAR);
	for (uint32_t childIdx = 0; childIdx < childCount; childIdx++)
	{
		minPoint = tinybvh_min(minPoint, childMinPoint[childIdx]);
		maxPoint = tinybvh_max(maxPoint, childMaxPoint[childIdx]);
	}
	node.nodeMinPoint = minPoint;
	float inverseScale[3]; // 2^-exponent, exact
	for (uint32_t axisIdx = 0; axisIdx < 3; axisIdx++)
	{
		const float extent = maxPoint[axisIdx] - minPoint[axisIdx];
		// guard against flat boxes
		int32_t exponent = extent > 0.0f ? (int32_t)ceilf(log2f(extent / 255.0f)) : -126;
		// clamp into int8_t range
		exponent = tinybvh_clamp(exponent, -126, 127);
		// guard against ceil( log2f( .. ) ) rounding to an exponent that is too small
		if (exponent < 127 && ldexpf(255.0f, exponent) < extent) exponent++;
		node.exponent[axisIdx] = (int8_t)exponent;
		inverseScale[axisIdx] = ldexpf(1.0f, -exponent);
	}
	// Calculate the quantizted bounds
	for (uint32_t childIdx = 0; childIdx < childCount; childIdx++)
	{
		// quantize, rounding outwards
		node.qLo[0][childIdx] = (uint8_t)tinybvh_clamp(floorf((childMinPoint[childIdx][0] - minPoint[0]) * inverseScale[0]), 0.0f, 255.0f);
		node.qLo[1][childIdx] = (uint8_t)tinybvh_clamp(floorf((childMinPoint[childIdx][1] - minPoint[1]) * inverseScale[1]), 0.0f, 255.0f);
		node.qLo[2][childIdx] = (uint8_t)tinybvh_clamp(floorf((childMinPoint[childIdx][2] - minPoint[2]) * inverseScale[2]), 0.0f, 255.0f);
		node.qHi[0][childIdx] = (uint8_t)tinybvh_clamp(ceilf((childMaxPoint[childIdx][0] - minPoint[0]) * inverseScale[0]), 0.0f, 255.0f);
		node.qHi[1][childIdx] = (uint8_t)tinybvh_clamp(ceilf((childMaxPoint[childIdx][1] - minPoint[1]) * inverseScale[1]), 0.0f, 255.0f);
		node.qHi[2][childIdx] = (uint8_t)tinybvh_clamp(ceilf((childMaxPoint[childIdx][2] - minPoint[2]) * inverseScale[2]), 0.0f, 255.0f);
	}
}

TEMPLATED void BVH_DOBB<Float, Index>::UpdateTriangleData( const Index* totalTriIndices, const uint32_t totalTriCount )
{
	const uint32_t requiredTriBlocks = totalTriCount * 3;
	if (dobbTris == 0 || requiredTriBlocks > allocatedTriBlocks)
	{
		BVH_FATAL_ERROR_IF( totalTriIndices == 0, "BVH_DOBB::UpdateTriangleData( .. ), no triangle data to update." );
		AlignedFree( dobbTris );
		dobbTris = (bvhvec4*)AlignedAlloc( requiredTriBlocks * sizeof( bvhvec4 ) );
		allocatedTriBlocks = requiredTriBlocks;
	}
	const int8_t* const vertexBase = bvh8.bvh.verts.data;
	const size_t vertexStride = bvh8.bvh.verts.stride;
	for (uint32_t leafTriIdx = 0; leafTriIdx < totalTriCount; leafTriIdx++)
	{
		bvhvec4* const triBlocks = dobbTris + (size_t)leafTriIdx * 3;
		// for refit the totalTriIndices will be null, we need to handle this case
		const Index primIdx = totalTriIndices ? totalTriIndices[leafTriIdx] : (Index)tinybvh_as_uint( triBlocks[2].w );
		Index i0, i1, i2;	// for GET_PRIM_INDICES_I0_I1_I2
		GET_PRIM_INDICES_I0_I1_I2( bvh8.bvh, primIdx );
		bvhvec4 vert0, vert1, vert2;
		memcpy( &vert0, vertexBase + (size_t)i0 * vertexStride, 16 );
		memcpy( &vert1, vertexBase + (size_t)i1 * vertexStride, 16 );
		memcpy( &vert2, vertexBase + (size_t)i2 * vertexStride, 16 );
		triBlocks[0] = vert2 - vert0; triBlocks[1] = vert1 - vert0; 
		vert0.w = tinybvh_as_float((uint32_t)primIdx);
		triBlocks[2] = vert0;
	}
	usedTriBlocks = requiredTriBlocks;
}

TEMPLATED int32_t BVH_DOBB<Float, Index>::Intersect( Ray& ray ) const
{
	VALIDATE_RAY( ray );
	int32_t traversalSteps = 0;
	StackEntry nodeStack[DOBB_STACK_SIZE];
	uint32_t stackIdx = 0;
	nodeStack[stackIdx++] = { 0, -BVH_FAR };
	while (stackIdx > 0)
	{
		// skip entries behind the current hit
		const StackEntry entry = nodeStack[--stackIdx];
		if (entry.entryDistance >= ray.hit.t) continue;
		traversalSteps += (int32_t)c_trav;
		const BVHNode& currNode = dobbNode[entry.nodeIdx];
		// transform the ray to the node's frame
		Ray localRay;
		localRay.hit.t = ray.hit.t;
		const uint32_t rotationIdx = currNode.Rotation();
		if (rotationIdx != DOBB_AABB_ROTATION)
		{
			const DOBB_LUT::Mat3f rotation = GetLUT().GetRawEntry( rotationIdx );
			const Vec3 rotationX = rotation.Column( 0 );
			const Vec3 rotationY = rotation.Column( 1 );
			const Vec3 rotationZ = rotation.Column( 2 );
			localRay.O = Vec3( tinybvh_dot( rotationX, ray.O ), tinybvh_dot( rotationY, ray.O ), tinybvh_dot( rotationZ, ray.O ) );
			localRay.D = Vec3( tinybvh_dot( rotationX, ray.D ), tinybvh_dot( rotationY, ray.D ), tinybvh_dot( rotationZ, ray.D ) );
		}
		else localRay.O = ray.O, localRay.D = ray.D;
		localRay.rD = tinybvh_rcp( localRay.D );
		const float stepSize[3] = { ldexpf( 1.0f, currNode.exponent[0] ), ldexpf( 1.0f, currNode.exponent[1] ), ldexpf( 1.0f, currNode.exponent[2] ) };
		// intersect the child boxes; hit slots are insertion-sorted by entry distance
		float slotDistance[8];
		uint32_t sortedSlots[8], sortedCount = 0;
		uint32_t remainingSlots = currNode.OccupiedMask();
		while (remainingSlots)
		{
			const uint32_t slot = tinybvh_ctz( remainingSlots );
			remainingSlots &= remainingSlots - 1;
			const bvhvec3 slotMinPoint = currNode.nodeMinPoint + bvhvec3( currNode.qLo[0][slot] * stepSize[0], currNode.qLo[1][slot] * stepSize[1], currNode.qLo[2][slot] * stepSize[2] );
			const bvhvec3 slotMaxPoint = currNode.nodeMinPoint + bvhvec3( currNode.qHi[0][slot] * stepSize[0], currNode.qHi[1][slot] * stepSize[1], currNode.qHi[2][slot] * stepSize[2] );
			const float entryDistance = tinybvh_intersect_aabb( localRay, slotMinPoint, slotMaxPoint );
			if (!(entryDistance < BVH_FAR)) continue;
			slotDistance[slot] = entryDistance;
			uint32_t insertPos = sortedCount++;
			while (insertPos > 0 && slotDistance[sortedSlots[insertPos - 1]] > entryDistance)
				sortedSlots[insertPos] = sortedSlots[insertPos - 1], insertPos--;
			sortedSlots[insertPos] = slot;
		}
		// leaf hits, nearest first
		for (uint32_t sortedIdx = 0; sortedIdx < sortedCount; sortedIdx++)
		{
			const uint32_t slot = sortedSlots[sortedIdx];
			if (currNode.iMask & (1u << slot)) continue;
			if (slotDistance[slot] >= ray.hit.t) break; // sorted: all remaining are farther.
			const uint32_t firstTri = currNode.triBaseIndex + (currNode.meta[slot] & 31);
			const uint32_t slotTriCount = tinybvh_popc( currNode.meta[slot] >> 5 );
			for (uint32_t triIdx = 0; triIdx < slotTriCount; triIdx++)
				IntersectDOBBTri( ray, firstTri + triIdx );
		}
		// interior hits, farthest first, so the nearest ends on top of the stack
		for (uint32_t sortedIdx = sortedCount; sortedIdx-- > 0; )
		{
			const uint32_t slot = sortedSlots[sortedIdx];
			if (!(currNode.iMask & (1u << slot))) continue;
			if (slotDistance[slot] >= ray.hit.t) continue; // behind a leaf hit from this node.
			nodeStack[stackIdx++] = { currNode.ChildBaseIndex() + tinybvh_popc( currNode.iMask & ((1u << slot) - 1) ), slotDistance[slot] };
		}
	}
	return traversalSteps;
}

TEMPLATED void BVH_DOBB<Float, Index>::IntersectDOBBTri( Ray& ray, const uint32_t dobbTriIdx ) const
{
	const bvhvec4* const triBlocks = dobbTris + (size_t)dobbTriIdx * 3;
	// e2, e1, v0 are the names MOLLER_TRUMBORE_TEST uses.
	const bvhvec3 e2 = bvhvec3( triBlocks[0] ), e1 = bvhvec3( triBlocks[1] ), v0 = bvhvec3( triBlocks[2] );
	MOLLER_TRUMBORE_TEST( ray.hit.t, return );
	const Index primIdx = (Index)tinybvh_as_uint( triBlocks[2].w );
	if (opmap && !tinybvh_opmap_opaque( opmap, opmapN, primIdx, tinybvh_opmap_index( u, v, opmapN ) )) return;
	ray.hit.t = t, ray.hit.u = u, ray.hit.v = v;
	ray.SetHitPrim( primIdx );
}

TEMPLATED bool BVH_DOBB<Float, Index>::IsOccluded( const Ray& ray ) const
{
	VALIDATE_RAY( ray );
	uint32_t nodeStack[DOBB_STACK_SIZE], stackIdx = 0;
	nodeStack[stackIdx++] = 0;
	while (stackIdx > 0)
	{
		const BVHNode& currNode = dobbNode[nodeStack[--stackIdx]];
		// transform the ray to the node's frame
		Ray localRay;
		localRay.hit.t = ray.hit.t;
		const uint32_t rotationIdx = currNode.Rotation();
		if (rotationIdx != DOBB_AABB_ROTATION)
		{
			const DOBB_LUT::Mat3f rotation = GetLUT().GetRawEntry( rotationIdx );
			const Vec3 rotationX = rotation.Column( 0 );
			const Vec3 rotationY = rotation.Column( 1 );
			const Vec3 rotationZ = rotation.Column( 2 );
			localRay.O = Vec3( tinybvh_dot( rotationX, ray.O ), tinybvh_dot( rotationY, ray.O ), tinybvh_dot( rotationZ, ray.O ) );
			localRay.D = Vec3( tinybvh_dot( rotationX, ray.D ), tinybvh_dot( rotationY, ray.D ), tinybvh_dot( rotationZ, ray.D ) );
		}
		else localRay.O = ray.O, localRay.D = ray.D;
		localRay.rD = tinybvh_rcp( localRay.D );
		const float stepSize[3] = { ldexpf( 1.0f, currNode.exponent[0] ), ldexpf( 1.0f, currNode.exponent[1] ), ldexpf( 1.0f, currNode.exponent[2] ) };
		// intersect the child boxes; the children can be visited in any order
		uint32_t hitMask = 0;
		uint32_t remainingSlots = currNode.OccupiedMask();
		while (remainingSlots)
		{
			const uint32_t slot = tinybvh_ctz( remainingSlots );
			remainingSlots &= remainingSlots - 1;
			const bvhvec3 slotMinPoint = currNode.nodeMinPoint + bvhvec3( currNode.qLo[0][slot] * stepSize[0], currNode.qLo[1][slot] * stepSize[1], currNode.qLo[2][slot] * stepSize[2] );
			const bvhvec3 slotMaxPoint = currNode.nodeMinPoint + bvhvec3( currNode.qHi[0][slot] * stepSize[0], currNode.qHi[1][slot] * stepSize[1], currNode.qHi[2][slot] * stepSize[2] );
			if (tinybvh_intersect_aabb( localRay, slotMinPoint, slotMaxPoint ) < BVH_FAR) hitMask |= 1 << slot;
		}
		uint32_t leafHitMask = hitMask & ~(uint32_t)currNode.iMask;
		uint32_t internalHitMask = hitMask & currNode.iMask;
		// leaf hits
		while (leafHitMask)
		{
			const uint32_t slot = tinybvh_ctz( leafHitMask );
			leafHitMask &= leafHitMask - 1;
			const uint32_t firstTri = currNode.triBaseIndex + (currNode.meta[slot] & 31);
			const uint32_t slotTriCount = tinybvh_popc( currNode.meta[slot] >> 5 );
			for (uint32_t triIdx = 0; triIdx < slotTriCount; triIdx++)
				if (IsOccludedDOBBTri( ray, firstTri + triIdx )) return true;
		}
		// interior hits
		while (internalHitMask)
		{
			const uint32_t slot = tinybvh_ctz( internalHitMask );
			internalHitMask &= internalHitMask - 1;
			nodeStack[stackIdx++] = currNode.ChildBaseIndex() + tinybvh_popc( currNode.iMask & ((1u << slot) - 1) );
		}
	}
	return false;
}

TEMPLATED bool BVH_DOBB<Float, Index>::IsOccludedDOBBTri( const Ray& ray, const uint32_t dobbTriIdx ) const
{
	const bvhvec4* const triBlocks = dobbTris + (size_t)dobbTriIdx * 3;
	// e2, e1, v0 are the names MOLLER_TRUMBORE_TEST uses.
	const bvhvec3 e2 = bvhvec3( triBlocks[0] ), e1 = bvhvec3( triBlocks[1] ), v0 = bvhvec3( triBlocks[2] );
	MOLLER_TRUMBORE_TEST( ray.hit.t, return false );
	if (!opmap) return true;
	const Index primIdx = (Index)tinybvh_as_uint( triBlocks[2].w );
	return tinybvh_opmap_opaque( opmap, opmapN, primIdx, tinybvh_opmap_index( u, v, opmapN ) );
}

// Generic definitions of the members that the platform headers specialize.
// ----------------------------------------------------------------------------

TEMPLATED void BVH<Float, Index>::BuildSIMD( const Vertex* v, const Index p ) { BuildSIMD( Slice( v, p * 3, sizeof( Vertex ) ), 0, 0 ); }
TEMPLATED void BVH<Float, Index>::BuildSIMD( const Vertex* v, const Index* i, const Index p ) { BuildSIMD( Slice( v, p * 3, sizeof( Vertex ) ), i, p ); }
TEMPLATED void BVH<Float, Index>::BuildSIMD( const Slice& v ) { BuildSIMD( v, 0, 0 ); }
TEMPLATED void BVH<Float, Index>::BuildSIMD( const Slice& v, const Index* i, const Index p )
{
	// The SIMD steps are specialized in the platform headers for the instantiations that have a SIMD
	// builder; the generic versions trap. Bonsai HQ prepares and finalizes itself.
	if (settings.useSpatialSplits && !settings.binnedBVH) { BuildBonsaiHQ( v, i, p ); return; }
	PrepareSIMDBuild( v, i, p );
	if (!settings.binnedBVH) BuildBonsai(); else BuildSIMDSubtree( 0u, 0u );
	BuildSIMDFinalize();
	orderedNodes = settings.binnedBVH; // the Bonsai top tree refers back to cell roots with lower indices
}

// Bonsai builder: "Bonsai: Rapid Bounding Volume Hierarchy Generation using Mini Trees",
// Ganestam et al., JCGT 4(3), 2015.
TEMPLATED Index BVH<Float, Index>::BonsaiPrune( const Index root, const Float threshold, BVHNode* promoted, Index* vacated ) const
{
	Index stack[TINYBVH_STACK_SIZE], stackPtr = 0, node = root, count = 0, freed = 0;
	while (1)
	{
		const BVHNode& n = bvhNode[node];
		if (n.isLeaf() || n.SurfaceArea() < threshold || stackPtr == BVH_NUM_ELEMS( stack ))
		{
			if (promoted) promoted[count] = n;
			count++;
			if (stackPtr == 0) break;
			node = stack[--stackPtr];
			continue;
		}
		if (vacated) vacated[freed] = n.leftFirst;
		freed++, stack[stackPtr++] = n.leftFirst + 1, node = n.leftFirst;
	}
	return count;
}

// One mini tree: the root bounds from the cell's fragments, then a subtree build.
TEMPLATED void BVH<Float, Index>::BuildBonsaiCell( const Index nodeIdx, const bool allowTasks )
{
	BVHNode& node = bvhNode[nodeIdx];
	const Index first = node.leftFirst, last = first + node.triCount;
	Vec3 bmin( bvh_far<Float> ), bmax( -bvh_far<Float> );
	for (Index i = first; i < last; i++)
		bmin = tinybvh_min( bmin, fragment[primIdx[i]].bmin ), bmax = tinybvh_max( bmax, fragment[primIdx[i]].bmax );
	node.aabbMin = bmin, node.aabbMax = bmax;
	BuildSIMDSubtree( nodeIdx, 0, allowTasks, false );
}
// Pool entry point for a cell that is built as a threaded subtree; see BuildBonsai.
TEMPLATED void BVHBuildBonsaiCell( void* payload )
{
	const BVHBuildSubtreeArgs<Float, Index>* a = (const BVHBuildSubtreeArgs<Float, Index>*)payload;
	a->bvh->BuildBonsaiCell( a->node, true );
}

TEMPLATED void BVH<Float, Index>::BuildBonsai()
{
	// Fragments, root bounds and the threading decision come from PrepareSIMDBuild.
	const BVHNode& root = bvhNode[0];
	const Index prims = triCount;
	// 1. Grid: roughly prims / bonsaiGridPrims cells, as cubical as the scene extent allows.
	const Vec3 ext = root.aabbMax - root.aabbMin;
	const Float maxExt = tinybvh_max( tinybvh_max( ext.x, ext.y ), ext.z );
	const uint64_t target = (uint64_t)prims / tinybvh_max( 1u, settings.bonsaiGridPrims );
	uint32_t dim[3] = { 1, 1, 1 };
	if (maxExt > 0) for (uint32_t res = 2; res <= 1024 && (uint64_t)dim[0] * dim[1] * dim[2] < target; res++)
		for (int a = 0; a < 3; a++) dim[a] = tinybvh_max( 1u, (uint32_t)(ext[a] / maxExt * (Float)res + Float( 0.5 )) );
	const Index G = (Index)dim[0] * dim[1] * dim[2];
	if (G == 1) { BuildSIMDSubtree( 0, 0 ); return; } // small input: a regular build.
	Vec3 scale; // maps a doubled centroid to grid coordinates
	for (int a = 0; a < 3; a++) scale[a] = ext[a] > 0 ? (Float)dim[a] / (2 * ext[a]) : 0;
	const Vec3 gridMin2 = root.aabbMin * 2.0f;
	auto cellOf = [&]( const Fragment& f ) -> Index
	{
		const Vec3 c = (f.bmin + f.bmax - gridMin2) * scale;
		const uint32_t x = tinybvh_min( (uint32_t)tinybvh_max( (int32_t)c.x, 0 ), dim[0] - 1 );
		const uint32_t y = tinybvh_min( (uint32_t)tinybvh_max( (int32_t)c.y, 0 ), dim[1] - 1 );
		const uint32_t z = tinybvh_min( (uint32_t)tinybvh_max( (int32_t)c.z, 0 ), dim[2] - 1 );
		return x + dim[0] * (y + (Index)dim[1] * z);
	};
	// 2. Counting sort of the fragment indices by cell, in slices: per-slice histograms, then a
	// scan that turns them into per-slice scatter offsets. The result is deterministic. Cell
	// indices are kept for the scatter in the node array, which is unused until step 3.
	const uint32_t slices = TaskCount( threadedBuild, prims, MT_PREP_TASK_PRIMS, MT_PREP_MAX_TASKS );
	Index* hist = (Index*)AlignedAlloc( (size_t)slices * G * sizeof( Index ) );
	Index* cellIdx = (Index*)(bvhNode + 2); // G > 1 implies prims > 1: fits in 2 * prims - 2 nodes
	ParallelFor( threadedBuild, slices, [&]( uint32_t s )
	{
		Index* h = hist + (size_t)s * G;
		memset( h, 0, G * sizeof( Index ) );
		for (Index i = SliceStart( prims, s, slices ), last = SliceStart( prims, s + 1, slices ); i < last; i++) h[cellIdx[i] = cellOf( fragment[i] )]++;
	} );
	const Index maxCells = tinybvh_min( G, prims );
	Index* cellFirst = (Index*)AlignedAlloc( 2 * (size_t)maxCells * sizeof( Index ) );
	Index* cellCount = cellFirst + maxCells, C = 0;
	for (Index g = 0, offset = 0; g < G; g++)
	{
		const Index start = offset;
		for (uint32_t s = 0; s < slices; s++) { Index& h = hist[(size_t)s * G + g]; const Index n = h; h = offset, offset += n; }
		if (offset > start) cellFirst[C] = start, cellCount[C++] = offset - start;
	}
	ParallelFor( threadedBuild, slices, [&]( uint32_t s )
	{
		Index* h = hist + (size_t)s * G;
		for (Index i = SliceStart( prims, s, slices ), last = SliceStart( prims, s + 1, slices ); i < last; i++) primIdx[h[cellIdx[i]]++] = i;
	} );
	AlignedFree( hist );
	if (C > 1) for (Index c = 0; c < C; c++) bvhNode[2 + c].leftFirst = cellFirst[c], bvhNode[2 + c].triCount = cellCount[c];
	AlignedFree( cellFirst );
	// everything landed in one cell: a regular build over the (now permuted) index array.
	if (C == 1) BuildSIMDSubtree( 0, 0 ); else BuildBonsaiTrees( C );
}

// InteriorArea: the summed surface area of the interior nodes, for a tree without holes. A tree's
// SAH cost, apart from its leaves.
TEMPLATED Float BVH<Float, Index>::InteriorArea() const
{
	Float area = 0;
	for (Index n = 0; n < newNodePtr; n++) if (n != 1 && !bvhNode[n].isLeaf()) area += SA( bvhNode[n].aabbMin, bvhNode[n].aabbMax );
	return area;
}

// Bonsai stages shared by BuildBonsai and BuildBonsaiHQ: mini trees over C > 1 partitions,
// given as leftFirst / triCount in nodes [2, 2 + C), then pruning and the top tree.
TEMPLATED void BVH<Float, Index>::BuildBonsaiTrees( const Index C )
{
	const BVHNode& root = bvhNode[0];
	const Index prims = triCount;
	// 3. Mini trees; the roots go to nodes [2, 2 + C), their pairs from 2C onwards.
	newNodePtr = 2 * C;
#ifdef ENABLE_THREADED_BUILDS
	if (threadedBuild) atomicNewNodePtr->store( 2 * C );
#endif
	// Cells are claimed from a shared counter by a fixed number of pool tasks.
	auto forEachCell = [&]( const Index* cellOrder, const Index n, const auto& body )
	{
		if (n == 0) return;
		std::atomic<Index> next{ 0 };
		ParallelFor( threadedBuild, (uint32_t)tinybvh_min( n, (Index)MT_BONSAI_TASKS ), [&]( uint32_t )
		{
			for (Index k; (k = next.fetch_add( 1, std::memory_order_relaxed )) < n; ) body( cellOrder ? cellOrder[k] : k );
		} );
	};
	Index* order = (Index*)AlignedAlloc( 2 * (size_t)C * sizeof( Index ) ), * promotedFirst = order + C;
	if (threadedBuild)
	{
		// for a threaded build, cells are handed out roughly largest-first (by log2 of their size).
		Index bucket[65] = { 0 };
		auto log2 = []( Index n ) { return tinybvh_bfind( (uint32_t)n ); }; // cells are not empty
		for (Index c = 0; c < C; c++) bucket[63 - log2( bvhNode[2 + c].triCount )]++;
		for (Index b = 0, sum = 0; b < 64; b++) { const Index n = bucket[b]; bucket[b] = sum, sum += n; }
		for (Index c = 0; c < C; c++) order[bucket[63 - log2( bvhNode[2 + c].triCount )]++] = c;
	}
	const Index spawnPrims = tinybvh_max( (Index)(2 * MT_SPAWN_MIN_PRIMS), prims / (Index)MT_BONSAI_TASKS );
	Index cells = 0, spawned = 0;
	for (Index k = 0; k < C; k++)
	{
		const Index c = threadedBuild ? order[k] : k;
		if (!threadedBuild || bvhNode[2 + c].triCount <= spawnPrims) { order[cells++] = c; continue; }
		const BVHBuildSubtreeArgs<Float, Index> a = { this, 2 + c, 0 };
		tinybvh_spawn( context, &BVHBuildBonsaiCell<Float, Index>, &a, sizeof( a ) ), spawned++;
	}
	forEachCell( order, cells, [&]( Index c ) { BuildBonsaiCell( 2 + c, false ); } );
	if (spawned) tinybvh_barrier( context ); // pruning reads every mini tree.
	// 4. Pruning, against a fraction of the average mini tree root area. Two passes: count, then
	// write the promoted nodes and freed pairs at offsets from a scan over the counts.
	Float threshold = bvh_far<Float>;
	if (settings.bonsaiPruneFactor > 0)
	{
		Float areaSum = 0;
		for (Index c = 0; c < C; c++) areaSum += bvhNode[2 + c].SurfaceArea();
		threshold = settings.bonsaiPruneFactor * areaSum / (Float)C;
	}
	forEachCell( 0, C, [&]( Index c ) { promotedFirst[c] = BonsaiPrune( 2 + c, threshold, 0, 0 ); } );
	Index R = 0;
	for (Index c = 0; c < C; c++) { const Index n = promotedFirst[c]; promotedFirst[c] = R, R += n; }
	BVHNode* promoted = (BVHNode*)AlignedAlloc( R * sizeof( BVHNode ) );
	Index* vacated = (Index*)AlignedAlloc( (R - C + 1) * sizeof( Index ) );
	forEachCell( 0, C, [&]( Index c ) { BonsaiPrune( 2 + c, threshold, promoted + promotedFirst[c], vacated + promotedFirst[c] - c ); } );
	AlignedFree( order );
	// 5. Top tree over the R promoted nodes, built in a separate BVH by the same SIMD builder, with
	// threading as for the full build. c_trav = 0: never stop splitting on SAH grounds.
	auto prepareTop = [&]( BVH& t )
	{
		// each top tree leaf must hold one promoted node: keepSplitting splits every node of two or
		// more, halving its range where the bins separate nothing, as when centroids coincide.
		t.settings = settings, t.settings.usePresplitting = false, t.settings.keepSplitting = true;
		t.c_trav = 0, t.c_int = 1;
		t.triCount = t.idxCount = R, t.allocatedNodes = 2 * R;
		t.fragment = (Fragment*)t.AlignedAlloc( R * sizeof( Fragment ) );
		t.primIdx = (Index*)t.AlignedAlloc( R * sizeof( Index ) );
		t.bvhNode = (BVHNode*)t.AlignedAlloc( 2 * R * sizeof( BVHNode ) );
	for (Index r = 0; r < R; r++)
	{
			Fragment& f = t.fragment[r];
			f.bmin = promoted[r].aabbMin, f.bmax = promoted[r].aabbMax, f.primIdx = r, f.clipped = 0, t.primIdx[r] = r;
	}
		t.bvhNode[0] = root, t.bvhNode[0].leftFirst = 0, t.bvhNode[0].triCount = R;
		memset( &t.bvhNode[1], 0, sizeof( BVHNode ) );
		t.newNodePtr = 2, t.threadedBuild = threadedBuild;
	};
	BVH top( context );
	prepareTop( top );
	// the builder settings.bonsaiTopTree asks for, or the binned one, which every build of the library has.
	bool built = false;
	if (settings.bonsaiTopTree == BONSAI_TOP_FULLSWEEP) top.BuildFullSweep( 0, 0 ), built = true;
	if (settings.bonsaiTopTree == BONSAI_TOP_HPLOC) top.BuildHPLOC(), built = true;
	if (!built)
	{
	top.StartNodeCounter();
	if (threadedBuild) top.scratchPad = (Index*)top.AlignedAlloc( R * sizeof( Index ) );
	top.BuildSIMDSubtree( 0, 0 );
	top.BuildSIMDFinalize();
	if (top.scratchPad) top.AlignedFree( top.scratchPad ), top.scratchPad = 0;
	}
	if (settings.bonsaiTopTree == BONSAI_TOP_CHEAPEST)
	{
		// more top trees, as no one builder wins on every scene.
		{ BVH t( context ); prepareTop( t ); t.BuildFullSweep( 0, 0 ); if (t.InteriorArea() < top.InteriorArea()) top = tinybvh_move( t ); }
		{ BVH t( context ); prepareTop( t ); t.BuildHPLOC(); if (t.InteriorArea() < top.InteriorArea()) top = tinybvh_move( t ); }
	}
	// 6. Copy the top tree into place: its pair q goes to [2, 2C) for q < C - 1, or else to a
	// freed pair; its leaves become the promoted nodes. Everything read here is a copy, so
	// overwriting freed pairs and the old root slots is safe.
	auto pairSlot = [&]( Index t ) { const Index q = (t - 2) >> 1; return q < C - 1 ? 2 + 2 * q : vacated[q - (C - 1)]; };
	for (Index t = 0; t < top.newNodePtr; t++) if (t != 1)
	{
		const BVHNode& src = top.bvhNode[t];
		BVHNode& dst = bvhNode[t == 0 ? 0 : (pairSlot( t ) + (t & 1))];
		BVH_FATAL_ERROR_IF( src.triCount > 1, "BVH::BuildBonsai(), a top tree leaf holds several mini trees; the top tree is too deep." );
		if (src.isLeaf()) dst = promoted[top.primIdx[src.leftFirst]];
		else dst = src, dst.leftFirst = pairSlot( src.leftFirst );
	}
	AlignedFree( promoted );
	AlignedFree( vacated );
	// the node counter now holds the size of the complete, contiguous node list; see BuildSIMDFinalize.
}

// Bonsai HQ: "SAH guided spatial split partitioning for fast BVH construction", Ganestam and
// Doggett, EG 2016.
TEMPLATED struct BVHBonsaiHQArgs
{
	BVH<Float, Index>* bvh;
	typename BVH<Float, Index>::BonsaiHQState* st;
	typename BVH<Float, Index>::BonsaiHQTask* t; // the task does not fit in a spawn payload; owned by the spawned task.
};
TEMPLATED void BVHBonsaiHQPartition( void* payload )
{
	const BVHBonsaiHQArgs<Float, Index>* a = (const BVHBonsaiHQArgs<Float, Index>*)payload;
	a->bvh->BonsaiHQPartition( *a->st, *a->t );
	a->bvh->AlignedFree( a->t );
}

// Pass 1 of a Bonsai HQ partition step, for one fragment: add it to the sets of 'p', and return its mask byte.
TEMPLATED uint8_t BVH<Float, Index>::BonsaiHQClassifyFrag( const Fragment& f, const uint32_t axis, const Float pos2, BonsaiHQPart& p ) const
{
	const Float pos = pos2 * Float( 0.5 );
	const uint32_t right = f.bmin[axis] + f.bmax[axis] >= pos2 ? 1 : 0, set = right * 3;
	if (!(f.bmin[axis] < pos && f.bmax[axis] > pos)) { BinBoxAddFrag( p.box[set], f ), p.n[set]++; return (uint8_t)right; }
	ALIGNED( 64 ) Fragment half[2];
	const uint32_t valid = SplitFrag( f, half[0], half[1], axis, pos );
	BinBoxAddFrag( p.box[set + 1], f ), p.n[set + 1]++;
	if (valid & 1) BinBoxAddFrag( p.box[2], half[0] ), p.n[2]++;
	if (valid & 2) BinBoxAddFrag( p.box[5], half[1] ), p.n[5]++;
	if (!valid) BinBoxAddFrag( p.box[set + 2], f ), p.n[set + 2]++;
	p.both += valid == 3;
	return (uint8_t)(right | 2 | (valid << 2));
}

// Pass 1 of a Bonsai HQ partition step: gather the six sets over primIdx[lo, hi), and write the fragments' mask bytes.
TEMPLATED void BVH<Float, Index>::BonsaiHQClassify( uint8_t* mask, const Index lo, const Index hi, const uint32_t axis, const Float pos2, BonsaiHQPart& p ) const
{
	p.Clear();
	for (Index i = lo; i < hi; i++) mask[i] = BonsaiHQClassifyFrag( fragment[primIdx[i]], axis, pos2, p );
}

// Pass 2 of a Bonsai HQ partition step.
TEMPLATED void BVH<Float, Index>::BonsaiHQDistribute( BonsaiHQState& st, const uint8_t* mask, uint8_t* maskOut, const Index lo, const Index hi,
	const uint32_t axis, const Float pos2, const bool doSplit, BonsaiHQPart& p, const BonsaiHQNext* plan, BonsaiHQPart* next )
{
	BonsaiHQEmit e;
	BonsaiHQDistributeBegin( e, p, plan, next );
	for (Index i = lo; i < hi; i++) BonsaiHQDistributeFrag( e, st, mask, maskOut, i, axis, pos2, doSplit, plan, next );
	BonsaiHQDistributeEnd( e, p );
}

TEMPLATED void BVH<Float, Index>::BonsaiHQDistributeBegin( BonsaiHQEmit& e, const BonsaiHQPart& p, const BonsaiHQNext* plan, BonsaiHQPart* next )
{
	e.at[0] = p.left, e.at[1] = p.right, e.frag = p.frag;
	for (uint32_t k = 0; k < 2; k++)
	{
		e.cmin2[k] = Vec3( bvh_far<Float> ), e.cmax2[k] = Vec3( -bvh_far<Float> );
		if (plan[k].fused) next[k].Clear();
	}
}

TEMPLATED void BVH<Float, Index>::BonsaiHQDistributeEnd( const BonsaiHQEmit& e, BonsaiHQPart& p )
{
	for (uint32_t k = 0; k < 2; k++) p.cmin2[k] = e.cmin2[k], p.cmax2[k] = e.cmax2[k];
}

// Pass 2 for the fragment at index slot i.
TEMPLATED void BVH<Float, Index>::BonsaiHQDistributeFrag( BonsaiHQEmit& e, BonsaiHQState& st, const uint8_t* mask, uint8_t* maskOut, const Index i,
	const uint32_t axis, const Float pos2, const bool doSplit, const BonsaiHQNext* plan, BonsaiHQPart* next )
{
	auto emit = [&]( const uint32_t k, const Index fi )
	{
		const Fragment& f = fragment[fi];
		const Vec3 c2 = f.bmin + f.bmax;
		e.cmin2[k] = tinybvh_min( e.cmin2[k], c2 ), e.cmax2[k] = tinybvh_max( e.cmax2[k], c2 );
		const Index at = e.at[k]++;
		st.idxTmp[at] = fi;
		if (plan[k].fused) maskOut[at] = BonsaiHQClassifyFrag( f, plan[k].axis, plan[k].pos2, next[k] ); // the child's pass 1
	};
	const Index fi = primIdx[i];
	const uint32_t m = mask[i];
	uint32_t go = 1u << (m & 1); // 1: left, 2: right, 3: both
	if (doSplit && (m >> 2))
	{
		ALIGNED( 64 ) Fragment half[2];
		const Fragment orig = fragment[fi];
		const uint32_t valid = SplitFrag( orig, half[0], half[1], axis, pos2 * Float( 0.5 ) );
		for (uint32_t k = 0; k < 2; k++) if (!(valid & (1u << k))) half[k] = orig;
		go = m >> 2;
		if (go == 3) fragment[fi] = half[0], fragment[e.frag] = half[1]; else fragment[fi] = half[go - 1];
	}
	if (go & 1) emit( 0, fi );
	if (go & 2) emit( 1, go == 3 ? e.frag++ : fi );
}

TEMPLATED void BVH<Float, Index>::BonsaiHQPartition( BonsaiHQState& st, const BonsaiHQTask& start )
{
	// Partition 'start', and the partitions below it.
	using Task = BonsaiHQTask;
	using Part = BonsaiHQPart;
	Task t = start, stack[BONSAI_HQ_MAX_DEPTH]; // one push per level at most
	auto cost = [&]( const BinBox& a, const BinBox& b, const Index n ) { BinBox u = a; BinBoxMerge( u, b ); return n ? BinBoxArea( u ) * (Float)n : 0; };
	uint32_t stackPtr = 0;
	while (1)
	{
		const Index first = t.first, count = t.count, end = t.end;
		const uint32_t depth = t.depth;
		const Vec3 cmin2 = t.in.cmin2, cmax2 = t.in.cmax2;
		Part sum;
		bool fused = t.in.fused;
		uint32_t axis = t.in.axis;
		Float pos2 = t.in.pos2;
		if (fused) sum = t.in.sum;
		// A fused plane comes from approximate bounds, and may separate nothing; then use the
		// spatial median of the exact centroid bounds after all.
		if (fused && (sum.n[0] + sum.n[1] == 0 || sum.n[3] + sum.n[4] == 0)) fused = false;
		if (!fused) axis = tinybvh_maxdim( cmax2 - cmin2 ), pos2 = (cmin2[axis] + cmax2[axis]) * Float( 0.5 );
		if (count <= st.threshold || depth == BONSAI_HQ_MAX_DEPTH || (!fused && !(pos2 > cmin2[axis])))
		{
			// a mini tree, built later; also when the centroids can no longer be separated.
			const Index c = st.cells.fetch_add( 1 );
			bvhNode[2 + c].leftFirst = first, bvhNode[2 + c].triCount = count;
			if (stackPtr == 0) return;
			t = stack[--stackPtr];
			continue;
		}
		uint8_t* mask = st.mask[depth & 1], * maskOut = st.mask[(depth + 1) & 1];
		// pass 1, in parallel slices for large partitions, unless it was fused into the parent's pass 2.
		const uint32_t slices = TaskCount( threadedBuild, count, MT_PREP_TASK_PRIMS, MT_PREP_MAX_TASKS );
		Part local[3], * part = slices > 1 ? (Part*)AlignedAlloc( 3 * slices * sizeof( Part ) ) : local, * next = part + slices;
		auto lo = [&]( uint32_t s ) { return first + SliceStart( count, s, slices ); };
		auto hi = [&]( uint32_t s ) { return first + SliceStart( count, s + 1, slices ); };
		auto run = [&]( const auto& body ) { ParallelFor( threadedBuild, slices, body ); };
		if (!fused)
		{
			run( [&]( uint32_t s ) { BonsaiHQClassify( mask, lo( s ), hi( s ), axis, pos2, part[s] ); } );
			sum = part[0];
			for (uint32_t s = 1; s < slices; s++) sum.Merge( part[s] );
		}
		else if (slices == 1) part[0] = sum;
		else run( [&]( uint32_t s )
		{
			// the slices' counts, for the positions in pass 2, from the mask bytes.
			Part& p = part[s];
			p.Clear();
			for (Index i = lo( s ), last = hi( s ); i < last; )
			{
				// eight bytes at a time when none is a straddler: the side bits sum by multiplication.
				uint64_t w = 0;
				if (i + 8 <= last) memcpy( &w, mask + i, 8 );
				if (i + 8 <= last && !(w & 0x0202020202020202ull))
				{
					const Index right = (Index)(((w & 0x0101010101010101ull) * 0x0101010101010101ull) >> 56);
					p.n[0] += 8 - right, p.n[3] += right, i += 8;
					continue;
				}
				const uint32_t m = mask[i++], set = (m & 1) * 3, valid = m >> 2;
				if (!(m & 2)) { p.n[set]++; continue; }
				p.n[set + 1]++, p.n[2] += valid & 1, p.n[5] += valid >> 1, p.n[set + 2] += valid == 0, p.both += valid == 3;
			}
		} );
		// SAH cost with the straddlers whole (CO) or split (CS).
		const Float CO = cost( sum.box[0], sum.box[1], sum.n[0] + sum.n[1] ) + cost( sum.box[3], sum.box[4], sum.n[3] + sum.n[4] );
		const Float CS = cost( sum.box[0], sum.box[2], sum.n[0] + sum.n[2] ) + cost( sum.box[3], sum.box[5], sum.n[3] + sum.n[5] );
		const bool doSplit = CS < CO && sum.n[0] + sum.n[2] > 0 && sum.n[3] + sum.n[5] > 0 && count + sum.both <= end - first;
		const uint32_t a = doSplit ? 2 : 1; // the set that holds the straddlers
		const Index leftCount = sum.n[0] + sum.n[a], rightCount = sum.n[3] + sum.n[3 + a];
		const Index space = end - first - leftCount - rightCount;
		const Index mid = first + leftCount + (Index)((uint64_t)space * leftCount / (leftCount + rightCount));
		Index frag = 0;
		if (doSplit && sum.both)
		{
		#ifdef ENABLE_THREADED_BUILDS
			if (threadedBuild) frag = atomicNextFrag->fetch_add( sum.both, std::memory_order_relaxed ); else
		#endif
				frag = nextFrag, nextFrag += sum.both;
		}
		for (uint32_t s = 0; s < slices; s++)
		{
			Part& p = part[s];
			p.left = s ? part[s - 1].left + part[s - 1].n[0] + part[s - 1].n[a] : first;
			p.right = s ? part[s - 1].right + part[s - 1].n[3] + part[s - 1].n[3 + a] : mid;
			p.frag = s ? part[s - 1].frag + (doSplit ? part[s - 1].both : 0) : frag;
		}
		// Children that will be partitioned in turn are classified during pass 2 already, against
		// the spatial median of their half of this partition's centroid bounds.
		BonsaiHQNext plan[2];
		for (uint32_t k = 0; k < 2; k++)
		{
			Vec3 cmin2k = cmin2, cmax2k = cmax2;
			if (k) cmin2k[axis] = pos2; else cmax2k[axis] = pos2;
			plan[k].axis = tinybvh_maxdim( cmax2k - cmin2k ), plan[k].pos2 = (cmin2k[plan[k].axis] + cmax2k[plan[k].axis]) * Float( 0.5 );
			plan[k].fused = (k ? rightCount : leftCount) > st.threshold && depth + 1 < BONSAI_HQ_MAX_DEPTH && plan[k].pos2 > cmin2k[plan[k].axis];
		}
		// pass 2, and the copy back to primIdx: the target ranges overlap other slices' input.
		run( [&]( uint32_t s ) { BonsaiHQDistribute( st, mask, maskOut, lo( s ), hi( s ), axis, pos2, doSplit, part[s], plan, next + 2 * s ); } );
		run( [&]( uint32_t s )
		{
			const Part& p = part[s];
			memcpy( primIdx + p.left, st.idxTmp + p.left, (p.n[0] + p.n[a]) * sizeof( Index ) );
			memcpy( primIdx + p.right, st.idxTmp + p.right, (p.n[3] + p.n[3 + a]) * sizeof( Index ) );
		} );
		Task child[2];
		child[0].first = first, child[0].count = leftCount, child[0].end = mid;
		child[1].first = mid, child[1].count = rightCount, child[1].end = end;
		for (uint32_t k = 0; k < 2; k++)
		{
			BonsaiHQNext& c = child[k].in;
			child[k].depth = depth + 1;
			c.cmin2 = part[0].cmin2[k], c.cmax2 = part[0].cmax2[k], c.axis = plan[k].axis, c.pos2 = plan[k].pos2, c.fused = plan[k].fused;
			for (uint32_t s = 1; s < slices; s++) c.cmin2 = tinybvh_min( c.cmin2, part[s].cmin2[k] ), c.cmax2 = tinybvh_max( c.cmax2, part[s].cmax2[k] );
			if (!c.fused) continue;
			c.sum = next[k];
			for (uint32_t s = 1; s < slices; s++) c.sum.Merge( next[2 * s + k] );
		}
		if (slices > 1) AlignedFree( part );
		// recurse: hand the larger child to the pool if that pays off, else push it.
	#ifdef ENABLE_THREADED_BUILDS
		if (threadedBuild && depth < MT_SPAWN_DEPTH && tinybvh_max( leftCount, rightCount ) > MT_SPAWN_MIN_PRIMS)
		{
			const uint32_t big = leftCount > rightCount ? 0 : 1;
			Task* task = (Task*)AlignedAlloc( sizeof( Task ) );
			*task = child[big];
			const BVHBonsaiHQArgs<Float, Index> args = { this, &st, task };
			tinybvh_spawn( context, &BVHBonsaiHQPartition<Float, Index>, &args, sizeof( args ) );
			t = child[1 - big];
			continue;
		}
	#endif
		stack[stackPtr++] = child[1], t = child[0];
	}
}

TEMPLATED void BVH<Float, Index>::BuildBonsaiHQ( const Slice& vertices, const Index* indices, const Index prims )
{
	const Index N = prims > 0 ? prims : (Index)(vertices.count / 3);
	PrepareSIMDBuild( vertices, indices, prims, N / 2 ); // room for split fragments, as for SBVH
	const Index cap = allocatedNodes / 2; // primIdx and fragment capacity; see BVH::fragment
	const uint32_t slices = TaskCount( threadedBuild, N, MT_PREP_TASK_PRIMS, MT_PREP_MAX_TASKS );
	auto run = [&]( const auto& body ) { ParallelFor( threadedBuild, slices, body ); };
	auto lo = [&]( uint32_t s, Index n ) { return SliceStart( n, s, slices ); };
	// doubled centroid bounds of the root.
	struct ALIGNED( 64 ) Bounds { Vec3 cmin2, cmax2; } bounds[MT_PREP_MAX_TASKS];
	run( [&]( uint32_t s )
	{
		Bounds& b = bounds[s];
		b.cmin2 = Vec3( bvh_far<Float> ), b.cmax2 = Vec3( -bvh_far<Float> );
		for (Index i = lo( s, N ), last = lo( s + 1, N ); i < last; i++)
		{
			const Vec3 c2 = fragment[i].bmin + fragment[i].bmax;
			b.cmin2 = tinybvh_min( b.cmin2, c2 ), b.cmax2 = tinybvh_max( b.cmax2, c2 );
		}
	} );
	for (uint32_t s = 1; s < slices; s++)
		bounds[0].cmin2 = tinybvh_min( bounds[0].cmin2, bounds[s].cmin2 ), bounds[0].cmax2 = tinybvh_max( bounds[0].cmax2, bounds[s].cmax2 );
	// partitioning
	BonsaiHQState st;
	st.idxTmp = (Index*)AlignedAlloc( cap * sizeof( Index ) );
	st.mask[0] = (uint8_t*)AlignedAlloc( 2 * (size_t)cap ), st.mask[1] = st.mask[0] + cap;
	// Section 3.2: mini trees of 512 fragments below 100k primitives, 8192 above 4M, linear in between;
	// here at least 1024, as small partitions cost more in clipping than their splits gain.
	st.threshold = tinybvh_max( (Index)1024, 512 + (Index)(7680 * tinybvh_clamp( ((Float)N - 100000) / 3900000, Float( 0 ), Float( 1 ) )) );
	nextFrag = N;
#ifdef ENABLE_THREADED_BUILDS
	if (threadedBuild) atomicNextFrag = this->template ContextNew<std::atomic<Index>>( N );
#endif
	if (N > st.threshold)
	{
		BonsaiHQTask root;
		root.first = 0, root.count = N, root.end = cap, root.depth = 0;
		root.in.cmin2 = bounds[0].cmin2, root.in.cmax2 = bounds[0].cmax2, root.in.fused = false;
		BonsaiHQPartition( st, root );
	}
	Index F = nextFrag;
#ifdef ENABLE_THREADED_BUILDS
	if (threadedBuild) tinybvh_barrier( context ), F = atomicNextFrag->load(), ContextDelete( atomicNextFrag );
#endif
	AlignedFree( st.mask[0] );
	const Index C = st.cells.load();
	if (C <= 1) BuildSIMDSubtree( 0, 0 ); // no partitioning took place: a regular build.
	else
	{
		// Cells in index order, which is deterministic, and spatially coherent. Then close the gaps
		// between them: st.idxTmp receives the cells back to back and becomes primIdx.
		std::sort( bvhNode + 2, bvhNode + 2 + C, []( const BVHNode& a, const BVHNode& b ) { return a.leftFirst < b.leftFirst; } );
		Index* cellDst = (Index*)AlignedAlloc( C * sizeof( Index ) );
		for (Index c = 0, n = 0; c < C; n += bvhNode[2 + c++].triCount) cellDst[c] = n;
		run( [&]( uint32_t s )
		{
			for (Index c = lo( s, C ), last = lo( s + 1, C ); c < last; c++)
				memcpy( st.idxTmp + cellDst[c], primIdx + bvhNode[2 + c].leftFirst, bvhNode[2 + c].triCount * sizeof( Index ) );
		} );
		for (Index c = 0; c < C; c++) bvhNode[2 + c].leftFirst = cellDst[c];
		AlignedFree( cellDst );
		Index* tmp = primIdx;
		primIdx = st.idxTmp, st.idxTmp = tmp, triCount = F; // the SIMD binning clamps fragment indices to triCount.
		BuildBonsaiTrees( C );
	}
	AlignedFree( st.idxTmp );
	BuildSIMDFinalize();
	// leaves now hold fragment indices; replace them by primitive indices.
	run( [&]( uint32_t s ) { for (Index i = lo( s, F ), last = lo( s + 1, F ); i < last; i++) primIdx[i] = fragment[primIdx[i]].primIdx; } );
	triCount = N, idxCount = F, refittable = false, orderedNodes = false; // as BuildBonsai
}

// H-PLOC builder: "H-PLOC: Hierarchical Parallel Locally-Ordered Clustering for Bounding Volume
// Hierarchy Construction", Benthin et al., HPG 2024. Scalar version, for BVH quality comparisons.
TEMPLATED void BVH<Float, Index>::BuildHPLOC()
{
	constexpr uint32_t RADIUS = 8, THRESHOLD = 16; // search radius; merging threshold (half wave size)
	constexpr Index NONE = ~(Index)0;
	const Index N = triCount;
	BVH_FATAL_ERROR_IF( N == 0, "BVH::BuildHPLOC( .. ), primCount == 0." );
	BVHNode* tree = (BVHNode*)AlignedAlloc( 2 * (size_t)N * sizeof( BVHNode ) ); // leaves, then inner nodes
	uint32_t* key = (uint32_t*)AlignedAlloc( 2 * (size_t)N * sizeof( uint32_t ) ); // low, high code words
	uint64_t* delta = (uint64_t*)AlignedAlloc( (size_t)N * sizeof( uint64_t ) );
	Index* cluster = (Index*)AlignedAlloc( 4 * (size_t)N * sizeof( Index ) );
	Index* parent = cluster + 2 * N, * listSize = cluster + 3 * N;
	// 1. 63-bit Morton codes of the fragment centroids, sorted by two stable 32-bit radix sorts.
	const Vec3 rootMin = bvhNode[0].aabbMin, ext = bvhNode[0].aabbMax - rootMin;
	for (Index i = 0; i < N; i++)
	{
		const Fragment& f = fragment[i];
		const Vec3 c = (f.bmin + f.bmax) * Float( 0.5 ) - rootMin;
		uint32_t q[3]; // 21 bits per axis
		for (int a = 0; a < 3; a++) q[a] = ext[a] > 0 ? (uint32_t)tinybvh_clamp( c[a] / ext[a] * Float( 0x1fffff ), Float( 0 ), Float( 0x1fffff ) ) : 0;
		uint64_t code = 0;
		for (uint32_t b = 0; b < 21; b++) code |= (uint64_t)((q[0] >> b & 1) | (q[1] >> b & 1) << 1 | (q[2] >> b & 1) << 2) << (3 * b);
		key[i] = (uint32_t)code, key[N + i] = (uint32_t)(code >> 32), cluster[N + i] = i;
		tree[i].aabbMin = f.bmin, tree[i].aabbMax = f.bmax;
	}
	RadixSort( cluster + N, cluster + 2 * N, key, N ); // low word first; the sort is stable, so
	RadixSort( cluster + 2 * N, cluster, key + N, N ); // sorting by the high word completes it.
	for (Index i = 0; i + 1 < N; i++)
	{
		// LBVH split metric between Morton order neighbors; equal codes fall back to the positions.
		const Index a = cluster[i], b = cluster[i + 1];
		const uint64_t d = (key[a] ^ key[b]) | (uint64_t)(key[N + a] ^ key[N + b]) << 32;
		delta[i] = d ? d : (uint64_t)(i ^ (i + 1));
	}
	// 2. Bottom-up LBVH traversal (Apetrei 2014), one leaf at a time.
	for (Index i = 0; i < N; i++) parent[i] = NONE, listSize[i] = 1;
	Index nodeCount = N;
	for (Index i = 0; i < N; i++)
	{
		Index L = i, R = i, split;
		while (L > 0 || R < N - 1)
		{
			if (L == 0 || (R < N - 1 && delta[R] < delta[L - 1]))
			{
				const Index other = parent[R]; // left child of the node split at R | R + 1
				parent[R] = L, split = R + 1;
				if (other == NONE) break; else R = other;
			}
			else
			{
				const Index other = parent[L - 1]; // right child of the node split at L - 1 | L
				parent[L - 1] = R, split = L;
				if (other == NONE) break; else L = other;
			}
			const Index leftSize = listSize[L], rightSize = listSize[split];
			Index* list = cluster + L;
			memmove( list + leftSize, cluster + split, rightSize * sizeof( Index ) );
			uint32_t n = (uint32_t)(leftSize + rightSize), threshold = (L == 0 && R == N - 1) ? 1 : THRESHOLD;
			while (n > threshold)
			{
				// nearest neighbors within RADIUS, by merged surface area.
				uint32_t nn[2 * THRESHOLD], m = 0;
				Float best[2 * THRESHOLD];
				for (uint32_t j = 0; j < n; j++) nn[j] = j + 1 < n ? j + 1 : j - 1, best[j] = bvh_far<Float>;
				for (uint32_t r = 1; r <= RADIUS && r < n; r++) for (uint32_t j = n - r; j-- > 0; )
				{
					const BVHNode& a = tree[list[j]], & b = tree[list[j + r]];
					const Float A = tinybvh_halfarea( tinybvh_max( a.aabbMax, b.aabbMax ) - tinybvh_min( a.aabbMin, b.aabbMin ) );
					if (A < best[j]) best[j] = A, nn[j] = j + r;
					if (A < best[j + r]) best[j + r] = A, nn[j + r] = j;
				}
				// mutual nearest neighbors merge; the new cluster takes the place of the first one.
				for (uint32_t j = 0; j < n; j++)
				{
					const uint32_t k = nn[j];
					if (nn[k] != j) list[m++] = list[j]; else if (j < k)
					{
						BVHNode& node = tree[nodeCount];
						node.aabbMin = tinybvh_min( tree[list[j]].aabbMin, tree[list[k]].aabbMin );
						node.aabbMax = tinybvh_max( tree[list[j]].aabbMax, tree[list[k]].aabbMax );
						node.leftFirst = list[j], node.triCount = list[k], list[m++] = nodeCount++;
					}
				}
				BVH_FATAL_ERROR_IF( m == n, "BVH::BuildHPLOC( .. ), no mutual nearest neighbors; NaN bounds?" );
				n = m;
			}
			listSize[L] = n;
		}
	}
	// 3. TinyBVH layout: root at 0, sibling pairs adjacent, children after their parent.
	Index* stack = cluster + N, stackPtr = 2, primPtr = 0; // (node, cluster) pairs
	stack[0] = 0, stack[1] = cluster[0], newNodePtr = 2;
	while (stackPtr > 0)
	{
		stackPtr -= 2;
		const Index dst = stack[stackPtr], src = stack[stackPtr + 1];
		BVHNode& node = bvhNode[dst];
		node.aabbMin = tree[src].aabbMin, node.aabbMax = tree[src].aabbMax;
		if (src < N) { node.leftFirst = primPtr, node.triCount = 1, primIdx[primPtr++] = fragment[src].primIdx; continue; }
		node.leftFirst = newNodePtr, node.triCount = 0;
		stack[stackPtr] = newNodePtr + 1, stack[stackPtr + 1] = tree[src].triCount; // right child
		stack[stackPtr + 2] = newNodePtr, stack[stackPtr + 3] = tree[src].leftFirst; // left child, first
		stackPtr += 4, newNodePtr += 2;
	}
	usedNodes = newNodePtr, aabbMin = bvhNode[0].aabbMin, aabbMax = bvhNode[0].aabbMax;
	refittable = !settings.usePresplitting, hasHoles = false, orderedNodes = true, bvhOverAabbs = false, threadedBuild = false;
	AlignedFree( tree ), AlignedFree( key ), AlignedFree( delta ), AlignedFree( cluster );
}

TEMPLATED void BVH<Float, Index>::PrepareSIMDBuild( const Slice&, const Index*, const Index, const Index )
{
	BVH_FATAL_ERROR( "BVH::PrepareSIMDBuild requires a SIMD builder; see BVHSIMDBuilders." );
}
TEMPLATED void BVH<Float, Index>::PrepareSIMDBuildFragSlice( const Index, const Index, const Index*, const int8_t*, const uint32_t, void*, Float*, Float* )
{
	BVH_FATAL_ERROR( "BVH::PrepareSIMDBuildFragSlice requires a SIMD builder; see BVHSIMDBuilders." );
}
TEMPLATED void BVH<Float, Index>::BuildSIMDBinTask( const Index, const Index, void*, uint32_t*, const Float*, const Float* )
{
	BVH_FATAL_ERROR( "BVH::BuildSIMDBinTask requires a SIMD builder; see BVHSIMDBuilders." );
}
TEMPLATED void BVH<Float, Index>::BuildSIMDSubtree( Index, uint32_t, bool, bool )
{
	BVH_FATAL_ERROR( "BVH::BuildSIMDSubtree requires a SIMD builder; see BVHSIMDBuilders." );
}
TEMPLATED void BVH<Float, Index>::BuildSIMDFinalize()
{
	BVH_FATAL_ERROR( "BVH::BuildSIMDFinalize requires a SIMD builder; see BVHSIMDBuilders." );
}

// Scalar reference for the BVH4_CPU and BVH8_CPU kernels in tiny_bvh_x86_float.h and
// tiny_bvh_arm_float.h: the same node order and stack handling, without intrinsics.
#define WIDE_SLAB_TEST( i, tfar ) \
	const Float tx1 = (posX ? n->xmin[i] : n->xmax[i]) * ray.rD.x - rx, tx2 = (posX ? n->xmax[i] : n->xmin[i]) * ray.rD.x - rx; \
	const Float ty1 = (posY ? n->ymin[i] : n->ymax[i]) * ray.rD.y - ry, ty2 = (posY ? n->ymax[i] : n->ymin[i]) * ray.rD.y - ry; \
	const Float tz1 = (posZ ? n->zmin[i] : n->zmax[i]) * ray.rD.z - rz, tz2 = (posZ ? n->zmax[i] : n->zmin[i]) * ray.rD.z - rz; \
	const Float tmin = tinybvh_max( tinybvh_max( tx1, ty1 ), tinybvh_max( tz1, Float( 0 ) ) ); \
	const Float tmax = tinybvh_min( tinybvh_min( tx2, ty2 ), tinybvh_min( tz2, tfar ) );

template <typename Layout, int W, bool posX, bool posY, bool posZ, typename Float, typename Index>
int32_t tinybvh_wide_intersect( const typename Layout::CacheLine* data, Ray<Float, Index>& ray, const uint32_t* opmap, const uint32_t opmapN )
{
	using Node = typename Layout::BVHNode;
	using Leaf = typename Layout::BVHTriLeaf;
	static_assert( sizeof( Node::child ) == W * sizeof( uint32_t ), "node width mismatch" );
	uint32_t nodeStack[TINYBVH_STACK_SIZE * (W / 2) + W /* wide trees push more nodes per step */];
	Float distStack[TINYBVH_STACK_SIZE * (W / 2) + W];
	int32_t stackPtr = 0;
	uint32_t nodeIdx = 0, steps = 0;
	Float tcur = ray.hit.t;
	const Float rx = ray.O.x * ray.rD.x, ry = ray.O.y * ray.rD.y, rz = ray.O.z * ray.rD.z;
	while (1)
	{
		while (!(nodeIdx & Layout::LEAF_BIT))
		{
			steps++;
			const Node* n = (const Node*)(data + nodeIdx);
			Float tmins[W], tmaxs[W];
			for (int i = 0; i < W; i++) { WIDE_SLAB_TEST( i, tcur ); tmins[i] = tmin, tmaxs[i] = tmax; }
			// continue with the nearest valid child and push the others, farthest first.
			if constexpr (W == 4)
			{
				// perm lists the lanes sorted for this octant, farthest first.
				constexpr int signShift = 2 * ((posX ? 1 : 0) + (posY ? 2 : 0) + (posZ ? 4 : 0));
				uint32_t next = W;
				for (int s = 0; s < W; s++)
				{
					const uint32_t lane = (n->perm[s] >> signShift) & (W - 1);
					if (tmins[lane] > tmaxs[lane]) continue;
					if (next != W) nodeStack[stackPtr] = n->child[next], distStack[stackPtr++] = tmins[next];
					next = lane;
				}
				if (next != W) { nodeIdx = n->child[next]; continue; }
			}
			else
			{
				// no stored order: sort the valid lanes on entry distance, farthest first, as the
				// AVX2 kernel does. On a tie the lower lane counts as nearer. (The AVX2 key ignores
				// the three lowest mantissa bits, so near-ties can still order differently.)
				uint32_t order[W], valid = 0;
				for (uint32_t lane = 0; lane < W; lane++)
				{
					if (tmins[lane] > tmaxs[lane]) continue;
					uint32_t j = valid++;
					for (; j > 0 && tmins[order[j - 1]] <= tmins[lane]; j--) order[j] = order[j - 1];
					order[j] = lane;
				}
				if (valid)
				{
					for (uint32_t j = 0; j + 1 < valid; j++) nodeStack[stackPtr] = n->child[order[j]], distStack[stackPtr++] = tmins[order[j]];
					nodeIdx = n->child[order[valid - 1]];
					continue;
				}
			}
			// skip entries behind the current hit
			do { if (!stackPtr) return (int32_t)steps; nodeIdx = nodeStack[--stackPtr]; } while (distStack[stackPtr] > tcur);
		}
		const Leaf* leaf = (const Leaf*)(data + (nodeIdx & 0x1fffffff));
		for (uint32_t i = 0; i < Leaf::PRIMS; i++)
		{
			Float t, u, v;
			if (!leaf->Intersect( i, ray, tcur, t, u, v, opmap, opmapN )) continue;
			ray.hit.t = tcur = t, ray.hit.u = u, ray.hit.v = v;
			ray.SetHitPrim( leaf->primIdx[i] );
		}
		do { if (!stackPtr) return (int32_t)steps; nodeIdx = nodeStack[--stackPtr]; } while (distStack[stackPtr] > tcur);
	}
}

template <typename Layout, int W, bool posX, bool posY, bool posZ, typename Float, typename Index>
bool tinybvh_wide_occluded( const typename Layout::CacheLine* data, const Ray<Float, Index>& ray, const uint32_t* opmap, const uint32_t opmapN )
{
	using Node = typename Layout::BVHNode;
	using Leaf = typename Layout::BVHTriLeaf;
	uint32_t nodeStack[TINYBVH_STACK_SIZE * (W / 2) + W /* wide trees push more nodes per step */];
	int32_t stackPtr = 0;
	uint32_t nodeIdx = 0;
	const Float rx = ray.O.x * ray.rD.x, ry = ray.O.y * ray.rD.y, rz = ray.O.z * ray.rD.z;
	while (1)
	{
		while (!(nodeIdx & Layout::LEAF_BIT))
		{
			const Node* n = (const Node*)(data + nodeIdx);
			// the children can be visited in any order
			uint32_t next = W;
			for (uint32_t i = 0; i < W; i++)
			{
				WIDE_SLAB_TEST( i, ray.hit.t );
				if (tmin > tmax) continue;
				if (next != W) nodeStack[stackPtr++] = n->child[next];
				next = i;
			}
			if (next != W) { nodeIdx = n->child[next]; continue; }
			if (!stackPtr) return false;
			nodeIdx = nodeStack[--stackPtr];
		}
		const Leaf* leaf = (const Leaf*)(data + (nodeIdx & 0x1fffffff));
		for (uint32_t i = 0; i < Leaf::PRIMS; i++)
		{
			Float t, u, v;
			if (leaf->Intersect( i, ray, ray.hit.t, t, u, v, opmap, opmapN )) return true;
		}
		if (!stackPtr) return false;
		nodeIdx = nodeStack[--stackPtr];
	}
}

#undef WIDE_SLAB_TEST

TEMPLATED PER_OCTANT int32_t BVH4_CPU<Float, Index>::IntersectOctant( Ray& ray ) const
{
	return tinybvh_wide_intersect<BVH4_CPU, 4, posX, posY, posZ>( bvh4Data, ray, opmap, opmapN );
}
TEMPLATED PER_OCTANT bool BVH4_CPU<Float, Index>::IsOccludedOctant( const Ray& ray ) const
{
	return tinybvh_wide_occluded<BVH4_CPU, 4, posX, posY, posZ>( bvh4Data, ray, opmap, opmapN );
}
TEMPLATED PER_OCTANT int32_t BVH8_CPU<Float, Index>::IntersectOctant( Ray& ray ) const
{
	return tinybvh_wide_intersect<BVH8_CPU, 8, posX, posY, posZ>( bvh8Data, ray, opmap, opmapN );
}
TEMPLATED PER_OCTANT bool BVH8_CPU<Float, Index>::IsOccludedOctant( const Ray& ray ) const
{
	return tinybvh_wide_occluded<BVH8_CPU, 8, posX, posY, posZ>( bvh8Data, ray, opmap, opmapN );
}

// BVH_Motion implementation
// ----------------------------------------------------------------------------

TEMPLATED BVH_Motion<Float, Index>::BVH_Motion( BVH_Motion&& other ) noexcept
{
	*this = other;
	// exactly one of the two may free the buffers from here on.
	other.bvhNode = 0, other.primIdx = 0, other.allocatedNodes = other.usedNodes = other.allocatedPrims = 0;
	other.buildPrims = 0, other.allocatedBuildPrims = 0;
	other.verts0 = other.verts1 = Slice( nullptr, 0, 0 ), other.vertIdx = 0, other.triCount = other.idxCount = 0;
}

// move assignment: release what we hold, then take over 'other'.
TEMPLATED BVH_Motion<Float, Index>& BVH_Motion<Float, Index>::operator=( BVH_Motion&& other ) noexcept
{
	if (this != &other) this->~BVH_Motion(), new (this) BVH_Motion( tinybvh_move( other ) );
	return *this;
}

TEMPLATED BVH_Motion<Float, Index>::~BVH_Motion()
{
	AlignedFree( bvhNode );
	bvhNode = 0;
	AlignedFree( primIdx );
	primIdx = 0;
	AlignedFree( buildPrims );
	buildPrims = 0;
}

// forwarders
TEMPLATED void BVH_Motion<Float, Index>::Build( const Vertex* v0, const Vertex* v1, const Index p )
{
	Build( Slice( v0, p * 3, sizeof( Vertex ) ), Slice( v1, p * 3, sizeof( Vertex ) ) );
}
TEMPLATED void BVH_Motion<Float, Index>::Build( const Slice& v0, const Slice& v1 ) { Build( v0, v1, 0, 0 ); }
TEMPLATED void BVH_Motion<Float, Index>::Build( const Vertex* v0, const Vertex* v1, const Index* i, const Index p )
{
	Build( Slice( v0, p * 3, sizeof( Vertex ) ), Slice( v1, p * 3, sizeof( Vertex ) ), i, p );
}

TEMPLATED void BVH_Motion<Float, Index>::Build( const Slice& vertices0, const Slice& vertices1, const Index* indices, const Index prims )
{
	const Index primCount = indices ? prims : (Index)(vertices0.count / 3);
	BVH_FATAL_ERROR_IF( primCount == 0, "BVH_Motion::Build( .. ), primCount == 0." );
	BVH_FATAL_ERROR_IF( vertices0.count != vertices1.count, "BVH_Motion::Build( .. ), the keys differ in vertex count." );
	verts0 = vertices0, verts1 = vertices1, vertIdx = (Index*)indices; // not copied; don't delete.
	triCount = idxCount = primCount;
	// at most primCount leaves and primCount - 1 interior nodes, plus node 1, which stays unused.
	const Index nodes = primCount * 2;
	if (allocatedNodes < nodes)
	{
		AlignedFree( bvhNode );
		bvhNode = (BVHNode*)AlignedAlloc( (size_t)nodes * sizeof( BVHNode ) );
		allocatedNodes = nodes;
	}
	if (allocatedPrims < primCount)
	{
		AlignedFree( primIdx );
		primIdx = (Index*)AlignedAlloc( (size_t)primCount * sizeof( Index ) );
		allocatedPrims = primCount;
	}
	if (allocatedBuildPrims < primCount)
	{
		AlignedFree( buildPrims );
		buildPrims = (MotionBox*)AlignedAlloc( (size_t)primCount * sizeof( MotionBox ) );
		allocatedBuildPrims = primCount;
	}
	// the boxes of the primitives at both ends of the shutter interval, and the root bounds, in slices.
	const uint32_t slices = TaskCount( PoolAvailable() && primCount >= MT_BUILD_THRESHOLD, primCount, 8192, 64 );
	MotionBox sliceBox[64];
	ParallelFor( slices > 1, slices, [&]( const uint32_t s )
	{
		MotionBox sbox = MotionBox::Empty();
		for (Index i = SliceStart( primCount, s, slices ), last = SliceStart( primCount, s + 1, slices ); i < last; i++)
	{
		Index i0, i1, i2;
		TriIndices( i, i0, i1, i2 );
		const Vec3 a0 = verts0[i0], b0 = verts0[i1], c0 = verts0[i2];
		const Vec3 a1 = verts1[i0], b1 = verts1[i1], c1 = verts1[i2];
			MotionBox& box = buildPrims[i];
		box.b0.negMin = -tinybvh_min( a0, tinybvh_min( b0, c0 ) ), box.b0.bmax = tinybvh_max( a0, tinybvh_max( b0, c0 ) );
		box.b1.negMin = -tinybvh_min( a1, tinybvh_min( b1, c1 ) ), box.b1.bmax = tinybvh_max( a1, tinybvh_max( b1, c1 ) );
		const Vec3 c4 = box.b0.bmax - box.b0.negMin - box.b1.negMin + box.b1.bmax;
		box.b0.pad0 = c4.x, box.b0.pad1 = c4.y, box.b1.pad0 = c4.z, box.b1.pad1 = 0;
		primIdx[i] = i;
			sbox.Grow( box );
	}
		sliceBox[s] = sbox;
	} );
	MotionBox rootBox = sliceBox[0];
	for (uint32_t s = 1; s < slices; s++) rootBox.Grow( sliceBox[s] );
	memset( &bvhNode[1], 0, sizeof( BVHNode ) ); // node 1 remains unused, for cache line alignment.
	bvhNode[0].leftFirst = 0, bvhNode[0].triCount = primCount, SetBox( bvhNode[0], rootBox );
	// subdivide; a large build shares a node counter with the subtree tasks it hands to the pool.
	buildNodePtr = 2, threadedBuild = UseThreads( primCount );
#ifdef ENABLE_THREADED_BUILDS
	if (threadedBuild) atomicNodePtr = this->template ContextNew<std::atomic<Index>>( buildNodePtr );
#endif
	BuildSubtree( 0, 0 );
#ifdef ENABLE_THREADED_BUILDS
	if (threadedBuild) tinybvh_barrier( context ), buildNodePtr = atomicNodePtr->load(), this->ContextDelete( atomicNodePtr );
#endif
	threadedBuild = false;
	usedNodes = buildNodePtr;
	refittable = true, hasHoles = false, orderedNodes = true, bvhOverIndices = false;
	FinishBounds(); // the leaf boxes are exact already; as Refit, without revisiting the vertices.
}

TEMPLATED Index BVH_Motion<Float, Index>::AllocNodePair()
{
#ifdef ENABLE_THREADED_BUILDS
	if (threadedBuild) return atomicNodePtr->fetch_add( 2, std::memory_order_relaxed );
#endif
	const Index n = buildNodePtr;
	buildNodePtr += 2;
	return n;
}

// Binned SAH subdivision of node 'nodeIdx' and its descendants.
TEMPLATED void BVH_Motion<Float, Index>::BuildSubtree( Index nodeIdx, uint32_t depth )
{
	Index stack[TINYBVH_STACK_SIZE];
	uint32_t stackPtr = 0;
	while (1)
	{
		BVHNode& node = bvhNode[nodeIdx];
		node.tStart = 0, node.tEnd = 1;
		const Index first = node.leftFirst, count = node.triCount;
		MotionBox* p = buildPrims + first;
		Index leftCount = 0; // 0: the node is a leaf.
		MotionBox lbox = MotionBox::Empty(), rbox = MotionBox::Empty();
		if (count > 1 && stackPtr < TINYBVH_STACK_SIZE)
		{
			// bin the primitives by Centroid4 on each axis, over the node's box at mid-shutter in the same
			// units, as BVH::Build bins over the node box. In tests, this gave better trees than binning
			// over the bounds of the centroids, except under extreme motion.
			const Vec3 binMin = (node.aabbMin0 + node.aabbMin1) * Float( 2 );
			const Vec3 extent = (node.aabbMax0 + node.aabbMax1) * Float( 2 ) - binMin;
			Vec3 scale;
			for (int32_t a = 0; a < 3; a++) scale[a] = extent[a] > Float( 1e-30 ) ? Float( MOTIONBVHBINS ) / extent[a] : Float( 0 );
			MotionBox bin[3][MOTIONBVHBINS]; // a bin's box is valid once its count is nonzero.
			Index binCount[3][MOTIONBVHBINS] = {};
			BinPrims( p, count, binMin, scale, &bin[0][0], &binCount[0][0] );
			// the cheapest split: count times expected area, summed over both sides. Only the nonempty bins
			// are visited: a split next to an empty bin repeats one between two nonempty bins. Empty sides are
			// skipped by count: an empty box has no meaningful area, and must not get one under -ffast-math.
			Float bestCost = 0;
			int32_t bestAxis = -1, bestPos = 0;
			for (int32_t a = 0; a < 3; a++) if (scale[a] > 0)
			{
				int32_t used[MOTIONBVHBINS], k = 0; // branch-free: these tests are unpredictable in small nodes.
				for (int32_t i = 0; i < MOTIONBVHBINS; i++) used[k] = i, k += binCount[a][i] != 0;
				if (k < 2) continue;
				Float leftArea[MOTIONBVHBINS];
				Index leftN[MOTIONBVHBINS];
				MotionBox l = bin[a][used[0]];
				leftN[0] = binCount[a][used[0]], leftArea[0] = MotionSA( l );
				for (int32_t j = 1; j < k - 1; j++)
					l.Grow( bin[a][used[j]] ), leftN[j] = leftN[j - 1] + binCount[a][used[j]], leftArea[j] = MotionSA( l );
				MotionBox r = bin[a][used[k - 1]];
				Index n = binCount[a][used[k - 1]];
				for (int32_t j = k - 1; j > 0; j--)
				{
					if (j < k - 1) r.Grow( bin[a][used[j]] ), n += binCount[a][used[j]];
					const Float cost = (Float)leftN[j - 1] * leftArea[j - 1] + (Float)n * MotionSA( r );
					const bool better = (bestAxis < 0) | (cost < bestCost);
					bestCost = better ? cost : bestCost, bestAxis = better ? a : bestAxis, bestPos = better ? used[j] - 1 : bestPos;
				}
			}
			const Float nodeArea = MotionSA( node );
			const bool worthIt = bestAxis >= 0 && nodeArea > 0 && c_trav + c_int * bestCost / nodeArea < c_int * (Float)count;
			if (worthIt || settings.keepSplitting)
			{
				if (bestAxis >= 0) // in-place partition by the best split plane, with the bounds of both sides.
					leftCount = PartitionPrims( p, primIdx + first, count, bestAxis, binMin[bestAxis], scale[bestAxis], bestPos, lbox, rbox );
				if (leftCount == 0 || leftCount == count)
				{
					leftCount = 0;
					if (settings.keepSplitting)
					{
						// no usable SAH split: split at the middle of the node box, or halve the range.
						const uint32_t a = tinybvh_maxdim( extent );
						const Float mid = binMin[a] + extent[a] * Float( 0.5 );
						Index j = count, * idx = primIdx + first;
						for (Index i = 0; i < j; )
							if (p[i].Centroid4()[a] < mid) i++; else j--, tinybvh_swap( p[i], p[j] ), tinybvh_swap( idx[i], idx[j] );
						leftCount = (j == 0 || j == count) ? count / 2 : j;
						lbox = rbox = MotionBox::Empty();
						for (Index i = 0; i < leftCount; i++) lbox.Grow( p[i] );
						for (Index i = leftCount; i < count; i++) rbox.Grow( p[i] );
					}
				}
			}
		}
		if (leftCount > 0)
		{
			const Index n = AllocNodePair(), rightCount = count - leftCount;
			bvhNode[n].leftFirst = first, bvhNode[n].triCount = leftCount, SetBox( bvhNode[n], lbox );
			bvhNode[n + 1].leftFirst = first + leftCount, bvhNode[n + 1].triCount = rightCount, SetBox( bvhNode[n + 1], rbox );
			node.leftFirst = n, node.triCount = 0;
		#ifdef ENABLE_THREADED_BUILDS
			if (threadedBuild && depth < MT_SPAWN_DEPTH && tinybvh_max( leftCount, rightCount ) > MT_SPAWN_MIN_PRIMS)
			{
				// the larger subtree goes to the pool, as in BVH::Build; Build waits for all of them.
				const SubtreeArgs a = { this, leftCount > rightCount ? n : n + 1, depth + 1 };
				tinybvh_spawn( context, &BuildSubtreeTask, &a, sizeof( a ) );
				nodeIdx = leftCount > rightCount ? n + 1 : n;
				continue;
			}
		#else
			(void)depth;
		#endif
			stack[stackPtr++] = n + 1, nodeIdx = n;
			continue;
		}
		// a leaf: leftFirst and triCount already describe its primitives.
		if (stackPtr == 0) break;
		nodeIdx = stack[--stackPtr];
	}
}

TEMPLATED void BVH_Motion<Float, Index>::Merge( MotionBox& b, const MotionBox& o )
{
	b.b0.negMin = tinybvh_max( b.b0.negMin, o.b0.negMin ), b.b0.bmax = tinybvh_max( b.b0.bmax, o.b0.bmax );
	b.b1.negMin = tinybvh_max( b.b1.negMin, o.b1.negMin ), b.b1.bmax = tinybvh_max( b.b1.bmax, o.b1.bmax );
}

// Bin the primitives of a node by Centroid4 on all three axes. The platform headers provide SIMD versions.
TEMPLATED void BVH_Motion<Float, Index>::BinPrims( const MotionBox* p, const Index count, const Vec3& binMin, const Vec3& scale, MotionBox* bin, Index* binCount )
{
	for (Index i = 0; i < count; i++)
	{
		const Vec3 c = p[i].Centroid4() - binMin;
		for (int32_t a = 0; a < 3; a++)
		{
			const int32_t b = a * MOTIONBVHBINS + tinybvh_clamp( (int32_t)(c[a] * scale[a]), 0, MOTIONBVHBINS - 1 );
			if (binCount[b]++) bin[b].Grow( p[i] ); else bin[b] = p[i];
		}
	}
}

// Partition the primitives of a node, and their indices, at bin 'pos' on 'axis'; returns the left count.
TEMPLATED Index BVH_Motion<Float, Index>::PartitionPrims( MotionBox* p, Index* idx, const Index count, const uint32_t axis, const Float binMin,
	const Float scale, const int32_t pos, MotionBox& left, MotionBox& right )
{
	Index j = count;
	for (Index i = 0; i < j; )
		if (tinybvh_clamp( (int32_t)((p[i].Centroid4()[axis] - binMin) * scale), 0, MOTIONBVHBINS - 1 ) <= pos) left.Grow( p[i] ), i++;
		else right.Grow( p[i] ), j--, tinybvh_swap( p[i], p[j] ), tinybvh_swap( idx[i], idx[j] );
	return j;
}

// Refit: both boxes of every node, bottom-up. The leaves are padded by four ulps, as in Embree.
TEMPLATED void BVH_Motion<Float, Index>::Refit()
{
	BVH_FATAL_ERROR_IF( bvhNode == 0, "BVH_Motion::Refit(), bvhNode == 0." );
	BVH_FATAL_ERROR_IF( !verts0 || !verts1, "BVH_Motion::Refit(), no vertex data." );
	for (Index i = 0; i < usedNodes; i++) if (i != 1 && bvhNode[i].isLeaf())
	{
		BVHNode& node = bvhNode[i];
			Vec3 bmin0( bvh_far<Float> ), bmax0( -bvh_far<Float> ), bmin1( bvh_far<Float> ), bmax1( -bvh_far<Float> );
			for (Index j = 0; j < node.triCount; j++)
			{
				Index i0, i1, i2;
				TriIndices( primIdx[node.leftFirst + j], i0, i1, i2 );
				const Vec3 a0 = verts0[i0], b0 = verts0[i1], c0 = verts0[i2];
				const Vec3 a1 = verts1[i0], b1 = verts1[i1], c1 = verts1[i2];
				bmin0 = tinybvh_min( bmin0, tinybvh_min( a0, tinybvh_min( b0, c0 ) ) );
				bmax0 = tinybvh_max( bmax0, tinybvh_max( a0, tinybvh_max( b0, c0 ) ) );
				bmin1 = tinybvh_min( bmin1, tinybvh_min( a1, tinybvh_min( b1, c1 ) ) );
				bmax1 = tinybvh_max( bmax1, tinybvh_max( a1, tinybvh_max( b1, c1 ) ) );
			}
			node.aabbMin0 = bmin0, node.aabbMax0 = bmax0, node.aabbMin1 = bmin1, node.aabbMax1 = bmax1;
	}
	FinishBounds();
}

// Pad the exact leaf boxes, then set the interior boxes bottom-up, and the bounds over the shutter interval.
TEMPLATED void BVH_Motion<Float, Index>::FinishBounds()
{
	const Float pad = Float( 4 ) * (sizeof( Float ) == 4 ? Float( 1.1920928955078125e-7 ) : Float( 2.220446049250313e-16 ));
	auto grow = [pad]( Vec3& bmin, Vec3& bmax )
	{
		for (int32_t a = 0; a < 3; a++) bmin[a] -= pad * fabs( bmin[a] ), bmax[a] += pad * fabs( bmax[a] );
	};
	for (Index i = usedNodes; i-- > 0; ) if (i != 1)
	{
		BVHNode& node = bvhNode[i];
		if (node.isLeaf())
		{
			grow( node.aabbMin0, node.aabbMax0 ), grow( node.aabbMin1, node.aabbMax1 );
			continue;
		}
		const BVHNode& left = bvhNode[node.leftFirst], & right = bvhNode[node.leftFirst + 1];
		node.aabbMin0 = tinybvh_min( left.aabbMin0, right.aabbMin0 ), node.aabbMax0 = tinybvh_max( left.aabbMax0, right.aabbMax0 );
		node.aabbMin1 = tinybvh_min( left.aabbMin1, right.aabbMin1 ), node.aabbMax1 = tinybvh_max( left.aabbMax1, right.aabbMax1 );
	}
	// the bounds over the whole shutter interval, which BLASInstance::Update uses.
	aabbMin = tinybvh_min( bvhNode[0].aabbMin0, bvhNode[0].aabbMin1 );
	aabbMax = tinybvh_max( bvhNode[0].aabbMax0, bvhNode[0].aabbMax1 );
}

// The expected half area over the shutter interval of a box that goes from (bmin0, bmax0) at t = 0 to
// (bmin1, bmax1) at t = 1.
TEMPLATED Float BVH_Motion<Float, Index>::MotionSA( const Vec3& bmin0, const Vec3& bmax0, const Vec3& bmin1, const Vec3& bmax1 )
{
	const Vec3 midMin = (bmin0 + bmin1) * Float( 0.5 ), midMax = (bmax0 + bmax1) * Float( 0.5 );
	// extent is linear in time and area quadratic, so Simpson's rule is exact: (A(0) + 4 A(1/2) + A(1)) / 6.
	return (SA( bmin0, bmax0 ) + 4 * SA( midMin, midMax ) + SA( bmin1, bmax1 )) * Float( 1.0 / 6.0 );
}
TEMPLATED Float BVH_Motion<Float, Index>::MotionSA( const MotionBox& b ) { return MotionSA( -b.b0.negMin, b.b0.bmax, -b.b1.negMin, b.b1.bmax ); }

// SAH cost with the expected node areas; equal to BVH::SAHCost for geometry that does not move.
TEMPLATED Float BVH_Motion<Float, Index>::SAHCost( const Index nodeIdx ) const
{
	BVH_FATAL_ERROR_IF( bvhNode == 0, "BVH_Motion::SAHCost( .. ), bvhNode == 0." );
	double cost = 0;
	Index idx = nodeIdx, stack[TINYBVH_STACK_SIZE], stackPtr = 0;
	while (1)
	{
		const BVHNode& n = bvhNode[idx];
		if (n.isLeaf()) cost += (double)c_int * n.triCount * MotionSA( n );
		else
		{
			cost += (double)c_trav * MotionSA( n );
			BVH_FATAL_ERROR_IF( stackPtr == TINYBVH_STACK_SIZE, "BVH_Motion::SAHCost( .. ), tree too deep." );
			stack[stackPtr++] = n.leftFirst + 1, idx = n.leftFirst;
			continue;
		}
		if (stackPtr == 0) break;
		idx = stack[--stackPtr];
	}
	if (nodeIdx != 0) return (Float)cost;
	const Float rootArea = MotionSA( bvhNode[0] );
	return rootArea > 0 ? (Float)(cost / rootArea) : 0;
}

TEMPLATED void BVH_Motion<Float, Index>::TriIndices( const Index prim, Index& i0, Index& i1, Index& i2 ) const
{
	if (vertIdx) i0 = vertIdx[prim * 3], i1 = vertIdx[prim * 3 + 1], i2 = vertIdx[prim * 3 + 2];
	else i0 = prim * 3, i1 = prim * 3 + 1, i2 = prim * 3 + 2;
}

// The vertices of a triangle at time t1 = 1 - t0, interpolated like the node boxes.
TEMPLATED void BVH_Motion<Float, Index>::TriVerts( const Index prim, const Float t0, const Float t1, Vec3& v0, Vec3& v1, Vec3& v2 ) const
{
	Index i0, i1, i2;
	TriIndices( prim, i0, i1, i2 );
	v0 = tinybvh_motion_lerp( Vec3( verts0[i0] ), Vec3( verts1[i0] ), t0, t1 );
	v1 = tinybvh_motion_lerp( Vec3( verts0[i1] ), Vec3( verts1[i1] ), t0, t1 );
	v2 = tinybvh_motion_lerp( Vec3( verts0[i2] ), Vec3( verts1[i2] ), t0, t1 );
}

TEMPLATED int32_t BVH_Motion<Float, Index>::Intersect( Ray& ray ) const
{
	VALIDATE_RAY( ray );
	OCTANT_DISPATCH( IntersectOctant, ray )
}

// BVH traversal on the child boxes interpolated at the ray's time; the leaves interpolate their
// vertices with the same weights. Barycentrics refer to the triangle at that time.
TEMPLATED PER_OCTANT int32_t BVH_Motion<Float, Index>::IntersectOctant( Ray& ray ) const
{
	const BVHNode* node = &bvhNode[0], * stack[TINYBVH_STACK_SIZE];
	Index stackPtr = 0;
	Float cost = 0;
	const Float rox = ray.O.x * ray.rD.x;
	const Float roy = ray.O.y * ray.rD.y;
	const Float roz = ray.O.z * ray.rD.z;
	const Float t1 = tinybvh_clamp( (Float)ray.time, Float( 0 ), Float( 1 ) ), t0 = 1 - t1;
	while (1)
	{
		cost += c_trav;
		if (node->isLeaf()) ISUNLIKELY
		{
			for (Index i = 0; i < node->triCount; i++, cost += c_int)
			{
				const Index pi = primIdx[node->leftFirst + i];
				Vec3 v0, v1, v2;
				TriVerts( pi, t0, t1, v0, v1, v2 );
				IntersectTri( ray, pi, v0, v1, v2 );
			}
			if (stackPtr == 0) break; else node = stack[--stackPtr];
			continue;
		}
		const BVHNode* child1 = &bvhNode[node->leftFirst], * child2 = &bvhNode[node->leftFirst + 1];
		const Vec3 min1 = tinybvh_motion_lerp( child1->aabbMin0, child1->aabbMin1, t0, t1 );
		const Vec3 max1 = tinybvh_motion_lerp( child1->aabbMax0, child1->aabbMax1, t0, t1 );
		const Vec3 min2 = tinybvh_motion_lerp( child2->aabbMin0, child2->aabbMin1, t0, t1 );
		const Vec3 max2 = tinybvh_motion_lerp( child2->aabbMax0, child2->aabbMax1, t0, t1 );
		Float dist1 = bvh_far<Float>, dist2 = bvh_far<Float>;
		SLAB_TEST_TWO_BOXES( min1, max1, min2, max2 );
		if (dist1 > dist2) { tinybvh_swap( dist1, dist2 ); tinybvh_swap( child1, child2 ); }
		if (dist1 == bvh_far<Float> /* missed both child nodes */)
		{
			if (stackPtr == 0) break; else node = stack[--stackPtr];
		}
		else /* hit at least one node */
		{
			node = child1; /* continue with the nearest */
			if (dist2 != bvh_far<Float>) stack[stackPtr++] = child2; /* push far child */
		}
	}
	return (int32_t)cost;
}

TEMPLATED bool BVH_Motion<Float, Index>::IsOccluded( const Ray& ray ) const
{
	VALIDATE_RAY( ray );
	OCTANT_DISPATCH( IsOccludedOctant, ray )
}

TEMPLATED PER_OCTANT bool BVH_Motion<Float, Index>::IsOccludedOctant( const Ray& ray ) const
{
	const BVHNode* node = &bvhNode[0], * stack[TINYBVH_STACK_SIZE];
	Index stackPtr = 0;
	const Float rox = ray.O.x * ray.rD.x;
	const Float roy = ray.O.y * ray.rD.y;
	const Float roz = ray.O.z * ray.rD.z;
	const Float t1 = tinybvh_clamp( (Float)ray.time, Float( 0 ), Float( 1 ) ), t0 = 1 - t1;
	while (1)
	{
		if (node->isLeaf()) ISUNLIKELY
		{
			for (Index i = 0; i < node->triCount; i++)
			{
				const Index pi = primIdx[node->leftFirst + i];
				Vec3 v0, v1, v2;
				TriVerts( pi, t0, t1, v0, v1, v2 );
				if (TriOccludes( ray, pi, v0, v1, v2 )) return true;
			}
			if (stackPtr == 0) break; else node = stack[--stackPtr];
			continue;
		}
		const BVHNode* child1 = &bvhNode[node->leftFirst], * child2 = &bvhNode[node->leftFirst + 1];
		const Vec3 min1 = tinybvh_motion_lerp( child1->aabbMin0, child1->aabbMin1, t0, t1 );
		const Vec3 max1 = tinybvh_motion_lerp( child1->aabbMax0, child1->aabbMax1, t0, t1 );
		const Vec3 min2 = tinybvh_motion_lerp( child2->aabbMin0, child2->aabbMin1, t0, t1 );
		const Vec3 max2 = tinybvh_motion_lerp( child2->aabbMax0, child2->aabbMax1, t0, t1 );
		Float dist1 = bvh_far<Float>, dist2 = bvh_far<Float>;
		SLAB_TEST_TWO_BOXES( min1, max1, min2, max2 );
		if (dist1 > dist2) { tinybvh_swap( dist1, dist2 ); tinybvh_swap( child1, child2 ); }
		if (dist1 == bvh_far<Float> /* missed both child nodes */)
		{
			if (stackPtr == 0) break; else node = stack[--stackPtr];
		}
		else /* hit at least one node */
		{
			node = child1; /* continue with the nearest */
			if (dist2 != bvh_far<Float>) stack[stackPtr++] = child2; /* push far child */
		}
	}
	return false;
}

// ============================================================================
//
//        H E L P E R S
//
// ============================================================================

// Update BLASInstacne.
TEMPLATED void BLASInstance<Float, Index>::Update( BVHBase<Float, Index>* blas )
{
	if (srt) transform = srt[0].Matrix();
	InvertTransform(); // TODO: done unconditionally; for a big TLAS this may be wasteful. Detect changes automatically?
	// transform the eight corners of the root node aabb using the
	// instance transform and calculate the worldspace aabb over those.
	aabbMin = Vec3( bvh_far<Float> ), aabbMax = Vec3( -bvh_far<Float> );
	Vec3 bmin = blas->aabbMin, bmax = blas->aabbMax;
	if (srt)
	{
		// SRT motion: the corners at N + 1 points in time.
		constexpr int32_t N = 16;
		const SRT& k0 = srt[0], & k1 = srt[1];
		const Float n0 = sqrt( k0.qx * k0.qx + k0.qy * k0.qy + k0.qz * k0.qz + k0.qw * k0.qw );
		const Float n1 = sqrt( k1.qx * k1.qx + k1.qy * k1.qy + k1.qz * k1.qz + k1.qw * k1.qw );
		const Float d = (k0.qx * k1.qx + k0.qy * k1.qy + k0.qz * k1.qz + k0.qw * k1.qw) / (n0 * n1);
		const Float phi = 2 * acos( tinybvh_clamp( d, Float( -1 ), Float( 1 ) ) );
		Mat4 M[N + 1];
		for (int32_t i = 0; i <= N; i++) M[i] = SRTAt( srt, Float( i ) / N ).Matrix();
		auto shift = []( const SRT& k, const Vec3& p ) { return Vec3( k.sx * p.x + k.a * p.y + k.b * p.z + k.pvx, k.sy * p.y + k.c * p.z + k.pvy, k.sz * p.z + k.pvz ); };
		Float pad = 0;
		for (int32_t j = 0; j < 8; j++)
		{
			const Vec3 p( j & 1 ? bmax.x : bmin.x, j & 2 ? bmax.y : bmin.y, j & 4 ? bmax.z : bmin.z );
			const Vec3 u0 = shift( k0, p ), u1 = shift( k1, p );
			const Float r = tinybvh_max( tinybvh_length( u0 ), tinybvh_length( u1 ) ), du = tinybvh_length( u1 - u0 );
			pad = tinybvh_max( pad, (phi * phi * r + 2 * phi * du) / (8 * N * N) );
			for (int32_t i = 0; i <= N; i++)
			{
				const Vec3 t = tinybvh_transform_point( p, M[i] );
				aabbMin = tinybvh_min( aabbMin, t ), aabbMax = tinybvh_max( aabbMax, t );
			}
		}
		aabbMin = aabbMin - Vec3( pad ), aabbMax = aabbMax + Vec3( pad );
		return;
	}
	for (int32_t j = 0; j < 8; j++)
	{
		const Vec3 p( j & 1 ? bmax.x : bmin.x, j & 2 ? bmax.y : bmin.y, j & 4 ? bmax.z : bmin.z );
		const Vec3 t = tinybvh_transform_point( p, transform );
		aabbMin = tinybvh_min( aabbMin, t ), aabbMax = tinybvh_max( aabbMax, t );
		if (!transform1) continue; // below this line is just for motion blur.
		const Vec3 t1 = tinybvh_transform_point( p, *transform1 );
		aabbMin = tinybvh_min( aabbMin, t1 ), aabbMax = tinybvh_max( aabbMax, t1 );
	}
}

// InvertTransform - calculate the inverse of the matrix stored in 'transform'.
TEMPLATED void BLASInstance<Float, Index>::InvertTransform() { Invert( transform, invTransform ); }

// The SRT keys at time t: scale, shear, pivot and translation linear, the rotation with slerp.
TEMPLATED typename BLASInstance<Float, Index>::SRT BLASInstance<Float, Index>::SRTAt( const SRT* k, const Float t )
{
	const Float s = 1 - t;
	const SRT& a = k[0], & b = k[1];
	SRT r;
	r.sx = s * a.sx + t * b.sx, r.a = s * a.a + t * b.a, r.b = s * a.b + t * b.b, r.pvx = s * a.pvx + t * b.pvx;
	r.sy = s * a.sy + t * b.sy, r.c = s * a.c + t * b.c, r.pvy = s * a.pvy + t * b.pvy;
	r.sz = s * a.sz + t * b.sz, r.pvz = s * a.pvz + t * b.pvz;
	r.tx = s * a.tx + t * b.tx, r.ty = s * a.ty + t * b.ty, r.tz = s * a.tz + t * b.tz;
	const Float n0 = sqrt( a.qx * a.qx + a.qy * a.qy + a.qz * a.qz + a.qw * a.qw );
	const Float n1 = sqrt( b.qx * b.qx + b.qy * b.qy + b.qz * b.qz + b.qw * b.qw );
	const Float d = tinybvh_clamp( (a.qx * b.qx + a.qy * b.qy + a.qz * b.qz + a.qw * b.qw) / (n0 * n1), Float( -1 ), Float( 1 ) );
	Float w0 = s / n0, w1 = t / n1; // nearly equal keys: lerp; the result is normalized by Matrix
	if (d < Float( -0.9999 )) w0 = 1 / n0, w1 = 0;
	else if (d < Float( 0.9995 ))
	{
		const Float theta = acos( d ), sinTheta = sin( theta );
		w0 = sin( s * theta ) / (sinTheta * n0), w1 = sin( t * theta ) / (sinTheta * n1);
	}
	r.qx = w0 * a.qx + w1 * b.qx, r.qy = w0 * a.qy + w1 * b.qy, r.qz = w0 * a.qz + w1 * b.qz, r.qw = w0 * a.qw + w1 * b.qw;
	return r;
}

// SRT::Matrix: T x R x S.
TEMPLATED typename BLASInstance<Float, Index>::Mat4 BLASInstance<Float, Index>::SRT::Matrix() const
{
	const Float n = 2 / (qx * qx + qy * qy + qz * qz + qw * qw);
	const Float R[9] = {
		1 - n * (qy * qy + qz * qz), n * (qx * qy - qw * qz), n * (qx * qz + qw * qy),
		n * (qx * qy + qw * qz), 1 - n * (qx * qx + qz * qz), n * (qy * qz - qw * qx),
		n * (qx * qz - qw * qy), n * (qy * qz + qw * qx), 1 - n * (qx * qx + qy * qy) };
	Mat4 M;
	for (int32_t i = 0; i < 3; i++)
	{
		const Float r0 = R[i * 3], r1 = R[i * 3 + 1], r2 = R[i * 3 + 2];
		M[i * 4] = r0 * sx, M[i * 4 + 1] = r0 * a + r1 * sy, M[i * 4 + 2] = r0 * b + r1 * c + r2 * sz;
		M[i * 4 + 3] = r0 * pvx + r1 * pvy + r2 * pvz + (i == 0 ? tx : i == 1 ? ty : tz);
	}
	return M; // the last row stays 0 0 0 1
}

// SRT::InverseMatrix: S^-1 x R^T x T^-1, without a general 4x4 inverse.
TEMPLATED typename BLASInstance<Float, Index>::Mat4 BLASInstance<Float, Index>::SRT::InverseMatrix() const
{
	const Float n = 2 / (qx * qx + qy * qy + qz * qz + qw * qw);
	const Float R[9] = {
		1 - n * (qy * qy + qz * qz), n * (qx * qy - qw * qz), n * (qx * qz + qw * qy),
		n * (qx * qy + qw * qz), 1 - n * (qx * qx + qz * qz), n * (qy * qz - qw * qx),
		n * (qx * qz - qw * qy), n * (qy * qz + qw * qx), 1 - n * (qx * qx + qy * qy) };
	// the inverse of the upper triangular scale and shear.
	const Float u00 = 1 / sx, u11 = 1 / sy, u22 = 1 / sz;
	const Float u01 = -a * u00 * u11, u12 = -c * u11 * u22, u02 = (a * c - b * sy) * u00 * u11 * u22;
	const Float U[9] = { u00, u01, u02, 0, u11, u12, 0, 0, u22 };
	Mat4 M;
	for (int32_t i = 0; i < 3; i++)
	{
		for (int32_t j = 0; j < 3; j++) M[i * 4 + j] = U[i * 3] * R[j * 3] + U[i * 3 + 1] * R[j * 3 + 1] + U[i * 3 + 2] * R[j * 3 + 2]; // U x R^T
		M[i * 4 + 3] = -(M[i * 4] * tx + M[i * 4 + 1] * ty + M[i * 4 + 2] * tz) - (U[i * 3] * pvx + U[i * 3 + 1] * pvy + U[i * 3 + 2] * pvz);
	}
	return M;
}

// TransformAt: the transform at 'time', interpolated as SRT keys, or like the vertices of a BVH_Motion.
TEMPLATED typename BLASInstance<Float, Index>::Mat4 BLASInstance<Float, Index>::TransformAt( const float time ) const
{
	const Float t1 = tinybvh_clamp( (Float)time, Float( 0 ), Float( 1 ) ), t0 = 1 - t1;
	if (srt) return SRTAt( srt, t1 ).Matrix();
	if (!transform1) return transform;
	Mat4 T;
	for (int32_t i = 0; i < 16; i++) T[i] = tinybvh_motion_lerp( transform[i], (*transform1)[i], t0, t1 );
	return T;
}

// InvTransformAt: the inverse of TransformAt.
TEMPLATED typename BLASInstance<Float, Index>::Mat4 BLASInstance<Float, Index>::InvTransformAt( const float time ) const
{
	if (srt) return SRTAt( srt, tinybvh_clamp( (Float)time, Float( 0 ), Float( 1 ) ) ).InverseMatrix();
	if (!transform1) return invTransform;
	Mat4 iT;
	Invert( TransformAt( time ), iT );
	return iT;
}

// Invert - math from MESA, via http://stackoverflow.com/questions/1148309/inverting-a-4x4-matrix
TEMPLATED void BLASInstance<Float, Index>::Invert( const Mat4& T, Mat4& iT )
{
	// math from MESA, via http://stackoverflow.com/questions/1148309/inverting-a-4x4-matrix
	iT[0] = T[5] * T[10] * T[15] - T[5] * T[11] * T[14] - T[9] * T[6] * T[15] + T[9] * T[7] * T[14] + T[13] * T[6] * T[11] - T[13] * T[7] * T[10];
	iT[1] = -T[1] * T[10] * T[15] + T[1] * T[11] * T[14] + T[9] * T[2] * T[15] - T[9] * T[3] * T[14] - T[13] * T[2] * T[11] + T[13] * T[3] * T[10];
	iT[2] = T[1] * T[6] * T[15] - T[1] * T[7] * T[14] - T[5] * T[2] * T[15] + T[5] * T[3] * T[14] + T[13] * T[2] * T[7] - T[13] * T[3] * T[6];
	iT[3] = -T[1] * T[6] * T[11] + T[1] * T[7] * T[10] + T[5] * T[2] * T[11] - T[5] * T[3] * T[10] - T[9] * T[2] * T[7] + T[9] * T[3] * T[6];
	iT[4] = -T[4] * T[10] * T[15] + T[4] * T[11] * T[14] + T[8] * T[6] * T[15] - T[8] * T[7] * T[14] - T[12] * T[6] * T[11] + T[12] * T[7] * T[10];
	iT[5] = T[0] * T[10] * T[15] - T[0] * T[11] * T[14] - T[8] * T[2] * T[15] + T[8] * T[3] * T[14] + T[12] * T[2] * T[11] - T[12] * T[3] * T[10];
	iT[6] = -T[0] * T[6] * T[15] + T[0] * T[7] * T[14] + T[4] * T[2] * T[15] - T[4] * T[3] * T[14] - T[12] * T[2] * T[7] + T[12] * T[3] * T[6];
	iT[7] = T[0] * T[6] * T[11] - T[0] * T[7] * T[10] - T[4] * T[2] * T[11] + T[4] * T[3] * T[10] + T[8] * T[2] * T[7] - T[8] * T[3] * T[6];
	iT[8] = T[4] * T[9] * T[15] - T[4] * T[11] * T[13] - T[8] * T[5] * T[15] + T[8] * T[7] * T[13] + T[12] * T[5] * T[11] - T[12] * T[7] * T[9];
	iT[9] = -T[0] * T[9] * T[15] + T[0] * T[11] * T[13] + T[8] * T[1] * T[15] - T[8] * T[3] * T[13] - T[12] * T[1] * T[11] + T[12] * T[3] * T[9];
	iT[10] = T[0] * T[5] * T[15] - T[0] * T[7] * T[13] - T[4] * T[1] * T[15] + T[4] * T[3] * T[13] + T[12] * T[1] * T[7] - T[12] * T[3] * T[5];
	iT[11] = -T[0] * T[5] * T[11] + T[0] * T[7] * T[9] + T[4] * T[1] * T[11] - T[4] * T[3] * T[9] - T[8] * T[1] * T[7] + T[8] * T[3] * T[5];
	iT[12] = -T[4] * T[9] * T[14] + T[4] * T[10] * T[13] + T[8] * T[5] * T[14] - T[8] * T[6] * T[13] - T[12] * T[5] * T[10] + T[12] * T[6] * T[9];
	iT[13] = T[0] * T[9] * T[14] - T[0] * T[10] * T[13] - T[8] * T[1] * T[14] + T[8] * T[2] * T[13] + T[12] * T[1] * T[10] - T[12] * T[2] * T[9];
	iT[14] = -T[0] * T[5] * T[14] + T[0] * T[6] * T[13] + T[4] * T[1] * T[14] - T[4] * T[2] * T[13] - T[12] * T[1] * T[6] + T[12] * T[2] * T[5];
	iT[15] = T[0] * T[5] * T[10] - T[0] * T[6] * T[9] - T[4] * T[1] * T[10] + T[4] * T[2] * T[9] + T[8] * T[1] * T[6] - T[8] * T[2] * T[5];
	const Float det = T[0] * iT[0] + T[1] * iT[4] + T[2] * iT[8] + T[3] * iT[12];
	if (det == 0) return; // actually, invert failed. That's bad.
	const Float invdet = 1.0f / det;
	for (int i = 0; i < 16; i++) iT[i] *= invdet;
}

// SA
TEMPLATED Float BVHBase<Float, Index>::SA( const Vec3& aabbMin, const Vec3& aabbMax )
{
	Vec3 e = aabbMax - aabbMin; // extent of the node
	return e.x * e.y + e.y * e.z + e.z * e.x;
}

// TriHit: the ray/triangle test shared by IntersectTri and TriOccludes. A hit is in [0, ray.hit.t).
TEMPLATED bool BVHBase<Float, Index>::TriHit( const Ray& ray, const Slice& verts, const Index i0, const Index i1, const Index i2, Float& tHit, Float& uHit, Float& vHit ) const
{
	return TriHit( ray, verts[i0], verts[i1], verts[i2], tHit, uHit, vHit );
}

// TriHit on three given vertices.
TEMPLATED template <typename V> bool BVHBase<Float, Index>::TriHit( const Ray& ray, const V& p0, const V& p1, const V& p2, Float& tHit, Float& uHit, Float& vHit ) const
{
#ifdef WATERTIGHT_TRITEST
	// Woop et al.'s Watertight intersection algorithm.
	// PART 1 - Precalculations
	uint32_t kz = tinybvh_maxdim( ray.D ), kx = (1 << kz) & 3, ky = (1 << kx) & 3;
	if (ray.D[kz] < 0) tinybvh_swap( kx, ky );
	const Float Sz = ray.rD[kz], Sx = ray.D[kx] * Sz, Sy = ray.D[ky] * Sz;
	// PART 2 - Intersection
	const Vec3 C = Vec3( p0 ) - ray.O;
	const Vec3 A = Vec3( p1 ) - ray.O;
	const Vec3 B = Vec3( p2 ) - ray.O;
	const Float Ax = A[kx] - Sx * A[kz], Ay = A[ky] - Sy * A[kz];
	const Float Bx = B[kx] - Sx * B[kz], By = B[ky] - Sy * B[kz];
	const Float Cx = C[kx] - Sx * C[kz], Cy = C[ky] - Sy * C[kz];
	const Float U = Cx * By - Cy * Bx, V = Ax * Cy - Ay * Cx, W = Bx * Ay - By * Ax;
	if (!((U >= 0 && V >= 0 && W >= 0) || (U <= 0 && V <= 0 && W <= 0))) return false;
	const Float det = U + V + W;
	if (det == 0) return false;
	const Float Az = Sz * A[kz], Bz = Sz * B[kz], Cz = Sz * C[kz];
	const Float T = U * Az + V * Bz + W * Cz;
	const Float invDet = 1.0f / det, t = T * invDet;
	if (!(t >= 0 && t < ray.hit.t)) return false;
	tHit = t, uHit = U * invDet, vHit = V * invDet;
#else
	// Moeller-Trumbore ray/triangle intersection algorithm.
	const Vec3 v0 = p0, e1 = p1 - p0, e2 = p2 - p0;
	MOLLER_TRUMBORE_TEST( ray.hit.t, return false );
	tHit = t, uHit = u, vHit = v;
#endif
	return true;
}

// IntersectTri
TEMPLATED void BVHBase<Float, Index>::IntersectTri( Ray& ray, const Index triIdx, const Slice& verts, const Index i0, const Index i1, const Index i2 ) const
{
	IntersectTri( ray, triIdx, verts[i0], verts[i1], verts[i2] );
}
TEMPLATED template <typename V> void BVHBase<Float, Index>::IntersectTri( Ray& ray, const Index triIdx, const V& v0, const V& v1, const V& v2 ) const
{
	Float t, u, v;
	if (!TriHit( ray, v0, v1, v2, t, u, v )) return;
	// evaluate opacity map, if present.
	if (opmap && !tinybvh_opmap_opaque( opmap, opmapN, triIdx, tinybvh_opmap_index( u, v, opmapN ) )) return;
	// register a hit: ray is shortened to t.
	ray.hit.t = t, ray.hit.u = u, ray.hit.v = v;
	ray.SetHitPrim( triIdx );
}

// TriOccludes
TEMPLATED bool BVHBase<Float, Index>::TriOccludes( const Ray& ray, const Slice& verts, const Index triIdx, const Index i0, const Index i1, const Index i2 ) const
{
	return TriOccludes( ray, triIdx, verts[i0], verts[i1], verts[i2] );
}
TEMPLATED template <typename V> bool BVHBase<Float, Index>::TriOccludes( const Ray& ray, const Index triIdx, const V& v0, const V& v1, const V& v2 ) const
{
	Float t, u, v;
	if (!TriHit( ray, v0, v1, v2, t, u, v )) return false;
	// occluded, unless the opacity map says otherwise.
	return !opmap || tinybvh_opmap_opaque( opmap, opmapN, triIdx, tinybvh_opmap_index( u, v, opmapN ) );
}

// PrecomputeTriangle (helper), transforms a triangle to the format used in:
// Fast Ray-Triangle Intersections by Coordinate Transformation. Baldwin & Weber, 2016.
// Improved precision suggestion by Niels Brunekreef.
TEMPLATED void BVHBase<Float, Index>::PrecomputeTriangle( const Slice& vert, const Index i0, const Index i1, const Index i2, void* dst )
{
	Float T[12];
	Vec3 v0 = vert[i0], v1 = vert[i1], v2 = vert[i2];
	Vec3 e1 = v1 - v0, e2 = v2 - v0, N = tinybvh_cross( e1, e2 );
	Float x1, x2, n = tinybvh_dot( v0, N ), rN;
	if (fabs( N[0] ) > fabs( N[1] ) && fabs( N[0] ) > fabs( N[2] ))
	{
		x1 = e1.y * v0.z - e1.z * v0.y, x2 = e2.y * v0.z - e2.z * v0.y, rN = 1.0f / N.x;
		T[0] = 0, T[1] = e2.z * rN, T[2] = -e2.y * rN, T[3] = x2 * rN;
		T[4] = 0, T[5] = -e1.z * rN, T[6] = e1.y * rN, T[7] = -x1 * rN;
		T[8] = 1, T[9] = N.y * rN, T[10] = N.z * rN, T[11] = -n * rN;
	}
	else if (fabs( N.y ) > fabs( N.z ))
	{
		x1 = e1.z * v0.x - e1.x * v0.z, x2 = e2.z * v0.x - e2.x * v0.z, rN = 1.0f / N.y;
		T[0] = -e2.z * rN, T[1] = 0, T[2] = e2.x * rN, T[3] = x2 * rN;
		T[4] = e1.z * rN, T[5] = 0, T[6] = -e1.x * rN, T[7] = -x1 * rN;
		T[8] = N.x * rN, T[9] = 1, T[10] = N.z * rN, T[11] = -n * rN;
	}
	else if (fabs( N.z ) > 0)
	{
		x1 = e1.x * v0.y - e1.y * v0.x, x2 = e2.x * v0.y - e2.y * v0.x, rN = 1.0f / N.z;
		T[0] = e2.y * rN, T[1] = -e2.x * rN, T[2] = 0, T[3] = x2 * rN;
		T[4] = -e1.y * rN, T[5] = e1.x * rN, T[6] = 0, T[7] = -x1 * rN;
		T[8] = N.x * rN, T[9] = N.y * rN, T[10] = 1, T[11] = -n * rN;
	}
	else memset( T, 0, 12 * 4 );
	memcpy( dst, T, 12 * 4 );
}

// Intersect: check overlap between a node AABB and the specified box.
TEMPLATED bool BVH<Float, Index>::BVHNode::Intersect( const Vec3& bmin, const Vec3& bmax ) const
{
	return bmin.x < aabbMax.x && bmax.x > aabbMin.x &&
		bmin.y < aabbMax.y && bmax.y > aabbMin.y &&
		bmin.z < aabbMax.z && bmax.z > aabbMin.z;
}

// SplitFrag: cut a fragment in two new fragments. Based on madmann91 code.
TEMPLATED uint32_t BVH<Float, Index>::SplitFragMask( const Fragment& left, const Fragment& right )
{
	const Vec3 el = left.bmax - left.bmin, er = right.bmax - right.bmin;
	const bool l = el.x >= 0 && el.y >= 0 && el.z >= 0 && tinybvh_halfarea( el ) > 0;
	const bool r = er.x >= 0 && er.y >= 0 && er.z >= 0 && tinybvh_halfarea( er ) > 0;
	return (l ? 1u : 0u) | (r ? 2u : 0u);
}
TEMPLATED uint32_t BVH<Float, Index>::SplitFrag( const Fragment& orig, Fragment& left, Fragment& right, const uint32_t axis, const Float pos ) const
{
	left.bmin = Vec3( bvh_far<Float> ), left.bmax = Vec3( -bvh_far<Float> );
	left.primIdx = orig.primIdx, left.clipped = true, right = left;
	auto split_edge = [=]( const Vec3& a, const Vec3& b )
	{
		Vec3 c = a + (pos - a[axis]) / (b[axis] - a[axis]) * (b - a);
		c[axis] = pos; /* exactly on split position */ return c;
	};
	Vec3 v0, v1, v2;
	const Index vidx = orig.primIdx * 3;
	if (!vertIdx) v0 = verts[vidx], v1 = verts[vidx + 1], v2 = verts[vidx + 2];
	else v0 = verts[vertIdx[vidx]], v1 = verts[vertIdx[vidx + 1]], v2 = verts[vertIdx[vidx + 2]];
	const bool l0 = v0[axis] <= pos, l1 = v1[axis] <= pos, l2 = v2[axis] <= pos;
	if (l0) left.Extend( v0 ); else right.Extend( v0 );
	if (l1) left.Extend( v1 ); else right.Extend( v1 );
	if (l2) left.Extend( v2 ); else right.Extend( v2 );
	if (l0 ^ l1) { const Vec3 c = split_edge( v0, v1 ); left.Extend( c ); right.Extend( c ); }
	if (l1 ^ l2) { const Vec3 c = split_edge( v1, v2 ); left.Extend( c ); right.Extend( c ); }
	if (l2 ^ l0) { const Vec3 c = split_edge( v2, v0 ); left.Extend( c ); right.Extend( c ); }
	if (orig.clipped) // clip against orig box
		left.bmin = tinybvh_max( orig.bmin, left.bmin ),
		left.bmax = tinybvh_min( orig.bmax, left.bmax ),
		right.bmin = tinybvh_max( orig.bmin, right.bmin ),
		right.bmax = tinybvh_min( orig.bmax, right.bmax );
	return SplitFragMask( left, right );
}

// RefitUp: Update bounding boxes of ancestors of the specified node.
// Returns the change in the summed surface area of the nodes it updated.
// Determine for each node in the tree the number of primitives
// stored in that subtree. Helper function for MergeLeafs.
TEMPLATED Index BVH_Verbose<Float, Index>::CountSubtreeTris( const Index nodeIdx, Index* counters )
{
	BVHNode& node = bvhNode[nodeIdx];
	Index result = node.triCount;
	if (!result) result = CountSubtreeTris( node.left, counters ) + CountSubtreeTris( node.right, counters );
	counters[nodeIdx] = result;
	return result;
}

// Write the triangle indices stored in a subtree to a continuous
// slice in the 'newIdx' array. Helper function for MergeLeafs.
TEMPLATED void BVH_Verbose<Float, Index>::MergeSubtree( const Index nodeIdx, Index* newIdx, Index& newIdxPtr )
{
	BVHNode& node = bvhNode[nodeIdx];
	if (node.isLeaf())
	{
		memcpy( newIdx + newIdxPtr, primIdx + node.firstTri, node.triCount * sizeof( Index ) );
		newIdxPtr += node.triCount;
		return;
	}
	MergeSubtree( node.left, newIdx, newIdxPtr );
	MergeSubtree( node.right, newIdx, newIdxPtr );
}

// Bundle traversal - scalar fallback.
TEMPLATED int32_t BVH4_CPU<Float, Index>::IntersectBundle( Ray* rays ) const
{
	int32_t cost = 0;
	for (uint32_t i = 0; i < TINYBVH_BUNDLE_RAYS; i++) cost += Intersect( rays[i] );
	return cost;
}

TEMPLATED int32_t BVH<Float, Index>::IntersectBundle( Ray* rays ) const
{
	BVH_FATAL_ERROR_IF( !isTLAS(), "BVH::IntersectBundle, not a TLAS." );
	int32_t cost = 0;
	for (uint32_t i = 0; i < TINYBVH_BUNDLE_RAYS; i++) cost += Intersect( rays[i] );
	return cost;
}

TEMPLATED int32_t BVH4_CPU<Float, Index>::IsOccludedBundle( Ray* rays, bool* occluded ) const
{
	int32_t cost = 0;
	for (uint32_t i = 0; i < TINYBVH_BUNDLE_RAYS; i++) occluded[i] = IsOccluded( rays[i] ), cost++;
	return cost;
}

TEMPLATED int32_t BVH<Float, Index>::IsOccludedBundle( Ray* rays, bool* occluded ) const
{
	BVH_FATAL_ERROR_IF( !isTLAS(), "BVH::IsOccludedBundle, not a TLAS." );
	int32_t cost = 0;
	for (uint32_t i = 0; i < TINYBVH_BUNDLE_RAYS; i++) occluded[i] = IsOccluded( rays[i] ), cost++;
	return cost;
}

// Static BVH Load implementations
// ----------------------------------------------------------------------------

// tinybvh_peek_cache: first two fields of a cache file, without disturbing anything.
template <typename Index> inline bool tinybvh_peek_cache( const char* fileName, uint32_t& header, Index& triCount )
{
	std::fstream s{ fileName, s.binary | s.in };
	if (!s) return false;
	s.read( (char*)&header, sizeof( uint32_t ) );
	s.read( (char*)&triCount, sizeof( Index ) );
	return !!s;
}

TEMPLATED BVH<Float, Index> BVH<Float, Index>::Load( const char* fileName, BVHContext ctx )
{
	BVH result( ctx );
	result.Load( fileName, Slice( nullptr, 0, 0 ), 0, 0 );
	return result;
}

TEMPLATED BVH_GPU<Float, Index> BVH_GPU<Float, Index>::Load( const char* fileName, BVHContext ctx )
{
	BVH_GPU result( ctx );
	BVH src = BVH::Load( fileName, ctx );
	if (src.usedNodes == 0) return result;
	result.settings = src.settings; // as saved
	result.bvh = tinybvh_move( src );
	result.ConvertFrom( result.bvh, false );
	result.bvh = BVH( result.context ); // traversal runs on orderedVerts; the tree is spent
	return result;
}

TEMPLATED_M MBVH<M, Float, Index> MBVH<M, Float, Index>::Load( const char* fileName, BVHContext ctx )
{
	MBVH result( ctx );
	BVH src = BVH::Load( fileName, ctx );
	if (src.usedNodes == 0) return result;
	result.settings = src.settings; // as saved
	result.bvh = tinybvh_move( src );
	result.ConvertFrom( result.bvh );
	// An MBVH keeps its source: its leaves index that tree's primIdx array, and the collapse to
	// a CPU layout runs CombineLeafs over the binary nodes. The layouts built on top of this one
	// release the whole chain once they are done with it.
	return result;
}

TEMPLATED BVH4_GPU<Float, Index> BVH4_GPU<Float, Index>::Load( const char* fileName, BVHContext ctx )
{
	BVH4_GPU result( ctx );
	uint32_t header = 0;
	Index tris = 0;
	if (!tinybvh_peek_cache( fileName, header, tris )) return result;
	if (header == result.CacheHeader()) { result.Load( fileName, tris ); return result; }
	BVH src = BVH::Load( fileName, ctx );
	if (src.usedNodes == 0) return result;
	result.settings = src.settings; // as saved
	result.PassSettingsTo( result.bvh4 );
	result.bvh4.bvh = tinybvh_move( src );
	result.bvh4.ConvertFrom( result.bvh4.bvh );
	result.ConvertFrom( result.bvh4, true );
	result.bvh4 = MBVH<4, Float, Index>( result.context );
	return result;
}

TEMPLATED BVH4_AMD_HW<Float, Index> BVH4_AMD_HW<Float, Index>::Load( const char* fileName, BVHContext ctx )
{
	BVH4_AMD_HW result( ctx );
	uint32_t header = 0;
	Index tris = 0;
	if (!tinybvh_peek_cache( fileName, header, tris )) return result;
	if (header == result.CacheHeader()) { result.Load( fileName, tris ); return result; }
	BVH src = BVH::Load( fileName, ctx );
	if (src.usedNodes == 0) return result;
	result.settings = src.settings; // as saved
	result.PassSettingsTo( result.bvh4 );
	result.bvh4.bvh = tinybvh_move( src );
	result.bvh4.bvh.SplitLeafs( 1 );
	result.bvh4.leafPrimLimit = 0;
	result.bvh4.ConvertFrom( result.bvh4.bvh );
	result.ConvertFrom( result.bvh4 );
	result.bvh4 = MBVH<4, Float, Index>( result.context );
	return result;
}

TEMPLATED CWBVH8_AMD_HW<Float, Index> CWBVH8_AMD_HW<Float, Index>::Load( const char* fileName, BVHContext ctx )
{
	CWBVH8_AMD_HW result( ctx );
	uint32_t header = 0;
	Index tris = 0;
	if (!tinybvh_peek_cache( fileName, header, tris )) return result;
	if (header == result.CacheHeader()) { result.Load( fileName, tris ); return result; }
	BVH src = BVH::Load( fileName, ctx );
	if (src.usedNodes == 0) return result;
	result.settings = src.settings; // as saved
	result.PassSettingsTo( result.bvh8 );
	result.bvh8.bvh = tinybvh_move( src );
	result.bvh8.bvh.SplitLeafs( 2 ); // at most one triangle pair per leaf; Build also pairs edge-sharing triangles
	result.bvh8.leafPrimLimit = 2;
	result.bvh8.ConvertFrom( result.bvh8.bvh );
	result.ConvertFrom( result.bvh8 );
	result.bvh8 = MBVH<8, Float, Index>( result.context );
	return result;
}

TEMPLATED BVH4_CPU<Float, Index> BVH4_CPU<Float, Index>::Load( const char* fileName, BVHContext ctx )
{
	BVH4_CPU result( ctx );
	uint32_t header = 0;
	Index tris = 0;
	if (!tinybvh_peek_cache( fileName, header, tris )) return result;
	if (header == result.CacheHeader()) { result.Load( fileName, tris ); return result; }
	BVH src = BVH::Load( fileName, ctx );
	if (src.usedNodes == 0) return result;
	result.settings = src.settings; // as saved
	result.PassSettingsTo( result.bvh4 );
	result.bvh4.bvh = tinybvh_move( src );
	// ConvertFrom collapses from the binary tree itself, so the bvh4 nodes are built on the way.
	result.ConvertFrom( result.bvh4 );
	result.bvh4 = MBVH<4, Float, Index>( result.context );
	return result;
}

TEMPLATED BVH8_CWBVH<Float, Index> BVH8_CWBVH<Float, Index>::Load( const char* fileName, BVHContext ctx )
{
	BVH8_CWBVH result( ctx );
	uint32_t header = 0;
	Index tris = 0;
	if (!tinybvh_peek_cache( fileName, header, tris )) return result;
	if (header == result.CacheHeader()) { result.Load( fileName, tris ); return result; }
	BVH src = BVH::Load( fileName, ctx );
	if (src.usedNodes == 0) return result;
	result.settings = src.settings; // as saved
	result.PassSettingsTo( result.bvh8 );
	result.bvh8.bvh = tinybvh_move( src );
	result.bvh8.bvh.SplitLeafs( 3 ); // a cwbvh leaf slot holds at most 3 prims; as in Build
	result.bvh8.leafPrimLimit = 3;
	result.bvh8.ConvertFrom( result.bvh8.bvh, true );
	result.ConvertFrom( result.bvh8, true );
	result.bvh8 = MBVH<8, Float, Index>( result.context );
	return result;
}

TEMPLATED BVH8_CPU<Float, Index> BVH8_CPU<Float, Index>::Load( const char* fileName, BVHContext ctx )
{
	BVH8_CPU result( ctx );
	uint32_t header = 0;
	Index tris = 0;
	if (!tinybvh_peek_cache( fileName, header, tris )) return result;
	if (header == result.CacheHeader()) { result.Load( fileName, tris ); return result; }
	BVH src = BVH::Load( fileName, ctx );
	if (src.usedNodes == 0) return result;
	result.settings = src.settings; // as saved
	result.PassSettingsTo( result.bvh8 );
	result.bvh8.bvh = tinybvh_move( src );
	result.ConvertFrom( result.bvh8 );
	result.bvh8 = MBVH<8, Float, Index>( result.context );
	return result;
}

} // namespace impl

#ifdef ENABLE_VOXEL_SUPPORT

// VoxelSet implementation
// ----------------------------------------------------------------------------

TEMPLATED int32_t VoxelSet::Intersect( impl::Ray<Float, Index>& ) const
{
	BVH_FATAL_ERROR( "VoxelSet::Intersect, a VoxelSet can only be traversed with a single precision ray." );
}
TEMPLATED bool VoxelSet::IsOccluded( const impl::Ray<Float, Index>& ) const
{
	BVH_FATAL_ERROR( "VoxelSet::IsOccluded, a VoxelSet can only be traversed with a single precision ray." );
}

VoxelSet::VoxelSet()
{
	grid = (uint32_t*)AlignedAlloc( gridSize * sizeof( uint32_t ) );
	memset( grid, 0, gridSize * sizeof( uint32_t ) );
	brick = (uint32_t*)AlignedAlloc( brickSize * brickCount * sizeof( uint32_t ) );
	memset( brick, 0, brickSize * brickCount * sizeof( uint32_t ) );
	topGrid = (uint32_t*)AlignedAlloc( topGridBytes );
	memset( topGrid, 0, topGridBytes );
	freeBrickPtr = 1; // first available brick; we'll skip 0
	layout = LAYOUT_VOXELSET;
	aabbMin = bvhvec3( 0 ), aabbMax = bvhvec3( 1 ); // a voxel object is always (1,1,1) in object space.
}

VoxelSet::~VoxelSet()
{
	AlignedFree( grid );
	AlignedFree( brick );
	AlignedFree( topGrid );
	grid = brick = topGrid = 0;
}

void VoxelSet::Set( const uint32_t x, const uint32_t y, const uint32_t z, const uint32_t v )
{
	// note: not thread-safe.
	BVH_FATAL_ERROR_IF( x >= objectDim || y >= objectDim || z >= objectDim, "VoxelSet::Set( .. ), voxel coordinate out of range." );
	const uint32_t bx = x / brickDim, by = y / brickDim, bz = z / brickDim;
	const uint32_t gridIdx = bx + by * gridDim + bz * gridDim * gridDim;
	uint32_t brickIdx = grid[gridIdx];
	if (!brickIdx)
	{
		if (freeBrickPtr == brickCount) // we ran out; reallocate
		{
			uint32_t newBrickCount = brickCount + (brickCount >> 2);
			uint32_t* newBrickPool = (uint32_t*)AlignedAlloc( newBrickCount * brickSize * sizeof( uint32_t ) );
			memcpy( newBrickPool, brick, brickCount * brickSize * sizeof( uint32_t ) );
			memset( newBrickPool + brickCount * brickSize, 0, (newBrickCount - brickCount) * brickSize * sizeof( uint32_t ) );
			AlignedFree( brick );
			brick = newBrickPool, brickCount = newBrickCount;
		}
		brickIdx = grid[gridIdx] = freeBrickPtr++;
	}
	const uint32_t voxelIdx = (x & (brickDim - 1)) + (y & (brickDim - 1)) * brickDim + (z & (brickDim - 1)) * brickDim * brickDim;
	brick[brickIdx * brickSize + voxelIdx] = v;
}

void VoxelSet::UpdateTopGrid()
{
	memset( topGrid, 0, topGridBytes );
	for (int x = 0; x < topGridDim; x++) for (int y = 0; y < topGridDim; y++) for (int z = 0; z < topGridDim; z++)
	{
		uint32_t* gridBase = grid + x * groupDim + y * groupDim * gridDim + z * groupDim * gridDim * gridDim;
		bool hasContent = false;
		for (int u = 0; u < groupDim; u++) for (int v = 0; v < groupDim; v++) for (int w = 0; w < groupDim; w++)
			if (gridBase[u + v * gridDim + w * gridDim * gridDim])
			{
				hasContent = true;
				goto break3;
			}
	break3:
		if (!hasContent) continue;
		uint32_t topIdx = x + y * topGridDim + z * topGridDim * topGridDim;
		topGrid[topIdx >> 5] |= 1 << (topIdx & 31);
	}
}

bool VoxelSet::Setup3DDDA( const Ray& ray, const bvhvec3& Dsign, DDAState& state, const bvhint3& step, bvhvec3& tdelta, float& t ) const
{
	// if ray is not inside the object aabb: advance until it is
	if (!(ray.O.x >= 0 && ray.O.x <= 1 && ray.O.y >= 0 && ray.O.y <= 1 && ray.O.z >= 0 && ray.O.z <= 1))
	{
		float tx1 = -ray.O.x * ray.rD.x, tx2 = (1 - ray.O.x) * ray.rD.x;
		float tmin = tinybvh_min( tx1, tx2 ), tmax = tinybvh_max( tx1, tx2 );
		float ty1 = -ray.O.y * ray.rD.y, ty2 = (1 - ray.O.y) * ray.rD.y;
		tmin = tinybvh_max( tmin, tinybvh_min( ty1, ty2 ) );
		tmax = tinybvh_min( tmax, tinybvh_max( ty1, ty2 ) );
		float tz1 = -ray.O.z * ray.rD.z, tz2 = (1 - ray.O.z) * ray.rD.z;
		tmin = tinybvh_max( tmin, tinybvh_min( tz1, tz2 ) );
		tmax = tinybvh_min( tmax, tinybvh_max( tz1, tz2 ) );
		if (tmax < tmin || tmin > ray.hit.t || tmax < 0) return false; else t = tmin;
	}
	// setup amanatides & woo - assume object size is 1x1x1, from (0,0,0) to (1,1,1)
	constexpr float cellSize = 1.0f / topGridDim;
	const float eps = NudgeScale( ray.O ) * (1.0f / (brickDim * groupDim));	// voxel units -> top-cell units
	const bvhvec3 nudge( (float)step.x * eps, (float)step.y * eps, (float)step.z * eps );
	const bvhvec3 posInGrid = (ray.O + ray.D * t) * (float)topGridDim + nudge;
	const bvhvec3 gridPlanes = (bvhvec3( ceilf( posInGrid.x ), ceilf( posInGrid.y ), ceilf( posInGrid.z ) ) - Dsign) * cellSize;
	const bvhint3 P(
		tinybvh_clamp( (int)posInGrid.x, 0, topGridDim - 1 ),
		tinybvh_clamp( (int)posInGrid.y, 0, topGridDim - 1 ),
		tinybvh_clamp( (int)posInGrid.z, 0, topGridDim - 1 )
	);
	state.X = P.x, state.Y = P.y, state.Z = P.z;
	state.tmax = (gridPlanes - ray.O) * ray.rD;
	tdelta = bvhvec3( (float)step.x, (float)step.y, (float)step.z ) * cellSize * ray.rD;
	// proceed with traversal
	return true;
}

bvhvec3 VoxelSet::GetNormal( const Ray& ray ) const
{
	const bvhvec3 I1 = (ray.O + ray.hit.t * ray.D) * (float)objectDim; // our object is (1,1,1) in object space, so this scales each voxel to (1,1,1)
	const bvhvec3 fG( I1.x - floorf( I1.x ), I1.y - floorf( I1.y ), I1.z - floorf( I1.z ) );
	const bvhvec3 d = tinybvh_min( fG, 1.0f - fG );
	const float mind = tinybvh_min( tinybvh_min( d.x, d.y ), d.z );
	if (mind == d.x) return bvhvec3( ray.D.x > 0 ? -1.0f : 1.0f, 0, 0 );
	else if (mind == d.y) return bvhvec3( 0, ray.D.y > 0 ? -1.0f : 1.0f, 0 );
	else return bvhvec3( 0, 0, ray.D.z > 0 ? -1.0f : 1.0f );
}

int32_t VoxelSet::Intersect( Ray& ray ) const
{
	// setup Amanatides & Woo grid traversal
	ALIGNED( 64 ) DDAState l1_, l2_;
	uint32_t xsign, ysign, zsign;
	memcpy( &xsign, &ray.D.x, sizeof( xsign ) );
	memcpy( &ysign, &ray.D.y, sizeof( xsign ) );
	memcpy( &zsign, &ray.D.z, sizeof( xsign ) );
	xsign >>= 31, ysign >>= 31, zsign >>= 31;
	const bvhvec3 Dsign = bvhvec3( (float)xsign, (float)ysign, (float)zsign );
	const bvhint3 step( 1 - (int)xsign * 2, 1 - (int)ysign * 2, 1 - (int)zsign * 2 );
	const float eps = NudgeScale( ray.O );	// voxel units; scaled down per level below
	const bvhvec3 nudge( (float)step.x * eps, (float)step.y * eps, (float)step.z * eps );
	bvhvec3 tdelta;
	float t = 0;
	if (!Setup3DDDA( ray, Dsign, l1_, step, tdelta, t )) return 0;
	const bvhvec3 l2tdelta = tdelta * (1.0f / groupDim);
	const bvhvec3 l3tdelta = l2tdelta * (1.0f / brickDim);
	uint32_t* gridBase = 0;
	int32_t steps = 0;
	// start stepping:
	while (t < ray.hit.t)	// a voxel beyond the current hit distance cannot win
	{
		const uint32_t tidx = l1_.X + l1_.Y * topGridDim + l1_.Z * topGridDim * topGridDim;
		const uint32_t cell = topGrid[tidx >> 5] & (1 << (tidx & 31));
		if (cell)
		{
			// setup midlevel traversal
			const bvhvec3 posInGrid = (ray.O + t * ray.D) * (float)gridDim + nudge * (1.0f / brickDim);
			const bvhvec3 gridPlanes = (bvhvec3( ceilf( posInGrid.x ), ceilf( posInGrid.y ), ceilf( posInGrid.z ) ) - Dsign) * (1.0f / gridDim);
			l2_.X = tinybvh_clamp( (int)posInGrid.x, l1_.X * groupDim, l1_.X * groupDim + (groupDim - 1) );
			l2_.Y = tinybvh_clamp( (int)posInGrid.y, l1_.Y * groupDim, l1_.Y * groupDim + (groupDim - 1) );
			l2_.Z = tinybvh_clamp( (int)posInGrid.z, l1_.Z * groupDim, l1_.Z * groupDim + (groupDim - 1) );
			l2_.tmax = (gridPlanes - ray.O) * ray.rD;
			gridBase = grid + ((l2_.X + l2_.Y * gridDim + l2_.Z * gridDim * gridDim) & superMask);
			l2_.X &= groupDim - 1, l2_.Y &= groupDim - 1, l2_.Z &= groupDim - 1;
			// step through midlevel cells
			while (1)
			{
				const uint32_t brickCell = gridBase[l2_.X + l2_.Y * gridDim + l2_.Z * gridDim * gridDim];
				if (brickCell)
				{
					// setup 3DDDA for brick traversal
					uint32_t* brickData = brick + brickCell * brickSize;
					const bvhvec3 posInBrick = (ray.O + t * ray.D) * (float)objectDim + nudge;
					uint32_t X = tinybvh_clamp( (int)posInBrick.x - (l2_.X + l1_.X * groupDim) * brickDim, 0, brickDim - 1 );
					uint32_t Y = tinybvh_clamp( (int)posInBrick.y - (l2_.Y + l1_.Y * groupDim) * brickDim, 0, brickDim - 1 );
					uint32_t Z = tinybvh_clamp( (int)posInBrick.z - (l2_.Z + l1_.Z * groupDim) * brickDim, 0, brickDim - 1 );
					const bvhvec3 brickPlanes = (bvhvec3( ceilf( posInBrick.x ), ceilf( posInBrick.y ), ceilf( posInBrick.z ) ) - Dsign) * (1.0f / objectDim);
					bvhvec3 tmax = (brickPlanes - ray.O) * ray.rD;
					// step through brick
					while (1)
					{
						steps++;
						const uint32_t v = brickData[X + Y * brickDim + Z * brickDim * brickDim];
						if (v)
						{
							// traversal is front-to-back, so no closer voxel remains
							if (t >= ray.hit.t) return steps;
							ray.hit.t = t;
							ray.SetHitPrim( v );
							return steps;
						}
						if (tmax.x < tmax.y)
						{
							if (tmax.x < tmax.z)
							{
								if ((X += step.x) >= brickDim) break;
								t = tmax.x, tmax.x += l3tdelta.x;
							}
							else
							{
								if ((Z += step.z) >= brickDim) break;
								t = tmax.z, tmax.z += l3tdelta.z;
							}
						}
						else
						{
							if (tmax.y < tmax.z)
							{
								if ((Y += step.y) >= brickDim) break;
								t = tmax.y, tmax.y += l3tdelta.y;
							}
							else
							{
								if ((Z += step.z) >= brickDim) break;
								t = tmax.z, tmax.z += l3tdelta.z;
							}
						}
					}
				}
				if (l2_.tmax.x < l2_.tmax.y)
				{
					if (l2_.tmax.x < l2_.tmax.z)
					{
						if ((l2_.X += step.x) >= groupDim) break;
						t = l2_.tmax.x, l2_.tmax.x += l2tdelta.x;
					}
					else
					{
						if ((l2_.Z += step.z) >= groupDim) break;
						t = l2_.tmax.z, l2_.tmax.z += l2tdelta.z;
					}
				}
				else
				{
					if (l2_.tmax.y < l2_.tmax.z)
					{
						if ((l2_.Y += step.y) >= groupDim) break;
						t = l2_.tmax.y, l2_.tmax.y += l2tdelta.y;
					}
					else
					{
						if ((l2_.Z += step.z) >= groupDim) break;
						t = l2_.tmax.z, l2_.tmax.z += l2tdelta.z;
					}
				}
			}
		}
		if (l1_.tmax.x < l1_.tmax.y)
		{
			if (l1_.tmax.x < l1_.tmax.z)
			{
				if ((l1_.X += step.x) >= topGridDim) break;
				t = l1_.tmax.x, l1_.tmax.x += tdelta.x;
			}
			else
			{
				if ((l1_.Z += step.z) >= topGridDim) break;
				t = l1_.tmax.z, l1_.tmax.z += tdelta.z;
			}
		}
		else
		{
			if (l1_.tmax.y < l1_.tmax.z)
			{
				if ((l1_.Y += step.y) >= topGridDim) break;
				t = l1_.tmax.y, l1_.tmax.y += tdelta.y;
			}
			else
			{
				if ((l1_.Z += step.z) >= topGridDim) break;
				t = l1_.tmax.z, l1_.tmax.z += tdelta.z;
			}
		}
	}
	return 0;
}

bool VoxelSet::IsOccluded( const Ray& ray ) const
{
	// setup Amanatides & Woo grid traversal
	ALIGNED( 64 ) DDAState l1_, l2_;
	const uint32_t xsign = tinybvh_as_uint( ray.D.x ) >> 31;
	const uint32_t ysign = tinybvh_as_uint( ray.D.y ) >> 31;
	const uint32_t zsign = tinybvh_as_uint( ray.D.z ) >> 31;
	const bvhvec3 Dsign = bvhvec3( (float)xsign, (float)ysign, (float)zsign );
	const bvhint3 step( 1 - (int)xsign * 2, 1 - (int)ysign * 2, 1 - (int)zsign * 2 );
	const float eps = NudgeScale( ray.O );	// voxel units; scaled down per level below
	const bvhvec3 nudge( (float)step.x * eps, (float)step.y * eps, (float)step.z * eps );
	bvhvec3 tdelta;
	float t = 0;
	if (!Setup3DDDA( ray, Dsign, l1_, step, tdelta, t )) return false;
	const bvhvec3 l2tdelta = tdelta * (1.0f / groupDim);
	const bvhvec3 l3tdelta = l2tdelta * (1.0f / brickDim);
	uint32_t* gridBase = 0;
	// start stepping:
	while (t < ray.hit.t)
	{
		const uint32_t tidx = l1_.X + l1_.Y * topGridDim + l1_.Z * topGridDim * topGridDim;
		const uint32_t cell = topGrid[tidx >> 5] & (1 << (tidx & 31));
		if (cell)
		{
			// setup midlevel traversal
			const bvhvec3 posInGrid = (ray.O + t * ray.D) * (float)gridDim + nudge * (1.0f / brickDim);
			const bvhvec3 gridPlanes = (bvhvec3( ceilf( posInGrid.x ), ceilf( posInGrid.y ), ceilf( posInGrid.z ) ) - Dsign) * (1.0f / gridDim);
			l2_.X = tinybvh_clamp( (int)posInGrid.x, l1_.X * groupDim, l1_.X * groupDim + (groupDim - 1) );
			l2_.Y = tinybvh_clamp( (int)posInGrid.y, l1_.Y * groupDim, l1_.Y * groupDim + (groupDim - 1) );
			l2_.Z = tinybvh_clamp( (int)posInGrid.z, l1_.Z * groupDim, l1_.Z * groupDim + (groupDim - 1) );
			l2_.tmax = (gridPlanes - ray.O) * ray.rD;
			gridBase = grid + ((l2_.X + l2_.Y * gridDim + l2_.Z * gridDim * gridDim) & superMask);
			l2_.X &= groupDim - 1, l2_.Y &= groupDim - 1, l2_.Z &= groupDim - 1;
			// step through midlevel cells
			while (1)
			{
				const uint32_t brickCell = gridBase[l2_.X + l2_.Y * gridDim + l2_.Z * gridDim * gridDim];
				if (brickCell)
				{
					// setup 3DDDA for brick traversal
					uint32_t* brickData = brick + brickCell * brickSize;
					const bvhvec3 posInBrick = (ray.O + t * ray.D) * (float)objectDim + nudge;
					uint32_t X = tinybvh_clamp( (int)posInBrick.x - (l2_.X + l1_.X * groupDim) * brickDim, 0u, brickDim - 1 );
					uint32_t Y = tinybvh_clamp( (int)posInBrick.y - (l2_.Y + l1_.Y * groupDim) * brickDim, 0u, brickDim - 1 );
					uint32_t Z = tinybvh_clamp( (int)posInBrick.z - (l2_.Z + l1_.Z * groupDim) * brickDim, 0u, brickDim - 1 );
					const bvhvec3 brickPlanes = (bvhvec3( ceilf( posInBrick.x ), ceilf( posInBrick.y ), ceilf( posInBrick.z ) ) - Dsign) * (1.0f / objectDim);
					bvhvec3 tmax = (brickPlanes - ray.O) * ray.rD;
					// step through brick
					while (1)
					{
						const uint32_t v = brickData[X + Y * brickDim + Z * brickDim * brickDim];
						if (v) return t < ray.hit.t;
						if (tmax.x < tmax.y)
						{
							if (tmax.x < tmax.z)
							{
								if ((X += step.x) >= brickDim) break;
								t = tmax.x, tmax.x += l3tdelta.x;
							}
							else
							{
								if ((Z += step.z) >= brickDim) break;
								t = tmax.z, tmax.z += l3tdelta.z;
							}
						}
						else
						{
							if (tmax.y < tmax.z)
							{
								if ((Y += step.y) >= brickDim) break;
								t = tmax.y, tmax.y += l3tdelta.y;
							}
							else
							{
								if ((Z += step.z) >= brickDim) break;
								t = tmax.z, tmax.z += l3tdelta.z;
							}
						}
					}
				}
				if (l2_.tmax.x < l2_.tmax.y)
				{
					if (l2_.tmax.x < l2_.tmax.z)
					{
						if ((l2_.X += step.x) >= groupDim) break;
						t = l2_.tmax.x, l2_.tmax.x += l2tdelta.x;
					}
					else
					{
						if ((l2_.Z += step.z) >= groupDim) break;
						t = l2_.tmax.z, l2_.tmax.z += l2tdelta.z;
					}
				}
				else
				{
					if (l2_.tmax.y < l2_.tmax.z)
					{
						if ((l2_.Y += step.y) >= groupDim) break;
						t = l2_.tmax.y, l2_.tmax.y += l2tdelta.y;
					}
					else
					{
						if ((l2_.Z += step.z) >= groupDim) break;
						t = l2_.tmax.z, l2_.tmax.z += l2tdelta.z;
					}
				}
			}
		}
		if (l1_.tmax.x < l1_.tmax.y)
		{
			if (l1_.tmax.x < l1_.tmax.z)
			{
				if ((l1_.X += step.x) >= topGridDim) break;
				t = l1_.tmax.x, l1_.tmax.x += tdelta.x;
			}
			else
			{
				if ((l1_.Z += step.z) >= topGridDim) break;
				t = l1_.tmax.z, l1_.tmax.z += tdelta.z;
			}
		}
		else
		{
			if (l1_.tmax.y < l1_.tmax.z)
			{
				if ((l1_.Y += step.y) >= topGridDim) break;
				t = l1_.tmax.y, l1_.tmax.y += tdelta.y;
			}
			else
			{
				if ((l1_.Z += step.z) >= topGridDim) break;
				t = l1_.tmax.z, l1_.tmax.z += tdelta.z;
			}
		}
	}
	// we shouldn't get here
	return false;
}

#endif

// Built-in std::thread pool backing the default BVHContext hooks. Define
// TINYBVH_NO_BUILTIN_POOL to leave this out, in which case builds are serial
// unless you hook your own.
#if defined ENABLE_THREADED_BUILDS && !defined TINYBVH_NO_BUILTIN_POOL

#if defined _WIN32 && defined _MSC_VER
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include "windows.h"
#endif // _WIN32 + _MSC_VER
#if defined __linux__ || defined __FreeBSD__ // for naming the worker threads
#include <pthread.h>
#ifdef __FreeBSD__
#include <pthread_np.h>
#endif
#endif // __linux__ || __FreeBSD__

// Idle workers and waiters spin this long before blocking on a condition variable.
#ifndef TINYBVH_POOL_SPIN_US
#define TINYBVH_POOL_SPIN_US 100
#endif
TINYBVH_FORCEINLINE void tinybvh_cpu_relax()
{
#if defined _MSC_VER && (defined _M_X64 || defined _M_IX86)
	_mm_pause();
#elif defined _MSC_VER && defined _M_ARM64
	__yield();
#elif (defined __GNUC__ || defined __clang__) && (defined __x86_64__ || defined __i386__)
	__builtin_ia32_pause();
#elif (defined __GNUC__ || defined __clang__) && (defined __aarch64__ || defined __arm__)
	__asm__ __volatile__( "yield" );
#else
	std::this_thread::yield();
#endif
}

// Wicked job system, condensed / modified. https://github.com/turanszkij/WickedEngine
// Removed: Thread priority, Dispatch, graceful shutdown; not needed in TinyBVH.

static thread_local int32_t tinybvh_tl_queue = -1;
class JobSystem
{
public:
	JobSystem() { Initialize(); }
	~JobSystem()
	{
		if (res.numThreads == 0) return;
		{ std::scoped_lock lock( res.sleepingMutex ); res.alive.store( false ); }
		res.sleepingCondition.notify_all();
		for (auto& thread : res.threads) if (thread.joinable()) thread.join();
		res.jobQueue.reset();
		res.threads.clear();
		res.numThreads = 0;
	}
	struct JobGroup { std::atomic<uint32_t> counter{ 0 }; };
	static const uint32_t JOB_PAYLOAD_MAX = 64; // builder payloads are <= 32B, + spawn header
	struct Job
	{
		void (*fn)(void*) = nullptr;
		JobGroup* group = nullptr;	// the fan-out this job belongs to; sized as the old padding.
		alignas(16) uint8_t payload[JOB_PAYLOAD_MAX]; // inline copy; scheduling never allocates
		TINYBVH_FORCEINLINE uint32_t execute()
		{
			fn( payload );
			return group->counter.fetch_sub( 1 );
		}
	};
	struct JobQueue
	{
		std::deque<Job> queue;
		std::mutex locker;
		// Job count, written under the lock and read without it, so that pops skip an empty
		// queue without locking it. A stale zero cannot strand a job: every push is followed
		// by a seq_cst increment of Resources::pushed, and each scan starts after an acquire
		// read of 'pushed' that a later push would change, sending the scanner round again.
		std::atomic<uint32_t> size{ 0 };
		TINYBVH_FORCEINLINE void push_back( const Job& item )
		{
			std::scoped_lock lock( locker );
			queue.push_back( item );
			size.store( (uint32_t)queue.size(), std::memory_order_relaxed );
		}
		TINYBVH_FORCEINLINE bool pop_front( Job& item )
		{
			if (size.load( std::memory_order_relaxed ) == 0) return false;
			std::scoped_lock lock( locker );
			if (queue.empty()) return false; else item = std::move( queue.front() );
			queue.pop_front();
			size.store( (uint32_t)queue.size(), std::memory_order_relaxed );
			return true;
		}
		TINYBVH_FORCEINLINE bool pop_back( Job& item )
		{
			if (size.load( std::memory_order_relaxed ) == 0) return false;
			std::scoped_lock lock( locker );
			if (queue.empty()) return false; else item = std::move( queue.back() );
			queue.pop_back();
			size.store( (uint32_t)queue.size(), std::memory_order_relaxed );
			return true;
		}
	};
	struct Resources
	{
		uint32_t numThreads = 0;
		std::vector<std::thread> threads;
		std::unique_ptr<JobQueue[]> jobQueue;
		std::atomic<uint32_t> nextQueue{ 0 };
		std::condition_variable sleepingCondition, waitingCondition;
		std::mutex sleepingMutex, waitingMutex;
		std::atomic_bool alive{ true };
		std::atomic<uint64_t> pushed{ 0 };
		std::atomic<uint32_t> sleepers{ 0 };	// workers parked on sleepingCondition
		TINYBVH_FORCEINLINE void runJob( Job& job )
		{
			if (job.execute() == 1) { std::unique_lock<std::mutex> lock( waitingMutex ); waitingCondition.notify_all(); }
		}
		// 'until' is the group the caller is blocked on, or null for a worker that is
		// simply looking for something to do.
		void work( uint32_t victim, const JobGroup* until )
		{
			Job job;
			// Bounded, not just >= 0: a pool can in principle be torn down and rebuilt
			// with fewer threads, and a stale id must never index the queue array.
			const int32_t self = tinybvh_tl_queue < (int32_t)numThreads ? tinybvh_tl_queue : -1;
			for (;;)
			{
				// Read directly rather than via IsBusy: that is a member of the enclosing
				// class, declared further down, and JobGroup is right here.
				if (until && until->counter.load( std::memory_order_acquire ) == 0) return;
				// Own queue first, newest job first. A job run here may push children of
				// its own, so this is re-checked after every job rather than drained once.
				if (self >= 0 && jobQueue[self].pop_back( job )) { runJob( job ); continue; }
				// Nothing of our own left: steal, oldest job first, rotating the victim so
				// thieves do not all converge on the same queue.
				bool stole = false;
				for (uint32_t i = 0; i < numThreads; ++i)
				{
					const uint32_t v = (victim + i) % numThreads;
					if ((int32_t)v == self) continue; // already drained above
					if (!jobQueue[v].pop_front( job )) continue;
					victim = v + 1, stole = true;
					runJob( job );
					break;
				}
				if (!stole) return; // every queue was empty when we looked at it
			}
		}
		// Wake a parked worker, if there is one. The mutex is only taken when somebody is
		// actually asleep, which keeps it off the push path of a busy build.
		TINYBVH_FORCEINLINE void wake( bool all )
		{
			if (sleepers.load() == 0) return;
			std::scoped_lock lock( sleepingMutex );
			if (all) sleepingCondition.notify_all(); else sleepingCondition.notify_one();
		}
		// Poll 'done' for up to TINYBVH_POOL_SPIN_US; true as soon as it holds, false when
		// the time runs out. Every 64 polls the clock is read and the core is offered to
		// other runnable threads, so an oversubscribed machine is not starved by a spinner.
		template <class Done> static bool spinUntil( const Done& done )
		{
		#if TINYBVH_POOL_SPIN_US > 0
			const auto deadline = std::chrono::steady_clock::now() + std::chrono::microseconds( TINYBVH_POOL_SPIN_US );
			for (uint32_t i = 1;; i++)
			{
				if (done()) return true;
				if (i & 63) { tinybvh_cpu_relax(); continue; }
				if (std::chrono::steady_clock::now() >= deadline) return done();
				std::this_thread::yield();
			}
		#else
			return done();
		#endif
		}
	} res;
	void Initialize()
	{
		const uint32_t hw = (uint32_t)std::thread::hardware_concurrency();
		res.numThreads = hw > 2 ? hw - 1 : 1;
		res.jobQueue.reset( new JobQueue[res.numThreads] );
		res.threads.reserve( res.numThreads );
		Resources& r = res;
		for (uint32_t threadID = 0; threadID < res.numThreads; threadID++)
		{
			std::thread& worker = res.threads.emplace_back( [threadID, &r]
			{
				tinybvh_tl_queue = (int32_t)threadID;	// this worker's own queue
				uint64_t seen = r.pushed.load();
				for (;;)
				{
					r.work( threadID, nullptr );
					// Spin before parking; a push or shutdown seen here skips the mutex and
					// condition variable entirely.
					if (Resources::spinUntil( [&r, seen] { return !r.alive.load() || r.pushed.load() != seen; } ))
					{
						if (!r.alive.load()) break;
						seen = r.pushed.load();
						continue;
					}
					// Announce that we are about to park *before* re-reading 'pushed'.
					// Execute() writes 'pushed' and then reads 'sleepers'; we write
					// 'sleepers' and then read 'pushed'.
					r.sleepers.fetch_add( 1 );
					bool quit;
					{
						std::unique_lock<std::mutex> lock( r.sleepingMutex );
						if (r.alive.load())
							r.sleepingCondition.wait( lock, [&r, seen] { return !r.alive.load() || r.pushed.load() != seen; } );
						quit = !r.alive.load();
					}
					r.sleepers.fetch_sub( 1 );
					if (quit) break;
					seen = r.pushed.load();
				}
			} );
			auto handle = worker.native_handle();
			(void)handle;
		#if defined _WIN32 && defined _MSC_VER // TODO: get this working with gcc.
			// windows-specific thread setup
			SetThreadPriority( handle, 0 /* THREAD_PRIORITY_NORMAL */ );
			SetThreadDescription( handle, L"tinybvh::build" );
		#elif defined __linux__
			// linux-specific thread setup; the name is capped at 15 chars plus a zero,
			// and pthread_setname_np fails outright if it does not fit, so bound the id.
			char threadName[16];
			snprintf( threadName, sizeof( threadName ), "tinybvh_%u", threadID % 10000000u );
			pthread_setname_np( handle, threadName );
		#elif defined __FreeBSD__
			// freebsd names threads through a differently spelled function.
			char threadName[16];
			snprintf( threadName, sizeof( threadName ), "tinybvh_%u", threadID % 10000000u );
			pthread_set_name_np( handle, threadName );
		#endif
		}
	}
	// 'local' selects where the job goes, and the two callers want opposite things.
	void Execute( JobGroup& group, void (*fn)(void*), const void* payload, uint32_t size, bool local )
	{
		assert( size <= JOB_PAYLOAD_MAX );
		group.counter.fetch_add( 1 );
		Job job;
		job.fn = fn, job.group = &group;
		memcpy( job.payload, payload, size );
		const int32_t self = tinybvh_tl_queue;
		const bool own = local && self >= 0 && self < (int32_t)res.numThreads;
		const uint32_t q = own ? (uint32_t)self : (res.nextQueue.fetch_add( 1 ) % res.numThreads);
		res.jobQueue[q].push_back( job );
		res.pushed.fetch_add( 1 );
		res.wake( false );
	}
	void Wait( JobGroup& group )
	{
		while (IsBusy( group ))
		{
			res.wake( true ); // wake any sleeping threads
			const uint64_t seen = res.pushed.load();
			res.work( res.nextQueue.fetch_add( 1 ) % res.numThreads, &group );
			if (!IsBusy( group )) break;
			// Spin before blocking: the group's last jobs usually finish within microseconds,
			// and a new push means there may be work to help with; both are cheaper to catch
			// spinning than through waitingCondition.
			if (Resources::spinUntil( [&] { return !IsBusy( group ) || res.pushed.load() != seen; } )) continue;
			std::unique_lock<std::mutex> lock( res.waitingMutex );
			if (IsBusy( group ))
				res.waitingCondition.wait( lock, [&group] { return group.counter.load( std::memory_order_relaxed ) == 0; } );
		}
	}
	static bool IsBusy( const JobGroup& group ) { return group.counter.load( std::memory_order_acquire ) > 0; }
};

static std::atomic<JobSystem*> tinybvh_poolPtr{ nullptr };
static std::mutex tinybvh_poolMutex;
static JobSystem& tinybvh_pool()
{
	JobSystem* p = tinybvh_poolPtr.load( std::memory_order_acquire );
	if (p) return *p;
	std::scoped_lock lock( tinybvh_poolMutex );
	p = tinybvh_poolPtr.load( std::memory_order_relaxed );
	if (!p) tinybvh_poolPtr.store( p = new JobSystem(), std::memory_order_release );
	return *p;
}
void tinybvh_shutdown_builtin_pool()
{
	std::scoped_lock lock( tinybvh_poolMutex );
	delete tinybvh_poolPtr.exchange( nullptr, std::memory_order_acq_rel ); // joins the workers
}
struct PoolAtExit { ~PoolAtExit() { tinybvh_shutdown_builtin_pool(); } };
static PoolAtExit tinybvh_poolAtExit;

static thread_local JobSystem::JobGroup* tinybvh_tl_group = nullptr;
static JobSystem::JobGroup& tinybvh_build_group()
{
	static thread_local JobSystem::JobGroup hostGroup;	// used when we are the host
	return tinybvh_tl_group ? *tinybvh_tl_group : hostGroup;
}

struct BVHSpawnEnvelope { JobSystem::JobGroup* group; void (*fn)(void*); };
static void tinybvh_spawn_task( void* blob )
{
	BVHSpawnEnvelope* e = (BVHSpawnEnvelope*)blob;
	JobSystem::JobGroup* prev = tinybvh_tl_group;
	tinybvh_tl_group = e->group;	// nested spawns and barriers join this build
	e->fn( (uint8_t*)blob + sizeof( BVHSpawnEnvelope ) );
	tinybvh_tl_group = prev;
}
void tinybvh_builtin_spawn( void (*fn)(void*), const void* payload, uint32_t payloadSize, void* )
{
	JobSystem::JobGroup& group = tinybvh_build_group();
	alignas(16) uint8_t blob[JobSystem::JOB_PAYLOAD_MAX];
	BVHSpawnEnvelope* e = (BVHSpawnEnvelope*)blob;
	e->group = &group, e->fn = fn;
	memcpy( blob + sizeof( BVHSpawnEnvelope ), payload, payloadSize );
	// recursive work: keep it on this thread's own queue.
	tinybvh_pool().Execute( group, &tinybvh_spawn_task, blob, sizeof( BVHSpawnEnvelope ) + payloadSize, true );
}

void tinybvh_builtin_barrier( void* ) { tinybvh_pool().Wait( tinybvh_build_group() ); }

struct BVHParallelForArgs { void (*fn)(uint32_t, void*); uint32_t index; void* payload; };
static void tinybvh_parallel_for_task( void* payload )
{
	BVHParallelForArgs* a = (BVHParallelForArgs*)payload;
	a->fn( a->index, a->payload );
}
void tinybvh_builtin_parallel_for( uint32_t n, void (*fn)(uint32_t, void*), void* payload, void* )
{
	if (n == 0) return;
	JobSystem& jobs = tinybvh_pool();
	JobSystem::JobGroup group;
	for (uint32_t i = 0; i < n; i++)
	{
		BVHParallelForArgs a = { fn, i, payload };
		// flat fan-out: spread it across the queues, not onto ours.
		jobs.Execute( group, &tinybvh_parallel_for_task, &a, sizeof( a ), false );
	}
	jobs.Wait( group );
}

#endif

} // namespace tinybvh

#ifdef _MSC_VER
#pragma warning ( pop )
#endif

#endif // TINY_BVH_BASE_H_IMPL
#endif // TINYBVH_IMPLEMENTATION
