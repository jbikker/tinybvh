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
#pragma warning ( disable: 4459 /* a name here hides a global of the including file */ )
#pragma warning ( disable: 4723 /* potential divide by 0: tinybvh_safercp tests first */ )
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
	bvhvec4slice( const bvhvec4* data, uint64_t count, uint32_t stride = sizeof( bvhvec4 ) ); // count: 64-bit index layouts pass theirs; 32 bits are kept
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
	if (!(fabsf( x ) >= 1 / BVH_RCP_FAR)) return copysignf( BVH_RCP_FAR, x );
	return 1 / x;
}
TINYBVH_FORCEINLINE double tinybvh_safercp( const double x )
{
	if (!(fabs( x ) >= 1 / BVH_DBL_RCP_FAR)) return copysign( BVH_DBL_RCP_FAR, x );
	return 1 / x;
}
TINYBVH_FORCEINLINE bvhvec3 tinybvh_safercp( const bvhvec3 a ) { return bvhvec3( tinybvh_safercp( a.x ), tinybvh_safercp( a.y ), tinybvh_safercp( a.z ) ); }
TINYBVH_FORCEINLINE bvhvec3 tinybvh_rcp( const bvhvec3 a ) { return tinybvh_safercp( a ); }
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
// Between bvhvec3 and bvhvec4: the xyz part of a vertex, and a vertex from xyz and w. TinyBVH converts with these,
// so custom types need no constructors between the two.
#ifndef TINYBVH_USE_CUSTOM_VECTOR_TYPES
TINYBVH_FORCEINLINE bvhvec3 tinybvh_xyz( const bvhvec4& a ) { return bvhvec3( a ); } // the default types' own conversions:
TINYBVH_FORCEINLINE bvhvec4 tinybvh_xyzw( const bvhvec3& a, const float w ) { return bvhvec4( a, w ); } // unchanged code
#else
TINYBVH_FORCEINLINE bvhvec3 tinybvh_xyz( const bvhvec4& a ) { return bvhvec3( a.x, a.y, a.z ); }
TINYBVH_FORCEINLINE bvhvec4 tinybvh_xyzw( const bvhvec3& a, const float w ) { return bvhvec4( a.x, a.y, a.z, w ); }
#endif
TINYBVH_FORCEINLINE bvhvec3 tinybvh_xyz( const bvhvec3& a ) { return a; }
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
TINYBVH_FORCEINLINE bvhdbl3 tinybvh_xyz( const bvhdbl3& a ) { return a; }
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

// A copy of 'ray' in the frame of a tree built with settings.autoOrient; a rotation keeps t, u and v.
template <typename R, typename M> inline R tinybvh_rotated_ray( const R& ray, const M& orientation )
{
	R r = ray;
	r.O = tinybvh_transform_vector( ray.O, orientation ), r.D = tinybvh_transform_vector( ray.D, orientation );
	r.rD = tinybvh_rcp( r.D );
	return r;
}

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
#define PER_OCTANT_FILTER template <bool posX, bool posY, bool posZ, bool FILTER>
#define PER_OCTANT_FILTER_DECL template <bool posX, bool posY, bool posZ, bool FILTER = false>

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

// Ray flags, in the upper 16 bits of Ray::mask. A front face is counterclockwise seen from the ray
// origin: N = cross( v1 - v0, v2 - v0 ) points toward it. Supported by BVH, BVH4_CPU and BVH8_CPU.
#define RAY_FLAG_CULL_BACK	0x10000		// skip triangles whose front faces away from the ray origin
#define RAY_FLAG_CULL_FRONT	0x20000		// skip triangles whose front faces the ray origin
#define RAY_FLAG_OPAQUE		0x40000		// do not call the filter hook
#define RAY_FLAG_FIRST_HIT	0x80000		// Intersect: stop at the first accepted hit, not the nearest

TEMPLATED struct ALIGNED( 64 ) Ray
{
	// Basic ray class. Note: For single blas traversal it is expected that Ray::rD is
	// properly initialized. For tlas/blas traversal this is typically updated for each blas.
	using Vec3 = typename bvh_traits<Float>::vec3;
	Ray() = default;
	Ray( Vec3 origin, Vec3 direction, Float t = bvh_far<Float>, uint32_t rayMask = RAY_MASK_INTERSECT_ALL, float rayTime = 0, uint32_t rayFlags = 0 )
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
		mask = (rayMask & RAY_MASK_INTERSECT_ALL) | (rayFlags & ~(uint32_t)RAY_MASK_INTERSECT_ALL);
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
	BONSAI_TOP_BINNED = 0,			// the binned SIMD builder: fast, and the default
	BONSAI_TOP_FULLSWEEP,			// a full sweep: in tests usually the better top tree
	BONSAI_TOP_HPLOC,				// H-PLOC: sometimes the better one, and then by a margin
	BONSAI_TOP_CHEAPEST				// all three, keeping the lowest SAH: better trees, slower builds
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
	// BVH triangle builds only: build in the rotation about x, y or z that tightens the boxes most, when that
	// gains enough; see BVH::orientation. BVH_GPU, BVH4_GPU, BVH8_CWBVH, BVH4_CPU, BVH8_CPU and BVH12_NVIDIA_HW
	// carry it too; other layouts ignore it.
	bool autoOrient = false;
#ifdef ENABLE_THREADED_BUILDS
	bool enableThreading = true;	// default to threaded builds.
#else
	bool enableThreading = false;	// build the BVH on the calling thread.
#endif
	bool discardIntermediates = false; // do not keep original BVH after conversion.
	bool minimizeMemUse = true;		// size intermediate data exactly, at a small cost in build time.
	bool simdBounds = true;			// builds over boxes (BuildAABB, custom AABBs, TLAS, BVH_Hair) on the SIMD binned builder, if available.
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
	LAYOUT_BVH12_NVIDIA_HW,
	LAYOUT_HAIR,
	LAYOUT_DISPLACED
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
	bool hasHoles = false;			// threaded builds and MergeLeafs produce BVHs with unused nodes.
	bool orderedNodes = true;		// depth-first: children follow their parents, subtree prims are contiguous. Not after Bonsai.
	bool bvhOverAabbs = false;		// a BVH over AABBs is useful for e.g. TLAS traversal.
	bool bvhOverIndices = false;	// a BVH over indices cannot translate primitive index to vertex index.
	Index leafsSplit = 0;			// leaves are known to hold at most this many primitives; 0 means unknown.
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
	// Filter hook (BVH, BVH4_CPU, BVH8_CPU): called for each candidate triangle hit with t below the
	// closest accepted hit, after culling and the opacity map; true accepts the hit. Calls come in no
	// set order, possibly more than once per triangle, and concurrently under the batch calls. The
	// ray is in the tree's space; ray.hit.auxData is free for per-ray data. A layout converted from
	// another does not take its hook.
	bool (*filter)(const Ray& ray, const Index prim, const Float t, const Float u, const Float v, void* userData) = 0;
	void* filterData = 0;			// passed to the hook as userData
	// Hook or ray flags: the traversal takes the kernel variant that handles them.
	bool UsesFilter( const Ray& ray ) const { return filter != 0 || (ray.mask & ~(uint32_t)RAY_MASK_INTERSECT_ALL) != 0; }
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
	// Cache files of the wide and GPU layouts: header, triCount, the object's image, its data blocks.
	template <class T> bool SaveCache( const char* fileName, const T& self, const void* a, const size_t aBytes, const void* b = 0, const size_t bBytes = 0,
		const void* c = 0, const size_t cBytes = 0 ) const;
	template <class S, class T> bool LoadCache( S& s, T& self, const Index expectedTris );
	template <class S, class B> void ReadCacheBlock( S& s, B*& block, const size_t bytes ) const { block = (B*)AlignedAlloc( bytes ); s.read( (char*)block, bytes ); }
	template <class T, class M, class F> static void LoadLayout( const char* fileName, const BVHContext& ctx, T& result, M& m, const F& convert );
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
	void PassSettingsTo( BVHBase& dst ) const { dst.context = context, dst.settings = settings, dst.settings.autoOrient = false, dst.c_int = c_int, dst.c_trav = c_trav; }
	~BVHBase() {}
	TINYBVH_FORCEINLINE bool TriHit( const Ray& ray, const Slice& verts, const Index i0, const Index i1, const Index i2, Float& tHit, Float& uHit, Float& vHit ) const;
	TINYBVH_FORCEINLINE void IntersectTri( Ray& ray, const Index idx, const Slice& verts, const Index i0, const Index i1, const Index i2 ) const;
	TINYBVH_FORCEINLINE bool TriOccludes( const Ray& ray, const Slice& verts, const Index triIdx, const Index i0, const Index i1, const Index i2 ) const;
	// The same three tests on given vertices (Vertex or Vec3); BVH_Motion interpolates them first.
	template <typename V> TINYBVH_FORCEINLINE bool TriHit( const Ray& ray, const V& v0, const V& v1, const V& v2, Float& tHit, Float& uHit, Float& vHit ) const;
	template <typename V> TINYBVH_FORCEINLINE void IntersectTri( Ray& ray, const Index triIdx, const V& v0, const V& v1, const V& v2 ) const;
	template <typename V> TINYBVH_FORCEINLINE bool TriOccludes( const Ray& ray, const Index triIdx, const V& v0, const V& v1, const V& v2 ) const;
	// TriOccludes and IntersectTri with ray flags and the filter hook; true for an accepted hit.
	template <typename V> TINYBVH_FORCEINLINE bool TriAccepted( const Ray& ray, const Index triIdx, const V& v0, const V& v1, const V& v2, Float& t, Float& u, Float& v ) const;
	template <typename V> TINYBVH_FORCEINLINE bool IntersectTriFiltered( Ray& ray, const Index triIdx, const V& v0, const V& v1, const V& v2 ) const;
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
	using typename Base::Intersection;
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
	using Base::filter;
	using Base::filterData;
	using Base::UsesFilter;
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
	using Base::TriAccepted;
	using Base::IntersectTriFiltered;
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
		// Traditional 32-byte BVH node layout, as proposed by Ingo Wald.
		// When aligned to a cache line boundary, two of these fit together.
		Vec3 aabbMin; Index leftFirst; // 16 bytes (only if Float is 32bit)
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
	// Intersect / IsOccluded for every ray of an array, over the BVHContext's parallel_for; maxThreads 0: all threads.
	void IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads = 0 ) const;
	void IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads = 0 ) const;
	// Primitives touching a sphere, a box or a capsule (segment p0-p1, radius r); touching counts, world space for an
	// oriented tree; triangle BLASes. The bool forms stop at the first. The others return the count and write the first
	// 'capacity' primitive indices; after spatial splits or presplitting a count above capacity is an upper bound,
	// and the entries past the count may be overwritten.
	bool OverlapSphere( const Vec3& pos, const Float r ) const;
	bool OverlapAABB( const Vec3& bmin, const Vec3& bmax ) const;
	bool OverlapCapsule( const Vec3& p0, const Vec3& p1, const Float r ) const;
	Index OverlapSphere( const Vec3& pos, const Float r, Index* prims, const Index capacity ) const;
	Index OverlapAABB( const Vec3& bmin, const Vec3& bmax, Index* prims, const Index capacity ) const;
	Index OverlapCapsule( const Vec3& p0, const Vec3& p1, const Float r, Index* prims, const Index capacity ) const;
	// The point on any primitive nearest to p, <= maxDist: hit.t the distance, hit.u and hit.v its
	// barycentrics, hit.prim the primitive.
	bool ClosestPoint( const Vec3& p, Intersection& hit, const Float maxDist = bvh_far<Float> ) const;
	// First contact of a sphere of radius r moving from ray.O along ray.D, before ray.hit.t: written
	// to ray.hit as Intersect writes a hit.
	bool SweepSphere( Ray& ray, const Float r ) const;
	bool IntersectSphere( const Vec3& pos, const Float r ) const { return OverlapSphere( pos, r ); } // old name
	bool IntersectCapsule( const Vec3& p0, const Vec3& p1, const Float r ) const { return OverlapCapsule( p0, p1, r ); } // old name
	void ConvertFrom( const BVH_Verbose& original, bool compact = true );
	void SplitLeafs( const Index maxPrims );
	void FitLeafs( const Index primCount );
	Float SAHCost( const Index nodeIdx = 0, uint32_t depth = 0 ) const;
	Float EPOCost( const Index nodeIdx = 0, uint32_t depth = 0 ) const;
	Index CollectNodes( const Index root, Index* list, const Index cap ) const;
	void Refit( const Index nodeIdx = 0 );
	void RefitAABB( const Vertex* aabbs );
	// Touching boxes of box BVHs (touching counts).
	uint64_t OverlapPairs( Index* pairs, const uint64_t capacity ) const;
	uint64_t OverlapPairs( const BVH& other, Index* pairs, const uint64_t capacity ) const;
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
	template <typename F> bool FitBottomUp( const F& fit );
	void RefitNode( BVHNode& node );
	// OverlapPairs: its output, straight into the caller's array, or on the pool through a local buffer
	// and an atomic slot counter; and its walk over node pairs.
	struct PairSink
	{
		Index* out;
		uint64_t capacity, count = 0;
		std::atomic<uint64_t>* shared;
		uint32_t n = 0;
		Index buf[2 * 256];
		PairSink( Index* o, const uint64_t cap, std::atomic<uint64_t>* s ) : out( o ), capacity( cap ), shared( s ) {}
		void Add( const Index a, const Index b )
		{
			if (!shared) { if (count < capacity) out[2 * count] = a, out[2 * count + 1] = b; count++; return; }
			buf[2 * n] = a, buf[2 * n + 1] = b;
			if (++n == 256) Flush();
		}
		void Flush()
		{
			if (!n) return;
			const uint64_t at = shared->fetch_add( n );
			if (at < capacity) memcpy( out + 2 * at, buf, (size_t)((uint64_t)n < capacity - at ? n : capacity - at) * 2 * sizeof( Index ) );
			n = 0;
		}
	};
	template <bool SELF> void PairWalk( const BVH& other, Index a, Index b, PairSink& sink ) const;
	uint64_t OverlapPairsFrom( const BVH& other, const bool self, Index* pairs, const uint64_t capacity ) const;
	// Overlap queries: each shape's node and triangle tests in the tree's frame, and the walk over the nodes that
	// touch the shape; with ANY, the walk stops at the first primitive.
	template <bool ANY> Index OverlapSphereWalk( const Vec3& pos, const Float r, Index* prims, const Index capacity ) const;
	template <bool ANY> Index OverlapAABBWalk( const Vec3& bmin, const Vec3& bmax, Index* prims, const Index capacity ) const;
	template <bool ANY> Index OverlapCapsuleWalk( const Vec3& p0, const Vec3& p1, const Float r, Index* prims, const Index capacity ) const;
	template <bool ANY, typename N, typename C, typename T> Index OverlapWalk( const N& nodeTest, const C& inside, const T& triTest, Index* prims, const Index capacity ) const;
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
	void TouchNodePool( const bool threads, const Index nodes = 0 );
	bool nodePoolFresh = false;		// set by ReserveNodes when it allocates; cleared by TouchNodePool.
	Index touchedNodes = 0;			// TouchNodePool faulted in the first this many nodes of the pool at touchedPool;
	const void* touchedPool = 0;	// a hint for Compact (don-010), which may then compact into the pool's tail.
	Float bonsaiSplitArea = bvh_far<Float>; // keepSplitting also forces nodes this large: Bonsai's prune threshold, during its mini trees.
	void SetInput( const Slice& vertices, const Index* indices, const Index prims ); // prims: triangle count
	// settings.autoOrient: pick the rotation, and build on a rotated copy of the caller's vertices.
	bool oriented = false;
	Vertex* orientedVerts = 0;		// the rotated copy, owned
	Slice sourceVerts = {};			// the caller's vertices it was made from, for Refit
	void Orient( const Slice& vertices, const Index* indices, const Index prims );
	bool BestOrientation( const Slice& vertices, const Index* indices, const Index prims, uint32_t& axis, Float& angle ) const;
	void RotateVertices( const Slice& src );
	int32_t IntersectRotated( Ray& ray ) const;
	bool IsOccludedRotated( const Ray& ray ) const;
	TINYBVH_NOINLINE int32_t IntersectFiltered( Ray& ray ) const; // out of line: Intersect stays small enough to inline
	TINYBVH_NOINLINE bool IsOccludedFiltered( const Ray& ray ) const;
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
	static uint32_t SplitFragMask( Fragment& left, Fragment& right );
	void FitLeafBounds( BVHNode& node ) const;
	void CombineLeafs( const Index primCount );
	Float SplitPriority( const Fragment& f ) const;
	Index Presplit();
	static Float GetNodeSize( const Float extent, const Float globalSize );
	void PresplitPostPass();
	inline Float SplitCostSAH( const Float rAparent, const Float Aleft, const Index Nleft, const Float Aright, const Index Nright ) const;
	inline Float NoSplitCostSAH( const Index Nparent ) const;
	Float TriArea( const Index triIdx ) const;
	Float PrimArea( const Index slot ) const;
protected:
	// FILTER: the variant with the filter hook and ray flags.
	PER_OCTANT_FILTER_DECL int32_t IntersectOctant( Ray& ray ) const;
	PER_OCTANT int32_t IntersectTLASOctant( Ray& ray ) const;
	PER_OCTANT_FILTER_DECL bool IsOccludedOctant( const Ray& ray ) const;
	PER_OCTANT bool IsOccludedTLASOctant( const Ray& ray ) const;
public:
	// WiVeC bundle traversal over the TLAS: TINYBVH_BUNDLE_RAYS rays at a time.
	int32_t IntersectBundle( Ray* rays ) const;
	int32_t IsOccludedBundle( Ray* rays, bool* occluded ) const;
	// Basic BVH data
	Slice verts = {};				// pointer to input primitive array: 3 vertices per tri.
	Index* vertIdx = 0;				// vertex indices, only used in case the BVH is built over indexed prims.
	bool ownsGeometry = false;		// set by Load when the geometry came out of the file rather than the caller.
	// settings.autoOrient: the tree, and verts, are in orientation * world space, a rotation about x, y or z.
	// The identity otherwise. Intersect, IsOccluded and the sphere and capsule queries take world space.
	Mat4 orientation;
	bool isOriented() const { return oriented; }
	bool hasMotion = false;			// TLAS: an instance or a BLAS moves; set by the TLAS build.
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
	Index* scratchPad = 0;				// scratch index buffer; parallel partition in threaded BuildSIMD.
	// data for full sweep builder
	struct SweepBounds { Vec3 bmin, bmax; }; // 24 bytes: fragment bounds, in sorted order.
	uint8_t* flag = 0;
	Index* sortedIdx[3] = { 0 };
	SweepBounds* sortedBnds[3] = { 0 };	// per-axis fragment bounds; keeps the sweeps linear.
	SweepBounds* tmpBnds = 0;			// scratch for the stable partition of sortedBnds.
	Float* SARs = 0;
	void GatherSweepBounds( uint32_t axis );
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
		// The Verbose node layout has some extra data per node: It stores left and right
		// child node indices explicitly, and stores the index of the parent node.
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
	bool acceptOriented = false;	// set by layouts that carry the BVH's orientation themselves (BVH4_CPU, BVH12_NVIDIA_HW, ..)
	MBVH& operator=( const MBVH& ) = default;
};

TEMPLATED class BVH4_CPU : public BVHBase<Float, Index>
{
public:
	using Base = BVHBase<Float, Index>;
	using typename Base::BVH;
	using Base::opmap;
	using Base::opmapN;
	using Base::filter;
	using Base::filterData;
	using Base::UsesFilter;
	using typename Base::Vec3;
	using typename Base::Vertex;
	using typename Base::Slice;
	using typename Base::Ray;
	using typename Base::BVHTriLeaf;
	using typename Base::Mat4;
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
	// Intersect / IsOccluded for every ray of an array, over the BVHContext's parallel_for; maxThreads 0: all threads.
	void IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads = 0 ) const;
	void IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads = 0 ) const;
	// Traversal kernels specialized for the ray octant; the platform headers provide these.
	PER_OCTANT int32_t IntersectOctant( Ray& ray ) const;
	PER_OCTANT bool IsOccludedOctant( const Ray& ray ) const;
	// The same with the filter hook and ray flags; a scalar version where no header has one.
	PER_OCTANT int32_t IntersectOctantFiltered( Ray& ray ) const;
	PER_OCTANT bool IsOccludedOctantFiltered( const Ray& ray ) const;
	TINYBVH_NOINLINE int32_t IntersectFiltered( Ray& ray ) const; // out of line: Intersect stays small enough to inline
	TINYBVH_NOINLINE bool IsOccludedFiltered( const Ray& ray ) const;
	// WiVeC bundle traversal: TINYBVH_BUNDLE_RAYS rays at a time, closest hit.
	int32_t IntersectBundle( Ray* rays ) const;
	int32_t IsOccludedBundle( Ray* rays, bool* occluded ) const;
	// BVH4 data
	CacheLine* bvh4Data = 0;		// Interleaved interior (128b) and leaf (320b) data.
	MBVH<4, Float, Index> bvh4;		// BVH4_CPU is created from BVH4 and uses its data.
	bool ownBVH4 = true;			// false when ConvertFrom receives an external bvh4.
	uint32_t allocatedBlocks = 0;	// node data and triangles are stored in 64-byte blocks.
	uint32_t usedBlocks = 0;		// the amount of data actually used.
	// settings.autoOrient: the tree is in orientation * world space (see BVH::orientation); queries take world space.
	Mat4 orientation;
	bool isOriented() const { return oriented; }
private:
	bool oriented = false;
	BVH4_CPU& operator=( const BVH4_CPU& ) = default;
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
		Float det;
		if (!Hit( slot, ray, tmax, t, u, v, det )) return false;
		if (opmap && !tinybvh_opmap_opaque( opmap, opmapN, primIdx[slot], tinybvh_opmap_index( u, v, opmapN ) )) return false;
		return true;
	}
	// The triangle test alone; det is positive for a front face.
	inline bool Hit( const uint32_t slot, const Ray<Float, Index>&ray, const Float tmax, Float & t, Float & u, Float & v, Float & det ) const
	{
		const Vec3 e1( e1x[slot], e1y[slot], e1z[slot] ), e2( e2x[slot], e2y[slot], e2z[slot] );
		const Vec3 h = tinybvh_cross( ray.D, e2 );
		det = tinybvh_dot( e1, h );
		if (det == 0) return false;
		const Float f = 1 / det;
		const Vec3 s = ray.O - Vec3( v0x[slot], v0y[slot], v0z[slot] );
		u = f * tinybvh_dot( s, h );
		const Vec3 q = tinybvh_cross( s, e1 );
		v = f * tinybvh_dot( ray.D, q );
		if (!(u >= 0 && v >= 0 && u + v <= 1)) return false;
		t = f * tinybvh_dot( e2, q );
		return t > 0 && t < tmax;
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
	using Base::filter;
	using Base::filterData;
	using Base::UsesFilter;
	using typename Base::Vec3;
	using typename Base::Vertex;
	using typename Base::Slice;
	using typename Base::Ray;
	using typename Base::BVHTriLeaf;
	using typename Base::Mat4;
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
	// Intersect / IsOccluded for every ray of an array, over the BVHContext's parallel_for; maxThreads 0: all threads.
	void IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads = 0 ) const;
	void IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads = 0 ) const;
	// Traversal kernels specialized for the ray octant; the platform headers provide these.
	PER_OCTANT int32_t IntersectOctant( Ray& ray ) const;
	PER_OCTANT bool IsOccludedOctant( const Ray& ray ) const;
	// The same with the filter hook and ray flags; a scalar version where no header has one.
	PER_OCTANT int32_t IntersectOctantFiltered( Ray& ray ) const;
	PER_OCTANT bool IsOccludedOctantFiltered( const Ray& ray ) const;
	TINYBVH_NOINLINE int32_t IntersectFiltered( Ray& ray ) const; // out of line: Intersect stays small enough to inline
	TINYBVH_NOINLINE bool IsOccludedFiltered( const Ray& ray ) const;
	// BVH8 data
	CacheLine* bvh8Data = 0;		// Interleaved interior (256b) and leaf (320b) data.
	MBVH<8, Float, Index> bvh8;		// BVH8_CPU is created from BVH8 and uses its data.
	bool ownBVH8 = true;			// false when ConvertFrom receives an external bvh8.
	uint32_t allocatedBlocks = 0;	// node data and triangles are stored in 64-byte blocks.
	uint32_t usedBlocks = 0;		// the amount of data actually used.
	// settings.autoOrient: the tree is in orientation * world space (see BVH::orientation); queries take world space.
	Mat4 orientation;
	bool isOriented() const { return oriented; }
private:
	bool oriented = false;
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
#define DOBB_PI 3.14159265358979f	// PI for DOBB, TODO: move to more generic place once multiple BVH require it.
#ifndef DOBB_ALPHA
#define DOBB_ALPHA 0.9f				// rotate a node if its oriented SA < alpha * AABB SA.
#endif
#ifndef DOBB_PAD
#define DOBB_PAD 4e-6f				// child boxes grow by this times the node's largest coordinate.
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
	// Proxy k-DOP axes: 3 coordinate axes, 6 edge diagonals, 4 cube-corner diagonals.
	static const bvhvec3 proxyKDopAxes[DOBB_AXIS_COUNT];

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
	float Similarity( const bvhvec3( &basis )[3], const uint32_t rotIdx ) const;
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
	using Base::IntersectTri;
	using Base::TriOccludes;
public:
	// the compressed nodes, the LUT and the k-DOP projections are single precision.
	static_assert( sizeof( Float ) == 4, "BVH_DOBB supports single precision only." );
	struct ALIGNED( 16 ) BVHNode
	{
		// 80-byte compressed 8-wide node in the CWBVH layout (Ylitie et al., 2017). The top
		// byte of childBaseIndexRotation holds the rotation of the frame the child boxes
		// are stored in; DOBB_AABB_ROTATION means world space.
		bvhvec3 nodeMinPoint;				// block 0: origin of the quantization grid,
		uint8_t exponent[3];				//          per axis: step size is 2^(exponent - 127),
		uint8_t iMask;						//          bit set: slot holds an interior child.
		uint32_t childBaseIndexRotation;	// block 1: bits 0..23: first child node, 24..31: rotation,
		uint32_t triBaseIndex;				//          first entry of this node in dobbTris,
		uint8_t meta[8];					//          per slot: child type and offset.
		uint8_t qLo[3][8];					// block 2..4: quantized child bounds, per axis and slot.
		uint8_t qHi[3][8];
		static constexpr uint8_t EXPONENT_BIAS = 127;
		static constexpr uint32_t CHILD_INDEX_BITS = 24;
		static constexpr uint32_t CHILD_INDEX_MASK = (1u << CHILD_INDEX_BITS) - 1u;
		float StepSize( const uint32_t axisIdx ) const { return ldexpf( 1.0f, (int32_t)exponent[axisIdx] - EXPONENT_BIAS ); }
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
	// Build follows settings - spatial splits and presplitting are not supported for now.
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
	// Intersect / IsOccluded for every ray of an array, over the BVHContext's parallel_for; maxThreads 0: all threads.
	void IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads = 0 ) const;
	void IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads = 0 ) const;
	TINYBVH_FORCEINLINE void IntersectDOBBTri( Ray& ray, const uint32_t dobbTriIdx ) const;
	TINYBVH_FORCEINLINE bool IsOccludedDOBBTri( const Ray& ray, const uint32_t dobbTriIdx ) const;
	// the rotation tables, built on first use.
	static const DOBB_LUT& GetLUT() { static const DOBB_LUT lut; return lut; }
	static DOBB_LUT::Mat3f GetLUTEntry( const uint32_t idx ) { return GetLUT().GetRawEntry( idx ); }
	// BVH data
	BVHNode* dobbNode = 0;				// compressed nodes. Root is always in node 0.
	bvhvec4* dobbTris = 0;				// triangle data in leaf order (in CWBVH format): e2, e1, v0 (primIdx in v0.w)
	uint32_t usedTriBlocks = 0;			// 16-byte blocks actually used in dobbTris.
	uint32_t allocatedTriBlocks = 0;	// 16-byte blocks allocated for dobbTris.
	MBVH8 bvh8;							// BVH_DOBB is created from MBVH<8> and uses its data.
	bool ownBVH8 = true;				// false when ConvertFrom receives an external bvh8.
	// BVH_DOBB specific build settings
	bool forceInternalAABB = false;		// force nodes without leaf children to be unoriented AABBs
private:
	BVH_DOBB& operator=( const BVH_DOBB& ) = default;
	void Quadify();
	void CalcKDop( const Index nodeIdx, DOBBSidebandData* sideband ) const;
	void ChildBoxes( const typename MBVH8::MBVHNode& node, const DOBBSidebandData* sideband, const uint8_t rotationIdx, bvhvec3* childMinPoint, bvhvec3* childMaxPoint ) const;
	void QuantizeNode( BVHNode& node, const bvhvec3* childMinPoint, const bvhvec3* childMaxPoint, const uint32_t childCount ) const;
	void UpdateTriangleData( const Index* totalTriIndices, const uint32_t totalTriCount );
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
	// Intersect / IsOccluded for every ray of an array, over the BVHContext's parallel_for; maxThreads 0: all threads.
	void IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads = 0 ) const;
	void IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads = 0 ) const;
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
	static void Invert( const Mat4 & T, Mat4 & iT );
	static SRT SRTAt( const SRT * keys, const Float t );
};

} // namespace impl

// Single precision, 32-bit indices: the default layouts.
using Intersection = impl::Intersection<float, uint32_t>;
using Ray = impl::Ray<float, uint32_t>;
using BVHBase = impl::BVHBase<float, uint32_t>;
using BVH = impl::BVH<float, uint32_t>;
using BVH_Verbose = impl::BVH_Verbose<float, uint32_t>;
template <int M> using MBVH = impl::MBVH<M, float, uint32_t>;
using BVH4_CPU = impl::BVH4_CPU<float, uint32_t>;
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
	// Intersect / IsOccluded for every ray of an array, over the BVHContext's parallel_for; maxThreads 0: all threads.
	void IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads = 0 ) const;
	void IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads = 0 ) const;
	// A VoxelSet can only be a BLAS in a single precision TLAS.
	TEMPLATED int32_t Intersect( impl::Ray<Float, Index>& ) const;
	TEMPLATED bool IsOccluded( const impl::Ray<Float, Index>& ) const;
	// read-only access to the three levels, e.g. for a GPU upload
	const uint32_t* GetTopGrid() const { return topGrid; } // (objectDim / 32)^3 bits
	const uint32_t* GetGrid() const { return grid; } // (objectDim / 8)^3 brick indices, 0: empty
	const uint32_t* GetBricks() const { return brick; } // 8^3 voxels per brick; brick 0 is unused
	uint32_t GetUsedBricks() const { return freeBrickPtr; } // including the unused brick 0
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

#ifdef ENABLE_HAIR_SUPPORT

// Hair: cubic Bezier curves with a radius per control point, cut into pieces whose chord error stays below
// a fraction of the local radius, under 4-wide nodes. The interface speaks of curves and pieces; the leaf
// primitive (capsules now) and the buffer layouts may change between versions. Float only, like VoxelSet;
// usable as a BLAS in a single precision TLAS. triCount is the curve count, usedNodes the node count.
class BVH_Hair : public BVHBase
{
public:
	enum Storage : uint32_t { STORE_EXPLICIT = 0, STORE_COMPACT = 1 };
	enum Primitive : uint32_t { PRIM_CAPSULES = 0 }; // PRIM_CURVES later, same interface
	struct HairSettings
	{
		float chordTolerance = 0.25f;		// maximum chord error of a piece, relative to the local radius
		uint32_t maxLeafPieces = 2;			// 1..15: larger leaves are split; below it, SAH (c_int, c_trav) decides
		Storage storage = STORE_EXPLICIT;	// explicit: capsules plus the piece table; compact: the table (and the curves); tom-011: explicit
		Primitive primitive = PRIM_CAPSULES;
	} hairSettings;
	// GPU upload layouts (may change between versions). Node: 4-wide, 112 bytes, child boxes SoA, then the
	// references: 0 for an empty slot (box at 1e30), a node index, or a leaf: bit 31 set, pieces - 1 in
	// bits 27..30, the first piece in leaf order in bits 0..26.
	// Piece, 8 bytes: uint32 curve index, uint16 t0, uint16 t1, with t = q / 32768 (bisection cuts are
	// exact); the piece table, kept for both storage forms, and the whole of compact storage (8 B per piece,
	// plus the curves). Capsule, 32 bytes: explicit storage (40 B per piece with its record), end points
	// with the radius in w; a capsule and the piece record at the same index describe the same piece.
	// Leaf test (traversal): the nearest root with t > 1e-3 * r, r the radius at the root (self-hit rule).
	struct Node { float xmin[4], xmax[4], ymin[4], ymax[4], zmin[4], zmax[4]; uint32_t child[4]; };
	struct Piece { uint32_t curve; uint16_t t0, t1; };
	struct Capsule { bvhvec4 p0, p1; };
	static_assert( sizeof( Piece ) == 8 && sizeof( Capsule ) == 32 && sizeof( Node ) == 112, "BVH_Hair: buffer layout" );
	static float PieceT( const uint16_t q ) { return (float)q * (1.0f / 32768); }
	static constexpr uint32_t LEAF_BIT = 1u << 31, MAX_PIECES = 1u << 27; // MAX_PIECES: the leaf reference's 27 bits
	static constexpr uint32_t FORMAT = 1; // first word of a saved file's data; Load refuses other values
	BVH_Hair( BVHContext ctx = {} ) { layout = LAYOUT_HAIR; context = ctx; }
	~BVH_Hair();
	BVH_Hair( const BVH_Hair& ) = delete; // owns its allocations
	BVH_Hair& operator=( const BVH_Hair& ) = delete;
	BVH_Hair( BVH_Hair&& ) noexcept;
	BVH_Hair& operator=( BVH_Hair&& ) noexcept;
	// 4 Bezier control points per curve, radius in .w (the TBHR / pbrt layout). The curves are copied. A
	// curve with a non-finite value or a radius <= 0 at a control point gets no pieces. Pieces are limited
	// to MAX_PIECES, and to PRIM_IDX_MASK + 1 (hit.prim holds the piece).
	void Build( const bvhvec4* curves, const uint32_t curveCount );
	// After Load, hairSettings are the file's. Load copies the curves again; only their count is checked.
	bool Save( const char* fileName ) const;
	bool Load( const char* fileName, const bvhvec4* curves, const uint32_t curveCount );
	// The curve evaluation that every piece end point comes from (build, and compact traversal).
	static bvhvec4 CurvePoint( const bvhvec4* bezier, const float t );
	// curve index of a piece; mask the instance bits off hit.prim first (PRIM_IDX_MASK)
	uint32_t GetCurve( const uint32_t piece ) const { return pieceTable[piece].curve; }
	uint32_t PieceCount() const { return pieceCount; }
	uint32_t PieceBytes() const { return hairSettings.storage == STORE_EXPLICIT ? (uint32_t)sizeof( Capsule ) : (uint32_t)sizeof( Piece ); }
	// read-only access for a GPU upload
	const Node* GetNodes() const { return hairNode; }
	const void* GetPieces() const { return hairSettings.storage == STORE_EXPLICIT ? (const void*)capsule : (const void*)pieceTable; }
	const Piece* GetPieceTable() const { return pieceTable; } // in leaf order; both storage forms
	const bvhvec4* GetCurves() const { return curveData; }
	// Traversal. A hit sets hit.t, hit.u (the curve parameter), hit.v = 0 and hit.prim = the piece, through
	// Ray::SetHitPrim, so a TLAS adds the instance. A piece is hit at the nearest root of its capsule (the two
	// end spheres and their tangent cone) at a distance d > 1e-3 * r along the ray, r the radius at the root;
	// exit roots count, so a ray that starts inside a piece hits it where it leaves. The 1e-3 r rule does not
	// absorb the float error of a hit point: at a distance of about 20 that error exceeds 1e-3 r, so a ray
	// spawned exactly at a hit point is often inside its own capsule and finds its exit (3-7% of pixels in
	// tom-011, on the CPU and in both GPU kernels; 16% of random secondary rays in ruben-007). Callers must offset
	// secondary origins: the hit point plus GetNormal times 1e-2 r (r: CurvePoint( curve, hit.u ).w) removed every
	// self-hit in ruben-007's test, where 1e-3 r still left 2.4%. Both storage forms give bit-identical hits.
	// Returns the number of nodes visited.
	int32_t Intersect( Ray& ray ) const;
	bool IsOccluded( const Ray& ray ) const;
	// Intersect / IsOccluded for every ray of an array, over the BVHContext's parallel_for; maxThreads 0: all threads.
	void IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads = 0 ) const;
	void IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads = 0 ) const;
	TEMPLATED int32_t Intersect( impl::Ray<Float, Index>& ) const; // TLAS dispatch: single precision rays only
	TEMPLATED bool IsOccluded( const impl::Ray<Float, Index>& ) const;
	// The leaf test of traversal on one piece (for a brute-force reference); 1 if it found a nearer hit.
	int32_t IntersectPiece( Ray& ray, const uint32_t piece ) const;
	// Unit surface normal at the hit of 'ray' (after Intersect), turned to face the ray.
	bvhvec3 GetNormal( const Ray& ray ) const;
private:
	struct HairRay; // per-ray data of the leaf test
	void PieceEnds( const uint32_t piece, bvhvec4& a, bvhvec4& b ) const;
	bool PieceHit( const HairRay& r, const uint32_t piece, const float dmax, float& d, float& u ) const;
	template <bool ANY> int32_t Traverse( Ray& ray ) const;
	static float ChordError( const bvhvec4* bezier, const float ta, const float tb );
	template <class F> static uint32_t CutCurve( const bvhvec4* bezier, const float tolerance, const F& emit );
	void MakeCapsules();
	void Release();
	Node* hairNode = 0;
	Piece* pieceTable = 0;
	Capsule* capsule = 0;
	bvhvec4* curveData = 0;
	uint32_t pieceCount = 0;
};

#endif

#ifdef ENABLE_DISPLACEMENT_SUPPORT

// Displaced triangle meshes: every triangle of an indexed base mesh carries a height map. Each base triangle is
// split r times 1-to-4; a micro-vertex is P + h D, with P and the texture coordinates interpolated over the base
// triangle, h a bilinear sample of the height map (wrapping), and D the interpolated vertex direction N_i / c_i
// (c_i: the mean of N_i . N_g over the faces that share the vertex position and normal, clamped at creaseCos), so
// neighbouring base triangles meet without cracks. Traversal finds the exact micro-triangle hits of that surface
// without storing it: a prism per base triangle (projective displacement mapping: R. Hoetzlein, "Projective
// Displacement Mapping for Ray Traced Editable Surfaces", Pacific Graphics 2025), an exact march over the
// micro-triangles near the ray's path through the prism, and a walk over a min-max mipmap of the height map that
// skips stretches where the ray stays above or below the surface (after Tevs, Ihrke and Seidel 2008).
// The height map's width and height must be powers of two (not necessarily equal); Build stops with a fatal error
// otherwise. The interface speaks of the base mesh and the height map; the internal layout may change between versions.
// Float only; usable as a BLAS in a single precision TLAS. triCount is the base triangle count.
class BVH_Displaced : public BVHBase
{
public:
	struct DisplacementSettings
	{
		uint32_t level = 0;				// r, 1..12: 4^r micro-triangles per base triangle; 0: about one texel each (mean)
		float heightScale = 1;			// height = heightOffset + heightScale * map value, along N_i / c_i
		float heightOffset = 0;
		float creaseCos = 0.08715574f;	// cos 85 degrees: N_i . N_g is clamped to at least this (0.01 .. 1)
		bool skipping = true;			// the min-max walk; false: march every micro-cell along the path (same hits)
		float bakeLimit = 2;			// Build stores every micro-vertex's height (GetMicroHeights) when that table holds at most
										// bakeLimit x the map's texel count floats; 0: never. Same hits, faster vertices.
	} displacementSettings;
	static constexpr uint32_t MAX_LEVEL = 12;
	BVH_Displaced( BVHContext ctx = {} ) { layout = LAYOUT_DISPLACED; context = ctx; }
	~BVH_Displaced();
	BVH_Displaced( const BVH_Displaced& ) = delete; // owns its allocations
	BVH_Displaced& operator=( const BVH_Displaced& ) = delete;
	BVH_Displaced( BVH_Displaced&& ) noexcept;
	BVH_Displaced& operator=( BVH_Displaced&& ) noexcept;
	// The base mesh: vertexCount positions (xyz of each bvhvec4), normals and texture coordinates, three indices
	// per triangle. The height map: width x height floats, both powers of two (else a fatal error), row 0 at v = 0,
	// texel centres at (x + 0.5) / width; texture coordinates wrap. Everything is copied. Normals are normalized; a zero normal becomes the face normal.
	void Build( const bvhvec4* positions, const bvhvec3* normals, const bvhvec2* uvs, const uint32_t vertexCount,
		const uint32_t* indices, const uint32_t triangleCount, const float* heights, const uint32_t width, const uint32_t height );
	// Traversal. A hit sets hit.t, hit.u and hit.v (barycentric coordinates b1, b2 of the hit on the base triangle,
	// at its place in the micro-triangle) and hit.prim = the base triangle, through Ray::SetHitPrim, so a TLAS adds
	// the instance. The micro-triangles are tested with the same triangle test as a BVH over them, so a tessellated
	// reference (MicroTriangle) gives the same t, up to ties at shared edges. Returns the number of nodes visited.
	int32_t Intersect( Ray& ray ) const;
	bool IsOccluded( const Ray& ray ) const;
	// Intersect / IsOccluded for every ray of an array, over the BVHContext's parallel_for; maxThreads 0: all threads.
	void IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads = 0 ) const;
	void IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads = 0 ) const;
	TEMPLATED int32_t Intersect( impl::Ray<Float, Index>& ) const; // TLAS dispatch: single precision rays only
	TEMPLATED bool IsOccluded( const impl::Ray<Float, Index>& ) const;
	// The surface as traversal sees it, for a tessellated reference or for export. With n = 2^r, micro-triangle
	// local = 2 (i n + j) is (i, j), (i + 1, j), (i, j + 1) for i + j < n, and local = 2 (i n + j) + 1 is
	// (i + 1, j), (i + 1, j + 1), (i, j + 1) for i + j < n - 1, where (i, j) is the micro-vertex at b1 = i / n,
	// b2 = j / n. Other local values are not used (MicroValid).
	void MicroTriangle( const uint32_t tri, const uint32_t local, bvhvec4& v0, bvhvec4& v1, bvhvec4& v2 ) const;
	bool MicroValid( const uint32_t local ) const;
	uint32_t Level() const { return gridLevel; }
	uint32_t MicroSlots() const { return 2 * gridN * gridN; } // local ids 0 .. MicroSlots() - 1, half of them used
	// Base triangles whose prism cannot be inverted safely (strongly bent normals against a large height range,
	// or zero area): traversal tests all their micro-triangles. Each costs 4^r triangle tests per visit.
	uint32_t DegenerateCount() const { return degenerateCount; }
	// What makes this mesh slow, after Build. degenerateFaces: as DegenerateCount(), zeroAreaFaces of them have no
	// area. fineFaces: faces whose micro-triangles cover less than a quarter texel each (in texture space): there the
	// level adds little to the map's detail. autoLevel: the level Build picks with level 0. hint: one line on the main
	// issue (a static string), or "" when there is none.
	// Base-mesh rule: rho = (the largest |height| on the face) x (the largest angle between its corner normals, in
	// radians) / (its smallest altitude, 2 area / longest edge). Faces with rho < 0.5 were never degenerate in our
	// scenes; at rho 1 .. 2 about half were. Split base triangles with a large rho, or lower heightScale.
	// Level (lisa-029): pick the level for silhouettes and shadows. For fine shading detail, shade with the height
	// map's normal instead of a higher level; on the CPU a lower level saves little time.
	struct BuildReport { uint32_t degenerateFaces, zeroAreaFaces, fineFaces, autoLevel; bool heightsBaked; const char* hint; };
	BuildReport Report() const;
	// Unit geometric normal of the micro-triangle at the hit (after Intersect), turned to face the ray.
	bvhvec3 GetNormal( const Ray& ray ) const;
	uint64_t Bytes() const; // memory held: base mesh copy, per-face data, height map and mipmap, prism BVH, baked heights
	// Per base triangle data, 88 bytes. A prism (degenerate == 0): the surface lies where the scaled normals
	// S_k = N_g + (N_k - (N_k . N_g) N_g) / max( N_k . N_g, creaseCos ) put it at offsets d in [dlo, dhi] from the
	// base triangle; lo[k] and hi[k] are corner k at dlo and at dhi, after pushing the corners P_k and the S_k
	// away from their means by 3 e (P_k - mean), e = 1.5 eps + 1e-6 (the clip shape). eps bounds, in barycentric
	// coordinates, how far the computed path through the prism may be from the exact one; the march tests every
	// micro-cell within eps of it. Degenerate (1): dlo, dhi are the height range (after heightScale and
	// heightOffset), eps = 0, lo[0] and lo[1] the min and max of a box that holds the surface, the rest zero;
	// traversal tests all micro-triangles of such a face.
	struct Face { float dlo, dhi, eps; uint32_t degenerate; bvhvec3 lo[3], hi[3]; };
	// Per base triangle, 80 bytes (5 x 16): half-spaces that hold the convex hull of its prism, for the ray clip.
	// A point x is inside when dlo <= n . x <= dhi and m[k].xyz . x <= m[k].w (k = 0..2); n and m[k].xyz are unit
	// vectors, m[k] is parallel to n through side k of the base triangle. Traversal widens each test at ray time:
	// the slab by 1e-5 (|n . O| + |dlo| + |dhi|) and each m[k] by 1e-5 (|m[k].xyz . O| + |m[k].w|), O the ray origin.
	// Degenerate faces have no hull (all zero): traversal uses the box in their Face.
	struct Hull { bvhvec3 n; float dlo; float dhi, pad[3]; bvhvec4 m[3]; };
	// The tree traversal walks (as BVH_Hair's): Node, 4-wide, 112 bytes, child boxes SoA, then the references: 0 for
	// an empty slot (box at 1e30), a node index, or a leaf: bit 31 set, patches - 1 in bits 27..30, the first patch
	// in leaf order in bits 0..26. Node 0 is the root (for a single leaf, a node with that leaf in slot 0). Patch,
	// 8 bytes: the base triangle and the micro-cells it covers, ij = i0 | j0 << 12 | sizeLog2 << 24: cells
	// i0 <= i < i0 + 2^sizeLog2 and the same in j, within the triangle (i + j < 2^Level(); cell (i, j) holds
	// micro-triangles 2 (i 2^Level() + j) and, if i + j + 1 < 2^Level(), the next one). A whole face is one patch
	// (i0 = j0 = 0, sizeLog2 = Level()). Degenerate faces, and faces whose eps is at least PATCH_MIN_EPS
	// micro-cells, are split into patches of 2^PATCH_LOG2 cells per side when Level() > PATCH_LOG2; then the tree
	// is built over the patch boxes, one patch per leaf, and a leaf's box bounds its patch's micro-triangles.
	// Traversal of a split patch: a degenerate face tests the patch's micro-triangles; another face clips the ray
	// with its prism, narrows that interval to the ray's interval in the leaf box, and walks it.
	struct Node { float xmin[4], xmax[4], ymin[4], ymax[4], zmin[4], zmax[4]; uint32_t child[4]; };
	struct Patch { uint32_t face, ij; };
	// Research builds (TINYBVH_DISPLACED_KNOBS) switch variants at run time, starting from KNOBS_DEFAULT; a normal
	// build has no switch and uses KNOBS_DEFAULT. KNOB_WIDE: the 4-wide loop over Node (off: the BVH over the prism
	// boxes); KNOB_SIMD_CLIP: the hull clip in SSE; KNOB_EPS_MARGIN: the march widens the path by epsilon (off: an approximation, measured
	// against the error budget, ruben-034); KNOB_TIGHT_EPS (read by Build): epsilon's bilinear term from the spread
	// of d over one micro-triangle, bounded by the map's texel steps near the face, instead of the face's d range
	// (exact; a smaller epsilon also leaves fewer faces degenerate); KNOB_ALWAYS_WALK (research, ruben-035): a whole
	// face walks a short path after its first texel instead of marching it at once (balls 1.02-1.24x, head 0.96-0.98x);
	// KNOB_MID_FRAME (research, ruben-037, read by Build): each face's prism frame (path, hull, epsilon) is built around
	// P_k + h_mid D_k, h_mid the middle of the face's height range (kept in Hull::pad[0]), instead of the base triangle;
	// KNOB_PATCH_CELLS (ruben-037, on by default): a visit to a split face's patch marches only the patch's own cells, each
	// micro-triangle at most once (exact: a micro-triangle the ray hits lies in its own patch's leaf box, which the ray
	// then enters too), against marching every cell of the face within epsilon of the path, again for every patch;
	// KNOB_PATCH_NOMASK (research): the same without the per-visit mask (the march's own last-8 check), for the GPU.
	enum { KNOB_WIDE = 1, KNOB_SIMD_CLIP = 2, KNOB_EPS_MARGIN = 8, KNOB_TIGHT_EPS = 16, KNOB_ALWAYS_WALK = 32, KNOB_MID_FRAME = 64, KNOB_PATCH_CELLS = 128, KNOB_PATCH_NOMASK = 256 };
	static constexpr uint32_t KNOBS_DEFAULT = KNOB_WIDE | KNOB_SIMD_CLIP | KNOB_EPS_MARGIN | KNOB_TIGHT_EPS | KNOB_PATCH_CELLS;
	// patches (ruben-035): 16 x 16 cells, on degenerate faces and faces with eps of at least 2 micro-cells
	static constexpr uint32_t PATCH_LOG2 = 4;
	static constexpr float PATCH_MIN_EPS = 2.0f;
#ifdef TINYBVH_DISPLACED_KNOBS
	uint32_t knobs = KNOBS_DEFAULT;
	bool Knob( const uint32_t k ) const { return (knobs & k) != 0; }
	// research (ruben-035, read by Build): patches of 2^patchLog2 x 2^patchLog2 micro-cells (0: whole faces only;
	// faces at that level or below stay whole), on degenerate faces and faces whose epsilon is at least patchMinEps
	// micro-cells (0: every face; 1e30: degenerate faces only)
	uint32_t patchLog2 = PATCH_LOG2;
	float patchMinEps = PATCH_MIN_EPS;
	uint32_t PatchLog2() const { return patchLog2; }
	float PatchMinEps() const { return patchMinEps; }
	// research (ruben-037, read by Build): no degenerate faces except those without area. 1: the computed epsilon,
	// capped below half a face (eps 0.4999 where it is not finite); 2: epsilon 0 on every face that would have been
	// degenerate. Not exact: an estimate of what not handling them costs in hits and gains in speed.
	uint32_t noDegen = 0;
	uint32_t NoDegen() const { return noDegen; }
#else
	static constexpr uint32_t NoDegen() { return 0; }
	static constexpr bool Knob( const uint32_t k ) { return (KNOBS_DEFAULT & k) != 0; }
	static constexpr uint32_t PatchLog2() { return PATCH_LOG2; }
	static constexpr float PatchMinEps() { return PATCH_MIN_EPS; }
#endif
	// Read-only access for GPU traversal; the layout may change between versions. Corner arrays hold 3 entries per
	// base triangle in index order (corner c = 3 f + k): position, unit normal N_k, texture coordinates, and the
	// scale 1 / c_k, so the micro-vertex direction is N_k * scale. The prism BVH is a plain BVH over one box per
	// base triangle; its primitive indices are base triangles. The height map holds MapFloats() floats: level 0 is
	// the MapWidth() x MapHeight() texels as given to Build (row 0 at v = 0, before heightScale and heightOffset);
	// level L in 1 .. MipLevels() - 1 starts at MipOffset( L ) and holds MipWidth( L ) x MipHeight( L ) (lo, hi)
	// pairs, each over 2^L x 2^L texels (sizes round up, the last level is 1 x 1).
	const BVH& GetPrismBVH() const { return prisms; }
	const Face* GetFaces() const { return faceData; }
	const Hull* GetHulls() const { return faceHull; } // one per base triangle, in face order
	const Node* GetNodes() const { return wideNode; }
	uint32_t NodeCount() const { return wideNodes; }
	const Patch* GetPatches() const { return patch; } // in leaf order
	uint32_t PatchCount() const { return patchCount; }
	const bvhvec3* GetCornerPositions() const { return cornerP; }
	const bvhvec3* GetCornerNormals() const { return cornerN; }
	const bvhvec2* GetCornerUVs() const { return cornerUV; }
	const float* GetCornerScales() const { return cornerScale; }
	const float* GetHeightMap() const { return mapData; }
	uint32_t MapWidth() const { return mapW; }
	uint32_t MapHeight() const { return mapH; }
	uint32_t MapFloats() const { return mipLevels > 1 ? mipOffset[mipLevels - 1] + 2 * mipW[mipLevels - 1] * mipH[mipLevels - 1] : mapW * mapH; }
	uint32_t MipLevels() const { return mipLevels; }
	uint32_t MipOffset( const uint32_t L ) const { return mipOffset[L]; } // L < MipLevels(), in floats
	uint32_t MipWidth( const uint32_t L ) const { return mipW[L]; }
	uint32_t MipHeight( const uint32_t L ) const { return mipH[L]; }
	// Baked heights (displacementSettings.bakeLimit), 0 when Build did not store them: per base triangle f,
	// MicroHeightsPerFace() = (n + 1)(n + 2) / 2 floats (n = 2^Level()), micro-vertex (i, j), i + j <= n, at
	// f * MicroHeightsPerFace() + i (2n + 3 - i) / 2 + j (64-bit index). Each holds the height h (after heightScale and
	// heightOffset) of that micro-vertex, the vertex is P + h D with P and D as MicroTriangle computes them (on a base
	// edge in the edge's canonical corner order: the corner with the smaller position first). Faces that share an
	// edge hold equal values for it.
	const float* GetMicroHeights() const { return microH; }
	uint32_t MicroHeightsPerFace() const { return microH ? (gridN + 1) * (gridN + 2) / 2 : 0; }
	// GPU traversal data (ruben-043, for kernels/traverse_displaced.cl): the full zero tree, an implicit 4-ary box tree
	// per base triangle whose boxes the kernel computes. Call BuildGPU after Build; the next Build, Release and the
	// destructor free it, Bytes() counts it. ranges true: a 2-byte height range per tree node (GPURangeBytes(), about
	// 2.7 bytes per micro-triangle), the kernel's default; false: none, the kernel takes ranges from the mips (MIPFAST).
	// Per base triangle the tree's nodes are sub-triangles of the micro-grid in heap order: node m has the children
	// 4m + 1 .. 4m + 4, the root (m = 0) is the face (up, i0 = j0 = 0, side n = 2^Level()), the nodes of level Level()
	// are the micro-triangles. An up node (i0, j0, S), corners (i0, j0), (i0 + S, j0), (i0, j0 + S), has the children
	// up (i0, j0, h), up (i0 + h, j0, h), up (i0, j0 + h, h), down (i0, j0, h), h = S / 2; a down node, corners
	// (i0 + S, j0), (i0, j0 + S), (i0 + S, j0 + S), has down (i0 + h, j0, h), down (i0, j0 + h, h), down (i0 + h,
	// j0 + h, h), up (i0 + h, j0 + h, h). GetGPUSubs(): per heap index m (GPUSubCount() = (4^(Level() + 1) - 1) / 3,
	// the same for every face) down | i0 << 1 | j0 << 14 | level << 27.
	// GetGPUFaces(): GPU_FACE_FLOAT4 (9) float4 per base triangle: (root box min xyz, eps), (root box max xyz, 0), then
	// the frame (PA, hlo), (PEi, hhi), (PEj, UA.x), (DA, UA.y), (DEi, UEi.x), (DEj, UEi.y), (UEj.x, UEj.y, 0, 0), with
	// PA = P0, PEi = (P1 - P0) / n, PEj = (P2 - P0) / n, DA, DEi, DEj the same over D_k = N_k * scale_k, UA, UEi, UEj the
	// same over the texture coordinates, [hlo, hhi] the face's micro-vertex height range, eps = 4e-6 x the largest
	// |coordinate| of the corners P_k + hlo D_k and P_k + hhi D_k. The root box holds the face's micro-vertices, padded
	// by the larger of eps and 1e-5 x its largest extent + 1e-6 x its largest |coordinate| + 1e-30.
	// A node's children's boxes: its six lattice points (i, j) (up: (0, 0), (h, 0), (S, 0), (0, h), (h, h), (0, S);
	// down: (S, 0), (0, S), (S, S), (h, h), (S, h), (h, S), offsets from (i0, j0)), P = (PA + i PEi) + j PEj and D the
	// same; children (up) 0 1 3, 1 2 4, 3 4 5, 1 3 4 or (down) 0 3 4, 3 1 5, 4 5 2, 3 4 5 of those points; child c's box
	// is the min and max of P + hl D and P + hh D over its three points, minus and plus eps, [hl, hh] its height range.
	// GetGPURanges() (ranges true): per face f and node m >= 1, the bytes (qlo, qhi) at 2 (f (GPUSubCount() - 1) + m - 1):
	// relative to the parent's range [plo, phi] (the root's: [hlo, hhi]), step = (phi - plo) / 255, hl = plo + qlo step,
	// hh = plo + qhi step, then clamped to [hlo, hhi]; each range holds the heights of the node's micro-vertices.
	// Without ranges: the mips over the child's texture rectangle (traverse_displaced.cl, MIPFAST).
	// GetGPUNodes(): a tree over whole faces in Node's format (GetNodes()), each slot's box refit to its faces' root
	// boxes; a leaf's faces are GetGPUFaceList()[first .. first + count - 1], base triangle indices.
	// GPUOptions(): the kernel's build options for this data.
	void BuildGPU( const bool ranges = true );
	static constexpr uint32_t GPU_FACE_FLOAT4 = 9;
	const Node* GetGPUNodes() const { return gpuNode; }
	uint32_t GPUNodeCount() const { return gpuNodes; }
	const uint32_t* GetGPUFaceList() const { return gpuFaceList; } // triCount entries after BuildGPU
	const bvhvec4* GetGPUFaces() const { return gpuFace; }
	const uint32_t* GetGPUSubs() const { return gpuSub; }
	uint64_t GPUSubCount() const { return gpuSub ? ((1ull << (2 * gridLevel + 2)) - 1) / 3 : 0; }
	const uint8_t* GetGPURanges() const { return gpuRange; }
	uint64_t GPURangeBytes() const { return gpuRange ? 2ull * triCount * (GPUSubCount() - 1) : 0; }
	const char* GPUOptions() const { return gpuOptions; }
	uint32_t GPUStackSize() const { return gpuStack; } // the kernel's stack entries needed (DISP_TREE_STACK)
private:
	struct Path; // the ray's path through a prism, in double precision
	float Texel( int32_t x, int32_t y ) const;
	float Height( const bvhvec2& uv ) const;
	void HeightRange( const float u0, const float u1, const float v0, const float v1, float& hlo, float& hhi ) const;
	void RangeRect( const int32_t x0, const int32_t x1, const int32_t y0, const int32_t y1, float& lo, float& hi ) const;
	bvhvec3 Dir( const uint32_t c ) const { return cornerN[c] * cornerScale[c]; }
	bvhvec4 MicroVertex( const uint32_t f, const uint32_t i, const uint32_t j, float* hOut = 0 ) const;
	void BakeHeights();
	uint32_t AutoLevel() const;
	void MicroGrid( const uint32_t local, uint32_t g[6] ) const;
	// micro-vertices of one face visit, direct mapped on (i, j): neighbouring micro-triangles share them
	// KNOB_PATCH_CELLS (default): a patch visit marches only its own cells (pS > 0), each micro-triangle once (seen)
	struct VertexCache
	{
		uint32_t key[64]; bvhvec4 p[64]; uint32_t pi0 = 0, pj0 = 0, pS = 0; uint64_t seen[8];
		VertexCache() { memset( key, 0xff, sizeof( key ) ); }
		void SetPatch( const uint32_t i0, const uint32_t j0, const uint32_t S ) { pi0 = i0, pj0 = j0, pS = S, memset( seen, 0, sizeof( seen ) ); }
	};
	bvhvec4 CachedVertex( const uint32_t f, const uint32_t i, const uint32_t j, VertexCache& vc ) const;
	bool TestMicro( const uint32_t f, const uint32_t local, Ray& ray, uint32_t& hitLocal, VertexCache& vc ) const;
	bool Clip( const uint32_t f, const Ray& ray, Path& path, double& ta, double& tb ) const;
	bool March( const uint32_t f, Ray& ray, const Path& path, const double ta, const double tb, const bool anyHit, uint32_t& hitLocal, VertexCache& vc ) const;
	bool Walk( const uint32_t f, Ray& ray, const Path& path, const double ta, const double tb, const bool anyHit, uint32_t& hitLocal, VertexCache& vc, const int mode = 0 ) const;
	void BuildMip( const float* heights, const uint32_t width, const uint32_t height );
	void TexelSteps( const double u0, const double u1, const double v0, const double v1, double& sx, double& sy, double& amax ) const;
	void PrepareFace( const uint32_t f );
	bool FrameCorners( const uint32_t f, bvhvec3 P[3] ) const;
	void FaceBox( const uint32_t f, bvhvec3& bmin, bvhvec3& bmax ) const;
	static void PrismBox( const uint32_t f, bvhvec3& bmin, bvhvec3& bmax, void* self );
	static bool PrismIntersect( Ray& ray, const uint32_t f, void* self );
	static bool PrismOccluded( const Ray& ray, const uint32_t f, void* self );
	bool VisitFace( const uint32_t f, Ray& ray, const bool anyHit ) const;
	struct ClipCache; // the last face a ray was clipped with, for the patches that follow it
	bool VisitPatch( const Patch& pr, Ray& ray, const bool anyHit, const float tIn, const float tOut, ClipCache& cc ) const;
	void SetHitBary( const uint32_t f, const uint32_t local, Ray& ray ) const;
	void PatchBox( const uint32_t f, const uint32_t ij, bvhvec3& bmin, bvhvec3& bmax ) const;
	bool MissesRootLeaf( const Ray& ray ) const;
	template <bool ANY> int32_t Traverse( Ray& ray ) const;
	void BuildWide();
	void EmitWide( BVH& tree, const Patch* recs );
	void EmitNodes( BVH& tree, Node*& outNode, uint32_t& outCount );
	void Release();
	static constexpr uint32_t LEAF_BIT = 1u << 31, MAX_PATCHES = 1u << 27;
	BVH prisms;							// over one box per base triangle, with the three callbacks above
	Node* wideNode = 0;					// the same tree, 4-wide, over the patches
	Patch* patch = 0;
	uint32_t wideNodes = 0, patchCount = 0;
	bvhvec3* cornerP = 0;				// three corners per base triangle: position, unit normal,
	bvhvec3* cornerN = 0;				// texture coordinates and 1 / c_i
	bvhvec2* cornerUV = 0;
	float* cornerScale = 0;
	Face* faceData = 0;
	Hull* faceHull = 0;
	float* mapData = 0;					// the texels, then per mip level >= 1 the (lo, hi) pairs
	uint32_t mapW = 0, mapH = 0, mipLevels = 0, mipOffset[32] = {}, mipW[32] = {}, mipH[32] = {};
	uint32_t mapLogW = 0;					// log2( mapW )
	static constexpr uint32_t STEP_BLOCK = 16;	// KNOB_TIGHT_EPS: per block of 16 x 16 texels the largest |difference|
	float* stepGrid = 0;					// of horizontal and of vertical neighbours and the largest |texel|
	uint32_t stepW = 0, stepH = 0;
	uint32_t gridLevel = 0, gridN = 1, degenerateCount = 0;
	float* microH = 0;						// baked micro-vertex heights, or 0
	// BuildGPU's data
	void ReleaseGPU();
	void BuildGPUFace( const uint32_t f, const bool ranges, float* hUp, float* dUp );
	Node* gpuNode = 0;
	uint32_t* gpuFaceList = 0;
	bvhvec4* gpuFace = 0;
	uint32_t* gpuSub = 0;
	uint8_t* gpuRange = 0;
	uint32_t gpuNodes = 0, gpuStack = 0;
	char gpuOptions[160] = {};
};

#endif

} // namespace tinybvh

#ifdef _MSC_VER
#pragma warning ( pop ) // re-enable 4201 and 4324.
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
#if defined ENABLE_THREADED_BUILDS && !defined TINYBVH_NO_BUILTIN_POOL && defined _WIN32 && defined _MSC_VER
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include "windows.h" // the builtin pool names its threads; included here, outside namespace tinybvh
#endif

#ifdef _MSC_VER
#pragma warning ( push )
#pragma warning ( disable: 4324 /* structure padding */ )
#pragma warning ( disable: 4701 /* using possibly uninitialized variable */ )
#pragma warning ( disable: 4459 /* a name here hides a global of the including file */ )
#pragma warning ( disable: 4127 /* conditional expression is constant: template constants, C++17 */ )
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

// Batches: body( first, last ) over [0, count), by lazy binary splitting (Tzannes et al., PPoPP 2010): each task
// starts on an even share and takes it in steps of 'grain' items, at most half of what is left; a task whose share runs
// out steals the back half of the largest range left. A slow stretch of rays is then split over the idle tasks instead
// of holding up the call (one shared counter with 533-ray chunks: 43% busy on grazing rays, fred-028). One task per
// hardware thread, at most maxThreads, each with at least one step. Small batches, and builds without threading (as for the builders), stay on
// the calling thread. Cheap, memory-bound bodies want larger steps (64-byte copies: 32 cost 3-17%, 512 none).
template <typename F> void tinybvh_batch( const BVHContext& ctx, const uint32_t count, const uint32_t maxThreads, const F& body, const uint32_t grain = 32 )
{
#ifdef ENABLE_THREADED_BUILDS
	constexpr uint32_t serialBelow = 256;
	const uint32_t step = tinybvh_max( 1u, grain );
#ifndef TINYBVH_NO_BUILTIN_POOL
	static const uint32_t hardwareThreads = tinybvh_max( 1u, (uint32_t)std::thread::hardware_concurrency() );
#else
	const uint32_t hardwareThreads = 64; // the pool's size is unknown; tasks that start late find their share stolen
#endif
	const uint32_t threads = maxThreads ? tinybvh_min( maxThreads, hardwareThreads ) : hardwareThreads;
	const uint32_t tasks = tinybvh_min( threads, count / step );
	if (ctx.parallel_for && tasks > 1 && count >= serialBelow)
	{
		// per task: its range, first | end << 32, a cache line apart. Only the owner moves first, thieves move end.
		constexpr uint32_t stride = 64 / sizeof( uint64_t );
		std::atomic<uint64_t>* range = new std::atomic<uint64_t>[(size_t)tasks * stride];
		for (uint32_t t = 0; t < tasks; t++)
			range[t * stride].store( (uint64_t)count * t / tasks | ((uint64_t)count * (t + 1) / tasks) << 32, std::memory_order_relaxed );
		tinybvh_parallel_for( ctx, tasks, [&]( uint32_t t )
		{
			std::atomic<uint64_t>& own = range[t * stride];
			for (;;)
			{
				for (uint64_t r = own.load( std::memory_order_relaxed ); (uint32_t)r < (uint32_t)(r >> 32);)
			{
					const uint32_t first = (uint32_t)r, end = (uint32_t)(r >> 32), last = first + tinybvh_min( step, (end - first + 1) / 2 );
					if (!own.compare_exchange_weak( r, last | (uint64_t)end << 32, std::memory_order_relaxed )) continue;
					body( first, last );
					r = own.load( std::memory_order_relaxed );
				}
				// steal the back half of the largest range; done when none holds two items
				uint32_t victim = tasks, most = 1;
				uint64_t v = 0;
				for (uint32_t i = 0; i < tasks; i++)
				{
					const uint64_t r = range[i * stride].load( std::memory_order_relaxed );
					if ((uint32_t)(r >> 32) - (uint32_t)r > most) most = (uint32_t)(r >> 32) - (uint32_t)r, victim = i, v = r;
				}
				if (victim == tasks) return;
				const uint32_t first = (uint32_t)v, end = (uint32_t)(v >> 32), mid = first + (end - first) / 2;
				if (range[victim * stride].compare_exchange_strong( v, first | (uint64_t)mid << 32, std::memory_order_relaxed ))
					own.store( mid | (uint64_t)end << 32, std::memory_order_relaxed );
			}
		} );
		delete[] range;
		return;
	}
#else
	(void)ctx, (void)maxThreads, (void)grain;
#endif
	body( 0u, count );
}
template <class T, class R> void tinybvh_intersect_batch( const T& bvh, R* rays, const uint32_t count, const uint32_t maxThreads )
{
	BVH_FATAL_ERROR_IF( count > 0 && rays == nullptr, "IntersectBatch( .. ), rays == 0." );
	tinybvh_batch( bvh.context, count, maxThreads, [&]( const uint32_t first, const uint32_t last ) { for (uint32_t i = first; i < last; i++) bvh.Intersect( rays[i] ); } );
}
template <class T, class R> void tinybvh_occluded_batch( const T& bvh, const R* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads )
{
	BVH_FATAL_ERROR_IF( count > 0 && (rays == nullptr || occluded == nullptr), "IsOccludedBatch( .. ), rays or occluded == 0." );
	tinybvh_batch( bvh.context, count, maxThreads, [&]( const uint32_t first, const uint32_t last ) { for (uint32_t i = first; i < last; i++) occluded[i] = bvh.IsOccluded( rays[i] ); } );
}

// Bit helpers; x != 0. tinybvh_bfind: highest set bit, tinybvh_ctz: lowest set bit, tinybvh_popc: set bits.
TINYBVH_FORCEINLINE uint32_t tinybvh_bfind( uint32_t x ) // https://github.com/mackron/refcode/blob/master/lzcnt.c
{
#if defined _MSC_VER && !defined __clang__ && defined __AVX2__
	return 31 ^ __lzcnt( x ); // AVX2 CPUs have lzcnt; older ones run it as bsr
#elif defined _MSC_VER && !defined __clang__
	unsigned long i;
	_BitScanReverse( &i, x );
	return (uint32_t)i;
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

bvhvec4slice::bvhvec4slice( const bvhvec4* data, uint64_t count, uint32_t stride ) :
	data{ reinterpret_cast<const int8_t*>(data) },
	count{ (uint32_t)count }, stride{ stride } {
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

// Ray flag culling on det = dot( e1, cross( D, e2 ) ), the Moeller-Trumbore determinant: positive
// for a front face. det == 0 is never culled.
template <typename Float> TINYBVH_FORCEINLINE bool tinybvh_culled( const uint32_t flags, const Float det )
{
	return det < 0 ? (flags & RAY_FLAG_CULL_BACK) != 0 : det > 0 && (flags & RAY_FLAG_CULL_FRONT) != 0;
}

// Filter hook and ray flags for the hit lanes of one wide-layout leaf. Culling and the opacity map drop
// lanes, and with a hook so do the copies of the last triangle that pad a short leaf; the hook then sees
// the others in ascending t (ANY: in lane order) until it accepts one; equal t goes to the higher lane,
// as in the SIMD kernels. Returns that lane, or -1. Not inlined: it runs only for leaves with a hit, and
// keeps the traversal loop of the kernel that calls it as lean as the default one.
template <bool ANY, typename Float, typename Index>
TINYBVH_NOINLINE int32_t tinybvh_leaf_accept( const BVHBase<Float, Index>& bvh, const Ray<Float, Index>& ray, uint32_t lanes,
	const Float* t, const Float* u, const Float* v, const Float* det, const Index* prim )
{
	const uint32_t flags = ray.mask;
	const bool hook = bvh.filter != 0 && !(flags & RAY_FLAG_OPAQUE);
	if (hook || bvh.opmap || (flags & (RAY_FLAG_CULL_BACK | RAY_FLAG_CULL_FRONT))) for (uint32_t m = lanes; m; m &= m - 1)
	{
		const uint32_t i = tinybvh_ctz( m );
		if (tinybvh_culled( flags, det[i] ) || (hook && i > 0 && prim[i] == prim[i - 1]) || (bvh.opmap &&
			!tinybvh_opmap_opaque( bvh.opmap, bvh.opmapN, prim[i], tinybvh_opmap_index( u[i], v[i], bvh.opmapN ) ))) lanes &= ~(1u << i);
	}
	while (lanes)
	{
		uint32_t lane = tinybvh_ctz( lanes );
		if constexpr (!ANY) for (uint32_t m = lanes & (lanes - 1); m; m &= m - 1) { const uint32_t i = tinybvh_ctz( m ); if (t[i] <= t[lane]) lane = i; }
		if (!hook || bvh.filter( ray, prim[lane], t[lane], u[lane], v[lane], bvh.filterData )) return (int32_t)lane;
		lanes &= ~(1u << lane);
	}
	return -1;
}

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

TEMPLATED template <class T> bool BVHBase<Float, Index>::SaveCache( const char* fileName, const T& self, const void* a, const size_t aBytes, const void* b, const size_t bBytes,
	const void* c, const size_t cBytes ) const
{
	std::fstream s{ fileName, s.binary | s.out };
	if (!s) return false;
	const uint32_t header = CacheHeader();
	s.write( (char*)&header, sizeof( uint32_t ) );
	s.write( (char*)&triCount, sizeof( Index ) );
	s.write( (char*)&self, sizeof( T ) );
	s.write( (char*)a, aBytes );
	if (bBytes) s.write( (char*)b, bBytes );
	if (cBytes) s.write( (char*)c, cBytes );
	// write errors may only surface when the stream is flushed
	s.close();
	return !s.fail();
}

TEMPLATED template <class S, class T> bool BVHBase<Float, Index>::LoadCache( S& s, T& self, const Index expectedTris )
{
	if (!s) return false;
	BVHContext tmp = context;
	uint32_t header;
	Index fileTriCount;
	s.read( (char*)&header, sizeof( uint32_t ) );
	if (header != CacheHeader()) return false;
	s.read( (char*)&fileTriCount, sizeof( Index ) );
	if (fileTriCount != expectedTris) return false;
	// all checks passed: release what self holds, then overwrite it with the file's image.
	uint32_t* opmapKeep = opmap, opmapNKeep = opmapN; // opacity maps are caller-owned; keep what was set.
	auto filterKeep = filter; void* filterDataKeep = filterData; // so is the filter hook
	self = T( tmp );
	s.read( (char*)&self, sizeof( T ) );
	context = tmp; // can't load context; function pointers will differ.
	opmap = opmapKeep, opmapN = opmapNKeep;
	filter = filterKeep, filterData = filterDataKeep;
	return true;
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
	orientedVerts = 0, oriented = false, sourceVerts = Slice( nullptr, 0, 0 );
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
	AlignedFree( orientedVerts );
	orientedVerts = 0;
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
	auto filterBackup = filter; void* filterDataBackup = filterData;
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
	AlignedFree( orientedVerts );
	s.read( (char*)this, sizeof( BVH ) );
	const bool fileIsIndexed = (vertIdx != nullptr);
	const bool fileIsTLAS = (blasList != nullptr || instList != nullptr);
	bvhNode = 0, primIdx = 0, fragment = 0, ownsGeometry = false;
	orientedVerts = 0, sourceVerts = Slice( nullptr, 0, 0 ); // 'oriented' and 'orientation' come from the file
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
	filter = filterBackup, filterData = filterDataBackup; // so is the filter hook
	if (useFileGeometry) expectIndexed = fileIsIndexed;
	if (expectIndexed != fileIsIndexed || fileIsTLAS)
	{
		// not the geometry we expected, or a TLAS, which we can't load/save;
		// leave *this as a valid but empty BVH rather than a half-loaded one.
		allocatedNodes = usedNodes = triCount = idxCount = 0, oriented = false;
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
		if (oriented)
		{
			// the tree is in the rotated frame: rotate the caller's vertices as the build did
			orientedVerts = (Vertex*)AlignedAlloc( vertices.count * sizeof( Vertex ) );
			sourceVerts = vertices;
			RotateVertices( vertices );
			verts = Slice( orientedVerts, vertices.count, sizeof( Vertex ) );
		}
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
	// presplit builds work on fragments and leave their number in triCount; it counts input primitives.
	triCount = prims > 0 ? prims : (Index)(vertices.count / 3);
	// keepSplitting leaves nothing for SplitLeafs to do; record the size the build guarantees. SBVH,
	// the SIMD builders and the reference builder stop at hqLeafPrims; the others split further: a bound.
	leafsSplit = settings.keepSplitting ? tinybvh_max( (Index)1, (Index)hqLeafPrims ) : 0;
	if (settings.postOptimize) Optimize( settings.optimizeIterations ); // moves whole subtrees: leaves, and leafsSplit, are unchanged.
}

TEMPLATED void BVH<Float, Index>::BuildAABB( const Vertex* aabbs, const Index aabbCount )
{
	// BVH builder for a list of AABBs.
	BVH_FATAL_ERROR_IF( aabbCount == 0, "BVH::BuildAABB( .. ), aabbCount == 0." );
	SetInput( Slice( nullptr, 0, 0 ), 0, 0 );
	BuildFromBounds( aabbCount, [&]( const Index i, Vec3& bmin, Vec3& bmax ) { bmin = tinybvh_xyz( aabbs[i * 2] ), bmax = tinybvh_xyz( aabbs[i * 2 + 1] ); } );
}

TEMPLATED void BVH<Float, Index>::Build( void (*customGetAABB)(const Index, Vec3&, Vec3&, void*), const Index primCount )
{
	// BVH builder for custom geometry; AABBs are obtained via a function pointer in context.
	BVH_FATAL_ERROR_IF( primCount == 0, "BVH::Build( void (*customGetAABB)( .. ), instCount ), instCount == 0." );
	SetInput( Slice( nullptr, 0, 0 ), 0, 0 );
	BuildFromBounds( primCount, [&]( const Index i, Vec3& bmin, Vec3& bmax ) { customGetAABB( i, bmin, bmax, customUserdata ); } );
}

TEMPLATED void BVH<Float, Index>::Build( BLASInstance* insts, const Index instCount, BVHBase<Float, Index>** blasses, const Index bCount )
{
	// TLAS builder. Build a BVH over a list of BLAS instances.
	BVH_FATAL_ERROR_IF( instCount == 0, "BVH::Build( BLASInstance*, instCount ), instCount == 0." );
	SetInput( Slice( nullptr, 0, 0 ), 0, 0 );
	instList = insts, blasList = blasses, blasCount = bCount;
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
	if (BVHSIMDBuilders<Float, Index>::available && settings.useSIMDifavailable && settings.simdBounds)
	{
		// the SIMD binned builder over the same fragments (don-011); the rest of PrepareSIMDBuild, for boxes:
		// no presplitting, no orientation.
		threadedBuild = UseThreads( n ), StartNodeCounter();
		TouchNodePool( threadedBuild );
		AlignedFree( scratchPad ), scratchPad = threadedBuild ? (Index*)AlignedAlloc( (size_t)n * sizeof( Index ) ) : 0;
		ScopedFlag noPresplit( settings.usePresplitting, false );
		if constexpr (BVHSIMDBuilders<Float, Index>::available) BuildSIMDSubtree( 0u, 0u ), BuildSIMDFinalize(); // the generic steps trap
		bvhOverAabbs = (verts == 0); // as the reference builder sets it
	}
	else Build();
	leafsSplit = settings.keepSplitting ? tinybvh_max( (Index)1, (Index)hqLeafPrims ) : 0; // both builders stop at hqLeafPrims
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
	auto area = [&]( const uint32_t t, Vec3& bmin, Vec3& bmax )
	{
		bmin = Vec3( bvh_far<Float> ), bmax = Vec3( -bvh_far<Float> );
		for (uint32_t k = 0; k < 3; k++)
		{
			const Vertex p = vertex( t * 3 + k );
			bmin = tinybvh_min( bmin, Vec3( p.x, p.y, p.z ) ), bmax = tinybvh_max( bmax, Vec3( p.x, p.y, p.z ) );
		}
		return SA( bmin, bmax );
	};
	auto candidates = [&]( const uint32_t t, uint32_t* out )
	{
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
	ParallelFor( tasks > 1, tasks, [&]( const uint32_t s )
	{
		uint32_t cand[16];
		for (uint32_t t = (uint32_t)SliceStart( N, s, tasks ); t < (uint32_t)SliceStart( N, s + 1, tasks ); t++) astart[t + 1] = candidates( t, cand );
	} );
	astart[0] = 0;
	for (uint32_t t = 0; t < N; t++) astart[t + 1] += astart[t];
	uint32_t* adj = (uint32_t*)AlignedAlloc( (size_t)tinybvh_max( astart[N], 1u ) * 4 );
	ParallelFor( tasks > 1, tasks, [&]( const uint32_t s )
	{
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
	auto take = [&]( const uint32_t v )
	{
		for (uint32_t i = astart[v]; i < astart[v + 1]; i++)
			if (partner[adj[i]] == NONE && deg[adj[i]] > 0 && --deg[adj[i]] == 1) queue[queued++] = adj[i]; // > 0: lists need not be symmetric
	};
	auto match = [&]( const uint32_t v )
	{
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
	const Index N = prims > 0 ? prims : (Index)(vertices.count / 3);
	BVH_FATAL_ERROR_IF( N == 0, "BVH::BuildPairs( .. ), primCount == 0." );
	BVH_FATAL_ERROR_IF( !indices && prims != 0, "BVH::BuildPairs( .. ), indices == 0." );
	BVH_FATAL_ERROR_IF( indices && prims == 0, "BVH::BuildPairs( .. ), prims == 0." );
	SetInput( vertices, indices, N );
	ReserveNodes( N * 2 ); // the pool and primIdx / fragment capacity a triangle build would have
	const uint32_t NONE = 0xffffffffu;
	uint32_t* partner = (uint32_t*)AlignedAlloc( (size_t)N * 4 );
	PairTriangles( N, maxGrowth, partner );
	// one primitive per pair (its lower triangle index) or single triangle
	uint32_t* first = (uint32_t*)AlignedAlloc( (size_t)N * 4 ), P = 0;
	for (uint32_t t = 0; t < (uint32_t)N; t++) if (partner[t] == NONE || partner[t] > t) first[P++] = t;
	auto grow = [&]( const uint32_t t, Vec3& bmin, Vec3& bmax )
	{
		for (uint32_t k = 0; k < 3; k++)
		{
			const Vertex p = verts[vertIdx ? vertIdx[t * 3 + k] : (Index)t * 3 + k];
			bmin = tinybvh_min( bmin, Vec3( p.x, p.y, p.z ) ), bmax = tinybvh_max( bmax, Vec3( p.x, p.y, p.z ) );
		}
	};
	{
		ScopedFlag keep( settings.keepSplitting, true ), noPresplit( settings.usePresplitting, false );
		BuildFromBounds( P, [&]( const Index i, Vec3& bmin, Vec3& bmax )
		{
			bmin = Vec3( bvh_far<Float> ), bmax = Vec3( -bvh_far<Float> );
			grow( first[i], bmin, bmax );
			if (partner[first[i]] != NONE) grow( partner[first[i]], bmin, bmax );
		} );
	}
	// keepSplitting still leaves a few larger leaves where the builder's task stack is full: one primitive per leaf.
	const Index nodesBuilt = usedNodes;
	{ ScopedFlag pairBoxes( bvhOverAabbs, true ); leafsSplit = 0, SplitLeafs( 1 ); } // pair boxes: SplitLeafs keeps them
	const bool splitLeaves = usedNodes != nodesBuilt; // split leaves carry their parent's box: refit below
	// The reference builder can go deeper than Compact and MBVH::ConvertFrom walk (hairball: 142 levels);
	// then build one triangle per leaf instead.
	auto shallow = [&]( const uint32_t limit )
	{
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
	allocatedNodes = nodes, nodePoolFresh = true, touchedNodes = 0;
	memset( &bvhNode[1], 0, sizeof( BVHNode ) ); // node 1 remains unused, for cache line alignment.
}

// Fault a fresh pool in per thread, a write per 4 KB page in contiguous slices: AllocNodePair's shared
// counter would make every thread fault on the same pages. Call before any node past 1 is written.
// nodes: the first 'nodes' only (0: all), for a build known to use a small part of the pool.
TEMPLATED void BVH<Float, Index>::TouchNodePool( const bool threads, const Index nodes )
{
	if (!nodePoolFresh) return;
	nodePoolFresh = false;
	if (!threads) return;
	uint8_t* base = (uint8_t*)bvhNode;
	const size_t page = 4096, bytes = (size_t)(nodes > 0 && nodes < allocatedNodes ? nodes : allocatedNodes) * sizeof( BVHNode );
	const size_t first = (((size_t)(base + 2 * sizeof( BVHNode )) + page - 1) & ~(page - 1)) - (size_t)base; // nodes 0, 1: touched
	if (first >= bytes) return;
	const Index pages = (Index)((bytes - first + page - 1) / page);
	const uint32_t slices = TaskCount( true, pages, 64, MT_PREP_MAX_TASKS );
	ParallelFor( true, slices, [&]( uint32_t s )
	{
		volatile uint8_t* p = base + first;
		for (Index i = SliceStart( pages, s, slices ), last = SliceStart( pages, s + 1, slices ); i < last; i++) p[(size_t)i * page] = 0;
	} );
	touchedNodes = (Index)(bytes / sizeof( BVHNode )), touchedPool = bvhNode;
}

// The input of the next build; any TLAS input of an earlier build on this object is dropped.
TEMPLATED void BVH<Float, Index>::SetInput( const Slice& vertices, const Index* indices, const Index prims )
{
	verts = vertices, vertIdx = (Index*)indices;
	instList = 0, blasList = 0, blasCount = 0, hasMotion = false;
	if (vertices) customIntersect = 0, customIsOccluded = 0, customUserdata = 0;
	Orient( vertices, indices, prims );
}

// Orient: back to the identity; with settings.autoOrient and triangle input, build on a rotated copy if a
// rotation tightens the boxes enough (see BestOrientation). Every builder passes its input through here.
TEMPLATED void BVH<Float, Index>::Orient( const Slice& vertices, const Index* indices, const Index prims )
{
	AlignedFree( orientedVerts );
	orientedVerts = 0, oriented = false, sourceVerts = Slice( nullptr, 0, 0 );
	for (int32_t i = 0; i < 16; i++) orientation[i] = Float( i % 5 == 0 ? 1 : 0 );
	uint32_t axis = 0;
	Float angle = 0;
	if (!settings.autoOrient || !vertices || prims == 0 || !BestOrientation( vertices, indices, prims, axis, angle )) return;
	// world to tree: rotate the two other axes by -angle
	const uint32_t a0 = axis == 0 ? 1 : 0, a1 = axis == 2 ? 1 : 2;
	const Float c = cos( angle ), s = sin( angle );
	orientation[a0 * 4 + a0] = c, orientation[a0 * 4 + a1] = s, orientation[a1 * 4 + a0] = -s, orientation[a1 * 4 + a1] = c;
	orientedVerts = (Vertex*)AlignedAlloc( vertices.count * sizeof( Vertex ) );
	oriented = true, sourceVerts = vertices;
	RotateVertices( vertices );
	verts = Slice( orientedVerts, vertices.count, sizeof( Vertex ) );
}

// RotateVertices: the rotated copy of 'src' (w is kept: it may hold user data).
TEMPLATED void BVH<Float, Index>::RotateVertices( const Slice& src )
{
	for (uint64_t i = 0; i < src.count; i++)
	{
		const Vertex v = src[i];
		Vertex& d = orientedVerts[i];
		d = v;
		const Vec3 p = tinybvh_transform_vector( Vec3( v.x, v.y, v.z ), orientation );
		d.x = p.x, d.y = p.y, d.z = p.z;
	}
}

// BestOrientation: rotation axis and angle that minimize the summed surface area of the triangle boxes.
// Per axis: start at the peak of the wall direction histogram (normals within 17 degrees of perpendicular
// to the axis, folded to [0, 90), smoothed over 7 degrees) and walk downhill in 1 degree steps, at most 3
// from the peak, over a sample of 2^16 triangles. That sample is noisy by about 1%, so the winner and the
// 8 angles around it are then scored on 2^18 triangles; the best must beat the identity there by 3%.
TEMPLATED bool BVH<Float, Index>::BestOrientation( const Slice& vertices, const Index* indices, const Index prims, uint32_t& axis, Float& angle ) const
{
	// half area of the box of triangle p[0..2] after rotating axes a0, a1 by c = cos, s = sin
	auto rotArea = []( const Vec3* p, const uint32_t a0, const uint32_t a1, const Float c, const Float s )
	{
		const uint32_t a2 = 3 - a0 - a1;
		Float lo0 = bvh_far<Float>, hi0 = -bvh_far<Float>, lo1 = lo0, hi1 = hi0, lo2 = lo0, hi2 = hi0;
		for (uint32_t k = 0; k < 3; k++)
		{
			const Float x = c * p[k][a0] + s * p[k][a1], y = c * p[k][a1] - s * p[k][a0];
			lo0 = tinybvh_min( lo0, x ), hi0 = tinybvh_max( hi0, x ), lo1 = tinybvh_min( lo1, y ), hi1 = tinybvh_max( hi1, y );
			lo2 = tinybvh_min( lo2, p[k][a2] ), hi2 = tinybvh_max( hi2, p[k][a2] );
		}
		const Float e0 = hi0 - lo0, e1 = hi1 - lo1, e2 = hi2 - lo2;
		return (double)(e0 * e1 + (e0 + e1) * e2);
	};
	auto getTri = [&]( const Index t, Vec3* p )
	{
		for (uint32_t k = 0; k < 3; k++)
		{
			const Vertex v = vertices[indices ? indices[t * 3 + k] : t * 3 + k];
			p[k] = Vec3( v.x, v.y, v.z );
		}
	};
	const Index step = tinybvh_max( (Index)1, (Index)(prims >> 16) ), count = (prims + step - 1) / step;
	Vec3* tri = (Vec3*)AlignedAlloc( count * 3 * sizeof( Vec3 ) );
	double hist[3][90] = {}, identity = 0;
	for (Index i = 0; i < count; i++)
	{
		getTri( i * step, tri + i * 3 );
		const Vec3 v0 = tri[i * 3], N = tinybvh_cross( tri[i * 3 + 1] - v0, tri[i * 3 + 2] - v0 );
		identity += rotArea( tri + i * 3, 1, 2, 1, 0 );
		const Float l = tinybvh_length( N );
		if (!(l > 0)) continue;
		for (uint32_t ax = 0; ax < 3; ax++) if ((N[ax] < 0 ? -N[ax] : N[ax]) <= Float( 0.3 ) * l)
		{
			// direction of (N[a0], N[a1]) modulo 90 degrees: turn it into the first quadrant, then a polynomial atan
			Float x = N[ax == 0 ? 1 : 0], y = N[ax == 2 ? 1 : 2];
			if (x < 0) x = -x, y = -y;
			if (y < 0) { const Float t = x; x = -y, y = t; }
			const bool steep = y > x;
			const Float t = steep ? x / y : y / x, t2 = t * t;
			const Float at = t * (Float( 0.9998660 ) + t2 * (Float( -0.3302995 ) + t2 * (Float( 0.1801410 ) + t2 * (Float( -0.0851330 ) + t2 * Float( 0.0208351 )))));
			const int32_t bin = (int32_t)(steep ? Float( 90 ) - at * Float( 57.2957795130823 ) : at * Float( 57.2957795130823 ));
			hist[ax][bin >= 90 ? 0 : bin] += (double)l;
		}
	}
	// summed half areas of the sampled triangle boxes, after rotating axes a0, a1 by -deg; 0 and 90 are the identity
	auto boxArea = [&]( const uint32_t a0, const uint32_t a1, const int32_t deg )
	{
		if (deg % 90 == 0) return identity;
		const Float c = cos( Float( deg ) * Float( 0.0174532925199433 ) ), s = sin( Float( deg ) * Float( 0.0174532925199433 ) );
		double sum = 0;
		for (Index i = 0; i < count; i++) sum += rotArea( tri + i * 3, a0, a1, c, s );
		return sum;
	};
	// a candidate must gain 1% on the small sample before the large one is read
	double best = identity * (step > 1 ? 0.99 : 0.97);
	bool found = false;
	for (uint32_t ax = 0; ax < 3; ax++)
	{
		const uint32_t a0 = ax == 0 ? 1 : 0, a1 = ax == 2 ? 1 : 2;
		int32_t peak = 0;
		double peakSum = -1;
		for (int32_t b = 0; b < 90; b++)
		{
			double sm = 0;
			for (int32_t k = -3; k <= 3; k++) sm += hist[ax][(b + k + 90) % 90];
			if (sm > peakSum) peakSum = sm, peak = b;
		}
		int32_t deg = peak, dir = 0;
		double a = boxArea( a0, a1, peak );
		const double down = boxArea( a0, a1, peak - 1 ), up = boxArea( a0, a1, peak + 1 );
		if (down < a && down <= up) a = down, deg = peak - 1, dir = -1;
		else if (up < a) a = up, deg = peak + 1, dir = 1;
		while (dir != 0 && (deg + dir - peak) * dir <= 3)
		{
			const double next = boxArea( a0, a1, deg + dir );
			if (!(next < a)) break;
			a = next, deg += dir;
		}
		deg = (deg + 90) % 90;
		if (deg != 0 && a < best) best = a, axis = ax, angle = Float( deg ) * Float( 0.0174532925199433 ), found = true;
	}
	AlignedFree( tri );
	if (!found || step == 1) return found;
	// on the large sample: the best of the winner and the 8 angles around it, against the identity
	const Index step2 = tinybvh_max( (Index)1, (Index)(prims >> 18) );
	const uint32_t a0 = axis == 0 ? 1 : 0, a1 = axis == 2 ? 1 : 2;
	const int32_t deg = (int32_t)(angle * Float( 57.2957795130823 ) + Float( 0.5 ));
	Float c[9], s[9];
	double base = 0, rotated[9] = {};
	for (int32_t d = 0; d < 9; d++)
		c[d] = cos( Float( deg + d - 4 ) * Float( 0.0174532925199433 ) ), s[d] = sin( Float( deg + d - 4 ) * Float( 0.0174532925199433 ) );
	for (Index i = 0; i < prims; i += step2)
	{
		Vec3 p[3];
		getTri( i, p );
		base += rotArea( p, 1, 2, 1, 0 );
		for (int32_t d = 0; d < 9; d++) rotated[d] += rotArea( p, a0, a1, c[d], s[d] );
	}
	int32_t bestD = 4;
	for (int32_t d = 0; d < 9; d++) if (rotated[d] < rotated[bestD]) bestD = d;
	const int32_t chosen = (deg + bestD - 4 + 90) % 90;
	angle = Float( chosen ) * Float( 0.0174532925199433 );
	return chosen != 0 && rotated[bestD] < base * 0.97;
}

// TLAS over BLASses of the same layout. BVH derives from BVHBase without offset, which makes the cast of the array safe.
TEMPLATED void BVH<Float, Index>::Build( BLASInstance* insts, const Index instCount, BVH** blasses, const Index bCount )
{
	Build( insts, instCount, (BVHBase<Float, Index>**)blasses, bCount );
}

TEMPLATED void BVH<Float, Index>::BuildQuick( const Vertex* v, const Index p ) { BuildQuick( Slice( v, p * 3, sizeof( Vertex ) ) ); }
TEMPLATED void BVH<Float, Index>::BuildQuick( const Slice& vertices )
{
	// Basic single-function BVH builder, using mid-point splits.
	BVH_FATAL_ERROR_IF( vertices.count < 3, "BVH::BuildQuick( .. ), primCount == 0." );
	const Index primCount = (Index)(vertices.count / 3);
	ReserveNodes( primCount * 2 );
	SetInput( vertices, 0, primCount ); // note: we're not copying this data; don't delete.
	bvhOverIndices = false, bvhOverAabbs = false;
	idxCount = triCount = primCount, newNodePtr = 2;
	// assign all triangles to the root node
	BVHNode& root = bvhNode[0];
	root.leftFirst = 0, root.triCount = triCount, root.aabbMin = Vec3( bvh_far<Float> ), root.aabbMax = Vec3( -bvh_far<Float> );
	// initialize fragments and initialize root node bounds
	for (Index i = 0; i < triCount; i++)
		fragment[i].bmin = tinybvh_xyz( tinybvh_min( tinybvh_min( verts[i * 3], verts[i * 3 + 1] ), verts[i * 3 + 2] ) ),
		fragment[i].bmax = tinybvh_xyz( tinybvh_max( tinybvh_max( verts[i * 3], verts[i * 3 + 1] ), verts[i * 3 + 2] ) ),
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
		f.bmin = tinybvh_xyz( tinybvh_min( v0, tinybvh_min( v1, v2 ) ) ), f.bmax = tinybvh_xyz( tinybvh_max( v0, tinybvh_max( v1, v2 ) ) );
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
	const Index primCount = prims > 0 ? prims : (Index)(vertices.count / 3);
	const Index splitBudget = settings.usePresplitting ? ((int)(primCount * settings.presplitFactor)) : 0;
	ReserveNodes( (primCount + splitBudget) * 2 );
	TouchNodePool( UseThreads( primCount ) ); // Build( 0, 0 ) decides threading the same way
	triCount = primCount;
	SetInput( vertices, indices, primCount );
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
	Vec3 minDim = (root.aabbMax - root.aabbMin) * Float( 1e-20f );
	Vec3 bestLMin( Float( 0 ) ), bestLMax( Float( 0 ) ), bestRMin( Float( 0 ) ), bestRMax( Float( 0 ) );
	struct Bins { Vec3 bmin[3][BVHBINS], bmax[3][BVHBINS]; Index count[3][BVHBINS]; };
	Bins bins[MT_PREP_MAX_TASKS]; // slot 0 holds the merged bins
	while (1)
	{
		while (1)
		{
			BVHNode& node = bvhNode[nodeIdx];
			if (node.triCount < 2) break; // a single primitive is always a leaf.
			// keepSplitting forces splits down to hqLeafPrims, if set; below it, SAH decides.
			const bool force = settings.keepSplitting && (hqLeafPrims == 0 || node.triCount > (Index)hqLeafPrims);
			const Float SA = node.SurfaceArea();
			if (SA == 0 && !force) break; // can't split an infinitely small node.
			// find optimal object split
			const Vec3 extent = node.aabbMax - node.aabbMin;
			const Vec3 nmin3 = node.aabbMin, rpd3 = Vec3(
				extent.x > minDim.x ? (BVHBINS / extent.x) : 0,
				extent.y > minDim.y ? (BVHBINS / extent.y) : 0,
				extent.z > minDim.z ? (BVHBINS / extent.z) : 0
			);
			auto binRange = [&]( Bins& b, const Index from, const Index to ) // process all tris for x,y and z at once
			{
				for (uint32_t a = 0; a < 3; a++) for (uint32_t i = 0; i < BVHBINS; i++)
					b.bmin[a][i] = Vec3( bvh_far<Float> ), b.bmax[a][i] = Vec3( -bvh_far<Float> ), b.count[a][i] = 0;
				for (Index i = from; i < to; i++)
				{
					const Fragment& frag = fragment[primIdx[i]];
					const Vec3 fbmin = frag.bmin, fbmax = frag.bmax;
					const Vec3 fbi = ((fbmin + fbmax) * Float( 0.5f ) - nmin3) * rpd3;
					bvhint3 bi( (int32_t)fbi.x, (int32_t)fbi.y, (int32_t)fbi.z );
					bi.x = tinybvh_clamp( bi.x, 0, BVHBINS - 1 );
					bi.y = tinybvh_clamp( bi.y, 0, BVHBINS - 1 );
					bi.z = tinybvh_clamp( bi.z, 0, BVHBINS - 1 );
					b.bmin[0][bi.x] = tinybvh_min( b.bmin[0][bi.x], fbmin );
					b.bmax[0][bi.x] = tinybvh_max( b.bmax[0][bi.x], fbmax ), b.count[0][bi.x]++;
					b.bmin[1][bi.y] = tinybvh_min( b.bmin[1][bi.y], fbmin );
					b.bmax[1][bi.y] = tinybvh_max( b.bmax[1][bi.y], fbmax ), b.count[1][bi.y]++;
					b.bmin[2][bi.z] = tinybvh_min( b.bmin[2][bi.z], fbmin );
					b.bmax[2][bi.z] = tinybvh_max( b.bmax[2][bi.z], fbmax ), b.count[2][bi.z]++;
				}
			};
			// large nodes near the root are binned in slices on the pool (don-007), fewer per level as the
			// subtree tasks take over; min, max and counts merge exactly, so the tree does not depend on it.
			const uint32_t slices = depth < 5 ? TaskCount( threadedBuild, node.triCount, MT_PREP_TASK_PRIMS, MT_PREP_MAX_TASKS >> depth ) : 1;
			if (slices > 1)
			{
				const Index first0 = node.leftFirst, count0 = node.triCount;
				ParallelFor( true, slices, [&]( uint32_t s )
				{
					binRange( bins[s], first0 + SliceStart( count0, s, slices ), first0 + SliceStart( count0, s + 1, slices ) );
				} );
				for (uint32_t s = 1; s < slices; s++) for (uint32_t a = 0; a < 3; a++) for (uint32_t i = 0; i < BVHBINS; i++)
				{
					bins[0].bmin[a][i] = tinybvh_min( bins[0].bmin[a][i], bins[s].bmin[a][i] );
					bins[0].bmax[a][i] = tinybvh_max( bins[0].bmax[a][i], bins[s].bmax[a][i] ), bins[0].count[a][i] += bins[s].count[a][i];
				}
			}
			else binRange( bins[0], node.leftFirst, node.leftFirst + node.triCount );
			const Vec3( &binMin )[3][BVHBINS] = bins[0].bmin, (&binMax)[3][BVHBINS] = bins[0].bmax;
			const Index( &count )[3][BVHBINS] = bins[0].count;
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
				if (!force)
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
				forced = (leftCount == 0 || rightCount == 0) && force;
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
			refittable = !settings.usePresplitting, hasHoles = false, orderedNodes = true, bvhOverAabbs = (verts == 0);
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
	Vec3 minDim = (bvhNode->aabbMax - bvhNode->aabbMin) * Float( 1e-20f );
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
				Index prim0 = 0, prim1 = 0;
				for (Index i = 0; i < node.triCount; i++)
				{
					const Index fi = idx[i];
					if (flag[fi]) tmpIdx[prim1] = fi, tmpBnd[prim1] = bnd[i], prim1++;
					else idx[prim0] = fi, bnd[prim0] = bnd[i], prim0++;
				}
				memcpy( idx + prim0, tmpIdx, prim1 * sizeof( Index ) );
				memcpy( bnd + prim0, tmpBnd, prim1 * sizeof( SweepBounds ) );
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
			if (threadedBuild && depth < MT_SPAWN_DEPTH && tinybvh_max( leftCount, rightCount ) > MT_SPAWN_MIN_PRIMS)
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
		refittable = !settings.usePresplitting; // presplit fragments are clipped boxes: no refit, as in Build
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
#ifndef MT_HQ_NODE_BLOCK
#define MT_HQ_NODE_BLOCK 32 // BuildHQTask takes nodes from the shared counter in blocks of this many (don-016)
#endif
#ifndef MT_HQ_SPAWN_DEPTH
#define MT_HQ_SPAWN_DEPTH 16 // BuildHQTask spawns subtrees to this depth, past MT_SPAWN_DEPTH: fewer idle threads at the end (don-016)
#endif
#ifndef MT_HQ_PART_THRESHOLD
#define MT_HQ_PART_THRESHOLD MT_HQ_BIN_THRESHOLD // BuildHQTask partitions nodes this large in the binning's slices (don-016)
#endif
TEMPLATED void BVH<Float, Index>::PrepareHQBuild( const Slice& vertices, const Index* indices, const Index prims )
{
	BVH_FATAL_ERROR_IF( vertices.count == 0, "BVH::PrepareHQBuild( .. ), zero primitives." );
	Index primCount = prims > 0 ? prims : (Index)(vertices.count / 3);
	const Index slack = primCount >> 1; // for split prims
	// room for primCount + slack fragments, and a partly used node block per task: the root, then per spawn depth min( splits above, fragments / MT_SPAWN_MIN_PRIMS )
	uint64_t blockTasks = 1;
	for (uint32_t d = 1; d <= (uint32_t)MT_HQ_SPAWN_DEPTH; d++)
		blockTasks += tinybvh_min( (uint64_t)1 << tinybvh_min( d - 1, 40u ), (uint64_t)(primCount + slack) / MT_SPAWN_MIN_PRIMS );
	ReserveNodes( primCount * 3 + (Index)blockTasks * MT_HQ_NODE_BLOCK );
	SetInput( vertices, indices, primCount ); // note: we're not copying this data; don't delete.
	idxCount = primCount + slack, triCount = primCount;
	// threading; decided here because fragment setup below is threaded too.
	threadedBuild = UseThreads( primCount );
	// leaves of up to hqLeafPrims: at least 2 * primCount / hqLeafPrims nodes, of the 3 * primCount reserved
	TouchNodePool( threadedBuild, 2 * primCount / tinybvh_max( (Index)1, (Index)hqLeafPrims ) );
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
	hasHoles = false, orderedNodes = true; // holes in the index list, and between the tasks' node blocks; Compact removes them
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
	if (!vertIdx) poly[0] = tinybvh_xyz( verts[vidx] ), poly[1] = tinybvh_xyz( verts[vidx + 1] ), poly[2] = tinybvh_xyz( verts[vidx + 2] );
	else poly[0] = tinybvh_xyz( verts[vertIdx[vidx]] ), poly[1] = tinybvh_xyz( verts[vertIdx[vidx + 1]] ), poly[2] = tinybvh_xyz( verts[vertIdx[vidx + 2]] );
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
		const Vec3 fbi = ((f.bmin + f.bmax) * Float( 0.5f ) - nmin3) * rpd3;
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
	Vec3 bestLMin( Float( 0 ) ), bestLMax( Float( 0 ) ), bestRMin( Float( 0 ) ), bestRMax( Float( 0 ) );
	BVHNode& root = bvhNode[0];
	const Float rootArea = tinybvh_halfarea( root.aabbMax - root.aabbMin );
	const Vec3 minDim = (root.aabbMax - root.aabbMin) * Float( 1e-7f ) /* don't touch, carefully picked */;
	const bool rootTask = (depth == 0);
	// node pairs from a block of this task's own: the shared counter is touched once per block (don-016).
#ifdef ENABLE_THREADED_BUILDS
	Index blockNext = 0, blockEnd = 0;
#endif
	auto AllocPair = [&]() -> Index
	{
	#ifdef ENABLE_THREADED_BUILDS
		if (threadedBuild)
		{
			if (blockNext == blockEnd) blockNext = atomicNewNodePtr->fetch_add( MT_HQ_NODE_BLOCK, std::memory_order_relaxed ), blockEnd = blockNext + MT_HQ_NODE_BLOCK;
			const Index n = blockNext;
			blockNext += 2;
			return n;
		}
	#endif
		return AllocNodePair();
	};
	// slots for n new fragments.
	auto NewFrags = [&]( const Index n ) -> Index
	{
	#ifdef ENABLE_THREADED_BUILDS
		if (threadedBuild) return atomicNextFrag->fetch_add( n, std::memory_order_relaxed );
	#endif
		return (nextFrag += n) - n;
	};
	// child bounds from idxTmp[sliceStart, A) and [B, sliceEnd), in slices: min and max are exact in any order.
	auto RefreshBounds = [&]( const Index A, const Index B, const uint32_t slices )
	{
		BVHSliceBounds<Vec3> bl[MT_HQ_MAX_SLICES], br[MT_HQ_MAX_SLICES];
		const Index nLeft = A - sliceStart, nRight = sliceEnd - B;
		ParallelFor( true, slices, [&]( uint32_t t )
		{
			Vec3 lmin( bvh_far<Float> ), lmax( -bvh_far<Float> ), rmin( bvh_far<Float> ), rmax( -bvh_far<Float> );
			for (Index i = sliceStart + SliceStart( nLeft, t, slices ), end = sliceStart + SliceStart( nLeft, t + 1, slices ); i < end; i++)
				lmin = tinybvh_min( lmin, fragment[idxTmp[i]].bmin ), lmax = tinybvh_max( lmax, fragment[idxTmp[i]].bmax );
			for (Index i = B + SliceStart( nRight, t, slices ), end = B + SliceStart( nRight, t + 1, slices ); i < end; i++)
				rmin = tinybvh_min( rmin, fragment[idxTmp[i]].bmin ), rmax = tinybvh_max( rmax, fragment[idxTmp[i]].bmax );
			bl[t].bmin = lmin, bl[t].bmax = lmax, br[t].bmin = rmin, br[t].bmax = rmax;
		} );
		bestLMin = bestRMin = Vec3( bvh_far<Float> ), bestLMax = bestRMax = Vec3( -bvh_far<Float> );
		for (uint32_t t = 0; t < slices; t++)
			bestLMin = tinybvh_min( bestLMin, bl[t].bmin ), bestLMax = tinybvh_max( bestLMax, bl[t].bmax ),
			bestRMin = tinybvh_min( bestRMin, br[t].bmin ), bestRMax = tinybvh_max( bestRMax, br[t].bmax );
	};
	// keepSplitting: subdivide a node that SAH would leave alone.
	auto ForceSplitHQ = [&]( const BVHNode& n, Index& A, Index& B )
	{
		const Index first = n.leftFirst, count = n.triCount, A0 = A, B0 = B;
		const uint32_t axis = tinybvh_maxdim( n.aabbMax - n.aabbMin );
		const Float pos2 = n.aabbMin[axis] + n.aabbMax[axis]; // doubled midpoint, for doubled centroids
		for (Index i = first; i < first + count; i++)
			if (fragment[primIdx[i]].bmin[axis] + fragment[primIdx[i]].bmax[axis] < pos2) idxTmp[A++] = primIdx[i]; else idxTmp[--B] = primIdx[i];
		if (A == A0 || B == B0) // degenerate node: halve the range instead
		{
			A = A0, B = B0;
			for (Index i = 0; i < count; i++) if (i < (count >> 1)) idxTmp[A++] = primIdx[first + i]; else idxTmp[--B] = primIdx[first + i];
		}
		RefreshBounds( A, B, 1 );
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
			uint32_t partSlices = 1; // nodes of MT_HQ_PART_THRESHOLD fragments: partition and copy back in the binning's slices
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
				partSlices = node.triCount >= (Index)MT_HQ_PART_THRESHOLD ? slices : 1;
				if (slices > 1 && !sliceBox)
				{
					sliceBox = (BinBox*)AlignedAlloc( maxSliceBins * sizeof( BinBox ) );
					sliceCnt = (Index*)AlignedAlloc( maxSliceBins * sizeof( Index ) );
					sliceOut = (Index*)AlignedAlloc( maxSliceBins * sizeof( Index ) );
				}
				const Index first0 = node.leftFirst, count0 = node.triCount; // slice s: [first0 + SliceStart( count0, s, slices ), ..)
				// the slices' bins of axis a, reduced in slice order into box, cnt and out (if any).
				auto GatherSlices = [&]( const uint32_t a, BinBox* box, Index* cnt, Index* out )
				{
					for (uint32_t i = 0; i < binCount; i++) BinBoxClear( box[i] ), cnt[i] = 0;
					if (out) memset( out, 0, binCount * sizeof( Index ) );
					for (uint32_t s = 0; s < slices; s++) for (uint32_t i = 0; i < binCount; i++)
					{
						const size_t k = ((size_t)s * 3 + a) * binCount + i;
						BinBoxMerge( box[i], sliceBox[k] ), cnt[i] += sliceCnt[k];
						if (out) out[i] += sliceOut[k];
					}
				};
				if (slices == 1) BinObjects( first0, first0 + count0, nmin3, rpd3, binCount, binBox[0], count[0], MAXHQBINS );
				else
				{
					ParallelFor( true, slices, [&]( uint32_t s )
					{
						const size_t slot = (size_t)s * 3 * binCount;
						BinObjects( first0 + SliceStart( count0, s, slices ), first0 + SliceStart( count0, s + 1, slices ), nmin3, rpd3, binCount, sliceBox + slot, sliceCnt + slot, binCount );
					} );
					for (uint32_t a = 0; a < 3; a++) GatherSlices( a, binBox[a], count[a], 0 );
				}
				// calculate per-split totals
				Float noSplitCost = NoSplitCostSAH( node.triCount );
				Float splitCost = noSplitCost, rSAV = 1.0f / node.SurfaceArea();
				uint32_t bestAxis = 0, bestPos = 0, axisMask = 0;
				for (int32_t a = 0; a < 3; a++) if ((node.aabbMax[a] - node.aabbMin[a]) > minDim[a]) axisMask |= 1u << a;
				auto SetBest = [&]( const BinBox& l, const BinBox& r ) { bestLMin = BinBoxMin( l ), bestLMax = BinBoxMax( l ), bestRMin = BinBoxMin( r ), bestRMax = BinBoxMax( r ); };
				for (int32_t a = 0; a < 3; a++) if (axisMask & (1u << a))
					SweepBins( binBox[a], count[a], count[a], binCount, rSAV, [&]( uint32_t i, const BinBox& l, Index, const BinBox& r, Index, Float C )
					{
						if (C >= splitCost) return; // NaN costs pass this test
						splitCost = C, bestAxis = a, bestPos = i, SetBest( l, r );
					} );
				// consider a spatial split
				bool spatial = false;
				Index bestNL = 0, bestNR = 0, budget = sliceEnd - sliceStart;
				const Float spatialOverlap = tinybvh_halfarea( bestLMax - bestRMin ) / rootArea;
				auto planeDist = [&]( int32_t a ) { return (node.aabbMax[a] - node.aabbMin[a]) / (binCount * 0.9999f); };
				if (budget > node.triCount && (spatialOverlap > settings.minSpatialOverlap || splitCost >= noSplitCost))
				{
					Float minSplitCost = splitCost * 0.985f; // don't accept a spatial split for minimal gain
					// Skip smallest axis; winning spatial splits almost never lie on it.
					const Vec3 extent = node.aabbMax - node.aabbMin;
					const uint32_t smallest = extent.x < extent.y ? (extent.x < extent.z ? 0 : 2) : (extent.y < extent.z ? 1 : 2);
					uint32_t spatialMask = axisMask;
					if (settings.spatialSkipSmallestAxis && (spatialMask & ~(1u << smallest))) spatialMask &= ~(1u << smallest);
					if (slices > 1) ParallelFor( true, slices * 3, [&]( uint32_t task )
					{
						const uint32_t s = task / 3;
						const int32_t a = (int32_t)(task % 3);
						const size_t slot = (size_t)task * binCount; // == (s * 3 + a) * binCount
						if (spatialMask & (1u << a)) BinSpatial( first0 + SliceStart( count0, s, slices ), first0 + SliceStart( count0, s + 1, slices ),
							a, node.aabbMin[a], planeDist( a ), binCount, sliceBox + slot, sliceCnt + slot, sliceOut + slot );
					} );
					for (int32_t a = 0; a < 3; a++) if (spatialMask & (1u << a))
					{
						BinBox sbinBox[MAXHQBINS];
						Index countIn[MAXHQBINS], countOut[MAXHQBINS];
						if (slices == 1) BinSpatial( first0, first0 + count0, a, node.aabbMin[a], planeDist( a ), binCount, sbinBox, countIn, countOut );
						else GatherSlices( a, sbinBox, countIn, countOut );
						SweepBins( sbinBox, countIn, countOut, binCount, rSAV, [&]( uint32_t i, const BinBox& l, Index lN, const BinBox& r, Index rN, Float C )
						{
							if (!(C < minSplitCost && lN + rN < budget && lN > 0 && rN > 0)) return;
							spatial = true, minSplitCost = splitCost = C, bestAxis = a, bestPos = i, SetBest( l, r );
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
				if (forced) ForceSplitHQ( node, A, B ); // keepSplitting: no split beats a leaf; split anyway.
				else
				{
					// double-buffered partition. Side: 0 left, 1 right, 2 straddler; a straddler becomes 3 split, 4 whole left or 5 whole right.
					const Float rPlaneDist = 1.0f / planeDist( bestAxis ), nodeMin = node.aabbMin[bestAxis], rpd = rpd3[bestAxis], nmin = nmin3[bestAxis];
					auto Side = [spatial, bestAxis, bestPos, binCount, nmin, rpd, nodeMin, rPlaneDist]( const Fragment& f ) -> uint8_t // by value: kept in registers
					{
						if (!spatial)
						{
							const int32_t bi = (int32_t)(((f.bmin[bestAxis] + f.bmax[bestAxis]) * 0.5f - nmin) * rpd);
							return tinybvh_clamp( bi, 0, binCount - 1 ) <= (int32_t)bestPos ? 0 : 1;
						}
						const uint32_t bin1 = (uint32_t)tinybvh_max( (f.bmin[bestAxis] - nodeMin) * rPlaneDist, Float( 0 ) );
						const uint32_t bin2 = (uint32_t)tinybvh_max( (f.bmax[bestAxis] - nodeMin) * rPlaneDist, Float( 0 ) );
						return bin2 <= bestPos ? 0 : (bin1 > bestPos ? 1 : 2);
					};
					// unsplitting: a straddler goes whole to one side if that costs no more than splitting it.
					auto Unsplit = [&]( const Fragment& f ) -> uint8_t
					{
						if (bestNR > 1)
						{
							const Vec3 lmin = tinybvh_min( bestLMin, f.bmin ), lmax = tinybvh_max( bestLMax, f.bmax );
							const Float C = SplitCostSAH( rSAV, tinybvh_halfarea( lmax - lmin ), bestNL, tinybvh_halfarea( bestRMax - bestRMin ), bestNR - 1 );
							if (C <= splitCost) { bestNR--, splitCost = C, bestLMin = lmin, bestLMax = lmax; return 4; }
						}
						if (bestNL > 1)
						{
							const Vec3 rmin = tinybvh_min( bestRMin, f.bmin ), rmax = tinybvh_max( bestRMax, f.bmax );
							const Float C = SplitCostSAH( rSAV, tinybvh_halfarea( bestLMax - bestLMin ), bestNL - 1, tinybvh_halfarea( rmax - rmin ), bestNR );
							if (C <= splitCost) { bestNL--, splitCost = C, bestRMin = rmin, bestRMax = rmax; return 5; }
						}
						return 3;
					};
					if (partSlices == 1 && !spatial) for (Index i = first0; i < first0 + count0; i++)
						if (Side( fragment[primIdx[i]] ) == 0) idxTmp[A++] = primIdx[i]; else idxTmp[--B] = primIdx[i];
					else if (partSlices == 1) for (Index i = first0; i < first0 + count0; i++)
					{
						const Index fragIdx = primIdx[i];
						uint8_t c = Side( fragment[fragIdx] );
						if (c == 2 && (c = Unsplit( fragment[fragIdx] )) == 3)
						{
							ALIGNED( 64 ) Fragment part1, part2; // keep all clipping in a single cacheline.
							const uint32_t valid = SplitFrag( fragment[fragIdx], part1, part2, bestAxis, bestLMax[bestAxis] );
							if (valid == 3)
							{
								const Index newFragIdx = NewFrags( 1 );
								fragment[fragIdx] = part1, idxTmp[A++] = fragIdx;
								fragment[newFragIdx] = part2, idxTmp[--B] = newFragIdx;
								continue;
							}
							c = (valid & 1) ? 4 : 5; // didn't work out: keep it whole, on a non-empty side.
						}
						if (c == 0 || c == 4) idxTmp[A++] = fragIdx; else idxTmp[--B] = fragIdx;
					}
					else
					{
						// in slices, with the serial loop's exact output (don-016): sides, then the straddlers unsplit in order and
						// clipped, then each slice's first slot on either side from per-slice counts, new fragments in serial order.
						uint8_t* code = (uint8_t*)AlignedAlloc( count0 );
						Index* strad = spatial ? (Index*)AlignedAlloc( count0 * sizeof( Index ) ) : 0; // slice t lists its straddlers from SliceStart( t )
						Index nS[MT_HQ_MAX_SLICES], kBase[MT_HQ_MAX_SLICES + 1], nB[MT_HQ_MAX_SLICES], nL[MT_HQ_MAX_SLICES], nR[MT_HQ_MAX_SLICES];
						ParallelFor( true, slices, [&]( uint32_t t )
						{
							const Index from = SliceStart( count0, t, slices ), to = SliceStart( count0, t + 1, slices );
							Index n = 0, l = 0;
							for (Index i = from; i < to; i++)
							{
								const uint8_t c = code[i] = Side( fragment[primIdx[first0 + i]] );
								l += c == 0;
								if (c == 2) strad[from + n++] = i;
							}
							nS[t] = n, nL[t] = l, nR[t] = to - from - l - n, nB[t] = 0;
						} );
						kBase[0] = 0;
						for (uint32_t t = 0; t < slices; t++) kBase[t + 1] = kBase[t] + nS[t];
						Fragment* part2 = 0;
						if (spatial)
						{
							const Index straddlers = tinybvh_max( (Index)1, kBase[slices] );
							Float* splitAt = (Float*)AlignedAlloc( straddlers * sizeof( Float ) );
							part2 = (Fragment*)AlignedAlloc( straddlers * sizeof( Fragment ) );
							for (uint32_t t = 0; t < slices; t++) for (Index j = 0; j < nS[t]; j++)
							{
								const Index i = strad[SliceStart( count0, t, slices ) + j];
								if ((code[i] = Unsplit( fragment[primIdx[first0 + i]] )) == 3) splitAt[kBase[t] + j] = bestLMax[bestAxis];
							}
							ParallelFor( true, slices, [&]( uint32_t t )
							{
								Index n = 0, l = 0, r = 0;
								for (Index j = 0; j < nS[t]; j++)
								{
									const Index i = strad[SliceStart( count0, t, slices ) + j], fragIdx = primIdx[first0 + i];
									ALIGNED( 64 ) Fragment part1, p2; // keep all clipping in a single cacheline.
									const uint32_t valid = code[i] == 3 ? SplitFrag( fragment[fragIdx], part1, p2, bestAxis, splitAt[kBase[t] + j] ) : 0;
									if (valid == 3) fragment[fragIdx] = part1, part2[kBase[t] + j] = p2, n++;
									else if (code[i] == 3) code[i] = (valid & 1) ? 4 : 5;
									l += code[i] != 5, r += code[i] != 4;
								}
								nB[t] = n, nL[t] += l, nR[t] += r;
							} );
							AlignedFree( splitAt );
						}
						Index splits = 0, offL[MT_HQ_MAX_SLICES], offR[MT_HQ_MAX_SLICES], fBase[MT_HQ_MAX_SLICES];
						for (uint32_t t = 0; t < slices; t++) splits += nB[t];
						Index newFrag = splits ? NewFrags( splits ) : 0;
						for (uint32_t t = 0; t < slices; t++) offL[t] = A, offR[t] = B, fBase[t] = newFrag, A += nL[t], B -= nR[t], newFrag += nB[t];
						ParallelFor( true, slices, [&]( uint32_t t )
						{
							Index l = offL[t], r = offR[t], nf = fBase[t], k = kBase[t];
							for (Index i = SliceStart( count0, t, slices ), end = SliceStart( count0, t + 1, slices ); i < end; i++)
							{
								const Index fragIdx = primIdx[first0 + i];
								const uint8_t c = code[i];
								if (c == 0 || c == 4) idxTmp[l++] = fragIdx;
								else if (c == 1 || c == 5) idxTmp[--r] = fragIdx;
								else fragment[nf] = part2[k], idxTmp[l++] = fragIdx, idxTmp[--r] = nf++;
								if (c >= 3) k++;
							}
						} );
						AlignedFree( code ), AlignedFree( strad ), AlignedFree( part2 );
					}
					// for spatial splits, we fully refresh the bounds: clipping is never fully stable..
					if (spatial) RefreshBounds( A, B, partSlices );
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
				RefreshBounds( A, B, 1 );
			}
			// copy back slice data
			if (partSlices > 1) ParallelFor( true, partSlices, [&]( uint32_t t )
			{
				const Index n = sliceEnd - sliceStart, from = sliceStart + SliceStart( n, t, partSlices ), to = sliceStart + SliceStart( n, t + 1, partSlices );
				memcpy( primIdx + from, idxTmp + from, (to - from) * sizeof( Index ) );
			} );
			else memcpy( primIdx + sliceStart, idxTmp + sliceStart, (sliceEnd - sliceStart) * sizeof( Index ) );
			if (leftCount == 0 || rightCount == 0)
			{
				// one side is empty (NaN costs in a box without area, or straddlers that could not be split): a leaf at
				// the start of the slice, which for the root is the start of the index array.
				if (leftCount == 0) memcpy( primIdx + sliceStart, idxTmp + B, rightCount * sizeof( Index ) );
				node.leftFirst = sliceStart, node.triCount = leftCount + rightCount;
				FinalizeLeaf( node );
				node.aabbMin = tinybvh_min( bestLMin, bestRMin );
				node.aabbMax = tinybvh_max( bestLMax, bestRMax );
				break;
			}
			const Index leftChildIdx = AllocPair();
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
			if (threadedBuild && depth < MT_HQ_SPAWN_DEPTH && tinybvh_max( leftCount, rightCount ) > MT_SPAWN_MIN_PRIMS)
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
	if (vertIdx) v0 = tinybvh_xyz( verts[vertIdx[vidx]] ), v1 = tinybvh_xyz( verts[vertIdx[vidx + 1]] ), v2 = tinybvh_xyz( verts[vertIdx[vidx + 2]] );
	else v0 = tinybvh_xyz( verts[vidx] ), v1 = tinybvh_xyz( verts[vidx + 1] ), v2 = tinybvh_xyz( verts[vidx + 2] );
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

// EPO ("On Quality Metrics of Bounding Volume Hierarchies", Aila et al., 2013): the SAH, blended with the
// cost of triangle area that lies inside a node's box while it belongs to another subtree. A triangle
// counts once per node, with its area inside that node's box, however many references it has: spatial
// splits and presplitting give it several. It is foreign to a node when none of its references lie in
// the node's subtree. The normalizer is the area of the triangles the tree references, each once.
// tiny_bvh_x86_float.h overloads tinybvh_tri_inside_box with an SSE version for float.
TEMPLATED Float BVH<Float, Index>::EPOCost( const Index nodeIdx, uint32_t ) const
{
	BVH_FATAL_ERROR_IF( bvhNode == 0, "BVH::EPOCost( .. ), bvhNode == 0." );
	BVH_FATAL_ERROR_IF( verts == 0, "BVH::EPOCost( .. ), bvh has no vertex data." );
	// the whole tree in pre-order: the subtree of list[i] is the range [i, end[i]); at[] is the inverse.
	Index* list = (Index*)AlignedAlloc( (size_t)usedNodes * 3 * sizeof( Index ) ), * at = list + usedNodes, * end = at + usedNodes;
	const Index count = CollectNodes( 0, list, usedNodes );
	for (Index i = 0; i < count; i++) at[list[i]] = i;
	for (Index i = count; i-- > 0; ) end[i] = bvhNode[list[i]].isLeaf() ? i + 1 : end[at[bvhNode[list[i]].leftFirst + 1]];
	// per triangle, the list positions of the leaves that reference it.
	Index* refStart = (Index*)AlignedAlloc( ((size_t)triCount + 1) * sizeof( Index ) );
	memset( refStart, 0, ((size_t)triCount + 1) * sizeof( Index ) );
	for (Index i = 0; i < count; i++) if (bvhNode[list[i]].isLeaf())
	{
		const BVHNode& n = bvhNode[list[i]];
		for (Index j = 0; j < n.triCount; j++)
		{
			BVH_FATAL_ERROR_IF( primIdx[n.leftFirst + j] >= triCount, "BVH::EPOCost( .. ), primitive index past triCount." );
			refStart[primIdx[n.leftFirst + j] + 1]++;
		}
	}
	for (Index t = 0; t < triCount; t++) refStart[t + 1] += refStart[t];
	Index* refAt = (Index*)AlignedAlloc( ((size_t)refStart[triCount] + 1) * sizeof( Index ) );
	for (Index i = 0; i < count; i++) if (bvhNode[list[i]].isLeaf())
	{
		const BVHNode& n = bvhNode[list[i]];
		for (Index j = 0; j < n.triCount; j++) refAt[refStart[primIdx[n.leftFirst + j]]++] = i;
	}
	for (Index t = triCount; t > 0; t--) refStart[t] = refStart[t - 1];
	refStart[0] = 0;
	// the SAH term, over slices of the node list; only a whole tree has one.
	const uint32_t tasks = (uint32_t)tinybvh_min( (Index)BVH_METRIC_TASKS, count );
	ALIGNED( 64 ) double epo[BVH_METRIC_TASKS] = {}, sah[BVH_METRIC_TASKS] = {}, area[BVH_METRIC_TASKS] = {};
	if (nodeIdx == 0) ParallelFor( PoolAvailable(), tasks, [&]( uint32_t task )
	{
		double s = 0;
		for (Index i = SliceStart( count, task, tasks ), last = SliceStart( count, task + 1, tasks ); i < last; i++)
		{
			const BVHNode& n = bvhNode[list[i]];
			s += (n.isLeaf() ? ((double)c_int * n.triCount) : (double)c_trav) * (double)n.SurfaceArea();
		}
		sah[task] = s;
	} );
	// the EPO term, over slices of the triangles: each walks the nodes below nodeIdx whose boxes overlap its bounds.
	const uint32_t triTasks = (uint32_t)tinybvh_min( (Index)BVH_METRIC_TASKS, tinybvh_max( triCount, (Index)1 ) );
	ParallelFor( PoolAvailable(), triTasks, [&]( uint32_t task )
	{
		Index stack[TINYBVH_STACK_SIZE];
		bool stackForeign[TINYBVH_STACK_SIZE];
		double e = 0, ar = 0;
		for (Index t = SliceStart( triCount, task, triTasks ), last = SliceStart( triCount, task + 1, triTasks ); t < last; t++)
		{
			const Index r0 = refStart[t], r1 = refStart[t + 1];
			if (r0 == r1) continue; // not referenced: not part of this tree's geometry
			const Index vidx = t * 3;
			Vertex v0, v1, v2;
			if (vertIdx) v0 = verts[vertIdx[vidx]], v1 = verts[vertIdx[vidx + 1]], v2 = verts[vertIdx[vidx + 2]];
			else v0 = verts[vidx], v1 = verts[vidx + 1], v2 = verts[vidx + 2];
			const Float full = Float( 0.5 ) * tinybvh_length( tinybvh_cross( tinybvh_xyz( v1 - v0 ), tinybvh_xyz( v2 - v0 ) ) );
			ar += (double)full;
			if (!(full > 0)) continue; // no area to overlap anything with
			const Vec3 tmin = tinybvh_xyz( tinybvh_min( tinybvh_min( v0, v1 ), v2 ) );
			const Vec3 tmax = tinybvh_xyz( tinybvh_max( tinybvh_max( v0, v1 ), v2 ) );
			Index node = nodeIdx, stackPtr = 0;
			bool foreign = false; // true: no reference of the triangle in this subtree, so in none below it either
			while (1)
			{
				const BVHNode& n = bvhNode[node];
				const bool down = n.aabbMin.x <= tmax.x && n.aabbMax.x >= tmin.x && n.aabbMin.y <= tmax.y &&
					n.aabbMax.y >= tmin.y && n.aabbMin.z <= tmax.z && n.aabbMax.z >= tmin.z;
				if (down && !foreign)
				{
					const Index first = at[node], past = end[first];
					foreign = true;
					for (Index r = r0; r < r1 && foreign; r++) foreign = refAt[r] < first || refAt[r] >= past;
				}
				if (down && foreign)
				{
					// no early out on a zero area: for a triangle in a box face, clipping in floats can find
					// area in a child box and none in its parent.
					const Float inside = tinybvh_tri_inside_box( v0, v1, v2, n.aabbMin, n.aabbMax ) ? full :
						tinybvh_clipped_tri_area<Float>( tinybvh_xyz( v0 ), tinybvh_xyz( v1 ), tinybvh_xyz( v2 ), n.aabbMin, n.aabbMax );
					e += (n.isLeaf() ? ((double)c_int * n.triCount) : (double)c_trav) * (double)inside;
				}
				if (down && !n.isLeaf())
				{
					BVH_FATAL_ERROR_IF( stackPtr == TINYBVH_STACK_SIZE, "BVH::EPOCost( .. ), tree too deep." );
					stackForeign[stackPtr] = foreign, stack[stackPtr++] = n.leftFirst + 1, node = n.leftFirst;
					continue;
				}
				if (stackPtr == 0) break;
				stackPtr--, node = stack[stackPtr], foreign = stackForeign[stackPtr];
			}
		}
		epo[task] = e, area[task] = ar;
	} );
	double epoSum = 0, sahSum = 0, areaSum = 0;
	for (uint32_t i = 0; i < triTasks; i++) epoSum += epo[i], areaSum += area[i];
	for (uint32_t i = 0; i < tasks; i++) sahSum += sah[i];
	AlignedFree( refAt ), AlignedFree( refStart ), AlignedFree( list );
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
		FitLeafBounds( left ), FitLeafBounds( right );
	}
	AlignedFree( reachable );
	usedNodes = newNodePtr, leafsSplit = maxPrims;
}

// Fit a leaf split off a larger one, which has that one's box, to its primitives clipped to the box.
TEMPLATED void BVH<Float, Index>::FitLeafBounds( BVHNode& node ) const
{
	if (!isTLAS() && (bvhOverAabbs || !verts)) return; // custom geometry or boxes: no primitive bounds here
	Vec3 bmin( bvh_far<Float> ), bmax( -bvh_far<Float> );
	for (Index i = 0; i < node.triCount; i++)
	{
		const Index prim = primIdx[node.leftFirst + i];
		Vec3 pmin, pmax;
		if (isTLAS()) { pmin = instList[prim].aabbMin, pmax = instList[prim].aabbMax; }
		else
		{
			Vec3 v[3];
			for (uint32_t k = 0; k < 3; k++) v[k] = tinybvh_xyz( verts[vertIdx ? vertIdx[prim * 3 + k] : prim * 3 + k] );
			pmin = tinybvh_min( v[0], tinybvh_min( v[1], v[2] ) ), pmax = tinybvh_max( v[0], tinybvh_max( v[1], v[2] ) );
			const bool inside = pmin.x >= node.aabbMin.x && pmin.y >= node.aabbMin.y && pmin.z >= node.aabbMin.z &&
				pmax.x <= node.aabbMax.x && pmax.y <= node.aabbMax.y && pmax.z <= node.aabbMax.z;
			if (!inside)
			{
				// Sutherland-Hodgman in double against the six planes of the box, each moved out by a few Float steps of
				// the triangle on that axis: the builder clips in Float, so a part of it can lie just outside the box (a
				// wall in a flat box). Rounding can make a plane add more than one vertex; if the polygon outgrows its
				// buffer, or vanishes, the triangle's box is used instead.
				double poly[2][16][3], mag = 0, amag[3] = { 0, 0, 0 };
				uint32_t n = 3, cur = 0;
				bool ok = true;
				for (uint32_t k = 0; k < 3; k++) for (uint32_t a = 0; a < 3; a++) poly[0][k][a] = (double)v[k][a], amag[a] = tinybvh_max( amag[a], fabs( (double)v[k][a] ) );
				for (uint32_t a = 0; a < 3; a++) amag[a] = tinybvh_max( amag[a], tinybvh_max( fabs( (double)node.aabbMin[a] ), fabs( (double)node.aabbMax[a] ) ) ), mag = tinybvh_max( mag, amag[a] );
				// pads: the clip's rounding (in double, at the scale of the vertices) and the rounding to Float
				const double err = 64 * 2.220446049250313e-16 * mag, rel = sizeof( Float ) == 4 ? 2.5e-7 : 4.5e-16;
				for (uint32_t plane = 0; plane < 6 && ok; plane++)
				{
					const uint32_t a = plane >> 1;
					const double sign = (plane & 1) ? -1.0 : 1.0;
					const double pos = (double)((plane & 1) ? node.aabbMax[a] : node.aabbMin[a]) - sign * (err + 4 * rel * amag[a]);
					const double ( *in )[3] = poly[cur];
					double ( *out )[3] = poly[cur ^ 1];
					uint32_t m = 0;
					for (uint32_t k = 0; k < n && ok; k++)
					{
						const double* p = in[k], * q = in[k + 1 < n ? k + 1 : 0];
						const double dp = (p[a] - pos) * sign, dq = (q[a] - pos) * sign; // >= 0: inside
						if (m + 2 > 16) { ok = false; break; }
						if (dp >= 0) out[m][0] = p[0], out[m][1] = p[1], out[m][2] = p[2], m++;
						if ((dp >= 0) != (dq >= 0))
						{
							const double t = dp / (dp - dq);
							for (uint32_t c = 0; c < 3; c++) out[m][c] = p[c] + (q[c] - p[c]) * t;
							out[m++][a] = pos;
						}
					}
					n = m, cur ^= 1;
					if (n == 0) ok = false;
				}
				if (ok)
				{
					for (uint32_t a = 0; a < 3; a++)
					{
						double lo = 1e300, hi = -1e300;
						for (uint32_t k = 0; k < n; k++) lo = tinybvh_min( lo, poly[cur][k][a] ), hi = tinybvh_max( hi, poly[cur][k][a] );
						pmin[a] = (Float)(lo - err - fabs( lo ) * rel), pmax[a] = (Float)(hi + err + fabs( hi ) * rel);
					}
				}
			}
		}
		bmin = tinybvh_min( bmin, pmin ), bmax = tinybvh_max( bmax, pmax );
	}
	// never grow the box
	bmin = tinybvh_max( bmin, node.aabbMin ), bmax = tinybvh_min( bmax, node.aabbMax );
	if (bmin.x <= bmax.x && bmin.y <= bmax.y && bmin.z <= bmax.z) node.aabbMin = bmin, node.aabbMax = bmax;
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
	bool shrunk = false;
	for (Index i = 2; i < usedNodes; i++) if (bvhNode[i].isLeaf())
	{
		Index first = bvhNode[i].leftFirst, & count = bvhNode[i].triCount;
		for (Index j = 0; j < count; j++) for (Index prim0 = primIdx[first + j], k = j + 1; k < count; k++)
		{
			const Index prim1 = primIdx[first + k];
			if (prim0 == prim1) primIdx[first + k] = primIdx[first + --count], shrunk = true;
		}
	}
	if (!shrunk) return;
	// close the gaps this left, so subtree prims stay contiguous (CombineLeafs and FitLeafs rely on it):
	// leaf ranges are disjoint, so moving them down in order of their first entry is safe in place.
	Index* leaves = (Index*)AlignedAlloc( 2 * (size_t)usedNodes * sizeof( Index ) ), * stack = leaves + usedNodes;
	Index leafCount = 0, stackPtr = 0;
	stack[stackPtr++] = 0;
	while (stackPtr)
	{
		const BVHNode& n = bvhNode[stack[--stackPtr]];
		if (n.isLeaf()) leaves[leafCount++] = stack[stackPtr];
		else stack[stackPtr++] = n.leftFirst, stack[stackPtr++] = n.leftFirst + 1;
	}
	std::sort( leaves, leaves + leafCount, [&]( Index a, Index b ) { return bvhNode[a].leftFirst < bvhNode[b].leftFirst; } );
	for (Index l = 0, at = 0; l < leafCount; l++)
	{
		BVHNode& n = bvhNode[leaves[l]];
		memmove( primIdx + at, primIdx + n.leftFirst, n.triCount * sizeof( Index ) );
		n.leftFirst = at, at += n.triCount;
	}
	AlignedFree( leaves );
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
// Refit on the pool, one node: a leaf from its triangles, an interior node from its children.
TEMPLATED TINYBVH_FORCEINLINE void BVH<Float, Index>::RefitNode( BVHNode& node )
{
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
		node.aabbMin = tinybvh_xyz( bmin ), node.aabbMax = tinybvh_xyz( bmax );
		return;
	}
	// interior node: adjust to child bounds
	const BVHNode& left = bvhNode[node.leftFirst], & right = bvhNode[node.leftFirst + 1];
	node.aabbMin = tinybvh_min( left.aabbMin, right.aabbMin );
	node.aabbMax = tinybvh_max( left.aabbMax, right.aabbMax );
}
TEMPLATED void BVH<Float, Index>::Refit( const Index /* unused */ )
{
	BVH_FATAL_ERROR_IF( !refittable, "BVH::Refit( .. ), refitting an SBVH or pre-splitted BVH." );
	BVH_FATAL_ERROR_IF( bvhNode == 0, "BVH::Refit( .. ), bvhNode == 0." );
	BVH_FATAL_ERROR_IF( hasHoles, "BVH::Refit( .. ), bvh may have holes." );
	BVH_FATAL_ERROR_IF( isTLAS(), "BVH::Refit( .. ), do not refit a TLAS, use Build(..)." );
	BVH_FATAL_ERROR_IF( !verts, "BVH::Refit( .. ), bvh has no vertex data." );
	if (oriented && sourceVerts) RotateVertices( sourceVerts ); // the caller's vertices moved: rotate them again
	if (!orderedNodes) Compact(); // the backward sweep below requires children to follow their parents
	if (FitBottomUp( [&]( BVHNode& node ) { RefitNode( node ); } ))
	{
		aabbMin = bvhNode[0].aabbMin, aabbMax = bvhNode[0].aabbMax;
		return;
	}
	// serial: the same work as RefitNode, written out; gcc 15 runs this loop 10-15% slower through RefitNode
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
			node.aabbMin = tinybvh_xyz( bmin ), node.aabbMax = tinybvh_xyz( bmax );
			continue;
		}
		// interior node: adjust to child bounds
		const BVHNode& left = bvhNode[node.leftFirst], & right = bvhNode[node.leftFirst + 1];
		node.aabbMin = tinybvh_min( left.aabbMin, right.aabbMin );
		node.aabbMax = tinybvh_max( left.aabbMax, right.aabbMax );
	}
	aabbMin = bvhNode[0].aabbMin, aabbMax = bvhNode[0].aabbMax;
}

// Box BVHs (don-014): RefitAABB and OverlapPairs. A box build (BuildFromBounds) keeps box i in fragment i;
// both read and write the boxes there. Touching counts.
template <typename Vec3> inline bool tinybvh_boxes_touch( const Vec3& amin, const Vec3& amax, const Vec3& bmin, const Vec3& bmax )
{
	return amin.x <= bmax.x && bmin.x <= amax.x && amin.y <= bmax.y && bmin.y <= amax.y && amin.z <= bmax.z && bmin.z <= amax.z;
}

// RefitAABB: leaves take the union of their boxes, interior nodes that of their children (FitBottomUp).
TEMPLATED void BVH<Float, Index>::RefitAABB( const Vertex* aabbs )
{
	BVH_FATAL_ERROR_IF( bvhNode == 0 || fragment == 0, "BVH::RefitAABB( .. ), no box BVH; build it with BuildAABB first." );
	BVH_FATAL_ERROR_IF( !bvhOverAabbs || isTLAS(), "BVH::RefitAABB( .. ), not a BuildAABB tree; refit triangle BVHs with Refit, rebuild a TLAS." );
	BVH_FATAL_ERROR_IF( aabbs == 0, "BVH::RefitAABB( .. ), aabbs == 0." );
	BVH_FATAL_ERROR_IF( idxCount != triCount, "BVH::RefitAABB( .. ), the tree references a box more than once." );
	if (hasHoles || !orderedNodes) Compact(); // the sweep below needs every node in use, and children after parents
	const bool threads = PoolAvailable() && usedNodes >= (Index)MT_CONVERT_MIN_NODES;
	const uint32_t slices = TaskCount( threads, triCount, MT_PREP_TASK_PRIMS, MT_PREP_MAX_TASKS );
	ParallelFor( threads, slices, [&]( uint32_t s )
	{
		for (Index i = SliceStart( triCount, s, slices ), e = SliceStart( triCount, s + 1, slices ); i < e; i++)
			fragment[i].bmin = tinybvh_xyz( aabbs[i * 2] ), fragment[i].bmax = tinybvh_xyz( aabbs[i * 2 + 1] );
	} );
	auto fit = [&]( BVHNode& node )
	{
		if (node.isLeaf())
		{
			Vec3 bmin( bvh_far<Float> ), bmax( -bvh_far<Float> );
			for (Index j = 0; j < node.triCount; j++)
			{
				const Fragment& f = fragment[primIdx[node.leftFirst + j]];
				bmin = tinybvh_min( bmin, f.bmin ), bmax = tinybvh_max( bmax, f.bmax );
			}
			node.aabbMin = bmin, node.aabbMax = bmax;
			return;
		}
		const BVHNode& left = bvhNode[node.leftFirst], & right = bvhNode[node.leftFirst + 1];
		node.aabbMin = tinybvh_min( left.aabbMin, right.aabbMin ), node.aabbMax = tinybvh_max( left.aabbMax, right.aabbMax );
	};
	if (!FitBottomUp( fit )) for (int64_t i = (int64_t)usedNodes - 1; i >= 0; i--) if (i != 1) fit( bvhNode[i] );
	aabbMin = bvhNode[0].aabbMin, aabbMax = bvhNode[0].aabbMax;
}

// Refit and RefitAABB on the pool: fit( node ) on every node, children first: subtrees in parallel, each in
// post-order, then the nodes above them. Any order gives the same boxes. False: no pool, or a small tree; the
// caller then sweeps backward.
TEMPLATED template <typename F> bool BVH<Float, Index>::FitBottomUp( const F& fit )
{
	const bool threads = PoolAvailable() && usedNodes >= (Index)MT_CONVERT_MIN_NODES;
	// post-order from 'root'; an interior node at 'stopDepth' (a subtree fitted on its own) is neither entered nor fitted
	auto fitTree = [&]( const Index root, const uint32_t stopDepth )
	{
		struct Entry { Index node; uint32_t depth; bool entered; };
		constexpr uint32_t STACK = 2 * TINYBVH_STACK_SIZE + 2; // a node waiting for its children, and its sibling
		Entry stack[STACK];
		uint32_t sp = 0;
		stack[sp++] = { root, 0, false };
		while (sp)
		{
			Entry& e = stack[sp - 1];
			BVHNode& node = bvhNode[e.node];
			if (!node.isLeaf() && e.depth == stopDepth) { sp--; continue; }
			if (node.isLeaf() || e.entered) { fit( node ), sp--; continue; }
			BVH_FATAL_ERROR_IF( sp + 2 > STACK, "BVH::Refit( .. ), stack overflow; the tree is too deep." );
			e.entered = true;
			const uint32_t d = e.depth + 1;
			stack[sp++] = { node.leftFirst + 1, d, false }, stack[sp++] = { node.leftFirst, d, false };
		}
	};
	uint32_t count = 0, depth = 0;
	Index* sub = 0;
	if (threads)
	{
		const uint32_t target = 8 * TaskCount( true, usedNodes, MT_CONVERT_TASK_NODES, MT_CONVERT_MAX_TASKS );
		sub = (Index*)AlignedAlloc( 2 * (size_t)target * sizeof( Index ) );
		count = CollectSubtreeRoots( target, sub, depth );
	}
	if (count >= 2)
	{
		ParallelFor( true, count, [&]( uint32_t k ) { fitTree( sub[k], ~0u ); } );
		fitTree( 0, depth );
	}
	if (sub) AlignedFree( sub );
	return count >= 2;
}

// OverlapPairs' walk from the node pair (a, b), whose boxes touch. With SELF, 'other' is this tree, a == b
// stands for a node with itself, and pairs come out as (smaller, larger); without, (this tree's, other's).
// A node with itself gives its children with themselves and with each other; two nodes give their touching
// children pairs, descending both when neither is a leaf.
TEMPLATED template <bool SELF> void BVH<Float, Index>::PairWalk( const BVH& other, Index a, Index b, PairSink& sink ) const
{
	struct NodePair { Index a, b; };
	constexpr uint32_t STACK = 6 * TINYBVH_STACK_SIZE + 4; // a step takes one pair and adds at most four; the walk descends both trees
	NodePair stack[STACK];
	uint32_t sp = 0;
	const BVHNode* nodesB = other.bvhNode;
	const Fragment* fragB = other.fragment;
	const Index* idxB = other.primIdx;
	auto push = [&]( const Index pa, const Index pb )
	{
		BVH_FATAL_ERROR_IF( sp == STACK, "BVH::OverlapPairs( .. ), stack overflow; the tree is too deep." );
		stack[sp++] = { pa, pb };
	};
	auto add = [&]( const Index pa, const Index pb ) { if (SELF && pb < pa) sink.Add( pb, pa ); else sink.Add( pa, pb ); };
	while (1)
	{
		const BVHNode& A = bvhNode[a];
		if (SELF && a == b)
		{
			if (A.isLeaf()) for (Index i = 0; i + 1 < A.triCount; i++)
			{
				const Index pi = primIdx[A.leftFirst + i];
				const Fragment& fi = fragment[pi];
				for (Index j = i + 1; j < A.triCount; j++)
				{
					const Index pj = primIdx[A.leftFirst + j];
					const Fragment& fj = fragment[pj];
					if (tinybvh_boxes_touch( fi.bmin, fi.bmax, fj.bmin, fj.bmax )) add( pi, pj );
				}
			}
			else
			{
				const Index l = A.leftFirst, r = l + 1;
				if (tinybvh_aabbs_overlap( bvhNode[l], bvhNode[r] )) push( l, r );
				push( r, r ), push( l, l );
			}
		}
		else
		{
			const BVHNode& B = nodesB[b];
			if (A.isLeaf() && B.isLeaf()) for (Index i = 0; i < A.triCount; i++)
			{
				const Index pi = primIdx[A.leftFirst + i];
				const Fragment& fi = fragment[pi];
				if (!tinybvh_boxes_touch( fi.bmin, fi.bmax, B.aabbMin, B.aabbMax )) continue;
				for (Index j = 0; j < B.triCount; j++)
				{
					const Index pj = idxB[B.leftFirst + j];
					const Fragment& fj = fragB[pj];
					if (tinybvh_boxes_touch( fi.bmin, fi.bmax, fj.bmin, fj.bmax )) add( pi, pj );
				}
			}
			else if (A.isLeaf())
			{
				for (Index c = B.leftFirst; c < B.leftFirst + 2; c++) if (tinybvh_aabbs_overlap( A, nodesB[c] )) push( a, c );
			}
			else if (B.isLeaf())
			{
				for (Index c = A.leftFirst; c < A.leftFirst + 2; c++) if (tinybvh_aabbs_overlap( bvhNode[c], B )) push( c, b );
			}
			else for (Index ca = A.leftFirst; ca < A.leftFirst + 2; ca++) for (Index cb = B.leftFirst; cb < B.leftFirst + 2; cb++)
				if (tinybvh_aabbs_overlap( bvhNode[ca], nodesB[cb] )) push( ca, cb );
		}
		if (!sp) break;
		sp--, a = stack[sp].a, b = stack[sp].b;
	}
}

TEMPLATED uint64_t BVH<Float, Index>::OverlapPairs( Index* pairs, const uint64_t capacity ) const { return OverlapPairsFrom( *this, true, pairs, capacity ); }
TEMPLATED uint64_t BVH<Float, Index>::OverlapPairs( const BVH& other, Index* pairs, const uint64_t capacity ) const { return OverlapPairsFrom( other, false, pairs, capacity ); }

// Serial: one walk from the root pair. On the pool: the top of the walk is expanded breadth-first into node
// pairs, the same steps the walk would take, until there are enough to share out; jobs then take them one
// at a time. Each pair's walk is independent, so together they list every pair once.
TEMPLATED uint64_t BVH<Float, Index>::OverlapPairsFrom( const BVH& other, const bool self, Index* pairs, const uint64_t capacity ) const
{
	BVH_FATAL_ERROR_IF( capacity && !pairs, "BVH::OverlapPairs( .. ), a capacity without an array." );
	BVH_FATAL_ERROR_IF( bvhNode && triCount && (!bvhOverAabbs || !fragment), "BVH::OverlapPairs( .. ), not a box BVH; build it with BuildAABB." );
	BVH_FATAL_ERROR_IF( other.bvhNode && other.triCount && (!other.bvhOverAabbs || !other.fragment), "BVH::OverlapPairs( .. ), 'other' is not a box BVH; build it with BuildAABB." );
	if (!bvhNode || !triCount || !other.bvhNode || !other.triCount) return 0;
	if (!self && !tinybvh_aabbs_overlap( bvhNode[0], other.bvhNode[0] )) return 0;
	constexpr Index MT_PAIR_MIN_PRIMS = 8192; // smaller sets take well under a millisecond on one thread
	const bool threads = PoolAvailable() && triCount + (self ? 0 : other.triCount) >= MT_PAIR_MIN_PRIMS;
	if (!threads)
	{
		PairSink sink( pairs, capacity, 0 );
		if (self) PairWalk<true>( *this, 0, 0, sink ); else PairWalk<false>( other, 0, 0, sink );
		return sink.count;
	}
	struct NodePair { Index a, b; };
	constexpr uint32_t JOBS = MT_CONVERT_MAX_TASKS, TARGET = 16 * JOBS, CAP = 4 * TARGET + 4; // a round adds at most 4 per pair
	NodePair* buf = (NodePair*)AlignedAlloc( 2 * (size_t)CAP * sizeof( NodePair ) ), * items = buf, * next = buf + CAP;
	uint32_t count = 1;
	items[0] = { 0, 0 };
	const BVHNode* nodesB = other.bvhNode;
	while (count < TARGET && 4 * count <= CAP)
	{
		uint32_t n = 0;
		bool grew = false;
		for (uint32_t k = 0; k < count; k++)
		{
			const NodePair p = items[k];
			const BVHNode& A = bvhNode[p.a];
			if (self && p.a == p.b)
			{
				if (A.isLeaf()) { next[n++] = p; continue; }
				const Index l = A.leftFirst, r = l + 1;
				next[n++] = { l, l }, next[n++] = { r, r };
				if (tinybvh_aabbs_overlap( bvhNode[l], bvhNode[r] )) next[n++] = { l, r };
				grew = true;
				continue;
			}
			const BVHNode& B = nodesB[p.b];
			if (A.isLeaf() && B.isLeaf()) { next[n++] = p; continue; }
			grew = true;
			if (A.isLeaf()) { for (Index c = B.leftFirst; c < B.leftFirst + 2; c++) if (tinybvh_aabbs_overlap( A, nodesB[c] )) next[n++] = { p.a, c }; }
			else if (B.isLeaf()) { for (Index c = A.leftFirst; c < A.leftFirst + 2; c++) if (tinybvh_aabbs_overlap( bvhNode[c], B )) next[n++] = { c, p.b }; }
			else for (Index ca = A.leftFirst; ca < A.leftFirst + 2; ca++) for (Index cb = B.leftFirst; cb < B.leftFirst + 2; cb++)
				if (tinybvh_aabbs_overlap( bvhNode[ca], nodesB[cb] )) next[n++] = { ca, cb };
		}
		NodePair* t = items;
		items = next, next = t, count = n;
		if (!grew) break;
	}
	std::atomic<uint64_t> total{ 0 };
	std::atomic<uint32_t> nextItem{ 0 };
	ParallelFor( true, tinybvh_min( JOBS, count ), [&]( uint32_t )
	{
		PairSink sink( pairs, capacity, &total );
		for (uint32_t k; (k = nextItem.fetch_add( 1 )) < count; )
			if (self) PairWalk<true>( *this, items[k].a, items[k].b, sink ); else PairWalk<false>( other, items[k].a, items[k].b, sink );
		sink.Flush();
	} );
	AlignedFree( buf );
	return total.load();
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
		// Halve a node in whole groups of 'primCount'; both halves keep its box.
		const auto Halve = [&]( BVHNode& node )
		{
			const Index groups = (node.triCount + primCount - 1) / primCount, leftCount = groups / 2 * primCount;
			BVHNode& left = bvhNode[at], & right = bvhNode[at + 1];
			left = right = node;
			left.triCount = leftCount, right.leftFirst += leftCount, right.triCount -= leftCount;
			node.leftFirst = at, node.triCount = 0, at += 2;
		};
		for (Index i = SliceStart( nodes, s, slices ); i < end; i++) if (i != 1)
		{
			if (!bvhNode[i].isLeaf() || bvhNode[i].triCount <= primCount) continue;
			// Halve until the halves fit, breadth first with the new nodes as the queue; new leaves are fitted to
			// the old leaf's box, new inner nodes to their children.
			const Index first = at;
			Halve( bvhNode[i] );
			for (Index j = first; j < at; j++) if (bvhNode[j].triCount > primCount) Halve( bvhNode[j] ); else FitLeafBounds( bvhNode[j] );
			for (Index j = at; j-- > first; ) if (!bvhNode[j].isLeaf())
			{
				BVHNode& node = bvhNode[j];
				const BVHNode& left = bvhNode[node.leftFirst], & right = bvhNode[node.leftFirst + 1];
				node.aabbMin = tinybvh_min( left.aabbMin, right.aabbMin ), node.aabbMax = tinybvh_max( left.aabbMax, right.aabbMax );
			}
		}
	} );
	newNodePtr = usedNodes = nodes + 2 * pairs, leafsSplit = primCount;
}

// Squared distance between point p and triangle abc; with UV also the closest point's barycentrics, as a + u (b - a)
// + v (c - a). The regions of Ericson, Real-Time Collision Detection, 5.1.5, but on a long sliver his products of
// dots (d1 d4 - d3 d2, ...) cancel to a few percent of the distance (ruben-013: 7% at 73 units). Here those terms are
// cross products (Lagrange identity: n . (ap x bp), ...), each edge parameter divides by the edge's own length, and
// the distance is measured from ap or bp.
template <typename V, typename F, bool UV> static F tinybvh_point_tri_closest( const V& p, const V& a, const V& b, const V& c, F& u, F& v )
{
	const V ab = b - a, ac = c - a, ap = p - a;
	const F d1 = tinybvh_dot( ab, ap ), d2 = tinybvh_dot( ac, ap );
	F s = 0, w = 0;
	V d; // p minus the closest point
	if (d1 <= 0 && d2 <= 0) d = ap; else
	{
		const V bp = p - b;
		const F d3 = tinybvh_dot( ab, bp ), d4 = tinybvh_dot( ac, bp );
		if (d3 >= 0 && d4 <= d3) d = bp, s = 1; else
		{
			const V cp = p - c;
			const F d5 = tinybvh_dot( ab, cp ), d6 = tinybvh_dot( ac, cp );
			if (d6 >= 0 && d5 <= d6) d = cp, w = 1; else
			{
				const V n = tinybvh_cross( ab, ac ), bc = c - b;
				const F vc = tinybvh_dot( n, tinybvh_cross( ap, bp ) ), vb = tinybvh_dot( n, tinybvh_cross( cp, ap ) ), va = tinybvh_dot( n, tinybvh_cross( bp, cp ) );
				const F e4 = tinybvh_dot( bc, bp ), e5 = -tinybvh_dot( bc, cp ); // d4 - d3 and d5 - d6
				if (vc <= 0 && d1 >= 0 && d3 <= 0) { const F den = tinybvh_dot( ab, ab ); s = den > 0 ? d1 / den : F( 0 ); d = ap - ab * s; }
				else if (vb <= 0 && d2 >= 0 && d6 <= 0) { const F den = tinybvh_dot( ac, ac ); w = den > 0 ? d2 / den : F( 0 ); d = ap - ac * w; }
				else if (va <= 0 && e4 >= 0 && e5 >= 0) { const F den = tinybvh_dot( bc, bc ); w = den > 0 ? e4 / den : F( 0 ), s = 1 - w; d = bp - bc * w; }
				else
				{
					// inside: from the barycentrics, not the plane distance (n itself cancels on a sliver)
					const F den = va + vb + vc;
					if (den > 0) s = vb / den, w = vc / den, d = ap - ab * s - ac * w; else d = ap; // degenerate: edges cover it
				}
			}
		}
	}
	if constexpr (UV) u = s, v = w; else (void)u, (void)v;
	return tinybvh_dot( d, d );
}
template <typename V, typename F> static F tinybvh_point_tri_dist2( const V& p, const V& a, const V& b, const V& c )
{
	F u = 0, v = 0;
	return tinybvh_point_tri_closest<V, F, false>( p, a, b, c, u, v );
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

// First contact of a sphere of radius r moving from O along the unit direction rd with triangle abc, before distance
// dmax: the ray against the triangle grown by r, which is two faces offset by r, three edge cylinders and three
// vertex spheres. A start inside the grown triangle is a contact at 0. The cylinders use the cross-product form of
// BVH_Hair's capsule test with the origin shifted to the closest approach to the edge line (precision).
template <typename V, typename F> static bool tinybvh_sweep_sphere_tri( const V& O, const V& rd, const F r, const V& a, const V& b, const V& c, const F dmax, F& d )
{
	F best = dmax;
	bool found = false;
	auto consider = [&]( const F t ) { if (t < best) best = t, found = true; };
	// the faces: the plane distance reaches r while the foot point lies in the triangle
	const V n = tinybvh_cross( b - a, c - a );
	const F nn = tinybvh_dot( n, n );
	if (nn > 0)
	{
		const F len = sqrt( nn ), rn = r * len, s0 = tinybvh_dot( n, O - a ), sd = tinybvh_dot( n, rd );
		F t = -1;
		if (s0 <= rn && s0 >= -rn) t = 0; else if (s0 > rn && sd < 0) t = (s0 - rn) / -sd; else if (s0 < -rn && sd > 0) t = (-rn - s0) / sd;
		if (t >= 0 && t < best)
		{
			const V P = O + rd * t, x = P - n * (tinybvh_dot( n, P - a ) / nn); // foot point on the plane
			if (tinybvh_dot( tinybvh_cross( b - a, x - a ), n ) >= 0 && tinybvh_dot( tinybvh_cross( c - b, x - b ), n ) >= 0 &&
				tinybvh_dot( tinybvh_cross( a - c, x - c ), n ) >= 0) consider( t );
		}
	}
	// the edges: entry into the cylinder of radius r around the segment; inside it at the start counts as 0
	auto edge = [&]( const V& p, const V& q )
	{
		const V ba = q - p, w0 = O - p;
		const F c1 = tinybvh_dot( ba, ba );
		if (!(c1 > 0)) return;
		const F c0 = tinybvh_dot( rd, ba ), denom = c1 - c0 * c0;
		const F shift = denom > F( 1e-4 ) * c1 ? (c0 * tinybvh_dot( ba, w0 ) - c1 * tinybvh_dot( rd, w0 )) / denom : -tinybvh_dot( rd, w0 );
		const V oa = w0 + rd * shift;
		const V baXrd = tinybvh_cross( ba, rd ), baXoa = tinybvh_cross( ba, oa );
		const F k2 = tinybvh_dot( baXrd, baXrd ), k1 = tinybvh_dot( baXrd, baXoa ), k0 = tinybvh_dot( baXoa, baXoa ) - r * r * c1;
		const F m1 = tinybvh_dot( ba, oa ), m2 = tinybvh_dot( ba, rd );
		if (k2 > F( 1e-12 ) * c1)
		{
			const F h = k1 * k1 - k0 * k2;
			if (h < 0) return;
			const F qh = sqrt( h ), t0 = (-k1 - qh) / k2, t1 = (-k1 + qh) / k2;
			if (shift + t0 >= 0) { const F s = m1 + t0 * m2; if (s >= 0 && s <= c1) consider( shift + t0 ); return; }
			if (shift + t1 < 0) return;
		}
		else if (k0 > 0) return; // along the edge, outside the cylinder: the end spheres take it
		const V wc = tinybvh_cross( ba, w0 ); // the start: within r of the edge line, between the ends
		const F s = tinybvh_dot( ba, w0 );
		if (tinybvh_dot( wc, wc ) <= r * r * c1 && s >= 0 && s <= c1) consider( 0 );
	};
	// the vertices: entry into the sphere of radius r; inside it at the start counts as 0
	auto vertex = [&]( const V& p )
	{
		const V oc = O - p, x = tinybvh_cross( oc, rd );
		const F mb = tinybvh_dot( oc, rd ), h = r * r - tinybvh_dot( x, x );
		if (h < 0) return;
		const F qh = sqrt( h ), t0 = -mb - qh;
		if (t0 >= 0) consider( t0 ); else if (-mb + qh >= 0) consider( 0 );
	};
	edge( a, b ), edge( b, c ), edge( c, a ), vertex( a ), vertex( b ), vertex( c );
	if (found) d = best;
	return found;
}

// Whether triangle abc touches box bmin-bmax: separating axis test (Akenine-Moller 2001) on the box's face normals, the
// triangle's normal and the nine cross products of a triangle edge and a box axis. Touching counts.
template <typename V, typename F> static bool tinybvh_aabb_tri_overlap( const V& bmin, const V& bmax, const V& a, const V& b, const V& c )
{
	// face normals on the input coordinates, so that touching a face is exact
	if (tinybvh_min( a.x, tinybvh_min( b.x, c.x ) ) > bmax.x || tinybvh_max( a.x, tinybvh_max( b.x, c.x ) ) < bmin.x) return false;
	if (tinybvh_min( a.y, tinybvh_min( b.y, c.y ) ) > bmax.y || tinybvh_max( a.y, tinybvh_max( b.y, c.y ) ) < bmin.y) return false;
	if (tinybvh_min( a.z, tinybvh_min( b.z, c.z ) ) > bmax.z || tinybvh_max( a.z, tinybvh_max( b.z, c.z ) ) < bmin.z) return false;
	const V m = (bmin + bmax) * F( 0.5 ), h = (bmax - bmin) * F( 0.5 ); // the rest relative to the box center
	const V p = a - m, q = b - m, s = c - m, e[3] = { q - p, s - q, p - s };
	const V n = tinybvh_cross( e[0], e[1] );
	const F dn = tinybvh_dot( n, p ), rn = h.x * fabs( n.x ) + h.y * fabs( n.y ) + h.z * fabs( n.z );
	if (dn > rn || dn < -rn) return false;
	auto apart = []( const F pp, const F pq, const F ps, const F rad )
	{
		return tinybvh_min( pp, tinybvh_min( pq, ps ) ) > rad || tinybvh_max( pp, tinybvh_max( pq, ps ) ) < -rad;
	};
	for (int32_t i = 0; i < 3; i++)
	{
		const V& E = e[i];
		const F ax = fabs( E.x ), ay = fabs( E.y ), az = fabs( E.z );
		if (apart( E.y * p.z - E.z * p.y, E.y * q.z - E.z * q.y, E.y * s.z - E.z * s.y, h.y * az + h.z * ay )) return false; // x cross E
		if (apart( E.z * p.x - E.x * p.z, E.z * q.x - E.x * q.z, E.z * s.x - E.x * s.z, h.x * az + h.z * ax )) return false; // y cross E
		if (apart( E.x * p.y - E.y * p.x, E.x * q.y - E.y * q.x, E.x * s.y - E.y * s.x, h.x * ay + h.y * ax )) return false; // z cross E
	}
	return true;
}

TEMPLATED bool BVH<Float, Index>::OverlapSphere( const Vec3& pos, const Float r ) const { return OverlapSphereWalk<true>( pos, r, 0, 0 ) != 0; }
TEMPLATED bool BVH<Float, Index>::OverlapAABB( const Vec3& bmin, const Vec3& bmax ) const { return OverlapAABBWalk<true>( bmin, bmax, 0, 0 ) != 0; }
TEMPLATED bool BVH<Float, Index>::OverlapCapsule( const Vec3& p0, const Vec3& p1, const Float r ) const { return OverlapCapsuleWalk<true>( p0, p1, r, 0, 0 ) != 0; }
TEMPLATED Index BVH<Float, Index>::OverlapSphere( const Vec3& pos, const Float r, Index* prims, const Index capacity ) const
{
	return OverlapSphereWalk<false>( pos, r, prims, capacity );
}
TEMPLATED Index BVH<Float, Index>::OverlapAABB( const Vec3& bmin, const Vec3& bmax, Index* prims, const Index capacity ) const
{
	return OverlapAABBWalk<false>( bmin, bmax, prims, capacity );
}
TEMPLATED Index BVH<Float, Index>::OverlapCapsule( const Vec3& p0, const Vec3& p1, const Float r, Index* prims, const Index capacity ) const
{
	return OverlapCapsuleWalk<false>( p0, p1, r, prims, capacity );
}

TEMPLATED template <bool ANY> Index BVH<Float, Index>::OverlapSphereWalk( const Vec3& worldPos, const Float r, Index* prims, const Index capacity ) const
{
	if (r < 0) return 0;
	const Vec3 pos = oriented ? tinybvh_transform_vector( worldPos, orientation ) : worldPos;
	const Float r2 = r * r;
	const Vec3 bmin = pos - Vec3( r ), bmax = pos + Vec3( r );
	auto nodeTest = [&]( const BVHNode& n ) -> Float // squared distance to the box; the sphere's box rejects most first
	{
		if (n.aabbMin.x > bmax.x || n.aabbMax.x < bmin.x || n.aabbMin.y > bmax.y || n.aabbMax.y < bmin.y ||
			n.aabbMin.z > bmax.z || n.aabbMax.z < bmin.z) return Float( -1 );
		const Vec3 d = tinybvh_max( tinybvh_max( n.aabbMin - pos, pos - n.aabbMax ), Vec3( Float( 0 ) ) );
		const Float d2 = tinybvh_dot( d, d );
		return d2 <= r2 ? d2 : Float( -1 );
	};
	auto inside = [&]( const BVHNode& n )
	{
		if constexpr (ANY) return (void)n, false; else { const Vec3 f = tinybvh_max( pos - n.aabbMin, n.aabbMax - pos ); return tinybvh_dot( f, f ) <= r2; }
	};
	auto triTest = [&]( const Vec3& a, const Vec3& b, const Vec3& c )
	{
		const Vec3 N = tinybvh_cross( b - a, c - a );
		const Float s = tinybvh_dot( N, pos - a );
		if (s * s > r2 * tinybvh_dot( N, N )) return false; // farther than r from the plane
		return tinybvh_point_tri_dist2<Vec3, Float>( pos, a, b, c ) <= r2;
	};
	return OverlapWalk<ANY>( nodeTest, inside, triTest, prims, capacity );
}

TEMPLATED template <bool ANY> Index BVH<Float, Index>::OverlapAABBWalk( const Vec3& worldMin, const Vec3& worldMax, Index* prims, const Index capacity ) const
{
	if (worldMin.x > worldMax.x || worldMin.y > worldMax.y || worldMin.z > worldMax.z) return 0;
	// an oriented tree: its nodes take the box around the rotated box, its triangles go back to world space
	Vec3 bmin = worldMin, bmax = worldMax;
	Mat4 back = orientation;
	if (oriented)
	{
		const Vec3 m = tinybvh_transform_vector( (worldMin + worldMax) * Float( 0.5 ), orientation ), h = (worldMax - worldMin) * Float( 0.5 );
		Vec3 e;
		e.x = fabs( orientation[0] ) * h.x + fabs( orientation[1] ) * h.y + fabs( orientation[2] ) * h.z;
		e.y = fabs( orientation[4] ) * h.x + fabs( orientation[5] ) * h.y + fabs( orientation[6] ) * h.z;
		e.z = fabs( orientation[8] ) * h.x + fabs( orientation[9] ) * h.y + fabs( orientation[10] ) * h.z;
		bmin = m - e, bmax = m + e;
		for (int32_t i = 0; i < 3; i++) for (int32_t j = 0; j < 3; j++) back[i * 4 + j] = orientation[j * 4 + i];
	}
	auto nodeTest = [&]( const BVHNode& n ) -> Float // no walk order: every key is 0
	{
		return n.aabbMin.x > bmax.x || n.aabbMax.x < bmin.x || n.aabbMin.y > bmax.y || n.aabbMax.y < bmin.y ||
			n.aabbMin.z > bmax.z || n.aabbMax.z < bmin.z ? Float( -1 ) : Float( 0 );
	};
	auto inside = [&]( const BVHNode& n ) // not for an oriented tree: its bmin, bmax only bound the box
	{
		if constexpr (ANY) return (void)n, false; else return !oriented && n.aabbMin.x >= bmin.x && n.aabbMin.y >= bmin.y &&
			n.aabbMin.z >= bmin.z && n.aabbMax.x <= bmax.x && n.aabbMax.y <= bmax.y && n.aabbMax.z <= bmax.z;
	};
	auto triTest = [&]( const Vec3& a, const Vec3& b, const Vec3& c )
	{
		if (!oriented) return tinybvh_aabb_tri_overlap<Vec3, Float>( worldMin, worldMax, a, b, c );
		return tinybvh_aabb_tri_overlap<Vec3, Float>( worldMin, worldMax, tinybvh_transform_vector( a, back ),
			tinybvh_transform_vector( b, back ), tinybvh_transform_vector( c, back ) );
	};
	return OverlapWalk<ANY>( nodeTest, inside, triTest, prims, capacity );
}

TEMPLATED template <bool ANY> Index BVH<Float, Index>::OverlapCapsuleWalk( const Vec3& worldP0, const Vec3& worldP1, const Float r, Index* prims, const Index capacity ) const
{
	if (r < 0) return 0;
	const Vec3 cp0 = oriented ? tinybvh_transform_vector( worldP0, orientation ) : worldP0;
	const Vec3 cp1 = oriented ? tinybvh_transform_vector( worldP1, orientation ) : worldP1;
	const Vec3 bmin = tinybvh_min( cp0, cp1 ) - Vec3( r ), bmax = tinybvh_max( cp0, cp1 ) + Vec3( r );
	const Vec3 D = cp1 - cp0;
	const Float r2 = r * r;
	// per-axis reciprocals for the slab test; tiny components fall back to the box test
	const bool slabX = fabs( D.x ) > Float( 1e-20 ), slabY = fabs( D.y ) > Float( 1e-20 ), slabZ = fabs( D.z ) > Float( 1e-20 );
	const Vec3 rD( slabX ? 1 / D.x : 0, slabY ? 1 / D.y : 0, slabZ ? 1 / D.z : 0 );
	// conservative: the capsule's box, and the segment against the node box grown by r
	auto nodeTest = [&]( const BVHNode& n ) -> Float // where the segment enters the grown box
	{
		if (n.aabbMin.x > bmax.x || n.aabbMax.x < bmin.x || n.aabbMin.y > bmax.y || n.aabbMax.y < bmin.y ||
			n.aabbMin.z > bmax.z || n.aabbMax.z < bmin.z) return Float( -1 );
		const Vec3 lo = n.aabbMin - Vec3( r ), hi = n.aabbMax + Vec3( r );
		Float tmin = 0, tmax = 1, t1, t2;
		if (slabX)
			t1 = (lo.x - cp0.x) * rD.x, t2 = (hi.x - cp0.x) * rD.x,
			tmin = tinybvh_max( tmin, tinybvh_min( t1, t2 ) ), tmax = tinybvh_min( tmax, tinybvh_max( t1, t2 ) );
		if (slabY)
			t1 = (lo.y - cp0.y) * rD.y, t2 = (hi.y - cp0.y) * rD.y,
			tmin = tinybvh_max( tmin, tinybvh_min( t1, t2 ) ), tmax = tinybvh_min( tmax, tinybvh_max( t1, t2 ) );
		if (slabZ)
			t1 = (lo.z - cp0.z) * rD.z, t2 = (hi.z - cp0.z) * rD.z,
			tmin = tinybvh_max( tmin, tinybvh_min( t1, t2 ) ), tmax = tinybvh_min( tmax, tinybvh_max( t1, t2 ) );
		return tmin <= tmax ? tmin : Float( -1 );
	};
	const Float dd = tinybvh_dot( D, D );
	auto inside = [&]( const BVHNode& n ) // the capsule is convex: all eight corners within r of the segment
	{
		if constexpr (ANY) return (void)n, false; else
		{
			const Vec3 e = n.aabbMax - n.aabbMin;
			if (tinybvh_dot( e, e ) > 4 * r2) return false;
			for (int32_t i = 0; i < 8; i++)
			{
				const Vec3 p( i & 1 ? n.aabbMax.x : n.aabbMin.x, i & 2 ? n.aabbMax.y : n.aabbMin.y, i & 4 ? n.aabbMax.z : n.aabbMin.z );
				const Vec3 q = p - (cp0 + D * (dd > 0 ? tinybvh_clamp( tinybvh_dot( p - cp0, D ) / dd, Float( 0 ), Float( 1 ) ) : Float( 0 )));
				if (tinybvh_dot( q, q ) > r2) return false;
			}
			return true;
		}
	};
	auto triTest = [&]( const Vec3& a, const Vec3& b, const Vec3& c )
	{
		// reject if both endpoints are more than r away on the same side of the plane
		const Vec3 N = tinybvh_cross( b - a, c - a );
		const Float nn = tinybvh_dot( N, N ), s0 = tinybvh_dot( N, cp0 - a ), s1 = tinybvh_dot( N, cp1 - a );
		if (s0 * s1 > 0 && s0 * s0 > r2 * nn && s1 * s1 > r2 * nn) return false;
		// segment crosses the triangle
		if (s0 * s1 <= 0 && s0 != s1)
		{
			const Vec3 x = cp0 + D * (s0 / (s0 - s1));
			if (tinybvh_dot( tinybvh_cross( b - a, x - a ), N ) >= 0 &&
				tinybvh_dot( tinybvh_cross( c - b, x - b ), N ) >= 0 &&
				tinybvh_dot( tinybvh_cross( a - c, x - c ), N ) >= 0) return true;
		}
		// otherwise the closest points involve a segment endpoint or a triangle edge
		return tinybvh_point_tri_dist2<Vec3, Float>( cp0, a, b, c ) <= r2 || tinybvh_point_tri_dist2<Vec3, Float>( cp1, a, b, c ) <= r2 ||
			tinybvh_seg_seg_dist2<Vec3, Float>( cp0, cp1, a, b ) <= r2 || tinybvh_seg_seg_dist2<Vec3, Float>( cp0, cp1, b, c ) <= r2 ||
			tinybvh_seg_seg_dist2<Vec3, Float>( cp0, cp1, c, a ) <= r2;
	};
	return OverlapWalk<ANY>( nodeTest, inside, triTest, prims, capacity );
}

// The overlap walk: the nodes that pass nodeTest, and in their leaves the triangles that pass triTest. nodeTest returns
// a key, negative for a node that does not touch the shape; with ANY, the child with the smaller key goes first. A node
// whose box passes inside lies in the shape, so every primitive below it touches the shape: no triangle tests there.
// Not after spatial splits or presplitting: a clipped fragment's box need not hold a point of its triangle.
TEMPLATED template <bool ANY, typename N, typename C, typename T> Index BVH<Float, Index>::OverlapWalk( const N& nodeTest, const C& inside, const T& triTest, Index* prims, const Index capacity ) const
{
	BVH_FATAL_ERROR_IF( capacity && !prims, "BVH::Overlap*( .. ), a capacity without an array." );
	if (!bvhNode || !triCount) return 0;
	BVH_FATAL_ERROR_IF( isTLAS() || hasCustomGeom() || !verts, "BVH::Overlap*( .. ), not a triangle BVH." );
	const BVHNode* node = &bvhNode[0], * stack[TINYBVH_STACK_SIZE];
	if (nodeTest( *node ) < 0) return 0;
	Index count = 0;
	uint32_t stackPtr = 0;
	const bool whole = refittable && idxCount == triCount; // node boxes bound whole primitives
	while (1)
	{
		const bool all = whole && inside( *node );
		if constexpr (ANY) if (all) return 1; // a node has at least one primitive below it
		if (all && !node->isLeaf())
		{
			// every primitive of the subtree, on the stack above this walk's
			uint32_t sp = stackPtr;
			const BVHNode* sub = node;
			while (1)
			{
				if (sub->isLeaf())
				{
					for (Index i = 0; i < sub->triCount; i++) { if (count < capacity) prims[count] = primIdx[sub->leftFirst + i]; count++; }
					if (sp == stackPtr) break;
					sub = stack[--sp];
					continue;
				}
				stack[sp++] = &bvhNode[sub->leftFirst + 1], sub = &bvhNode[sub->leftFirst];
			}
			if (stackPtr == 0) break;
			node = stack[--stackPtr];
			continue;
		}
		if (node->isLeaf())
		{
			for (Index i = 0; i < node->triCount; i++)
			{
				const Index prim = primIdx[node->leftFirst + i];
				if (!all)
				{
					Vec3 a, b, c;
					if (!vertIdx) a = tinybvh_xyz( verts[prim * 3] ), b = tinybvh_xyz( verts[prim * 3 + 1] ), c = tinybvh_xyz( verts[prim * 3 + 2] ); else
						a = tinybvh_xyz( verts[vertIdx[prim * 3]] ), b = tinybvh_xyz( verts[vertIdx[prim * 3 + 1]] ), c = tinybvh_xyz( verts[vertIdx[prim * 3 + 2]] );
					if (!triTest( a, b, c )) continue;
				}
				if constexpr (ANY) return 1; else
				{
					if (count < capacity) prims[count] = prim;
					count++;
				}
			}
			if (stackPtr == 0) break;
			node = stack[--stackPtr];
			continue;
		}
		const BVHNode* child1 = &bvhNode[node->leftFirst], * child2 = child1 + 1;
		const Float key1 = nodeTest( *child1 ), key2 = nodeTest( *child2 );
		if (key1 >= 0 && key2 >= 0)
		{
			if constexpr (ANY) if (key2 < key1) std::swap( child1, child2 );
			stack[stackPtr++] = child2, node = child1;
		}
		else if (key1 >= 0) node = child1; else if (key2 >= 0) node = child2;
		else { if (stackPtr == 0) break; node = stack[--stackPtr]; }
	}
	// a primitive in several leaves (spatial splits, presplitting) is listed once, when the list fits; the spare
	// capacity, where there is enough, holds a radix sort's second buffer
	if constexpr (!ANY) if (count <= capacity && (!refittable || idxCount != triCount))
	{
		if (count > 256 && capacity - count >= count)
		{
			uint32_t bits = 1;
			while (bits < 8 * sizeof( Index ) && (Index( 1 ) << bits) < triCount) bits++;
			Index* a = prims, * b = prims + count, hist[2048];
			for (uint32_t shift = 0; shift < bits; shift += 11)
			{
				memset( hist, 0, sizeof( hist ) );
				for (Index i = 0; i < count; i++) hist[(a[i] >> shift) & 2047]++;
				for (Index i = 0, sum = 0; i < 2048; i++) { const Index h = hist[i]; hist[i] = sum, sum += h; }
				for (Index i = 0; i < count; i++) b[hist[(a[i] >> shift) & 2047]++] = a[i];
				std::swap( a, b );
			}
			if (a != prims) memcpy( prims, a, (size_t)count * sizeof( Index ) );
		}
		else std::sort( prims, prims + count );
		count = (Index)(std::unique( prims, prims + count ) - prims);
	}
	return count;
}

// Closest point: the overlap walk's sphere test with a radius that shrinks to the best distance so far, nearer child
// first (on a tie the nearer box center); the stack keeps each node's box distance, so a node that the shrunk radius
// excludes is dropped when popped.
TEMPLATED bool BVH<Float, Index>::ClosestPoint( const Vec3& worldPos, Intersection& hit, const Float maxDist ) const
{
	if (!bvhNode || !triCount || maxDist < 0) return false;
	BVH_FATAL_ERROR_IF( isTLAS() || hasCustomGeom() || !verts, "BVH::ClosestPoint( .. ), not a triangle BVH." );
	const Vec3 pos = oriented ? tinybvh_transform_vector( worldPos, orientation ) : worldPos;
	const Float limit = sizeof( Float ) == 4 ? Float( 1e15 ) : Float( 1e150 ); // its square stays finite (-Ofast)
	Float best2 = maxDist < limit ? maxDist * maxDist : limit * limit, bestU = 0, bestV = 0;
	Index bestPrim = 0;
	bool found = false;
	auto boxDist2 = [&]( const BVHNode& n )
	{
		const Vec3 d = tinybvh_max( tinybvh_max( n.aabbMin - pos, pos - n.aabbMax ), Vec3( Float( 0 ) ) );
		return tinybvh_dot( d, d );
	};
	struct Entry { const BVHNode* node; Float d2; } stack[TINYBVH_STACK_SIZE];
	const BVHNode* node = &bvhNode[0];
	if (boxDist2( *node ) > best2) return false;
	uint32_t stackPtr = 0;
	while (1)
	{
		if (node->isLeaf())
		{
			for (Index i = 0; i < node->triCount; i++)
			{
				const Index prim = primIdx[node->leftFirst + i];
				Vec3 a, b, c;
				if (!vertIdx) a = tinybvh_xyz( verts[prim * 3] ), b = tinybvh_xyz( verts[prim * 3 + 1] ), c = tinybvh_xyz( verts[prim * 3 + 2] ); else
					a = tinybvh_xyz( verts[vertIdx[prim * 3]] ), b = tinybvh_xyz( verts[vertIdx[prim * 3 + 1]] ), c = tinybvh_xyz( verts[vertIdx[prim * 3 + 2]] );
				const Vec3 N = tinybvh_cross( b - a, c - a );
				const Float s = tinybvh_dot( N, pos - a );
				if (s * s > best2 * tinybvh_dot( N, N )) continue; // the plane is farther than the best so far
				Float u, v;
				const Float d2 = tinybvh_point_tri_closest<Vec3, Float, true>( pos, a, b, c, u, v );
				if (d2 < best2 || (!found && d2 <= best2)) best2 = d2, bestU = u, bestV = v, bestPrim = prim, found = true;
			}
			if (found && best2 <= 0) break; // on the surface
		}
		else
		{
			const BVHNode* child1 = &bvhNode[node->leftFirst], * child2 = child1 + 1;
			Float d1 = boxDist2( *child1 ), d2 = boxDist2( *child2 );
			if (d2 < d1) std::swap( child1, child2 ), std::swap( d1, d2 );
			else if (d1 == d2) // a tie, typically both boxes holding the point: the nearer box center first
			{
				const Vec3 c1 = child1->aabbMin + child1->aabbMax - pos * Float( 2 ), c2 = child2->aabbMin + child2->aabbMax - pos * Float( 2 );
				if (tinybvh_dot( c2, c2 ) < tinybvh_dot( c1, c1 )) std::swap( child1, child2 );
			}
			if (d1 <= best2)
			{
				if (d2 <= best2) stack[stackPtr++] = { child2, d2 };
				node = child1;
				continue;
			}
		}
		while (stackPtr > 0 && stack[stackPtr - 1].d2 > best2) stackPtr--;
		if (stackPtr == 0) break;
		node = stack[--stackPtr].node;
	}
	if (!found) return false;
	hit.t = sqrt( best2 ), hit.u = bestU, hit.v = bestV, hit.prim = bestPrim;
	if constexpr (!bvh_packed_inst<Index>) hit.inst = 0;
	return true;
}

// Sphere sweep: a start that touches is found by ClosestPoint; else node boxes grown by r against the ray, nearer
// entry first; the stack keeps each node's entry distance, so a node beyond the first contact found so far is dropped
// when popped; in a leaf, the triangle's grown box first. Distances run along the unit direction.
TEMPLATED bool BVH<Float, Index>::SweepSphere( Ray& ray, const Float r ) const
{
	if (!bvhNode || !triCount || r < 0) return false;
	BVH_FATAL_ERROR_IF( isTLAS() || hasCustomGeom() || !verts, "BVH::SweepSphere( .. ), not a triangle BVH." );
	const Vec3 O = oriented ? tinybvh_transform_vector( ray.O, orientation ) : ray.O;
	const Vec3 D = oriented ? tinybvh_transform_vector( ray.D, orientation ) : ray.D;
	const Float len = tinybvh_length( D );
	Float best = 0;
	Index bestPrim = 0;
	bool found = false;
	auto tri = [&]( const Index prim, Vec3& a, Vec3& b, Vec3& c )
	{
		if (!vertIdx) a = tinybvh_xyz( verts[prim * 3] ), b = tinybvh_xyz( verts[prim * 3 + 1] ), c = tinybvh_xyz( verts[prim * 3 + 2] ); else
			a = tinybvh_xyz( verts[vertIdx[prim * 3]] ), b = tinybvh_xyz( verts[vertIdx[prim * 3 + 1]] ), c = tinybvh_xyz( verts[vertIdx[prim * 3 + 2]] );
	};
	if (!(ray.hit.t > 0)) return false;
	{
		// a sphere that touches a triangle at the start: a contact at 0, found faster by the closest-point walk
		Intersection h;
		if (ClosestPoint( ray.O, h, r )) { ray.hit.t = 0, ray.hit.u = h.u, ray.hit.v = h.v, ray.SetHitPrim( h.prim ); return true; }
		if (!(len > 0)) return false; // no motion
	}
	const Float limit = sizeof( Float ) == 4 ? Float( 1e30 ) : Float( 1e300 );
	best = ray.hit.t < limit / len ? ray.hit.t * len : limit; // the reach, along the unit direction
	const Vec3 rd = D * (1 / len);
	const bool slabX = fabs( rd.x ) > Float( 1e-20 ), slabY = fabs( rd.y ) > Float( 1e-20 ), slabZ = fabs( rd.z ) > Float( 1e-20 );
	const Vec3 rD( slabX ? 1 / rd.x : 0, slabY ? 1 / rd.y : 0, slabZ ? 1 / rd.z : 0 );
	auto entryBox = [&]( const Vec3& bmin, const Vec3& bmax ) -> Float // where the ray enters the box grown by r; past 'best': a miss
	{
		const Vec3 lo = bmin - Vec3( r ), hi = bmax + Vec3( r );
		Float tmin = 0, tmax = best, t1, t2;
		if (slabX) t1 = (lo.x - O.x) * rD.x, t2 = (hi.x - O.x) * rD.x, tmin = tinybvh_max( tmin, tinybvh_min( t1, t2 ) ), tmax = tinybvh_min( tmax, tinybvh_max( t1, t2 ) );
		else if (O.x < lo.x || O.x > hi.x) return -1;
		if (slabY) t1 = (lo.y - O.y) * rD.y, t2 = (hi.y - O.y) * rD.y, tmin = tinybvh_max( tmin, tinybvh_min( t1, t2 ) ), tmax = tinybvh_min( tmax, tinybvh_max( t1, t2 ) );
		else if (O.y < lo.y || O.y > hi.y) return -1;
		if (slabZ) t1 = (lo.z - O.z) * rD.z, t2 = (hi.z - O.z) * rD.z, tmin = tinybvh_max( tmin, tinybvh_min( t1, t2 ) ), tmax = tinybvh_min( tmax, tinybvh_max( t1, t2 ) );
		else if (O.z < lo.z || O.z > hi.z) return -1;
		return tmin <= tmax ? tmin : Float( -1 );
	};
	auto entry = [&]( const BVHNode& n ) { return entryBox( n.aabbMin, n.aabbMax ); };
	struct Entry { const BVHNode* node; Float t; } stack[TINYBVH_STACK_SIZE];
	const BVHNode* node = &bvhNode[0];
	if (entry( *node ) < 0) return false;
	uint32_t stackPtr = 0;
	while (1)
	{
		if (node->isLeaf())
		{
			for (Index i = 0; i < node->triCount; i++)
			{
				const Index prim = primIdx[node->leftFirst + i];
				Vec3 a, b, c;
				tri( prim, a, b, c );
				if (entryBox( tinybvh_min( a, tinybvh_min( b, c ) ), tinybvh_max( a, tinybvh_max( b, c ) ) ) < 0) continue; // the triangle's box
				Float d;
				if (tinybvh_sweep_sphere_tri<Vec3, Float>( O, rd, r, a, b, c, best, d )) best = d, bestPrim = prim, found = true;
			}
			if (found && best <= 0) break; // touching at the start (within rounding of ClosestPoint's test)
		}
		else
		{
			const BVHNode* child1 = &bvhNode[node->leftFirst], * child2 = child1 + 1;
			Float t1 = entry( *child1 ), t2 = entry( *child2 );
			if (t1 < 0 || (t2 >= 0 && t2 < t1)) std::swap( child1, child2 ), std::swap( t1, t2 );
			if (t1 >= 0)
			{
				if (t2 >= 0) stack[stackPtr++] = { child2, t2 };
				node = child1;
				continue;
			}
		}
		while (stackPtr > 0 && stack[stackPtr - 1].t > best) stackPtr--;
		if (stackPtr == 0) break;
		node = stack[--stackPtr].node;
	}
	if (!found) return false;
	// the contact point: the triangle's point nearest the sphere's center at contact
	Vec3 a, b, c;
	tri( bestPrim, a, b, c );
	Float u, v;
	tinybvh_point_tri_closest<Vec3, Float, true>( O + rd * best, a, b, c, u, v );
	ray.hit.t = best / len, ray.hit.u = u, ray.hit.v = v, ray.SetHitPrim( bestPrim );
	return true;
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
// The same, to the variant with the filter hook and ray flags when the tree or the ray needs it.
#define OCTANT_DISPATCH_FILTER( kernel, ray ) \
	{ \
		const bool posX = ray.rD.x >= 0, posY = ray.rD.y >= 0, posZ = ray.rD.z >= 0; \
		if (posX) \
		{ \
			if (posY) return posZ ? kernel<true, true, true, true>( ray ) : kernel<true, true, false, true>( ray ); \
			return posZ ? kernel<true, false, true, true>( ray ) : kernel<true, false, false, true>( ray ); \
		} \
		if (posY) return posZ ? kernel<false, true, true, true>( ray ) : kernel<false, true, false, true>( ray ); \
		return posZ ? kernel<false, false, true, true>( ray ) : kernel<false, false, false, true>( ray ); \
	}

TEMPLATED int32_t BVH<Float, Index>::Intersect( Ray& ray ) const
{
	VALIDATE_RAY( ray );
#ifdef PARANOID
	BVH_FATAL_ERROR_IF( !isTLAS() && !verts && !customIntersect, "BVH::Intersect( .. ), no triangles and no customIntersect callback." );
#endif
	if (isTLAS()) OCTANT_DISPATCH( IntersectTLASOctant, ray )
	else if (UsesFilter( ray )) ISUNLIKELY return IntersectFiltered( ray );
	else if (oriented) return IntersectRotated( ray );
	else OCTANT_DISPATCH( IntersectOctant, ray )
}

// An oriented tree: trace a copy of the ray rotated into its frame. A rotation keeps t, u and v.
TEMPLATED int32_t BVH<Float, Index>::IntersectRotated( Ray& ray ) const
{
	Ray local = ray;
	local.O = tinybvh_transform_vector( ray.O, orientation ), local.D = tinybvh_transform_vector( ray.D, orientation );
	local.rD = tinybvh_rcp( local.D );
	const int32_t cost = [&]() -> int32_t { OCTANT_DISPATCH( IntersectOctant, local ) }();
	ray.hit = local.hit;
	return cost;
}

TEMPLATED bool BVH<Float, Index>::IsOccludedRotated( const Ray& ray ) const
{
	Ray local = ray;
	local.O = tinybvh_transform_vector( ray.O, orientation ), local.D = tinybvh_transform_vector( ray.D, orientation );
	local.rD = tinybvh_rcp( local.D );
	OCTANT_DISPATCH( IsOccludedOctant, local )
}

// The filter hook or ray flags: the kernel variant that handles them, in a function of its own so the default
// path stays as it was. An oriented tree gets the rotated ray.
TEMPLATED int32_t BVH<Float, Index>::IntersectFiltered( Ray& ray ) const
{
	if (!oriented) OCTANT_DISPATCH_FILTER( IntersectOctant, ray )
		Ray local = tinybvh_rotated_ray( ray, orientation );
	const int32_t cost = [&]() -> int32_t { OCTANT_DISPATCH_FILTER( IntersectOctant, local ) }();
	ray.hit = local.hit;
	return cost;
}

TEMPLATED bool BVH<Float, Index>::IsOccludedFiltered( const Ray& ray ) const
{
	if (!oriented) OCTANT_DISPATCH_FILTER( IsOccludedOctant, ray )
		const Ray local = tinybvh_rotated_ray( ray, orientation );
	OCTANT_DISPATCH_FILTER( IsOccludedOctant, local )
}

TEMPLATED PER_OCTANT_FILTER int32_t BVH<Float, Index>::IntersectOctant( Ray& ray ) const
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
				if constexpr (FILTER)
				{
					if (IntersectTriFiltered( ray, pi, verts[i0], verts[i1], verts[i2] ) && (ray.mask & RAY_FLAG_FIRST_HIT)) return (int32_t)cost;
				}
				else IntersectTri( ray, pi, verts, i0, i1, i2 );
			}
			else if (customEnabled && customIntersect != 0) for (Index i = 0; i < node->triCount; i++, cost += c_int)
			{
				if ((*customIntersect)(ray, primIdx[node->leftFirst + i], customUserdata)) ray.SetHitPrim( ray.hit.prim );
			}
			else for (Index i = 0; i < node->triCount; i++, cost += c_int)
			{
				const Index pi = primIdx[node->leftFirst + i];
				if constexpr (FILTER)
				{
					if (IntersectTriFiltered( ray, pi, verts[pi * 3], verts[pi * 3 + 1], verts[pi * 3 + 2] ) && (ray.mask & RAY_FLAG_FIRST_HIT)) return (int32_t)cost;
				}
				else IntersectTri( ray, pi, verts, pi * 3, pi * 3 + 1, pi * 3 + 2 );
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
#ifdef ENABLE_HAIR_SUPPORT
	if (blas->layout == LAYOUT_HAIR) return ((const BVH_Hair*)blas)->Intersect( ray );
#endif
#ifdef ENABLE_DISPLACEMENT_SUPPORT
	if (blas->layout == LAYOUT_DISPLACED) return ((const BVH_Displaced*)blas)->Intersect( ray );
#endif
	if constexpr (bvh_traits<Float>::wide_layouts)
	{
		if (blas->layout == LAYOUT_BVH4_CPU) return ((const BVH4_CPU<Float, Index>*)blas)->Intersect( ray );
		if (blas->layout == LAYOUT_BVH8_SIMD) return ((const BVH8_CPU<Float, Index>*)blas)->Intersect( ray );
	}
	if constexpr (sizeof( Float ) == 4)
	{
		if (blas->layout == LAYOUT_DOBB) return ((const BVH_DOBB<Float, Index>*)blas)->Intersect( ray );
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
#ifdef ENABLE_HAIR_SUPPORT
	if (blas->layout == LAYOUT_HAIR) return ((const BVH_Hair*)blas)->IsOccluded( ray );
#endif
#ifdef ENABLE_DISPLACEMENT_SUPPORT
	if (blas->layout == LAYOUT_DISPLACED) return ((const BVH_Displaced*)blas)->IsOccluded( ray );
#endif
	if constexpr (bvh_traits<Float>::wide_layouts)
	{
		if (blas->layout == LAYOUT_BVH4_CPU) return ((const BVH4_CPU<Float, Index>*)blas)->IsOccluded( ray );
		if (blas->layout == LAYOUT_BVH8_SIMD) return ((const BVH8_CPU<Float, Index>*)blas)->IsOccluded( ray );
	}
	if constexpr (sizeof( Float ) == 4)
	{
		if (blas->layout == LAYOUT_DOBB) return ((const BVH_DOBB<Float, Index>*)blas)->IsOccluded( ray );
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
				if (!(inst.mask & ray.mask & RAY_MASK_INTERSECT_ALL)) continue; // the low 16 bits; flags above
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
	else if (UsesFilter( ray )) ISUNLIKELY return IsOccludedFiltered( ray );
	else if (oriented) return IsOccludedRotated( ray );
	else OCTANT_DISPATCH( IsOccludedOctant, ray )
}

TEMPLATED void BVH<Float, Index>::IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads ) const { tinybvh_intersect_batch( *this, rays, count, maxThreads ); }
TEMPLATED void BVH<Float, Index>::IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads ) const { tinybvh_occluded_batch( *this, rays, count, occluded, maxThreads ); }

TEMPLATED PER_OCTANT_FILTER bool BVH<Float, Index>::IsOccludedOctant( const Ray& ray ) const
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
				if constexpr (FILTER) { Float t, u, v; if (TriAccepted( ray, pi, verts[i0], verts[i1], verts[i2], t, u, v )) return true; }
				else if (TriOccludes( ray, verts, pi, i0, i1, i2 )) return true;
			}
			else if (customEnabled && customIsOccluded != 0)
			{
				for (Index i = 0; i < node->triCount; i++)
					if ((*customIsOccluded)(ray, primIdx[node->leftFirst + i], customUserdata)) return true;
			}
			else for (Index i = 0; i < node->triCount; i++)
			{
				const Index pi = primIdx[node->leftFirst + i], vi0 = pi * 3;
				if constexpr (FILTER) { Float t, u, v; if (TriAccepted( ray, pi, verts[vi0], verts[vi0 + 1], verts[vi0 + 2], t, u, v )) return true; }
				else if (TriOccludes( ray, verts, pi, vi0, vi0 + 1, vi0 + 2 )) return true;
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
				if (!(inst.mask & ray.mask & RAY_MASK_INTERSECT_ALL)) continue; // the low 16 bits; flags above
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
	// if TouchNodePool faulted in the pool and its tail holds the whole tree, compact into the tail and
	// copy back (don-010): no fresh pages and no free, and the same result. Below about a million nodes
	// the copy back costs more than the faults it saves (Conference: +0.3 ms on fastcpu).
	const bool inTail = touchedPool == bvhNode && usedNodes >= (Index)(1 << 20) && 2 * usedNodes <= tinybvh_min( touchedNodes, allocatedNodes );
	BVHNode* tmpNodes = inTail ? bvhNode + usedNodes : (BVHNode*)AlignedAlloc( sizeof( BVHNode ) * allocatedNodes /* do *not* trim */ );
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
	if (inTail)
	{
		const uint32_t slices = TaskCount( PoolAvailable(), nodePtr, MT_CONVERT_TASK_NODES, MT_CONVERT_MAX_TASKS );
		ParallelFor( PoolAvailable(), slices, [&]( uint32_t s ) // [0, nodePtr) and the tail do not overlap: nodePtr <= usedNodes
		{
			const Index a = SliceStart( nodePtr, s, slices ), e = SliceStart( nodePtr, s + 1, slices );
			memcpy( bvhNode + a, tmpNodes + a, (size_t)(e - a) * sizeof( BVHNode ) );
		} );
		tmpNodes = bvhNode;
	}
	else AlignedFree( bvhNode );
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
		if (count >= target || count <= previous || depth == 24) break; // 'depth' must stay where 'roots' are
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
	// allocate space: at least two nodes per reference; a split tree has more references than triangles.
	Index spaceNeeded = tinybvh_max( original.triCount * (original.isRefittable() ? 2 : 3), 2 * original.idxCount );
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
			const Vec3 v0 = tinybvh_xyz( verts[vertIdx] );
			const Vec3 v1 = tinybvh_xyz( verts[vertIdx + 1] );
			const Vec3 v2 = tinybvh_xyz( verts[vertIdx + 2] );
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
			const Vec3 v0 = tinybvh_xyz( verts[vertIdx] );
			const Vec3 v1 = tinybvh_xyz( verts[vertIdx + 1] );
			const Vec3 v2 = tinybvh_xyz( verts[vertIdx + 2] );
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
				const Vec3 v0 = tinybvh_xyz( bvh.verts[i0] ), v1 = tinybvh_xyz( bvh.verts[i1] ), v2 = tinybvh_xyz( bvh.verts[i2] );
				bmin = tinybvh_min( bmin, tinybvh_min( tinybvh_min( v0, v1 ), v2 ) );
				bmax = tinybvh_max( bmax, tinybvh_max( tinybvh_max( v0, v1 ), v2 ) );
			}
			else for (Index first = node.firstTri, j = 0; j < node.triCount; j++)
			{
				const Index vidx = bvh.primIdx[first + j] * 3;
				const Vec3 v0 = tinybvh_xyz( bvh.verts[vidx] ), v1 = tinybvh_xyz( bvh.verts[vidx + 1] ), v2 = tinybvh_xyz( bvh.verts[vidx + 2] );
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
	BVH_FATAL_ERROR_IF( original.isOriented() && !acceptOriented, "MBVH::ConvertFrom( .. ), the BVH was built with autoOrient; other layouts do not support it." );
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
	// scratch data for the collapse. A node's costs are read only by its parent, so the walks below
	// keep them on a stack of their own; only the choices (dist) are kept per node, for pass 3.
	uint8_t* dist = (uint8_t*)AlignedAlloc( (size_t)N * M );
	Index* subFirst = (Index*)AlignedAlloc( (size_t)N * sizeof( Index ) );
	Index* subCount = (Index*)AlignedAlloc( (size_t)N * sizeof( Index ) );
	uint8_t* flag = (uint8_t*)AlignedAlloc( (size_t)N );
	memset( flag, 0, N );
	// per interior node: the children it gets as a wide node, the terms of DecodeWalk, so pass 3 need not walk to count them.
	uint8_t* childTerms = (uint8_t*)AlignedAlloc( (size_t)N );
	// for the exact node count: per node and slot count, the output nodes that choice produces,
	// tallied with the costs, children first. The total is 1 + outNodes[M - 1] of the root.
	Index* outNodes = exact ? (Index*)AlignedAlloc( (size_t)N * M * sizeof( Index ) ) : 0;
	// the cost of node n, from those of its children: bottom-up dynamic programming.
	// a leaf's prims, and the fixed cost on top of them, at the price leafCostScale sets.
	const Float c_prim = c_int * leafCostScale;
	const Float c_leaf = Float( 0.8 ) * c_prim; // fixed cost of a leaf, on top of its primitives
	// costL and costR: the M costs of the left and right child; the node's own go to 'cost'. Likewise
	// 'terms': per slot count, the subtrees the decode turns this one into, as DecodeWalk finds them.
	auto collapseNode = [&]( const Index n, const Float* costL, const Float* costR, Float* cost,
		const uint8_t* termsL, const uint8_t* termsR, uint8_t* terms )
		{
			for (int32_t i = 0; i < M; i++) terms[i] = 1;
			const typename BVH::BVHNode& node = original.bvhNode[n];
			const size_t base = (size_t)n * M;
			const Float sa = nodeProb ? nodeProb[n] : tinybvh_max( Float( 0 ), SA( node.aabbMin, node.aabbMax ) );
			if (node.isLeaf())
			{
				// a leaf takes a single slot, no matter how many it is offered.
				subFirst[n] = node.leftFirst, subCount[n] = node.triCount;
				flag[n] |= CONTIG | ASLEAF;
				const Float c = sa * (c_leaf + c_prim * (Float)this->LeafPrims( node.triCount ));
				for (int32_t i = 0; i < M; i++) cost[i] = c;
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
					const Float c = costL[k - 1] + costR[(i - k) - 1];
					if (c < best) best = c, bestK = (uint8_t)k;
				}
				cost[i - 1] = best, dist[base + i - 1] = bestK, terms[i - 1] = (uint8_t)(termsL[bestK - 1] + termsR[(i - bestK) - 1]);
				if (outNodes) outNodes[base + i - 1] = outNodes[L + bestK - 1] + outNodes[R + (i - bestK) - 1];
			}
			// cost in a single slot: a new wide node, or the whole subtree as one leaf.
			const Float cNode = sa * c_trav + cost[M - 1];
			Float cLeaf = bvh_far<Float>;
			if ((flag[n] & CONTIG) && subCount[n] <= leafPrimLimit)
				cLeaf = sa * (c_leaf + c_prim * (Float)this->LeafPrims( subCount[n] ));
			if (cLeaf < cNode) cost[0] = cLeaf, flag[n] |= ASLEAF; else cost[0] = cNode;
			// in one slot: a leaf, or a new wide node over its split into M.
			if (outNodes) outNodes[base] = (flag[n] & ASLEAF) ? 1 : 1 + outNodes[base + M - 1];
			// a subtree may always use fewer slots than it is offered; dist == 0 then
			// means 'this subtree occupies a single slot'.
			for (int32_t i = 2; i <= M; i++) if (cost[0] < cost[i - 1])
			{
				cost[i - 1] = cost[0], dist[base + i - 1] = 0, terms[i - 1] = 1;
				if (outNodes) outNodes[base + i - 1] = outNodes[base];
			}
			childTerms[n] = terms[M - 1];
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
		// the subtree roots' costs, written by their walks, read where the walk above meets them.
		struct Pending { Float cost[M]; uint8_t terms[M]; };
		Pending* rootCost = (Pending*)AlignedAlloc( (size_t)rootCount * sizeof( Pending ) );
		// a children-first walk from 'start'; an interior node at 'stopDepth' is a subtree root, done already.
		// The costs of finished subtrees wait on 'pending' until their parent is reached; returns the start node's.
		auto walk = [&]( const Index start, const uint32_t stopDepth, Pending& result )
		{
			constexpr uint32_t STACK = 2 * TINYBVH_STACK_SIZE + 4;
			Index stack[STACK];
			uint32_t stackDepth[STACK], stackPtr = 0, pendingPtr = 0, k = 0;
			Pending pending[STACK];
			stack[stackPtr] = start, stackDepth[stackPtr++] = 0;
			while (stackPtr)
			{
				const Index n = stack[--stackPtr];
				const uint32_t d = stackDepth[stackPtr] & 0x7fffffff, expanded = stackDepth[stackPtr] >> 31;
				const typename BVH::BVHNode& node = original.bvhNode[n];
				if (node.isLeaf() || expanded)
				{
					// an interior node's children are the two entries on top, right above left.
					Pending c;
					flag[n] |= USED;
					if (node.isLeaf()) collapseNode( n, 0, 0, c.cost, 0, 0, c.terms ); else
					{
						const Pending& l = pending[pendingPtr - 2], & r = pending[pendingPtr - 1];
						collapseNode( n, l.cost, r.cost, c.cost, l.terms, r.terms, c.terms ), pendingPtr -= 2;
					}
					pending[pendingPtr++] = c;
					continue;
				}
				if (d == stopDepth)
				{
					// the walk meets the subtree roots in the order CollectSubtreeRoots listed them.
					BVH_FATAL_ERROR_IF( k >= rootCount || roots[k] != n, "MBVH::ConvertFrom( .. ), subtree roots out of order." );
					pending[pendingPtr++] = rootCost[k++];
					continue;
				}
				BVH_FATAL_ERROR_IF( stackPtr + 3 > STACK, "MBVH::ConvertFrom( .. ), tree too deep." );
				stack[stackPtr] = n, stackDepth[stackPtr++] = d | 0x80000000; // back to n after its children
				stack[stackPtr] = node.leftFirst + 1, stackDepth[stackPtr++] = d + 1;
				stack[stackPtr] = node.leftFirst, stackDepth[stackPtr++] = d + 1;
			}
			result = pending[0];
		};
		this->ParallelFor( true, rootCount, [&]( uint32_t k ) { walk( roots[k], ~0u, rootCost[k] ); } );
		Pending rootResult;
		walk( 0, rootDepth, rootResult );
		AlignedFree( rootCost );
	}
	else
	{
		// one thread, or a tree too narrow to split: index sweeps, which have no depth limit, with every node's costs.
		Float* cost = (Float*)AlignedAlloc( (size_t)N * M * sizeof( Float ) );
		uint8_t* terms = (uint8_t*)AlignedAlloc( (size_t)N * M );
		// pass 1: mark the nodes that are actually part of the tree. A child always
		// has a higher index than its parent, so one forward sweep suffices.
		flag[0] = USED;
		for (Index n = 0; n < N; n++) if (flag[n] & USED)
		{
			const typename BVH::BVHNode& node = original.bvhNode[n];
			if (!node.isLeaf()) flag[node.leftFirst] |= USED, flag[node.leftFirst + 1] |= USED;
		}
		// pass 2: the costs; same ordering argument, reversed.
		for (int64_t n = (int64_t)N - 1; n >= 0; n--) if (flag[n] & USED)
		{
			const typename BVH::BVHNode& node = original.bvhNode[n];
			const size_t L = node.isLeaf() ? 0 : (size_t)node.leftFirst * M, R = L + M;
			collapseNode( (Index)n, cost + L, cost + R, cost + (size_t)n * M, terms + L, terms + R, terms + (size_t)n * M );
		}
		AlignedFree( cost ), AlignedFree( terms ); // pass 3 does not need them.
	}
	if (roots) AlignedFree( roots );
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
		const uint32_t taskCount = this->TaskCount( this->PoolAvailable(), count, MT_CONVERT_TASK_NODES, MT_CONVERT_MAX_TASKS );
		Index next = lvlEnd;
		if (taskCount > 1)
		{
			auto from = [&]( uint32_t task ) { return lvlStart + this->SliceStart( count, task, taskCount ); };
			// the child counts, as DecodeCount would walk them, known from the collapse.
			this->ParallelFor( true, taskCount, [&]( uint32_t task )
			{
				for (Index i = from( task ), last = from( task + 1 ); i < last; i++) first[i] = srcNode[i] == NOTANODE ? 0 : childTerms[srcNode[i]];
			} );
			// the only serial step per level: child counts become first-child offsets.
			for (Index i = lvlStart; i < lvlEnd; i++) { const Index c = first[i]; first[i] = next, next += c; }
			this->ParallelFor( true, taskCount, [&]( uint32_t task ) { DecodeWrite( original, from( task ), from( task + 1 ), dist, flag, subFirst, subCount, first, srcNode ); } );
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
	AlignedFree( subCount ), AlignedFree( srcNode ), AlignedFree( flag ), AlignedFree( childTerms );
	this->hasHoles = false; // the collapse produces a continuous list of nodes.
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
	bvh4.bvh.settings.autoOrient = settings.autoOrient; // the rotation is carried here
	bvh4.bvh.hqLeafPrims = (Index)BVHTriLeaf::PRIMS; // the SBVH builder stops at the leaf's size
	bvh4.bvh.settings.keepSplitting = true; // small leaves: the collapse in ConvertForCPULayout groups them
	// build underlying layout
	bvh4.bvh.Build( vertices, indices, prims );
	if (settings.discardIntermediates && ownBVH4 && bvh4.ownBVH) AlignedFree( bvh4.bvh.fragment ), bvh4.bvh.fragment = 0;
	// convert to BVH4_CPU layout
	ConvertFrom( bvh4 );
}

TEMPLATED bool BVH4_CPU<Float, Index>::Save( const char* fileName ) { return this->SaveCache( fileName, *this, bvh4Data, (size_t)usedBlocks * 64 ); }

TEMPLATED bool BVH4_CPU<Float, Index>::Load( const char* fileName, const Index expectedTris )
{
	std::fstream s{ fileName, s.binary | s.in };
	if (!this->LoadCache( s, *this, expectedTris )) return false;
	this->ReadCacheBlock( s, bvh4Data, (size_t)usedBlocks * 64 ), allocatedBlocks = usedBlocks;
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
				leaf->SetData( tinybvh_xyz( v0 ), tinybvh_xyz( e1 ), tinybvh_xyz( e2 ), primIdx, l );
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
	bvh4.lQuads = lQuads, bvh4.c_int = c_int, bvh4.c_trav = c_trav, bvh4.acceptOriented = true;
	oriented = bvh4.bvh.isOriented(), orientation = bvh4.bvh.orientation; // the identity when not oriented
	bvh4.ConvertForCPULayout();
	if (&original != &bvh4) original = bvh4; // avoid caller holding freed pointer.
	// from here on only bvh4.bvh.primIdx is read; the binary nodes can go.
	if (discard && bvh4.ownBVH) AlignedFree( bvh4.bvh.bvhNode ), bvh4.bvh.bvhNode = 0;
	// start conversion: the place of every node in 64-byte blocks. Leaves are stored only as leaf blocks:
	// they get no node record.
	const Index nodeCount = bvh4.usedNodes;
	constexpr uint32_t NODE_BLOCKS = sizeof( BVHNode ) / 64, LEAF_BLOCKS = sizeof( BVHTriLeaf ) / 64;
	uint32_t* blocks = (uint32_t*)AlignedAlloc( (size_t)nodeCount * sizeof( uint32_t ) );
	uint32_t* base = (uint32_t*)AlignedAlloc( (size_t)nodeCount * sizeof( uint32_t ) );
	Index* order = (Index*)AlignedAlloc( (size_t)nodeCount * sizeof( Index ) );
	const Index interior = bvh4.BlockLayout( NODE_BLOCKS, LEAF_BLOCKS, blocks, base, order );
	// allocate if needed: the root's subtree is the whole layout.
	const uint32_t blocksNeeded = blocks[0];
	// Child slots store the block index in 29 bits; refuse to build beyond that.
	BVH_FATAL_ERROR_IF( blocksNeeded > 0x1fffffff, "BVH4_CPU::ConvertFrom, BVH does not fit in 29-bit block indices." );
	if (allocatedBlocks < blocksNeeded)
	{
		AlignedFree( bvh4Data );
		bvh4Data = (CacheLine*)AlignedAlloc( (size_t)blocksNeeded * 64 );
		allocatedBlocks = (uint32_t)blocksNeeded;
	}
	CopyBasePropertiesFrom( bvh4 );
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
	bvh8.bvh.settings.autoOrient = settings.autoOrient; // the rotation is carried here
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

TEMPLATED bool BVH8_CPU<Float, Index>::Save( const char* fileName ) { return this->SaveCache( fileName, *this, bvh8Data, (size_t)usedBlocks * 64 ); }

TEMPLATED bool BVH8_CPU<Float, Index>::Load( const char* fileName, const Index expectedTris )
{
	std::fstream s{ fileName, s.binary | s.in };
	if (!this->LoadCache( s, *this, expectedTris )) return false;
	this->ReadCacheBlock( s, bvh8Data, (size_t)usedBlocks * 64 ), allocatedBlocks = usedBlocks;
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
	bvh8.lQuads = lQuads, bvh8.c_int = c_int, bvh8.c_trav = c_trav, bvh8.acceptOriented = true;
	oriented = bvh8.bvh.isOriented(), orientation = bvh8.bvh.orientation; // the identity when not oriented
	bvh8.ConvertForCPULayout();
	if (&original != &bvh8) original = bvh8; // avoid caller from holding freed pointer.
	if (discard && bvh8.ownBVH) AlignedFree( bvh8.bvh.bvhNode ), bvh8.bvh.bvhNode = 0;
	// start conversion: the place of every node in 64-byte blocks. Leaves are stored only as leaf blocks:
	// they get no node record.
	const Index nodeCount = bvh8.usedNodes;
	constexpr uint32_t NODE_BLOCKS = sizeof( BVHNode ) / 64, LEAF_BLOCKS = sizeof( BVHTriLeaf ) / 64;
	uint32_t* blocks = (uint32_t*)AlignedAlloc( (size_t)nodeCount * sizeof( uint32_t ) );
	uint32_t* base = (uint32_t*)AlignedAlloc( (size_t)nodeCount * sizeof( uint32_t ) );
	Index* order = (Index*)AlignedAlloc( (size_t)nodeCount * sizeof( Index ) );
	const Index interior = bvh8.BlockLayout( NODE_BLOCKS, LEAF_BLOCKS, blocks, base, order );
	// allocate if needed: the root's subtree is the whole layout, followed by one extra leaf, a
	// degenerate 'null leaf' that unused child slots point to.
	const uint32_t nullLeafBlock = blocks[0], blocksNeeded = nullLeafBlock + LEAF_BLOCKS;
	// Child slots store the block index in 29 bits; refuse to build beyond that.
	BVH_FATAL_ERROR_IF( blocksNeeded > 0x1fffffff, "BVH8_CPU::ConvertFrom, BVH does not fit in 29-bit block indices." );
	if (allocatedBlocks < blocksNeeded)
	{
		AlignedFree( bvh8Data );
		bvh8Data = (CacheLine*)AlignedAlloc( (size_t)blocksNeeded * 64 );
		allocatedBlocks = blocksNeeded;
	}
	CopyBasePropertiesFrom( bvh8 );
	memset( bvh8Data + nullLeafBlock, 0, sizeof( BVHTriLeaf ) );
	// sweep 3: every node's address and its children's addresses are now known, so the nodes no
	// longer depend on each other. They are written in block order, so each task writes one
	// contiguous stretch of the output, front to back.
	const uint32_t tasks = TaskCount( PoolAvailable() && nodeCount >= (Index)MT_CONVERT_MIN_NODES, nodeCount, MT_CONVERT_TASK_NODES, MT_CONVERT_MAX_TASKS );
	ParallelFor( true, tasks, [&]( uint32_t task )
	{
		for (Index j = SliceStart( interior, task, tasks ), last = SliceStart( interior, task + 1, tasks ); j < last; j++) EmitNode( bvh8, base, nullLeafBlock, order[j] );
	} );
	usedBlocks = blocksNeeded;
	AlignedFree( blocks ), AlignedFree( base ), AlignedFree( order );
	// the layout is self-contained: release the MBVH and the rest of the BVH2, leaving bvh8 empty, as Load() leaves it.
	if (discard) bvh8 = MBVH<8, Float, Index>( context );
}

// BVH4_CPU and BVH8_CPU: octant dispatch
// ----------------------------------------------------------------------------

TEMPLATED int32_t BVH4_CPU<Float, Index>::Intersect( Ray& ray ) const
{
	VALIDATE_RAY( ray );
	if (UsesFilter( ray )) ISUNLIKELY return IntersectFiltered( ray ); // hook or ray flags
	if (!oriented) OCTANT_DISPATCH( IntersectOctant, ray )
		Ray local = tinybvh_rotated_ray( ray, orientation );
	const int32_t cost = [&]() -> int32_t { OCTANT_DISPATCH( IntersectOctant, local ) }();
	ray.hit = local.hit;
	return cost;
}

TEMPLATED bool BVH4_CPU<Float, Index>::IsOccluded( const Ray& ray ) const
{
	VALIDATE_RAY( ray );
	if (UsesFilter( ray )) ISUNLIKELY return IsOccludedFiltered( ray );
	if (!oriented) OCTANT_DISPATCH( IsOccludedOctant, ray )
		const Ray local = tinybvh_rotated_ray( ray, orientation );
	OCTANT_DISPATCH( IsOccludedOctant, local )
}

// The filter hook or ray flags, in functions of their own so the default path stays as it was.
TEMPLATED int32_t BVH4_CPU<Float, Index>::IntersectFiltered( Ray& ray ) const
{
	if (!oriented) OCTANT_DISPATCH( IntersectOctantFiltered, ray )
		Ray local = tinybvh_rotated_ray( ray, orientation );
	const int32_t cost = [&]() -> int32_t { OCTANT_DISPATCH( IntersectOctantFiltered, local ) }();
	ray.hit = local.hit;
	return cost;
}

TEMPLATED bool BVH4_CPU<Float, Index>::IsOccludedFiltered( const Ray& ray ) const
{
	if (!oriented) OCTANT_DISPATCH( IsOccludedOctantFiltered, ray )
		const Ray local = tinybvh_rotated_ray( ray, orientation );
	OCTANT_DISPATCH( IsOccludedOctantFiltered, local )
}

TEMPLATED void BVH4_CPU<Float, Index>::IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads ) const { tinybvh_intersect_batch( *this, rays, count, maxThreads ); }
TEMPLATED void BVH4_CPU<Float, Index>::IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads ) const { tinybvh_occluded_batch( *this, rays, count, occluded, maxThreads ); }

TEMPLATED int32_t BVH8_CPU<Float, Index>::Intersect( Ray& ray ) const
{
	VALIDATE_RAY( ray );
	if (UsesFilter( ray )) ISUNLIKELY return IntersectFiltered( ray ); // hook or ray flags
	if (!oriented) OCTANT_DISPATCH( IntersectOctant, ray )
		Ray local = tinybvh_rotated_ray( ray, orientation );
	const int32_t cost = [&]() -> int32_t { OCTANT_DISPATCH( IntersectOctant, local ) }();
	ray.hit = local.hit;
	return cost;
}

TEMPLATED bool BVH8_CPU<Float, Index>::IsOccluded( const Ray& ray ) const
{
	VALIDATE_RAY( ray );
	if (UsesFilter( ray )) ISUNLIKELY return IsOccludedFiltered( ray );
	if (!oriented) OCTANT_DISPATCH( IsOccludedOctant, ray )
		const Ray local = tinybvh_rotated_ray( ray, orientation );
	OCTANT_DISPATCH( IsOccludedOctant, local )
}

// The filter hook or ray flags, in functions of their own so the default path stays as it was.
TEMPLATED int32_t BVH8_CPU<Float, Index>::IntersectFiltered( Ray& ray ) const
{
	if (!oriented) OCTANT_DISPATCH( IntersectOctantFiltered, ray )
		Ray local = tinybvh_rotated_ray( ray, orientation );
	const int32_t cost = [&]() -> int32_t { OCTANT_DISPATCH( IntersectOctantFiltered, local ) }();
	ray.hit = local.hit;
	return cost;
}

TEMPLATED bool BVH8_CPU<Float, Index>::IsOccludedFiltered( const Ray& ray ) const
{
	if (!oriented) OCTANT_DISPATCH( IsOccludedOctantFiltered, ray )
		const Ray local = tinybvh_rotated_ray( ray, orientation );
	OCTANT_DISPATCH( IsOccludedOctantFiltered, local )
}

TEMPLATED void BVH8_CPU<Float, Index>::IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads ) const { tinybvh_intersect_batch( *this, rays, count, maxThreads ); }
TEMPLATED void BVH8_CPU<Float, Index>::IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads ) const { tinybvh_occluded_batch( *this, rays, count, occluded, maxThreads ); }

// DOBB_LUT implementation
// ----------------------------------------------------------------------------

// Proxy k-DOP axes: 3 coordinate axes, 6 edge diagonals, 4 cube-corner diagonals.
const bvhvec3 DOBB_LUT::proxyKDopAxes[DOBB_AXIS_COUNT] = {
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
	for (uint32_t axisIdx = 0; axisIdx < DOBB_AXIS_COUNT; axisIdx++) for (uint32_t i = 1; i <= DOBB_SMALL_M; i++)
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
	if (sinAngle > 0.0001f)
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

float DOBB_LUT::Similarity( const bvhvec3( &basis )[3], const uint32_t rotIdx ) const
{
	// absolute dot products of all axis pairs; the best permutation gives the similarity.
	const Mat3f rotMat = GetRawEntry( rotIdx );
	Mat3f dotMat;
	for (uint32_t i = 0; i < 3; i++)
	{
		const bvhvec3 r = rotMat.Column( i );
		for (uint32_t j = 0; j < 3; j++) dotMat.m[i][j] = fabsf( tinybvh_dot( r, basis[j] ) );
	}
	static const int perms[6][3] = { { 0, 1, 2 }, { 0, 2, 1 }, { 1, 0, 2 }, { 1, 2, 0 }, { 2, 0, 1 }, { 2, 1, 0 } };
	float maxSim = 0.0f;
	for (uint32_t i = 0; i < 6; i++)
		maxSim = tinybvh_max( maxSim, dotMat.m[0][perms[i][0]] + dotMat.m[1][perms[i][1]] + dotMat.m[2][perms[i][2]] );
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
	const uint32_t minorAxisFirst = (majorAxis + 1) % 3, minorAxisSecond = (majorAxis + 2) % 3;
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
	BVH_FATAL_ERROR( "DOBB_LUT::QuadSpherePointToProxyAxis(), the point is not on a proxy axis." );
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
	// build the binary BVH: using settings
	bvh8.bvh.Build( vertices, indices, primCount );
	bvh8.bvh.Compact();
	// leaves with at most 2 triangles (a no-op if that is already true)
	Quadify();
	// build 8-wide BVH using SAH-optimal widening
	bvh8.leafPrimLimit = 2;
	bvh8.ConvertFrom( bvh8.bvh );
	// create the oriented tree
	ConvertFrom( bvh8 );
}

// Quadify: split leaves until they hold at most 2 triangles. The first triangle of a leaf
// is paired with the triangle that minimizes the surface area of the pair's AABB.
TEMPLATED void BVH_DOBB<Float, Index>::Quadify()
{
	BVH& bvh2 = bvh8.bvh;
	// room for the new nodes: a leaf of n > 2 triangles becomes ceil( n / 2 ) leaves. Builds without
	// spatial splits allocate 2 nodes per triangle, which always suffices.
	Index extra = 0;
	for (Index i = 0; i < bvh2.usedNodes; i++)
		if (i != 1 && bvh2.bvhNode[i].isLeaf() && bvh2.bvhNode[i].triCount > 2) extra += 2 * ((bvh2.bvhNode[i].triCount + 1) / 2 - 1);
	BVH_FATAL_ERROR_IF( bvh2.usedNodes + extra > bvh2.allocatedNodes, "BVH_DOBB::Quadify(), the node pool has no room for the split leaves." );
	Index stack[DOBB_STACK_SIZE], stackIdx = 0;
	stack[stackIdx++] = 0;
	while (stackIdx > 0)
	{
		typename BVH::BVHNode& currNode = bvh2.bvhNode[stack[--stackIdx]];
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
		GET_PRIM_INDICES_I0_I1_I2( bvh2, bvh2.primIdx[firstTri] );
		const bvhvec3 vert0 = tinybvh_xyz( bvh2.verts[i0] ), vert1 = tinybvh_xyz( bvh2.verts[i1] ), vert2 = tinybvh_xyz( bvh2.verts[i2] );
		const bvhvec3 firstTriMin = tinybvh_min( vert0, tinybvh_min( vert1, vert2 ) );
		const bvhvec3 firstTriMax = tinybvh_max( vert0, tinybvh_max( vert1, vert2 ) );
		// find the best partner
		float minSA = BVH_FAR;
		Index minPairIdx = firstTri + 1;
		for (Index candidateIdx = firstTri + 1; candidateIdx < firstTri + currNode.triCount; candidateIdx++)
		{
			GET_PRIM_INDICES_I0_I1_I2( bvh2, bvh2.primIdx[candidateIdx] );
			const bvhvec3 candidateVert0 = tinybvh_xyz( bvh2.verts[i0] ), candidateVert1 = tinybvh_xyz( bvh2.verts[i1] ), candidateVert2 = tinybvh_xyz( bvh2.verts[i2] );
			const bvhvec3 extent =
				tinybvh_max( firstTriMax, tinybvh_max( candidateVert0, tinybvh_max( candidateVert1, candidateVert2 ) ) ) -
				tinybvh_min( firstTriMin, tinybvh_min( candidateVert0, tinybvh_min( candidateVert1, candidateVert2 ) ) );
			const float candidateSA = extent.x * extent.y + extent.y * extent.z + extent.z * extent.x;
			if (candidateSA < minSA) minSA = candidateSA, minPairIdx = candidateIdx;
		}
		// move the partner next to the first triangle
		tinybvh_swap( bvh2.primIdx[firstTri + 1], bvh2.primIdx[minPairIdx] );
		// split: left = the pair, right = the remainder; same scheme as BVH::SplitLeafs
		const Index leftIdx = bvh2.newNodePtr;
		typename BVH::BVHNode& left = bvh2.bvhNode[leftIdx], & right = bvh2.bvhNode[leftIdx + 1];
		left = currNode, right = currNode;
		left.triCount = 2, right.triCount = currNode.triCount - 2;
		right.leftFirst = currNode.leftFirst + 2;
		currNode.leftFirst = leftIdx, currNode.triCount = 0;
		bvh2.newNodePtr += 2;
		// the remainder may need further splitting
		stack[stackIdx++] = leftIdx + 1;
	}
	bvh2.usedNodes = bvh2.newNodePtr, bvh2.leafsSplit = 2;
	bvh2.Refit(); // the split nodes copied the bounds of their parent.
}

// Refit: extents only. Topology, slot layout and the per-node rotations stay as they are; the
// k-DOPs are recomputed from the current vertices and the child boxes requantized in each
// node's stored frame. Unlike BVH8_CPU::Refit, this does not convert again from the source.
TEMPLATED void BVH_DOBB<Float, Index>::Refit()
{
	BVH_FATAL_ERROR_IF( !refittable, "BVH_DOBB::Refit( .. ), refittable == false." );
	BVH_FATAL_ERROR_IF( dobbNode == 0, "BVH_DOBB::Refit( .. ), dobbNode == 0." );
	BVH_FATAL_ERROR_IF( hasHoles, "BVH_DOBB::Refit( .. ), bvh may have holes." );
	BVH_FATAL_ERROR_IF( bvh8.usedNodes == 0, "BVH_DOBB::Refit( .. ), the source MBVH is gone." );
	BVH_FATAL_ERROR_IF( !bvh8.bvh.verts, "BVH_DOBB::Refit( .. ), no vertex data." );
	BVH_FATAL_ERROR_IF( dobbTris == 0, "BVH_DOBB::Refit(), no triangle data; call Build or ConvertFrom first." );
	// pass 1: proxy k-DOPs, per MBVH node
	DOBBSidebandData* sideband = (DOBBSidebandData*)AlignedAlloc( bvh8.usedNodes * sizeof( DOBBSidebandData ) );
	for (int64_t nodeIdx = (int64_t)bvh8.usedNodes - 1; nodeIdx >= 0; nodeIdx--) CalcKDop( (Index)nodeIdx, sideband );
	// pass 2: top-down. Reproject the k-DOPs into each node's stored frame and requantize.
	Index stackBvhNodes[DOBB_STACK_SIZE], stackDobbNodes[DOBB_STACK_SIZE];
	stackBvhNodes[0] = 0, stackDobbNodes[0] = 0;
	Index stackIdx = 1;
	while (stackIdx > 0)
	{
		// pop the next (MBVH node, DOBB node) pair
		stackIdx--;
		const typename MBVH8::MBVHNode& currBvhNode = bvh8.mbvhNode[stackBvhNodes[stackIdx]];
		BVHNode& currDobbNode = dobbNode[stackDobbNodes[stackIdx]];
		bvhvec3 childMinPoint[8], childMaxPoint[8];
		ChildBoxes( currBvhNode, sideband, currDobbNode.Rotation(), childMinPoint, childMaxPoint );
		// quantization grid and quantized child bounds; slots, child base and rotation stay as they are
		QuantizeNode( currDobbNode, childMinPoint, childMaxPoint, currBvhNode.childCount );
		// interior children: their DOBB nodes follow the child base in slot order
		for (uint32_t childIdx = 0; childIdx < currBvhNode.childCount; childIdx++)
		{
			if (!(currDobbNode.iMask & (1u << childIdx))) continue;
			BVH_FATAL_ERROR_IF( stackIdx >= DOBB_STACK_SIZE, "BVH_DOBB::Refit( .. ), stack overflow; the tree is too deep." );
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
	return this->SaveCache( fileName, *this, dobbNode, (size_t)usedNodes * sizeof( BVHNode ), dobbTris, (size_t)usedTriBlocks * 16 );
}

TEMPLATED bool BVH_DOBB<Float, Index>::Load( const char* fileName, const Index expectedTris )
{
	std::fstream s{ fileName, s.binary | s.in };
	if (!this->LoadCache( s, *this, expectedTris )) return false;
	this->ReadCacheBlock( s, dobbNode, (size_t)usedNodes * sizeof( BVHNode ) ), allocatedNodes = usedNodes;
	this->ReadCacheBlock( s, dobbTris, (size_t)usedTriBlocks * 16 ), allocatedTriBlocks = usedTriBlocks;
	bvh8.DropReference( context ); // holds raw file data: reset, don't free.
	ownBVH8 = true, refittable = false;
	return true;
}

// Convert an MBVH<8> with at most 3 triangles per leaf to the DOBB layout. Pass 1 builds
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
	BVH_FATAL_ERROR_IF( bvh8.bvh.isOriented(), "BVH_DOBB::ConvertFrom( .. ), source BVH was built with autoOrient; not supported." );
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
		CalcKDop( (Index)nodeIdx, sideband );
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
				leafVerts[0] = tinybvh_xyz( bvh8.bvh.verts[i0] ), leafVerts[1] = tinybvh_xyz( bvh8.bvh.verts[i1] ), leafVerts[2] = tinybvh_xyz( bvh8.bvh.verts[i2] );
				CalcBasisVectorsFromTri( leafVerts, a0, a1, a2 );
			}
			else // leaf has 2 triangles (or 3, from an external MBVH: the frame is that of the first two)
			{
				const Index prim0 = bvh8.bvh.primIdx[currNode.firstTri];
				GET_PRIM_INDICES_I0_I1_I2( bvh8.bvh, prim0 );
				leafVerts[0] = tinybvh_xyz( bvh8.bvh.verts[i0] ), leafVerts[1] = tinybvh_xyz( bvh8.bvh.verts[i1] ), leafVerts[2] = tinybvh_xyz( bvh8.bvh.verts[i2] );
				const Index prim1 = bvh8.bvh.primIdx[currNode.firstTri + 1];
				GET_PRIM_INDICES_I0_I1_I2( bvh8.bvh, prim1 );
				leafVerts[3] = tinybvh_xyz( bvh8.bvh.verts[i0] ), leafVerts[4] = tinybvh_xyz( bvh8.bvh.verts[i1] ), leafVerts[5] = tinybvh_xyz( bvh8.bvh.verts[i2] );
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
			continue;
		}
		// internal node
		nodesNeeded++;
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
		// child boxes in the candidate frame, and their summed surface area
		const uint8_t candidateRotationIdx = sideband[currBvhIdx].rotation;
		bvhvec3 childMinPoint[8], childMaxPoint[8];
		ChildBoxes( currBvhNode, sideband, candidateRotationIdx, childMinPoint, childMaxPoint );
		bool hasLeafSlot = false;
		float DOBBSASum = 0.0f;
		for (uint32_t childIdx = 0; childIdx < currBvhNode.childCount; childIdx++)
		{
			const float a = childMaxPoint[childIdx].x - childMinPoint[childIdx].x;
			const float b = childMaxPoint[childIdx].y - childMinPoint[childIdx].y;
			const float c = childMaxPoint[childIdx].z - childMinPoint[childIdx].z;
			DOBBSASum += 2 * (a * b + a * c + b * c);
			if (bvh8.mbvhNode[currBvhNode.child[childIdx]].isLeaf()) hasLeafSlot = true;
		}
		// rotation decision; without rotation, the child boxes are their exact AABBs
		const bool shouldBeAABB = forceInternalAABB && !hasLeafSlot;
		const bool rotate = !shouldBeAABB && DOBBSASum < DOBB_ALPHA * sideband[currBvhIdx].AABBSASum;
		const uint8_t chosenRotation = rotate ? candidateRotationIdx : (uint8_t)DOBB_AABB_ROTATION;
		if (!rotate) ChildBoxes( currBvhNode, sideband, DOBB_AABB_ROTATION, childMinPoint, childMaxPoint );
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
}

// proxy k-DOP of one MBVH node: a leaf's over its vertices, an interior node's over its children (done first).
TEMPLATED void BVH_DOBB<Float, Index>::CalcKDop( const Index nodeIdx, DOBBSidebandData* sideband ) const
{
	DOBBSidebandData& entry = sideband[nodeIdx];
	for (uint32_t axisIdx = 0; axisIdx < DOBB_AXIS_COUNT; axisIdx++) entry.kDopPosExtents[axisIdx] = -BVH_FAR, entry.kDopNegExtents[axisIdx] = BVH_FAR;
	const typename MBVH8::MBVHNode& node = bvh8.mbvhNode[nodeIdx];
	if (node.isLeaf()) for (Index triIdx = 0; triIdx < node.triCount; triIdx++)
	{
		Index i0, i1, i2; // for GET_PRIM_INDICES_I0_I1_I2
		GET_PRIM_INDICES_I0_I1_I2( bvh8.bvh, bvh8.bvh.primIdx[node.firstTri + triIdx] );
		const bvhvec3 triVerts[3] = { tinybvh_xyz( bvh8.bvh.verts[i0] ), tinybvh_xyz( bvh8.bvh.verts[i1] ), tinybvh_xyz( bvh8.bvh.verts[i2] ) };
		for (uint32_t vertIdx = 0; vertIdx < 3; vertIdx++) for (uint32_t axisIdx = 0; axisIdx < DOBB_AXIS_COUNT; axisIdx++)
		{
			const float projection = tinybvh_dot( DOBB_LUT::proxyKDopAxes[axisIdx], triVerts[vertIdx] );
			entry.kDopNegExtents[axisIdx] = tinybvh_min( projection, entry.kDopNegExtents[axisIdx] );
			entry.kDopPosExtents[axisIdx] = tinybvh_max( projection, entry.kDopPosExtents[axisIdx] );
		}
	}
	else for (uint32_t childIdx = 0; childIdx < node.childCount; childIdx++)
	{
		const DOBBSidebandData& child = sideband[node.child[childIdx]];
		for (uint32_t axisIdx = 0; axisIdx < DOBB_AXIS_COUNT; axisIdx++)
		{
			entry.kDopNegExtents[axisIdx] = tinybvh_min( child.kDopNegExtents[axisIdx], entry.kDopNegExtents[axisIdx] );
			entry.kDopPosExtents[axisIdx] = tinybvh_max( child.kDopPosExtents[axisIdx], entry.kDopPosExtents[axisIdx] );
		}
	}
}

TEMPLATED void BVH_DOBB<Float, Index>::CalcBasisVectorsFromTri( const bvhvec3* triVerts, bvhvec3& a0, bvhvec3& a1, bvhvec3& a2 )
{
	// a0 and a1 are the two shorter edges, from the vertex they share.
	const bvhvec3 edges[3] = {
		triVerts[1] - triVerts[0], // (v0, v1) = e0
		triVerts[2] - triVerts[1], // (v1, v2) = e1
		triVerts[0] - triVerts[2]  // (v2, v0) = e2
	};
	const float lengthsSqd[3] = { tinybvh_dot( edges[0], edges[0] ), tinybvh_dot( edges[1], edges[1] ), tinybvh_dot( edges[2], edges[2] ) };
	uint32_t longestIdx = lengthsSqd[0] > lengthsSqd[1] ? 0 : 1;
	if (lengthsSqd[2] > lengthsSqd[longestIdx]) longestIdx = 2;
	const uint32_t midPointIdx = (longestIdx + 2) % 3;
	if (lengthsSqd[midPointIdx] < lengthsSqd[(midPointIdx + 2) % 3])
		a0 = edges[midPointIdx], a1 = -edges[(midPointIdx + 2) % 3];
	else
		a0 = -edges[(midPointIdx + 2) % 3], a1 = edges[midPointIdx];
	// orthonormal basis B
	a0 = tinybvh_normalize( a0 );
	a2 = tinybvh_normalize( tinybvh_cross( a0, a1 ) );
	a1 = tinybvh_normalize( tinybvh_cross( a2, a0 ) ); // normalized for safety
}

// child boxes of an MBVH node in the frame of rotationIdx, from the children's k-DOPs; for
// DOBB_AABB_ROTATION, the AABB part of the k-DOPs.
TEMPLATED void BVH_DOBB<Float, Index>::ChildBoxes( const typename MBVH8::MBVHNode& node, const DOBBSidebandData* sideband, const uint8_t rotationIdx, bvhvec3* childMinPoint, bvhvec3* childMaxPoint ) const
{
	if (rotationIdx == DOBB_AABB_ROTATION)
	{
		for (uint32_t childIdx = 0; childIdx < node.childCount; childIdx++)
		{
			const DOBBSidebandData& child = sideband[node.child[childIdx]];
			childMinPoint[childIdx] = bvhvec3( child.kDopNegExtents[0], child.kDopNegExtents[1], child.kDopNegExtents[2] );
			childMaxPoint[childIdx] = bvhvec3( child.kDopPosExtents[0], child.kDopPosExtents[1], child.kDopPosExtents[2] );
		}
		return;
	}
	const DOBB_LUT& lut = GetLUT();
	const DOBB_LUT::Mat3f rotation = lut.GetRawEntry( rotationIdx );
	const bvhvec3 rotatedAxes[6] = {
		rotation.Column( 0 ), -rotation.Column( 0 ),
		rotation.Column( 1 ), -rotation.Column( 1 ),
		rotation.Column( 2 ), -rotation.Column( 2 )
	};
	for (uint32_t childIdx = 0; childIdx < node.childCount; childIdx++)
	{
		const float* childNegExtents = sideband[node.child[childIdx]].kDopNegExtents;
		const float* childPosExtents = sideband[node.child[childIdx]].kDopPosExtents;
		// reproject the child's k-DOP onto each signed axis of the frame
		float rotatedAxesExtents[6];
		for (uint32_t rotatedAxesIdx = 0; rotatedAxesIdx < 6; rotatedAxesIdx++)
		{
			const DOBB_LUT::ReprojectionEntry& reprojection = lut.reprojectionLUT[rotationIdx][rotatedAxesIdx];
			// normals of the selected planes
			const bvhvec3 v0 = DOBB_LUT::proxyKDopAxes[reprojection.axisIdx[0]] * (float)reprojection.sign[0];
			const bvhvec3 v1 = DOBB_LUT::proxyKDopAxes[reprojection.axisIdx[1]] * (float)reprojection.sign[1];
			const bvhvec3 v2 = DOBB_LUT::proxyKDopAxes[reprojection.axisIdx[2]] * (float)reprojection.sign[2];
			// distances of the selected planes
			const float h0 = reprojection.sign[0] == 1 ? childPosExtents[reprojection.axisIdx[0]] : -childNegExtents[reprojection.axisIdx[0]];
			const float h1 = reprojection.sign[1] == 1 ? childPosExtents[reprojection.axisIdx[1]] : -childNegExtents[reprojection.axisIdx[1]];
			const float h2 = reprojection.sign[2] == 1 ? childPosExtents[reprojection.axisIdx[2]] : -childNegExtents[reprojection.axisIdx[2]];
			// apex point: intersection of the three planes
			const bvhvec3 c0 = tinybvh_cross( v1, v2 );
			const bvhvec3 apexPoint = (c0 * h0 + tinybvh_cross( v2, v0 ) * h1 + tinybvh_cross( v0, v1 ) * h2) / tinybvh_dot( v0, c0 );
			// axis extent: projection of the apex point onto the axis
			rotatedAxesExtents[rotatedAxesIdx] = tinybvh_dot( rotatedAxes[rotatedAxesIdx], apexPoint );
		}
		// even: extent along +axis (max), odd: extent along -axis (-min)
		childMinPoint[childIdx] = bvhvec3( -rotatedAxesExtents[1], -rotatedAxesExtents[3], -rotatedAxesExtents[5] );
		childMaxPoint[childIdx] = bvhvec3( rotatedAxesExtents[0], rotatedAxesExtents[2], rotatedAxesExtents[4] );
	}
}

TEMPLATED void BVH_DOBB<Float, Index>::QuantizeNode( BVHNode& node, const bvhvec3* childMinPoint, const bvhvec3* childMaxPoint, const uint32_t childCount ) const
{
	// quantization frame: union of the child boxes
	bvhvec3 minPoint( BVH_FAR ), maxPoint( -BVH_FAR );
	for (uint32_t childIdx = 0; childIdx < childCount; childIdx++)
	{
		minPoint = tinybvh_min( minPoint, childMinPoint[childIdx] );
		maxPoint = tinybvh_max( maxPoint, childMaxPoint[childIdx] );
	}
	// pad: the reprojection, the ray transform and the slab test round, which loses hits at faces and corners
	const bvhvec3 m = tinybvh_max( tinybvh_max( minPoint, -minPoint ), tinybvh_max( maxPoint, -maxPoint ) );
	const float pad = tinybvh_max( tinybvh_max( m.x, m.y ), m.z ) * DOBB_PAD;
	minPoint = minPoint - bvhvec3( pad ), maxPoint = maxPoint + bvhvec3( pad );
	node.nodeMinPoint = minPoint;
	float inverseScale[3]; // 2^-exponent, exact
	for (uint32_t axisIdx = 0; axisIdx < 3; axisIdx++)
	{
		const float extent = maxPoint[axisIdx] - minPoint[axisIdx];
		// guard against flat boxes
		int32_t exponent = extent > 0.0f ? (int32_t)ceilf( log2f( extent / 255.0f ) ) : -126;
		// clamp into float exponent range
		exponent = tinybvh_clamp( exponent, -126, 127 );
		// guard against ceil( log2f( .. ) ) rounding to an exponent that is too small
		if (exponent < 127 && ldexpf( 255.0f, exponent ) < extent) exponent++;
		node.exponent[axisIdx] = (uint8_t)(exponent + BVHNode::EXPONENT_BIAS);
		inverseScale[axisIdx] = ldexpf( 1.0f, -exponent );
	}
	// calculate the quantized bounds
	for (uint32_t childIdx = 0; childIdx < childCount; childIdx++)
	{
		// quantize, rounding outwards
		node.qLo[0][childIdx] = (uint8_t)tinybvh_clamp( floorf( (childMinPoint[childIdx][0] - pad - minPoint[0]) * inverseScale[0] ), 0.0f, 255.0f );
		node.qLo[1][childIdx] = (uint8_t)tinybvh_clamp( floorf( (childMinPoint[childIdx][1] - pad - minPoint[1]) * inverseScale[1] ), 0.0f, 255.0f );
		node.qLo[2][childIdx] = (uint8_t)tinybvh_clamp( floorf( (childMinPoint[childIdx][2] - pad - minPoint[2]) * inverseScale[2] ), 0.0f, 255.0f );
		node.qHi[0][childIdx] = (uint8_t)tinybvh_clamp( ceilf( (childMaxPoint[childIdx][0] + pad - minPoint[0]) * inverseScale[0] ), 0.0f, 255.0f );
		node.qHi[1][childIdx] = (uint8_t)tinybvh_clamp( ceilf( (childMaxPoint[childIdx][1] + pad - minPoint[1]) * inverseScale[1] ), 0.0f, 255.0f );
		node.qHi[2][childIdx] = (uint8_t)tinybvh_clamp( ceilf( (childMaxPoint[childIdx][2] + pad - minPoint[2]) * inverseScale[2] ), 0.0f, 255.0f );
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
	for (uint32_t leafTriIdx = 0; leafTriIdx < totalTriCount; leafTriIdx++)
	{
		bvhvec4* const triBlocks = dobbTris + (size_t)leafTriIdx * 3;
		// null when refitting: each triangle keeps its index in v0.w
		const Index primIdx = totalTriIndices ? totalTriIndices[leafTriIdx] : (Index)tinybvh_as_uint( triBlocks[2].w );
		Index i0, i1, i2;	// for GET_PRIM_INDICES_I0_I1_I2
		GET_PRIM_INDICES_I0_I1_I2( bvh8.bvh, primIdx );
		bvhvec4 vert0 = bvh8.bvh.verts[i0];
		const bvhvec4 vert1 = bvh8.bvh.verts[i1], vert2 = bvh8.bvh.verts[i2];
		triBlocks[0] = vert2 - vert0, triBlocks[1] = vert1 - vert0;
		vert0.w = tinybvh_as_float( (uint32_t)primIdx );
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
		const float stepSize[3] = { currNode.StepSize( 0 ), currNode.StepSize( 1 ), currNode.StepSize( 2 ) };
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
	const bvhvec3 e2 = tinybvh_xyz( triBlocks[0] ), e1 = tinybvh_xyz( triBlocks[1] ), v0 = tinybvh_xyz( triBlocks[2] );
	MOLLER_TRUMBORE_TEST( ray.hit.t, return );
	const Index primIdx = (Index)tinybvh_as_uint( triBlocks[2].w );
	if (opmap && !tinybvh_opmap_opaque( opmap, opmapN, primIdx, tinybvh_opmap_index( u, v, opmapN ) )) return;
	ray.hit.t = t, ray.hit.u = u, ray.hit.v = v;
	ray.SetHitPrim( primIdx );
}

TEMPLATED void BVH_DOBB<Float, Index>::IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads ) const { tinybvh_intersect_batch( *this, rays, count, maxThreads ); }
TEMPLATED void BVH_DOBB<Float, Index>::IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads ) const { tinybvh_occluded_batch( *this, rays, count, occluded, maxThreads ); }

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
		const float stepSize[3] = { currNode.StepSize( 0 ), currNode.StepSize( 1 ), currNode.StepSize( 2 ) };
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
	const bvhvec3 e2 = tinybvh_xyz( triBlocks[0] ), e1 = tinybvh_xyz( triBlocks[1] ), v0 = tinybvh_xyz( triBlocks[2] );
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
	if constexpr (BVHSIMDBuilders<Float, Index>::available)
	{
		if (!settings.binnedBVH) BuildBonsai(); else BuildSIMDSubtree( 0u, 0u );
		BuildSIMDFinalize();
		orderedNodes = settings.binnedBVH; // the Bonsai top tree refers back to cell roots with lower indices
		triCount = p > 0 ? p : (Index)(v.count / 3); // presplitting left the fragment count, as in Build
	}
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

// One mini tree, over a cell whose root bounds BuildBonsaiTrees has set.
TEMPLATED void BVH<Float, Index>::BuildBonsaiCell( const Index nodeIdx, const bool allowTasks )
{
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
	const Vec3 gridMin2 = root.aabbMin * Float( 2.0f );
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
	// cell root bounds, and from their areas the prune threshold of step 4, before the mini trees: with
	// keepSplitting, a mini tree node at or above it is split, as the pruning opens it (don-006).
	forEachCell( 0, C, [&]( Index c )
	{
		BVHNode& node = bvhNode[2 + c];
		Vec3 bmin( bvh_far<Float> ), bmax( -bvh_far<Float> );
		for (Index i = node.leftFirst, last = node.leftFirst + node.triCount; i < last; i++)
			bmin = tinybvh_min( bmin, fragment[primIdx[i]].bmin ), bmax = tinybvh_max( bmax, fragment[primIdx[i]].bmax );
		node.aabbMin = bmin, node.aabbMax = bmax;
	} );
	Float threshold = bvh_far<Float>;
	if (settings.bonsaiPruneFactor > 0)
	{
		Float areaSum = 0;
		for (Index c = 0; c < C; c++) areaSum += bvhNode[2 + c].SurfaceArea();
		threshold = settings.bonsaiPruneFactor * areaSum / (Float)C;
	}
	bonsaiSplitArea = threshold;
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
	bonsaiSplitArea = bvh_far<Float>;
	// 4. Pruning, against a fraction of the average mini tree root area. Two passes: count, then
	// write the promoted nodes and freed pairs at offsets from a scan over the counts.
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
		t.settings = settings, t.settings.usePresplitting = false, t.settings.keepSplitting = true, t.settings.autoOrient = false;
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

// FILTER: with the filter hook and ray flags of 'bvh'.
template <typename Layout, int W, bool posX, bool posY, bool posZ, bool FILTER = false, typename Float, typename Index>
int32_t tinybvh_wide_intersect( const typename Layout::CacheLine* data, Ray<Float, Index>& ray, const uint32_t* opmap, const uint32_t opmapN,
	const BVHBase<Float, Index>* bvh = 0 )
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
		if constexpr (FILTER)
		{
			// all hits of the leaf first, then culling, the opacity map and the hook in ascending t
			Float t[Leaf::PRIMS], u[Leaf::PRIMS], v[Leaf::PRIMS], det[Leaf::PRIMS];
			uint32_t lanes = 0;
			for (uint32_t i = 0; i < Leaf::PRIMS; i++) if (leaf->Hit( i, ray, tcur, t[i], u[i], v[i], det[i] )) lanes |= 1u << i;
			const int32_t lane = lanes ? tinybvh_leaf_accept<false>( *bvh, ray, lanes, t, u, v, det, leaf->primIdx ) : -1;
			if (lane >= 0)
			{
				ray.hit.t = tcur = t[lane], ray.hit.u = u[lane], ray.hit.v = v[lane];
				ray.SetHitPrim( leaf->primIdx[lane] );
				if (ray.mask & RAY_FLAG_FIRST_HIT) return (int32_t)steps;
			}
		}
		else for (uint32_t i = 0; i < Leaf::PRIMS; i++)
		{
			Float t, u, v;
			if (!leaf->Intersect( i, ray, tcur, t, u, v, opmap, opmapN )) continue;
			ray.hit.t = tcur = t, ray.hit.u = u, ray.hit.v = v;
			ray.SetHitPrim( leaf->primIdx[i] );
		}
		do { if (!stackPtr) return (int32_t)steps; nodeIdx = nodeStack[--stackPtr]; } while (distStack[stackPtr] > tcur);
	}
}

template <typename Layout, int W, bool posX, bool posY, bool posZ, bool FILTER = false, typename Float, typename Index>
bool tinybvh_wide_occluded( const typename Layout::CacheLine* data, const Ray<Float, Index>& ray, const uint32_t* opmap, const uint32_t opmapN,
	const BVHBase<Float, Index>* bvh = 0 )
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
		if constexpr (FILTER)
		{
			Float t[Leaf::PRIMS], u[Leaf::PRIMS], v[Leaf::PRIMS], det[Leaf::PRIMS];
			uint32_t lanes = 0;
			for (uint32_t i = 0; i < Leaf::PRIMS; i++) if (leaf->Hit( i, ray, ray.hit.t, t[i], u[i], v[i], det[i] )) lanes |= 1u << i;
			if (lanes && tinybvh_leaf_accept<true>( *bvh, ray, lanes, t, u, v, det, leaf->primIdx ) >= 0) return true;
		}
		else for (uint32_t i = 0; i < Leaf::PRIMS; i++)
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
TEMPLATED PER_OCTANT int32_t BVH4_CPU<Float, Index>::IntersectOctantFiltered( Ray& ray ) const
{
	return tinybvh_wide_intersect<BVH4_CPU, 4, posX, posY, posZ, true>( bvh4Data, ray, opmap, opmapN, this );
}
TEMPLATED PER_OCTANT bool BVH4_CPU<Float, Index>::IsOccludedOctantFiltered( const Ray& ray ) const
{
	return tinybvh_wide_occluded<BVH4_CPU, 4, posX, posY, posZ, true>( bvh4Data, ray, opmap, opmapN, this );
}
TEMPLATED PER_OCTANT int32_t BVH8_CPU<Float, Index>::IntersectOctantFiltered( Ray& ray ) const
{
	return tinybvh_wide_intersect<BVH8_CPU, 8, posX, posY, posZ, true>( bvh8Data, ray, opmap, opmapN, this );
}
TEMPLATED PER_OCTANT bool BVH8_CPU<Float, Index>::IsOccludedOctantFiltered( const Ray& ray ) const
{
	return tinybvh_wide_occluded<BVH8_CPU, 8, posX, posY, posZ, true>( bvh8Data, ray, opmap, opmapN, this );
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
			const Vec3 a0 = tinybvh_xyz( verts0[i0] ), b0 = tinybvh_xyz( verts0[i1] ), c0 = tinybvh_xyz( verts0[i2] );
			const Vec3 a1 = tinybvh_xyz( verts1[i0] ), b1 = tinybvh_xyz( verts1[i1] ), c1 = tinybvh_xyz( verts1[i2] );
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
			const Vec3 a0 = tinybvh_xyz( verts0[i0] ), b0 = tinybvh_xyz( verts0[i1] ), c0 = tinybvh_xyz( verts0[i2] );
			const Vec3 a1 = tinybvh_xyz( verts1[i0] ), b1 = tinybvh_xyz( verts1[i1] ), c1 = tinybvh_xyz( verts1[i2] );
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
	v0 = tinybvh_motion_lerp( tinybvh_xyz( verts0[i0] ), tinybvh_xyz( verts1[i0] ), t0, t1 );
	v1 = tinybvh_motion_lerp( tinybvh_xyz( verts0[i1] ), tinybvh_xyz( verts1[i1] ), t0, t1 );
	v2 = tinybvh_motion_lerp( tinybvh_xyz( verts0[i2] ), tinybvh_xyz( verts1[i2] ), t0, t1 );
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

TEMPLATED void BVH_Motion<Float, Index>::IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads ) const { tinybvh_intersect_batch( *this, rays, count, maxThreads ); }
TEMPLATED void BVH_Motion<Float, Index>::IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads ) const { tinybvh_occluded_batch( *this, rays, count, occluded, maxThreads ); }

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
	// an oriented BVH's root box is in its own frame: take the corners back to object space
	const Mat4* orient = 0;
	if (blas->layout == LAYOUT_BVH && ((const impl::BVH<Float, Index>*)blas)->isOriented()) orient = &((const impl::BVH<Float, Index>*)blas)->orientation;
	if constexpr (bvh_traits<Float>::wide_layouts)
	{
		if (blas->layout == LAYOUT_BVH4_CPU && ((const impl::BVH4_CPU<Float, Index>*)blas)->isOriented()) orient = &((const impl::BVH4_CPU<Float, Index>*)blas)->orientation;
		if (blas->layout == LAYOUT_BVH8_SIMD && ((const impl::BVH8_CPU<Float, Index>*)blas)->isOriented()) orient = &((const impl::BVH8_CPU<Float, Index>*)blas)->orientation;
	}
	const bool rotated = orient != 0;
	Mat4 back;
	for (int32_t r = 0; r < 4; r++) for (int32_t c = 0; c < 4; c++) back[r * 4 + c] = rotated && r < 3 && c < 3 ? (*orient)[c * 4 + r] : Float( r == c ? 1 : 0 );
	auto corner = [&]( const int32_t j )
	{
		const Vec3 p( j & 1 ? bmax.x : bmin.x, j & 2 ? bmax.y : bmin.y, j & 4 ? bmax.z : bmin.z );
		return rotated ? tinybvh_transform_vector( p, back ) : p;
	};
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
			const Vec3 p = corner( j );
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
		const Vec3 p = corner( j );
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
TEMPLATED bool BVHBase<Float, Index>::TriHit( const Ray& ray, const Slice& vrts, const Index i0, const Index i1, const Index i2, Float& tHit, Float& uHit, Float& vHit ) const
{
	return TriHit( ray, vrts[i0], vrts[i1], vrts[i2], tHit, uHit, vHit );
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
	const Vec3 C = tinybvh_xyz( p0 ) - ray.O;
	const Vec3 A = tinybvh_xyz( p1 ) - ray.O;
	const Vec3 B = tinybvh_xyz( p2 ) - ray.O;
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
	const Vec3 v0 = tinybvh_xyz( p0 ), e1 = tinybvh_xyz( p1 - p0 ), e2 = tinybvh_xyz( p2 - p0 );
	MOLLER_TRUMBORE_TEST( ray.hit.t, return false );
	tHit = t, uHit = u, vHit = v;
#endif
	return true;
}

// IntersectTri
TEMPLATED void BVHBase<Float, Index>::IntersectTri( Ray& ray, const Index triIdx, const Slice& vrts, const Index i0, const Index i1, const Index i2 ) const
{
	IntersectTri( ray, triIdx, vrts[i0], vrts[i1], vrts[i2] );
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
TEMPLATED bool BVHBase<Float, Index>::TriOccludes( const Ray& ray, const Slice& vrts, const Index triIdx, const Index i0, const Index i1, const Index i2 ) const
{
	return TriOccludes( ray, triIdx, vrts[i0], vrts[i1], vrts[i2] );
}
TEMPLATED template <typename V> bool BVHBase<Float, Index>::TriOccludes( const Ray& ray, const Index triIdx, const V& v0, const V& v1, const V& v2 ) const
{
	Float t, u, v;
	if (!TriHit( ray, v0, v1, v2, t, u, v )) return false;
	// occluded, unless the opacity map says otherwise.
	return !opmap || tinybvh_opmap_opaque( opmap, opmapN, triIdx, tinybvh_opmap_index( u, v, opmapN ) );
}

// TriAccepted: the triangle test, culling, the opacity map, then the filter hook.
TEMPLATED template <typename V> bool BVHBase<Float, Index>::TriAccepted( const Ray& ray, const Index triIdx, const V& v0, const V& v1, const V& v2, Float& t, Float& u, Float& v ) const
{
	if (!TriHit( ray, v0, v1, v2, t, u, v )) return false;
	const uint32_t flags = ray.mask;
	if (flags & (RAY_FLAG_CULL_BACK | RAY_FLAG_CULL_FRONT))
	{
		// the facing as the Moeller-Trumbore test sees it, also under WATERTIGHT_TRITEST
		const Vec3 p0 = tinybvh_xyz( v0 ), e1 = tinybvh_xyz( v1 ) - p0, e2 = tinybvh_xyz( v2 ) - p0;
		if (tinybvh_culled( flags, tinybvh_dot( e1, tinybvh_cross( ray.D, e2 ) ) )) return false;
	}
	if (opmap && !tinybvh_opmap_opaque( opmap, opmapN, triIdx, tinybvh_opmap_index( u, v, opmapN ) )) return false;
	return !filter || (flags & RAY_FLAG_OPAQUE) || filter( ray, triIdx, t, u, v, filterData );
}
TEMPLATED template <typename V> bool BVHBase<Float, Index>::IntersectTriFiltered( Ray& ray, const Index triIdx, const V& v0, const V& v1, const V& v2 ) const
{
	Float t, u, v;
	if (!TriAccepted( ray, triIdx, v0, v1, v2, t, u, v )) return false;
	ray.hit.t = t, ray.hit.u = u, ray.hit.v = v;
	ray.SetHitPrim( triIdx );
	return true;
}

// PrecomputeTriangle (helper), transforms a triangle to the format used in:
// Fast Ray-Triangle Intersections by Coordinate Transformation. Baldwin & Weber, 2016.
// Improved precision suggestion by Niels Brunekreef.
TEMPLATED void BVHBase<Float, Index>::PrecomputeTriangle( const Slice& vert, const Index i0, const Index i1, const Index i2, void* dst )
{
	Float T[12];
	Vec3 v0 = tinybvh_xyz( vert[i0] ), v1 = tinybvh_xyz( vert[i1] ), v2 = tinybvh_xyz( vert[i2] );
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
// SplitFragMask: which halves have an area; a non-empty zero-area half (a sliver) joins the kept half's box.
TEMPLATED uint32_t BVH<Float, Index>::SplitFragMask( Fragment& left, Fragment& right )
{
	const Vec3 el = left.bmax - left.bmin, er = right.bmax - right.bmin;
	const bool l = el.x >= 0 && el.y >= 0 && el.z >= 0 && tinybvh_halfarea( el ) > 0;
	const bool r = er.x >= 0 && er.y >= 0 && er.z >= 0 && tinybvh_halfarea( er ) > 0;
	if (l != r)
	{
		Fragment& kept = l ? left : right;
		const Fragment& lost = l ? right : left;
		if (lost.bmin.x <= lost.bmax.x && lost.bmin.y <= lost.bmax.y && lost.bmin.z <= lost.bmax.z)
			kept.bmin = tinybvh_min( kept.bmin, lost.bmin ), kept.bmax = tinybvh_max( kept.bmax, lost.bmax );
	}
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
	if (!vertIdx) v0 = tinybvh_xyz( verts[vidx] ), v1 = tinybvh_xyz( verts[vidx + 1] ), v2 = tinybvh_xyz( verts[vidx + 2] );
	else v0 = tinybvh_xyz( verts[vertIdx[vidx]] ), v1 = tinybvh_xyz( verts[vertIdx[vidx + 1]] ), v2 = tinybvh_xyz( verts[vertIdx[vidx + 2]] );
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

// Static Load of a wide layout: its own cache file, or a BVH file that 'convert' turns into it via m.
TEMPLATED template <class T, class M, class F> void BVHBase<Float, Index>::LoadLayout( const char* fileName, const BVHContext& ctx, T& result, M& m, const F& convert )
{
	uint32_t header = 0;
	Index tris = 0;
	if (!tinybvh_peek_cache( fileName, header, tris )) return;
	if (header == result.CacheHeader()) { result.Load( fileName, tris ); return; }
	BVH src = BVH::Load( fileName, ctx );
	if (src.usedNodes == 0) return;
	result.settings = src.settings; // as saved
	result.PassSettingsTo( m );
	m.bvh = tinybvh_move( src );
	convert();
	m = M( result.context );
}

TEMPLATED BVH<Float, Index> BVH<Float, Index>::Load( const char* fileName, BVHContext ctx )
{
	BVH result( ctx );
	result.Load( fileName, Slice( nullptr, 0, 0 ), 0, 0 );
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

TEMPLATED BVH4_CPU<Float, Index> BVH4_CPU<Float, Index>::Load( const char* fileName, BVHContext ctx )
{
	BVH4_CPU result( ctx );
	// ConvertFrom collapses from the binary tree itself, so the bvh4 nodes are built on the way.
	Base::LoadLayout( fileName, ctx, result, result.bvh4, [&] { result.ConvertFrom( result.bvh4 ); } );
	return result;
}

TEMPLATED BVH8_CPU<Float, Index> BVH8_CPU<Float, Index>::Load( const char* fileName, BVHContext ctx )
{
	BVH8_CPU result( ctx );
	Base::LoadLayout( fileName, ctx, result, result.bvh8, [&] { result.ConvertFrom( result.bvh8 ); } );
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
	aabbMin = bvhvec3( 0.0f ), aabbMax = bvhvec3( 1 ); // a voxel object is always (1,1,1) in object space.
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

void VoxelSet::IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads ) const { tinybvh_intersect_batch( *this, rays, count, maxThreads ); }
void VoxelSet::IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads ) const { tinybvh_occluded_batch( *this, rays, count, occluded, maxThreads ); }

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

#ifdef ENABLE_HAIR_SUPPORT

// BVH_Hair implementation
// ----------------------------------------------------------------------------

BVH_Hair::~BVH_Hair() { Release(); }

void BVH_Hair::Release()
{
	AlignedFree( hairNode ), AlignedFree( pieceTable ), AlignedFree( capsule ), AlignedFree( curveData );
	hairNode = 0, pieceTable = 0, capsule = 0, curveData = 0, pieceCount = 0, usedNodes = allocatedNodes = 0;
}

BVH_Hair::BVH_Hair( BVH_Hair&& other ) noexcept
{
	(BVHBase&)*this = (const BVHBase&)other;
	hairSettings = other.hairSettings, pieceCount = other.pieceCount;
	hairNode = other.hairNode, pieceTable = other.pieceTable, capsule = other.capsule, curveData = other.curveData;
	other.hairNode = 0, other.pieceTable = 0, other.capsule = 0, other.curveData = 0, other.pieceCount = 0;
}

BVH_Hair& BVH_Hair::operator=( BVH_Hair&& other ) noexcept
{
	if (this != &other) this->~BVH_Hair(), new (this) BVH_Hair( tinybvh_move( other ) );
	return *this;
}

// Out of line on purpose: one compiled copy serves the build (explicit capsules) and compact traversal, so the
// two storage forms stay bit-identical also under -ffast-math, where inlined copies may contract differently.
#if defined _MSC_VER
__declspec(noinline)
#elif defined __GNUC__ || defined __clang__
__attribute__( (noinline) )
#endif
bvhvec4 BVH_Hair::CurvePoint( const bvhvec4* b, const float t )
{
	const float s = 1 - t;
	return (s * s * s) * b[0] + (3 * s * s * t) * b[1] + (3 * s * t * t) * b[2] + (t * t * t) * b[3];
}

// Largest distance between the curve and the chord over [ta, tb], in 15 samples, relative to the radius there.
float BVH_Hair::ChordError( const bvhvec4* b, const float ta, const float tb )
{
	const bvhvec4 A = CurvePoint( b, ta ), B = CurvePoint( b, tb );
	const bvhvec3 d = tinybvh_xyz( B ) - tinybvh_xyz( A );
	const float L2 = tinybvh_dot( d, d );
	float worst = 0;
	for (int s = 1; s < 16; s++)
	{
		const bvhvec4 P = CurvePoint( b, ta + (tb - ta) * s / 16.0f );
		const bvhvec3 v = tinybvh_xyz( P ) - tinybvh_xyz( A );
		const float u = L2 > 0 ? tinybvh_min( 1.0f, tinybvh_max( 0.0f, tinybvh_dot( v, d ) / L2 ) ) : 0;
		worst = tinybvh_max( worst, tinybvh_length( v - u * d ) / P.w );
	}
	return worst;
}

// Bisection until the chord error is below the tolerance, at most 8 levels deep (256 pieces); emit( ta, tb )
// receives the pieces in order of t. Returns the piece count; 0 for an invalid curve (see Build).
template <class F> uint32_t BVH_Hair::CutCurve( const bvhvec4* b, const float tolerance, const F& emit )
{
	for (int k = 0; k < 4; k++)
	{
		uint32_t bits[4];
		memcpy( bits, &b[k], 16 ); // a bit test: isfinite may be optimized out under -ffast-math
		for (int c = 0; c < 4; c++) if ((bits[c] & 0x7f800000u) == 0x7f800000u) return 0;
		if (!(b[k].w > 0)) return 0;
	}
	float stackA[8], stackB[8], ta = 0, tb = 1;
	uint32_t stackD[8], sp = 0, depth = 0, count = 0;
	while (1)
	{
		if (depth < 8 && ChordError( b, ta, tb ) > tolerance)
		{
			const float tm = 0.5f * (ta + tb);
			stackA[sp] = tm, stackB[sp] = tb, stackD[sp++] = depth + 1, tb = tm, depth++;
			continue;
		}
		emit( ta, tb ), count++;
		if (sp == 0) break;
		sp--, ta = stackA[sp], tb = stackB[sp], depth = stackD[sp];
	}
	return count;
}

// Explicit storage: capsule end points from the piece table, with CurvePoint, as compact traversal evaluates them.
void BVH_Hair::MakeCapsules()
{
	AlignedFree( capsule ), capsule = 0;
	if (hairSettings.storage != STORE_EXPLICIT || pieceCount == 0) return;
	capsule = (Capsule*)AlignedAlloc( (size_t)pieceCount * sizeof( Capsule ) );
	const uint32_t slices = TaskCount( PoolAvailable(), pieceCount, MT_PREP_TASK_PRIMS, MT_PREP_MAX_TASKS );
	ParallelFor( PoolAvailable(), slices, [&]( uint32_t s )
	{
		for (uint32_t i = SliceStart( pieceCount, s, slices ); i < SliceStart( pieceCount, s + 1, slices ); i++)
		{
			const Piece& p = pieceTable[i];
			capsule[i].p0 = CurvePoint( curveData + p.curve * 4, PieceT( p.t0 ) ), capsule[i].p1 = CurvePoint( curveData + p.curve * 4, PieceT( p.t1 ) );
		}
	} );
}

void BVH_Hair::Build( const bvhvec4* curves, const uint32_t curveCount )
{
	BVH_FATAL_ERROR_IF( !curves && curveCount > 0, "BVH_Hair::Build( .. ), curves == 0." );
	BVH_FATAL_ERROR_IF( hairSettings.maxLeafPieces < 1 || hairSettings.maxLeafPieces > 15, "BVH_Hair::Build( .. ), maxLeafPieces must be 1..15." );
	{
		// a bit test, as for the curves: under -ffast-math a compare may assume that NaN does not occur
		uint32_t bits;
		memcpy( &bits, &hairSettings.chordTolerance, 4 );
		BVH_FATAL_ERROR_IF( (bits >> 31) || (bits & 0x7f800000u) == 0x7f800000u || bits == 0, "BVH_Hair::Build( .. ), chordTolerance must be positive and finite." );
	}
	BVH_FATAL_ERROR_IF( hairSettings.primitive != PRIM_CAPSULES, "BVH_Hair::Build( .. ), unsupported primitive." );
	BVH_FATAL_ERROR_IF( hairSettings.storage != STORE_EXPLICIT && hairSettings.storage != STORE_COMPACT, "BVH_Hair::Build( .. ), unknown storage." );
	Release();
	triCount = idxCount = curveCount;
	curveData = (bvhvec4*)AlignedAlloc( (size_t)curveCount * 4 * sizeof( bvhvec4 ) );
	if (curveCount) memcpy( curveData, curves, (size_t)curveCount * 4 * sizeof( bvhvec4 ) );
	// 1. cuts: piece counts per curve in slices, a scan, then the pieces at their offsets (cut again).
	const bool threads = PoolAvailable();
	const float tol = hairSettings.chordTolerance;
	uint32_t* first = (uint32_t*)AlignedAlloc( ((size_t)curveCount + 1) * 4 );
	const uint32_t cslices = TaskCount( threads, curveCount, 4096, MT_PREP_MAX_TASKS );
	ParallelFor( threads, cslices, [&]( uint32_t s )
	{
		for (uint32_t c = SliceStart( curveCount, s, cslices ); c < SliceStart( curveCount, s + 1, cslices ); c++)
			first[c + 1] = CutCurve( curveData + c * 4, tol, []( float, float ) {} );
	} );
	uint64_t total = 0;
	first[0] = 0;
	for (uint32_t c = 0; c < curveCount; c++) total += first[c + 1], first[c + 1] = (uint32_t)tinybvh_min( total, (uint64_t)0xffffffffu );
	BVH_FATAL_ERROR_IF( total > MAX_PIECES || total > (uint64_t)PRIM_IDX_MASK + 1, "BVH_Hair::Build( .. ), too many pieces." );
	pieceCount = (uint32_t)total;
	Piece* table = (Piece*)AlignedAlloc( (size_t)pieceCount * sizeof( Piece ) );
	ParallelFor( threads, cslices, [&]( uint32_t s )
	{
		for (uint32_t c = SliceStart( curveCount, s, cslices ); c < SliceStart( curveCount, s + 1, cslices ); c++)
		{
			Piece* out = table + first[c];
			CutCurve( curveData + c * 4, tol, [&]( float ta, float tb ) { *out++ = { c, (uint16_t)(ta * 32768), (uint16_t)(tb * 32768) }; } );
		}
	} );
	AlignedFree( first );
	// 2. no pieces: one node with four empty slots.
	if (pieceCount == 0)
	{
		AlignedFree( table );
		hairNode = (Node*)AlignedAlloc( sizeof( Node ) );
		for (int k = 0; k < 4; k++)
			hairNode->xmin[k] = hairNode->ymin[k] = hairNode->zmin[k] = hairNode->xmax[k] = hairNode->ymax[k] = hairNode->zmax[k] = 1e30f, hairNode->child[k] = 0;
		usedNodes = allocatedNodes = 1, aabbMin = aabbMax = bvhvec3( 0.0f );
		return;
	}
	// 3. piece boxes (the union of the end spheres), from capsules in curve order; BVH over the boxes,
	// splitting leaves larger than maxLeafPieces; 4-wide collapse.
	Capsule* cap = (Capsule*)AlignedAlloc( (size_t)pieceCount * sizeof( Capsule ) );
	const uint32_t pslices = TaskCount( threads, pieceCount, MT_PREP_TASK_PRIMS, MT_PREP_MAX_TASKS );
	ParallelFor( threads, pslices, [&]( uint32_t s )
	{
		for (uint32_t i = SliceStart( pieceCount, s, pslices ); i < SliceStart( pieceCount, s + 1, pslices ); i++)
		{
			const Piece& p = table[i];
			cap[i].p0 = CurvePoint( curveData + p.curve * 4, PieceT( p.t0 ) ), cap[i].p1 = CurvePoint( curveData + p.curve * 4, PieceT( p.t1 ) );
		}
	} );
	BVH bvh( context );
	bvh.settings = settings, bvh.settings.keepSplitting = true, bvh.hqLeafPrims = hairSettings.maxLeafPieces;
	bvh.c_int = c_int, bvh.c_trav = c_trav, bvh.customUserdata = cap;
	bvh.Build( []( const uint32_t i, bvhvec3& bmin, bvhvec3& bmax, void* userdata )
	{
		const Capsule& c = ((const Capsule*)userdata)[i];
		bmin = tinybvh_min( tinybvh_xyz( c.p0 ) - bvhvec3( c.p0.w ), tinybvh_xyz( c.p1 ) - bvhvec3( c.p1.w ) );
		bmax = tinybvh_max( tinybvh_xyz( c.p0 ) + bvhvec3( c.p0.w ), tinybvh_xyz( c.p1 ) + bvhvec3( c.p1.w ) );
	}, pieceCount );
	AlignedFree( cap );
	aabbMin = bvh.aabbMin, aabbMax = bvh.aabbMax;
	MBVH<4> m( context );
	m.ConvertFrom( bvh );
	// 4. pieces in leaf order.
	pieceTable = (Piece*)AlignedAlloc( (size_t)pieceCount * sizeof( Piece ) );
	ParallelFor( threads, pslices, [&]( uint32_t s )
	{
		for (uint32_t i = SliceStart( pieceCount, s, pslices ); i < SliceStart( pieceCount, s + 1, pslices ); i++) pieceTable[i] = table[bvh.primIdx[i]];
	} );
	AlignedFree( table );
	MakeCapsules();
	// 5. nodes, depth-first with parents before children: one per interior MBVH node (or one for a leaf root).
	uint32_t interior = 0;
	for (uint32_t i = 0; i < m.usedNodes; i++) if (!m.mbvhNode[i].isLeaf()) interior++;
	usedNodes = allocatedNodes = tinybvh_max( 1u, interior );
	hairNode = (Node*)AlignedAlloc( (size_t)usedNodes * sizeof( Node ) );
	auto setBox = [&]( Node& n, const int k, const bvhvec3& bmin, const bvhvec3& bmax )
	{
		n.xmin[k] = bmin.x, n.ymin[k] = bmin.y, n.zmin[k] = bmin.z, n.xmax[k] = bmax.x, n.ymax[k] = bmax.y, n.zmax[k] = bmax.z;
	};
	auto leafRef = [&]( const MBVH<4>::MBVHNode& l )
	{
		BVH_FATAL_ERROR_IF( l.triCount < 1 || l.triCount > 16, "BVH_Hair::Build( .. ), leaf size out of range." );
		return LEAF_BIT | ((l.triCount - 1) << 27) | l.firstTri;
	};
	struct Task { uint32_t src, parent, lane; };
	constexpr uint32_t stackSize = 3 * TINYBVH_STACK_SIZE + 4; // MBVH_WALK_STACK for M = 4
	Task stack[stackSize];
	uint32_t sp = 0, next = 0;
	stack[sp++] = { 0, 0, 0 };
	while (sp)
	{
		const Task t = stack[--sp];
		const MBVH<4>::MBVHNode& src = m.mbvhNode[t.src];
		Node& n = hairNode[next];
		if (next > 0) hairNode[t.parent].child[t.lane] = next;
		const uint32_t self = next++;
		const uint32_t children = src.isLeaf() ? 1 : src.childCount;
		for (int k = 0; k < 4; k++) setBox( n, k, bvhvec3( 1e30f ), bvhvec3( 1e30f ) ), n.child[k] = 0;
		if (src.isLeaf()) { setBox( n, 0, src.aabbMin, src.aabbMax ), n.child[0] = leafRef( src ); continue; } // a leaf root
		BVH_FATAL_ERROR_IF( sp + children > stackSize, "BVH_Hair::Build( .. ), tree too deep." );
		for (uint32_t k = children; k-- > 0; )
		{
			const MBVH<4>::MBVHNode& c = m.mbvhNode[src.child[k]];
			setBox( n, (int)k, c.aabbMin, c.aabbMax );
			if (c.isLeaf()) n.child[k] = leafRef( c ); else stack[sp++] = { src.child[k], self, k };
		}
	}
	BVH_FATAL_ERROR_IF( next != usedNodes, "BVH_Hair::Build( .. ), node count mismatch." );
}

bool BVH_Hair::Save( const char* fileName ) const
{
	const uint32_t format = FORMAT;
	return SaveCache( fileName, *this, &format, 4, hairNode, (size_t)usedNodes * sizeof( Node ), pieceTable, (size_t)pieceCount * sizeof( Piece ) );
}

bool BVH_Hair::Load( const char* fileName, const bvhvec4* curves, const uint32_t curveCount )
{
	BVH_FATAL_ERROR_IF( !curves && curveCount > 0, "BVH_Hair::Load( .. ), curves == 0." );
	std::fstream s{ fileName, s.binary | s.in };
	if (!s) return false;
	// the format word follows the header, the curve count and the object image: check it before LoadCache
	// overwrites this object.
	uint32_t format = 0;
	s.seekg( (std::streamoff)(sizeof( uint32_t ) + sizeof( uint32_t ) + sizeof( BVH_Hair )) );
	s.read( (char*)&format, 4 );
	if (!s || format != FORMAT) return false;
	s.seekg( 0 );
	if (!LoadCache( s, *this, curveCount )) return false;
	hairNode = 0, pieceTable = 0, capsule = 0, curveData = 0; // the image's pointers are from the saving process
	s.read( (char*)&format, 4 );
	ReadCacheBlock( s, hairNode, (size_t)usedNodes * sizeof( Node ) );
	ReadCacheBlock( s, pieceTable, (size_t)pieceCount * sizeof( Piece ) );
	if (!s) { Release(); return false; }
	allocatedNodes = usedNodes;
	curveData = (bvhvec4*)AlignedAlloc( (size_t)curveCount * 4 * sizeof( bvhvec4 ) );
	if (curveCount) memcpy( curveData, curves, (size_t)curveCount * 4 * sizeof( bvhvec4 ) );
	MakeCapsules();
	return true;
}

// BVH_Hair traversal (ruben-007)
// ----------------------------------------------------------------------------

#ifndef BVH_HAIR_SORT_CHILDREN
// nearest hit: 1 visits a node's children nearest first, by sorted entry distances; 0 in slot order (about 10x
// slower on the bunny, ruben-007); 2 by the child box's corner along the ray, the order BVH4_CPU's perm stores
#define BVH_HAIR_SORT_CHILDREN 1
#endif

// Per ray, once: the slab test uses O and rD (t in units of D); the leaf test works in distances along the
// unit direction, which keeps the capsule test's precision independent of the length of D.
struct BVH_Hair::HairRay
{
	bvhvec3 O, rD, dir;
	float len, invLen;
	HairRay( const Ray& ray ) : O( ray.O ), rD( ray.rD )
	{
		len = tinybvh_length( ray.D ), invLen = len > 0 ? 1 / len : 0;
		dir = ray.D * invLen;
	}
};

void BVH_Hair::PieceEnds( const uint32_t piece, bvhvec4& a, bvhvec4& b ) const
{
	if (capsule) { a = capsule[piece].p0, b = capsule[piece].p1; return; }
	const Piece& p = pieceTable[piece];
	a = CurvePoint( curveData + p.curve * 4, PieceT( p.t0 ) ), b = CurvePoint( curveData + p.curve * 4, PieceT( p.t1 ) );
}

// The capsule of a piece: spheres (a, a.w) and (b, b.w) and their tangent cone. Every root, entry and exit,
// of the body and of both spheres is considered; the nearest with 1e-3 * r < d < dmax wins. The origin is
// first moved along the ray to its closest approach to the capsule's axis line, so that the quadratics are
// solved near the capsule; distances are then measured from there and the shift is added back.
#ifndef BVH_HAIR_EARLY_OUT
#define BVH_HAIR_EARLY_OUT 1 // reject pieces whose axis line the ray's line passes farther than the larger radius (tom-012)
#endif
bool BVH_Hair::PieceHit( const HairRay& r, const uint32_t piece, const float dmax, float& d, float& u ) const
{
	bvhvec4 a4, b4;
	PieceEnds( piece, a4, b4 );
	const bvhvec3 pa = tinybvh_xyz( a4 ), pb = tinybvh_xyz( b4 ), rd = r.dir;
	const float ra = a4.w, rb = b4.w;
	const bvhvec3 ba = pb - pa, w0 = r.O - pa;
#if BVH_HAIR_EARLY_OUT
	// The capsule lies within max( ra, rb ) of its axis line: a ray whose line passes farther cannot hit it.
	// The distance |w0 . n| / |n| (n = rd x ba) carries an error of a few ulps of w0, hence the margin, which
	// keeps the test from rejecting anything the full test below would hit.
	{
		const bvhvec3 n = tinybvh_cross( rd, ba );
		const float wn = tinybvh_dot( w0, n );
		const float margin = 1.02f * tinybvh_max( ra, rb ) + 1e-6f * tinybvh_max( fabsf( w0.x ), tinybvh_max( fabsf( w0.y ), fabsf( w0.z ) ) );
		if (wn * wn > margin * margin * tinybvh_dot( n, n )) return false;
	}
#endif
	// the shift: to the ray's closest approach to the capsule's axis line, or, for a ray along the axis,
	// to the point nearest the first end.
	const float c0 = tinybvh_dot( rd, ba ), c1 = tinybvh_dot( ba, ba ), denom = c1 - c0 * c0;
	const float shift = denom > 1e-4f * c1 ? (c0 * tinybvh_dot( ba, w0 ) - c1 * tinybvh_dot( rd, w0 )) / denom : -tinybvh_dot( rd, w0 );
	const bvhvec3 ro = r.O + shift * rd;
	const bvhvec3 oa = ro - pa, ob = ro - pb;
	const float rr = ra - rb, m0 = tinybvh_dot( ba, ba ), m1 = tinybvh_dot( ba, oa ), m2 = tinybvh_dot( ba, rd );
	const float m3 = tinybvh_dot( rd, oa ), m6 = tinybvh_dot( ob, rd );
	const float d2 = m0 - rr * rr, invM0 = m0 > 0 ? 1 / m0 : 0;
	// Pieces can be 1000 radii long: differences of products such as m0 m5 - m1 m1 would cancel to about
	// (L / r)^2 float epsilons. They are formed as cross products instead (Lagrange identities), which keeps
	// every term of the order of the result.
	const bvhvec3 baXrd = tinybvh_cross( ba, rd ), baXoa = tinybvh_cross( ba, oa ), oaXrd = tinybvh_cross( oa, rd ), obXrd = tinybvh_cross( ob, rd );
	float best = dmax, bestS = 0;
	bool found = false;
	auto consider = [&]( const float t )
	{
		const float dist = shift + t;
		if (!(dist < best)) return;
		const float s = tinybvh_min( 1.0f, tinybvh_max( 0.0f, (m1 + t * m2) * invM0 ) );
		if (!(dist > 1e-3f * (ra + (rb - ra) * s))) return; // self-hit rule
		best = dist, bestS = s, found = true;
	};
	// a sphere: mb = dot( o, rd ), perp = |o x rd|^2, o the origin relative to its center. side: -1 a, 1 b, 0 any
	auto sphere = [&]( const float mb, const float perp, const float rad, const int side )
	{
		const float h = rad * rad - perp;
		if (h < 0) return;
		const float q = sqrtf( h ), roots[2] = { -mb - q, -mb + q };
		for (const float t : roots)
		{
			const float y = m1 - ra * rr + t * m2;
			if (side == 0 || (side < 0 && y <= 0) || (side > 0 && y >= d2)) consider( t );
		}
	};
	if (!(d2 > 0))
	{
		// one sphere holds the other: the capsule is the larger sphere
		if (ra >= rb) sphere( m3, tinybvh_dot( oaXrd, oaXrd ), ra, 0 ); else sphere( m6, tinybvh_dot( obXrd, obXrd ), rb, 0 );
	}
	else
	{
		// the body's quadratic k2 t^2 + 2 k1 t + k0 = 0, with
		// k2 = m0 - m2^2 - rr^2, k1 = m0 m3 - m1 m2 - rr^2 m3 + rr ra m2, k0 = m0 m5 - m1^2 - |rr oa - ra ba|^2
		const bvhvec3 cone = rr * oa - ra * ba;
		const float k2 = tinybvh_dot( baXrd, baXrd ) - rr * rr;
		const float k1 = tinybvh_dot( baXrd, baXoa ) - rr * rr * m3 + rr * ra * m2;
		const float k0 = tinybvh_dot( baXoa, baXoa ) - tinybvh_dot( cone, cone );
		const float h = k1 * k1 - k0 * k2;
		if (h >= 0 && k2 != 0)
		{
			const float q = sqrtf( h ), ik2 = 1 / k2, roots[2] = { (-k1 - q) * ik2, (-k1 + q) * ik2 };
			for (const float t : roots)
			{
				const float y = m1 - ra * rr + t * m2;
				if (y > 0 && y < d2) consider( t );
			}
		}
		sphere( m3, tinybvh_dot( oaXrd, oaXrd ), ra, -1 ), sphere( m6, tinybvh_dot( obXrd, obXrd ), rb, 1 );
	}
	if (!found) return false;
	const Piece& p = pieceTable[piece];
	const float t0 = PieceT( p.t0 ), t1 = PieceT( p.t1 );
	d = best, u = t0 + bestS * (t1 - t0);
	return true;
}

int32_t BVH_Hair::IntersectPiece( Ray& ray, const uint32_t piece ) const
{
	const HairRay r( ray );
	float d, u;
	if (!PieceHit( r, piece, ray.hit.t * r.len, d, u )) return 0;
	ray.hit.t = d * r.invLen, ray.hit.u = u, ray.hit.v = 0, ray.SetHitPrim( piece );
	return 1;
}

// Nearest hit (ANY false) or any hit (ANY true, returns 1 if occluded). The four child boxes are tested
// at once; leaves among the children are tested on the spot, interior children go on a stack with their
// entry distance, which culls them when they come off it behind the current hit.
template <bool ANY> int32_t BVH_Hair::Traverse( Ray& ray ) const
{
	if (!hairNode || pieceCount == 0) return 0;
	const HairRay r( ray );
	float dmax = ray.hit.t * r.len, tmax = ray.hit.t; // the current hit as a distance, and in units of D
	uint32_t bestPiece = ~0u, node = 0, sp = 0;
	float bestU = 0;
	int32_t visits = 0;
	struct Entry { uint32_t node; float t; };
	Entry stack[3 * TINYBVH_STACK_SIZE];
#ifdef BVH_USESSE
	const __m128 ox = _mm_set1_ps( r.O.x ), oy = _mm_set1_ps( r.O.y ), oz = _mm_set1_ps( r.O.z );
	const __m128 rx = _mm_set1_ps( r.rD.x ), ry = _mm_set1_ps( r.rD.y ), rz = _mm_set1_ps( r.rD.z ), zero = _mm_setzero_ps();
#endif
	while (1)
	{
		visits++;
		const Node& n = hairNode[node];
		ALIGNED( 16 ) float tn[4];
		uint32_t mask;
	#ifdef BVH_USESSE
		const __m128 x0 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( n.xmin ), ox ), rx ), x1 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( n.xmax ), ox ), rx );
		const __m128 y0 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( n.ymin ), oy ), ry ), y1 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( n.ymax ), oy ), ry );
		const __m128 z0 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( n.zmin ), oz ), rz ), z1 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( n.zmax ), oz ), rz );
		const __m128 tmin = _mm_max_ps( _mm_max_ps( _mm_min_ps( x0, x1 ), _mm_min_ps( y0, y1 ) ), _mm_max_ps( _mm_min_ps( z0, z1 ), zero ) );
		const __m128 tfar = _mm_min_ps( _mm_min_ps( _mm_max_ps( x0, x1 ), _mm_max_ps( y0, y1 ) ), _mm_max_ps( z0, z1 ) );
		_mm_store_ps( tn, tmin );
		mask = (uint32_t)_mm_movemask_ps( _mm_and_ps( _mm_cmple_ps( tmin, tfar ), _mm_cmplt_ps( tmin, _mm_set1_ps( tmax ) ) ) );
	#else
		mask = 0;
		for (int k = 0; k < 4; k++)
		{
			const float x0 = (n.xmin[k] - r.O.x) * r.rD.x, x1 = (n.xmax[k] - r.O.x) * r.rD.x;
			const float y0 = (n.ymin[k] - r.O.y) * r.rD.y, y1 = (n.ymax[k] - r.O.y) * r.rD.y;
			const float z0 = (n.zmin[k] - r.O.z) * r.rD.z, z1 = (n.zmax[k] - r.O.z) * r.rD.z;
			const float tmin = tinybvh_max( tinybvh_max( tinybvh_min( x0, x1 ), tinybvh_min( y0, y1 ) ), tinybvh_max( tinybvh_min( z0, z1 ), 0.0f ) );
			const float tfar = tinybvh_min( tinybvh_min( tinybvh_max( x0, x1 ), tinybvh_max( y0, y1 ) ), tinybvh_max( z0, z1 ) );
			tn[k] = tmin;
			if (tmin <= tfar && tmin < tmax) mask |= 1u << k;
		}
	#endif
		// the children hit, nearest first for a nearest-hit query
		uint32_t order[4], count = 0;
		for (uint32_t k = 0; k < 4; k++) if ((mask >> k) & 1 && n.child[k]) order[count++] = k;
	#if BVH_HAIR_SORT_CHILDREN == 2
		float key[4]; // the box corner nearest the ray's origin side, projected on the direction
		for (uint32_t k = 0; k < 4; k++) key[k] = (r.rD.x > 0 ? n.xmin[k] : n.xmax[k]) * r.dir.x + (r.rD.y > 0 ? n.ymin[k] : n.ymax[k]) * r.dir.y + (r.rD.z > 0 ? n.zmin[k] : n.zmax[k]) * r.dir.z;
	#else
		const float* key = tn;
	#endif
		if (!ANY && BVH_HAIR_SORT_CHILDREN) for (uint32_t i = 1; i < count; i++)
			for (uint32_t j = i; j > 0 && key[order[j]] < key[order[j - 1]]; j--) { const uint32_t h = order[j]; order[j] = order[j - 1], order[j - 1] = h; }
		uint32_t inner[4], innerCount = 0;
		for (uint32_t i = 0; i < count; i++)
		{
			const uint32_t k = order[i], c = n.child[k];
			if (!(c & LEAF_BIT)) { inner[innerCount++] = k; continue; }
			if (!ANY && !(tn[k] < tmax)) continue; // behind a hit found in this node
			const uint32_t first = c & (MAX_PIECES - 1), last = first + ((c >> 27) & 15) + 1;
			for (uint32_t p = first; p < last; p++)
			{
				float d, u;
				if (!PieceHit( r, p, dmax, d, u )) continue;
				if (ANY) return 1;
				dmax = d, tmax = d * r.invLen, bestPiece = p, bestU = u;
			}
		}
		// interior children: the nearest is visited next, the others wait on the stack, farthest deepest
		for (uint32_t i = innerCount; i-- > 0; )
		{
			const uint32_t k = inner[i];
			if (!ANY && !(tn[k] < tmax)) continue;
			BVH_FATAL_ERROR_IF( sp == 3 * TINYBVH_STACK_SIZE, "BVH_Hair::Intersect( .. ), stack overflow." );
			stack[sp++] = { n.child[k], tn[k] };
		}
		bool more = false;
		while (sp && !more)
		{
			const Entry& e = stack[--sp];
			if (ANY || e.t < tmax) node = e.node, more = true;
		}
		if (!more) break;
	}
	if (!ANY && bestPiece != ~0u) ray.hit.t = tmax, ray.hit.u = bestU, ray.hit.v = 0, ray.SetHitPrim( bestPiece );
	return ANY ? 0 : visits;
}

int32_t BVH_Hair::Intersect( Ray& ray ) const { return Traverse<false>( ray ); }
bool BVH_Hair::IsOccluded( const Ray& ray ) const { Ray r = ray; return Traverse<true>( r ) != 0; }
void BVH_Hair::IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads ) const { tinybvh_intersect_batch( *this, rays, count, maxThreads ); }
void BVH_Hair::IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads ) const { tinybvh_occluded_batch( *this, rays, count, occluded, maxThreads ); }

TEMPLATED int32_t BVH_Hair::Intersect( impl::Ray<Float, Index>& ) const
{
	BVH_FATAL_ERROR( "BVH_Hair::Intersect, a BVH_Hair can only be traversed with a single precision ray." );
}
TEMPLATED bool BVH_Hair::IsOccluded( const impl::Ray<Float, Index>& ) const
{
	BVH_FATAL_ERROR( "BVH_Hair::IsOccluded, a BVH_Hair can only be traversed with a single precision ray." );
}

bvhvec3 BVH_Hair::GetNormal( const Ray& ray ) const
{
	const uint32_t piece = ray.hit.prim & PRIM_IDX_MASK;
	bvhvec4 a4, b4;
	PieceEnds( piece, a4, b4 );
	const bvhvec3 pa = tinybvh_xyz( a4 ), pb = tinybvh_xyz( b4 ), P = ray.O + ray.hit.t * ray.D, ba = pb - pa, w = P - pa;
	const float ra = a4.w, rb = b4.w, rr = ra - rb, m0 = tinybvh_dot( ba, ba ), d2 = m0 - rr * rr;
	const float y = tinybvh_dot( w, ba ) - ra * rr; // the leaf test's region measure: <= 0 sphere a, >= d2 sphere b
	bvhvec3 N;
	if (!(d2 > 0)) N = ra >= rb ? w : P - pb;
	else if (y <= 0) N = w;
	else if (y >= d2) N = P - pb;
	else
	{
		// on the cone: the radial direction, tilted towards the thin end by the taper
		const float L = sqrtf( m0 );
		const bvhvec3 axis = ba * (1 / L), radial = tinybvh_normalize( w - tinybvh_dot( w, axis ) * axis );
		N = radial * (sqrtf( d2 ) / L) + axis * (rr / L);
	}
	N = tinybvh_normalize( N );
	return tinybvh_dot( N, ray.D ) > 0 ? -N : N;
}

#endif

#ifdef ENABLE_DISPLACEMENT_SUPPORT

// BVH_Displaced implementation
// ----------------------------------------------------------------------------
// The prisms follow R. Hoetzlein, "Projective Displacement Mapping for Ray Traced Editable Surfaces" (Pacific
// Graphics 2025, arXiv 2502.02011), with per-vertex scaled normals, v_i + w (N_g + (N_i - (N_i . N_g) N_g) /
// max( N_i . N_g, creaseCos )) (paper Eq. 6), so every cap is parallel to the base triangle. The code is TinyBVH's:
// the surface definition, the clip against half-spaces that hold each prism, the error bound epsilon, the march
// and the min-max walk. (Until ruben-028 the prism clip was a port of the paper's CPU reference; the GPU kernel
// kernels/traverse_displaced.cl carries that port with its MIT notice.)

// Double precision vector for the prism and path math (bvhdbl3 is not part of every build).
struct DispD3
{
	double x, y, z;
	DispD3() = default;
	DispD3( const double a, const double b, const double c ) : x( a ), y( b ), z( c ) {}
	explicit DispD3( const bvhvec3& v ) : x( v.x ), y( v.y ), z( v.z ) {}
};
static inline DispD3 operator+( const DispD3& a, const DispD3& b ) { return DispD3( a.x + b.x, a.y + b.y, a.z + b.z ); }
static inline DispD3 operator-( const DispD3& a, const DispD3& b ) { return DispD3( a.x - b.x, a.y - b.y, a.z - b.z ); }
static inline DispD3 operator*( const DispD3& a, const double s ) { return DispD3( a.x * s, a.y * s, a.z * s ); }
static inline double tinybvh_dot( const DispD3& a, const DispD3& b ) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline DispD3 tinybvh_cross( const DispD3& a, const DispD3& b ) { return DispD3( a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x ); }
static inline double tinybvh_length( const DispD3& a ) { return sqrt( tinybvh_dot( a, a ) ); }
static inline DispD3 tinybvh_normalize( const DispD3& a ) { return a * (1.0 / tinybvh_length( a )); }

// Ray / five half-spaces that hold a prism (a slab along n, and three planes m.xyz . x <= m.w): the interval
// inside them within [0, tlimit], each plane moved out by a few ulps of the distances involved.
static bool DispHull( const bvhvec3& O, const bvhvec3& D, const bvhvec3& n, const float dlo, const float dhi, const bvhvec4* m, const float tlimit, float& tmin, float& tmax )
{
	float t0 = 0, t1 = tlimit;
	const float on = tinybvh_dot( n, O ), dn = tinybvh_dot( n, D ), tol = 1e-5f * (fabsf( on ) + fabsf( dlo ) + fabsf( dhi ));
	const float lo = dlo - tol, hi = dhi + tol;
	if (dn == 0) { if (on < lo || on > hi) return false; }
	else
	{
		const float r = 1 / dn, a = (lo - on) * r, b = (hi - on) * r;
		t0 = tinybvh_max( t0, tinybvh_min( a, b ) ), t1 = tinybvh_min( t1, tinybvh_max( a, b ) );
	}
	for (int k = 0; k < 3; k++)
	{
		const bvhvec3 mk( m[k].x, m[k].y, m[k].z );
		const float om = tinybvh_dot( mk, O ), dm = tinybvh_dot( mk, D );
		const float s = om - m[k].w - 1e-5f * (fabsf( om ) + fabsf( m[k].w )); // inside where s + t dm <= 0
		if (dm == 0) { if (s > 0) return false; }
		else if (dm > 0) t1 = tinybvh_min( t1, -s / dm );
		else t0 = tinybvh_max( t0, -s / dm );
	}
	if (!(t0 <= t1)) return false;
	tmin = t0, tmax = t1;
	return true;
}

#ifdef BVH_USESSE
// DispHull with the four normals n, m[0..2] in one register set: per plane the same operations in the same order,
// so the same interval.
static bool DispHullSSE( const bvhvec3& O, const bvhvec3& D, const BVH_Displaced::Hull& h, const float tlimit, float& tmin, float& tmax )
{
	__m128 r0 = _mm_loadu_ps( &h.n.x ), r1 = _mm_loadu_ps( &h.m[0].x ), r2 = _mm_loadu_ps( &h.m[1].x ), r3 = _mm_loadu_ps( &h.m[2].x );
	_MM_TRANSPOSE4_PS( r0, r1, r2, r3 ); // x, y and z of (n, m0, m1, m2); r3: (dlo, w0, w1, w2)
	const __m128 o = _mm_add_ps( _mm_add_ps( _mm_mul_ps( r0, _mm_set1_ps( O.x ) ), _mm_mul_ps( r1, _mm_set1_ps( O.y ) ) ), _mm_mul_ps( r2, _mm_set1_ps( O.z ) ) );
	const __m128 d = _mm_add_ps( _mm_add_ps( _mm_mul_ps( r0, _mm_set1_ps( D.x ) ), _mm_mul_ps( r1, _mm_set1_ps( D.y ) ) ), _mm_mul_ps( r2, _mm_set1_ps( D.z ) ) );
	ALIGNED( 16 ) float od[8];
	_mm_store_ps( od, o ), _mm_store_ps( od + 4, d );
	// the slab along n (lane 0), as DispHull
	float t0 = 0, t1 = tlimit;
	const float on = od[0], dn = od[4], tol = 1e-5f * (fabsf( on ) + fabsf( h.dlo ) + fabsf( h.dhi ));
	const float lo = h.dlo - tol, hi = h.dhi + tol;
	if (dn == 0) { if (on < lo || on > hi) return false; }
	else
	{
		const float r = 1 / dn, a = (lo - on) * r, b = (hi - on) * r;
		t0 = tinybvh_max( t0, tinybvh_min( a, b ) ), t1 = tinybvh_min( t1, tinybvh_max( a, b ) );
	}
	// the side planes (lanes 1..3): inside where s + t dm <= 0
	const __m128 absMask = _mm_castsi128_ps( _mm_set1_epi32( 0x7fffffff ) ), sign = _mm_castsi128_ps( _mm_set1_epi32( (int)0x80000000u ) );
	const __m128 s = _mm_sub_ps( _mm_sub_ps( o, r3 ), _mm_mul_ps( _mm_set1_ps( 1e-5f ), _mm_add_ps( _mm_and_ps( o, absMask ), _mm_and_ps( r3, absMask ) ) ) );
	const __m128 side = _mm_castsi128_ps( _mm_set_epi32( -1, -1, -1, 0 ) ), zero = _mm_setzero_ps();
	const __m128 dz = _mm_and_ps( side, _mm_cmpeq_ps( d, zero ) );
	if (_mm_movemask_ps( _mm_and_ps( dz, _mm_cmpgt_ps( s, zero ) ) )) return false;
	const __m128 t = _mm_div_ps( _mm_xor_ps( s, sign ), d ), inf = _mm_set1_ps( 1e30f );
	const __m128 pos = _mm_and_ps( side, _mm_cmpgt_ps( d, zero ) ), neg = _mm_and_ps( side, _mm_cmplt_ps( d, zero ) );
	__m128 up = _mm_or_ps( _mm_and_ps( pos, t ), _mm_andnot_ps( pos, inf ) ); // the far bounds
	__m128 dn4 = _mm_or_ps( _mm_and_ps( neg, t ), _mm_andnot_ps( neg, _mm_set1_ps( -1e30f ) ) ); // the near bounds
	up = _mm_min_ps( up, _mm_shuffle_ps( up, up, _MM_SHUFFLE( 1, 0, 3, 2 ) ) ), up = _mm_min_ps( up, _mm_shuffle_ps( up, up, _MM_SHUFFLE( 2, 3, 0, 1 ) ) );
	dn4 = _mm_max_ps( dn4, _mm_shuffle_ps( dn4, dn4, _MM_SHUFFLE( 1, 0, 3, 2 ) ) ), dn4 = _mm_max_ps( dn4, _mm_shuffle_ps( dn4, dn4, _MM_SHUFFLE( 2, 3, 0, 1 ) ) );
	t1 = tinybvh_min( t1, _mm_cvtss_f32( up ) ), t0 = tinybvh_max( t0, _mm_cvtss_f32( dn4 ) );
	if (!(t0 <= t1)) return false;
	tmin = t0, tmax = t1;
	return true;
}
#endif

// The ray's path through a prism, relative to t0 (tau = t - t0). In the prism's coordinates (barycentric b_k
// on the base triangle, height d above its plane) a point of the ray has b_k(tau) = B_k(tau) / A(tau), a ratio
// of quadratics, and d(tau) = d0 + dd tau. Traversal works with chords: over [p, q] a ratio R = P / A stays within
// M (q - p)^2 / 8 of the straight line between R(p) and R(q), with M a bound on |R''| (Curve).
struct BVH_Displaced::Path
{
	struct Quad { double c0, c1, c2; double operator()( const double t ) const { return c0 + t * (c1 + t * c2); } };
	Quad A, B[3];
	double d0, dd, t0;
	double curveB[3]; // bounds on |b_k''| over the clip interval (Bounds)
	double Bary( const int k, const double tau ) const { return B[k]( tau ) / A( tau ); }
	// range of a quadratic over [p, q]: its ends and its extremum
	static void QRange( const Quad& a, const double p, const double q, double& lo, double& hi )
	{
		const double ap = a( p ), aq = a( q );
		lo = tinybvh_min( ap, aq ), hi = tinybvh_max( ap, aq );
		if (a.c2 != 0)
		{
			const double s = -a.c1 / (2 * a.c2);
			if (s > p && s < q) { const double as = a( s ); lo = tinybvh_min( lo, as ), hi = tinybvh_max( hi, as ); }
		}
	}
	// A bound on |(P / A)''| over [p, q], from (P/A)'' = P'' / A - (2 P' A' + P A'') / A^2 + 2 P A'^2 / A^3 in
	// interval arithmetic; 1e300 where A may vanish.
	static double Curve( const Quad& P, const Quad& A, const double p, const double q )
	{
		double alo, ahi, plo, phi;
		QRange( A, p, q, alo, ahi ), QRange( P, p, q, plo, phi );
		const double amin = alo > 0 ? alo : (ahi < 0 ? -ahi : 0);
		if (!(amin > 0)) return 1e300;
		const double Pm = tinybvh_max( fabs( plo ), fabs( phi ) ), P2 = 2 * fabs( P.c2 ), A2 = 2 * fabs( A.c2 );
		const double P1 = tinybvh_max( fabs( P.c1 + 2 * P.c2 * p ), fabs( P.c1 + 2 * P.c2 * q ) );
		const double A1 = tinybvh_max( fabs( A.c1 + 2 * A.c2 * p ), fabs( A.c1 + 2 * A.c2 * q ) ), ia = 1 / amin;
		const double M = ia * (P2 + ia * (2 * P1 * A1 + Pm * A2 + 2 * Pm * A1 * A1 * ia));
		return M * (1 + 1e-6) + 1e-30;
	}
	void Bounds( const double p, const double q )
	{
		// Curve for the three B_k, sharing the range of A
		double alo, ahi;
		QRange( A, p, q, alo, ahi );
		const double amin = alo > 0 ? alo : (ahi < 0 ? -ahi : 0);
		if (!(amin > 0)) { curveB[0] = curveB[1] = curveB[2] = 1e300; return; }
		const double ia = 1 / amin, A2 = 2 * fabs( A.c2 ), A1 = tinybvh_max( fabs( A.c1 + 2 * A.c2 * p ), fabs( A.c1 + 2 * A.c2 * q ) );
		for (int k = 0; k < 3; k++)
		{
			double plo, phi;
			QRange( B[k], p, q, plo, phi );
			const double Pm = tinybvh_max( fabs( plo ), fabs( phi ) ), P2 = 2 * fabs( B[k].c2 );
			const double P1 = tinybvh_max( fabs( B[k].c1 + 2 * B[k].c2 * p ), fabs( B[k].c1 + 2 * B[k].c2 * q ) );
			curveB[k] = ia * (P2 + ia * (2 * P1 * A1 + Pm * A2 + 2 * Pm * A1 * A1 * ia)) * (1 + 1e-6) + 1e-30;
		}
	}
	void Setup( const bvhvec3* P, const bvhvec3* N, const float minDot, const Ray& ray, const double tStart )
	{
		const DispD3 V0( P[0] ), V1( P[1] ), V2( P[2] );
		const DispD3 ng = tinybvh_normalize( tinybvh_cross( V1 - V0, V2 - V0 ) ), T1 = tinybvh_normalize( V1 - V0 ), T2 = tinybvh_cross( ng, T1 );
		double sx[3], sy[3];
		for (int k = 0; k < 3; k++)
		{
			const DispD3 Nk( N[k] );
			const double ck = tinybvh_dot( Nk, ng ), kk = ck < minDot ? minDot : ck;
			const DispD3 tk = (Nk - ng * ck) * (1.0 / kk);
			sx[k] = tinybvh_dot( tk, T1 ), sy[k] = tinybvh_dot( tk, T2 );
		}
		const double v1x = tinybvh_dot( V1 - V0, T1 ), v1y = tinybvh_dot( V1 - V0, T2 ), v2x = tinybvh_dot( V2 - V0, T1 ), v2y = tinybvh_dot( V2 - V0, T2 );
		t0 = tStart;
		const DispD3 D( ray.D ), O = DispD3( ray.O ) + D * t0;
		const double ox = tinybvh_dot( O - V0, T1 ), oy = tinybvh_dot( O - V0, T2 ), Dx = tinybvh_dot( D, T1 ), Dy = tinybvh_dot( D, T2 );
		d0 = tinybvh_dot( O - V0, ng ), dd = tinybvh_dot( D, ng );
		// q(tau) = x - a0, e1 = a1 - a0, e2 = a2 - a0, with a_k = v_k + d s_k (v_0 = 0); all linear in tau
		const double q0x = ox - d0 * sx[0], q0y = oy - d0 * sy[0], q1x = Dx - dd * sx[0], q1y = Dy - dd * sy[0];
		const double f1x = sx[1] - sx[0], f1y = sy[1] - sy[0], f2x = sx[2] - sx[0], f2y = sy[2] - sy[0];
		const double e10x = v1x + d0 * f1x, e10y = v1y + d0 * f1y, e11x = dd * f1x, e11y = dd * f1y;
		const double e20x = v2x + d0 * f2x, e20y = v2y + d0 * f2y, e21x = dd * f2x, e21y = dd * f2y;
		auto cr = []( double a0x, double a0y, double a1x, double a1y, double b0x, double b0y, double b1x, double b1y ) {
			return Quad{ a0x * b0y - a0y * b0x, (a0x * b1y - a0y * b1x) + (a1x * b0y - a1y * b0x), a1x * b1y - a1y * b1x };
		};
		A = cr( e10x, e10y, e11x, e11y, e20x, e20y, e21x, e21y );
		B[1] = cr( q0x, q0y, q1x, q1y, e20x, e20y, e21x, e21y );
		B[2] = cr( e10x, e10y, e11x, e11y, q0x, q0y, q1x, q1y );
		B[0] = Quad{ A.c0 - B[1].c0 - B[2].c0, A.c1 - B[1].c1 - B[2].c1, A.c2 - B[1].c2 - B[2].c2 };
	}
};

struct BVH_Displaced::ClipCache { uint32_t face = ~0u; bool ok = false; Path path; double ta = 0, tb = 0; };

BVH_Displaced::~BVH_Displaced() { Release(); }

void BVH_Displaced::Release()
{
	AlignedFree( cornerP ), AlignedFree( cornerN ), AlignedFree( cornerUV ), AlignedFree( cornerScale );
	AlignedFree( faceData ), AlignedFree( faceHull ), AlignedFree( mapData ), AlignedFree( wideNode ), AlignedFree( patch ), AlignedFree( stepGrid ), AlignedFree( microH );
	cornerP = cornerN = 0, cornerUV = 0, cornerScale = 0, faceData = 0, faceHull = 0, mapData = 0, wideNode = 0, patch = 0, stepGrid = 0, stepW = stepH = 0, microH = 0;
	mapW = mapH = mipLevels = 0, gridLevel = 0, gridN = 1, degenerateCount = 0, wideNodes = patchCount = 0, mapLogW = 0;
	triCount = idxCount = usedNodes = allocatedNodes = 0;
	ReleaseGPU();
}

void BVH_Displaced::ReleaseGPU()
{
	AlignedFree( gpuNode ), AlignedFree( gpuFaceList ), AlignedFree( gpuFace ), AlignedFree( gpuSub ), AlignedFree( gpuRange );
	gpuNode = 0, gpuFaceList = 0, gpuFace = 0, gpuSub = 0, gpuRange = 0, gpuNodes = gpuStack = 0, gpuOptions[0] = 0;
}

BVH_Displaced::BVH_Displaced( BVH_Displaced&& other ) noexcept : prisms( tinybvh_move( other.prisms ) )
{
	(BVHBase&)*this = (const BVHBase&)other;
	displacementSettings = other.displacementSettings;
	cornerP = other.cornerP, cornerN = other.cornerN, cornerUV = other.cornerUV, cornerScale = other.cornerScale;
	faceData = other.faceData, faceHull = other.faceHull, mapData = other.mapData, mapW = other.mapW, mapH = other.mapH, mipLevels = other.mipLevels;
	memcpy( mipOffset, other.mipOffset, sizeof( mipOffset ) ), memcpy( mipW, other.mipW, sizeof( mipW ) ), memcpy( mipH, other.mipH, sizeof( mipH ) );
	gridLevel = other.gridLevel, gridN = other.gridN, degenerateCount = other.degenerateCount;
	wideNode = other.wideNode, patch = other.patch, wideNodes = other.wideNodes, patchCount = other.patchCount;
	mapLogW = other.mapLogW, stepGrid = other.stepGrid, stepW = other.stepW, stepH = other.stepH, microH = other.microH;
	other.stepGrid = 0, other.microH = 0;
	gpuNode = other.gpuNode, gpuFaceList = other.gpuFaceList, gpuFace = other.gpuFace, gpuSub = other.gpuSub, gpuRange = other.gpuRange;
	gpuNodes = other.gpuNodes, gpuStack = other.gpuStack, memcpy( gpuOptions, other.gpuOptions, sizeof( gpuOptions ) );
	other.gpuNode = 0, other.gpuFaceList = 0, other.gpuFace = 0, other.gpuSub = 0, other.gpuRange = 0;
#ifdef TINYBVH_DISPLACED_KNOBS
	knobs = other.knobs, patchLog2 = other.patchLog2, patchMinEps = other.patchMinEps, noDegen = other.noDegen;
#endif
	prisms.customUserdata = this; // the callbacks find the mesh through it
	other.cornerP = other.cornerN = 0, other.cornerUV = 0, other.cornerScale = 0, other.faceData = 0, other.faceHull = 0, other.mapData = 0;
	other.wideNode = 0, other.patch = 0;
	other.Release();
}

BVH_Displaced& BVH_Displaced::operator=( BVH_Displaced&& other ) noexcept
{
	if (this != &other) this->~BVH_Displaced(), new (this) BVH_Displaced( tinybvh_move( other ) );
	return *this;
}

// Height map: wrapping texel access and the bilinear sample the surface is defined with.
float BVH_Displaced::Texel( int32_t x, int32_t y ) const
{
	return mapData[(uint32_t)(x & (int32_t)(mapW - 1)) + ((uint32_t)(y & (int32_t)(mapH - 1)) << mapLogW)]; // wrapped
}

float BVH_Displaced::Height( const bvhvec2& uv ) const
{
	const float x = uv.x * mapW - 0.5f, y = uv.y * mapH - 0.5f, fx = floorf( x ), fy = floorf( y );
	const float ax = x - fx, ay = y - fy;
	// the texels Texel( ix .. ix + 1, iy .. iy + 1 ) would fetch, wrapped by masks (the sides are powers of two)
	const int32_t W = (int32_t)mapW, H = (int32_t)mapH, x0 = (int32_t)fx & (W - 1), y0 = (int32_t)fy & (H - 1);
	const int32_t x1 = (x0 + 1) & (W - 1), r0 = y0 << mapLogW, r1 = ((y0 + 1) & (H - 1)) << mapLogW;
	const float t00 = mapData[x0 + r0], t10 = mapData[x1 + r0], t01 = mapData[x0 + r1], t11 = mapData[x1 + r1];
	const float top = t00 + (t10 - t00) * ax, bottom = t01 + (t11 - t01) * ax;
	return displacementSettings.heightOffset + displacementSettings.heightScale * (top + (bottom - top) * ay);
}

// Min-max mipmap: level L >= 1 holds (lo, hi) over 2^L x 2^L texels (sizes round up); level 0 is the texels.
void BVH_Displaced::BuildMip( const float* heights, const uint32_t width, const uint32_t height )
{
	mapW = width, mapH = height, mipLevels = 1, mipW[0] = width, mipH[0] = height, mipOffset[0] = 0;
	mapLogW = 0;
	while ((1u << mapLogW) < width) mapLogW++;
	uint64_t total = (uint64_t)width * height;
	for (uint32_t w = width, h = height; w > 1 || h > 1; mipLevels++)
		w = (w + 1) / 2, h = (h + 1) / 2, mipW[mipLevels] = w, mipH[mipLevels] = h, mipOffset[mipLevels] = (uint32_t)total, total += 2ull * w * h;
	BVH_FATAL_ERROR_IF( total > 0xffffffffull, "BVH_Displaced::Build( .. ), height map too large." );
	mapData = (float*)AlignedAlloc( total * sizeof( float ) );
	memcpy( mapData, heights, (size_t)width * height * sizeof( float ) );
	for (uint32_t L = 1; L < mipLevels; L++)
	{
		const uint32_t cw = mipW[L - 1], ch = mipH[L - 1];
		for (uint32_t y = 0; y < mipH[L]; y++) for (uint32_t x = 0; x < mipW[L]; x++)
		{
			float lo = 1e30f, hi = -1e30f;
			for (uint32_t dy = 0; dy < 2; dy++) for (uint32_t dx = 0; dx < 2; dx++)
			{
				const uint32_t cx = x * 2 + dx, cy = y * 2 + dy;
				if (cx >= cw || cy >= ch) continue;
				const float* c = L == 1 ? mapData + cx + cy * cw : mapData + mipOffset[L - 1] + 2 * (cx + cy * cw);
				lo = tinybvh_min( lo, c[0] ), hi = tinybvh_max( hi, L == 1 ? c[0] : c[1] );
			}
			float* p = mapData + mipOffset[L] + 2 * (x + y * mipW[L]);
			p[0] = lo, p[1] = hi;
		}
	}
}

// Range of the texels in [x0, x1] x [y0, y1] (inclusive, inside the map), from the level where it spans at most
// 2 x 2 entries.
void BVH_Displaced::RangeRect( const int32_t x0, const int32_t x1, const int32_t y0, const int32_t y1, float& lo, float& hi ) const
{
	uint32_t L = 0;
	while (((x1 >> L) - (x0 >> L) > 1 || (y1 >> L) - (y0 >> L) > 1) && L + 1 < mipLevels) L++;
	for (int32_t y = y0 >> L; y <= (y1 >> L); y++) for (int32_t x = x0 >> L; x <= (x1 >> L); x++)
	{
		const uint32_t i = (uint32_t)tinybvh_min( x, (int32_t)mipW[L] - 1 ) + (uint32_t)tinybvh_min( y, (int32_t)mipH[L] - 1 ) * mipW[L];
		if (L == 0) lo = tinybvh_min( lo, mapData[i] ), hi = tinybvh_max( hi, mapData[i] );
		else lo = tinybvh_min( lo, mapData[mipOffset[L] + 2 * i] ), hi = tinybvh_max( hi, mapData[mipOffset[L] + 2 * i + 1] );
	}
}

// KNOB_TIGHT_EPS: the largest |difference| of horizontally (sx) and of vertically (sy) neighbouring texels, and the
// largest |texel| (amax), over the texels that bilinear samples at uv in [u0, u1] x [v0, v1] read (one texel of slack,
// wrapped as in Height), from the blocks of stepGrid that hold them.
void BVH_Displaced::TexelSteps( const double u0, const double u1, const double v0, const double v1, double& sx, double& sy, double& amax ) const
{
	const int64_t W = mapW, H = mapH, B = STEP_BLOCK;
	int64_t x0 = (int64_t)floor( u0 * W - 0.5 ) - 1, x1 = (int64_t)floor( u1 * W - 0.5 ) + 2;
	int64_t y0 = (int64_t)floor( v0 * H - 0.5 ) - 1, y1 = (int64_t)floor( v1 * H - 0.5 ) + 2;
	if (!(x1 - x0 < W)) x0 = 0, x1 = W - 1; // every column; the pair (W - 1, 0) belongs to column W - 1's block
	if (!(y1 - y0 < H)) y0 = 0, y1 = H - 1;
	float mx = 0, my = 0, ma = 0;
	for (int64_t y = y0; y <= y1; )
	{
		const int64_t yw = ((y % H) + H) % H;
		for (int64_t x = x0; x <= x1; )
		{
			const int64_t xw = ((x % W) + W) % W;
			const float* e = stepGrid + 3 * ((xw / B) + (yw / B) * stepW);
			mx = tinybvh_max( mx, e[0] ), my = tinybvh_max( my, e[1] ), ma = tinybvh_max( ma, e[2] );
			x += B - xw % B;
		}
		y += B - yw % B;
	}
	sx = mx, sy = my, amax = ma;
}

// Height range (in height units) that bilinear samples can take for uv in [u0, u1] x [v0, v1], with wrapping.
void BVH_Displaced::HeightRange( const float u0, const float u1, const float v0, const float v1, float& hlo, float& hhi ) const
{
	const int32_t x0 = (int32_t)floorf( u0 * mapW - 0.5f ), x1 = (int32_t)floorf( u1 * mapW - 0.5f ) + 1;
	const int32_t y0 = (int32_t)floorf( v0 * mapH - 0.5f ), y1 = (int32_t)floorf( v1 * mapH - 0.5f ) + 1;
	int32_t xs[2], xe[2], ys[2], ye[2], nx, ny;
	auto axis = []( int32_t a0, int32_t a1, int32_t size, int32_t* s, int32_t* e, int32_t& count ) {
		if (a1 - a0 + 1 >= size) { s[0] = 0, e[0] = size - 1, count = 1; return; }
		int32_t b0 = a0;
		if ((uint32_t)b0 >= (uint32_t)size) { b0 %= size; if (b0 < 0) b0 += size; }
		const int32_t b1 = b0 + (a1 - a0);
		if (b1 < size) { s[0] = b0, e[0] = b1, count = 1; return; }
		s[0] = b0, e[0] = size - 1, s[1] = 0, e[1] = b1 - size, count = 2;
	};
	axis( x0, x1, (int32_t)mapW, xs, xe, nx ), axis( y0, y1, (int32_t)mapH, ys, ye, ny );
	float lo = 1e30f, hi = -1e30f;
	for (int32_t a = 0; a < nx; a++) for (int32_t b = 0; b < ny; b++) RangeRect( xs[a], xe[a], ys[b], ye[b], lo, hi );
	const float s = displacementSettings.heightScale, o = displacementSettings.heightOffset;
	hlo = o + s * lo, hhi = o + s * hi;
	if (hlo > hhi) { const float t = hlo; hlo = hhi, hhi = t; }
}

// The surface. Out of line on purpose: one compiled copy serves Build (baked heights: hOut), traversal and
// MicroTriangle, so a tessellated reference gets the very same floats, also under -ffast-math, with or without baked
// heights. The micro-vertex k / n of the way along a base edge is evaluated in one canonical corner order (the corner
// with the smaller position first), so both triangles that share the edge compute the same point.
#if defined _MSC_VER
__declspec(noinline)
#elif defined __GNUC__ || defined __clang__
__attribute__( (noinline) )
#endif
bvhvec4 BVH_Displaced::MicroVertex( const uint32_t f, const uint32_t i, const uint32_t j, float* hOut ) const
{
	const uint32_t c = f * 3, n = gridN;
	const float* hb = microH ? microH + ((size_t)f * ((n + 1) * (n + 2) / 2) + i * (2 * n + 3 - i) / 2 + j) : 0;
	bvhvec3 p, d;
	float h;
	if (i + j == 0 || i == n || j == n) // a corner
	{
		const uint32_t k = c + (i == n ? 1 : (j == n ? 2 : 0));
		p = cornerP[k], d = Dir( k ), h = hb ? *hb : Height( cornerUV[k] );
	}
	else if (j == 0 || i == 0 || i + j == n) // a base edge
	{
		uint32_t ca = j == 0 ? c : (i == 0 ? c : c + 1), cb = j == 0 ? c + 1 : c + 2, k = j == 0 ? i : j;
		const bvhvec3 &pa = cornerP[ca], &pb = cornerP[cb];
		if (pb.x < pa.x || (pb.x == pa.x && (pb.y < pa.y || (pb.y == pa.y && pb.z < pa.z)))) { const uint32_t t = ca; ca = cb, cb = t, k = n - k; }
		const float w = (float)k / (float)n;
		p = cornerP[ca] + (cornerP[cb] - cornerP[ca]) * w;
		const bvhvec3 da = Dir( ca ), db = Dir( cb );
		d = da + (db - da) * w;
		h = hb ? *hb : Height( cornerUV[ca] + (cornerUV[cb] - cornerUV[ca]) * w );
	}
	else
	{
	const float invn = 1.0f / (float)n, b1 = (float)i * invn, b2 = (float)j * invn, b0 = (float)(n - i - j) * invn;
		p = cornerP[c] * b0 + cornerP[c + 1] * b1 + cornerP[c + 2] * b2;
		d = Dir( c ) * b0 + Dir( c + 1 ) * b1 + Dir( c + 2 ) * b2;
		h = hb ? *hb : Height( cornerUV[c] * b0 + cornerUV[c + 1] * b1 + cornerUV[c + 2] * b2 );
	}
	if (hOut) *hOut = h;
	return bvhvec4( p + h * d, 0 );
}

// displacementSettings.bakeLimit: every micro-vertex's height, by MicroVertex itself (before the table is attached),
// when the table is small enough.
void BVH_Displaced::BakeHeights()
{
	const uint32_t n = gridN, perFace = (n + 1) * (n + 2) / 2;
	const double floats = (double)triCount * perFace;
	if (!triCount || !(floats <= (double)displacementSettings.bakeLimit * mapW * mapH)) return;
	float* table = (float*)AlignedAlloc( (size_t)triCount * perFace * sizeof( float ) + 4 );
	const uint32_t slices = TaskCount( PoolAvailable(), triCount, 256, MT_PREP_MAX_TASKS );
	ParallelFor( PoolAvailable(), slices, [&]( uint32_t sl )
	{
		for (uint32_t f = SliceStart( triCount, sl, slices ); f < SliceStart( triCount, sl + 1, slices ); f++)
		{
			float* row = table + (size_t)f * perFace;
			for (uint32_t i = 0; i <= n; i++) for (uint32_t j = 0; i + j <= n; j++) MicroVertex( f, i, j, row++ );
		}
	} );
	microH = table;
}

void BVH_Displaced::MicroGrid( const uint32_t local, uint32_t g[6] ) const
{
	const uint32_t cell = local >> 1, i = cell >> gridLevel, j = cell & (gridN - 1);
	if (!(local & 1)) g[0] = i, g[1] = j, g[2] = i + 1, g[3] = j, g[4] = i, g[5] = j + 1;
	else g[0] = i + 1, g[1] = j, g[2] = i + 1, g[3] = j + 1, g[4] = i, g[5] = j + 1;
}

bool BVH_Displaced::MicroValid( const uint32_t local ) const
{
	const uint32_t cell = local >> 1, i = cell / gridN, j = cell % gridN;
	return local < MicroSlots() && i + j + (local & 1) < gridN;
}

void BVH_Displaced::MicroTriangle( const uint32_t tri, const uint32_t local, bvhvec4& v0, bvhvec4& v1, bvhvec4& v2 ) const
{
	uint32_t g[6];
	MicroGrid( local, g );
	v0 = MicroVertex( tri, g[0], g[1] ), v1 = MicroVertex( tri, g[2], g[3] ), v2 = MicroVertex( tri, g[4], g[5] );
}

// MicroVertex through the cache: the same floats, computed once per face visit while they stay in it.
bvhvec4 BVH_Displaced::CachedVertex( const uint32_t f, const uint32_t i, const uint32_t j, VertexCache& vc ) const
{
	const uint32_t key = (i << 16) | j, slot = (i * 5 + j * 3) & 63; // the 4 corners of a cell never collide
	if (vc.key[slot] != key) vc.key[slot] = key, vc.p[slot] = MicroVertex( f, i, j );
	return vc.p[slot];
}

bool BVH_Displaced::TestMicro( const uint32_t f, const uint32_t local, Ray& ray, uint32_t& hitLocal, VertexCache& vc ) const
{
	uint32_t g[6];
	MicroGrid( local, g );
	const bvhvec4 v0 = CachedVertex( f, g[0], g[1], vc ), v1 = CachedVertex( f, g[2], g[3], vc ), v2 = CachedVertex( f, g[4], g[5], vc );
	float t, u, v;
	if (!TriHit( ray, v0, v1, v2, t, u, v )) return false;
	ray.hit.t = t, ray.hit.u = u, ray.hit.v = v, hitLocal = local;
	return true;
}

// KNOB_MID_FRAME (research): the corners of the face's prism frame, P_k + h_mid D_k, when they are not the base
// triangle's; false: the frame is the base triangle.
bool BVH_Displaced::FrameCorners( const uint32_t f, bvhvec3 P[3] ) const
{
#ifdef TINYBVH_DISPLACED_KNOBS
	const float hm = faceHull[f].pad[0];
	if (hm == 0) return false;
	for (uint32_t k = 0; k < 3; k++) P[k] = cornerP[f * 3 + k] + hm * Dir( f * 3 + k );
	return true;
#else
	(void)f, (void)P;
	return false;
#endif
}

// Per face: the range d (distance to the base plane) of every surface point; epsilon, a bound on how far (in
// barycentric coordinates) a point of a micro-triangle can lie from its grid cell in the prism's coordinates;
// and the prism corners, dilated by epsilon. A face whose prism coordinates are ill-conditioned over its height
// range, or whose epsilon reaches 0.5, is degenerate: its box holds every surface point, and traversal tests all
// of its micro-triangles. All bounds are evaluated in double precision.
void BVH_Displaced::PrepareFace( const uint32_t f )
{
	const uint32_t c = f * 3;
	const double minDot = displacementSettings.creaseCos, s = 1.0 / gridN;
	Face& fd = faceData[f];
	const bvhvec2 uv0 = cornerUV[c], uv1 = cornerUV[c + 1], uv2 = cornerUV[c + 2];
	float hlo, hhi;
	HeightRange( tinybvh_min( uv0.x, tinybvh_min( uv1.x, uv2.x ) ), tinybvh_max( uv0.x, tinybvh_max( uv1.x, uv2.x ) ),
		tinybvh_min( uv0.y, tinybvh_min( uv1.y, uv2.y ) ), tinybvh_max( uv0.y, tinybvh_max( uv1.y, uv2.y ) ), hlo, hhi );
	// the prism frame: the base triangle, or (KNOB_MID_FRAME) the triangle at the middle of the height range, with
	// heights fl .. fh relative to it
	const float hm = Knob( KNOB_MID_FRAME ) ? 0.5f * (hlo + hhi) : 0.0f, fl = hlo - hm, fh = hhi - hm;
	bvhvec3 Pf[3] = { cornerP[c], cornerP[c + 1], cornerP[c + 2] };
	if (hm != 0) for (int k = 0; k < 3; k++) Pf[k] = cornerP[c + k] + hm * Dir( c + k );
	const DispD3 V[3] = { DispD3( Pf[0] ), DispD3( Pf[1] ), DispD3( Pf[2] ) };
	const DispD3 cr = tinybvh_cross( V[1] - V[0], V[2] - V[0] );
	const double area2 = tinybvh_length( cr );
	bool degen = !(area2 > 0);
	double dlo = 0, dhi = 0, eps = 0;
	if (!degen)
	{
		const DispD3 ng = cr * (1.0 / area2);
		DispD3 S[3];
		double g[3], tau = 0;
		for (int k = 0; k < 3; k++)
		{
			const DispD3 Nk( cornerN[c + k] );
			const double ck = tinybvh_dot( Nk, ng ), kk = ck < minDot ? minDot : ck;
			S[k] = ng + (Nk - ng * ck) * (1.0 / kk);
			const DispD3 Dk = Nk * (double)cornerScale[c + k];
			g[k] = tinybvh_dot( Dk, ng );
			tau = tinybvh_max( tau, tinybvh_length( Dk - S[k] * g[k] ) );
		}
		const double gmin = tinybvh_min( g[0], tinybvh_min( g[1], g[2] ) ), gmax = tinybvh_max( g[0], tinybvh_max( g[1], g[2] ) );
		const double cand[4] = { fl * gmin, fl * gmax, fh * gmin, fh * gmax };
		dlo = tinybvh_min( tinybvh_min( cand[0], cand[1] ), tinybvh_min( cand[2], cand[3] ) );
		dhi = tinybvh_max( tinybvh_max( cand[0], cand[1] ), tinybvh_max( cand[2], cand[3] ) );
		// float rounding of the micro-vertices and of the clip: a few ulps of the largest coordinate
		double maxabs = 0;
		for (int k = 0; k < 3; k++) for (int e = 0; e < 2; e++)
		{
			const DispD3 p = V[k] + S[k] * (e ? dhi : dlo);
			maxabs = tinybvh_max( maxabs, tinybvh_max( fabs( p.x ), tinybvh_max( fabs( p.y ), fabs( p.z ) ) ) );
		}
		const double ulp = maxabs * 1.1920929e-7;
		dlo -= 8 * ulp, dhi += 8 * ulp;
		// smallest singular value of M(d) = [E1 + d f1, E2 + d f2] over [dlo, dhi], bounded from below by
		// min_d det(d) / max_d |M(d)|_F (det is quadratic in d, |M|_F convex)
		const DispD3 f1 = S[1] - S[0], f2 = S[2] - S[0], E1 = V[1] - V[0], E2 = V[2] - V[0];
		auto detAt = [&]( double d ) { return tinybvh_dot( tinybvh_cross( E1 + f1 * d, E2 + f2 * d ), ng ); };
		auto frobAt = [&]( double d ) { const DispD3 a = E1 + f1 * d, b = E2 + f2 * d; return sqrt( tinybvh_dot( a, a ) + tinybvh_dot( b, b ) ); };
		double detMin = tinybvh_min( detAt( dlo ), detAt( dhi ) );
		{
			const double c0 = detAt( 0 ), cp = detAt( 1 ), cm = detAt( -1 ), c2 = 0.5 * (cp + cm) - c0, c1 = 0.5 * (cp - cm);
			if (c2 > 0) { const double dv = -c1 / (2 * c2); if (dv > dlo && dv < dhi) detMin = tinybvh_min( detMin, detAt( dv ) ); }
		}
		const double sigmaMid = detAt( 0.5 * (dlo + dhi) ) / frobAt( 0.5 * (dlo + dhi) );
		const double sigma = detMin / tinybvh_max( frobAt( dlo ), frobAt( dhi ) );
		const double sumF = tinybvh_length( f1 ) + tinybvh_length( f2 );
		const double H = tinybvh_max( fabs( (double)fl ), fabs( (double)fh ) );
		// a micro-vertex lies h (sum b_k g_k S_k - G S) + h sum b_k r_k, |r_k| <= tau, off the prism's surface d = h G,
		// G = sum b_k g_k, S = sum b_k S_k. The first term is the b-weighted covariance of g_k and S_k: at most
		// (gmax - gmin) sumF; KNOB_TIGHT_EPS: by Cauchy-Schwarz at most sqrt( (gmax - gmin)^2 / 4 ) sqrt( Dm^2 / 3 ),
		// Dm the largest |S_j - S_k| (the weighted spread of three points is at most Dm^2 (1 - sum b_k^2) / 2).
		const double Dm = tinybvh_max( tinybvh_length( f1 ), tinybvh_max( tinybvh_length( f2 ), tinybvh_length( f2 - f1 ) ) );
		const double kappa = (Knob( KNOB_TIGHT_EPS ) ? (gmax - gmin) * Dm * 0.28867513459481287 : (gmax - gmin) * sumF) + tau;
		const bool wouldDegen = !(sigmaMid > 0) || !(sigma > 0.02 * sigmaMid);
		degen = wouldDegen && !NoDegen();
		if (!degen)
		{
			const double eta = 1.4142135623730951 * H * kappa / sigma;
			// A point of a flat micro-triangle, X = sum w_i X_i, has d = sum w_i d_i exactly; at that d the prism map
			// is affine in b, so its b misses sum w_i b_i by |sum w_i (d_i - d) (S(b_i) - S(b))| / sigma: the spread of
			// d over the micro-triangle's corners (at most dhi - dlo) times its extent in b (s + 2 eta) times sumF.
			// KNOB_TIGHT_EPS bounds that spread from the map's texel steps near the face: neighbouring micro-vertices
			// differ by an edge / n in uv, so by at most dh in h, and d_i = h_i G( b_i ), G = sum b_k g_k.
			double spread = dhi - dlo;
			if (Knob( KNOB_TIGHT_EPS ))
			{
				double sx, sy, amax;
				TexelSteps( tinybvh_min( uv0.x, tinybvh_min( uv1.x, uv2.x ) ), tinybvh_max( uv0.x, tinybvh_max( uv1.x, uv2.x ) ),
					tinybvh_min( uv0.y, tinybvh_min( uv1.y, uv2.y ) ), tinybvh_max( uv0.y, tinybvh_max( uv1.y, uv2.y ) ), sx, sy, amax );
				const bvhvec2 ed[3] = { uv1 - uv0, uv2 - uv0, uv2 - uv1 };
				double ex = 0, ey = 0, uvAbs = 0;
				for (int k = 0; k < 3; k++)
				{
					ex = tinybvh_max( ex, fabs( (double)ed[k].x ) ), ey = tinybvh_max( ey, fabs( (double)ed[k].y ) );
					const bvhvec2 uk = k == 0 ? uv0 : (k == 1 ? uv1 : uv2);
					uvAbs = tinybvh_max( uvAbs, tinybvh_max( fabs( (double)uk.x ), fabs( (double)uk.y ) ) );
				}
				// float rounding: of a micro-vertex's uv, and of the bilinear sample
				const double uvErr = 8 * 1.1920929e-7 * (uvAbs + 1);
				const double scaleAbs = fabs( (double)displacementSettings.heightScale ), offAbs = fabs( (double)displacementSettings.heightOffset );
				const double dh = scaleAbs * (sx * (ex * s + uvErr) * mapW + sy * (ey * s + uvErr) * mapH) + 16 * 1.1920929e-7 * (offAbs + scaleAbs * amax);
				const double gAbs = tinybvh_max( fabs( gmin ), fabs( gmax ) );
				spread = tinybvh_min( spread, dh * gAbs + H * (gmax - gmin) * s + 16 * ulp );
			}
			const double epsBil = 1.4142135623730951 * spread * (s + 2 * eta) * sumF / sigma;
			const double epsF = 64 * ulp * 1.4142135623730951 / sigma;
			eps = eta + epsBil + epsF;
			degen = !(eps < 0.5); // the march would test half the face anyway
			if (NoDegen() && (wouldDegen || degen)) eps = NoDegen() == 2 ? 0.0 : (eps < 0.4999 ? eps : 0.4999), degen = false; // research
		}
		if (!degen)
		{
			const bvhvec3 ngf = tinybvh_normalize( tinybvh_cross( Pf[1] - Pf[0], Pf[2] - Pf[0] ) );
			bvhvec3 Sf[3];
			for (int k = 0; k < 3; k++)
			{
				const float ck = tinybvh_dot( cornerN[c + k], ngf ), kk = ck < (float)minDot ? (float)minDot : ck;
				Sf[k] = ngf + (cornerN[c + k] - ck * ngf) * (1.0f / kk);
			}
			fd.dlo = (float)dlo, fd.dhi = (float)dhi, fd.eps = (float)eps, fd.degenerate = 0;
			const float e = fd.eps * 1.5f + 1e-6f;
			const bvhvec3 vs = Pf[0] + Pf[1] + Pf[2], ss = Sf[0] + Sf[1] + Sf[2];
			for (int k = 0; k < 3; k++)
			{
				const bvhvec3 v = Pf[k] + (Pf[k] * 3.0f - vs) * e, sk = Sf[k] + (Sf[k] * 3.0f - ss) * e;
				fd.lo[k] = v + sk * fd.dlo, fd.hi[k] = v + sk * fd.dhi;
			}
			// half-spaces that hold the convex hull of the six corners (so the prism): a slab along the face normal
			// and one plane per side, parallel to the normal, each through its farthest corner
			Hull& hl = faceHull[f];
			const bvhvec3* q[6] = { &fd.lo[0], &fd.lo[1], &fd.lo[2], &fd.hi[0], &fd.hi[1], &fd.hi[2] };
			float cornerMax = 0;
			for (int i = 0; i < 6; i++) cornerMax = tinybvh_max( cornerMax, tinybvh_max( fabsf( q[i]->x ), tinybvh_max( fabsf( q[i]->y ), fabsf( q[i]->z ) ) ) );
			const float hp = 1e-5f * cornerMax + 1e-30f;
			hl.n = ngf, hl.dlo = 1e30f, hl.dhi = -1e30f;
			for (int i = 0; i < 6; i++) { const float hd = tinybvh_dot( ngf, *q[i] ); hl.dlo = tinybvh_min( hl.dlo, hd ), hl.dhi = tinybvh_max( hl.dhi, hd ); }
			hl.dlo -= hp, hl.dhi += hp;
			for (int k = 0; k < 3; k++)
			{
				const bvhvec3 m = tinybvh_normalize( tinybvh_cross( Pf[(k + 1) % 3] - Pf[k], ngf ) );
				float off = -1e30f;
				for (int i = 0; i < 6; i++) off = tinybvh_max( off, tinybvh_dot( m, *q[i] ) );
				hl.m[k] = bvhvec4( m, off + hp );
			}
			hl.pad[0] = hm;
			return;
		}
	}
	// degenerate: every surface point P(b) + h D(b), h in [hlo, hhi], lies in the hull of the six corner points
	fd.dlo = hlo, fd.dhi = hhi, fd.eps = 0, fd.degenerate = 1;
	bvhvec3 lo( 1e30f ), hi( -1e30f );
	for (int k = 0; k < 3; k++) for (int e = 0; e < 2; e++)
	{
		const bvhvec3 p = cornerP[c + k] + (e ? hhi : hlo) * Dir( c + k );
		lo = tinybvh_min( lo, p ), hi = tinybvh_max( hi, p );
	}
	fd.lo[0] = lo, fd.lo[1] = hi, fd.lo[2] = fd.hi[0] = fd.hi[1] = fd.hi[2] = bvhvec3( 0 );
}

// The box of a face's prism (or of its degenerate hull), padded for float rounding.
void BVH_Displaced::FaceBox( const uint32_t f, bvhvec3& bmin, bvhvec3& bmax ) const
{
	const Face& fd = faceData[f];
	if (fd.degenerate) bmin = fd.lo[0], bmax = fd.lo[1];
	else
	{
		bmin = bmax = fd.lo[0];
		for (int k = 0; k < 3; k++) bmin = tinybvh_min( tinybvh_min( bmin, fd.lo[k] ), fd.hi[k] ), bmax = tinybvh_max( tinybvh_max( bmax, fd.lo[k] ), fd.hi[k] );
	}
	const bvhvec3 ext = bmax - bmin, mag = tinybvh_max( bmin * -1.0f, bmax );
	const float pad = 1e-5f * tinybvh_max( ext.x, tinybvh_max( ext.y, ext.z ) ) + 1e-6f * tinybvh_max( mag.x, tinybvh_max( mag.y, mag.z ) ) + 1e-30f;
	bmin = bmin - bvhvec3( pad ), bmax = bmax + bvhvec3( pad );
}

// Clip interval [ta, tb] of the ray with the face's prism and its height range, and the path from ta.
bool BVH_Displaced::Clip( const uint32_t f, const Ray& ray, Path& path, double& ta, double& tb ) const
{
	const Face& fd = faceData[f];
	const uint32_t c = f * 3;
	const float minDot = displacementSettings.creaseCos;
	if (fd.degenerate)
	{
		// slab test against the padded box, in double precision
		bvhvec3 bmin, bmax;
		FaceBox( f, bmin, bmax );
		double t0 = 0, t1 = ray.hit.t;
		for (int a = 0; a < 3; a++)
		{
			const double o = ray.O[a], d = ray.D[a], lo = bmin[a], hi = bmax[a];
			if (d == 0) { if (o < lo || o > hi) return false; continue; }
			double u = (lo - o) / d, v = (hi - o) / d;
			if (u > v) { const double t = u; u = v, v = t; }
			t0 = tinybvh_max( t0, u - 1e-9 * fabs( u ) ), t1 = tinybvh_min( t1, v + 1e-9 * fabs( v ) );
		}
		if (t0 > t1) return false;
		ta = t0, tb = t1;
		return true;
	}
	float tmin, tmax;
	const Hull& hl = faceHull[f];
#ifdef BVH_USESSE
	if (Knob( KNOB_SIMD_CLIP )) { if (!DispHullSSE( ray.O, ray.D, hl, ray.hit.t, tmin, tmax )) return false; }
	else
#endif
	if (!DispHull( ray.O, ray.D, hl.n, hl.dlo, hl.dhi, hl.m, ray.hit.t, tmin, tmax )) return false;
	ta = tmin, tb = tinybvh_min( (double)tmax, (double)ray.hit.t );
	if (ta > tb) return false;
	bvhvec3 Pf[3];
	path.Setup( FrameCorners( f, Pf ) ? Pf : cornerP + c, cornerN + c, minDot, ray, ta );
	// keep d within the face's height range (double precision slab)
	double s0 = 0, s1 = tb - ta;
	if (fabs( path.dd ) < 1e-300) { if (path.d0 < fd.dlo || path.d0 > fd.dhi) return false; }
	else
	{
		double a = (fd.dlo - path.d0) / path.dd, b = (fd.dhi - path.d0) / path.dd;
		if (a > b) { const double t = a; a = b, b = t; }
		const double pad = 1e-9 * (1 + s1);
		s0 = tinybvh_max( s0, a - pad ), s1 = tinybvh_min( s1, b + pad );
	}
	if (s0 > s1) return false;
	path.Bounds( s0, s1 );
	ta = path.t0 + s0, tb = path.t0 + s1;
	return true;
}

// The exact march over [ta, tb]: the interval is cut where the chord of the path crosses a grid line of the
// micro-cells, and every micro-triangle whose cell lies within epsilon of a piece of the path (the chord widened by
// the curvature bound) is tested. anyHit: stop at the first.
bool BVH_Displaced::March( const uint32_t f, Ray& ray, const Path& path, const double ta, const double tb, const bool anyHit, uint32_t& hitLocal, VertexCache& vc ) const
{
	const uint32_t n = gridN;
	bool hit = false;
	if (faceData[f].degenerate)
	{
		for (uint32_t i = 0; i < n; i++) for (uint32_t j = 0; i + j < n; j++)
		{
			if (TestMicro( f, 2 * (i * n + j), ray, hitLocal, vc )) { hit = true; if (anyHit) return true; }
			if (i + j + 1 < n && TestMicro( f, 2 * (i * n + j) + 1, ray, hitLocal, vc )) { hit = true; if (anyHit) return true; }
		}
		return hit;
	}
	const double eps = faceData[f].eps, dn = (double)n;
	const double tau0 = ta - path.t0, tau1 = tb - path.t0, h = tau1 - tau0;
	double tauEnd = tau1;
	// per family k: the chord of b_k over [tau0, tau1], how far b_k strays from it (plus epsilon), the strip of the
	// chord (b_k in [mk / n, (mk + 1) / n)) and where the chord leaves it
	double ba[3], sl[3], mar[3], next[3];
	int32_t mk[3], dir[3];
	double isl[3]; // tau per unit of b_k along the chord
	const double in = 1 / dn;
	{
		const double ia0 = 1 / path.A( tau0 ), ia1 = 1 / path.A( tau1 ), ih = h > 0 ? 1 / h : 0;
		for (int k = 0; k < 3; k++)
		{
			ba[k] = path.B[k]( tau0 ) * ia0;
			const double db = path.B[k]( tau1 ) * ia1 - ba[k];
			sl[k] = db * ih, isl[k] = db != 0 ? h / db : 0;
			mar[k] = path.curveB[k] * h * h * 0.125 + (Knob( KNOB_EPS_MARGIN ) ? eps : 0.0) + 1e-12;
			mk[k] = (int32_t)floor( tinybvh_min( tinybvh_max( ba[k], -2.0 ), 3.0 ) * dn );
			dir[k] = sl[k] > 0 ? 1 : (sl[k] < 0 ? -1 : 0);
			next[k] = dir[k] ? tau0 + ((mk[k] + (dir[k] > 0 ? 1 : 0)) * in - ba[k]) * isl[k] : 1e300;
		}
	}
	double tau = tau0;
	uint32_t recent[8], recentCount = 0, recentHead = 0;
	const int32_t maxSteps = 6 * (int32_t)n + 64; // a safety net; past it, one last segment covers the rest
	for (int32_t step = 0; ; step++)
	{
		int32_t kx = next[0] <= next[1] ? 0 : 1;
		if (next[2] < next[kx]) kx = 2;
		const bool last = step >= maxSteps || next[kx] >= tauEnd;
		const double tNext = last ? tauEnd : tinybvh_max( tau, next[kx] );
		// every cell within epsilon of the path over [tau, tNext]
		double lo[3], hi[3];
		for (int k = 0; k < 3; k++)
		{
			const double ca = ba[k] + sl[k] * (tau - tau0), cb = ba[k] + sl[k] * (tNext - tau0);
			lo[k] = tinybvh_max( tinybvh_min( ca, cb ) - mar[k], -2.0 ), hi[k] = tinybvh_min( tinybvh_max( ca, cb ) + mar[k], 3.0 );
		}
		const int32_t i0 = tinybvh_max( 0, (int32_t)floor( lo[1] * dn ) ), i1 = tinybvh_min( (int32_t)n - 1, (int32_t)floor( hi[1] * dn ) );
		const int32_t j0 = tinybvh_max( 0, (int32_t)floor( lo[2] * dn ) ), j1 = tinybvh_min( (int32_t)n - 1, (int32_t)floor( hi[2] * dn ) );
		const double l0 = lo[0] * dn, h0 = hi[0] * dn;
		const bool inPatch = Knob( KNOB_PATCH_CELLS ) && vc.pS != 0; // pS: set by VisitPatch only
		const int32_t pa0 = inPatch ? tinybvh_max( i0, (int32_t)vc.pi0 ) : i0, pa1 = inPatch ? tinybvh_min( i1, (int32_t)(vc.pi0 + vc.pS) - 1 ) : i1;
		const int32_t pb0 = inPatch ? tinybvh_max( j0, (int32_t)vc.pj0 ) : j0, pb1 = inPatch ? tinybvh_min( j1, (int32_t)(vc.pj0 + vc.pS) - 1 ) : j1;
		for (int32_t i = pa0; i <= pa1; i++) for (int32_t j = pb0; j <= pb1; j++)
		{
			const int32_t s = (int32_t)n - i - j; // up cell: b0 in [s - 1, s] / n; down cell: [s - 2, s - 1] / n
			for (int32_t down = 0; down < 2; down++)
			{
				if (s - 1 - down < 0) continue;
				const double cl = s - 1 - down, ch = s - down;
				if (ch < l0 || cl > h0) continue;
				const uint32_t local = 2 * ((uint32_t)i * n + (uint32_t)j) + (uint32_t)down;
				if (inPatch && !Knob( KNOB_PATCH_NOMASK ))
				{
					const uint32_t bit = (((uint32_t)i - vc.pi0) * vc.pS + ((uint32_t)j - vc.pj0)) * 2 + (uint32_t)down;
					if (vc.seen[bit >> 6] >> (bit & 63) & 1) continue;
					vc.seen[bit >> 6] |= 1ull << (bit & 63);
				}
				else
				{
				bool seen = false;
				for (uint32_t q = 0; q < recentCount; q++) if (recent[q] == local) { seen = true; break; }
				if (seen) continue;
				recent[recentHead++ & 7] = local, recentCount = tinybvh_min( recentCount + 1, 8u );
				}
				if (TestMicro( f, local, ray, hitLocal, vc ))
				{
					hit = true;
					if (anyHit) return true;
				}
			}
		}
		// done once the segment passes the nearest hit: every triangle that could be hit earlier is tested
		if (hit) tauEnd = tinybvh_min( tauEnd, (double)ray.hit.t - path.t0 );
		if (last || tNext >= tauEnd) break;
		mk[kx] += dir[kx], tau = tNext;
		next[kx] = tau0 + ((mk[kx] + (dir[kx] > 0 ? 1 : 0)) * in - ba[kx]) * isl[kx];
	}
	return hit;
}

// The min-max walk (after Tevs et al. 2008, as a depth-first halving of the path): a stretch is skipped when the
// path's height range over it misses the height range of every micro-triangle that can lie near it, from the
// min-max mipmap level that covers it; a stretch of at most two texels goes to the exact march. The bound uses the
// path's uv range over the stretch (its chord, widened by the curvature bound), widened by one micro-cell plus epsilon and
// by one texel for the bilinear samples, so the walk only affects speed, never the result. Short paths (in texels
// or in micro-cells) are marched at once, and so is the first texel of a longer path.
bool BVH_Displaced::Walk( const uint32_t f, Ray& ray, const Path& path, const double ta, const double tb, const bool anyHit, uint32_t& hitLocal, VertexCache& vc, const int mode ) const
{
	if (!displacementSettings.skipping || faceData[f].degenerate) return March( f, ray, path, ta, tb, anyHit, hitLocal, vc );
	// paths this short (in texels, or in micro-cells) are marched at once; walk stretches this short are marched
	static constexpr double directTexels = 4, directCells = 8, leafTexels = 4;
	const uint32_t c = f * 3;
	const bvhvec2 uv0 = cornerUV[c], uv1 = cornerUV[c + 1], uv2 = cornerUV[c + 2];
	const double W = mapW, H = mapH;
	double start = ta;
	bool firstHit = false;
	// mode 0: short paths are marched at once; 1 (KNOB_ALWAYS_WALK): they are walked after the first texel; 2 (a
	// patch): walked from the start, its path is short but its box is a weaker cull than the walk's
	if (mode < 2)
	{
		// the uv distance between the interval's ends (a heuristic: marching is exact either way)
		const double s0 = ta - path.t0, s1 = tb - path.t0;
		double u0 = 0, v0 = 0, u1 = 0, v1 = 0, cells = 0;
		const bvhvec2 uv[3] = { uv0, uv1, uv2 };
		for (int k = 0; k < 3; k++)
		{
			const double a = path.Bary( k, s0 ), e = path.Bary( k, s1 );
			u0 += a * uv[k].x, v0 += a * uv[k].y, u1 += e * uv[k].x, v1 += e * uv[k].y;
			cells = tinybvh_max( cells, fabs( e - a ) );
		}
		const double ends = tinybvh_max( fabs( u1 - u0 ) * W, fabs( v1 - v0 ) * H );
		if (mode == 0 && (ends <= directTexels || cells * gridN <= directCells)) return March( f, ray, path, ta, tb, anyHit, hitLocal, vc );
		// march about the first texel's worth of the path at once: a ray that starts at the surface (a shadow ray)
		// or meets it right away ends here, before the walk's setup. Any hit ends an occlusion test; for the
		// nearest hit, one within the stretch is final (every micro-triangle that the ray can meet earlier lies
		// near the stretch and was tested), one beyond it only shortens the ray for the walk.
		const double tm = ends > 1 ? ta + (tb - ta) / ends : tb;
		if (March( f, ray, path, ta, tm, anyHit, hitLocal, vc ))
		{
			if (anyHit || ray.hit.t <= tm) return true;
			firstHit = true;
		}
		start = tm;
	}
	// uv(tau) = (sum_k UV_k B_k) / A
	const Path::Quad U{ uv0.x * path.B[0].c0 + uv1.x * path.B[1].c0 + uv2.x * path.B[2].c0, uv0.x * path.B[0].c1 + uv1.x * path.B[1].c1 + uv2.x * path.B[2].c1, uv0.x * path.B[0].c2 + uv1.x * path.B[1].c2 + uv2.x * path.B[2].c2 };
	const Path::Quad V{ uv0.y * path.B[0].c0 + uv1.y * path.B[1].c0 + uv2.y * path.B[2].c0, uv0.y * path.B[0].c1 + uv1.y * path.B[1].c1 + uv2.y * path.B[2].c1, uv0.y * path.B[0].c2 + uv1.y * path.B[1].c2 + uv2.y * path.B[2].c2 };
	// g = D . N_g at the corners: the surface's d is h g
	bvhvec3 Pf[3];
	const bvhvec3* P = FrameCorners( f, Pf ) ? Pf : cornerP + c;
	const DispD3 V0( P[0] ), ng = tinybvh_normalize( tinybvh_cross( DispD3( P[1] ) - V0, DispD3( P[2] ) - V0 ) );
	const double hmid = P == Pf ? (double)faceHull[f].pad[0] : 0.0; // heights relative to the frame
	double gmin = 1e300, gmax = -1e300;
	for (int k = 0; k < 3; k++) { const double g = tinybvh_dot( DispD3( Dir( c + k ) ), ng ); gmin = tinybvh_min( gmin, g ), gmax = tinybvh_max( gmax, g ); }
	const Face& fd = faceData[f];
	const double eps = fd.eps, s = 1.0 / gridN;
	const double mu = (s + eps) * (fabs( uv1.x - uv0.x ) + fabs( uv2.x - uv0.x )) + 1e-6;
	const double mv = (s + eps) * (fabs( uv1.y - uv0.y ) + fabs( uv2.y - uv0.y )) + 1e-6;
	double tauEnd = tinybvh_min( tb, (double)ray.hit.t ) - path.t0;
	const double tauStart = start - path.t0;
	if (!(tauStart < tauEnd)) return firstHit;
	// a stretch's uv lies within cu h^2, cv h^2 of its chord
	const double cu = Path::Curve( U, path.A, tauStart, tauEnd ) * 0.125, cv = Path::Curve( V, path.A, tauStart, tauEnd ) * 0.125;
	if (cu >= 1e290 || cv >= 1e290) return March( f, ray, path, start, path.t0 + tauEnd, anyHit, hitLocal, vc ) || firstHit;
	const double pad = 1e-6 * (fabs( fd.dlo ) + fabs( fd.dhi )) + 1e-12;
	// depth-first halving of [tauStart, tauEnd], nearest half first: a stretch whose height range misses the range
	// of the surface near it is skipped, one whose chord spans at most two texels is marched
	struct Stretch { double a, b, ua, va, ub, vb; };
	Stretch stack[48], cur;
	int32_t sp = 0;
	auto uvAt = [&]( const double t, double& u, double& v ) { const double ia = 1 / path.A( t ); u = U( t ) * ia, v = V( t ) * ia; };
	cur.a = tauStart, cur.b = tauEnd, uvAt( cur.a, cur.ua, cur.va ), uvAt( cur.b, cur.ub, cur.vb );
	bool hit = false;
	while (true)
	{
		if (cur.a < tauEnd)
		{
			if (cur.b > tauEnd) cur.b = tauEnd, uvAt( cur.b, cur.ub, cur.vb ); // a hit shortened the ray
			const double hl = cur.b - cur.a, eu = cu * hl * hl + mu, ev = cv * hl * hl + mv;
			double ulo = tinybvh_min( cur.ua, cur.ub ) - eu, uhi = tinybvh_max( cur.ua, cur.ub ) + eu;
			double vlo = tinybvh_min( cur.va, cur.vb ) - ev, vhi = tinybvh_max( cur.va, cur.vb ) + ev;
			if (uhi - ulo >= 1) ulo = 0, uhi = 1; // the whole map: HeightRange wraps
			if (vhi - vlo >= 1) vlo = 0, vhi = 1;
		float hlo, hhi;
			HeightRange( (float)ulo, (float)uhi, (float)vlo, (float)vhi, hlo, hhi );
			const double flo = hlo - hmid, fhi = hhi - hmid;
			const double dlo = tinybvh_min( flo * gmin, flo * gmax ) - pad, dhi = tinybvh_max( fhi * gmin, fhi * gmax ) + pad;
			const double ra = path.d0 + path.dd * cur.a, rb = path.d0 + path.dd * cur.b;
			if (!(tinybvh_max( ra, rb ) < dlo || tinybvh_min( ra, rb ) > dhi))
			{
				const double m = 0.5 * (cur.a + cur.b);
				const double extent = tinybvh_max( fabs( cur.ub - cur.ua ) * W, fabs( cur.vb - cur.va ) * H );
				if (extent > leafTexels && sp < 48 && m > cur.a && m < cur.b)
				{
					double um, vm;
					uvAt( m, um, vm );
					stack[sp++] = Stretch{ m, cur.b, um, vm, cur.ub, cur.vb };
					cur.b = m, cur.ub = um, cur.vb = vm;
					continue;
				}
				if (March( f, ray, path, path.t0 + cur.a, path.t0 + cur.b, anyHit, hitLocal, vc ))
		{
			hit = true;
			if (anyHit) return true;
			tauEnd = tinybvh_min( tauEnd, (double)ray.hit.t - path.t0 );
		}
			}
		}
		if (sp == 0) break;
		cur = stack[--sp];
	}
	return hit || firstHit;
}

void BVH_Displaced::PrismBox( const uint32_t f, bvhvec3& bmin, bvhvec3& bmax, void* self ) { ((const BVH_Displaced*)self)->FaceBox( f, bmin, bmax ); }

// One face: clip, walk. A nearest hit sets hit.t, hit.u and hit.v (base barycentrics) and hit.prim = f.
bool BVH_Displaced::VisitFace( const uint32_t f, Ray& ray, const bool anyHit ) const
{
	Path path;
	double ta, tb;
	if (!Clip( f, ray, path, ta, tb )) return false;
	if (faceData[f].degenerate) path.t0 = 0;
	uint32_t local = 0;
	VertexCache vc;
	if (!Walk( f, ray, path, ta, tb, anyHit, local, vc, Knob( KNOB_ALWAYS_WALK ) ? 1 : 0 )) return false;
	if (!anyHit) SetHitBary( f, local, ray );
	return true;
}

// The nearest hit's micro-barycentrics to base barycentrics; hit.prim = f.
void BVH_Displaced::SetHitBary( const uint32_t f, const uint32_t local, Ray& ray ) const
{
	uint32_t g[6];
	MicroGrid( local, g );
	const float w = 1 - ray.hit.u - ray.hit.v, invn = 1.0f / (float)gridN;
	const float b1 = ((float)g[0] * w + (float)g[2] * ray.hit.u + (float)g[4] * ray.hit.v) * invn;
	const float b2 = ((float)g[1] * w + (float)g[3] * ray.hit.u + (float)g[5] * ray.hit.v) * invn;
	ray.hit.u = b1, ray.hit.v = b2, ray.hit.prim = f;
}

// One patch (ruben-035): a degenerate face tests the patch's micro-triangles; otherwise the face's clip
// (kept in cc for the next patch of the same face) narrowed to [tIn, tOut], the ray's interval in the patch's box
// (its leaf's box), then the walk. Every micro-triangle of the patch lies in that box, so a hit in the patch lies in
// that interval; the walk tests every cell near the path there, whichever patch it belongs to.
bool BVH_Displaced::VisitPatch( const Patch& pr, Ray& ray, const bool anyHit, const float tIn, const float tOut, ClipCache& cc ) const
{
	const uint32_t f = pr.face;
	uint32_t local = 0;
	VertexCache vc;
	if (faceData[f].degenerate)
	{
		const uint32_t n = gridN, S = 1u << (pr.ij >> 24), i0 = pr.ij & 4095, j0 = (pr.ij >> 12) & 4095;
		bool hit = false;
		for (uint32_t i = i0; i < i0 + S && i < n; i++) for (uint32_t j = j0; j < j0 + S && i + j < n; j++)
		{
			if (TestMicro( f, 2 * (i * n + j), ray, local, vc )) { hit = true; if (anyHit) return true; }
			if (i + j + 1 < n && TestMicro( f, 2 * (i * n + j) + 1, ray, local, vc )) { hit = true; if (anyHit) return true; }
		}
		if (hit) SetHitBary( f, local, ray );
		return hit;
	}
	if (cc.face != f) cc.face = f, cc.ok = Clip( f, ray, cc.path, cc.ta, cc.tb );
	if (!cc.ok) return false;
	const double ta = tinybvh_max( cc.ta, (double)tIn * (1 - 1e-6) ), tb = tinybvh_min( cc.tb, (double)tOut * (1 + 1e-6) + 1e-30 );
	if (!(ta <= tb)) return false;
	if (Knob( KNOB_PATCH_CELLS ) && (pr.ij >> 24) <= 4) vc.SetPatch( pr.ij & 4095, (pr.ij >> 12) & 4095, 1u << (pr.ij >> 24) );
	if (!Walk( f, ray, cc.path, ta, tb, anyHit, local, vc, 2 )) return false;
	if (!anyHit) SetHitBary( f, local, ray );
	return true;
}

// A patch's box: its micro-vertices are P( b ) + h D( b ), affine in b for fixed h and linear in h, with b in the
// patch's cells (a square of the grid, or half of one on the diagonal) and h in the height range of its uv box. So
// the box of its corners at the lowest and highest h holds every micro-triangle of the patch. Padded as FaceBox.
void BVH_Displaced::PatchBox( const uint32_t f, const uint32_t ij, bvhvec3& bmin, bvhvec3& bmax ) const
{
	const uint32_t c = f * 3, n = gridN, S = 1u << (ij >> 24), i0 = ij & 4095, j0 = (ij >> 12) & 4095;
	const uint32_t ci[4] = { i0, i0 + S, i0, i0 + S }, cj[4] = { j0, j0, j0 + S, j0 + S };
	const uint32_t corners = i0 + j0 + 2 * S <= n ? 4 : 3;
	const float invn = 1.0f / (float)n;
	bvhvec2 uvc[4];
	float ulo = 1e30f, uhi = -1e30f, vlo = 1e30f, vhi = -1e30f;
	for (uint32_t k = 0; k < corners; k++)
	{
		const float b1 = (float)ci[k] * invn, b2 = (float)cj[k] * invn, b0 = 1 - b1 - b2;
		uvc[k] = cornerUV[c] * b0 + cornerUV[c + 1] * b1 + cornerUV[c + 2] * b2;
		ulo = tinybvh_min( ulo, uvc[k].x ), uhi = tinybvh_max( uhi, uvc[k].x ), vlo = tinybvh_min( vlo, uvc[k].y ), vhi = tinybvh_max( vhi, uvc[k].y );
	}
	if (uhi - ulo >= 1) ulo = 0, uhi = 1; // the whole map: HeightRange wraps
	if (vhi - vlo >= 1) vlo = 0, vhi = 1;
	float hlo, hhi;
	HeightRange( ulo, uhi, vlo, vhi, hlo, hhi );
	bmin = bvhvec3( 1e30f ), bmax = bvhvec3( -1e30f );
	for (uint32_t k = 0; k < corners; k++)
	{
		const float b1 = (float)ci[k] * invn, b2 = (float)cj[k] * invn, b0 = 1 - b1 - b2;
		const bvhvec3 P = cornerP[c] * b0 + cornerP[c + 1] * b1 + cornerP[c + 2] * b2;
		const bvhvec3 D = Dir( c ) * b0 + Dir( c + 1 ) * b1 + Dir( c + 2 ) * b2;
		const bvhvec3 a = P + D * hlo, e = P + D * hhi;
		bmin = tinybvh_min( bmin, tinybvh_min( a, e ) ), bmax = tinybvh_max( bmax, tinybvh_max( a, e ) );
	}
	const bvhvec3 ext = bmax - bmin, mag = tinybvh_max( bmin * -1.0f, bmax );
	const float pad = 1e-5f * tinybvh_max( ext.x, tinybvh_max( ext.y, ext.z ) ) + 1e-6f * tinybvh_max( mag.x, tinybvh_max( mag.y, mag.z ) ) + 1e-30f;
	bmin = bmin - bvhvec3( pad ), bmax = bmax + bvhvec3( pad );
}

bool BVH_Displaced::PrismIntersect( Ray& ray, const uint32_t f, void* self )
{
	return ((const BVH_Displaced*)self)->VisitFace( f, ray, false ); // the BVH calls SetHitPrim with hit.prim
}

bool BVH_Displaced::PrismOccluded( const Ray& ray, const uint32_t f, void* self )
{
	Ray r = ray;
	return ((const BVH_Displaced*)self)->VisitFace( f, r, true );
}

// The 4-wide tree: nodes a leaf of more than 16 patches needs (one per 4 parts, recursively).
static uint32_t DispLeafNodes( const uint32_t count )
{
	if (count <= 16) return 0;
	uint32_t n = 1;
	for (uint32_t k = 0; k < 4; k++) n += DispLeafNodes( count * (k + 1) / 4 - count * k / 4 );
	return n;
}

// The reference to a leaf of count patches from first: a leaf reference, or a node of up to 4 leaves with the same box.
static uint32_t DispWideLeaf( BVH_Displaced::Node* nodes, uint32_t& next, const uint32_t first, const uint32_t count, const bvhvec3& bmin, const bvhvec3& bmax )
{
	if (count <= 16) return (1u << 31) | ((count - 1) << 27) | first;
	const uint32_t self = next++;
	for (uint32_t k = 0; k < 4; k++)
	{
		BVH_Displaced::Node& n = nodes[self];
		n.xmin[k] = bmin.x, n.ymin[k] = bmin.y, n.zmin[k] = bmin.z, n.xmax[k] = bmax.x, n.ymax[k] = bmax.y, n.zmax[k] = bmax.z;
		const uint32_t a = first + count * k / 4, b = first + count * (k + 1) / 4;
		const uint32_t ref = DispWideLeaf( nodes, next, a, b - a, bmin, bmax );
		nodes[self].child[k] = ref;
	}
	return self;
}

// The tree traversal walks: from the BVH over the prism boxes, one patch per base triangle; or, when faces are split
// (PatchLog2, PatchMinEps), from a BVH over the patch boxes, one patch per leaf.
static void DispPatchAABB( const uint32_t i, bvhvec3& bmin, bvhvec3& bmax, void* boxes )
{
	bmin = ((const bvhvec3*)boxes)[2 * i], bmax = ((const bvhvec3*)boxes)[2 * i + 1];
}

void BVH_Displaced::BuildWide()
{
	AlignedFree( wideNode ), AlignedFree( patch );
	wideNode = 0, patch = 0, wideNodes = patchCount = 0;
	if (triCount == 0) return;
	const uint32_t sl = PatchLog2(), n = gridN;
	if (sl == 0 || sl >= gridLevel) { EmitWide( prisms, 0 ); return; }
	const uint32_t S = 1u << sl;
	auto split = [&]( const uint32_t f ) { return faceData[f].degenerate || faceData[f].eps * (float)n >= PatchMinEps(); };
	uint64_t count = 0;
	const uint32_t perFace = (n / S) * (n / S + 1) / 2; // squares with i0 + j0 < n
	for (uint32_t f = 0; f < triCount; f++) count += split( f ) ? perFace : 1;
	if (count == triCount) { EmitWide( prisms, 0 ); return; } // no face to split: the tree over the prism boxes
	BVH_FATAL_ERROR_IF( count > MAX_PATCHES, "BVH_Displaced::Build( .. ), too many patches." );
	Patch* recs = (Patch*)AlignedAlloc( (size_t)count * sizeof( Patch ) );
	bvhvec3* boxes = (bvhvec3*)AlignedAlloc( (size_t)count * 2 * sizeof( bvhvec3 ) );
	uint32_t k = 0;
	for (uint32_t f = 0; f < triCount; f++)
	{
		if (!split( f )) { recs[k] = Patch{ f, gridLevel << 24 }, FaceBox( f, boxes[2 * k], boxes[2 * k + 1] ), k++; continue; }
		for (uint32_t i0 = 0; i0 < n; i0 += S) for (uint32_t j0 = 0; i0 + j0 < n; j0 += S)
		{
			recs[k] = Patch{ f, i0 | j0 << 12 | sl << 24 };
			PatchBox( f, recs[k].ij, boxes[2 * k], boxes[2 * k + 1] ), k++;
		}
	}
	BVH tree( context );
	tree.settings = settings, tree.settings.keepSplitting = true, tree.hqLeafPrims = 1; // one patch per leaf
	tree.customUserdata = boxes;
	tree.Build( DispPatchAABB, k );
	EmitWide( tree, recs );
	AlignedFree( recs ), AlignedFree( boxes );
}

// The 4-wide nodes from a binary tree over patches (as BVH_Hair builds its nodes): the patches in leaf order
// (recs[ primIdx ], or one whole face per primIdx without recs); nodes depth-first, parents before children.
void BVH_Displaced::EmitWide( BVH& tree, const Patch* recs )
{
	BVH_FATAL_ERROR_IF( tree.idxCount > MAX_PATCHES, "BVH_Displaced::Build( .. ), too many base triangles." );
	patchCount = tree.idxCount;
	patch = (Patch*)AlignedAlloc( (size_t)patchCount * sizeof( Patch ) );
	for (uint32_t i = 0; i < patchCount; i++) patch[i] = recs ? recs[tree.primIdx[i]] : Patch{ tree.primIdx[i], gridLevel << 24 };
	EmitNodes( tree, wideNode, wideNodes );
}

// Node, 4-wide, from a binary tree: leaves reference the tree's primIdx order (first, count).
void BVH_Displaced::EmitNodes( BVH& tree, Node*& outNode, uint32_t& outCount )
{
	MBVH<4> m( context );
	m.ConvertFrom( tree );
	uint32_t capacity = 1;
	for (uint32_t i = 0; i < m.usedNodes; i++)
	{
		const MBVH<4>::MBVHNode& s = m.mbvhNode[i];
		capacity += s.isLeaf() ? DispLeafNodes( s.triCount ) : 1;
	}
	outNode = (Node*)AlignedAlloc( (size_t)capacity * sizeof( Node ) );
	auto setBox = [&]( Node& n, const uint32_t k, const bvhvec3& bmin, const bvhvec3& bmax )
	{
		n.xmin[k] = bmin.x, n.ymin[k] = bmin.y, n.zmin[k] = bmin.z, n.xmax[k] = bmax.x, n.ymax[k] = bmax.y, n.zmax[k] = bmax.z;
	};
	struct Task { uint32_t src, parent, lane; };
	constexpr uint32_t stackSize = 3 * TINYBVH_STACK_SIZE + 4;
	Task stack[stackSize];
	uint32_t sp = 0, next = 0;
	stack[sp++] = { 0, 0, 0 };
	while (sp)
	{
		const Task t = stack[--sp];
		const MBVH<4>::MBVHNode& src = m.mbvhNode[t.src];
		const uint32_t self = next++;
		if (self > 0) outNode[t.parent].child[t.lane] = self;
		for (uint32_t k = 0; k < 4; k++) setBox( outNode[self], k, bvhvec3( 1e30f ), bvhvec3( 1e30f ) ), outNode[self].child[k] = 0;
		if (src.isLeaf()) // a leaf root
		{
			setBox( outNode[self], 0, src.aabbMin, src.aabbMax );
			const uint32_t ref = DispWideLeaf( outNode, next, src.firstTri, src.triCount, src.aabbMin, src.aabbMax );
			outNode[self].child[0] = ref;
			continue;
		}
		BVH_FATAL_ERROR_IF( sp + src.childCount > stackSize, "BVH_Displaced::Build( .. ), tree too deep." );
		for (uint32_t k = src.childCount; k-- > 0; )
		{
			const MBVH<4>::MBVHNode& c = m.mbvhNode[src.child[k]];
			setBox( outNode[self], k, c.aabbMin, c.aabbMax );
			if (!c.isLeaf()) { stack[sp++] = { src.child[k], self, k }; continue; }
			const uint32_t ref = DispWideLeaf( outNode, next, c.firstTri, c.triCount, c.aabbMin, c.aabbMax );
			outNode[self].child[k] = ref;
		}
	}
	BVH_FATAL_ERROR_IF( next > capacity, "BVH_Displaced::Build( .. ), node count mismatch." );
	outCount = next;
}

// Traversal over the 4-wide tree, strictly nearest first: the children a node's boxes hit, leaves included, go on
// the stack farthest deepest, so a leaf (whose faces are costly to visit) waits behind a nearer interior node. ANY
// returns 1 at the first hit, in the same order: a shadow ray from the surface is most often blocked near its start.
template <bool ANY> int32_t BVH_Displaced::Traverse( Ray& ray ) const
{
	if (!wideNode) return 0;
	float tmax = ray.hit.t;
	uint32_t sp = 0, bestFace = ~0u;
	int32_t visits = 0;
	struct Entry { uint32_t ref; float t, tfar; };
	Entry stack[3 * TINYBVH_STACK_SIZE];
	stack[sp++] = { 0, 0, 0 };
	ClipCache cc;
	const bvhvec3 O = ray.O, rD = ray.rD;
#ifdef BVH_USESSE
	const __m128 ox = _mm_set1_ps( O.x ), oy = _mm_set1_ps( O.y ), oz = _mm_set1_ps( O.z );
	const __m128 rx = _mm_set1_ps( rD.x ), ry = _mm_set1_ps( rD.y ), rz = _mm_set1_ps( rD.z ), zero = _mm_setzero_ps();
#endif
	while (sp)
	{
		const Entry e = stack[--sp];
		if (!ANY && !(e.t < tmax)) continue; // behind the nearest hit so far
		if (e.ref & LEAF_BIT)
		{
			const uint32_t first = e.ref & (MAX_PATCHES - 1), last = first + ((e.ref >> 27) & 15) + 1;
			for (uint32_t p = first; p < last; p++)
			{
				const Patch& pr = patch[p];
				const bool whole = (pr.ij >> 24) == gridLevel;
				if (whole ? !VisitFace( pr.face, ray, ANY ) : !VisitPatch( pr, ray, ANY, e.t, e.tfar, cc )) continue;
				if (ANY) return 1;
				tmax = ray.hit.t, bestFace = pr.face;
			}
			continue;
		}
		visits++;
		const Node& n = wideNode[e.ref];
		ALIGNED( 16 ) float tn[4], tf[4];
		uint32_t mask;
	#ifdef BVH_USESSE
		const __m128 x0 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( n.xmin ), ox ), rx ), x1 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( n.xmax ), ox ), rx );
		const __m128 y0 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( n.ymin ), oy ), ry ), y1 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( n.ymax ), oy ), ry );
		const __m128 z0 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( n.zmin ), oz ), rz ), z1 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( n.zmax ), oz ), rz );
		const __m128 tmin = _mm_max_ps( _mm_max_ps( _mm_min_ps( x0, x1 ), _mm_min_ps( y0, y1 ) ), _mm_max_ps( _mm_min_ps( z0, z1 ), zero ) );
		const __m128 tfar = _mm_min_ps( _mm_min_ps( _mm_max_ps( x0, x1 ), _mm_max_ps( y0, y1 ) ), _mm_max_ps( z0, z1 ) );
		_mm_store_ps( tn, tmin ), _mm_store_ps( tf, tfar );
		mask = (uint32_t)_mm_movemask_ps( _mm_and_ps( _mm_cmple_ps( tmin, tfar ), _mm_cmplt_ps( tmin, _mm_set1_ps( tmax ) ) ) );
	#else
		mask = 0;
		for (int k = 0; k < 4; k++)
		{
			const float x0 = (n.xmin[k] - O.x) * rD.x, x1 = (n.xmax[k] - O.x) * rD.x;
			const float y0 = (n.ymin[k] - O.y) * rD.y, y1 = (n.ymax[k] - O.y) * rD.y;
			const float z0 = (n.zmin[k] - O.z) * rD.z, z1 = (n.zmax[k] - O.z) * rD.z;
			const float tmin = tinybvh_max( tinybvh_max( tinybvh_min( x0, x1 ), tinybvh_min( y0, y1 ) ), tinybvh_max( tinybvh_min( z0, z1 ), 0.0f ) );
			const float tfar = tinybvh_min( tinybvh_min( tinybvh_max( x0, x1 ), tinybvh_max( y0, y1 ) ), tinybvh_max( z0, z1 ) );
			tn[k] = tmin, tf[k] = tfar;
			if (tmin <= tfar && tmin < tmax) mask |= 1u << k;
		}
	#endif
		uint32_t order[4], count = 0;
		for (uint32_t k = 0; k < 4; k++) if ((mask >> k) & 1 && n.child[k]) order[count++] = k;
		for (uint32_t i = 1; i < count; i++)
			for (uint32_t j = i; j > 0 && tn[order[j]] < tn[order[j - 1]]; j--) { const uint32_t h = order[j]; order[j] = order[j - 1], order[j - 1] = h; }
		BVH_FATAL_ERROR_IF( sp + count > 3 * TINYBVH_STACK_SIZE, "BVH_Displaced::Intersect( .. ), stack overflow." );
		for (uint32_t i = count; i-- > 0; ) stack[sp++] = { n.child[order[i]], tn[order[i]], tf[order[i]] };
	}
	if (!ANY && bestFace != ~0u) ray.SetHitPrim( bestFace );
	return ANY ? 0 : visits;
}

void BVH_Displaced::Build( const bvhvec4* positions, const bvhvec3* normals, const bvhvec2* uvs, const uint32_t vertexCount,
	const uint32_t* indices, const uint32_t triangleCount, const float* heights, const uint32_t width, const uint32_t height )
{
	BVH_FATAL_ERROR_IF( triangleCount > 0 && (!positions || !normals || !uvs || !indices), "BVH_Displaced::Build( .. ), missing mesh data." );
	BVH_FATAL_ERROR_IF( !heights || width == 0 || height == 0, "BVH_Displaced::Build( .. ), missing height map." );
	BVH_FATAL_ERROR_IF( displacementSettings.level > MAX_LEVEL, "BVH_Displaced::Build( .. ), level must be 0..12." );
	BVH_FATAL_ERROR_IF( !(displacementSettings.creaseCos >= 0.01f && displacementSettings.creaseCos <= 1), "BVH_Displaced::Build( .. ), creaseCos must be 0.01..1." );
	BVH_FATAL_ERROR_IF( (uint64_t)triangleCount > (uint64_t)PRIM_IDX_MASK + 1, "BVH_Displaced::Build( .. ), too many triangles." );
	BVH_FATAL_ERROR_IF( width == 0 || height == 0 || (width & (width - 1)) != 0 || (height & (height - 1)) != 0, "BVH_Displaced::Build( .. ), map sides must be powers of two." );
	Release();
	triCount = idxCount = triangleCount;
	const uint32_t C = triangleCount * 3;
	cornerP = (bvhvec3*)AlignedAlloc( (size_t)C * sizeof( bvhvec3 ) ), cornerN = (bvhvec3*)AlignedAlloc( (size_t)C * sizeof( bvhvec3 ) );
	cornerUV = (bvhvec2*)AlignedAlloc( (size_t)C * sizeof( bvhvec2 ) ), cornerScale = (float*)AlignedAlloc( (size_t)C * sizeof( float ) );
	faceData = (Face*)AlignedAlloc( (size_t)triangleCount * sizeof( Face ) + 1 );
	faceHull = (Hull*)AlignedAlloc( (size_t)triangleCount * sizeof( Hull ) + 1 );
	memset( (void*)faceHull, 0, (size_t)triangleCount * sizeof( Hull ) ); // degenerate faces keep an all-zero hull
	for (uint32_t c = 0; c < C; c++)
	{
		const uint32_t v = indices[c];
		BVH_FATAL_ERROR_IF( v >= vertexCount, "BVH_Displaced::Build( .. ), index out of range." );
		cornerP[c] = tinybvh_xyz( positions[v] ), cornerUV[c] = uvs[v], cornerN[c] = normals[v];
	}
	// normals: unit length; a zero normal becomes the face normal
	for (uint32_t f = 0; f < triangleCount; f++)
	{
		const bvhvec3 ng = tinybvh_cross( cornerP[f * 3 + 1] - cornerP[f * 3], cornerP[f * 3 + 2] - cornerP[f * 3] );
		for (uint32_t k = 0; k < 3; k++)
		{
			bvhvec3& nk = cornerN[f * 3 + k];
			const float l = tinybvh_length( nk ), lg = tinybvh_length( ng );
			nk = l > 0 ? nk * (1.0f / l) : (lg > 0 ? ng * (1.0f / lg) : bvhvec3( 0, 0, 1 ));
		}
	}
	BuildMip( heights, width, height );
	if (Knob( KNOB_TIGHT_EPS ))
	{
		stepW = (mapW + STEP_BLOCK - 1) / STEP_BLOCK, stepH = (mapH + STEP_BLOCK - 1) / STEP_BLOCK;
		stepGrid = (float*)AlignedAlloc( (size_t)stepW * stepH * 3 * sizeof( float ) + 4 );
		memset( (void*)stepGrid, 0, (size_t)stepW * stepH * 3 * sizeof( float ) );
		for (uint32_t y = 0; y < mapH; y++)
		{
			const float* row = mapData + (size_t)y * mapW, *next = mapData + (size_t)(y + 1 == mapH ? 0 : y + 1) * mapW;
			for (uint32_t x = 0; x < mapW; x++)
			{
				float* e = stepGrid + 3 * ((x / STEP_BLOCK) + (y / STEP_BLOCK) * stepW);
				const uint32_t xn = x + 1 == mapW ? 0 : x + 1;
				e[0] = tinybvh_max( e[0], fabsf( row[xn] - row[x] ) ), e[1] = tinybvh_max( e[1], fabsf( next[x] - row[x] ) );
				e[2] = tinybvh_max( e[2], fabsf( row[x] ) );
			}
		}
	}
	// level: micro-triangles of about one texel (mean over the base triangles, in texture space)
	gridLevel = displacementSettings.level ? displacementSettings.level : AutoLevel();
	gridN = 1u << gridLevel;
	// c_i: the mean of max( N_i . N_g, creaseCos ) over the faces that share the corner's position and normal
	{
		const double minDot = displacementSettings.creaseCos;
		double* cd = (double*)AlignedAlloc( (size_t)C * sizeof( double ) + 8 );
		uint32_t* order = (uint32_t*)AlignedAlloc( (size_t)C * 4 + 4 );
		for (uint32_t f = 0; f < triangleCount; f++)
		{
			const DispD3 V0( cornerP[f * 3] ), cr = tinybvh_cross( DispD3( cornerP[f * 3 + 1] ) - V0, DispD3( cornerP[f * 3 + 2] ) - V0 );
			const double l = tinybvh_length( cr );
			for (uint32_t k = 0; k < 3; k++)
			{
				const double d = l > 0 ? tinybvh_dot( DispD3( cornerN[f * 3 + k] ), cr ) / l : -1; // -1: no face normal
				cd[f * 3 + k] = l > 0 ? (d < minDot ? minDot : d) : -1;
			}
		}
		for (uint32_t c = 0; c < C; c++) order[c] = c;
		auto key = [&]( uint32_t a, uint32_t b ) { // exact position, then exact normal
			const int p = memcmp( &cornerP[a], &cornerP[b], 12 );
			return p != 0 ? p < 0 : memcmp( &cornerN[a], &cornerN[b], 12 ) < 0;
		};
		std::sort( order, order + C, key );
		for (uint32_t s = 0; s < C; )
		{
			uint32_t e = s + 1;
			while (e < C && memcmp( &cornerP[order[s]], &cornerP[order[e]], 12 ) == 0 && memcmp( &cornerN[order[s]], &cornerN[order[e]], 12 ) == 0) e++;
			double sum = 0;
			uint32_t count = 0;
			for (uint32_t i = s; i < e; i++) if (cd[order[i]] > 0) sum += cd[order[i]], count++;
			const float scale = count ? (float)(count / sum) : 1.0f;
			for (uint32_t i = s; i < e; i++) cornerScale[order[i]] = scale;
			s = e;
		}
		AlignedFree( cd ), AlignedFree( order );
	}
	// per-face data, then the BVH over the prism boxes
	const uint32_t slices = TaskCount( PoolAvailable(), triangleCount, 1024, MT_PREP_MAX_TASKS );
	ParallelFor( PoolAvailable(), slices, [&]( uint32_t sl )
	{
		for (uint32_t f = SliceStart( triangleCount, sl, slices ); f < SliceStart( triangleCount, sl + 1, slices ); f++) PrepareFace( f );
	} );
	AlignedFree( stepGrid ), stepGrid = 0, stepW = stepH = 0; // only PrepareFace reads it
	degenerateCount = 0;
	for (uint32_t f = 0; f < triangleCount; f++) degenerateCount += faceData[f].degenerate;
	BakeHeights();
	if (triangleCount)
	{
		prisms.context = context, prisms.settings = settings;
		prisms.settings.keepSplitting = true, prisms.hqLeafPrims = 4; // leaves of at most 4 base triangles
		prisms.customUserdata = this;
		prisms.Build( PrismBox, triangleCount );
		prisms.customIntersect = PrismIntersect, prisms.customIsOccluded = PrismOccluded, prisms.customUserdata = this;
		usedNodes = prisms.usedNodes;
	}
	aabbMin = prisms.aabbMin, aabbMax = prisms.aabbMax;
	BuildWide();
}

// The level for level 0: micro-triangles of about one texel (mean over the base triangles, in texture space).
uint32_t BVH_Displaced::AutoLevel() const
{
	double area = 0;
	for (uint32_t f = 0; f < triCount; f++)
	{
		const bvhvec2 a = cornerUV[f * 3], b = cornerUV[f * 3 + 1], c = cornerUV[f * 3 + 2];
		area += fabs( (double)(b.x - a.x) * (c.y - a.y) - (double)(b.y - a.y) * (c.x - a.x) ) * 0.5;
	}
	const double texels = triCount ? area / triCount * mapW * mapH : 1, lv = log( tinybvh_max( 1.0, texels ) ) / log( 4.0 );
	return (uint32_t)tinybvh_max( 1.0, tinybvh_min( (double)MAX_LEVEL, floor( lv + 0.5 ) ) );
}

BVH_Displaced::BuildReport BVH_Displaced::Report() const
{
	BuildReport r = { degenerateCount, 0, 0, AutoLevel(), microH != 0, "" };
	const double cells = (double)gridN * gridN, texelArea = 1.0 / ((double)mapW * mapH);
	for (uint32_t f = 0; f < triCount; f++)
	{
		const uint32_t c = f * 3;
		const DispD3 V0( cornerP[c] );
		if (!(tinybvh_length( tinybvh_cross( DispD3( cornerP[c + 1] ) - V0, DispD3( cornerP[c + 2] ) - V0 ) ) > 0)) r.zeroAreaFaces++;
		const bvhvec2 a = cornerUV[c], b = cornerUV[c + 1], e = cornerUV[c + 2];
		const double uvArea = fabs( (double)(b.x - a.x) * (e.y - a.y) - (double)(b.y - a.y) * (e.x - a.x) ) * 0.5;
		if (uvArea / cells < 0.25 * texelArea) r.fineFaces++;
	}
	if (r.zeroAreaFaces) r.hint = "Base triangles without area are degenerate: remove them from the mesh.";
	else if (r.degenerateFaces) r.hint = "Degenerate faces test their micro-triangles by brute force: split base triangles whose corner normals bend strongly against the height range (the base-mesh rule at Report), or lower heightScale.";
	else if (triCount && r.fineFaces * 2 > triCount) r.hint = "The level is finer than the map on most faces: a lower level, or level 0, adds little detail and costs less.";
	return r;
}

// BVH traversal tests the boxes of a node's children, so a root that is a leaf (a mesh of a few base triangles) gets
// no box test before its prisms are clipped: test the mesh's box here.
bool BVH_Displaced::MissesRootLeaf( const Ray& ray ) const
{
	if (!prisms.bvhNode[0].isLeaf()) return false;
	const float tx1 = (aabbMin.x - ray.O.x) * ray.rD.x, tx2 = (aabbMax.x - ray.O.x) * ray.rD.x;
	const float ty1 = (aabbMin.y - ray.O.y) * ray.rD.y, ty2 = (aabbMax.y - ray.O.y) * ray.rD.y;
	const float tz1 = (aabbMin.z - ray.O.z) * ray.rD.z, tz2 = (aabbMax.z - ray.O.z) * ray.rD.z;
	const float tmin = tinybvh_max( tinybvh_max( tinybvh_min( tx1, tx2 ), tinybvh_min( ty1, ty2 ) ), tinybvh_min( tz1, tz2 ) );
	const float tmax = tinybvh_min( tinybvh_min( tinybvh_max( tx1, tx2 ), tinybvh_max( ty1, ty2 ) ), tinybvh_max( tz1, tz2 ) );
	return !(tmax >= tmin && tmax >= 0 && tmin < ray.hit.t);
}

int32_t BVH_Displaced::Intersect( Ray& ray ) const
{
	if (!triCount) return 0;
	if (Knob( KNOB_WIDE )) return Traverse<false>( ray );
	return !MissesRootLeaf( ray ) ? prisms.Intersect( ray ) : 0;
}

bool BVH_Displaced::IsOccluded( const Ray& ray ) const
{
	if (!triCount) return false;
	if (Knob( KNOB_WIDE )) { Ray r = ray; return Traverse<true>( r ) != 0; }
	return !MissesRootLeaf( ray ) ? prisms.IsOccluded( ray ) : false;
}
void BVH_Displaced::IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads ) const { tinybvh_intersect_batch( *this, rays, count, maxThreads ); }
void BVH_Displaced::IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads ) const { tinybvh_occluded_batch( *this, rays, count, occluded, maxThreads ); }

TEMPLATED int32_t BVH_Displaced::Intersect( impl::Ray<Float, Index>& ) const
{
	BVH_FATAL_ERROR( "BVH_Displaced::Intersect, a BVH_Displaced can only be traversed with a single precision ray." );
}
TEMPLATED bool BVH_Displaced::IsOccluded( const impl::Ray<Float, Index>& ) const
{
	BVH_FATAL_ERROR( "BVH_Displaced::IsOccluded, a BVH_Displaced can only be traversed with a single precision ray." );
}

bvhvec3 BVH_Displaced::GetNormal( const Ray& ray ) const
{
	const uint32_t f = (uint32_t)ray.hit.prim & PRIM_IDX_MASK, n = gridN;
	const float x = ray.hit.u * n, y = ray.hit.v * n;
	int32_t i = tinybvh_min( (int32_t)floorf( x ), (int32_t)n - 1 ), j = tinybvh_min( (int32_t)floorf( y ), (int32_t)n - 1 );
	i = tinybvh_max( i, 0 ), j = tinybvh_max( j, 0 );
	while (i + j > (int32_t)n - 1) { if (i > j) i--; else j--; }
	const bool down = (x - i) + (y - j) > 1 && i + j + 1 < (int32_t)n;
	bvhvec4 v0, v1, v2;
	MicroTriangle( f, 2 * ((uint32_t)i * n + (uint32_t)j) + (down ? 1 : 0), v0, v1, v2 );
	bvhvec3 N = tinybvh_normalize( tinybvh_cross( tinybvh_xyz( v1 ) - tinybvh_xyz( v0 ), tinybvh_xyz( v2 ) - tinybvh_xyz( v0 ) ) );
	return tinybvh_dot( N, ray.D ) > 0 ? N * -1.0f : N;
}

uint64_t BVH_Displaced::Bytes() const
{
	uint64_t mapFloats = (uint64_t)mapW * mapH;
	for (uint32_t L = 1; L < mipLevels; L++) mapFloats += 2ull * mipW[L] * mipH[L];
	return (uint64_t)triCount * (3 * (2 * sizeof( bvhvec3 ) + sizeof( bvhvec2 ) + sizeof( float )) + sizeof( Face ) + sizeof( Hull ))
		+ mapFloats * 4 + (uint64_t)prisms.usedNodes * sizeof( BVH::BVHNode ) + (uint64_t)prisms.idxCount * 4
		+ (uint64_t)wideNodes * sizeof( Node ) + (uint64_t)patchCount * sizeof( Patch ) + (uint64_t)triCount * MicroHeightsPerFace() * 4
		+ (gpuFace ? (uint64_t)gpuNodes * sizeof( Node ) + (uint64_t)triCount * (4 + GPU_FACE_FLOAT4 * sizeof( bvhvec4 )) + GPUSubCount() * 4 + GPURangeBytes() : 0);
}

// BuildGPU (ruben-043): the full zero tree's data, as tools/research/disptree.h builds it (ruben-040/041, the layout
// agreed with ALBERT for albert-041/042), bit for bit. Per face the bottom (up to) three tree levels are handled in
// blocks of side 8 micro-cells, so the scratch is the upper levels' ranges only (5.6 MB per task at level 12).
// min and max as std::min and std::max pick (the research builder's), so that equal values (+0, -0) agree bit for bit
static inline float DispMin( const float a, const float b ) { return b < a ? b : a; }
static inline float DispMax( const float a, const float b ) { return a < b ? b : a; }
static inline uint32_t DispMax( const uint32_t a, const uint32_t b ) { return a < b ? b : a; }
static inline int DispClampI( const int x, const int a, const int b ) { return x < a ? a : (b < x ? b : x); }
static inline bool DispSubHolds( const uint32_t s, const uint32_t S, const uint32_t i, const uint32_t j )
{
	const uint32_t i0 = (s >> 1) & 0x1fff, j0 = (s >> 14) & 0x1fff;
	return (s & 1) ? (i0 + S - i) + (j0 + S - j) <= S : (i - i0) + (j - j0) <= S; // (i, j) in the node's square
}

void BVH_Displaced::BuildGPUFace( const uint32_t f, const bool ranges, float* hUp, float* dUp )
{
	const uint32_t L = gridLevel, n = gridN, B = L < 3 ? L : 3, lb = L - B, S8 = 1u << B;
	const uint64_t up = ((1ull << (2 * lb + 2)) - 1) / 3, firstBlock = ((1ull << (2 * lb)) - 1) / 3, heap1 = GPUSubCount() - 1;
	// micro-vertices block by block: the root box, the face's height range, each block's height range
	float rl[3] = { 1e30f, 1e30f, 1e30f }, rh[3] = { -1e30f, -1e30f, -1e30f }, hmin = 1e30f, hmax = -1e30f;
	for (uint64_t m = firstBlock; m < up; m++)
	{
		const uint32_t s = gpuSub[m], i0 = (s >> 1) & 0x1fff, j0 = (s >> 14) & 0x1fff;
		float lo = 1e30f, hi = -1e30f;
		for (uint32_t i = i0; i <= i0 + S8; i++) for (uint32_t j = j0; j <= j0 + S8; j++)
		{
			if (i + j > n || !DispSubHolds( s, S8, i, j )) continue;
			float h;
			const bvhvec4 p = MicroVertex( f, i, j, &h );
			rl[0] = DispMin( rl[0], p.x ), rh[0] = DispMax( rh[0], p.x ), rl[1] = DispMin( rl[1], p.y ), rh[1] = DispMax( rh[1], p.y );
			rl[2] = DispMin( rl[2], p.z ), rh[2] = DispMax( rh[2], p.z ), lo = DispMin( lo, h ), hi = DispMax( hi, h );
		}
		hUp[m * 2] = lo, hUp[m * 2 + 1] = hi, hmin = DispMin( hmin, lo ), hmax = DispMax( hmax, hi );
	}
	for (uint64_t m = firstBlock; m-- > 0; )
	{
		float lo = 1e30f, hi = -1e30f;
		for (uint64_t c = 4 * m + 1; c <= 4 * m + 4; c++) lo = DispMin( lo, hUp[c * 2] ), hi = DispMax( hi, hUp[c * 2 + 1] );
		hUp[m * 2] = lo, hUp[m * 2 + 1] = hi;
	}
	// eps, the padded root box and the frame
	const uint32_t c0 = f * 3;
	const bvhvec3 D0 = Dir( c0 ), D1 = Dir( c0 + 1 ), D2 = Dir( c0 + 2 );
	float mag = 0;
	for (int k = 0; k < 2; k++)
	{
		const float hh = k ? hmax : hmin;
		const bvhvec3 A = cornerP[c0] + D0 * hh, Bc = cornerP[c0 + 1] + D1 * hh, C = cornerP[c0 + 2] + D2 * hh;
		const bvhvec3 corner[3] = { A, Bc, C };
		for (const bvhvec3& q : corner) mag = DispMax( mag, DispMax( fabsf( q.x ), DispMax( fabsf( q.y ), fabsf( q.z ) ) ) );
	}
	const float eps = 4e-6f * mag + 1e-30f;
	float ext = 0, amax = 0;
	for (int a = 0; a < 3; a++) ext = DispMax( ext, rh[a] - rl[a] ), amax = DispMax( amax, DispMax( fabsf( rl[a] ), fabsf( rh[a] ) ) );
	const float pad = DispMax( eps, 1e-5f * ext + 1e-6f * amax + 1e-30f );
	const float invn = 1.0f / (float)n;
	const bvhvec3 PEi = (cornerP[c0 + 1] - cornerP[c0]) * invn, PEj = (cornerP[c0 + 2] - cornerP[c0]) * invn, DEi = (D1 - D0) * invn, DEj = (D2 - D0) * invn;
	const bvhvec2 UEi = (cornerUV[c0 + 1] - cornerUV[c0]) * invn, UEj = (cornerUV[c0 + 2] - cornerUV[c0]) * invn;
	const bvhvec3 P0 = cornerP[c0];
	const bvhvec2 U0 = cornerUV[c0];
	bvhvec4* g = gpuFace + (size_t)f * GPU_FACE_FLOAT4;
	g[0] = bvhvec4( rl[0] - pad, rl[1] - pad, rl[2] - pad, eps ), g[1] = bvhvec4( rh[0] + pad, rh[1] + pad, rh[2] + pad, 0 );
	g[2] = bvhvec4( P0, hmin ), g[3] = bvhvec4( PEi, hmax ), g[4] = bvhvec4( PEj, U0.x ), g[5] = bvhvec4( D0, U0.y );
	g[6] = bvhvec4( DEi, UEi.x ), g[7] = bvhvec4( DEj, UEi.y ), g[8] = bvhvec4( UEj.x, UEj.y, 0, 0 );
	if (!ranges) return;
	// ranges, top down: the largest qlo and the smallest qhi whose decoded range (these float operations) holds the
	// node's heights, relative to the parent's decoded and clamped range
	uint8_t* q = gpuRange + (size_t)f * heap1 * 2;
	auto encode = [&]( const uint64_t m, const float plo, const float phi, const float tl, const float th, float& dl, float& dh )
	{
		const float step = (phi - plo) * (1.0f / 255.0f);
		int ql = 0, qh = 0;
		if (step > 0)
		{
			ql = DispClampI( (int)floorf( (tl - plo) / step ), 0, 255 ), qh = DispClampI( (int)ceilf( (th - plo) / step ), 0, 255 );
			while (ql > 0 && plo + (float)ql * step > tl) ql--;
			while (ql < 255 && plo + (float)(ql + 1) * step <= tl) ql++;
			while (qh < 255 && plo + (float)qh * step < th) qh++;
			while (qh > 0 && plo + (float)(qh - 1) * step >= th) qh--;
		}
		dl = DispMax( plo + (float)ql * step, hmin ), dh = DispMin( plo + (float)qh * step, hmax );
		q[(m - 1) * 2] = (uint8_t)ql, q[(m - 1) * 2 + 1] = (uint8_t)qh;
	};
	dUp[0] = hmin, dUp[1] = hmax;
	for (uint64_t m = 1; m < up; m++)
	{
		const uint64_t p = (m - 1) / 4;
		encode( m, dUp[p * 2], dUp[p * 2 + 1], hUp[m * 2], hUp[m * 2 + 1], dUp[m * 2], dUp[m * 2 + 1] );
	}
	if (B == 0) return;
	// the bottom levels, per block: its micro-vertex heights, then its subtree depth first
	float hb[9 * 9];
	struct Item { uint64_t m; float lo, hi; };
	Item stack[3 * 3 + 1];
	for (uint64_t b = firstBlock; b < up; b++)
	{
		const uint32_t s = gpuSub[b], bi = (s >> 1) & 0x1fff, bj = (s >> 14) & 0x1fff;
		for (uint32_t i = bi; i <= bi + S8; i++) for (uint32_t j = bj; j <= bj + S8; j++)
			if (i + j <= n && DispSubHolds( s, S8, i, j )) MicroVertex( f, i, j, &hb[(i - bi) * 9 + (j - bj)] );
		int sp = 0;
		stack[sp++] = { b, dUp[b * 2], dUp[b * 2 + 1] };
		while (sp)
		{
			const Item it = stack[--sp];
			const uint32_t S = n >> (gpuSub[it.m] >> 27), h = S / 2;
			for (uint64_t c = 4 * it.m + 1; c <= 4 * it.m + 4; c++)
			{
				const uint32_t cs = gpuSub[c], ci = (cs >> 1) & 0x1fff, cj = (cs >> 14) & 0x1fff;
				float lo = 1e30f, hi = -1e30f;
				for (uint32_t i = ci; i <= ci + h; i++) for (uint32_t j = cj; j <= cj + h; j++)
					if (i + j <= n && DispSubHolds( cs, h, i, j )) lo = DispMin( lo, hb[(i - bi) * 9 + (j - bj)] ), hi = DispMax( hi, hb[(i - bi) * 9 + (j - bj)] );
				float dl, dh;
				encode( c, it.lo, it.hi, lo, hi, dl, dh );
				if (h > 1) stack[sp++] = { c, dl, dh };
			}
		}
	}
}

void BVH_Displaced::BuildGPU( const bool ranges )
{
	ReleaseGPU();
	BVH_FATAL_ERROR_IF( !cornerP && triCount, "BVH_Displaced::BuildGPU( .. ), call Build first." );
	if (!triCount) return;
	const uint32_t L = gridLevel, n = gridN;
	const uint64_t heap = ((1ull << (2 * L + 2)) - 1) / 3;
	// the sub-triangles in heap order
	gpuSub = (uint32_t*)AlignedAlloc( (size_t)heap * 4 );
	gpuSub[0] = 0;
	const uint64_t inner = ((1ull << (2 * L)) - 1) / 3;
	for (uint64_t m = 0; m < inner; m++)
	{
		const uint32_t s = gpuSub[m], a = (s >> 1) & 0x1fff, b = (s >> 14) & 0x1fff, l = (s >> 27) + 1, h = n >> l, lv = l << 27;
		uint32_t* c = gpuSub + 4 * m + 1;
		if (!(s & 1)) c[0] = a << 1 | b << 14 | lv, c[1] = (a + h) << 1 | b << 14 | lv, c[2] = a << 1 | (b + h) << 14 | lv, c[3] = 1 | a << 1 | b << 14 | lv;
		else c[0] = 1 | (a + h) << 1 | b << 14 | lv, c[1] = 1 | a << 1 | (b + h) << 14 | lv, c[2] = 1 | (a + h) << 1 | (b + h) << 14 | lv, c[3] = (a + h) << 1 | (b + h) << 14 | lv;
	}
	// per face: the record and the ranges
	gpuFace = (bvhvec4*)AlignedAlloc( (size_t)triCount * GPU_FACE_FLOAT4 * sizeof( bvhvec4 ) );
	if (ranges) gpuRange = (uint8_t*)AlignedAlloc( (size_t)(2ull * triCount * (heap - 1)) + 4 );
	const uint32_t B = L < 3 ? L : 3;
	const uint64_t up = ((1ull << (2 * (L - B) + 2)) - 1) / 3;
	const uint32_t perTask = L >= 7 ? 1 : 1u << (14 - 2 * L);
	const uint32_t slices = TaskCount( PoolAvailable(), triCount, perTask, MT_PREP_MAX_TASKS );
	ParallelFor( PoolAvailable(), slices, [&]( uint32_t sl )
	{
		float* hUp = (float*)AlignedAlloc( (size_t)up * 2 * sizeof( float ) ), *dUp = (float*)AlignedAlloc( (size_t)up * 2 * sizeof( float ) );
		for (uint32_t f = SliceStart( triCount, sl, slices ); f < SliceStart( triCount, sl + 1, slices ); f++) BuildGPUFace( f, ranges, hUp, dUp );
		AlignedFree( hUp ), AlignedFree( dUp );
	} );
	// the tree over whole faces: the prism BVH's leaves as GetNodes() emits them, refit to the root boxes
	gpuFaceList = (uint32_t*)AlignedAlloc( (size_t)prisms.idxCount * 4 );
	for (uint32_t i = 0; i < prisms.idxCount; i++) gpuFaceList[i] = prisms.primIdx[i];
	EmitNodes( prisms, gpuNode, gpuNodes );
	for (uint32_t k = gpuNodes; k-- > 0; ) // children follow their parents
	{
		Node& nd = gpuNode[k];
		for (uint32_t s = 0; s < 4; s++)
		{
			const uint32_t c = nd.child[s];
			if (!c) continue;
			float l[3] = { 1e30f, 1e30f, 1e30f }, h[3] = { -1e30f, -1e30f, -1e30f };
			if (c & LEAF_BIT) for (uint32_t x = c & (MAX_PATCHES - 1), e = x + ((c >> 27) & 15) + 1; x < e; x++)
			{
				const bvhvec4* g = gpuFace + (size_t)gpuFaceList[x] * GPU_FACE_FLOAT4;
				for (int a = 0; a < 3; a++) l[a] = DispMin( l[a], ((const float*)&g[0])[a] ), h[a] = DispMax( h[a], ((const float*)&g[1])[a] );
			}
			else
			{
				const Node& cn = gpuNode[c];
				for (uint32_t t = 0; t < 4; t++) if (cn.child[t])
				{
					l[0] = DispMin( l[0], cn.xmin[t] ), l[1] = DispMin( l[1], cn.ymin[t] ), l[2] = DispMin( l[2], cn.zmin[t] );
					h[0] = DispMax( h[0], cn.xmax[t] ), h[1] = DispMax( h[1], cn.ymax[t] ), h[2] = DispMax( h[2], cn.zmax[t] );
				}
			}
			nd.xmin[s] = l[0], nd.xmax[s] = h[0], nd.ymin[s] = l[1], nd.ymax[s] = h[1], nd.zmin[s] = l[2], nd.zmax[s] = h[2];
		}
	}
	// the kernel's stack: a node popped with e entries on the stack leaves e - 1 + its pushes (inner slots and the faces
	// of its leaf slots); a face node pushes at most 4 children per level
	uint32_t* depth = (uint32_t*)AlignedAlloc( (size_t)gpuNodes * 4 );
	depth[0] = 1;
	uint32_t most = 1;
	for (uint32_t k = 0; k < gpuNodes; k++)
	{
		const Node& nd = gpuNode[k];
		uint32_t pushes = 0;
		for (uint32_t s = 0; s < 4; s++) if (nd.child[s]) pushes += (nd.child[s] & LEAF_BIT) ? ((nd.child[s] >> 27) & 15) + 1 : 1;
		const uint32_t after = depth[k] - 1 + pushes;
		most = DispMax( most, after );
		for (uint32_t s = 0; s < 4; s++) if (nd.child[s] && !(nd.child[s] & LEAF_BIT)) depth[nd.child[s]] = after;
	}
	AlignedFree( depth );
	gpuStack = most + 3 * L;
	int w = snprintf( gpuOptions, sizeof( gpuOptions ), "-DDISP_TREE_L=%u -DDISP_TREE_STACK=%u", L, gpuStack );
	if (microH) w += snprintf( gpuOptions + w, sizeof( gpuOptions ) - w, " -DDISP_BAKED=%uu", MapFloats() );
	snprintf( gpuOptions + w, sizeof( gpuOptions ) - w, ranges ? " -DDISP_TREE_RANGE=1" : " -DDISP_TREE_RANGE=0 -DDISP_TREE_MIPFAST" );
}

#endif

// Built-in std::thread pool backing the default BVHContext hooks. Define
// TINYBVH_NO_BUILTIN_POOL to leave this out, in which case builds are serial
// unless you hook your own.
#if defined ENABLE_THREADED_BUILDS && !defined TINYBVH_NO_BUILTIN_POOL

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
	// 'local' selects where the job goes, and the two callers want opposite things. A fan-out passes wake = false;
	// its Wait then wakes all workers once.
	void Execute( JobGroup& group, void (*fn)(void*), const void* payload, uint32_t size, bool local, bool wake = true )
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
		if (wake) res.wake( false );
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
		jobs.Execute( group, &tinybvh_parallel_for_task, &a, sizeof( a ), false, false );
	}
	jobs.Wait( group ); // wakes all workers at once
}

#endif

} // namespace tinybvh

#ifdef _MSC_VER
#pragma warning ( pop )
#endif

#endif // TINY_BVH_BASE_H_IMPL
#endif // TINYBVH_IMPLEMENTATION
