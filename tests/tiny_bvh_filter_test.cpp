// Validation of the filter hook (BVHBase::filter) and the ray flags (RAY_FLAG_*).
//
// The reference is a brute force in double precision that shares no code with the library: every triangle hit of
// every ray, with t, u, v and the sign of the determinant. Rays for which float and double could disagree (a hit
// near an edge, near t = 0 or the ray's reach, or a near-parallel triangle) are skipped and counted. Checks, per
// layout: the nearest accepted hit under a hook that keeps half the primitives (single rays and IntersectBatch),
// under a checkerboard alpha mask on u and v, multi-hit through ray.hit.auxData (the hook records and rejects every
// hit), IsOccluded (single and batch), RAY_FLAG_FIRST_HIT, RAY_FLAG_OPAQUE, back and front face culling with and
// without the hook, and that the hook only sees t in (0, closest accepted hit). Layouts: BVH (Build, BuildHQ,
// indexed, oriented), BVH4_CPU, BVH8_CPU, BVH_Double, BVH4_Double and BVH8_CPU in double (the scalar fallback
// kernels). Also: the facing convention on one triangle, the Ray constructor's flag argument, a closed mesh, the
// instance mask under ray flags, and a BLAS hook under a TLAS.
//
// Usage: tiny_bvh_filter_test [-v] [scene] - default ./testdata/cryteksponza.bin; -v prints every check.

#define _CRT_SECURE_NO_WARNINGS // fopen
#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace tinybvh;

static uint32_t seed = 0x51f7e123;
static float Rand() { seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5; return (seed >> 8) * (1.0f / 16777216.0f); }
static int failures = 0, checks = 0;
static bool verbose = false; // -v: every check, not only the failures
static void Check( const bool ok, const char* layout, const char* what )
{
	if (!ok || verbose) printf( "%-24s %-56s %s\n", layout, what, ok ? "ok" : "FAILED" );
	checks++, failures += !ok;
}

// reference geometry in double precision, own code
struct D3 { double x, y, z; };
static D3 operator-( const D3& a, const D3& b ) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
static double Dot( const D3& a, const D3& b ) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static D3 Cross( const D3& a, const D3& b ) { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }
static double Length( const D3& a ) { return sqrt( Dot( a, a ) ); }

struct Hit { double t, u, v, eps; uint32_t prim; bool front; };
struct Query { D3 O, D; double tmax; std::vector<Hit> hits; bool ambiguous = false; };

struct Scene
{
	std::vector<bvhvec4> v;
	double diag = 0;
	uint32_t tris() const { return (uint32_t)(v.size() / 3); }
};

// every hit of the ray; 'ambiguous' when float and double could differ on one
static void Brute( const Scene& s, Query& q )
{
	const double tolT = 1e-5 * s.diag;
	for (uint32_t i = 0; i < s.tris(); i++)
	{
		const bvhvec4* p = &s.v[i * 3];
		const D3 a{ p[0].x, p[0].y, p[0].z }, e1 = D3{ p[1].x, p[1].y, p[1].z } - a, e2 = D3{ p[2].x, p[2].y, p[2].z } - a;
		const D3 h = Cross( q.D, e2 ), sv = q.O - a, qv = Cross( sv, e1 );
		const double det = Dot( e1, h ), scale = Length( e1 ) * Length( e2 ) * Length( q.D );
		if (scale == 0 || det == 0) continue;
		const double u = Dot( sv, h ) / det, v = Dot( q.D, qv ) / det, t = Dot( e2, qv ) / det;
		// float rounding, relative to the determinant: a generous bound on the error in u, v
		const double eps = 4e-6 * (Length( sv ) + Length( e1 ) + Length( e2 )) * Length( q.D ) * (Length( e1 ) + Length( e2 )) / fabs( det ) + 1e-6;
		const double m = std::min( std::min( u, v ), 1 - u - v );
		if (m < -eps || t < -tolT || t > q.tmax + tolT) continue; // a clear miss
		if (m <= eps || t <= tolT || t >= q.tmax - tolT || fabs( det ) < 1e-5 * scale) { q.ambiguous = true; continue; }
		q.hits.push_back( { t, u, v, eps, i, det > 0 } );
	}
}

static std::vector<Query> MakeQueries( const Scene& s, const uint32_t n )
{
	bvhvec3 lo( 1e30f ), hi( -1e30f );
	for (const bvhvec4& p : s.v) lo = tinybvh_min( lo, bvhvec3( p ) ), hi = tinybvh_max( hi, bvhvec3( p ) );
	const bvhvec3 ext = hi - lo;
	std::vector<Query> qs( n );
	for (uint32_t i = 0; i < n; i++)
	{
		Query& q = qs[i];
		q.O = { lo.x + Rand() * ext.x, lo.y + Rand() * ext.y, lo.z + Rand() * ext.z };
		q.D = { Rand() - 0.5, Rand() - 0.5, Rand() - 0.5 };
		q.tmax = (i & 3) == 3 ? 0.2 * s.diag * Rand() : 1e30;
		Brute( s, q );
	}
	return qs;
}

// hooks: what they accept, and what they saw
static bool KeepPrim( const uint32_t prim, double, double ) { return ((prim * 2654435761u) >> 16) & 1; }
static bool Checker( uint32_t, const double u, const double v ) { return ((int)(u * 8) + (int)(v * 8)) & 1; }
static bool CheckerAmbiguous( const Hit& h )
{
	const double m = 1e-4 + h.eps;
	return fabs( h.u * 8 - floor( h.u * 8 + 0.5 ) ) < m * 8 || fabs( h.v * 8 - floor( h.v * 8 + 0.5 ) ) < m * 8;
}
static bool KeepAll( uint32_t, double, double ) { return true; }
struct HookState
{
	bool (*keep)( uint32_t, double, double ) = KeepAll;
	bool record = false; // multi-hit: record into ray.hit.auxData and reject
	std::atomic<uint64_t> calls{ 0 }, bad{ 0 };
};
struct Record { std::vector<uint32_t> prims; };
template <class R, typename I, typename F> static bool Hook( const R& ray, const I prim, const F t, const F u, const F v, void* data )
{
	HookState& st = *(HookState*)data;
	st.calls++;
	if (!(t > 0 && t < ray.hit.t)) st.bad++;
	if (st.record) { ((Record*)ray.hit.auxData)->prims.push_back( (uint32_t)prim ); return false; }
	return st.keep( (uint32_t)prim, (double)u, (double)v );
}

static bool Culled( const Hit& h, const uint32_t flags ) { return h.front ? (flags & RAY_FLAG_CULL_FRONT) != 0 : (flags & RAY_FLAG_CULL_BACK) != 0; }

// the nearest accepted hit; 0 if none. 'amb' is set when the acceptance of a candidate is uncertain.
static const Hit* Expected( const Query& q, const uint32_t flags, bool (*keep)( uint32_t, double, double ), bool checker, bool& amb )
{
	const Hit* best = 0;
	for (const Hit& h : q.hits)
	{
		if (Culled( h, flags )) continue;
		if (checker && CheckerAmbiguous( h ) && (!best || h.t < best->t)) amb = true;
		if (!keep( h.prim, h.u, h.v )) continue;
		if (!best || h.t < best->t) best = &h;
	}
	return best;
}
static const Hit* Find( const Query& q, const uint32_t prim )
{
	for (const Hit& h : q.hits) if (h.prim == prim) return &h;
	return 0;
}

template <class T, class R, class V, typename F, typename I> struct Suite
{
	T& bvh;
	const Scene& s;
	const std::vector<Query>& qs;
	const char* name;
	double tolT;
	R MakeRay( const Query& q, const uint32_t flags ) const
	{
		return R( V( (F)q.O.x, (F)q.O.y, (F)q.O.z ), V( (F)q.D.x, (F)q.D.y, (F)q.D.z ), (F)q.tmax, RAY_MASK_INTERSECT_ALL, 0, flags );
	}
	// nearest hits against the reference; FIRST_HIT: any accepted hit
	void Nearest( const char* what, const uint32_t flags, HookState* hook, const bool batch )
	{
		bool (*keep)( uint32_t, double, double ) = hook ? hook->keep : KeepAll;
		const bool checker = keep == Checker;
		bvh.filter = hook ? Hook<R, I, F> : 0, bvh.filterData = hook;
		std::vector<R> rays;
		for (const Query& q : qs) rays.push_back( MakeRay( q, flags ) );
		if (batch) bvh.IntersectBatch( rays.data(), (uint32_t)rays.size() );
		else for (R& r : rays) bvh.Intersect( r );
		uint32_t wrong = 0, used = 0, hits = 0;
		for (size_t i = 0; i < qs.size(); i++)
		{
			const Query& q = qs[i];
			bool amb = q.ambiguous;
			const Hit* e = Expected( q, flags, keep, checker, amb );
			if (amb) continue;
			used++;
			const R& r = rays[i];
			const bool none = r.hit.t == MakeRay( q, 0 ).hit.t;
			if (!e) { wrong += !none; continue; }
			hits++;
			const Hit* got = none ? 0 : Find( q, (uint32_t)r.hit.prim );
			if (!got || fabs( (double)r.hit.t - got->t ) > tolT || fabs( (double)r.hit.u - got->u ) > got->eps + 1e-4 ||
				fabs( (double)r.hit.v - got->v ) > got->eps + 1e-4 || Culled( *got, flags ) || !keep( got->prim, got->u, got->v )) { wrong++; continue; }
			if (!(flags & RAY_FLAG_FIRST_HIT) && got != e && fabs( got->t - e->t ) > tolT) wrong++;
		}
		char msg[160];
		snprintf( msg, sizeof( msg ), "%s%s: %u of %u wrong (%u hits)", what, batch ? ", batch" : "", wrong, used, hits );
		Check( wrong == 0 && used * 10 > qs.size() * 9 && (!hook || hook->bad == 0), name, msg );
	}
	void Occluded( const char* what, const uint32_t flags, HookState* hook, const bool batch )
	{
		bool (*keep)( uint32_t, double, double ) = hook ? hook->keep : KeepAll;
		bvh.filter = hook ? Hook<R, I, F> : 0, bvh.filterData = hook;
		std::vector<R> rays;
		for (const Query& q : qs) rays.push_back( MakeRay( q, flags ) );
		std::vector<bool> occ( rays.size() );
		if (batch)
		{
			bool* o = new bool[rays.size()];
			bvh.IsOccludedBatch( rays.data(), (uint32_t)rays.size(), o );
			for (size_t i = 0; i < rays.size(); i++) occ[i] = o[i];
			delete[] o;
		}
		else for (size_t i = 0; i < rays.size(); i++) occ[i] = bvh.IsOccluded( rays[i] );
		uint32_t wrong = 0, used = 0;
		for (size_t i = 0; i < qs.size(); i++)
		{
			bool amb = qs[i].ambiguous;
			const bool e = Expected( qs[i], flags, keep, false, amb ) != 0;
			if (amb) continue;
			used++, wrong += e != occ[i];
		}
		char msg[160];
		snprintf( msg, sizeof( msg ), "%s%s: %u of %u wrong", what, batch ? ", batch" : "", wrong, used );
		Check( wrong == 0 && (!hook || hook->bad == 0), name, msg );
	}
	// multi-hit: the hook records every hit and rejects it
	void MultiHit( const bool batch )
	{
		HookState st;
		st.record = true;
		bvh.filter = Hook<R, I, F>, bvh.filterData = &st;
		std::vector<R> rays;
		std::vector<Record> rec( qs.size() );
		for (size_t i = 0; i < qs.size(); i++) rays.push_back( MakeRay( qs[i], 0 ) ), rays.back().hit.auxData = &rec[i];
		if (batch) bvh.IntersectBatch( rays.data(), (uint32_t)rays.size() );
		else for (R& r : rays) bvh.Intersect( r );
		uint32_t wrong = 0, used = 0;
		for (size_t i = 0; i < qs.size(); i++)
		{
			if (rays[i].hit.t != MakeRay( qs[i], 0 ).hit.t) { wrong++; continue; } // nothing accepted
			if (qs[i].ambiguous) continue;
			used++;
			std::vector<uint32_t> got = rec[i].prims, ref;
			std::sort( got.begin(), got.end() ), got.erase( std::unique( got.begin(), got.end() ), got.end() );
			for (const Hit& h : qs[i].hits) ref.push_back( h.prim );
			std::sort( ref.begin(), ref.end() );
			wrong += got != ref;
		}
		char msg[160];
		snprintf( msg, sizeof( msg ), "multi-hit%s: %u of %u wrong", batch ? ", batch" : "", wrong, used );
		Check( wrong == 0 && st.bad == 0, name, msg );
	}
	void Run()
	{
		tolT = 1e-5 * s.diag;
		HookState half, checker, none;
		half.keep = KeepPrim, checker.keep = Checker, none.keep = [] ( uint32_t, double, double ) { return false; };
		Nearest( "no hook, no flags", 0, 0, false );
		Nearest( "hook keeps half the prims", 0, &half, false );
		Nearest( "hook keeps half the prims", 0, &half, true );
		Nearest( "checkerboard alpha on u, v", 0, &checker, false );
		MultiHit( false );
		MultiHit( true );
		Occluded( "IsOccluded, hook keeps half", 0, &half, false );
		Occluded( "IsOccluded, hook keeps half", 0, &half, true );
		Occluded( "IsOccluded, hook rejects all", 0, &none, false );
		Nearest( "RAY_FLAG_FIRST_HIT, hook keeps half", RAY_FLAG_FIRST_HIT, &half, false );
		Nearest( "RAY_FLAG_FIRST_HIT, no hook", RAY_FLAG_FIRST_HIT, 0, false );
		HookState opaque;
		opaque.keep = none.keep;
		bvh.filter = Hook<R, I, F>, bvh.filterData = &opaque;
		uint32_t differ = 0;
		for (const Query& q : qs)
		{
			R a = MakeRay( q, RAY_FLAG_OPAQUE ), b = MakeRay( q, 0 );
			bvh.Intersect( a );
			bvh.filter = 0, bvh.Intersect( b ), bvh.filter = Hook<R, I, F>;
			// the same hit, also where the variant is another kernel (BVH4_Double); edge hits are left out, and
			// another primitive at exactly the same t is a tie (coplanar copies), which kernels break differently
			if (!q.ambiguous) differ += fabs( (double)a.hit.t - (double)b.hit.t ) > tolT || (a.hit.prim != b.hit.prim && a.hit.t != b.hit.t);
		}
		Check( differ == 0 && opaque.calls == 0, name, "RAY_FLAG_OPAQUE skips a hook that rejects all" );
		Nearest( "RAY_FLAG_CULL_BACK", RAY_FLAG_CULL_BACK, 0, false );
		Nearest( "RAY_FLAG_CULL_FRONT", RAY_FLAG_CULL_FRONT, 0, false );
		Nearest( "RAY_FLAG_CULL_BACK, hook keeps half", RAY_FLAG_CULL_BACK, &half, true );
		Occluded( "IsOccluded, RAY_FLAG_CULL_FRONT", RAY_FLAG_CULL_FRONT, 0, false );
		bvh.filter = 0, bvh.filterData = 0;
	}
};

template <class T> static void RunFloat( const char* name, T& bvh, const Scene& s, const std::vector<Query>& qs )
{
	Suite<T, Ray, bvhvec3, float, uint32_t>{ bvh, s, qs, name, 0 }.Run();
}
#ifdef DOUBLE_PRECISION_SUPPORT
template <class T> static void RunDouble( const char* name, T& bvh, const Scene& s, const std::vector<Query>& qs )
{
	Suite<T, RayEx, bvhdbl3, double, uint64_t>{ bvh, s, qs, name, 0 }.Run();
}
#endif

static bool LoadScene( const char* fileName, std::vector<bvhvec4>& v )
{
	FILE* f = fopen( fileName, "rb" );
	if (!f) return false;
	uint32_t n = 0;
	bool ok = fread( &n, 4, 1, f ) == 1 && n > 0;
	if (ok) v.resize( (size_t)n * 3 ), ok = fread( v.data(), 48, n, f ) == n;
	fclose( f );
	return ok;
}

static void Prepare( Scene& s )
{
	bvhvec3 lo( 1e30f ), hi( -1e30f );
	for (const bvhvec4& p : s.v) lo = tinybvh_min( lo, bvhvec3( p ) ), hi = tinybvh_max( hi, bvhvec3( p ) );
	s.diag = tinybvh_length( hi - lo );
}

// closed spheres, counterclockwise seen from outside
static std::vector<bvhvec4> Spheres( const int count )
{
	std::vector<bvhvec4> v;
	const int nu = 24, nv = 12;
	for (int k = 0; k < count; k++)
	{
		const bvhvec3 c( Rand() * 20, Rand() * 20, Rand() * 20 );
		const float r = 0.5f + 2 * Rand();
		auto P = [&]( int i, int j ) {
			const float th = 3.14159265f * j / nv, ph = 6.2831853f * i / nu;
			return c + bvhvec3( sinf( th ) * cosf( ph ), cosf( th ), sinf( th ) * sinf( ph ) ) * r;
		};
		for (int j = 0; j < nv; j++) for (int i = 0; i < nu; i++)
		{
			const bvhvec3 a = P( i, j ), b = P( i + 1, j ), d = P( i, j + 1 ), e = P( i + 1, j + 1 );
			if (j > 0) v.push_back( bvhvec4( a, 0 ) ), v.push_back( bvhvec4( b, 0 ) ), v.push_back( bvhvec4( d, 0 ) );
			if (j < nv - 1) v.push_back( bvhvec4( b, 0 ) ), v.push_back( bvhvec4( e, 0 ) ), v.push_back( bvhvec4( d, 0 ) );
		}
	}
	return v;
}

// boxes on a grid, rotated by 'deg' about y: a scene autoOrient rotates
static std::vector<bvhvec4> City( const float deg, const int grid )
{
	std::vector<bvhvec4> v;
	const float c = cosf( deg * 0.0174532925f ), s = sinf( deg * 0.0174532925f );
	auto R = [&]( float x, float y, float z ) { return bvhvec4( c * x + s * z, y, -s * x + c * z, 0 ); };
	for (int i = 0; i < grid; i++) for (int j = 0; j < grid; j++)
	{
		const float x0 = i * 3.0f, z0 = j * 3.0f, x1 = x0 + 2, z1 = z0 + 2, h = 1 + 5 * Rand();
		const bvhvec4 p[8] = { R( x0, 0, z0 ), R( x1, 0, z0 ), R( x1, 0, z1 ), R( x0, 0, z1 ), R( x0, h, z0 ), R( x1, h, z0 ), R( x1, h, z1 ), R( x0, h, z1 ) };
		const int f[12][3] = { {0,2,1},{0,3,2},{4,5,6},{4,6,7},{0,1,5},{0,5,4},{1,2,6},{1,6,5},{2,3,7},{2,7,6},{3,0,4},{3,4,7} };
		for (int k = 0; k < 12; k++) for (int m = 0; m < 3; m++) v.push_back( p[f[k][m]] );
	}
	return v;
}

int main( int argc, char** argv )
{
	// the facing convention, exactly: N = cross( v1 - v0, v2 - v0 ) = +z faces a ray coming down from z = 1
	{
		const bvhvec4 tri[3] = { { 0, 0, 0, 0 }, { 1, 0, 0, 0 }, { 0, 1, 0, 0 } };
		BVH b; b.Build( tri, 1 );
		BVH4_CPU b4; b4.Build( tri, 1 );
		BVH8_CPU b8; b8.Build( tri, 1 );
		auto T = [&]( auto& bvh, const char* name )
		{
			Ray down( bvhvec3( 0.25f, 0.25f, 1 ), bvhvec3( 0, 0, -1 ), 1e30f, RAY_MASK_INTERSECT_ALL, 0, RAY_FLAG_CULL_BACK );
			Ray down2( bvhvec3( 0.25f, 0.25f, 1 ), bvhvec3( 0, 0, -1 ), 1e30f, RAY_MASK_INTERSECT_ALL, 0, RAY_FLAG_CULL_FRONT );
			Ray up( bvhvec3( 0.25f, 0.25f, -1 ), bvhvec3( 0, 0, 1 ), 1e30f, RAY_MASK_INTERSECT_ALL, 0, RAY_FLAG_CULL_BACK );
			Ray up2( bvhvec3( 0.25f, 0.25f, -1 ), bvhvec3( 0, 0, 1 ), 1e30f, RAY_MASK_INTERSECT_ALL, 0, RAY_FLAG_CULL_FRONT );
			const Ray upAny = up, up2Any = up2; // IsOccluded on rays that Intersect did not shorten
			bvh.Intersect( down ), bvh.Intersect( down2 ), bvh.Intersect( up ), bvh.Intersect( up2 );
			Check( down.hit.t == 1 && down2.hit.t == 1e30f && up.hit.t == 1e30f && up2.hit.t == 1, name, "facing: counterclockwise from the origin is front" );
			Check( !bvh.IsOccluded( upAny ) && bvh.IsOccluded( up2Any ), name, "facing, IsOccluded" );
		};
		T( b, "BVH" ), T( b4, "BVH4_CPU" ), T( b8, "BVH8_CPU" );
		Ray r( bvhvec3( 0 ), bvhvec3( 0, 0, 1 ), 1e30f, 0xffffffffu, 0, RAY_FLAG_CULL_BACK | RAY_FLAG_OPAQUE | 0x1234 );
		Check( r.mask == (0xffffu | RAY_FLAG_CULL_BACK | RAY_FLAG_OPAQUE), "Ray", "constructor: instance mask in 16 bits, flags above" );
		Ray r2( bvhvec3( 0 ), bvhvec3( 0, 0, 1 ), 1e30f, 0x12345678u );
		Check( r2.mask == 0x5678u, "Ray", "constructor without flags: as before" );
	}

	// TLAS: flag bits do not match an instance mask, and a BLAS hook sees the instance
	{
		const bvhvec4 tri[3] = { { 0, 0, 0, 0 }, { 1, 0, 0, 0 }, { 0, 1, 0, 0 } };
		BVH blas; blas.Build( tri, 1 );
		BVH8_CPU blas8; blas8.Build( tri, 1 );
		BLASInstance inst[2] = { BLASInstance( 0 ), BLASInstance( 1 ) };
		inst[1].transform[11] = 5; // the BVH8_CPU instance at z = 5
		BVHBase* list[2] = { &blas, &blas8 };
		BVH tlas; tlas.Build( inst, 2, list, 2 );
		Ray a( bvhvec3( 0.25f, 0.25f, 10 ), bvhvec3( 0, 0, -1 ) );
		tlas.Intersect( a );
		Check( a.hit.t == 5, "TLAS", "nearest instance without flags" );
		inst[1].mask = RAY_FLAG_CULL_BACK, tlas.Build( inst, 2, list, 2 ); // no instance-mask bit in the low 16
		Ray b( bvhvec3( 0.25f, 0.25f, 10 ), bvhvec3( 0, 0, -1 ), 1e30f, RAY_MASK_INTERSECT_ALL, 0, RAY_FLAG_CULL_BACK );
		tlas.Intersect( b );
		Check( b.hit.t == 10, "TLAS", "a flag bit does not select an instance" );
		inst[1].mask = RAY_MASK_INTERSECT_ALL, tlas.Build( inst, 2, list, 2 );
		Ray c( bvhvec3( 0.25f, 0.25f, 10 ), bvhvec3( 0, 0, -1 ), 1e30f, RAY_MASK_INTERSECT_ALL, 0, RAY_FLAG_CULL_FRONT );
		tlas.Intersect( c );
		Check( c.hit.t == 1e30f && !tlas.IsOccluded( c ), "TLAS", "flags reach the BLAS (front faces culled)" );
		static uint32_t seenInst;
		blas8.filter = []( const Ray& ray, const uint32_t, const float, const float, const float, void* ) { seenInst = ray.instIdx; return false; };
		seenInst = 0xffffffffu;
		Ray d( bvhvec3( 0.25f, 0.25f, 10 ), bvhvec3( 0, 0, -1 ) );
		tlas.Intersect( d );
		Check( d.hit.t == 10 && seenInst == (1u << impl::bvh_inst_shift<uint32_t>), "TLAS", "a BLAS hook rejects, and sees the instance" );
		blas8.filter = 0;
	}

	const char* fileName = "./testdata/cryteksponza.bin";
	for (int i = 1; i < argc; i++) if (!strcmp( argv[i], "-v" )) verbose = true; else fileName = argv[i];
	Scene s;
	if (!LoadScene( fileName, s.v )) { printf( "could not load %s\n", fileName ); return 1; }
	Prepare( s );
	printf( "scene: %s, %u triangles\n", fileName, s.tris() );
	const std::vector<Query> qs = MakeQueries( s, 600 );
	uint32_t skipped = 0;
	for (const Query& q : qs) skipped += q.ambiguous;
	printf( "%u of %zu rays skipped as ambiguous\n", skipped, qs.size() );
	{ BVH bvh; bvh.Build( s.v.data(), s.tris() ); RunFloat( "BVH", bvh, s, qs ); }
	{ BVH bvh; bvh.BuildHQ( s.v.data(), s.tris() ); RunFloat( "BVH, BuildHQ", bvh, s, qs ); }
	{
		std::vector<uint32_t> idx( s.v.size() );
		for (size_t i = 0; i < idx.size(); i++) idx[i] = (uint32_t)i;
		BVH bvh; bvh.Build( s.v.data(), idx.data(), s.tris() );
		RunFloat( "BVH, indexed", bvh, s, qs );
	}
	{ BVH4_CPU bvh; bvh.Build( s.v.data(), s.tris() ); RunFloat( "BVH4_CPU", bvh, s, qs ); }
	{ BVH4_CPU bvh; bvh.BuildHQ( s.v.data(), s.tris() ); RunFloat( "BVH4_CPU, BuildHQ", bvh, s, qs ); }
	{ BVH8_CPU bvh; bvh.Build( s.v.data(), s.tris() ); RunFloat( "BVH8_CPU", bvh, s, qs ); }
	{ BVH8_CPU bvh; bvh.BuildHQ( s.v.data(), s.tris() ); RunFloat( "BVH8_CPU, BuildHQ", bvh, s, qs ); }
#ifdef DOUBLE_PRECISION_SUPPORT
	{
		std::vector<bvhdbl3> dv( s.v.size() );
		for (size_t i = 0; i < s.v.size(); i++) dv[i] = bvhdbl3( s.v[i].x, s.v[i].y, s.v[i].z );
		{ BVH_Double bvh; bvh.Build( dv.data(), s.tris() ); RunDouble( "BVH_Double", bvh, s, qs ); }
		{ BVH4_Double bvh; bvh.Build( dv.data(), s.tris() ); RunDouble( "BVH4_Double", bvh, s, qs ); }
		{ impl::BVH8_CPU<double, uint64_t> bvh; bvh.Build( dv.data(), s.tris() ); RunDouble( "BVH8_CPU, double", bvh, s, qs ); }
	}
#endif

	// a closed mesh: culling sees each sphere from outside and from inside
	{
		Scene sp;
		sp.v = Spheres( 40 );
		Prepare( sp );
		const std::vector<Query> sq = MakeQueries( sp, 600 );
		{ BVH bvh; bvh.Build( sp.v.data(), sp.tris() ); RunFloat( "spheres, BVH", bvh, sp, sq ); }
		{ BVH4_CPU bvh; bvh.Build( sp.v.data(), sp.tris() ); RunFloat( "spheres, BVH4_CPU", bvh, sp, sq ); }
		{ BVH8_CPU bvh; bvh.Build( sp.v.data(), sp.tris() ); RunFloat( "spheres, BVH8_CPU", bvh, sp, sq ); }
	}

	// an oriented tree: the hook and the flags work on the rotated copy of the ray
	{
		Scene city;
		city.v = City( 30, 24 );
		Prepare( city );
		const std::vector<Query> cq = MakeQueries( city, 600 );
		BVH o;
		o.settings.autoOrient = true;
		o.Build( city.v.data(), city.tris() );
		Check( o.isOriented(), "oriented city", "the rotated city gets an oriented tree" );
		RunFloat( "oriented city, BVH", o, city, cq );
		BVH8_CPU o8;
		o8.settings.autoOrient = true;
		o8.Build( city.v.data(), city.tris() );
		if (o8.isOriented()) RunFloat( "oriented city, BVH8_CPU", o8, city, cq );
	}
	printf( "%d checks, %d failed: %s\n", checks, failures, failures ? "FAILED" : "all passed" );
	return failures ? 1 : 0;
}
