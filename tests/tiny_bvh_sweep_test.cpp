// Validation of BVH::SweepSphere.
//
// The reference is a brute force in double precision that shares no code with the library: the distance from the
// moving center to a triangle is convex in time, so golden section search finds its minimum and bisection its first
// root. Contact times are ill-conditioned for grazing paths, so the checks are in distance space, with a tolerance
// of 4e-6 of the scene diagonal: at the reported t the sphere touches the reported triangle, the point from u and v
// is that triangle's nearest point to the center, and before t no triangle came closer than r. Also: a miss when
// the reference has no contact, an untouched hit record on a miss, the reach (ray.hit.t), a direction that is not
// unit length, a sweep that starts touching (t = 0), no motion, and r = 0 against Intersect. Trees: Build, BuildHQ
// (spatial splits), presplitting, indexed, BVH_Double, an oriented tree; exact values on a flat scene.
//
// Usage: tiny_bvh_sweep_test [scene] - default ./testdata/cryteksponza.bin.

#define _CRT_SECURE_NO_WARNINGS // fopen
#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace tinybvh;

static uint32_t seed = 0x5eed1234;
static float Rand() { seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5; return (seed >> 8) * (1.0f / 16777216.0f); }
static int failures = 0;
static void Check( const bool ok, const char* what ) { printf( "%-64s %s\n", what, ok ? "ok" : "FAILED" ); if (!ok) failures++; }

// reference geometry in double precision, own code
struct D3 { double x, y, z; };
static D3 operator+( const D3& a, const D3& b ) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
static D3 operator-( const D3& a, const D3& b ) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
static D3 operator*( const D3& a, const double s ) { return { a.x * s, a.y * s, a.z * s }; }
static double Dot( const D3& a, const D3& b ) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static D3 Cross( const D3& a, const D3& b ) { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }
static double Length( const D3& a ) { return sqrt( Dot( a, a ) ); }
static double Get( const D3& a, const int i ) { return i == 0 ? a.x : i == 1 ? a.y : a.z; }

static double PointSegDist( const D3& p, const D3& a, const D3& b )
{
	const D3 ab = b - a;
	const double l = Dot( ab, ab ), t = l > 0 ? std::min( 1.0, std::max( 0.0, Dot( p - a, ab ) / l ) ) : 0;
	return Length( p - (a + ab * t) );
}

static double PointTriDist( const D3& p, const D3& a, const D3& b, const D3& c )
{
	const D3 n = Cross( b - a, c - a );
	const double nn = Dot( n, n );
	if (nn > 0)
	{
		const D3 q = p - n * (Dot( n, p - a ) / nn); // projection on the plane
		if (Dot( Cross( b - a, q - a ), n ) >= 0 && Dot( Cross( c - b, q - b ), n ) >= 0 && Dot( Cross( a - c, q - c ), n ) >= 0)
			return fabs( Dot( n, p - a ) ) / sqrt( nn );
	}
	return std::min( PointSegDist( p, a, b ), std::min( PointSegDist( p, b, c ), PointSegDist( p, c, a ) ) );
}

// the smallest distance to the triangle over s in [lo, hi] of the center O + s dir (convex in s: golden section)
static double MinDist( const D3& O, const D3& dir, const double lo0, const double hi0, const D3& a, const D3& b, const D3& c, double* at = 0 )
{
	auto f = [&]( double s ) { return PointTriDist( O + dir * s, a, b, c ); };
	const double g = 0.5 * (sqrt( 5.0 ) - 1);
	double lo = lo0, hi = hi0, x1 = hi - g * (hi - lo), x2 = lo + g * (hi - lo), f1 = f( x1 ), f2 = f( x2 );
	double best = f( lo0 ), bestAt = lo0;
	const double fh = f( hi0 );
	if (fh < best) best = fh, bestAt = hi0;
	for (int i = 0; i < 80; i++)
	{
		if (f1 < f2) hi = x2, x2 = x1, f2 = f1, x1 = hi - g * (hi - lo), f1 = f( x1 );
		else lo = x1, x1 = x2, f1 = f2, x2 = lo + g * (hi - lo), f2 = f( x2 );
		if (f1 < best) best = f1, bestAt = x1;
		if (f2 < best) best = f2, bestAt = x2;
	}
	if (at) *at = bestAt;
	return best;
}

// the first s in [0, L] where the distance reaches r, or -1
static double FirstContact( const D3& O, const D3& dir, const double L, const double r, const D3& a, const D3& b, const D3& c )
{
	if (PointTriDist( O, a, b, c ) <= r) return 0;
	double at;
	if (MinDist( O, dir, 0, L, a, b, c, &at ) > r) return -1;
	double lo = 0, hi = at; // decreasing on [0, at]
	for (int i = 0; i < 100; i++) { const double m = 0.5 * (lo + hi); if (PointTriDist( O + dir * m, a, b, c ) > r) lo = m; else hi = m; }
	return hi;
}

struct Scene
{
	std::vector<bvhvec4> v;
	std::vector<D3> d, tmin, tmax;
	D3 lo, hi;
	double diag;
	uint32_t tris() const { return (uint32_t)(v.size() / 3); }
	void Prepare()
	{
		d.resize( v.size() ), tmin.resize( tris() ), tmax.resize( tris() );
		for (size_t i = 0; i < v.size(); i++) d[i] = { v[i].x, v[i].y, v[i].z };
		lo = hi = d[0];
		for (uint32_t i = 0; i < tris(); i++)
		{
			const D3& a = d[i * 3], & b = d[i * 3 + 1], & c = d[i * 3 + 2];
			tmin[i] = { std::min( a.x, std::min( b.x, c.x ) ), std::min( a.y, std::min( b.y, c.y ) ), std::min( a.z, std::min( b.z, c.z ) ) };
			tmax[i] = { std::max( a.x, std::max( b.x, c.x ) ), std::max( a.y, std::max( b.y, c.y ) ), std::max( a.z, std::max( b.z, c.z ) ) };
			lo = { std::min( lo.x, tmin[i].x ), std::min( lo.y, tmin[i].y ), std::min( lo.z, tmin[i].z ) };
			hi = { std::max( hi.x, tmax[i].x ), std::max( hi.y, tmax[i].y ), std::max( hi.z, tmax[i].z ) };
		}
		diag = Length( hi - lo );
	}
};

struct Query
{
	bvhvec3 O, D; // D: the full sweep, not unit length
	float r;
	std::vector<uint32_t> cand; // triangles whose box grown by r + tolerance the swept path enters
	double first; // reference first contact as a fraction of D (-1: none), and whether it is borderline
	bool borderline;
};

static void Reference( const Scene& s, Query& q, const double tol )
{
	const D3 O = { q.O.x, q.O.y, q.O.z }, Dv = { q.D.x, q.D.y, q.D.z };
	const double L = Length( Dv ), g = q.r + tol;
	const D3 dir = Dv * (1 / L);
	q.cand.clear();
	for (uint32_t i = 0; i < s.tris(); i++)
	{
		double t0 = 0, t1 = L;
		bool hit = true;
		for (int k = 0; k < 3 && hit; k++)
		{
			const double o = Get( O, k ), dk = Get( dir, k ), lo = Get( s.tmin[i], k ) - g, hi = Get( s.tmax[i], k ) + g;
			if (fabs( dk ) < 1e-300) { hit = o >= lo && o <= hi; continue; }
			double a = (lo - o) / dk, b = (hi - o) / dk;
			if (a > b) std::swap( a, b );
			t0 = std::max( t0, a ), t1 = std::min( t1, b ), hit = t0 <= t1;
		}
		if (hit) q.cand.push_back( i );
	}
	double best = -1, closest = 1e300;
	for (const uint32_t i : q.cand)
	{
		const D3& a = s.d[i * 3], & b = s.d[i * 3 + 1], & c = s.d[i * 3 + 2];
		const double t = FirstContact( O, dir, L, q.r, a, b, c );
		if (t >= 0 && (best < 0 || t < best)) best = t;
		closest = std::min( closest, MinDist( O, dir, 0, L, a, b, c ) );
	}
	q.first = best < 0 ? -1 : best / L;
	q.borderline = fabs( closest - q.r ) <= tol; // the path passes within the tolerance of touching
}

static float LogRand( const double diag, const float lo, const float hi ) { return (float)(diag * pow( 10.0, lo + (hi - lo) * Rand() )); }

static std::vector<Query> MakeQueries( const Scene& s, const int count, const double tol )
{
	std::vector<Query> qs;
	for (int i = 0; i < count; i++)
	{
		Query q;
		q.r = LogRand( s.diag, -4, -1.7f );
		const uint32_t t = std::min( s.tris() - 1, (uint32_t)(Rand() * s.tris()) );
		float u = Rand(), v = Rand();
		if (u + v > 1) u = 1 - u, v = 1 - v;
		const bvhvec3 a = s.v[t * 3], b = s.v[t * 3 + 1], c = s.v[t * 3 + 2];
		// start off a surface point, mostly along the triangle's normal: a fifth of them within r (touching at the start)
		bvhvec3 N = tinybvh_cross( b - a, c - a );
		N = tinybvh_dot( N, N ) > 0 ? tinybvh_normalize( N ) : bvhvec3( 0, 1, 0 );
		const bvhvec3 off = tinybvh_normalize( N * (Rand() < 0.5f ? -1.0f : 1.0f) + bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) * 0.6f );
		const float dist = i % 5 == 0 ? q.r * 0.8f * Rand() : q.r * (1.5f + 8 * Rand());
		q.O = a + u * (b - a) + v * (c - a) + off * dist;
		bvhvec3 dir = tinybvh_normalize( bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) );
		if (i % 3 == 1) dir = tinybvh_normalize( dir * 0.5f - off ); // toward the surface it started from
		if (i % 11 == 3) dir = bvhvec3( 0, -1, 0 ); // axis aligned: the slab test's fallback
		q.D = dir * LogRand( s.diag, -3.5f, -1.5f );
		Reference( s, q, tol );
		qs.push_back( q );
	}
	return qs;
}

struct Tally { uint64_t queries = 0, contacts = 0, borderline = 0, starts = 0, missed = 0, wrong = 0, late = 0, early = 0, primBad = 0, pointBad = 0, untouchedBad = 0, scaleBad = 0, reachBad = 0; double maxDt = 0; };

template <typename B> static void Validate( const char* name, const B& bvh, const Scene& s, const std::vector<Query>& qs, const double tol )
{
	using R = typename B::Ray;
	using V3 = decltype( R().O );
	using F = decltype( R().hit.t );
	Tally t;
	for (const Query& q : qs)
	{
		t.queries++;
		const V3 O( q.O.x, q.O.y, q.O.z ), Dv( q.D.x, q.D.y, q.D.z );
		R ray( O, Dv, 1 );
		ray.hit.u = 3, ray.hit.v = 5, ray.hit.prim = 11;
		const bool hit = bvh.SweepSphere( ray, (F)q.r );
		const D3 Od = { q.O.x, q.O.y, q.O.z }, Dd = { q.D.x, q.D.y, q.D.z };
		const double L = Length( Dd );
		const D3 dir = Dd * (1 / L);
		if (q.borderline) t.borderline++;
		if (q.first >= 0) t.contacts++;
		if (q.first == 0) t.starts++;
		if (!hit)
		{
			if (ray.hit.t != 1 || ray.hit.u != 3 || ray.hit.v != 5 || ray.hit.prim != 11) t.untouchedBad++;
			if (q.first >= 0 && !q.borderline) t.missed++;
			continue;
		}
		if (q.first < 0 && !q.borderline) { t.wrong++; continue; }
		const double tl = (double)ray.hit.t, sl = tl * L; // distance along the path
		if (q.first >= 0) t.maxDt = std::max( t.maxDt, fabs( tl - q.first ) * L / s.diag );
		// no triangle closer than r - tol before the contact; the reported one touches at it
		bool late = false;
		if (tl > 0) for (const uint32_t i : q.cand) if (MinDist( Od, dir, 0, sl, s.d[i * 3], s.d[i * 3 + 1], s.d[i * 3 + 2] ) < q.r - tol) late = true;
		if (late) t.late++;
		const uint64_t prim = (uint64_t)ray.hit.prim;
		if (prim >= s.tris()) { t.primBad++; continue; }
		const D3& a = s.d[prim * 3], & b = s.d[prim * 3 + 1], & c = s.d[prim * 3 + 2];
		const D3 C = Od + dir * sl;
		const double dc = PointTriDist( C, a, b, c );
		if (dc > q.r + tol || (tl > 0 && dc < q.r - tol)) t.early++;
		const double u = (double)ray.hit.u, v = (double)ray.hit.v;
		const D3 x = a + (b - a) * u + (c - a) * v;
		if (u < -1e-6 || v < -1e-6 || u + v > 1 + 1e-6 || fabs( Length( C - x ) - dc ) > tol) t.pointBad++;
		// a direction of three times the length: the same contact at a third of t
		R r3( O, Dv * (F)3, 1 );
		if (!bvh.SweepSphere( r3, (F)q.r ) || fabs( (double)r3.hit.t * 3 - tl ) * L > tol) t.scaleBad++;
		// a reach just short of the contact: no contact, unless it is at the start
		if (tl > 0 && sl > 2 * tol)
		{
			R rr( O, Dv, (F)(tl - 2 * tol / L) );
			if (bvh.SweepSphere( rr, (F)q.r )) t.reachBad++;
		}
	}
	char line[256];
	snprintf( line, sizeof( line ), "%s: %llu sweeps, %llu contacts (%llu at the start), %llu borderline", name, (unsigned long long)t.queries,
		(unsigned long long)t.contacts, (unsigned long long)t.starts, (unsigned long long)t.borderline );
	const bool ok = !t.missed && !t.wrong && !t.late && !t.early && !t.primBad && !t.pointBad && !t.untouchedBad && !t.scaleBad && !t.reachBad;
	Check( ok, line );
	printf( "  largest |t - reference| %.2g x diagonal\n", t.maxDt );
	if (!ok) printf( "  missed %llu, wrong %llu, late %llu, early %llu, primitive %llu, point %llu, miss record %llu, scale %llu, reach %llu\n",
		(unsigned long long)t.missed, (unsigned long long)t.wrong, (unsigned long long)t.late, (unsigned long long)t.early, (unsigned long long)t.primBad,
		(unsigned long long)t.pointBad, (unsigned long long)t.untouchedBad, (unsigned long long)t.scaleBad, (unsigned long long)t.reachBad );
}

// r = 0 is a ray: the same t as Intersect wherever Intersect hits (within the tolerance), no contact where it misses
template <typename B> static void AgainstIntersect( const char* name, const B& bvh, const Scene& s, const double tol )
{
	using R = typename B::Ray;
	using V3 = decltype( R().O );
	int bad = 0, hits = 0;
	for (int i = 0; i < 2000; i++)
	{
		const bvhvec3 lo( (float)s.lo.x, (float)s.lo.y, (float)s.lo.z ), ext = bvhvec3( (float)s.hi.x, (float)s.hi.y, (float)s.hi.z ) - lo;
		const bvhvec3 o = lo + bvhvec3( Rand() * ext.x, Rand() * ext.y, Rand() * ext.z );
		const bvhvec3 d = tinybvh_normalize( bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) );
		R a( V3( o.x, o.y, o.z ), V3( d.x, d.y, d.z ) ), b = a;
		bvh.Intersect( a );
		const bool sw = bvh.SweepSphere( b, 0 );
		const bool ih = a.hit.t < 1e29;
		hits += ih;
		if (ih != sw || (ih && fabs( (double)a.hit.t - (double)b.hit.t ) > tol)) bad++;
	}
	char line[256];
	snprintf( line, sizeof( line ), "%s: r = 0 equals Intersect on 2000 rays (%d hits)", name, hits );
	Check( bad == 0, line );
	if (bad) printf( "  %d differ\n", bad );
}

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

// boxes on a grid, rotated by 'deg' about y: a scene autoOrient rotates
static std::vector<bvhvec4> City( const float deg, const int grid )
{
	std::vector<bvhvec4> v;
	const float c = cosf( deg * 3.14159265f / 180 ), s = sinf( deg * 3.14159265f / 180 );
	auto put = [&]( float x, float y, float z ) { v.push_back( bvhvec4( c * x - s * z, y, s * x + c * z, 0 ) ); };
	for (int i = 0; i < grid; i++) for (int j = 0; j < grid; j++)
	{
		const float x0 = i * 3.0f, z0 = j * 3.0f, x1 = x0 + 2, z1 = z0 + 2, h = 1 + Rand() * 6;
		const float p[8][3] = { { x0, 0, z0 }, { x1, 0, z0 }, { x1, 0, z1 }, { x0, 0, z1 }, { x0, h, z0 }, { x1, h, z0 }, { x1, h, z1 }, { x0, h, z1 } };
		const int f[12][3] = { { 0, 1, 5 }, { 0, 5, 4 }, { 1, 2, 6 }, { 1, 6, 5 }, { 2, 3, 7 }, { 2, 7, 6 }, { 3, 0, 4 }, { 3, 4, 7 }, { 4, 5, 6 }, { 4, 6, 7 }, { 0, 2, 1 }, { 0, 3, 2 } };
		for (const auto& t : f) for (int k = 0; k < 3; k++) put( p[t[k]][0], p[t[k]][1], p[t[k]][2] );
	}
	return v;
}

int main( int argc, char** argv )
{
	const char* fileName = argc > 1 ? argv[1] : "./testdata/cryteksponza.bin";
	Scene s;
	if (!LoadScene( fileName, s.v )) { printf( "could not load %s\n", fileName ); return 1; }
	s.Prepare();
	printf( "scene: %s, %u triangles\n", fileName, s.tris() );
	const double tol = 4e-6 * s.diag;
	const std::vector<Query> qs = MakeQueries( s, 400, tol );
	{
		BVH bvh;
		bvh.Build( s.v.data(), s.tris() );
		Validate( "Build", bvh, s, qs, tol );
		AgainstIntersect( "Build", bvh, s, tol );
	}
	{
		BVH bvh;
		bvh.BuildHQ( s.v.data(), s.tris() );
		char name[128];
		snprintf( name, sizeof( name ), "BuildHQ (%u references)", bvh.idxCount );
		Validate( name, bvh, s, qs, tol );
	}
	{
		BVH bvh;
		bvh.settings.usePresplitting = true;
		bvh.Build( s.v.data(), s.tris() );
		char name[128];
		snprintf( name, sizeof( name ), "Build with presplitting (%u fragments)", bvh.idxCount );
		Validate( name, bvh, s, qs, tol );
	}
	{
		std::vector<uint32_t> idx( s.v.size() );
		for (size_t i = 0; i < idx.size(); i++) idx[i] = (uint32_t)i;
		BVH bvh;
		bvh.Build( s.v.data(), idx.data(), s.tris() );
		Validate( "Build, indexed", bvh, s, qs, tol );
	}
	{
		std::vector<bvhdbl3> dv( s.v.size() );
		for (size_t i = 0; i < s.v.size(); i++) dv[i] = bvhdbl3( s.v[i].x, s.v[i].y, s.v[i].z );
		BVH_Double bvh;
		bvh.Build( dv.data(), s.tris() );
		Validate( "BVH_Double", bvh, s, qs, tol );
		AgainstIntersect( "BVH_Double", bvh, s, tol );
	}

	// an oriented tree: world space sweeps
	{
		Scene city;
		city.v = City( 30, 24 );
		city.Prepare();
		const double ctol = 4e-6 * city.diag;
		const std::vector<Query> cq = MakeQueries( city, 300, ctol );
		BVH o;
		o.settings.autoOrient = true;
		o.Build( city.v.data(), city.tris() );
		Check( o.isOriented(), "the rotated city gets an oriented tree" );
		Validate( "oriented city", o, city, cq, ctol );
		AgainstIntersect( "oriented city", o, city, ctol );
		BVH h;
		h.settings.autoOrient = true;
		h.BuildHQ( city.v.data(), city.tris() );
		Validate( "oriented city, BuildHQ", h, city, cq, ctol );
	}

	// long slivers (50-100 units long, 0.01-0.3 wide): the start test and the contact point there (ruben-013)
	{
		Scene sl;
		for (int i = 0; i < 3000; i++)
		{
			const bvhvec3 c( Rand() * 200 - 100, Rand() * 200 - 100, Rand() * 200 - 100 );
			const bvhvec3 dir = tinybvh_normalize( bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) ), side = tinybvh_normalize( tinybvh_cross( dir, bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) ) );
			const float len = 50 + 50 * Rand(), wid = 0.01f + 0.29f * Rand();
			const bvhvec3 a = c - dir * (len * 0.5f), b = c + dir * (len * 0.5f), e = b + side * wid;
			sl.v.push_back( bvhvec4( a.x, a.y, a.z, 0 ) ), sl.v.push_back( bvhvec4( b.x, b.y, b.z, 0 ) ), sl.v.push_back( bvhvec4( e.x, e.y, e.z, 0 ) );
		}
		sl.Prepare();
		const double stol = 4e-6 * sl.diag;
		const std::vector<Query> sq = MakeQueries( sl, 300, stol );
		BVH bvh;
		bvh.Build( sl.v.data(), sl.tris() );
		Validate( "long slivers", bvh, sl, sq, stol );
		// the case fastcpu found: the sphere starts 0.868 r from a 73-unit sliver
		const bvhvec4 t[3] = { { -38.3607063f, 11.2867556f, -17.1190681f, 0 }, { 34.8746796f, 11.2867556f, -17.1210518f, 0 }, { 34.9970856f, 11.4077549f, -17.2434177f, 0 } };
		BVH one;
		one.Build( t, 1 );
		Ray ray( bvhvec3( 9.14636421f, 11.3362293f, -17.1086464f ), bvhvec3( -0.331094921f, -0.281444281f, 0.900647163f ), 0.2f );
		Check( one.SweepSphere( ray, 0.05f ) && ray.hit.t == 0, "73-unit sliver: touching at the start" );
	}

	// exact values on a flat floor (y = 0); values are exact in binary
	{
		std::vector<bvhvec4> f = { { 0, 0, 0, 0 }, { 1, 0, 0, 0 }, { 1, 0, 1, 0 }, { 0, 0, 0, 0 }, { 1, 0, 1, 0 }, { 0, 0, 1, 0 } };
		BVH floor;
		floor.Build( f.data(), 2 );
		Ray ray( bvhvec3( 0.75f, 2, 0.25f ), bvhvec3( 0, -4, 0 ) );
		bool ok = floor.SweepSphere( ray, 0.5f ) && ray.hit.t == 0.375f && ray.hit.prim == 0 && ray.hit.u == 0.5f && ray.hit.v == 0.25f;
		Check( ok, "falling onto the floor: t, primitive, barycentrics" );
		Ray r2( bvhvec3( 0.75f, 2, 0.25f ), bvhvec3( 0, -4, 0 ), 0.375f );
		Check( !floor.SweepSphere( r2, 0.5f ), "reach exactly at the contact: none (as Intersect)" );
		Ray r3( bvhvec3( 0.25f, 0.25f, 0.75f ), bvhvec3( 1, 0, 0 ) );
		Check( floor.SweepSphere( r3, 0.3f ) && r3.hit.t == 0 && r3.hit.prim == 1, "touching at the start: t = 0" );
		Ray r4( bvhvec3( -2, 0, 0.5f ), bvhvec3( 1, 0, 0 ) );
		Check( floor.SweepSphere( r4, 0.25f ) && r4.hit.t == 1.75f && r4.hit.u == 0 && r4.hit.v == 0.5f, "sliding in the plane onto an edge" );
		Ray r5( bvhvec3( 0.5f, 0.5f, 0.5f ), bvhvec3( 0.1f, 0, 0.1f ) );
		Check( floor.SweepSphere( r5, 0.5f ) && r5.hit.t == 0, "resting on the floor: touching at the start" );
		Ray r6( bvhvec3( -1, 0.5f, -1 ), bvhvec3( -1, 0, 0 ) );
		Check( !floor.SweepSphere( r6, 0.4999f ), "moving away above the floor: none" );
		Ray r7( bvhvec3( 0.5f, 0.3f, 0.5f ), bvhvec3( 0, 0, 0 ) ), r7b = r7;
		Check( floor.SweepSphere( r7, 0.3f ) && r7.hit.t == 0 && !floor.SweepSphere( r7b, 0.29f ), "no motion: touching or not" );
		Ray r8( bvhvec3( 0.75f, 1, 0.25f ), bvhvec3( 0, -1, 0 ) );
		Check( floor.SweepSphere( r8, 0 ) && r8.hit.t == 1 && r8.hit.prim == 0, "r = 0: a ray onto the floor" );
		Ray r10( bvhvec3( 0.75f, -2, 0.25f ), bvhvec3( 0, 4, 0 ) );
		Check( floor.SweepSphere( r10, 0.5f ) && r10.hit.t == 0.375f, "rising onto the floor from below" );
		Ray r9( bvhvec3( 0.5f, 1, 0.5f ), bvhvec3( 0, -1, 0 ) );
		Check( !floor.SweepSphere( r9, -1 ), "negative radius: nothing" );
	}
	printf( "%s\n", failures ? "FAILED" : "all passed" );
	return failures ? 1 : 0;
}
