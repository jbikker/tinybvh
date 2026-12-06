// Validation of BVH::ClosestPoint.
//
// Each query is compared with brute force over all triangles in double precision, with a distance function that
// shares no code with the library (projection on the plane, else the nearest edge). Checked: the distance, that the
// reported primitive is at that distance, that the point from hit.u and hit.v lies on it at that distance, maxDist
// (just below and just above the true distance, inclusive), and that a miss leaves the hit record alone. Covered:
// Build, BuildHQ (spatial splits), presplitting, indexed vertices, BVH_Double, an oriented tree, points on and off
// the surface and outside the scene, and exact values on a flat scene.
//
// Usage: tiny_bvh_closest_test [scene] - default ./testdata/cryteksponza.bin.

#define _CRT_SECURE_NO_WARNINGS // fopen
#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace tinybvh;

static uint32_t seed = 0x1357bdf1;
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

struct Scene
{
	std::vector<bvhvec4> v;
	std::vector<D3> d;
	D3 lo, hi;
	double diag;
	uint32_t tris() const { return (uint32_t)(v.size() / 3); }
	void Prepare()
	{
		d.resize( v.size() );
		for (size_t i = 0; i < v.size(); i++) d[i] = { v[i].x, v[i].y, v[i].z };
		lo = hi = d[0];
		for (const D3& p : d)
			lo = { std::min( lo.x, p.x ), std::min( lo.y, p.y ), std::min( lo.z, p.z ) },
			hi = { std::max( hi.x, p.x ), std::max( hi.y, p.y ), std::max( hi.z, p.z ) };
		diag = Length( hi - lo );
	}
};

struct Query
{
	bvhvec3 p;
	double dist; // reference: the smallest distance to any triangle
};

static std::vector<Query> MakeQueries( const Scene& s, const int count )
{
	std::vector<Query> qs;
	const bvhvec3 lo( (float)s.lo.x, (float)s.lo.y, (float)s.lo.z ), ext = bvhvec3( (float)s.hi.x, (float)s.hi.y, (float)s.hi.z ) - lo;
	for (int i = 0; i < count; i++)
	{
		bvhvec3 p;
		if (i % 8 == 6) p = lo + bvhvec3( Rand() * ext.x, Rand() * ext.y, Rand() * ext.z ); // anywhere in the scene box
		else if (i % 8 == 7) p = lo + bvhvec3( Rand() * 3 - 1, Rand() * 3 - 1, Rand() * 3 - 1 ) * ext; // also outside it
		else
		{
			// near a surface point; every 4th exactly on a triangle (up to rounding)
			const uint32_t t = std::min( s.tris() - 1, (uint32_t)(Rand() * s.tris()) );
			float u = Rand(), v = Rand();
			if (u + v > 1) u = 1 - u, v = 1 - v;
			const bvhvec3 a = s.v[t * 3], b = s.v[t * 3 + 1], c = s.v[t * 3 + 2];
			const bvhvec3 dir = tinybvh_normalize( bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) );
			const float off = i % 4 == 0 ? 0 : (float)(s.diag * pow( 10.0, -5 + 4 * Rand() ));
			p = a + u * (b - a) + v * (c - a) + dir * off;
		}
		Query q;
		q.p = p;
		const D3 pd = { p.x, p.y, p.z };
		q.dist = 1e300;
		for (uint32_t k = 0; k < s.tris(); k++) q.dist = std::min( q.dist, PointTriDist( pd, s.d[k * 3], s.d[k * 3 + 1], s.d[k * 3 + 2] ) );
		qs.push_back( q );
	}
	return qs;
}

struct Tally { uint64_t queries = 0, distBad = 0, primBad = 0, pointBad = 0, uvBad = 0, maxBad = 0, untouchedBad = 0; double maxErr = 0; };

template <typename B, typename V3> static void Validate( const char* name, const B& bvh, const Scene& s, const std::vector<Query>& qs )
{
	using Hit = typename B::Intersection;
	Tally t;
	const double tol = 4e-6 * s.diag;
	for (const Query& q : qs)
	{
		t.queries++;
		const V3 p( q.p.x, q.p.y, q.p.z );
		const D3 pd = { q.p.x, q.p.y, q.p.z };
		const double tolQ = tol + 1e-5 * q.dist;
		Hit hit;
		const bool found = bvh.ClosestPoint( p, hit );
		if (!found) { t.distBad++; continue; }
		const double err = fabs( (double)hit.t - q.dist );
		t.maxErr = std::max( t.maxErr, err / s.diag );
		if (err > tolQ) t.distBad++;
		const uint64_t prim = (uint64_t)hit.prim;
		if (prim >= s.tris()) { t.primBad++; continue; }
		const D3& a = s.d[prim * 3], & b = s.d[prim * 3 + 1], & c = s.d[prim * 3 + 2];
		if (fabs( PointTriDist( pd, a, b, c ) - q.dist ) > tolQ) t.primBad++;
		const double u = (double)hit.u, v = (double)hit.v;
		if (u < -1e-6 || v < -1e-6 || u + v > 1 + 1e-6) t.uvBad++;
		const D3 x = a + (b - a) * u + (c - a) * v;
		if (fabs( Length( pd - x ) - q.dist ) > tolQ) t.pointBad++;
		// maxDist: a miss just below the true distance, the same distance just above it
		using F = decltype( hit.t );
		Hit h2;
		if (q.dist > 2 * tolQ && bvh.ClosestPoint( p, h2, (F)(q.dist - 2 * tolQ) )) t.maxBad++;
		if (!bvh.ClosestPoint( p, h2, (F)(q.dist + 2 * tolQ) ) || fabs( (double)h2.t - (double)hit.t ) > tolQ) t.maxBad++;
		// a miss leaves the record alone
		Hit h3;
		h3.t = 7, h3.u = 3, h3.v = 5, h3.prim = 11;
		if (q.dist > 4 * tolQ && (bvh.ClosestPoint( p, h3, (F)(q.dist * 0.5) ) ||h3.t != 7 || h3.u != 3 || h3.v != 5 || h3.prim != 11)) t.untouchedBad++;
	}
	char line[256];
	snprintf( line, sizeof( line ), "%s: %llu queries, largest error %.2g x diagonal", name, (unsigned long long)t.queries, t.maxErr );
	const bool ok = !t.distBad && !t.primBad && !t.pointBad && !t.uvBad && !t.maxBad && !t.untouchedBad;
	Check( ok, line );
	if (!ok) printf( "  distance %llu, primitive %llu, point %llu, barycentrics %llu, maxDist %llu, miss record %llu\n",
		(unsigned long long)t.distBad, (unsigned long long)t.primBad, (unsigned long long)t.pointBad, (unsigned long long)t.uvBad,
		(unsigned long long)t.maxBad, (unsigned long long)t.untouchedBad );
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
	const std::vector<Query> qs = MakeQueries( s, 400 );
	{
		BVH bvh;
		bvh.Build( s.v.data(), s.tris() );
		Validate<BVH, bvhvec3>( "Build", bvh, s, qs );
	}
	{
		BVH bvh;
		bvh.BuildHQ( s.v.data(), s.tris() );
		char name[128];
		snprintf( name, sizeof( name ), "BuildHQ (%u references)", bvh.idxCount );
		Validate<BVH, bvhvec3>( name, bvh, s, qs );
	}
	{
		BVH bvh;
		bvh.settings.usePresplitting = true;
		bvh.Build( s.v.data(), s.tris() );
		char name[128];
		snprintf( name, sizeof( name ), "Build with presplitting (%u fragments)", bvh.idxCount );
		Validate<BVH, bvhvec3>( name, bvh, s, qs );
	}
	{
		std::vector<uint32_t> idx( s.v.size() );
		for (size_t i = 0; i < idx.size(); i++) idx[i] = (uint32_t)i;
		BVH bvh;
		bvh.Build( s.v.data(), idx.data(), s.tris() );
		Validate<BVH, bvhvec3>( "Build, indexed", bvh, s, qs );
	}
	{
		std::vector<bvhdbl3> dv( s.v.size() );
		for (size_t i = 0; i < s.v.size(); i++) dv[i] = bvhdbl3( s.v[i].x, s.v[i].y, s.v[i].z );
		BVH_Double bvh;
		bvh.Build( dv.data(), s.tris() );
		Validate<BVH_Double, bvhdbl3>( "BVH_Double", bvh, s, qs );
	}

	// an oriented tree: world space queries
	{
		Scene city;
		city.v = City( 30, 24 );
		city.Prepare();
		const std::vector<Query> cq = MakeQueries( city, 300 );
		BVH o;
		o.settings.autoOrient = true;
		o.Build( city.v.data(), city.tris() );
		Check( o.isOriented(), "the rotated city gets an oriented tree" );
		Validate<BVH, bvhvec3>( "oriented city", o, city, cq );
		BVH h;
		h.settings.autoOrient = true;
		h.BuildHQ( city.v.data(), city.tris() );
		Validate<BVH, bvhvec3>( "oriented city, BuildHQ", h, city, cq );
	}

	// long slivers (50-100 units long, 0.01-0.3 wide): Ericson's products of dots cancel there (ruben-013)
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
		const std::vector<Query> sq = MakeQueries( sl, 300 );
		BVH bvh;
		bvh.Build( sl.v.data(), sl.tris() );
		Validate<BVH, bvhvec3>( "long slivers", bvh, sl, sq );
		// the case fastcpu found: a sliver 73 units long; the start is 0.868 r from it (double precision)
		const bvhvec4 t[3] = { { -38.3607063f, 11.2867556f, -17.1190681f, 0 }, { 34.8746796f, 11.2867556f, -17.1210518f, 0 }, { 34.9970856f, 11.4077549f, -17.2434177f, 0 } };
		BVH one;
		one.Build( t, 1 );
		const bvhvec3 p( 9.14636421f, 11.3362293f, -17.1086464f );
		BVH::Intersection h;
		const D3 pd = { p.x, p.y, p.z }, a = { t[0].x, t[0].y, t[0].z }, b = { t[1].x, t[1].y, t[1].z }, c = { t[2].x, t[2].y, t[2].z };
		const double ref = PointTriDist( pd, a, b, c );
		Check( one.ClosestPoint( p, h ) && fabs( h.t - ref ) < 1e-5, "73-unit sliver: ClosestPoint distance" );
		Check( one.OverlapSphere( p, 0.05f ) && one.OverlapCapsule( p, p + bvhvec3( 0, 0, 0.2f ), 0.05f ), "73-unit sliver: the sphere and capsule touch" );
	}

	// exact values on a flat floor (y = 0); values are exact in binary
	{
		std::vector<bvhvec4> f = { { 0, 0, 0, 0 }, { 1, 0, 0, 0 }, { 1, 0, 1, 0 }, { 0, 0, 0, 0 }, { 1, 0, 1, 0 }, { 0, 0, 1, 0 } };
		BVH floor;
		floor.Build( f.data(), 2 );
		BVH::Intersection hit;
		bool ok = floor.ClosestPoint( bvhvec3( 0.75f, 0.5f, 0.25f ), hit ) && hit.t == 0.5f && hit.prim == 0;
		ok = ok && hit.u == 0.5f && hit.v == 0.25f; // (0.75, 0, 0.25) = v0 + 0.5 (v1 - v0) + 0.25 (v2 - v0)
		Check( ok, "point above the floor: distance and barycentrics" );
		Check( floor.ClosestPoint( bvhvec3( 0.75f, 0.5f, 0.25f ), hit, 0.5f ) && !floor.ClosestPoint( bvhvec3( 0.75f, 0.5f, 0.25f ), hit, 0.4999f ), "maxDist is inclusive" );
		Check( floor.ClosestPoint( bvhvec3( 0.25f, 0, 0.75f ), hit ) && hit.t == 0 && hit.prim == 1, "point on the floor: distance 0" );
		Check( floor.ClosestPoint( bvhvec3( -0.75f, 1, 0 ), hit ) && hit.t == 1.25f && hit.u == 0 && hit.v == 0, "nearest to a corner vertex" );
		Check( floor.ClosestPoint( bvhvec3( 2, 0, 0.5f ), hit ) && hit.t == 1 && hit.prim == 0 && hit.u + hit.v == 1, "nearest to an edge" );
		Check( !floor.ClosestPoint( bvhvec3( 0.5f, 1, 0.5f ), hit, -1 ), "negative maxDist: nothing" );
		Check( floor.ClosestPoint( bvhvec3( 0.5f, 1e7f, 0.5f ), hit ) && fabsf( hit.t - 1e7f ) <= 1, "a point far away, default maxDist" );
		Check( floor.ClosestPoint( bvhvec3( 0.5f, 1, 0.5f ), hit, BVH_FAR ) && hit.t == 1, "maxDist BVH_FAR" );
	}
	printf( "%s\n", failures ? "FAILED" : "all passed" );
	return failures ? 1 : 0;
}
