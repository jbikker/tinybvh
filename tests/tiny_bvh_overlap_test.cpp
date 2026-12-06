// Validation of BVH::OverlapSphere, OverlapAABB and OverlapCapsule.
//
// Each listing is compared with brute force over all triangles, in double precision and with tests that share
// no code with the library: spheres by the distance to the triangle, capsules by that distance minimized over
// the segment (golden section search), boxes by clipping the triangle to the box. A triangle within a small
// tolerance of the boundary may go either way; those are counted. Covered: Build, BuildHQ (spatial splits),
// presplitting, indexed vertices, an oriented tree, BVH_Double, capacities below the count, the bool forms and
// the old names, exact touching on a flat scene, and degenerate shapes.
//
// Usage: tiny_bvh_overlap_test [scene] - default ./testdata/cryteksponza.bin.

#define _CRT_SECURE_NO_WARNINGS // fopen
#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace tinybvh;

static uint32_t seed = 0x2468ace1;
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
static double Get( const D3& a, const int i ) { return i == 0 ? a.x : i == 1 ? a.y : a.z; }

static double PointSegDist( const D3& p, const D3& a, const D3& b )
{
	const D3 ab = b - a;
	const double l = Dot( ab, ab ), t = l > 0 ? std::min( 1.0, std::max( 0.0, Dot( p - a, ab ) / l ) ) : 0;
	const D3 d = p - (a + ab * t);
	return sqrt( Dot( d, d ) );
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

// distance to a convex set along a segment is convex in the segment parameter: golden section search
static double SegTriDist( const D3& p0, const D3& p1, const D3& a, const D3& b, const D3& c )
{
	const D3 d = p1 - p0;
	auto f = [&]( double s ) { return PointTriDist( p0 + d * s, a, b, c ); };
	const double g = 0.5 * (sqrt( 5.0 ) - 1);
	double lo = 0, hi = 1, x1 = hi - g * (hi - lo), x2 = lo + g * (hi - lo), f1 = f( x1 ), f2 = f( x2 );
	double best = std::min( std::min( f( 0 ), f( 1 ) ), std::min( f1, f2 ) );
	for (int i = 0; i < 60; i++)
	{
		if (f1 < f2) hi = x2, x2 = x1, f2 = f1, x1 = hi - g * (hi - lo), f1 = f( x1 );
		else lo = x1, x1 = x2, f1 = f2, x2 = lo + g * (hi - lo), f2 = f( x2 );
		best = std::min( best, std::min( f1, f2 ) );
	}
	return best;
}

// whether the triangle keeps a point after clipping to the box (Sutherland-Hodgman, inclusive)
static bool BoxTri( const D3& bmin, const D3& bmax, const D3& a, const D3& b, const D3& c )
{
	std::vector<D3> poly = { a, b, c }, next;
	for (int axis = 0; axis < 3; axis++) for (int side = 0; side < 2; side++)
	{
		const double plane = side ? Get( bmax, axis ) : Get( bmin, axis );
		auto inside = [&]( const D3& p ) { return side ? Get( p, axis ) <= plane : Get( p, axis ) >= plane; };
		next.clear();
		for (size_t i = 0; i < poly.size(); i++)
		{
			const D3& p = poly[i], & q = poly[(i + 1) % poly.size()];
			const bool pin = inside( p ), qin = inside( q );
			if (pin) next.push_back( p );
			if (pin != qin) { const double t = (plane - Get( p, axis )) / (Get( q, axis ) - Get( p, axis )); next.push_back( p + (q - p) * t ); }
		}
		poly.swap( next );
		if (poly.empty()) return false;
	}
	return true;
}

struct Scene
{
	std::vector<bvhvec4> v;
	std::vector<D3> d;
	std::vector<D3> tmin, tmax; // triangle boxes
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
		diag = sqrt( Dot( hi - lo, hi - lo ) );
	}
};

enum Shape { SPHERE, BOX, CAPSULE };
struct Query
{
	Shape shape;
	bvhvec3 p0, p1; // sphere: center; box: bmin, bmax; capsule: segment
	float r;
	std::vector<uint32_t> must, may; // reference: sorted; 'may' within the tolerance of the boundary
};

// brute force: every triangle whose box comes within the tolerance of the query's box
static void Reference( const Scene& s, Query& q, const double tol )
{
	const D3 p0 = { q.p0.x, q.p0.y, q.p0.z }, p1 = { q.p1.x, q.p1.y, q.p1.z };
	const double r = q.r, tolR = tol + 1e-5 * r;
	D3 qmin, qmax;
	if (q.shape == BOX) qmin = p0, qmax = p1; else
		qmin = { std::min( p0.x, p1.x ) - r, std::min( p0.y, p1.y ) - r, std::min( p0.z, p1.z ) - r },
		qmax = { std::max( p0.x, p1.x ) + r, std::max( p0.y, p1.y ) + r, std::max( p0.z, p1.z ) + r };
	const D3 g = { tolR, tolR, tolR };
	const D3 gmin = qmin - g, gmax = qmax + g;
	q.must.clear(), q.may.clear();
	for (uint32_t i = 0; i < s.tris(); i++)
	{
		const D3& tn = s.tmin[i], & tx = s.tmax[i];
		if (tn.x > gmax.x || tx.x < gmin.x || tn.y > gmax.y || tx.y < gmin.y || tn.z > gmax.z || tx.z < gmin.z) continue;
		const D3& a = s.d[i * 3], & b = s.d[i * 3 + 1], & c = s.d[i * 3 + 2];
		bool in, out;
		if (q.shape == BOX)
		{
			const D3 sh = { std::min( tol, 0.5 * (qmax.x - qmin.x) ), std::min( tol, 0.5 * (qmax.y - qmin.y) ), std::min( tol, 0.5 * (qmax.z - qmin.z) ) };
			in = BoxTri( qmin + sh, qmax - sh, a, b, c ) && sh.x == tol && sh.y == tol && sh.z == tol;
			out = !BoxTri( qmin - D3{ tol, tol, tol }, qmax + D3{ tol, tol, tol }, a, b, c );
		}
		else
		{
			const double dist = q.shape == SPHERE ? PointTriDist( p0, a, b, c ) : SegTriDist( p0, p1, a, b, c );
			in = dist <= r - tolR, out = dist > r + tolR;
		}
		if (in) q.must.push_back( i ); else if (!out) q.may.push_back( i );
	}
}

static float LogRand( const double diag, const float lo, const float hi ) { return (float)(diag * pow( 10.0, lo + (hi - lo) * Rand() )); }

static std::vector<Query> MakeQueries( const Scene& s, const int perShape )
{
	std::vector<Query> qs;
	const bvhvec3 lo( (float)s.lo.x, (float)s.lo.y, (float)s.lo.z ), ext = bvhvec3( (float)s.hi.x, (float)s.hi.y, (float)s.hi.z ) - lo;
	for (int shape = 0; shape < 3; shape++) for (int i = 0; i < perShape; i++)
	{
		Query q;
		q.shape = (Shape)shape;
		const float size = LogRand( s.diag, -4, -1.5f );
		bvhvec3 c;
		if (i % 4 == 3) c = lo + bvhvec3( Rand() * ext.x, Rand() * ext.y, Rand() * ext.z ); else
		{
			// near a surface point
			const uint32_t t = std::min( s.tris() - 1, (uint32_t)(Rand() * s.tris()) );
			float u = Rand(), v = Rand();
			if (u + v > 1) u = 1 - u, v = 1 - v;
			const bvhvec3 a = s.v[t * 3], b = s.v[t * 3 + 1], cc = s.v[t * 3 + 2];
			const bvhvec3 dir = tinybvh_normalize( bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) );
			c = a + u * (b - a) + v * (cc - a) + dir * (size * 1.5f * Rand());
		}
		q.p0 = q.p1 = c, q.r = size;
		if (shape == BOX)
		{
			bvhvec3 h( LogRand( s.diag, -4, -1.5f ), LogRand( s.diag, -4, -1.5f ), LogRand( s.diag, -4, -1.5f ) );
			if (i % 13 == 5) h.y = 0; // a flat box
			if (i % 29 == 7) h = bvhvec3( 0 ); // a point
			q.p0 = c - h, q.p1 = c + h, q.r = 0;
		}
		if (shape == CAPSULE && i % 19 != 4) // else a point segment
		{
			bvhvec3 dir = tinybvh_normalize( bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) );
			if (i % 7 == 2) dir = bvhvec3( 0, 1, 0 ); // axis aligned: the slab test's fallback
			q.p1 = c + dir * LogRand( s.diag, -4, -1.5f );
		}
		qs.push_back( q );
	}
	return qs;
}

struct Tally { uint64_t queries = 0, results = 0, borderline = 0, missed = 0, wrong = 0, dupes = 0, boolMismatch = 0, aliasMismatch = 0, capacityBad = 0; };

template <typename B, typename V3, typename Idx> static Idx Run( const B& bvh, const Query& q, Idx* out, const Idx cap )
{
	const V3 p0( q.p0.x, q.p0.y, q.p0.z ), p1( q.p1.x, q.p1.y, q.p1.z );
	if (q.shape == SPHERE) return bvh.OverlapSphere( p0, q.r, out, cap );
	if (q.shape == BOX) return bvh.OverlapAABB( p0, p1, out, cap );
	return bvh.OverlapCapsule( p0, p1, q.r, out, cap );
}

template <typename B, typename V3> static bool RunBool( const B& bvh, const Query& q, const bool alias )
{
	const V3 p0( q.p0.x, q.p0.y, q.p0.z ), p1( q.p1.x, q.p1.y, q.p1.z );
	if (q.shape == SPHERE) return alias ? bvh.IntersectSphere( p0, q.r ) : bvh.OverlapSphere( p0, q.r );
	if (q.shape == BOX) return bvh.OverlapAABB( p0, p1 );
	return alias ? bvh.IntersectCapsule( p0, p1, q.r ) : bvh.OverlapCapsule( p0, p1, q.r );
}

// all queries on one tree; 'unique': the tree references each triangle once, so counts are exact at any capacity
template <typename B, typename V3, typename Idx> static void Validate( const char* name, const B& bvh, const std::vector<Query>& qs, const bool unique )
{
	Tally t;
	std::vector<Idx> buf, part, big;
	for (const Query& q : qs)
	{
		t.queries++;
		const Idx n = Run<B, V3, Idx>( bvh, q, (Idx*)0, 0 );
		buf.assign( (size_t)n + 1, (Idx)~0 );
		const Idx m = Run<B, V3, Idx>( bvh, q, buf.data(), n );
		if (m > n || buf[n] != (Idx)~0 || (unique && m != n)) t.capacityBad++;
		std::vector<Idx> got( buf.begin(), buf.begin() + std::min( m, n ) );
		std::sort( got.begin(), got.end() );
		t.dupes += got.size() - (size_t)(std::unique( got.begin(), got.end() ) - got.begin());
		got.erase( std::unique( got.begin(), got.end() ), got.end() );
		t.results += got.size(), t.borderline += q.may.size();
		for (const uint32_t i : q.must) if (!std::binary_search( got.begin(), got.end(), (Idx)i )) t.missed++;
		for (const Idx i : got) if (!std::binary_search( q.must.begin(), q.must.end(), (uint32_t)i ) && !std::binary_search( q.may.begin(), q.may.end(), (uint32_t)i )) t.wrong++;
		// spare capacity: a tree with duplicates may sort in it (radix sort); the same list
		big.assign( (size_t)n * 2 + 300, (Idx)~0 );
		const Idx mb = Run<B, V3, Idx>( bvh, q, big.data(), (Idx)big.size() );
		std::vector<Idx> gotBig( big.begin(), big.begin() + std::min( mb, (Idx)big.size() ) );
		std::sort( gotBig.begin(), gotBig.end() );
		if (gotBig != got) t.capacityBad++;
		const bool any = RunBool<B, V3>( bvh, q, false );
		if (any != (m > 0)) t.boolMismatch++;
		if (q.shape != BOX && RunBool<B, V3>( bvh, q, true ) != any) t.aliasMismatch++;
		if (m > 1)
		{
			// a capacity below the count: the first entries are valid results, the count is the total (or an upper bound)
			const Idx cap = m / 2;
			part.assign( (size_t)cap + 1, (Idx)~0 );
			const Idx k = Run<B, V3, Idx>( bvh, q, part.data(), cap );
			if (k < m || (unique && k != m) || part[cap] != (Idx)~0) t.capacityBad++;
			for (Idx j = 0; j < cap; j++) if (!std::binary_search( got.begin(), got.end(), part[j] )) t.capacityBad++;
		}
	}
	char line[256];
	snprintf( line, sizeof( line ), "%s: %llu queries, %llu results, %llu borderline", name, (unsigned long long)t.queries,
		(unsigned long long)t.results, (unsigned long long)t.borderline );
	Check( t.missed == 0 && t.wrong == 0 && t.dupes == 0 && t.boolMismatch == 0 && t.aliasMismatch == 0 && t.capacityBad == 0, line );
	if (t.missed || t.wrong || t.dupes || t.boolMismatch || t.aliasMismatch || t.capacityBad)
		printf( "  missed %llu, wrong %llu, duplicates %llu, bool mismatches %llu, alias mismatches %llu, capacity errors %llu\n",
			(unsigned long long)t.missed, (unsigned long long)t.wrong, (unsigned long long)t.dupes, (unsigned long long)t.boolMismatch,
			(unsigned long long)t.aliasMismatch, (unsigned long long)t.capacityBad );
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
	std::vector<Query> qs = MakeQueries( s, 400 );
	for (Query& q : qs) Reference( s, q, tol );

	// float trees over the same triangles
	{
		BVH bvh;
		bvh.Build( s.v.data(), s.tris() );
		Validate<BVH, bvhvec3, uint32_t>( "Build", bvh, qs, true );
		const bvhvec3 lo( (float)s.lo.x - 1, (float)s.lo.y - 1, (float)s.lo.z - 1 ), hi( (float)s.hi.x + 1, (float)s.hi.y + 1, (float)s.hi.z + 1 );
		Check( bvh.OverlapAABB( lo, hi, 0, 0 ) == s.tris(), "Build: a box around the scene counts every triangle" );
	}
	{
		BVH bvh;
		bvh.BuildHQ( s.v.data(), s.tris() );
		char name[128];
		snprintf( name, sizeof( name ), "BuildHQ (%u references)", bvh.idxCount );
		Check( bvh.idxCount > s.tris(), "BuildHQ references some triangles twice" );
		Validate<BVH, bvhvec3, uint32_t>( name, bvh, qs, false );
		// every triangle: without room the count includes the second references, with room each is listed once
		const bvhvec3 lo( (float)s.lo.x - 1, (float)s.lo.y - 1, (float)s.lo.z - 1 ), hi( (float)s.hi.x + 1, (float)s.hi.y + 1, (float)s.hi.z + 1 );
		std::vector<uint32_t> all( bvh.idxCount );
		const uint32_t raw = bvh.OverlapAABB( lo, hi, 0, 0 ), listed = bvh.OverlapAABB( lo, hi, all.data(), bvh.idxCount );
		bool exact = listed == s.tris();
		for (uint32_t i = 0; exact && i < listed; i++) exact = all[i] == i;
		Check( raw == bvh.idxCount && exact, "BuildHQ: a box around the scene lists every triangle once" );
	}
	{
		BVH bvh;
		bvh.settings.usePresplitting = true;
		bvh.Build( s.v.data(), s.tris() );
		char name[128];
		snprintf( name, sizeof( name ), "Build with presplitting (%u fragments)", bvh.idxCount );
		Validate<BVH, bvhvec3, uint32_t>( name, bvh, qs, !(bvh.idxCount != s.tris() || !bvh.isRefittable()) );
	}
	{
		std::vector<uint32_t> idx( s.v.size() );
		for (size_t i = 0; i < idx.size(); i++) idx[i] = (uint32_t)i;
		BVH bvh;
		bvh.Build( s.v.data(), idx.data(), s.tris() );
		Validate<BVH, bvhvec3, uint32_t>( "Build, indexed", bvh, qs, true );
	}
	{
		std::vector<bvhdbl3> dv( s.v.size() );
		for (size_t i = 0; i < s.v.size(); i++) dv[i] = bvhdbl3( s.v[i].x, s.v[i].y, s.v[i].z );
		BVH_Double bvh;
		bvh.Build( dv.data(), s.tris() );
		Validate<BVH_Double, bvhdbl3, uint64_t>( "BVH_Double", bvh, qs, true );
	}

	// an oriented tree: world space queries
	{
		Scene city;
		city.v = City( 30, 24 );
		city.Prepare();
		std::vector<Query> cq = MakeQueries( city, 300 );
		for (Query& q : cq) Reference( city, q, 4e-6 * city.diag );
		BVH o;
		o.settings.autoOrient = true;
		o.Build( city.v.data(), city.tris() );
		Check( o.isOriented(), "the rotated city gets an oriented tree" );
		Validate<BVH, bvhvec3, uint32_t>( "oriented city", o, cq, true );
		BVH h;
		h.settings.autoOrient = true;
		h.BuildHQ( city.v.data(), city.tris() );
		Validate<BVH, bvhvec3, uint32_t>( "oriented city, BuildHQ", h, cq, h.idxCount == city.tris() && h.isRefittable() );
	}

	// long slivers (50-100 units long, 0.01-0.3 wide): the point-triangle distance used to cancel there (ruben-013)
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
		std::vector<Query> sq = MakeQueries( sl, 300 );
		for (Query& q : sq) Reference( sl, q, 4e-6 * sl.diag );
		BVH bvh;
		bvh.Build( sl.v.data(), sl.tris() );
		Validate<BVH, bvhvec3, uint32_t>( "long slivers", bvh, sq, true );
	}

	// exact touching on a flat floor (y = 0): its leaves are flat boxes; values are exact in binary
	{
		std::vector<bvhvec4> f = { { 0, 0, 0, 0 }, { 1, 0, 0, 0 }, { 1, 0, 1, 0 }, { 0, 0, 0, 0 }, { 1, 0, 1, 0 }, { 0, 0, 1, 0 } };
		BVH floor;
		floor.Build( f.data(), 2 );
		uint32_t out[4];
		Check( floor.OverlapSphere( bvhvec3( 0.5f, 0.5f, 0.5f ), 0.5f ) && floor.OverlapSphere( bvhvec3( 0.5f, 0.5f, 0.5f ), 0.5f, out, 4 ) == 2, "sphere resting on the floor touches" );
		Check( !floor.OverlapSphere( bvhvec3( 0.5f, 0.5f, 0.5f ), 0.4999f ), "sphere just above the floor misses" );
		Check( floor.OverlapSphere( bvhvec3( -0.75f, 1, 0 ), 1.25f ) && !floor.OverlapSphere( bvhvec3( -0.75f, 1, 0 ), 1.2499f ), "sphere touching a corner vertex" );
		Check( floor.OverlapSphere( bvhvec3( 1, 0, 1 ), 0 ), "a point on a vertex touches" );
		Check( floor.OverlapAABB( bvhvec3( 0.25f, 0, 0.25f ), bvhvec3( 0.5f, 1, 0.5f ) ), "box resting on the floor touches" );
		Check( floor.OverlapAABB( bvhvec3( 0.25f, -1, 0.25f ), bvhvec3( 0.5f, 0, 0.5f ) ), "box under the floor touches" );
		Check( !floor.OverlapAABB( bvhvec3( 0.25f, -1, 0.25f ), bvhvec3( 0.5f, -1.0f / 1048576, 0.5f ) ), "box just under the floor misses" );
		Check( floor.OverlapAABB( bvhvec3( 1, -1, 1 ), bvhvec3( 2, 1, 2 ) ), "box touching a corner vertex" );
		Check( floor.OverlapAABB( bvhvec3( 0.75f, -1, 0.25f ), bvhvec3( 2, 1, 0.25f ) ), "zero-depth box on the floor touches" );
		Check( floor.OverlapCapsule( bvhvec3( 0.25f, 0.5f, 0.25f ), bvhvec3( 0.75f, 0.5f, 0.75f ), 0.5f ), "capsule resting on the floor touches" );
		Check( !floor.OverlapCapsule( bvhvec3( 0.25f, 0.5f, 0.25f ), bvhvec3( 0.75f, 0.5f, 0.75f ), 0.4999f ), "capsule just above the floor misses" );
		Check( floor.OverlapCapsule( bvhvec3( 0.5f, 1, 0.5f ), bvhvec3( 0.5f, 0, 0.5f ), 0 ), "segment ending on the floor touches" );
		Check( floor.OverlapCapsule( bvhvec3( 0.5f, 1, 0.5f ), bvhvec3( 0.5f, -1, 0.5f ), 0 ), "segment through the floor touches" );
		Check( !floor.OverlapSphere( bvhvec3( 0.5f, 0, 0.5f ), -1 ) && !floor.OverlapCapsule( bvhvec3( 0.5f, 0, 0.5f ), bvhvec3( 0.5f, 1, 0.5f ), -1 ), "negative radius: nothing" );
		Check( !floor.OverlapAABB( bvhvec3( 0.5f, 1, 0.5f ), bvhvec3( 0.25f, -1, 0.75f ) ) && floor.OverlapAABB( bvhvec3( 0.5f, 1, 0.5f ), bvhvec3( 0.25f, -1, 0.75f ), out, 4 ) == 0, "inverted box: nothing" );
		Check( floor.OverlapAABB( bvhvec3( -1 ), bvhvec3( 2 ), 0, 0 ) == 2, "count without an array" );
	}
	printf( "%s\n", failures ? "FAILED" : "all passed" );
	return failures ? 1 : 0;
}
