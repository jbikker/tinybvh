// BVH_DOBB against BVH: Build (plain, indexed, forceInternalAABB), ConvertFrom of an external MBVH<8> with
// leaves of 3 triangles, Save/Load (also into a built object), Refit, and small scenes.
// Usage: tiny_bvh_dobb_layout_test [scene] - default ./testdata/cryteksponza.bin.

#define _CRT_SECURE_NO_WARNINGS // fopen
#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <vector>
#include <string>
#include <filesystem>

using namespace tinybvh;

static int failures = 0;
static uint32_t seed = 0x1234567;
static float Rand() { seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5; return (seed >> 8) * (1.0f / 16777216.0f); }

// rays from random points around the box of the vertices, toward a random point in the box or, when
// 'aimed', inside a random triangle, clear of its edges
static std::vector<Ray> Rays( const std::vector<bvhvec4>& v, const uint32_t count, const bool aimed = false )
{
	bvhvec3 lo( BVH_FAR ), hi( -BVH_FAR );
	for (const bvhvec4& p : v) lo = tinybvh_min( lo, bvhvec3( p ) ), hi = tinybvh_max( hi, bvhvec3( p ) );
	const bvhvec3 e = hi - lo;
	const uint32_t tris = (uint32_t)v.size() / 3;
	std::vector<Ray> rays;
	for (uint32_t i = 0; i < count; i++)
	{
		const bvhvec3 O = lo - e * 0.2f + e * 1.4f * bvhvec3( Rand(), Rand(), Rand() );
		bvhvec3 P = lo + e * bvhvec3( Rand(), Rand(), Rand() );
		if (aimed)
		{
			const uint32_t t = (uint32_t)(Rand() * tris) % tris;
			const float a = 0.05f + 0.9f * Rand(), b = (0.95f - a) * Rand();
			P = bvhvec3( v[t * 3] ) * (1 - a - b) + bvhvec3( v[t * 3 + 1] ) * a + bvhvec3( v[t * 3 + 2] ) * b;
		}
		rays.push_back( Ray( O, tinybvh_normalize( P - O ) ) );
	}
	return rays;
}

// nearest and any hit against the reference: the same t, up to rounding; a flip only at a triangle edge
template <typename A, typename B> static void Compare( const char* label, const A& a, const B& b, const std::vector<Ray>& rays )
{
	int hits = 0, differ = 0, interior = 0, occl = 0;
	auto edge = []( const Ray& r ) { return r.hit.t < BVH_FAR && tinybvh_min( tinybvh_min( r.hit.u, r.hit.v ), 1 - r.hit.u - r.hit.v ) < 1e-3f; };
	for (const Ray& r : rays)
	{
		Ray ra = r, rb = r;
		a.Intersect( ra ), b.Intersect( rb );
		hits += ra.hit.t < BVH_FAR;
		if ((ra.hit.t < BVH_FAR) != (rb.hit.t < BVH_FAR) || fabsf( ra.hit.t - rb.hit.t ) > 1e-5f * ra.hit.t)
			differ++, interior += !edge( ra ) && !edge( rb );
		occl += a.IsOccluded( r ) != b.IsOccluded( r );
	}
	const bool ok = hits > 0 && interior == 0 && differ <= (int)rays.size() / 1000 && occl <= (int)rays.size() / 1000;
	printf( "%-40s %6d hits, %d differ (%d not at an edge), %d occlusion differ%s\n", label, hits, differ, interior, occl, ok ? "" : "  <-- FAIL" );
	if (!ok) failures++;
}

// the same hits, bit for bit
static void Identical( const char* label, const BVH_DOBB& a, const BVH_DOBB& b, const std::vector<Ray>& rays )
{
	int differ = 0;
	for (const Ray& r : rays)
	{
		Ray ra = r, rb = r;
		a.Intersect( ra ), b.Intersect( rb );
		differ += ra.hit.t != rb.hit.t || ra.hit.u != rb.hit.u || ra.hit.v != rb.hit.v || ra.hit.prim != rb.hit.prim || a.IsOccluded( r ) != b.IsOccluded( r );
	}
	printf( "%-40s %d differ%s\n", label, differ, differ ? "  <-- FAIL" : "" );
	if (differ) failures++;
}

static void Check( const bool ok, const char* what ) { printf( "%-40s %s\n", what, ok ? "ok" : "FAIL" ); if (!ok) failures++; }

int main( int argc, char** argv )
{
	const char* sceneFile = argc > 1 ? argv[1] : "./testdata/cryteksponza.bin";
	FILE* f = fopen( sceneFile, "rb" );
	uint32_t tris = 0;
	std::vector<bvhvec4> v;
	if (f && fread( &tris, 4, 1, f ) == 1 && tris > 0) { v.resize( (size_t)tris * 3 ); if (fread( v.data(), 48, tris, f ) != tris) v.clear(); }
	if (f) fclose( f );
	if (v.empty()) { printf( "could not read %s - FAILED\n", sceneFile ); return 1; }
	const std::vector<Ray> rays = Rays( v, 100000 );
	BVH ref;
	ref.Build( v.data(), tris );
	BVH_DOBB dobb;
	dobb.Build( v.data(), tris );
	Compare( "Build", ref, dobb, rays );
	{
		BVH_DOBB aabb;
		aabb.forceInternalAABB = true, aabb.Build( v.data(), tris );
		Compare( "Build, forceInternalAABB", ref, aabb, rays );
		std::vector<uint32_t> idx( (size_t)tris * 3 );
		for (uint32_t i = 0; i < tris * 3; i++) idx[i] = i;
		BVH_DOBB indexed;
		indexed.Build( v.data(), idx.data(), tris );
		Compare( "Build, indexed", ref, indexed, rays );
		MBVH<8> mbvh;
		mbvh.bvh.Build( v.data(), tris ), mbvh.bvh.SplitLeafs( 3 ), mbvh.leafPrimLimit = 3, mbvh.ConvertFrom( mbvh.bvh );
		BVH_DOBB converted;
		converted.ConvertFrom( mbvh );
		Compare( "ConvertFrom, MBVH<8> with 3 per leaf", ref, converted, rays );
	}
	// Save/Load: the file round-trips, also into an object that holds a tree; a wrong count is refused
	// the system temp folder: a checkout may have no cache/ folder (the lead's does not)
	const std::string path = (std::filesystem::temp_directory_path() / "tiny_bvh_dobb_layout_test.bin").string();
	const char* file = path.c_str();
	Check( dobb.Save( file ), "Save" );
	BVH_DOBB loaded, reloaded;
	reloaded.Build( v.data(), tris / 2 );
	const bool loadedOk = loaded.Load( file, tris ) && reloaded.Load( file, tris );
	Check( loadedOk, "Load" );
	Check( !BVH_DOBB().Load( file, tris + 1 ), "Load refuses a wrong triangle count" );
	if (loadedOk) // tracing an object whose Load failed would crash, not fail
		Identical( "Load, same hits", dobb, loaded, rays ),
		Identical( "Load into a built object, same hits", dobb, reloaded, rays );
	remove( file );
	// Refit to moved vertices, against a BVH built over them
	for (bvhvec4& p : v) p = bvhvec4( p.x * 1.1f + 0.3f, p.y * 0.9f - 0.2f, p.z + 0.05f * sinf( p.x ), p.w );
	dobb.Refit();
	BVH moved;
	moved.Build( v.data(), tris );
	Compare( "Refit", moved, dobb, Rays( v, 100000 ) );
	// small scenes: random triangles
	for (uint32_t n = 1; n <= 12; n++)
	{
		std::vector<bvhvec4> s;
		for (uint32_t i = 0; i < n; i++)
		{
			const bvhvec3 c( Rand() * 10, Rand() * 10, Rand() * 10 );
			for (int k = 0; k < 3; k++) s.push_back( bvhvec4( c.x + Rand(), c.y + Rand(), c.z + Rand(), 0 ) );
		}
		BVH sceneRef;
		sceneRef.Build( s.data(), n );
		BVH_DOBB d;
		d.Build( s.data(), n );
		char label[64];
		snprintf( label, sizeof( label ), "Build, %u random triangles", n );
		Compare( label, sceneRef, d, Rays( s, 5000, true ) );
	}
	// rays aimed at the vertices of one triangle: the boxes must not lose a hit the triangle test finds
	uint32_t aimedHits = 0, lost = 0;
	for (uint32_t scene = 0; scene < 200; scene++)
	{
		const bvhvec3 c = bvhvec3( Rand(), Rand(), Rand() ) * 10.0f + bvhvec3( (scene & 1) * 100.0f );
		bvhvec4 tri[3];
		for (int k = 0; k < 3; k++) tri[k] = bvhvec4( c.x + Rand() * 3, c.y + Rand() * 3, c.z + Rand() * 3, 0 );
		BVH_DOBB d;
		d.Build( tri, 1 );
		for (uint32_t i = 0; i < 500; i++)
		{
			const bvhvec3 O = c + bvhvec3( Rand(), Rand(), Rand() ) * 9.0f - bvhvec3( 3 );
			Ray ray( O, tinybvh_normalize( bvhvec3( tri[i % 3] ) - O ) ), triOnly = ray;
			d.IntersectDOBBTri( triOnly, 0 );
			d.Intersect( ray );
			aimedHits += triOnly.hit.t < BVH_FAR, lost += ray.hit.t > triOnly.hit.t;
		}
	}
	printf( "1 triangle, vertex-aimed: %u hits, %u lost\n", aimedHits, lost );
	Check( lost == 0, "1 triangle, no hits lost at box faces" );
	if (failures) printf( "%i tests FAILED\n", failures ); else printf( "all tests passed\n" );
	return failures ? 1 : 0;
}
