// BVH8_CWBVH::sharedVertices against the default layout of the same tree: hits equal bit for bit on the CPU (Intersect,
// IsOccluded, and after Save and Load) and on the GPU (kernels/traverse.cl with CWBVH_SHARED_VERTS against the default
// kernel), with no more triangle data, and much less where vertices are shared. Meshes: an indexed grid, the same grid
// as a soup, random triangles (nothing shared), and a BuildHQ build (split references). The GPU part is skipped when no
// OpenCL device is found; an optional argument picks the vendor ("AMD", "NVIDIA", "Intel").

#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#define SKIP_MESSAGEBOXA
#define TINY_OCL_IMPLEMENTATION
#include "tiny_ocl.h"
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <vector>

using namespace tinybvh;

static int failures = 0;
static uint32_t seed = 0x1357bdf;
static float Rand() { seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5; return (seed >> 8) * (1.0f / 16777216.0f); }
static void Check( const bool ok, const char* what ) { printf( "%-64s %s\n", what, ok ? "ok" : "FAIL" ); if (!ok) failures++; }
static uint32_t AsUint( const float f ) { uint32_t u; memcpy( &u, &f, 4 ); return u; }

struct Mesh { const char* name; std::vector<bvhvec4> verts; std::vector<uint32_t> idx; uint32_t tris = 0; bool hq = false; };

// a bumpy n x n grid over [-1,1] in x and z, two triangles per cell; indexed, or as a soup of the same triangles
static Mesh Grid( const char* name, const uint32_t n, const bool indexed, const bool hq )
{
	Mesh m;
	m.name = name, m.hq = hq;
	std::vector<bvhvec4> v;
	for (uint32_t z = 0; z <= n; z++) for (uint32_t x = 0; x <= n; x++)
	{
		const float fx = x * 2.0f / n - 1, fz = z * 2.0f / n - 1;
		v.push_back( bvhvec4( fx, 0.15f * sinf( 7 * fx ) * cosf( 5 * fz ) + 0.02f * Rand(), fz, 0 ) );
	}
	std::vector<uint32_t> idx;
	for (uint32_t z = 0; z < n; z++) for (uint32_t x = 0; x < n; x++)
	{
		const uint32_t a = z * (n + 1) + x, b = a + 1, c = a + n + 1, d = c + 1;
		const uint32_t t[6] = { a, c, b, b, c, d };
		idx.insert( idx.end(), t, t + 6 );
	}
	m.tris = (uint32_t)idx.size() / 3;
	if (indexed) m.verts = v, m.idx = idx;
	else for (const uint32_t i : idx) m.verts.push_back( v[i] );
	return m;
}

// random small triangles in [-1,1]^3: no vertex is shared
static Mesh Soup( const char* name, const uint32_t count )
{
	Mesh m;
	m.name = name, m.tris = count;
	for (uint32_t i = 0; i < count; i++)
	{
		const bvhvec3 p( Rand() * 2 - 1, Rand() * 2 - 1, Rand() * 2 - 1 );
		for (int k = 0; k < 3; k++) m.verts.push_back( bvhvec4( p + bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) * 0.1f, 0 ) );
	}
	return m;
}

static void Build( BVH8_CWBVH& cw, const Mesh& m, const bool shared )
{
	cw.sharedVertices = shared;
	if (m.idx.empty()) { if (m.hq) cw.BuildHQ( m.verts.data(), m.tris ); else cw.Build( m.verts.data(), m.tris ); }
	else { if (m.hq) cw.BuildHQ( m.verts.data(), m.idx.data(), m.tris ); else cw.Build( m.verts.data(), m.idx.data(), m.tris ); }
}

// rays from a sphere of radius 3 towards random points in the scene's box, a quarter of them grazing the grid plane
static std::vector<Ray> Rays( const uint32_t count )
{
	std::vector<Ray> r;
	for (uint32_t i = 0; i < count; i++)
	{
		const bvhvec3 o = tinybvh_normalize( bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) + bvhvec3( 1e-3f ) ) * 3.0f;
		const bvhvec3 O = i % 4 ? o : bvhvec3( o.x, 0.05f, o.z ), T( Rand() * 2 - 1, (Rand() * 2 - 1) * (i % 4 ? 1.0f : 0.1f), Rand() * 2 - 1 );
		r.push_back( Ray( O, tinybvh_normalize( T - O ) ) );
	}
	return r;
}

// hits of two trees over the same rays, field by field, bit for bit
static uint32_t Differ( const BVH8_CWBVH& a, const BVH8_CWBVH& b, const std::vector<Ray>& rays, uint32_t& hits, uint32_t& occDiff )
{
	uint32_t d = 0;
	hits = occDiff = 0;
	for (const Ray& r : rays)
	{
		Ray ra = r, rb = r;
		a.Intersect( ra ), b.Intersect( rb );
		hits += ra.hit.t < BVH_FAR;
		d += AsUint( ra.hit.t ) != AsUint( rb.hit.t ) || AsUint( ra.hit.u ) != AsUint( rb.hit.u ) || AsUint( ra.hit.v ) != AsUint( rb.hit.v ) || ra.hit.prim != rb.hit.prim;
		occDiff += a.IsOccluded( r ) != b.IsOccluded( r );
	}
	return d;
}

static Buffer* Upload( const void* data, const size_t bytes )
{
	Buffer* b = new Buffer( (uint32_t)bytes, (void*)data );
	b->CopyToDevice();
	return b;
}

int main( int argc, char** argv )
{
	setvbuf( stdout, 0, _IONBF, 0 ); // in order with tiny_ocl's messages on stderr
	const Mesh meshes[] = { Grid( "indexed grid", 96, true, false ), Grid( "grid soup", 96, false, false ), Soup( "random triangles", 20000 ),
		Grid( "indexed grid, BuildHQ", 96, true, true ) };
	const std::vector<Ray> rays = Rays( 16384 ); // a multiple of the kernels' work-group size
	// CPU: the default layout against sharedVertices
	for (const Mesh& m : meshes)
	{
		BVH8_CWBVH a, b;
		Build( a, m, false ), Build( b, m, true );
		uint32_t hits, occDiff;
		const uint32_t d = Differ( a, b, rays, hits, occDiff );
		printf( "  %s: %u tris, triangle data %u -> %u blocks (%.3fx), %u of %u rays hit\n", m.name, m.tris, a.usedTriBlocks, b.usedTriBlocks,
			(double)b.usedTriBlocks / a.usedTriBlocks, hits, (uint32_t)rays.size() );
		char what[128];
		snprintf( what, sizeof( what ), "%s: Intersect bit for bit (%u differ)", m.name, d );
		Check( d == 0 && hits > rays.size() / 10, what );
		snprintf( what, sizeof( what ), "%s: IsOccluded (%u differ)", m.name, occDiff );
		Check( occDiff == 0, what );
		snprintf( what, sizeof( what ), "%s: no more triangle data, nodes the same size", m.name );
		Check( b.usedTriBlocks <= a.usedTriBlocks && b.usedBlocks == a.usedBlocks, what );
		if (!m.idx.empty() || strstr( m.name, "soup" ))
		{
			snprintf( what, sizeof( what ), "%s: shared vertices below 0.6x of the triangle data", m.name );
			Check( b.usedTriBlocks * 10 < a.usedTriBlocks * 6, what );
		}
	}
	// Optimize collapses with the settings Build used: collapsing its binary tree once more changes nothing
	for (const Mesh& m : meshes)
	{
		BVH8_CWBVH a, b;
		Build( a, m, false ), Build( b, m, false );
		b.Optimize( 5 );
		const std::vector<bvhvec4> nodes( b.bvh8Data, b.bvh8Data + b.usedBlocks );
		b.CollapseOwnBVH();
		const bool same = nodes.size() == b.usedBlocks && memcmp( nodes.data(), b.bvh8Data, nodes.size() * 16 ) == 0;
		uint32_t bad = 0;
		for (const Ray& r : rays)
		{
			Ray ra = r, rb = r;
			a.Intersect( ra ), b.Intersect( rb );
			bad += fabsf( ra.hit.t - rb.hit.t ) > 1e-4f * ra.hit.t;
		}
		char what[128];
		snprintf( what, sizeof( what ), "%s: Optimize keeps the collapse settings (%u hits differ)", m.name, bad );
		Check( same && bad == 0, what );
	}
	// Save and Load keep the layout
	{
		BVH8_CWBVH a, b, c;
		Build( a, meshes[0], false ), Build( b, meshes[0], true );
		const char* file = "tiny_bvh_cwbvh_shared_test.bin";
		const bool saved = b.Save( file ), loaded = saved && c.Load( file, meshes[0].tris );
		remove( file );
		uint32_t hits, occDiff, d = ~0u;
		if (loaded) d = Differ( a, c, rays, hits, occDiff );
		Check( loaded && c.sharedVertices && d == 0 && occDiff == 0, "Save and Load: the loaded tree gives the same hits" );
	}
	// GPU: traverse.cl with and without CWBVH_SHARED_VERTS
	const char* vendor = argc > 1 ? argv[1] : 0;
	if (!Kernel::InitCL( vendor ))
	{
		printf( "no OpenCL device - GPU part skipped\n" );
		printf( failures ? "%d tests FAILED\n" : "all tests passed\n", failures );
		return failures ? 1 : 0;
	}
	const uint32_t R = (uint32_t)rays.size();
	std::vector<bvhvec4> packed( R * 2 );
	for (uint32_t i = 0; i < R; i++) packed[i * 2] = bvhvec4( rays[i].O, BVH_FAR ), packed[i * 2 + 1] = bvhvec4( rays[i].D, 0 );
	Buffer* rayBuf = Upload( packed.data(), packed.size() * 16 );
	Kernel* nearest[2], * any[2];
	for (int s = 0; s < 2; s++)
	{
		const char* defines = s ? "#define CWBVH_SHARED_VERTS\n" : "";
		nearest[s] = new Kernel( "kernels/traverse.cl", "batch_cwbvh_packed", defines );
		any[s] = new Kernel( "kernels/traverse.cl", "batch_cwbvh_any_packed", defines );
	}
	for (const Mesh& m : meshes)
	{
		std::vector<bvhvec4> hit[2];
		std::vector<uint32_t> occ[2];
		std::vector<Ray> cpu = rays;
		for (int s = 0; s < 2; s++)
		{
			BVH8_CWBVH cw;
			Build( cw, m, s == 1 );
			if (s == 0) for (Ray& r : cpu) cw.Intersect( r );
			Buffer* nodes = Upload( cw.bvh8Data, (size_t)cw.usedBlocks * 16 ), * tris = Upload( cw.bvh8Tris, (size_t)cw.usedTriBlocks * 16 );
			hit[s].resize( R ), occ[s].resize( R );
			Buffer* hitBuf = new Buffer( R * 16, hit[s].data() ), * occBuf = new Buffer( R * 4, occ[s].data() );
			nearest[s]->SetArguments( nodes->CWBVHNodes(), tris, rayBuf, hitBuf );
			nearest[s]->Run( R, 64 ), hitBuf->CopyFromDevice();
			any[s]->SetArguments( nodes->CWBVHNodes(), tris, rayBuf, occBuf );
			any[s]->Run( R, 64 ), occBuf->CopyFromDevice();
			delete nodes, delete tris, delete hitBuf, delete occBuf;
		}
		uint32_t dNear = 0, dAny = 0, missDiff = 0, primDiff = 0;
		for (uint32_t i = 0; i < R; i++)
		{
			dNear += memcmp( &hit[0][i], &hit[1][i], 16 ) != 0, dAny += (occ[0][i] != 0) != (occ[1][i] != 0);
			const bool g = hit[0][i].x < BVH_FAR, c = cpu[i].hit.t < BVH_FAR;
			missDiff += g != c, primDiff += g && c && AsUint( hit[0][i].w ) != cpu[i].hit.prim;
		}
		printf( "  %s on the GPU: default kernel vs Intersect: hit/miss differ %u, prim differ %u\n", m.name, missDiff, primDiff );
		char what[128];
		snprintf( what, sizeof( what ), "%s: GPU nearest bit for bit (%u differ)", m.name, dNear );
		Check( dNear == 0 && missDiff * 200 <= R, what );
		snprintf( what, sizeof( what ), "%s: GPU any hit (%u differ)", m.name, dAny );
		Check( dAny == 0, what );
	}
	for (int s = 0; s < 2; s++) delete nearest[s], delete any[s];
	delete rayBuf;
	printf( failures ? "%d tests FAILED\n" : "all tests passed\n", failures );
	return failures ? 1 : 0;
}
