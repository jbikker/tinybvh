// BVH_Displaced on the GPU (kernels/traverse_displaced.cl, batch_displaced and batch_displaced_any, on the zero tree's data
// and GPUOptions()) against BVH_Displaced::Intersect / IsOccluded on the CPU: primary rays and shadow rays on three
// scenes, a 16 x 16 grid with a 4096 x 4096 height map, a two-triangle grid (a base tree that is one leaf) and a
// sphere; each with baked heights where Build bakes them, and with heights from the map (a build with bakeLimit 0), with
// the default compact child boxes (displacementSettings.compactBoxes) and on the grid and the sphere also with
// exactBoxes; the affine slab (displacementSettings.slab) as SLAB_AUTO picks it (on for the grids, off for the
// spheres) and forced the other way on one build each; the 8-bit records (compactBoxes false) on the grid and the
// sphere, with and without the slab. The
// kernel tests the CPU's micro-triangles in the GPU's floats, so the hits are the CPU's up to float rounding. Limits:
// at most 2 in 10,000 primary rays a hit on one side only, 1 in 10,000 shadow rays occluded on one side only, and the
// relative error of t at most 1e-5 at the 99.9th percentile (the shadow rays: 5-95% occluded, so both answers are
// tested). One ray of the grid is a fixed case: a hit on a crest. Skipped when no OpenCL device is found.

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
#include <string>
#include <fstream>
#include <sstream>
#include <algorithm>

using namespace tinybvh;

#ifndef ENABLE_DISPLACEMENT_SUPPORT
int main() { printf( "BVH_Displaced not in this build - skipped\nall tests passed\n" ); return 0; }
#else

static int failures = 0;
static void Check( const bool ok, const char* what ) { printf( "%-64s %s\n", what, ok ? "ok" : "FAIL" ); if (!ok) failures++; }
static uint32_t AsUint( const float f ) { uint32_t u; memcpy( &u, &f, 4 ); return u; }

// ---- scenes: unindexed triangles with normals and texture coordinates, and a height map in [0, 1] -----------------
struct Mesh { std::vector<bvhvec4> P; std::vector<bvhvec3> N; std::vector<bvhvec2> UV; std::vector<float> hm; uint32_t F = 0; int size = 0; };
static void AddTri( Mesh& m, bvhvec3 p0, bvhvec3 p1, bvhvec3 p2, bvhvec3 n0, bvhvec3 n1, bvhvec3 n2, bvhvec2 t0, bvhvec2 t1, bvhvec2 t2 )
{
	m.P.push_back( bvhvec4( p0, 0 ) ), m.P.push_back( bvhvec4( p1, 0 ) ), m.P.push_back( bvhvec4( p2, 0 ) );
	m.N.push_back( n0 ), m.N.push_back( n1 ), m.N.push_back( n2 );
	m.UV.push_back( t0 ), m.UV.push_back( t1 ), m.UV.push_back( t2 );
	m.F++;
}
static void Grid( Mesh& m, const int k ) // k x k quads in the unit square, y up
{
	const bvhvec3 up( 0, 1, 0 );
	for (int y = 0; y < k; y++) for (int x = 0; x < k; x++)
	{
		const float u0 = (float)x / k, u1 = (float)(x + 1) / k, v0 = (float)y / k, v1 = (float)(y + 1) / k;
		const bvhvec3 a( u0, 0, v0 ), b( u1, 0, v0 ), c( u1, 0, v1 ), d( u0, 0, v1 );
		AddTri( m, a, d, c, up, up, up, bvhvec2( u0, v0 ), bvhvec2( u0, v1 ), bvhvec2( u1, v1 ) );
		AddTri( m, a, c, b, up, up, up, bvhvec2( u0, v0 ), bvhvec2( u1, v1 ), bvhvec2( u1, v0 ) );
	}
}
static void Sphere( Mesh& m, const int segs, const int rings ) // unit sphere, normals = positions
{
	auto pos = [&]( int s, int r ) -> bvhvec3 {
		if (r == 0) return bvhvec3( 0, 1, 0 );
		if (r == rings) return bvhvec3( 0, -1, 0 );
		const float th = 3.14159265f * r / rings, ph = 6.2831853f * (s % segs) / segs;
		return bvhvec3( sinf( th ) * cosf( ph ), cosf( th ), sinf( th ) * sinf( ph ) );
	};
	auto tex = [&]( int s, int r ) -> bvhvec2 {
		if (r == 0) return bvhvec2( 0.5f, 0 );
		if (r == rings) return bvhvec2( 0.5f, 1 );
		return bvhvec2( (float)s / segs, (float)r / rings );
	};
	for (int r = 0; r < rings; r++) for (int s = 0; s < segs; s++)
	{
		const bvhvec3 a = pos( s, r ), b = pos( s + 1, r ), c = pos( s + 1, r + 1 ), d = pos( s, r + 1 );
		const bvhvec2 ta = tex( s, r ), tb = tex( s + 1, r ), tc = tex( s + 1, r + 1 ), td = tex( s, r + 1 );
		if (r > 0) AddTri( m, a, b, d, a, b, d, ta, tb, td );
		if (r < rings - 1) AddTri( m, b, c, d, b, c, d, tb, tc, td );
	}
}
// a tileable fractal height map: value noise, ridged above the second octave
static uint32_t Hash( uint32_t x ) { x ^= x >> 16; x *= 0x7feb352d; x ^= x >> 15; x *= 0x846ca68b; x ^= x >> 16; return x; }
static float Lattice( int x, int y, int period, uint32_t seed )
{
	x %= period; if (x < 0) x += period;
	y %= period; if (y < 0) y += period;
	return (Hash( (uint32_t)x * 1973u + (uint32_t)y * 9277u + seed * 26699u ) & 0xffffff) / 16777215.0f;
}
static void Fbm( Mesh& m, const int size, const uint32_t seed )
{
	m.size = size, m.hm.assign( (size_t)size * size, 0 );
	float lo = 1e30f, hi = -1e30f;
	for (int y = 0; y < size; y++) for (int x = 0; x < size; x++)
	{
		float sum = 0, amp = 1;
		for (int period = 4, o = 0; period <= size / 2 && o < 10; period *= 2, o++, amp *= 0.55f)
		{
			const float fx = (float)x * period / size, fy = (float)y * period / size;
			const int ix = (int)floorf( fx ), iy = (int)floorf( fy );
			float ax = fx - ix, ay = fy - iy;
			ax = ax * ax * (3 - 2 * ax), ay = ay * ay * (3 - 2 * ay);
			const float a = Lattice( ix, iy, period, seed + o ), b = Lattice( ix + 1, iy, period, seed + o );
			const float c = Lattice( ix, iy + 1, period, seed + o ), d = Lattice( ix + 1, iy + 1, period, seed + o );
			float v = a + (b - a) * ax + (c - a) * ay + (a - b - c + d) * ax * ay;
			if (o >= 2) v = 1 - fabsf( 2 * v - 1 );
			sum += amp * v;
		}
		m.hm[x + y * size] = sum, lo = std::min( lo, sum ), hi = std::max( hi, sum );
	}
	for (float& v : m.hm) v = (v - lo) / (hi - lo);
}

// ---- rays: a pinhole camera that sees the whole mesh, res x res; shadow rays from the CPU's hits to a point light ----
// origin: per shadow ray ShadowOrigin's two uints; fm: its primary hit's face, micro-triangle; hit: that hit as
// batch_displaced writes it (t, u, v, face as uint)
struct Rays { std::vector<Ray> r; std::vector<bvhvec4> packed, hit; std::vector<uint32_t> origin, fm; };
static void Pack( Rays& rs )
{
	for (const Ray& r : rs.r) rs.packed.push_back( bvhvec4( r.O, r.hit.t ) ), rs.packed.push_back( bvhvec4( r.D, 0 ) );
}
static Rays Primary( const Mesh& m, const int res, const bvhvec3 eyeDir )
{
	bvhvec3 lo( 1e30f ), hi( -1e30f );
	for (const bvhvec4& p : m.P) lo = tinybvh_min( lo, bvhvec3( p ) ), hi = tinybvh_max( hi, bvhvec3( p ) );
	const bvhvec3 c = (lo + hi) * 0.5f;
	const float rad = tinybvh_length( hi - lo ) * 0.5f;
	const bvhvec3 view = tinybvh_normalize( eyeDir * -1.0f );
	const bvhvec3 eye = c - view * (rad * 2.2f);
	const bvhvec3 right = tinybvh_normalize( tinybvh_cross( fabsf( view.y ) > 0.99f ? bvhvec3( 1, 0, 0 ) : bvhvec3( 0, 1, 0 ), view ) );
	const bvhvec3 up = tinybvh_cross( view, right );
	Rays rs;
	for (int y = 0; y < res; y++) for (int x = 0; x < res; x++)
	{
		const float u = ((x + 0.5f) / res * 2 - 1) * 0.55f, v = ((y + 0.5f) / res * 2 - 1) * 0.55f;
		rs.r.push_back( Ray( eye, tinybvh_normalize( view + right * u + up * v ) ) );
	}
	return rs;
}
static Rays Shadow( const Mesh& m, const BVH_Displaced& bvh, const Rays& from, const bvhvec3 light )
{
	bvhvec3 lo( 1e30f ), hi( -1e30f );
	for (const bvhvec4& p : m.P) lo = tinybvh_min( lo, bvhvec3( p ) ), hi = tinybvh_max( hi, bvhvec3( p ) );
	const float off = tinybvh_length( hi - lo ) * 1e-5f;
	Rays rs;
	for (const Ray& r : from.r) if (r.hit.t < BVH_FAR)
	{
		const bvhvec3 p = r.O + r.D * r.hit.t + bvh.GetNormal( r ) * off, L = light - p;
		const float dist = tinybvh_length( L );
		rs.r.push_back( Ray( p, L * (1 / dist), dist ) ), rs.origin.resize( rs.origin.size() + 2 );
		bvh.ShadowOrigin( rs.r.back(), r.hit.prim, bvh.HitMicro( r ), &rs.origin[rs.origin.size() - 2] );
		rs.fm.push_back( r.hit.prim ), rs.fm.push_back( bvh.HitMicro( r ) );
		float w;
		memcpy( &w, &r.hit.prim, 4 ), rs.hit.push_back( bvhvec4( r.hit.t, r.hit.u, r.hit.v, w ) );
	}
	return rs;
}

// reflection rays from the hits of 'from' (mirror about GetNormal), with their primary hits as batch_displaced writes them
static Rays Reflect( const BVH_Displaced& bvh, const Rays& from )
{
	const float off = tinybvh_length( bvh.aabbMax - bvh.aabbMin ) * 1e-5f;
	Rays rs;
	for (const Ray& r : from.r) if (r.hit.t < BVH_FAR)
	{
		const bvhvec3 N = bvh.GetNormal( r ), p = r.O + r.D * r.hit.t + N * off;
		rs.r.push_back( Ray( p, r.D - N * (2 * tinybvh_dot( r.D, N )) ) );
		float w;
		memcpy( &w, &r.hit.prim, 4 ), rs.hit.push_back( bvhvec4( r.hit.t, r.hit.u, r.hit.v, w ) );
	}
	return rs;
}

// ---- the GPU side: the class's GPU data as kernels/traverse_displaced.cl reads it -------------------------------------
static std::string kernelSource;
// options: BVH_Displaced::GPUOptions() (or a variant of it)
static cl_program BuildProgram( const std::string& options )
{
	const char* s = kernelSource.c_str();
	cl_program prog = clCreateProgramWithSource( Kernel::GetContext(), 1, &s, 0, 0 );
	// GPUOptions() alone, as the demo builds it (no float options)
	if (clBuildProgram( prog, 0, 0, options.c_str(), 0, 0 ) == CL_SUCCESS) return prog;
	static char log[32768];
	clGetProgramBuildInfo( prog, Kernel::GetDevice(), CL_PROGRAM_BUILD_LOG, sizeof( log ), log, 0 );
	printf( "%s\n", log );
	clReleaseProgram( prog );
	return 0;
}
static Buffer* Upload( const void* data, const size_t bytes )
{
	static const uint32_t none[4] = {}; // a stand-in for data that is not there
	Buffer* b = new Buffer( (uint32_t)std::max<size_t>( bytes, 16 ), (void*)(data ? data : none) );
	b->CopyToDevice();
	return b;
}
struct GpuDisplaced
{
	Buffer* buf[7] = {};
	cl_program prog = 0;
	std::vector<float> heights; // GetGPUHeights(), as the demo uploads them
	GpuDisplaced( const BVH_Displaced& bvh, const cl_program p ) : prog( p )
	{
		// with items (gpuItemLevel > 0, -DDISP_ITEMS) the kernel walks the tree over the items and reads them in place of the face list
		if (bvh.GPUItemCount()) buf[0] = Upload( bvh.GetGPUItemNodes(), (size_t)bvh.GPUItemNodeBytes() ), buf[1] = Upload( bvh.GetGPUItems(), (size_t)bvh.GPUItemBytes() );
		else buf[0] = Upload( bvh.GetGPUNodes(), (size_t)bvh.GPUNodeBytes() ), buf[1] = Upload( bvh.GetGPUFaceList(), (size_t)bvh.GPUFaceListBytes() );
		buf[2] = Upload( bvh.GetGPUCorners(), (size_t)bvh.GPUCornerBytes() );
		buf[3] = Upload( bvh.GetGPUFaces(), (size_t)bvh.GPUFaceBytes() );
		buf[4] = Upload( bvh.GetGPUBoxes(), (size_t)bvh.GPUBoxBytes() );
		heights.resize( (size_t)bvh.GPUHeightFloats() ), bvh.GetGPUHeights( heights.data() );
		buf[5] = Upload( heights.data(), (size_t)bvh.GPUHeightBytes() );
		buf[6] = Upload( bvh.GetGPUMeta(), (size_t)bvh.GPUMetaBytes() );
	}
	~GpuDisplaced() { for (Buffer* b : buf) delete b; }
	std::vector<bvhvec4> Intersect( const Rays& rs )
	{
		const uint32_t n = (uint32_t)rs.r.size();
		Buffer* rays = Upload( rs.packed.data(), rs.packed.size() * 16 ), * hits = new Buffer( n * 16 );
		Kernel k( prog, (char*)"batch_displaced" );
		k.SetArguments( buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], rays, hits, n );
		k.Run( (size_t)((n + 63) / 64 * 64), 64 );
		hits->CopyFromDevice();
		std::vector<bvhvec4> out( (bvhvec4*)hits->GetHostPtr(), (bvhvec4*)hits->GetHostPtr() + n );
		delete rays, delete hits;
		return out;
	}
	std::vector<uint32_t> Occluded( const Rays& rs )
	{
		const uint32_t n = (uint32_t)rs.r.size();
		Buffer* rays = Upload( rs.packed.data(), rs.packed.size() * 16 ), * occ = new Buffer( std::max( n, 4u ) * 4 );
		Kernel k( prog, (char*)"batch_displaced_any" );
		k.SetArguments( buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], rays, occ, n );
		k.Run( (size_t)((n + 63) / 64 * 64), 64 );
		occ->CopyFromDevice();
		std::vector<uint32_t> out( occ->GetHostPtr(), occ->GetHostPtr() + n );
		delete rays, delete occ;
		return out;
	}
	std::vector<uint32_t> OccludedOrigin( const Rays& rs ) // batch_displaced_any_origin
	{
		const uint32_t n = (uint32_t)rs.r.size();
		Buffer* rays = Upload( rs.packed.data(), rs.packed.size() * 16 ), * org = Upload( rs.origin.data(), std::max( n, 1u ) * 8 ), * occ = new Buffer( std::max( n, 4u ) * 4 );
		Kernel k( prog, (char*)"batch_displaced_any_origin" );
		k.SetArguments( buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], rays, org, occ, n );
		k.Run( (size_t)((n + 63) / 64 * 64), 64 );
		occ->CopyFromDevice();
		std::vector<uint32_t> out( occ->GetHostPtr(), occ->GetHostPtr() + n );
		delete rays, delete org, delete occ;
		return out;
	}
	std::vector<bvhvec4> IntersectFrom( const Rays& rs, const std::vector<bvhvec4>& primary ) // batch_displaced_from
	{
		const uint32_t n = (uint32_t)rs.r.size();
		Buffer* rays = Upload( rs.packed.data(), rs.packed.size() * 16 ), * ph = Upload( primary.data(), std::max( n, 1u ) * 16 ), * hits = new Buffer( std::max( n, 1u ) * 16 );
		Kernel k( prog, (char*)"batch_displaced_from" );
		k.SetArguments( buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], rays, ph, hits, n );
		k.Run( (size_t)((n + 63) / 64 * 64), 64 );
		hits->CopyFromDevice();
		std::vector<bvhvec4> out( (bvhvec4*)hits->GetHostPtr(), (bvhvec4*)hits->GetHostPtr() + n );
		delete rays, delete ph, delete hits;
		return out;
	}
	std::vector<uint32_t> OccludedHit( const Rays& rs, const std::vector<bvhvec4>& hits ) // batch_displaced_any_hit
	{
		const uint32_t n = (uint32_t)rs.r.size();
		Buffer* rays = Upload( rs.packed.data(), rs.packed.size() * 16 ), * hit = Upload( hits.data(), std::max( n, 1u ) * 16 ), * occ = new Buffer( std::max( n, 4u ) * 4 );
		Kernel k( prog, (char*)"batch_displaced_any_hit" );
		k.SetArguments( buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], rays, hit, occ, n );
		k.Run( (size_t)((n + 63) / 64 * 64), 64 );
		occ->CopyFromDevice();
		std::vector<uint32_t> out( occ->GetHostPtr(), occ->GetHostPtr() + n );
		delete rays, delete hit, delete occ;
		return out;
	}
	std::vector<uint32_t> OccludedDeviceOrigin( const Rays& rs, std::vector<uint32_t>& origins ) // disp_shadow_origin (test kernel)
	{
		const uint32_t n = (uint32_t)rs.r.size();
		Buffer* rays = Upload( rs.packed.data(), rs.packed.size() * 16 ), * fm = Upload( rs.fm.data(), std::max( n, 1u ) * 8 );
		Buffer* org = new Buffer( std::max( n, 2u ) * 8 ), * occ = new Buffer( std::max( n, 4u ) * 4 );
		Kernel k( prog, (char*)"test_shadow_origin" );
		k.SetArguments( buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], rays, fm, org, occ, n );
		k.Run( (size_t)((n + 63) / 64 * 64), 64 );
		occ->CopyFromDevice(), org->CopyFromDevice();
		std::vector<uint32_t> out( occ->GetHostPtr(), occ->GetHostPtr() + n );
		origins.assign( org->GetHostPtr(), org->GetHostPtr() + 2 * n );
		delete rays, delete fm, delete org, delete occ;
		return out;
	}
};
// the shadow rays' origins computed on the GPU (disp_shadow_origin), as a shading kernel would, then traced with them
static const char* testKernel = R"(
void kernel test_shadow_origin( global const float4* nodes, global const uint* faceList, global const float4* corners, global const float4* faces,
	global const uint* boxes, global const float* map, global const uint* meta, global const float4* rays, global const uint2* fm, global uint2* origins,
	global uint* occluded, const uint count )
{
	const uint i = get_global_id( 0 );
	if (i >= count) return;
	const DispMesh m = disp_mesh( nodes, faceList, corners, faces, boxes, map, meta );
	const float4 O4 = rays[2 * i], D4 = rays[2 * i + 1];
	const uint2 o = disp_shadow_origin( &m, fm[i].x, fm[i].y, O4.xyz, D4.xyz, O4.w );
	origins[i] = o;
	occluded[i] = as_uint( disp_trace_origin( &m, O4.xyz, D4.xyz, O4.w, o ).w ) != ~0u ? 1 : 0;
}
)";

// ---- one scene: nearest hits on the primary rays, occlusion on the shadow rays ----------------------------------------
static void ScenePass( const char* name, const BVH_Displaced& bvh, GpuDisplaced& gpu, const Rays& prim, const Rays& shadow, const std::vector<bool>& oc,
	const uint32_t occluded, const int fixedRay, const uint32_t fixedPrim );
// one build: bakeLimit < 0 keeps the default; returns true when Build baked the heights
static bool SceneBuild( const char* name, const Mesh& m, const float heightScale, const bvhvec3 eyeDir, const bvhvec3 light, const int fixedRay, const uint32_t fixedPrim, const uint32_t items, const bool curved, const float bakeLimit, const bool exact,
	const int slab, const bool compact )
{
	BVH_Displaced bvh;
	if (slab >= 0) bvh.displacementSettings.slab = (uint32_t)slab; // else SLAB_AUTO
	bvh.displacementSettings.heightScale = heightScale, bvh.displacementSettings.gpuItemLevel = items, bvh.displacementSettings.curvedBase = curved;
	bvh.displacementSettings.exactBoxes = exact, bvh.displacementSettings.compactBoxes = compact;
	if (bakeLimit >= 0) bvh.displacementSettings.bakeLimit = bakeLimit;
	std::vector<uint32_t> idx( m.F * 3 );
	for (uint32_t i = 0; i < m.F * 3; i++) idx[i] = i;
	bvh.Build( m.P.data(), m.N.data(), m.UV.data(), m.F * 3, idx.data(), m.F, m.hm.data(), (uint32_t)m.size, (uint32_t)m.size );
	// the CPU class's nearest hits and occlusion, once
	Rays prim = Primary( m, 256, eyeDir );
	Pack( prim );
	bvh.IntersectBatch( prim.r.data(), (uint32_t)prim.r.size() );
	Rays shadow = Shadow( m, bvh, prim, light );
	Pack( shadow );
	std::vector<bool> oc( shadow.r.size() );
	uint32_t occluded = 0;
	for (size_t i = 0; i < shadow.r.size(); i++) oc[i] = bvh.IsOccluded( shadow.r[i] ), occluded += oc[i] ? 1 : 0;
	const bool baked = bvh.GetMicroHeights() != 0;
	char name2[128];
	snprintf( name2, sizeof( name2 ), "%s, %s heights%s, slab %s", name, baked ? "baked" : "map", exact ? ", exact boxes" : compact ? ", compact boxes" : ", 8-bit boxes", bvh.Report().slab );
	if (compact && !exact && !bvh.GPUCompactBoxes()) { failures++, printf( "%s: compact records expected (Report().boxes: %s) FAILED\n", name2, bvh.Report().boxes ); }
	// as an application builds it: GPUOptions(), plus GPUOptionsNVIDIA() on an NVIDIA device
	const std::string options = std::string( bvh.GPUOptions() ) + (Kernel::isNVidia ? bvh.GPUOptionsNVIDIA() : "");
	const cl_program prog = BuildProgram( options );
	if (!prog) { failures++, printf( "%s: the kernel build (%s) FAILED\n", name2, options.c_str() ); return baked; }
	{
		GpuDisplaced gpu( bvh, prog );
		ScenePass( name2, bvh, gpu, prim, shadow, oc, occluded, fixedRay, fixedPrim );
	}
	clReleaseProgram( prog );
	return baked;
}
// the default build; when it baked the heights, again with heights from the map (bakeLimit 0); exact: exactBoxes;
// compact: compactBoxes (false: the 8-bit records)
static void Scene( const char* name, const Mesh& m, const float heightScale, const bvhvec3 eyeDir, const bvhvec3 light, const int fixedRay = -1, const uint32_t fixedPrim = 0,
	const uint32_t items = 1, const bool curved = false, const bool exact = false, const int slab = -1, const bool compact = true )
{
	if (SceneBuild( name, m, heightScale, eyeDir, light, fixedRay, fixedPrim, items, curved, -1, exact, slab, compact ))
		SceneBuild( name, m, heightScale, eyeDir, light, fixedRay, fixedPrim, items, curved, 0, exact, slab, compact );
}
// SLAB_AUTO's choice for a mesh: on for a planar base, off for a curved one
static void AutoSlab( const char* name, const Mesh& m, const bool planar )
{
	BVH_Displaced bvh;
	bvh.displacementSettings.heightScale = 0.05f, bvh.displacementSettings.level = 3;
	std::vector<uint32_t> idx( m.F * 3 );
	for (uint32_t i = 0; i < m.F * 3; i++) idx[i] = i;
	bvh.Build( m.P.data(), m.N.data(), m.UV.data(), m.F * 3, idx.data(), m.F, m.hm.data(), (uint32_t)m.size, (uint32_t)m.size );
	char what[160];
	snprintf( what, sizeof( what ), "%s: SLAB_AUTO picks %s (%s)", name, planar ? "on" : "off", bvh.Report().slab );
	Check( !strcmp( bvh.Report().slab, planar ? "auto-on: planar base" : "auto-off: curved base" ), what );
}
static void ScenePass( const char* name, const BVH_Displaced& bvh, GpuDisplaced& gpu, const Rays& prim, const Rays& shadow, const std::vector<bool>& oc,
	const uint32_t occluded, const int fixedRay, const uint32_t fixedPrim )
{
	char what[256];
	const std::vector<bvhvec4> g = gpu.Intersect( prim );
	uint32_t hits = 0, flips = 0, otherPrim = 0;
	std::vector<float> err;
	for (size_t i = 0; i < prim.r.size(); i++)
	{
		const Ray& r = prim.r[i];
		const bool hc = r.hit.t < BVH_FAR, hg = AsUint( g[i].w ) != ~0u;
		if (hc != hg) { flips++; continue; }
		if (!hc) continue;
		hits++;
		if (AsUint( g[i].w ) != r.hit.prim) otherPrim++; // a tie at a shared edge: t decides
		err.push_back( fabsf( g[i].x - r.hit.t ) / r.hit.t );
	}
	std::sort( err.begin(), err.end() );
	const float p999 = err.empty() ? 0 : err[std::min( err.size() - 1, (size_t)(err.size() * 0.999) )], mx = err.empty() ? 0 : err.back();
	printf( "%s: %u faces, level %u, %u of %zu primary rays hit; GPU: %u hit/miss flips, %u other base triangle, t error p99.9 %.2e, max %.2e\n",
		name, bvh.triCount, bvh.Level(), hits, prim.r.size(), flips, otherPrim, p999, mx );
	snprintf( what, sizeof( what ), "%s: nearest hits on 256 x 256 primary rays", name );
	// 2 in 10,000 flips: the fused micro-triangle test leaks at micro-edges more often than the CPU's
	Check( hits > prim.r.size() / 10 && (uint64_t)flips * 10000 <= 2 * prim.r.size() && p999 <= 1e-5f, what );
	if (fixedRay >= 0)
	{
		const Ray& r = prim.r[fixedRay];
		const bool ok = r.hit.prim == fixedPrim && AsUint( g[fixedRay].w ) == fixedPrim && fabsf( g[fixedRay].x - r.hit.t ) <= 1e-5f * r.hit.t;
		printf( "%s: ray %d: CPU base triangle %u t %.7f, GPU %d t %.7f\n", name, fixedRay, r.hit.prim, r.hit.t, (int)AsUint( g[fixedRay].w ), g[fixedRay].x );
		snprintf( what, sizeof( what ), "%s: ray %d hits base triangle %u on both sides", name, fixedRay, fixedPrim );
		Check( ok, what );
	}

	// occlusion: shadow rays from the CPU's hits
	uint32_t oflips = 0;
	const std::vector<uint32_t> o = gpu.Occluded( shadow );
	for (size_t i = 0; i < shadow.r.size(); i++) if ((o[i] != 0) != oc[i]) oflips++;
	printf( "%s: %u of %zu shadow rays occluded; GPU: %u flips\n", name, occluded, shadow.r.size(), oflips );
	snprintf( what, sizeof( what ), "%s: occlusion on the shadow rays", name );
	Check( occluded * 20 > shadow.r.size() && occluded * 20 < shadow.r.size() * 19 && (uint64_t)oflips * 10000 <= shadow.r.size(), what );
	// with origins (batch_displaced_any_origin): the same answers as batch_displaced_any, ray for ray
	const std::vector<uint32_t> oo = gpu.OccludedOrigin( shadow );
	uint32_t odiff = 0;
	uint32_t skips = 0, own = 0; // own: the ray hits its origin micro-triangle (~0u, no walk)
	for (size_t i = 0; i < shadow.r.size(); i++)
	{
		const uint32_t y = shadow.origin[2 * i + 1];
		odiff += (oo[i] != 0) != (o[i] != 0), own += y == ~0u, skips += y != ~0u && (y >> 24) > 0;
	}
	printf( "%s: with origins (threshold above 0 on %u rays, origin hit on %u): %u differ\n", name, skips, own, odiff );
	snprintf( what, sizeof( what ), "%s: occlusion with origins as without", name );
	Check( odiff == 0, what );
	// with origins computed on the GPU (disp_shadow_origin): the same answers; its thresholds against the host's
	std::vector<uint32_t> dorg;
	const std::vector<uint32_t> od = gpu.OccludedDeviceOrigin( shadow, dorg );
	uint32_t ddiff = 0, dskips = 0, higher = 0, lower = 0, bad = 0, down = 0, ownDiff = 0;
	for (size_t i = 0; i < shadow.r.size(); i++)
	{
		const uint32_t yh = shadow.origin[2 * i + 1], yd = dorg[2 * i + 1];
		ddiff += (od[i] != 0) != (o[i] != 0), bad += dorg[2 * i] != shadow.origin[2 * i];
		down += yd == ~0u, ownDiff += (yd == ~0u) != (yh == ~0u); // origin hits (the margins are the same, floats against doubles)
		if (yd == ~0u || yh == ~0u) continue;
		const uint32_t th = yh >> 24, td = yd >> 24;
		dskips += td > 0, higher += td > th, lower += td < th, bad += (yd & 0xffffff) != (yh & 0xffffff);
	}
	printf( "%s: with GPU origins (threshold above 0 on %u rays; above the host's on %u, below on %u; origin hit on %u, %u not as the host): %u differ\n",
		name, dskips, higher, lower, down, ownDiff, ddiff );
	snprintf( what, sizeof( what ), "%s: occlusion with GPU origins as without", name );
	Check( ddiff == 0 && bad == 0, what );
	// with the primary hits (batch_displaced_any_hit, disp_trace_shadow); and with every hit a miss: no origin
	static const uint32_t noFace = ~0u;
	std::vector<bvhvec4> miss( shadow.hit );
	for (bvhvec4& h : miss) memcpy( &h.w, &noFace, 4 );
	const std::vector<uint32_t> oh = gpu.OccludedHit( shadow, shadow.hit ), om = gpu.OccludedHit( shadow, miss );
	uint32_t hdiff = 0, mdiff = 0;
	for (size_t i = 0; i < shadow.r.size(); i++) hdiff += (oh[i] != 0) != (o[i] != 0), mdiff += (om[i] != 0) != (o[i] != 0);
	printf( "%s: with the primary hits: %u differ; with missed primary hits: %u differ\n", name, hdiff, mdiff );
	snprintf( what, sizeof( what ), "%s: occlusion with the primary hits as without", name );
	Check( hdiff == 0 && mdiff == 0, what );
	// reflection rays (batch_displaced_from, disp_trace_from): the same hits as batch_displaced, bit for bit
	Rays refl = Reflect( bvh, prim );
	Pack( refl );
	std::vector<bvhvec4> rmiss( refl.hit );
	for (bvhvec4& h : rmiss) memcpy( &h.w, &noFace, 4 );
	const std::vector<bvhvec4> rg = gpu.Intersect( refl ), rf = gpu.IntersectFrom( refl, refl.hit ), rm = gpu.IntersectFrom( refl, rmiss );
	uint32_t rhits = 0, fdiff = 0, fmdiff = 0;
	for (size_t i = 0; i < refl.r.size(); i++)
		rhits += rg[i].x < 1e30f, fdiff += memcmp( &rg[i], &rf[i], 16 ) != 0, fmdiff += memcmp( &rg[i], &rm[i], 16 ) != 0;
	printf( "%s: %u of %zu reflection rays hit; from the primary hits: %u differ; with missed primary hits: %u differ\n", name, rhits, refl.r.size(), fdiff, fmdiff );
	snprintf( what, sizeof( what ), "%s: reflection hits from the primary hits as without", name );
	Check( fdiff == 0 && fmdiff == 0, what );
}


int main()
{
	setvbuf( stdout, 0, _IONBF, 0 ); // in order with tiny_ocl's messages on stderr
	static_assert( sizeof( BVH_Displaced::Node ) == 112 && BVH_Displaced::GPU_FACE_FLOAT4 == 9, "the kernel reads 7 float4 per node, 9 per face" );
	if (!Kernel::InitCL())
	{
		printf( "no OpenCL device - skipped\nall tests passed\n" );
		return 0;
	}
	std::stringstream src;
	src << std::ifstream( "kernels/traverse_displaced.cl" ).rdbuf();
	kernelSource = src.str() + testKernel;
	if (kernelSource.empty()) { printf( "kernels/traverse_displaced.cl: not found\n1 tests FAILED\n" ); return 1; }
	// the camera looks at the grids from below (view = -eyeDir); the lights are on its side, low, so that the shadow
	// rays are a mix of lit and shadowed
	const bvhvec3 eyeDir( 0.3f, -0.6f, 0.75f ), light( 3, -0.5f, -2 );
	{
		// a 16 x 16 grid with a 4K map; ray 41,678 meets a crest
		Mesh m;
		Grid( m, 16 ), Fbm( m, 4096, 1 );
		Scene( "grid 16x16, 4K map", m, 0.05f, eyeDir, light, 41678, 487 );
		Scene( "grid 16x16, 4K map, items of level 2", m, 0.05f, eyeDir, light, 41678, 487, 2 );
		Scene( "grid 16x16, 4K map", m, 0.05f, eyeDir, light, 41678, 487, 1, false, true );
		Scene( "grid 16x16, 4K map", m, 0.05f, eyeDir, light, 41678, 487, 1, false, false, (int)BVH_Displaced::SLAB_OFF );
		Scene( "grid 16x16, 4K map", m, 0.05f, eyeDir, light, 41678, 487, 1, false, false, -1, false ); // the 8-bit records, the slab on
		Scene( "grid 16x16, 4K map", m, 0.05f, eyeDir, light, 41678, 487, 1, false, false, (int)BVH_Displaced::SLAB_OFF, false ); // the 8-bit records
		AutoSlab( "grid 16x16", m, true );
	}
	{
		// two triangles: the base tree is a single leaf with both, so the kernel tests their root boxes
		Mesh m;
		Grid( m, 1 ), Fbm( m, 512, 1 );
		Scene( "grid 1x1, 512 map", m, 0.05f, eyeDir, light );
		AutoSlab( "grid 1x1", m, true );
	}
	{
		Mesh m;
		Sphere( m, 24, 12 ), Fbm( m, 1024, 2 );
		Scene( "sphere, 1K map", m, 0.05f, bvhvec3( 0.4f, -0.3f, 0.85f ), bvhvec3( 6, -1, 0.5f ) );
		Scene( "sphere, 1K map, the tree over whole faces (gpuItemLevel 0)", m, 0.05f, bvhvec3( 0.4f, -0.3f, 0.85f ), bvhvec3( 6, -1, 0.5f ), -1, 0, 0 );
		Scene( "sphere, 1K map, curved base", m, 0.05f, bvhvec3( 0.4f, -0.3f, 0.85f ), bvhvec3( 6, -1, 0.5f ), -1, 0, 1, true );
		Scene( "sphere, 1K map", m, 0.05f, bvhvec3( 0.4f, -0.3f, 0.85f ), bvhvec3( 6, -1, 0.5f ), -1, 0, 1, false, true );
		Scene( "sphere, 1K map", m, 0.05f, bvhvec3( 0.4f, -0.3f, 0.85f ), bvhvec3( 6, -1, 0.5f ), -1, 0, 1, false, false, (int)BVH_Displaced::SLAB_ON );
		Scene( "sphere, 1K map", m, 0.05f, bvhvec3( 0.4f, -0.3f, 0.85f ), bvhvec3( 6, -1, 0.5f ), -1, 0, 1, false, false, -1, false ); // the 8-bit records
		Scene( "sphere, 1K map", m, 0.05f, bvhvec3( 0.4f, -0.3f, 0.85f ), bvhvec3( 6, -1, 0.5f ), -1, 0, 1, false, false, (int)BVH_Displaced::SLAB_ON, false ); // the 8-bit records
		AutoSlab( "sphere 24x12", m, false );
	}
	{
		// a coarse sphere (24 faces) on the curved base: baked heights, then heights from the map plus the curve
		Mesh m;
		Sphere( m, 6, 3 ), Fbm( m, 1024, 2 );
		Scene( "sphere 6x3 (coarse), 1K map, curved base", m, 0.05f, bvhvec3( 0.4f, -0.3f, 0.85f ), bvhvec3( 6, -1, 0.5f ), -1, 0, 1, true );
	}
	if (failures) printf( "%i tests FAILED\n", failures ); else printf( "all tests passed\n" );
	return failures ? 1 : 0;
}

#endif
