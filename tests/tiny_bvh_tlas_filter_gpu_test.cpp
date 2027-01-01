// The filter hook in a TLAS on the GPU (TINYBVH_FILTER in kernels/tlas.cl), and hits that return the instance record next
// to the primitive (TINYBVH_TLAS_RECORD), against a loop over all triangles on the CPU. Two meshes of loose triangles, 40
// instances with a rotation and a scale per axis, random rays; for each BLAS layout that the GPU has. A third of the
// triangles is opaque, a third has a checkerboard of holes, and a third is never hit. Limit: 5 in 10,000 rays may differ,
// for hits on an edge of a triangle or of a hole. Then the shared walk (TINYBVH_SHARED_WALK), which must find exactly what the
// rays find one by one, in groups with short rays, rays that hit nothing and places without a ray. Skipped without an OpenCL device.
// Usage: tiny_bvh_tlas_filter_gpu_test [vendor], e.g. AMD.

#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#define SKIP_MESSAGEBOXA
#define TINY_OCL_IMPLEMENTATION
#include "tiny_ocl.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using namespace tinybvh;
using namespace tinyocl;

struct GPUInstance { bvhvec4 inv[3]; uint32_t blasIdx, mask, instIdx, first; }; // struct Instance in common.cl
struct BLASDesc { uint32_t type, nodes, prims, more[5]; }; // struct BLASDesc there
static const uint32_t MESHES = 2, INSTANCES = 40, RAYS = 16384, TRIS[MESHES] = { 300, 500 };

static float Rnd() { static uint32_t s = 0x12345678; s ^= s << 13, s ^= s >> 17, s ^= s << 5; return (s >> 8) / 16777216.0f; }
static bvhvec3 Rnd3() { const float x = Rnd() - 0.5f, y = Rnd() - 0.5f; return bvhvec3( x, y, Rnd() - 0.5f ); }
static uint32_t AsUint( const float f ) { uint32_t u; memcpy( &u, &f, 4 ); return u; }

// Append 16-byte blocks to a pool, at a multiple of 128 bytes: the hardware layouts need that. Returns the first block.
static uint32_t Append( std::vector<bvhvec4>& pool, const bvhvec4* data, const size_t blocks )
{
	pool.resize( (pool.size() + 7) & ~(size_t)7, bvhvec4( 0 ) );
	const size_t first = pool.size();
	pool.insert( pool.end(), data, data + blocks );
	return (uint32_t)first;
}

int main( int argc, char** argv )
{
	setvbuf( stdout, 0, _IONBF, 0 );
	if (!Kernel::InitCL( argc > 1 ? argv[1] : 0 )) { printf( "no OpenCL device - skipped\nall tests passed\n" ); return 0; }
	// the scene
	std::vector<bvhvec4> verts[MESHES];
	std::vector<uint32_t> mode;
	uint32_t first[MESHES];
	BVH_GPU bvh[MESHES];
	BVH8_CWBVH cwbvh[MESHES];
	BVH4_AMD_HW hw4[MESHES];
	CWBVH8_AMD_HW hw8[MESHES];
	BVHBase* blas[MESHES];
	for (uint32_t m = 0; m < MESHES; m++)
	{
		first[m] = (uint32_t)mode.size();
		for (uint32_t i = 0; i < TRIS[m]; i++)
		{
			const bvhvec3 c = Rnd3();
			for (int k = 0; k < 3; k++) verts[m].push_back( bvhvec4( c + 0.5f * Rnd3(), 0 ) );
			mode.push_back( i % 3 );
		}
		bvh[m].Build( verts[m].data(), TRIS[m] ), cwbvh[m].Build( verts[m].data(), TRIS[m] );
		hw4[m].Build( verts[m].data(), TRIS[m] ), hw8[m].Build( verts[m].data(), TRIS[m] );
		blas[m] = &bvh[m];
	}
	std::vector<BLASInstance> inst;
	for (uint32_t i = 0; i < INSTANCES; i++)
	{
		const float a = 6.28f * Rnd(), ca = cosf( a ), sa = sinf( a ), sx = 0.5f + Rnd(), sy = 0.5f + Rnd(), sz = 0.5f + Rnd();
		const bvhvec3 p = 5 * Rnd3();
		const float T[16] = { ca * sx, 0, sa * sz, p.x, 0, sy, 0, p.y, -sa * sx, 0, ca * sz, p.z, 0, 0, 0, 1 };
		inst.push_back( BLASInstance( i % MESHES ) ), memcpy( inst[i].transform.cell, T, sizeof( T ) );
	}
	BVH_GPU tlas;
	tlas.Build( inst.data(), INSTANCES, blas, MESHES );
	std::vector<GPUInstance> records( tlas.bvh.idxCount );
	for (size_t k = 0; k < records.size(); k++)
	{
		const uint32_t i = tlas.bvh.primIdx[k], m = inst[i].blasIdx;
		for (int r = 0; r < 3; r++) memcpy( (void*)&records[k].inv[r], &inst[i].invTransform[r * 4], 16 );
		records[k].blasIdx = m, records[k].mask = inst[i].mask, records[k].instIdx = i, records[k].first = first[m];
	}
	// the rays and their hits: nearest, and any hit within half a unit
	const uint32_t all = ~0u;
	const float SHORT_RAY = 0.5f;
	std::vector<bvhvec4> rays, shortRays, ref( RAYS, bvhvec4( BVH_FAR, 0, 0, 0 ) );
	std::vector<uint32_t> refInst( RAYS ), refPrim( RAYS );
	uint32_t hitCount = 0, nearCount = 0;
	for (uint32_t i = 0; i < RAYS; i++)
	{
		const bvhvec3 O = 7 * Rnd3(), D = tinybvh_normalize( Rnd3() );
		rays.push_back( bvhvec4( O, BVH_FAR ) ), rays.push_back( bvhvec4( D, 0 ) ), memcpy( &rays.back().w, &all, 4 );
		shortRays.push_back( bvhvec4( O, SHORT_RAY ) ), shortRays.push_back( rays.back() );
		for (uint32_t j = 0; j < INSTANCES; j++)
		{
			const uint32_t m = j % MESHES;
			const bvhvec3 o = tinybvh_transform_point( O, inst[j].invTransform ), d = tinybvh_transform_vector( D, inst[j].invTransform );
			for (uint32_t t = 0; t < TRIS[m]; t++) if (t % 3 < 2)
			{
				const bvhvec3 v0 = verts[m][t * 3], e1 = bvhvec3( verts[m][t * 3 + 1] ) - v0, e2 = bvhvec3( verts[m][t * 3 + 2] ) - v0;
				const bvhvec3 h = tinybvh_cross( d, e2 ), s = o - v0, q = tinybvh_cross( s, e1 );
				const float f = 1 / tinybvh_dot( e1, h ), u = f * tinybvh_dot( s, h ), v = f * tinybvh_dot( d, q ), dist = f * tinybvh_dot( e2, q );
				if (!(u >= 0 && v >= 0 && u + v <= 1 && dist > 0 && dist < ref[i].x)) continue;
				if (t % 3 == 1 && ((int)(u * 8) + (int)(v * 8)) % 2) continue; // a hole
				ref[i] = bvhvec4( dist, u, v, 0 ), refInst[i] = j, refPrim[i] = t;
			}
		}
		hitCount += ref[i].x < BVH_FAR, nearCount += ref[i].x < SHORT_RAY;
	}
	std::vector<bvhvec4> mixed = rays; // for the shared walk
	for (uint32_t i = 0; i < RAYS; i++) if (i % 3 == 0) mixed[i * 2].w = i % 5 ? SHORT_RAY : 0; else if (i % 7 == 0) mixed[i * 2].x = NAN;
	BVH_GPU single; // a TLAS with one instance
	single.Build( inst.data(), 1, blas, MESHES );
	printf( "%u rays, %u hits, %u within %.1f\n", RAYS, hitCount, nearCount, SHORT_RAY );
	int failures = hitCount < RAYS / 4 || nearCount < RAYS / 20;
	// each layout
	Buffer tlasNodes( tlas.usedNodes * 64, tlas.bvhNode ), instances( (uint32_t)records.size() * 64, records.data() ), userData( (uint32_t)mode.size() * 4, mode.data() );
	Buffer singleNodes( single.usedNodes * 64, single.bvhNode ), singleInstance( 64, &records[std::find( tlas.bvh.primIdx, tlas.bvh.primIdx + records.size(), 0u ) - tlas.bvh.primIdx] );
	Buffer mixedBuffer( RAYS * 32, mixed.data() ), rayBuffer( RAYS * 32, rays.data() ), shortBuffer( RAYS * 32, shortRays.data() ), hitBuffer( RAYS * 16 ), wordBuffer( RAYS * 4 );
	singleNodes.CopyToDevice(), singleInstance.CopyToDevice(), mixedBuffer.CopyToDevice(), tlasNodes.CopyToDevice(), instances.CopyToDevice(), userData.CopyToDevice(), rayBuffer.CopyToDevice(), shortBuffer.CopyToDevice();
	// AMD's own runtime compiles the hardware layouts; others (rusticl on the same GPUs) do not
	char version[256] = {};
	cl_platform_id platform = 0;
	clGetDeviceInfo( Kernel::GetDeviceID(), CL_DEVICE_PLATFORM, sizeof( platform ), &platform, 0 );
	if (platform) clGetPlatformInfo( platform, CL_PLATFORM_VERSION, sizeof( version ) - 1, version, 0 );
	const bool amdRuntime = strstr( version, "AMD-APP" ) != 0;
	const char* name[5] = { "BVH_GPU", "BVH8_CWBVH", "BVH4_AMD_HW", "CWBVH8_AMD_HW", "BVH_GPU, data" };
	for (uint32_t run = 0; run < 5; run++)
	{
		const bool data = run == 4; // BVH_GPU once more, with the hook's data in its triangles: TINYBVH_TRIANGLE_DATA
		const uint32_t layout = data ? 0 : run;
		if (layout >= 2 && !amdRuntime) continue;
		if (layout == 2 && !(Kernel::isRDNA3 || Kernel::isRDNA35 || Kernel::isRDNA4)) continue;
		if (layout == 3 && !Kernel::isRDNA4) continue;
		std::vector<bvhvec4> nodes, tris( 1, bvhvec4( 0 ) );
		std::vector<BLASDesc> descs( MESHES );
		for (uint32_t m = 0; m < MESHES; m++)
		{
			BLASDesc& d = descs[m];
			d.type = layout;
			if (layout == 0) d.nodes = Append( nodes, (bvhvec4*)bvh[m].bvhNode, bvh[m].usedNodes * 4 ), d.prims = Append( tris, (bvhvec4*)bvh[m].orderedVerts.data, bvh[m].orderedVerts.count );
			if (layout == 1) d.nodes = Append( nodes, cwbvh[m].bvh8Data, cwbvh[m].usedBlocks ), d.prims = Append( tris, cwbvh[m].bvh8Tris, cwbvh[m].idxCount * 3 );
			if (layout == 2) d.nodes = Append( nodes, hw4[m].bvh4Data, hw4[m].usedBlocks );
			if (layout == 3) d.nodes = Append( nodes, hw8[m].bvh8Data, hw8[m].usedBlocks );
			if (!data) continue;
			std::vector<bvhvec4> t;
			for (uint32_t i = 0; i < bvh[m].orderedVerts.count; i += 3)
			{
				const uint32_t place = first[m] + AsUint( bvh[m].orderedVerts[i].w ), more[4] = { place, 0, 0, ~place };
				for (uint32_t k = 0; k < 3; k++) t.push_back( bvh[m].orderedVerts[i + k] );
				memcpy( &t.back().w, &mode[place], 4 ), t.push_back( bvhvec4( 0 ) ), memcpy( (void*)&t.back(), more, 16 );
			}
			d.prims = Append( tris, t.data(), t.size() );
		}
		Buffer desc( MESHES * 32, descs.data() ), nodeBuffer( (uint32_t)nodes.size() * 16, nodes.data() ), triBuffer( (uint32_t)tris.size() * 16, tris.data() ), none( 64 );
		desc.CopyToDevice(), nodeBuffer.CopyToDevice(), triBuffer.CopyToDevice();
		Buffer* pool[6] = { &none, &none, &none, &none, &none, &none }; // see BLAS_POOL_PARAMS
		pool[layout == 0 ? 0 : layout == 1 ? 2 : layout + 2] = &nodeBuffer;
		if (layout < 2) pool[layout * 2 + 1] = &triBuffer;
		std::string defines = data ? "#define TINYBVH_FILTER\n#define TINYBVH_TRIANGLE_DATA\n" : "#define TINYBVH_FILTER\n";
		const char* type[4] = { "BLAS_AILALAINE", "BLAS_CWBVH", "BLAS_AMD_HW_BVH4", "BLAS_AMD_HW_CWBVH8" };
		for (uint32_t i = 0; i < 4; i++) defines += std::string( "#define " ) + type[i] + (i == layout ? " 1\n" : " 0\n");
		const char* source = "tests/tiny_bvh_tlas_filter_gpu_test.cl";
		Kernel nearest( source, "batch_nearest_tlas_packed", defines.c_str() ), any( source, "batch_any_tlas_packed", defines.c_str() );
		Kernel record( source, "test_record", (defines + "#define TINYBVH_FUNCTIONS_ONLY\n#define TINYBVH_TLAS_RECORD\n").c_str() );
		nearest.SetArguments( &tlasNodes, &instances, &desc, pool[0], pool[1], pool[2], pool[3], pool[4], pool[5], &rayBuffer, &hitBuffer, RAYS, &userData );
		record.SetArguments( &tlasNodes, &instances, &desc, pool[0], pool[1], pool[2], pool[3], pool[4], pool[5], &rayBuffer, &hitBuffer, &wordBuffer, RAYS, &userData );
		any.SetArguments( &tlasNodes, &instances, &desc, pool[0], pool[1], pool[2], pool[3], pool[4], pool[5], &shortBuffer, &wordBuffer, RAYS, &userData );
		const bvhvec4* hits = (bvhvec4*)hitBuffer.GetHostPtr();
		const uint32_t* words = (uint32_t*)wordBuffer.GetHostPtr();
		for (int test = 0; test < 3; test++)
		{
			Kernel& k = test == 0 ? nearest : test == 1 ? record : any;
			memset( (void*)hits, 0, RAYS * 16 ), memset( (void*)words, 0xee, RAYS * 4 ), hitBuffer.CopyToDevice(), wordBuffer.CopyToDevice();
			k.Run( RAYS, 64 ), hitBuffer.CopyFromDevice(), wordBuffer.CopyFromDevice();
			uint32_t wrong = 0;
			for (uint32_t i = 0; i < RAYS; i++)
			{
				if (test == 2) { wrong += words[i] != (ref[i].x < SHORT_RAY ? 1u : 0u); continue; }
				const bool hit = hits[i].x < BVH_FAR;
				if (hit != (ref[i].x < BVH_FAR)) { wrong++; continue; }
				if (!hit) { wrong += test == 1 && words[i] != ~0u; continue; }
				const uint32_t w = AsUint( hits[i].w ), prim = test == 1 ? w : w & 0xffffff;
				const uint32_t instance = test == 0 ? w >> 24 : words[i] < INSTANCES ? records[words[i]].instIdx : ~0u;
				wrong += instance != refInst[i] || prim != refPrim[i] || fabsf( hits[i].x - ref[i].x ) > 1e-3f ||
					fabsf( hits[i].y - ref[i].y ) > 1e-2f || fabsf( hits[i].z - ref[i].z ) > 1e-2f;
			}
			const bool ok = wrong * 10000ull <= 5ull * RAYS;
			printf( "%-14s %-32s %4u of %u rays differ  %s\n", name[run], test == 0 ? "nearest hit" : test == 1 ? "nearest hit, instance record" : "any hit", wrong, RAYS, ok ? "ok" : "FAIL" );
			failures += !ok;
		}
		Kernel shared( source, "test_record", (defines + "#define TINYBVH_FUNCTIONS_ONLY\n#define TINYBVH_TLAS_RECORD\n#define TINYBVH_SHARED_WALK\n").c_str() );
		for (int one = 0; one < 2; one++)
		{
			std::vector<bvhvec4> alone;
			std::vector<uint32_t> aloneWords;
			uint32_t wrong = 0, found = 0;
			for (Kernel* k : { &record, &shared })
			{
				k->SetArguments( one ? &singleNodes : &tlasNodes, one ? &singleInstance : &instances, &desc, pool[0], pool[1], pool[2], pool[3], pool[4], pool[5], &mixedBuffer, &hitBuffer, &wordBuffer, RAYS - 13, &userData );
				memset( (void*)hits, 0, RAYS * 16 ), memset( (void*)words, 0xee, RAYS * 4 ), hitBuffer.CopyToDevice(), wordBuffer.CopyToDevice();
				k->Run( RAYS, 64 ), hitBuffer.CopyFromDevice(), wordBuffer.CopyFromDevice();
				if (k == &record) alone.assign( hits, hits + RAYS ), aloneWords.assign( words, words + RAYS );
			}
			for (uint32_t i = 0; i < RAYS; i++) wrong += memcmp( &hits[i], &alone[i], 16 ) != 0 || words[i] != aloneWords[i], found += words[i] < INSTANCES;
			const bool ok = wrong == 0 && found > (one ? 20u : RAYS / 10);
			printf( "%-14s %-32s %4u of %u rays differ, %u hits  %s\n", name[run], one ? "shared walk, one instance" : "shared walk", wrong, RAYS, found, ok ? "ok" : "FAIL" );
			failures += !ok;
		}
	}
	if (failures) printf( "%i tests FAILED\n", failures ); else printf( "all tests passed\n" );
	return failures ? 1 : 0;
}
