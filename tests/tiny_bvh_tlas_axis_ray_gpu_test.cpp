// Rays with a zero in their direction, in a TLAS on the GPU (kernels/tlas.cl), against the TLAS on the CPU. Two sets: rays
// with one or two zeros in world space, and rays without a zero in world space that get one in the space of the instances
// they meet, which are rotated by 45 degrees. Nearest hit, also with TINYBVH_SHARED_WALK, and any hit, for each BLAS type that the GPU can run.
// Then the same rays for the older kernels: wavefront.cl on all triangles in one BVH, and raytracer.cl, which has its own TLAS.
// Limit: 5 in 10,000 rays may differ, for hits on an edge. Skipped when no OpenCL device is found.
// Usage: tiny_bvh_tlas_axis_ray_gpu_test [vendor], e.g. AMD.

#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#include "tiny_bvh_experimental.h"
#define SKIP_MESSAGEBOXA
#define TINY_OCL_IMPLEMENTATION
#include "tiny_ocl.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <sstream>
#include <string>
#include <vector>

using namespace tinybvh;
using namespace tinyocl;

struct GPUInstance { bvhvec4 inv[3]; uint32_t blasIdx, mask, instIdx, dummy; }; // struct Instance in common.cl
struct BLASDesc { uint32_t type, nodes, prims, more[5]; }; // struct BLASDesc there
static const uint32_t TRIS = 400, CURVES = 300, INSTANCES = 60, RAYS = 16384; // RAYS: per set

static float Rnd() { static uint32_t s = 0x12345678; s ^= s << 13, s ^= s >> 17, s ^= s << 5; return (s >> 8) / 16777216.0f; }
static bvhvec3 Rnd3() { const float x = Rnd() - 0.5f, y = Rnd() - 0.5f; return bvhvec3( x, y, Rnd() - 0.5f ); }
static Buffer* Upload( const void* data, const size_t bytes )
{
	static uint32_t none[16] = {};
	Buffer* b = bytes ? new Buffer( (uint32_t)bytes, (void*)data ) : new Buffer( sizeof( none ), none );
	b->CopyToDevice();
	return b;
}

// A sphere of radius 0.5 with bumps
static void BuildDisplaced( BVH_Displaced& b )
{
	const uint32_t S = 12, R = 6, SIZE = 64;
	static std::vector<bvhvec4> P;
	static std::vector<bvhvec3> N;
	static std::vector<bvhvec2> UV;
	static std::vector<uint32_t> idx;
	static std::vector<float> heights;
	auto add = [&]( const uint32_t s, const uint32_t r )
	{
		const float th = 3.14159265f * r / R, ph = 6.2831853f * (s % S) / S;
		const bvhvec3 n = r == 0 ? bvhvec3( 0, 1, 0 ) : r == R ? bvhvec3( 0, -1, 0 ) : bvhvec3( sinf( th ) * cosf( ph ), cosf( th ), sinf( th ) * sinf( ph ) );
		idx.push_back( (uint32_t)P.size() ), P.push_back( bvhvec4( n * 0.5f, 0 ) ), N.push_back( n ), UV.push_back( bvhvec2( (float)s / S, (float)r / R ) );
	};
	for (uint32_t r = 0; r < R; r++) for (uint32_t s = 0; s < S; s++)
	{
		if (r > 0) add( s, r ), add( s + 1, r ), add( s, r + 1 );
		if (r < R - 1) add( s + 1, r ), add( s + 1, r + 1 ), add( s, r + 1 );
	}
	for (uint32_t y = 0; y < SIZE; y++) for (uint32_t x = 0; x < SIZE; x++)
		heights.push_back( 0.5f + 0.5f * sinf( 6.2831853f * 3 * x / SIZE ) * sinf( 6.2831853f * 2 * y / SIZE ) );
	b.displacementSettings.level = 3, b.displacementSettings.heightScale = 0.05f;
	b.Build( P.data(), N.data(), UV.data(), (uint32_t)P.size(), idx.data(), (uint32_t)idx.size() / 3, heights.data(), SIZE, SIZE );
}

int main( int argc, char** argv )
{
	setvbuf( stdout, 0, _IONBF, 0 );
	if (!Kernel::InitCL( argc > 1 ? argv[1] : 0 )) { printf( "no OpenCL device - skipped\nall tests passed\n" ); return 0; }
	// the objects, each about one unit in size: loose triangles in four layouts, a hollow voxel ball, hair, a displaced sphere
	std::vector<bvhvec4> verts, curves;
	for (uint32_t i = 0; i < TRIS; i++)
	{
		const bvhvec3 c = Rnd3();
		for (int k = 0; k < 3; k++) verts.push_back( bvhvec4( c + 0.3f * Rnd3(), 0 ) );
	}
	for (uint32_t i = 0; i < CURVES; i++)
	{
		const bvhvec3 p = Rnd3(), d = 0.3f * Rnd3();
		for (int k = 0; k < 4; k++) curves.push_back( bvhvec4( p + d * (float)k + 0.05f * Rnd3(), 0.02f ) );
	}
	BVH bvh;
	BVH_GPU bvhGPU;
	BVH8_CWBVH cwbvh;
	BVH4_AMD_HW hw4;
	CWBVH8_AMD_HW hw8;
	BVH_Hair hair;
	BVH_Displaced displaced;
	static VoxelSet voxels;
	bvh.Build( verts.data(), TRIS ), bvhGPU.Build( verts.data(), TRIS ), cwbvh.Build( verts.data(), TRIS );
	hw4.Build( verts.data(), TRIS ), hw8.Build( verts.data(), TRIS );
	hair.Build( curves.data(), CURVES );
	BuildDisplaced( displaced );
	const int dim = VoxelSet::objectDim;
	for (int z = 0; z < dim; z++) for (int y = 0; y < dim; y++) for (int x = 0; x < dim; x++)
	{
		const float r = tinybvh_length( bvhvec3( x + 0.5f, y + 0.5f, z + 0.5f ) * (1.0f / dim) - bvhvec3( 0.5f ) );
		if (r > 0.4f && r < 0.45f) voxels.Set( x, y, z, 1 );
	}
	voxels.UpdateTopGrid();
	// the data of the types with pools of their own
	std::vector<uint32_t> grids( voxels.GetTopGrid(), voxels.GetTopGrid() + 16 );
	grids.insert( grids.end(), voxels.GetGrid(), voxels.GetGrid() + 32 * 32 * 32 );
	std::vector<uint32_t> table( ((size_t)hair.PieceCount() * 2 + 3) & ~(size_t)3 );
	memcpy( table.data(), hair.GetPieceTable(), (size_t)hair.PieceCount() * 8 );
	std::vector<bvhvec4> disp;
	auto append = [&]( const void* data, const uint64_t bytes ) -> uint32_t
	{
		const size_t first = disp.size();
		disp.resize( first + (size_t)((bytes + 15) / 16), bvhvec4( 0 ) );
		if (bytes) memcpy( (void*)(disp.data() + first), data, (size_t)bytes );
		return (uint32_t)first;
	};
	BLASDesc dispDesc = { 6, 0, 0, { 0, 0, 0, 0, 0 } }; // see traverse_displaced.cl
	const bool items = displaced.GPUItemCount() > 0;
	dispDesc.nodes = items ? append( displaced.GetGPUItemNodes(), displaced.GPUItemNodeBytes() ) : append( displaced.GetGPUNodes(), displaced.GPUNodeBytes() );
	dispDesc.more[0] = items ? append( displaced.GetGPUItems(), displaced.GPUItemBytes() ) : append( displaced.GetGPUFaceList(), displaced.GPUFaceListBytes() );
	dispDesc.prims = append( displaced.GetGPUFaces(), displaced.GPUFaceBytes() );
	dispDesc.more[1] = append( displaced.GetGPUBoxes(), displaced.GPUBoxBytes() );
	struct { uint32_t level, faces; float step, lo; } head = { displaced.Level(), displaced.triCount, displaced.H16Step(), displaced.H16Lo() };
	dispDesc.more[2] = append( &head, sizeof( head ) );
	std::vector<float> heights( (size_t)displaced.GPUHeightFloats() );
	displaced.GetGPUHeights( heights.data() );
	append( heights.data(), displaced.GPUHeightBytes() ); // right after the header
	dispDesc.more[3] = append( displaced.GetGPUCorners(), displaced.GPUCornerBytes() );
	// the options of the displaced kernel, without the ones that a TLAS sets per object, as #defines
	std::string dispDefines = "#define DISP_TREE_STACK " + std::to_string( displaced.GPUStackSize() ) + "\n", word;
	for (std::stringstream ss( displaced.GPUOptions() ); ss >> word;)
	{
		if (word.compare( 0, 2, "-D" ) || word.find( "TREE_L" ) != word.npos || word.find( "TREE_STACK" ) != word.npos ||
			word.find( "FACES" ) != word.npos || word.find( "BAKED" ) != word.npos) continue;
		const size_t eq = word.find( '=' );
		dispDefines += "#define " + (eq == word.npos ? word.substr( 2 ) + " 1" : word.substr( 2, eq - 2 ) + " " + word.substr( eq + 1 )) + "\n";
	}
	// the instances: a scale of 1 or 2 and a rotation: none, 90 degrees, or 45 degrees about x, y or z. The last has the exact
	// inverse x' = x - y, y' = x + y, so a direction with two equal components gets a zero.
	std::vector<BLASInstance> inst;
	for (uint32_t i = 0; i < INSTANCES; i++)
	{
		const int kind = i % 5, a = kind == 1 ? (int)(i / 5) % 3 : (kind + 1) % 3, b = (a + 1) % 3;
		const float s = i % 2 ? 1.0f : 2.0f;
		const bvhvec3 p = 9 * Rnd3();
		float T[16] = { s, 0, 0, p.x, 0, s, 0, p.y, 0, 0, s, p.z, 0, 0, 0, 1 };
		if (kind == 1) T[a * 5] = T[b * 5] = 0, T[a * 4 + b] = -s, T[b * 4 + a] = s;
		if (kind > 1) T[a * 5] = T[b * 5] = T[a * 4 + b] = 0.5f * s, T[b * 4 + a] = -0.5f * s;
		inst.push_back( BLASInstance( 0 ) ), memcpy( inst[i].transform.cell, T, sizeof( T ) );
	}
	// the rays, from anywhere in the scene. Any hit: up to a distance that about half of them reach.
	const uint32_t all = ~0u;
	const float SHORT_RAY = 2.0f;
	std::vector<bvhvec4> rays, shortRays;
	for (uint32_t i = 0; i < 2 * RAYS; i++)
	{
		const uint32_t axis = (uint32_t)(Rnd() * 3) % 3, b = (axis + 1) % 3, c = (axis + 2) % 3;
		auto sign = [] { return Rnd() < 0.5f ? -1.0f : 1.0f; };
		auto nonZero = [&] { const float s = sign(); return s * (0.1f + Rnd()); };
		float D[3];
		if (i < RAYS) D[axis] = sign() * 0.0f, D[b] = i & 1 ? sign() * 0.0f : Rnd() - 0.5f, D[c] = nonZero();
		else D[axis] = nonZero(), D[b] = nonZero(), D[c] = sign() * fabsf( D[b] );
		const bvhvec3 O = 10 * Rnd3(), dir = tinybvh_normalize( bvhvec3( D[0], D[1], D[2] ) );
		rays.push_back( bvhvec4( O, BVH_FAR ) ), rays.push_back( bvhvec4( dir, 0 ) ), memcpy( &rays.back().w, &all, 4 );
		shortRays.push_back( bvhvec4( O, SHORT_RAY ) ), shortRays.push_back( rays.back() );
	}
	Buffer* rayBuffer = Upload( rays.data(), rays.size() * 16 ), * shortBuffer = Upload( shortRays.data(), shortRays.size() * 16 );
	Buffer hitBuffer( 2 * RAYS * 16 ), wordBuffer( 2 * RAYS * 4 );
	Buffer* none = Upload( 0, 0 );
	// AMD's own runtime compiles the hardware layouts; others (rusticl on the same GPUs) do not
	char version[256] = {}, platformName[256] = {};
	cl_platform_id platform = 0;
	clGetDeviceInfo( Kernel::GetDeviceID(), CL_DEVICE_PLATFORM, sizeof( platform ), &platform, 0 );
	if (platform) clGetPlatformInfo( platform, CL_PLATFORM_VERSION, sizeof( version ) - 1, version, 0 );
	if (platform) clGetPlatformInfo( platform, CL_PLATFORM_NAME, sizeof( platformName ) - 1, platformName, 0 );
	const bool amdRuntime = strstr( version, "AMD-APP" ) != 0;
	// each type; its number is its BLASTYPE_ constant
	const char* name[7] = { "BVH_GPU", "BVH8_CWBVH", "BVH4_AMD_HW", "CWBVH8_AMD_HW", "VoxelSet", "BVH_Hair", "BVH_Displaced" };
	const char* define[7] = { "BLAS_AILALAINE", "BLAS_CWBVH", "BLAS_AMD_HW_BVH4", "BLAS_AMD_HW_CWBVH8", "BLAS_VOXELSET", "BLAS_HAIR", "BLAS_DISPLACED" };
	int failures = 0;
	std::vector<float> ref( 2 * RAYS );
	std::vector<uint32_t> refAny( 2 * RAYS );
	auto Report = [&]( const char* kernels, const int any, auto result ) // result( i ): the distance; any hit: 1 or 0
	{
		for (uint32_t set = 0; set < 2; set++)
		{
			uint32_t found = 0, lost = 0, other = 0;
			for (uint32_t i = set * RAYS; i < (set + 1) * RAYS; i++)
			{
				const float t = result( i );
				const bool cpu = any ? refAny[i] != 0 : ref[i] < BVH_FAR, gpu = any ? t == 1 : t < BVH_FAR;
				found += cpu;
				if (cpu && !gpu) lost++;
				else if (cpu != gpu || (any && t > 1) || (!any && cpu && fabsf( t - ref[i] ) > 1e-3f)) other++;
			}
			const bool ok = (lost + other) * 10000ull <= 5ull * RAYS && found > RAYS / 10;
			printf( "%-21s %-11s zero in %-14s %5u of %u rays hit, %5u lost, %4u with another result  %s\n", kernels, any ? "any hit," : "nearest hit,",
				set ? "instance space:" : "world space:", found, RAYS, lost, other, ok ? "ok" : "FAIL" );
			failures += !ok;
		}
	};
	auto Reference = [&]( const BVH& b ) // the CPU's hits
	{
		for (uint32_t i = 0; i < 2 * RAYS; i++)
		{
			const bvhvec3 O( rays[i * 2] ), D( rays[i * 2 + 1] );
			Ray r( O, D ), s( O, D, SHORT_RAY );
			r.D = s.D = D, r.rD = s.rD = tinybvh_safercp( D ); // the constructor normalizes: keep the GPU's direction
			refAny[i] = b.IsOccluded( s ), b.Intersect( r ), ref[i] = r.hit.t;
		}
	};
	for (uint32_t type = 0; type < 7; type++)
	{
		if ((type == 2 || type == 3) && !amdRuntime) continue;
		if (type == 2 && !(Kernel::isRDNA3 || Kernel::isRDNA35 || Kernel::isRDNA4)) continue;
		if (type == 3 && !Kernel::isRDNA4) continue;
		// the TLAS on the CPU, and its hits
		BVHBase* blas[1] = { type < 4 ? (BVHBase*)&bvh : type == 4 ? (BVHBase*)&voxels : type == 5 ? (BVHBase*)&hair : (BVHBase*)&displaced };
		BVH cpuTlas;
		cpuTlas.Build( inst.data(), INSTANCES, blas, 1 );
		Reference( cpuTlas );
		uint32_t zeros[2] = {};
		for (uint32_t i = 0; i < 2 * RAYS; i++)
		{
			const bvhvec3 D( rays[i * 2 + 1] );
			// set 0 has its zero in world space, set 1 only in the space of some instances
			auto hasZero = []( const bvhvec3& d ) { return d.x == 0 || d.y == 0 || d.z == 0; };
			bool inInstance = false;
			for (const BLASInstance& k : inst) inInstance |= hasZero( tinybvh_transform_vector( D, k.invTransform ) );
			zeros[i >= RAYS] += i < RAYS ? hasZero( D ) : inInstance && !hasZero( D );
		}
		if (zeros[0] != RAYS || zeros[1] != RAYS) { printf( "the rays have no zero: %u, %u of %u  FAIL\n", zeros[0], zeros[1], RAYS ); failures++; }
		// the data on the GPU
		BVH_GPU tlas;
		tlas.Build( inst.data(), INSTANCES, blas, 1 );
		std::vector<GPUInstance> records( tlas.bvh.idxCount );
		for (size_t k = 0; k < records.size(); k++)
		{
			const uint32_t i = tlas.bvh.primIdx[k];
			for (int r = 0; r < 3; r++) memcpy( (void*)&records[k].inv[r], &inst[i].invTransform[r * 4], 16 );
			records[k].blasIdx = 0, records[k].mask = inst[i].mask, records[k].instIdx = i, records[k].dummy = 0;
		}
		BLASDesc desc = { type, 0, 0, { 0, 0, 0, 0, 0 } };
		if (type == 6) desc = dispDesc;
		std::vector<Buffer*> own; // the pools of this type
		Buffer* pool[6] = { none, none, none, none, none, none }; // see BLAS_POOL_PARAMS
		auto add = [&]( const void* data, const size_t bytes ) { own.push_back( Upload( data, bytes ) ); return own.back(); };
		if (type == 0) pool[0] = add( bvhGPU.bvhNode, (size_t)bvhGPU.usedNodes * 64 ), pool[1] = add( bvhGPU.orderedVerts.data, (size_t)bvhGPU.orderedVerts.count * 16 );
		if (type == 1) pool[2] = add( cwbvh.bvh8Data, (size_t)cwbvh.usedBlocks * 16 ), pool[3] = add( cwbvh.bvh8Tris, (size_t)cwbvh.idxCount * 48 );
		if (type == 2) pool[4] = add( hw4.bvh4Data, (size_t)hw4.usedBlocks * 16 );
		if (type == 3) pool[5] = add( hw8.bvh8Data, (size_t)hw8.usedBlocks * 16 );
		if (type == 4) add( grids.data(), grids.size() * 4 ), add( voxels.GetBricks(), (size_t)voxels.GetUsedBricks() * 2048 );
		if (type == 5) add( hair.GetNodes(), (size_t)hair.usedNodes * sizeof( BVH_Hair::Node ) ), add( hair.GetPieces(), (size_t)hair.PieceCount() * sizeof( BVH_Hair::Capsule ) ),
			add( table.data(), table.size() * 4 ), add( hair.GetCurves(), (size_t)CURVES * 64 );
		if (type == 6) add( disp.data(), disp.size() * 16 );
		Buffer* tlasNodes = Upload( tlas.bvhNode, (size_t)tlas.usedNodes * 64 ), * instances = Upload( records.data(), records.size() * 64 ), * descs = Upload( &desc, 32 );
		std::string defines = type == 6 ? dispDefines : "";
		for (uint32_t i = 0; i < 7; i++) defines += std::string( "#define " ) + define[i] + (i == type ? " 1\n" : " 0\n");
		for (int test = 0; test < 3; test++)
		{
			const bool any = test == 1, shared = test == 2;
			Kernel k( "kernels/tlasblas.cl", any ? "batch_any_tlas_packed" : "batch_nearest_tlas_packed", (defines + (shared ? "#define TINYBVH_SHARED_WALK\n" : "")).c_str() );
			k.InitArgs();
			unsigned arg = 0;
			for (Buffer* b : { tlasNodes, instances, descs, pool[0], pool[1], pool[2], pool[3], pool[4], pool[5] }) k.S( arg++, b );
			if (type >= 4) for (Buffer* b : own) k.S( arg++, b );
			k.S( arg++, any ? shortBuffer : rayBuffer ), k.S( arg++, any ? &wordBuffer : &hitBuffer ), k.S( arg++, 2 * RAYS );
			const bvhvec4* hits = (bvhvec4*)hitBuffer.GetHostPtr();
			const uint32_t* words = (uint32_t*)wordBuffer.GetHostPtr();
			memset( (void*)hits, 0, 2 * RAYS * 16 ), memset( (void*)words, 0xee, 2 * RAYS * 4 ), hitBuffer.CopyToDevice(), wordBuffer.CopyToDevice();
			k.Run( 2 * RAYS, 64 ), hitBuffer.CopyFromDevice(), wordBuffer.CopyFromDevice();
			Report( shared ? (std::string( name[type] ) + ", shared").c_str() : name[type], any, [&]( const uint32_t i ) { return any ? (float)words[i] : hits[i].x; } );
		}
		for (Buffer* b : own) delete b;
		delete tlasNodes, delete instances, delete descs;
	}
	// the older kernels, with BVH_GPU. They keep data in program scope variables, which Mesa's rusticl does not support
	const bool rusticl = strstr( platformName, "rusticl" ) != 0;
	if (rusticl) printf( "wavefront.cl and raytracer.cl on rusticl: skipped (no program scope variables there)\n" );
	for (int tracer = 0; tracer < (rusticl ? 0 : 2); tracer++)
	{
		std::vector<bvhvec4> world; // wavefront.cl: all triangles in one BVH, so no ray gets a zero from an instance
		for (BLASInstance& k : inst) for (const bvhvec4& v : verts) world.push_back( tinybvh_transform_point( v, k.transform ) );
		BVHBase* blas[1] = { &bvh };
		BVH cpu, top;
		BVH_GPU one, tlas;
		cpu.Build( world.data(), (uint32_t)world.size() / 3 ), one.Build( world.data(), (uint32_t)world.size() / 3 );
		top.Build( inst.data(), INSTANCES, blas, 1 ), tlas.Build( inst.data(), INSTANCES, blas, 1 );
		Reference( tracer ? top : cpu );
		const BVH_GPU& b = tracer ? bvhGPU : one;
		std::vector<bvhvec4> paths, shadows; // PathState and Potential in wavefront.cl
		for (uint32_t i = 0; i < 2 * RAYS; i++)
		{
			bvhvec4 O = rays[i * 2], D = rays[i * 2 + 1], S = D;
			D.w = BVH_FAR, S.w = SHORT_RAY, memcpy( &O.w, &i, 4 );
			for (const bvhvec4& v : { O, O, D, O }) paths.push_back( v );
			for (const bvhvec4& v : { bvhvec4( 1 ), O, S }) shadows.push_back( v );
		}
		std::vector<bvhvec4> zero( 2 * RAYS, bvhvec4( 0 ) );
		const uint32_t desc[8] = { 0, 0, 0, 0, 0x99999999, 0, 0, 2 }; // struct BLASDesc in raytracer.cl: no opacity map, BVH_GPU
		Buffer* data[9] = { Upload( b.bvhNode, (size_t)b.usedNodes * 64 ), Upload( b.orderedVerts.data, (size_t)b.orderedVerts.count * 16 ), Upload( paths.data(), paths.size() * 16 ),
			Upload( shadows.data(), shadows.size() * 16 ), Upload( zero.data(), zero.size() * 16 ), Upload( tlas.bvhNode, (size_t)tlas.usedNodes * 64 ),
			Upload( tlas.bvh.primIdx, (size_t)tlas.bvh.idxCount * 4 ), Upload( inst.data(), inst.size() * sizeof( BLASInstance ) ), Upload( desc, 32 ) };
		for (int any = 0; any < 2; any++)
		{
			const char* file = "tests/tiny_bvh_tlas_axis_ray_gpu_test.cl", * defines = tracer ? "#define RAYTRACER\n" : "";
			Kernel set( file, "test_set", defines ), trace( file, tracer ? "test_trace" : any ? "Connect" : "Extend", defines );
			if (tracer) set.SetArguments( data[0], data[1], data[5], data[6], data[7], data[8] ); else set.SetArguments( data[0], data[1], any ? 0 : 2 * RAYS, any ? 2 * RAYS : 0 );
			if (tracer) trace.SetArguments( data[2], data[3], data[4], any ); else if (any) trace.SetArguments( data[4], data[3] ); else trace.SetArguments( data[2] );
			set.Run( 64, 64 ), trace.Run( 2 * RAYS, 64 );
			data[any ? 4 : 2]->CopyFromDevice();
			const bvhvec4* out = (bvhvec4*)data[any ? 4 : 2]->GetHostPtr(); // the accumulator holds 1 for a ray without a hit
			Report( tracer ? "raytracer.cl" : "wavefront.cl", any, [&]( const uint32_t i ) { return any ? 1 - out[i].x : out[i * 4 + 3].x; } );
		}
		for (Buffer* d : data) delete d;
	}
	delete rayBuffer, delete shortBuffer, delete none;
	if (failures) printf( "%i tests FAILED\n", failures ); else printf( "all tests passed\n" );
	return failures ? 1 : 0;
}
