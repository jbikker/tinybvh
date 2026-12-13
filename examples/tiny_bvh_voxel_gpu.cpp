// tiny_bvh_voxel_gpu.cpp
//
// Headless test for VoxelSet BLASses in kernels/tlasblas.cl (BLAS_VOXELSET 1).
// Three scenes share one camera: triangles only (a CWBVH Sponza plus BVH_GPU
// bunnies), voxels only (rotated and scaled legocar and rock VoxelSets) and both
// mixed. Each scene is traced with primary rays and with shadow rays towards a
// light, on the GPU and with the CPU TLAS, and every hit is compared. With a
// round count above zero the kernels are then timed, interleaved per round.
//
// Usage: tiny_bvh_voxel_gpu [vendor] [rounds] [image.ppm]   (vendor e.g. AMD, NVIDIA, rusticl)

#define NO_DOUBLE_PRECISION_SUPPORT
#define TINYBVH_IMPLEMENTATION
#define INST_IDX_BITS 8 // 256 instances; the kernel's INST_IDX_SHFT defaults to 24
#include "tiny_bvh.h"
#define TINY_OCL_IMPLEMENTATION
#define SKIP_MESSAGEBOXA // headless: errors go to stderr
#include "tiny_ocl.h"
#ifdef _WIN32
#include <zlib.h>
#endif

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <fstream>
#include <thread>
#include <vector>

using namespace tinybvh;
using namespace tinyocl;

#define SCRWIDTH 1280
#define SCRHEIGHT 720
#define LAUNCHES 20 // per configuration per round; the fastest one counts

// ============================================================================
//
//        G P U T L A S
//
// Converts a TLAS in BVH_GPU layout plus its BLASses into the buffers that
// kernels/tlasblas.cl consumes; as in tiny_bvh_tlas_gpu.cpp, plus VoxelSet.
//
// ============================================================================

// 64-byte GPU instance record, matching 'struct Instance' in kernels/tlasblas.cl (tom-037): rows 0-2 of
// BLASInstance::invTransform (affine: the fourth row must be 0, 0, 0, w), BLAS index, mask, instance index. One record per TLAS leaf slot, in leaf
// order, so the kernel reads no index array and touches a third of the 192 bytes of a BLASInstance.
struct GPUInstance
{
	bvhvec4 inv[3];
	uint32_t blasIdx, mask, instIdx, dummy;
};
static_assert(sizeof( GPUInstance ) == 64, "GPUInstance must be 64 bytes." );

// PackInstances: writes tlas.bvh.idxCount records to 'out'.
static void PackInstances( const BVH_GPU& tlas, const BLASInstance* inst, GPUInstance* out )
{
	for (uint32_t k = 0; k < (uint32_t)tlas.bvh.idxCount; k++)
	{
		const uint32_t i = tlas.bvh.primIdx[k];
		const BLASInstance& b = inst[i];
		GPUInstance& r = out[k];
		// the CPU divides by the fourth row's w, which BLASInstance::InvertTransform leaves at 1 plus rounding: fold it in
		const float w = b.invTransform[15];
		for (int row = 0; row < 3; row++) r.inv[row] = bvhvec4( b.invTransform[row * 4], b.invTransform[row * 4 + 1],
			b.invTransform[row * 4 + 2], b.invTransform[row * 4 + 3] ) * (1 / w);
		r.blasIdx = (uint32_t)b.blasIdx, r.mask = b.mask, r.instIdx = i, r.dummy = 0;
	}
}

class GPUTLAS
{
public:
	// keep in sync with the BLASTYPE_ defines in tlasblas.cl
	enum { BLASTYPE_AILALAINE = 0, BLASTYPE_CWBVH = 1, BLASTYPE_AMD_HW_BVH4 = 2, BLASTYPE_AMD_HW_CWBVH8 = 3, BLASTYPE_VOXELSET = 4 };
	struct BLASDesc
	{
		uint32_t blasType = 0;
		uint32_t nodeOffset = 0; // in 16-byte blocks; VoxelSet: top grid bits + brick grid
		uint32_t primOffset = 0; // in 16-byte blocks; VoxelSet: bricks
		uint32_t dummy[5] = {};
	};
	~GPUTLAS() { Clear(); }
	bool Build( BVH_GPU& tlas, BLASInstance* instances, uint32_t instCount, BVHBase** blasList, uint32_t blasCount );
	// voxelPools: the kernel was compiled with BLAS_VOXELSET 1 and takes two more pools
	void SetArgs( Kernel& kernel, bool voxelPools, Buffer* rays, Buffer* out, uint32_t rayCount )
	{
		if (voxelPools) kernel.SetArguments( tlasNodeBuf, instBuf, descBuf, alNodeBuf, alTriBuf,
			cwNodeBuf, cwTriBuf, amd4Buf, amd8Buf, vxGridBuf, vxBrickBuf, rays, out, rayCount );
		else kernel.SetArguments( tlasNodeBuf, instBuf, descBuf, alNodeBuf, alTriBuf,
			cwNodeBuf, cwTriBuf, amd4Buf, amd8Buf, rays, out, rayCount );
	}
	void Clear();
	Buffer* tlasNodeBuf = 0, * instBuf = 0, * descBuf = 0;
	Buffer* alNodeBuf = 0, * alTriBuf = 0, * cwNodeBuf = 0, * cwTriBuf = 0, * amd4Buf = 0, * amd8Buf = 0;
	Buffer* vxGridBuf = 0, * vxBrickBuf = 0;
	uint64_t voxelBytes = 0;
private:
	struct Pool
	{
		bvhvec4* data = 0;
		uint32_t blocks = 0, capacity = 0;
		uint32_t Append( const void* src, uint32_t srcBlocks );
		void Reserve( uint32_t n );
		void Free() { tinybvh::free64( data ), data = 0, blocks = capacity = 0; }
	};
	static const uint32_t CHUNK_ALIGN = 8; // 128 bytes, for the AMD layouts
	Pool alNodes, alTris, cwNodes, cwTris, amd4, amd8, vxGrids, vxBricks;
	BLASDesc* desc = 0;
	static Buffer* MakeBuffer( void* data, uint32_t bytes );
	static Buffer* MakePoolBuffer( Pool& pool );
};

uint32_t GPUTLAS::Pool::Append( const void* src, uint32_t srcBlocks )
{
	const uint32_t start = blocks;
	Reserve( start + srcBlocks );
	memcpy( data + start, src, (size_t)srcBlocks * 16 );
	blocks = start + srcBlocks;
	const uint32_t padded = (blocks + CHUNK_ALIGN - 1) & ~(CHUNK_ALIGN - 1);
	Reserve( padded );
	memset( data + blocks, 0, (size_t)(padded - blocks) * 16 );
	blocks = padded;
	return start;
}

void GPUTLAS::Pool::Reserve( uint32_t n )
{
	if (n <= capacity) return;
	uint32_t newCapacity = tinybvh_max( n, tinybvh_max( 64u, capacity * 2 ) );
	bvhvec4* newData = (bvhvec4*)tinybvh::malloc64( (size_t)newCapacity * 16 );
	if (data) memcpy( newData, data, (size_t)blocks * 16 ), tinybvh::free64( data );
	data = newData, capacity = newCapacity;
}

Buffer* GPUTLAS::MakeBuffer( void* data, uint32_t bytes )
{
	Buffer* buffer = new Buffer( bytes, data );
	buffer->CopyToDevice();
	return buffer;
}

Buffer* GPUTLAS::MakePoolBuffer( Pool& pool )
{
	if (pool.blocks == 0) pool.Reserve( 1 ), memset( pool.data, 0, 16 ), pool.blocks = 1;
	return MakeBuffer( pool.data, pool.blocks * 16 );
}

bool GPUTLAS::Build( BVH_GPU& tlas, BLASInstance* inst, uint32_t /* instCount: one record per TLAS leaf slot instead */, BVHBase** blasList, uint32_t blasCount )
{
	static_assert(sizeof( BLASInstance ) == 192, "BLASInstance must be 192 bytes." );
	static_assert(sizeof( BLASDesc ) == 32, "BLASDesc must be 32 bytes." );
	static_assert(INST_IDX_SHFT == 24, "tlasblas.cl defaults to INST_IDX_SHFT 24." );
	static_assert(VoxelSet::objectDim == 256, "tlasblas.cl assumes 256^3 VoxelSets." );
	Clear();
	desc = new BLASDesc[blasCount];
	for (uint32_t i = 0; i < blasCount; i++)
	{
		BVHBase* blas = blasList[i];
		if (blas->layout == LAYOUT_BVH_GPU)
		{
			BVH_GPU* b = (BVH_GPU*)blas;
			if (b->orderedVerts.stride != sizeof( bvhvec4 )) return false;
			desc[i].blasType = BLASTYPE_AILALAINE;
			desc[i].nodeOffset = alNodes.Append( b->bvhNode, (uint32_t)b->usedNodes * 4 );
			desc[i].primOffset = alTris.Append( b->orderedVerts.data, b->orderedVerts.count );
		}
		else if (blas->layout == LAYOUT_CWBVH)
		{
			BVH8_CWBVH* b = (BVH8_CWBVH*)blas;
			desc[i].blasType = BLASTYPE_CWBVH;
			desc[i].nodeOffset = cwNodes.Append( b->bvh8Data, b->usedBlocks );
			desc[i].primOffset = cwTris.Append( b->bvh8Tris, b->usedTriBlocks );
		}
		else if (blas->layout == LAYOUT_VOXELSET)
		{
			// top grid: 8^3 bits = 16 words = 4 blocks; brick grid: 32^3 words; bricks: 512 words each
			VoxelSet* v = (VoxelSet*)blas;
			const uint32_t topWords = 16, gridWords = 32 * 32 * 32;
			std::vector<uint32_t> grids( topWords + gridWords );
			memcpy( grids.data(), v->GetTopGrid(), topWords * 4 );
			memcpy( grids.data() + topWords, v->GetGrid(), gridWords * 4 );
			desc[i].blasType = BLASTYPE_VOXELSET;
			desc[i].nodeOffset = vxGrids.Append( grids.data(), (topWords + gridWords) / 4 );
			desc[i].primOffset = vxBricks.Append( v->GetBricks(), v->GetUsedBricks() * 128 );
		}
		else
		{
			fprintf( stderr, "GPUTLAS: BLAS %u has layout %i, which this test does not upload.\n", i, (int)blas->layout );
			return false;
		}
	}
	tlasNodeBuf = MakeBuffer( tlas.bvhNode, (uint32_t)tlas.usedNodes * 64 );
	std::vector<GPUInstance> gpuInst( tlas.bvh.idxCount );
	PackInstances( tlas, inst, gpuInst.data() );
	instBuf = new Buffer( (uint32_t)(gpuInst.size() * sizeof( GPUInstance )), gpuInst.data(), Buffer::DEVICEONLY ); // copied at creation
	descBuf = MakeBuffer( desc, blasCount * (uint32_t)sizeof( BLASDesc ) );
	alNodeBuf = MakePoolBuffer( alNodes ), alTriBuf = MakePoolBuffer( alTris );
	cwNodeBuf = MakePoolBuffer( cwNodes ), cwTriBuf = MakePoolBuffer( cwTris );
	amd4Buf = MakePoolBuffer( amd4 ), amd8Buf = MakePoolBuffer( amd8 );
	vxGridBuf = MakePoolBuffer( vxGrids ), vxBrickBuf = MakePoolBuffer( vxBricks );
	voxelBytes = ((uint64_t)vxGrids.blocks + vxBricks.blocks) * 16;
	return true;
}

void GPUTLAS::Clear()
{
	delete tlasNodeBuf, delete instBuf, delete descBuf;
	delete alNodeBuf, delete alTriBuf, delete cwNodeBuf, delete cwTriBuf, delete amd4Buf, delete amd8Buf;
	delete vxGridBuf, delete vxBrickBuf;
	tlasNodeBuf = instBuf = descBuf = 0;
	alNodeBuf = alTriBuf = cwNodeBuf = cwTriBuf = amd4Buf = amd8Buf = vxGridBuf = vxBrickBuf = 0;
	alNodes.Free(), alTris.Free(), cwNodes.Free(), cwTris.Free(), amd4.Free(), amd8.Free();
	vxGrids.Free(), vxBricks.Free();
	delete[] desc, desc = 0;
}

// ============================================================================
//
//        S C E N E S
//
// ============================================================================

static bvhvec4* LoadMesh( const char* file, uint32_t& triCount )
{
	std::fstream s{ file, s.binary | s.in };
	int count = 0;
	s.read( (char*)&count, 4 );
	if (!s || count <= 0) { fprintf( stderr, "cannot read %s\n", file ); exit( 1 ); }
	bvhvec4* verts = (bvhvec4*)tinybvh::malloc64( (size_t)count * 48 );
	s.read( (char*)verts, (size_t)count * 48 );
	triCount = (uint32_t)count;
	return verts;
}

// voxel files: int3 size, then size.x * size.y * size.z uint32 values, gzipped
static void LoadVoxels( const char* file, VoxelSet& voxels )
{
	std::vector<uint32_t> data;
	int size[3] = {};
#ifdef _WIN32
	gzFile f = gzopen( file, "rb" );
	if (!f || gzread( f, size, 12 ) != 12) { fprintf( stderr, "cannot read %s\n", file ); exit( 1 ); }
	data.resize( (size_t)size[0] * size[1] * size[2] );
	gzread( f, data.data(), (unsigned)(data.size() * 4) );
	gzclose( f );
#else
	char cmd[512];
	snprintf( cmd, sizeof( cmd ), "gzip -dc \"%s\"", file ); // no zlib dependency on Linux
	FILE* f = popen( cmd, "r" );
	if (!f || fread( size, 4, 3, f ) != 3) { fprintf( stderr, "cannot read %s\n", file ); exit( 1 ); }
	data.resize( (size_t)size[0] * size[1] * size[2] );
	if (fread( data.data(), 4, data.size(), f ) != data.size()) { fprintf( stderr, "short read %s\n", file ); exit( 1 ); }
	pclose( f );
#endif
	const int dim = VoxelSet::objectDim;
	for (int z = 0; z < tinybvh_min( size[2], dim ); z++) for (int y = 0; y < tinybvh_min( size[1], dim ); y++)
		for (int x = 0; x < tinybvh_min( size[0], dim ); x++)
		{
			const uint32_t v = data[x + (size_t)y * size[0] + (size_t)z * size[0] * size[1]];
			if (v) voxels.Set( x, y, z, v );
		}
	voxels.UpdateTopGrid();
}

static bvhmat4 MakeTransform( const bvhvec3& pos, float yaw, float tilt, const bvhvec3& scale )
{
	// scale, then tilt around z, then yaw around y, then translate
	const float cy = cosf( yaw ), sy = sinf( yaw ), ct = cosf( tilt ), st = sinf( tilt );
	const float R[9] = { cy * ct, -cy * st, sy, st, ct, 0, -sy * ct, sy * st, cy };
	bvhmat4 T;
	for (int r = 0; r < 3; r++)
	{
		T[r * 4 + 0] = R[r * 3 + 0] * scale.x, T[r * 4 + 1] = R[r * 3 + 1] * scale.y, T[r * 4 + 2] = R[r * 3 + 2] * scale.z;
		T[r * 4 + 3] = pos[r];
	}
	T[12] = T[13] = T[14] = 0, T[15] = 1;
	return T;
}

// One scene: the CPU TLAS over CPU BLASses (the reference), and the same instances
// in a BVH_GPU TLAS over GPU BLASses. The VoxelSets serve both.
struct Scene
{
	const char* name = "";
	std::vector<BLASInstance> inst;
	BVH cpuTlas;
	BVH_GPU gpuTlas;
	GPUTLAS gpu;
};

// BLAS indices: 0 sponza, 1 bunny, 2 legocar, 3 rock
static BVH sponzaCpu, bunnyCpu;
static BVH8_CWBVH sponzaGpu;
static BVH_GPU bunnyGpu;
static VoxelSet legocar, rock;
static BVHBase* cpuBlas[4] = { &sponzaCpu, &bunnyCpu, &legocar, &rock };
static BVHBase* gpuBlas[4] = { &sponzaGpu, &bunnyGpu, &legocar, &rock };

static void AddTriangleInstances( std::vector<BLASInstance>& list )
{
	list.push_back( BLASInstance( 0 ) );
	for (int i = 0; i < 4; i++)
	{
		BLASInstance b( 1 );
		b.transform = MakeTransform( bvhvec3( -14.0f + i * 12, 0.5f, (i & 1) ? 3.5f : -3.5f ), i * 1.1f, 0, bvhvec3( 0.4f ) );
		list.push_back( b );
	}
}

static void AddVoxelInstances( std::vector<BLASInstance>& list )
{
	// cars: 128^3 voxels in the corner of the unit cube, so scale 8 gives about 4 units
	for (int i = 0; i < 6; i++)
	{
		BLASInstance c( 2 );
		const float s = 7.0f + i;
		const float tilt = i == 4 ? 0.5f : 0; // one tilted car
		const bvhvec3 scale = i == 5 ? bvhvec3( s, s * 0.6f, s * 1.4f ) : bvhvec3( s ); // one stretched car
		c.transform = MakeTransform( bvhvec3( -32.0f + i * 12, 0, (i & 1) ? -2.0f : 2.0f ), 0.4f + i * 0.9f, tilt, scale );
		list.push_back( c );
	}
	// rocks: 48^3 voxels, scale 16 gives 3 units
	for (int i = 0; i < 8; i++)
	{
		BLASInstance r( 3 );
		r.transform = MakeTransform( bvhvec3( -24.0f + i * 7, 0, (i & 1) ? 4.0f : -5.0f ), i * 0.7f, 0.2f * (i % 3), bvhvec3( 16 ) );
		list.push_back( r );
	}
}

static void BuildScene( Scene& s )
{
	s.cpuTlas.Build( s.inst.data(), (uint32_t)s.inst.size(), cpuBlas, 4 );
	s.gpuTlas.Build( s.inst.data(), (uint32_t)s.inst.size(), cpuBlas, 4 ); // same bounds, so the same tree
	if (!s.gpu.Build( s.gpuTlas, s.inst.data(), (uint32_t)s.inst.size(), gpuBlas, 4 )) exit( 1 );
}

// ============================================================================
//
//        R A Y S ,   V E R I F I C A T I O N ,   T I M I N G
//
// ============================================================================

// packed ray for the _packed kernels: O.xyz, tmax; D.xyz, mask bits
struct PackedRay { bvhvec4 O, D; };

static const bvhvec3 eye( -30, 8, 0.5f ), lightPos( 4, 70, 3 );
static const bvhvec3 view = tinybvh_normalize( bvhvec3( 1, -0.25f, 0.02f ) );

static void PrimaryRays( std::vector<PackedRay>& rays )
{
	const bvhvec3 right = tinybvh_normalize( tinybvh_cross( view, bvhvec3( 0, 1, 0 ) ) );
	const bvhvec3 up = (float)SCRHEIGHT / SCRWIDTH * tinybvh_cross( right, view );
	const bvhvec3 C = eye + 1.0f * view, p1 = C - right + up, p2 = C + right + up, p3 = C - right - up;
	rays.resize( SCRWIDTH * SCRHEIGHT );
	for (int y = 0; y < SCRHEIGHT; y++) for (int x = 0; x < SCRWIDTH; x++)
	{
		const float u = (x + 0.5f) / SCRWIDTH, v = (y + 0.5f) / SCRHEIGHT;
		const bvhvec3 D = tinybvh_normalize( p1 + u * (p2 - p1) + v * (p3 - p1) - eye );
		rays[x + y * SCRWIDTH] = { bvhvec4( eye, BVH_FAR ), bvhvec4( D, tinybvh_as_float( (uint32_t)RAY_MASK_INTERSECT_ALL ) ) };
	}
}

template <typename F> static void ParallelFor( uint32_t n, const F& fn )
{
	std::atomic<uint32_t> next( 0 );
	auto worker = [&]() { for (uint32_t i; (i = next.fetch_add( 4096 )) < n; ) for (uint32_t j = i; j < tinybvh_min( n, i + 4096 ); j++) fn( j ); };
	std::vector<std::thread> threads;
	const uint32_t count = tinybvh_max( 1u, std::thread::hardware_concurrency() );
	for (uint32_t t = 0; t < count; t++) threads.emplace_back( worker );
	for (auto& t : threads) t.join();
}

static uint32_t Pad( uint32_t n ) { return (n + 63) & ~63u; }

struct Kernels
{
	Kernel* nearest = 0, * any = 0;
	bool voxels = false;
};

static void RunNearest( Kernels& k, Scene& s, Buffer* rays, Buffer* hits, uint32_t n, cl_event* e = 0 )
{
	s.gpu.SetArgs( *k.nearest, k.voxels, rays, hits, n );
	k.nearest->Run( Pad( n ), 64, 0, e );
}

static void RunAny( Kernels& k, Scene& s, Buffer* rays, Buffer* occ, uint32_t n, cl_event* e = 0 )
{
	s.gpu.SetArgs( *k.any, k.voxels, rays, occ, n );
	k.any->Run( Pad( n ), 64, 0, e );
}

// GPU vs CPU, nearest hit: returns the mismatch count; prints the first few
static uint32_t VerifyNearest( Scene& s, const std::vector<PackedRay>& rays, const bvhvec4* hits, std::vector<Ray>& cpu )
{
	const uint32_t n = (uint32_t)rays.size();
	cpu.resize( n );
	ParallelFor( n, [&]( uint32_t i ) {
		cpu[i] = Ray( bvhvec3( rays[i].O ), bvhvec3( rays[i].D ), rays[i].O.w );
		s.cpuTlas.Intersect( cpu[i] );
	} );
	uint32_t bad = 0, hitCount = 0, voxelHits = 0, missHit = 0, primDiff = 0, tDiff = 0, ties = 0;
	float maxRel = 0;
	for (uint32_t i = 0; i < n; i++)
	{
		const Ray& r = cpu[i];
		const bool cpuHit = r.hit.t < BVH_FAR, gpuHit = hits[i].x < BVH_FAR;
		const uint32_t gpuPrim = tinybvh_as_uint( hits[i].w );
		bool ok = cpuHit == gpuHit;
		if (!ok) missHit++;
		else if (cpuHit)
		{
			hitCount++;
			const uint32_t instIdx = r.hit.prim >> INST_IDX_SHFT;
			if (s.inst[instIdx].blasIdx >= 2) voxelHits++;
			const float rel = fabsf( hits[i].x - r.hit.t ) / tinybvh_max( 1.0f, r.hit.t );
			maxRel = tinybvh_max( maxRel, rel );
			const bool sameInst = (gpuPrim >> INST_IDX_SHFT) == instIdx;
			if (gpuPrim != r.hit.prim && sameInst && s.inst[instIdx].blasIdx < 2 && rel < 1e-5f) ties++; // shared edge
			else if (gpuPrim != r.hit.prim) ok = false, primDiff++;
			else if (rel > 1e-4f) ok = false, tDiff++;
		}
		if (!ok && bad++ < 4) printf( "  %s ray %u: gpu t %.6f prim %08x, cpu t %.6f prim %08x\n", s.name, i,
			hits[i].x, gpuPrim, r.hit.t, r.hit.prim );
	}
	printf( "verify %s nearest: %u rays, %u hits (%u voxel), mismatches %u (hit/miss %u, prim %u, t %u), "
		"edge ties %u, max rel dt %.2e\n", s.name, n, hitCount, voxelHits, bad, missHit, primDiff, tDiff, ties, maxRel );
	return bad;
}

// shadow rays from the CPU primary hits towards the light
static void ShadowRays( const std::vector<Ray>& primary, std::vector<PackedRay>& rays )
{
	rays.clear();
	for (const Ray& r : primary) if (r.hit.t < BVH_FAR)
	{
		const bvhvec3 I = r.O + r.hit.t * r.D;
		bvhvec3 L = lightPos - I;
		const float d = tinybvh_length( L );
		L *= 1.0f / d;
		rays.push_back( { bvhvec4( I + L * 1e-3f, d - 2e-3f ), bvhvec4( L, tinybvh_as_float( (uint32_t)RAY_MASK_INTERSECT_ALL ) ) } );
	}
}

static uint32_t VerifyAny( Scene& s, const std::vector<PackedRay>& rays, const uint32_t* occ )
{
	const uint32_t n = (uint32_t)rays.size();
	std::vector<uint8_t> cpu( n );
	ParallelFor( n, [&]( uint32_t i ) {
		Ray r( bvhvec3( rays[i].O ), bvhvec3( rays[i].D ), rays[i].O.w );
		cpu[i] = s.cpuTlas.IsOccluded( r ) ? 1 : 0;
	} );
	uint32_t bad = 0, occluded = 0;
	for (uint32_t i = 0; i < n; i++)
	{
		occluded += cpu[i];
		if ((occ[i] != 0) != (cpu[i] != 0) && bad++ < 4) printf( "  %s shadow ray %u: gpu %u cpu %u\n", s.name, i, occ[i], cpu[i] );
	}
	printf( "verify %s any: %u rays, %u occluded, mismatches %u\n", s.name, n, occluded, bad );
	return bad;
}

static double EventMs( cl_event e )
{
	cl_ulong t0 = 0, t1 = 0;
	clWaitForEvents( 1, &e );
	clGetEventProfilingInfo( e, CL_PROFILING_COMMAND_START, sizeof( t0 ), &t0, 0 );
	clGetEventProfilingInfo( e, CL_PROFILING_COMMAND_END, sizeof( t1 ), &t1, 0 );
	clReleaseEvent( e );
	return (double)(t1 - t0) * 1e-6;
}

// AMD code objects carry msgpack metadata per kernel; print the register counts for the
// packed kernels. Other vendors' binaries do not have these keys, and print nothing.
static uint32_t MsgpackUint( const uint8_t* p )
{
	if (p[0] < 0x80) return p[0];
	if (p[0] == 0xcc) return p[1];
	if (p[0] == 0xcd) return (p[1] << 8) | p[2];
	if (p[0] == 0xce) return ((uint32_t)p[1] << 24) | (p[2] << 16) | (p[3] << 8) | p[4];
	return ~0u;
}

static void PrintKernelResources( Kernel* k, const char* label )
{
	size_t size = 0;
	clGetProgramInfo( k->GetProgram(), CL_PROGRAM_BINARY_SIZES, sizeof( size ), &size, 0 );
	if (size == 0) return;
	std::vector<uint8_t> bin( size + 64 );
	uint8_t* ptr = bin.data();
	clGetProgramInfo( k->GetProgram(), CL_PROGRAM_BINARIES, sizeof( ptr ), &ptr, 0 );
	auto find = [&]( const char* key, size_t from ) -> size_t {
		const size_t n = strlen( key );
		for (size_t i = from; i + n + 6 < size; i++) if (bin[i] == (0xa0 | n) && !memcmp( &bin[i + 1], key, n )) return i + 1 + n;
		return size;
	};
	// Each kernel map holds a .symbol "<name>.kd". Its keys are sorted, so .private_segment_fixed_size
	// and .sgpr_count come before .symbol, and .vgpr_count and .vgpr_spill_count after it.
	auto lastBefore = [&]( const char* key, size_t from, size_t to ) -> uint32_t {
		size_t best = size;
		for (size_t at = find( key, from ); at < to; at = find( key, at )) best = at;
		return best < size ? MsgpackUint( &bin[best] ) : ~0u;
	};
	auto firstAfter = [&]( const char* key, size_t from, size_t to ) -> uint32_t {
		const size_t at = find( key, from );
		return at < to ? MsgpackUint( &bin[at] ) : ~0u;
	};
	size_t prevSymbol = 0;
	for (size_t pos = find( ".symbol", 0 ); pos < size; prevSymbol = pos, pos = find( ".symbol", pos ))
	{
		const uint8_t* s = &bin[pos];
		const bool fix = (s[0] & 0xe0) == 0xa0;
		const uint32_t len = fix ? (s[0] & 31) : s[0] == 0xd9 ? s[1] : 0;
		const std::string name( (const char*)s + (fix ? 1 : 2), len );
		if (name.find( "_packed" ) == std::string::npos) continue;
		const size_t nextSymbol = find( ".symbol", pos );
		printf( "isa %s %s: vgpr %u sgpr %u vgpr spill %u scratch %u bytes\n", label, name.c_str(),
			firstAfter( ".vgpr_count", pos, nextSymbol ), lastBefore( ".sgpr_count", prevSymbol, pos ),
			firstAfter( ".vgpr_spill_count", pos, nextSymbol ), lastBefore( ".private_segment_fixed_size", prevSymbol, pos ) );
	}
}

struct Config
{
	const char* label;
	Kernels* k;
	Scene* s;
	bool shadow;
	Buffer* rays, * out;
	uint32_t n;
	std::vector<double> best = {}; // per round, ms
};

int main( int argc, char** argv )
{
	const char* vendor = argc > 1 ? argv[1] : 0;
	const int rounds = argc > 2 ? atoi( argv[2] ) : 0;
	if (!Kernel::InitCL( vendor )) { fprintf( stderr, "no OpenCL device\n" ); return 1; }
	char deviceName[256] = {};
	clGetDeviceInfo( Kernel::GetDevice(), CL_DEVICE_NAME, sizeof( deviceName ), deviceName, 0 );
	printf( "device: %s\n", deviceName );

	// BLASses
	uint32_t sponzaTris = 0, bunnyTris = 0;
	bvhvec4* sponza = LoadMesh( "./testdata/cryteksponza.bin", sponzaTris );
	bvhvec4* bunny = LoadMesh( "./testdata/bunny.bin", bunnyTris );
	sponzaCpu.Build( sponza, sponzaTris );
	bunnyCpu.Build( bunny, bunnyTris );
	sponzaGpu.BuildHQ( sponza, sponzaTris );
	bunnyGpu.Build( bunny, bunnyTris );
	LoadVoxels( "./testdata/voxels/legocar.bin", legocar );
	LoadVoxels( "./testdata/voxels/rock.bin", rock );
	printf( "blas: sponza %u tris (CWBVH), bunny %u tris (BVH_GPU), legocar %u bricks, rock %u bricks\n",
		sponzaTris, bunnyTris, legocar.GetUsedBricks() - 1, rock.GetUsedBricks() - 1 );

	// scenes
	static Scene scenes[3];
	scenes[0].name = "tri", AddTriangleInstances( scenes[0].inst );
	scenes[1].name = "voxel", AddVoxelInstances( scenes[1].inst );
	scenes[2].name = "mixed", AddTriangleInstances( scenes[2].inst ), AddVoxelInstances( scenes[2].inst );
	for (Scene& s : scenes) BuildScene( s );
	printf( "scenes: tri %zu, voxel %zu, mixed %zu instances; voxel pools %.1f MB\n", scenes[0].inst.size(),
		scenes[1].inst.size(), scenes[2].inst.size(), scenes[2].gpu.voxelBytes / 1048576.0 );

	// kernels: k0 is tlasblas.cl as shipped (BLAS_VOXELSET 0), k1 enables VoxelSet BLASses
	Kernels k0, k1;
	k0.nearest = new Kernel( "kernels/tlasblas.cl", "batch_nearest_tlas_packed" );
	k0.any = new Kernel( "kernels/tlasblas.cl", "batch_any_tlas_packed" );
	k1.nearest = new Kernel( "kernels/tlasblas.cl", "batch_nearest_tlas_packed", "#define BLAS_VOXELSET 1" );
	k1.any = new Kernel( "kernels/tlasblas.cl", "batch_any_tlas_packed", "#define BLAS_VOXELSET 1" );
	k1.voxels = true;
	PrintKernelResources( k0.nearest, "k0" ), PrintKernelResources( k1.nearest, "k1" );

	// rays and verification, per scene
	std::vector<PackedRay> primary, shadow[3];
	PrimaryRays( primary );
	const uint32_t primaryCount = (uint32_t)primary.size();
	Buffer* primaryBuf = new Buffer( primaryCount * 32, primary.data() );
	primaryBuf->CopyToDevice();
	std::vector<bvhvec4> hits( primaryCount );
	std::vector<uint32_t> occ( primaryCount );
	Buffer* hitBuf = new Buffer( primaryCount * 16, hits.data() );
	Buffer* occBuf = new Buffer( primaryCount * 4, occ.data() );
	Buffer* shadowBuf[3] = {};
	uint32_t mismatches = 0;
	std::vector<uint32_t> shadowOcc; // mixed scene, for the optional image
	for (int i = 0; i < 3; i++)
	{
		Scene& s = scenes[i];
		std::vector<Ray> cpu;
		RunNearest( k1, s, primaryBuf, hitBuf, primaryCount );
		hitBuf->CopyFromDevice();
		mismatches += VerifyNearest( s, primary, hits.data(), cpu );
		ShadowRays( cpu, shadow[i] );
		const uint32_t n = (uint32_t)shadow[i].size();
		shadowBuf[i] = new Buffer( tinybvh_max( 1u, n ) * 32, shadow[i].data() );
		if (n == 0) continue;
		shadowBuf[i]->CopyToDevice();
		RunAny( k1, s, shadowBuf[i], occBuf, n );
		occBuf->CopyFromDevice( 0, n * 4 );
		mismatches += VerifyAny( s, shadow[i], occ.data() );
		if (i == 2) shadowOcc.assign( occ.begin(), occ.begin() + n );
		if (i == 0)
		{
			// the shipped kernel on the triangle scene: same results expected
			RunNearest( k0, s, primaryBuf, hitBuf, primaryCount );
			hitBuf->CopyFromDevice();
			mismatches += VerifyNearest( s, primary, hits.data(), cpu );
		}
	}
	printf( "verification: %u mismatches in total\n", mismatches );
	if (argc > 3)
	{
		// mixed scene, GPU hits: grey by distance, voxels in their own colour, shadowed pixels darker
		Scene& s = scenes[2];
		RunNearest( k1, s, primaryBuf, hitBuf, primaryCount );
		hitBuf->CopyFromDevice();
		FILE* f = fopen( argv[3], "wb" );
		fprintf( f, "P6 %d %d 255\n", SCRWIDTH, SCRHEIGHT );
		for (uint32_t i = 0, j = 0; i < primaryCount; i++)
		{
			uint8_t rgb[3] = { 40, 40, 64 };
			if (hits[i].x < BVH_FAR)
			{
				const uint32_t prim = tinybvh_as_uint( hits[i].w ), instIdx = prim >> INST_IDX_SHFT;
				const bool lit = j < shadowOcc.size() && !shadowOcc[j++];
				const float shade = lit ? 1.0f : 0.4f;
				if (s.inst[instIdx].blasIdx >= 2) for (int c = 0; c < 3; c++) rgb[c] = (uint8_t)(((prim >> (16 - c * 8)) & 255) * shade);
				else rgb[0] = rgb[1] = rgb[2] = (uint8_t)(tinybvh_clamp( 255 - hits[i].x * 2.5f, 20.0f, 255.0f ) * shade);
				if (s.inst[instIdx].blasIdx == 1) rgb[2] = 255;
			}
			fwrite( rgb, 1, 3, f );
		}
		fclose( f );
	}
	if (rounds <= 0) return 0;

	// timing: per round, every configuration gets LAUNCHES launches; the fastest counts.
	// The result is the median over the rounds.
	std::vector<Config> configs = {
		{ "tri k0 primary", &k0, &scenes[0], false, primaryBuf, hitBuf, primaryCount },
		{ "tri k1 primary", &k1, &scenes[0], false, primaryBuf, hitBuf, primaryCount },
		{ "tri k0 shadow", &k0, &scenes[0], true, shadowBuf[0], occBuf, (uint32_t)shadow[0].size() },
		{ "tri k1 shadow", &k1, &scenes[0], true, shadowBuf[0], occBuf, (uint32_t)shadow[0].size() },
		{ "voxel k1 primary", &k1, &scenes[1], false, primaryBuf, hitBuf, primaryCount },
		{ "voxel k1 shadow", &k1, &scenes[1], true, shadowBuf[1], occBuf, (uint32_t)shadow[1].size() },
		{ "mixed k1 primary", &k1, &scenes[2], false, primaryBuf, hitBuf, primaryCount },
		{ "mixed k1 shadow", &k1, &scenes[2], true, shadowBuf[2], occBuf, (uint32_t)shadow[2].size() },
	};
	for (Config& c : configs) for (int w = 0; w < 3; w++) // warm-up
	{
		if (c.shadow) RunAny( *c.k, *c.s, c.rays, c.out, c.n ); else RunNearest( *c.k, *c.s, c.rays, c.out, c.n );
		clFinish( Kernel::GetQueue() );
	}
	for (int r = 0; r < rounds; r++)
	{
		const size_t rotate = r % configs.size(); // rotate the order per round
		for (size_t j = 0; j < configs.size(); j++)
		{
			Config& c = configs[(j + rotate) % configs.size()];
			double best = 1e30;
			for (int l = 0; l < LAUNCHES; l++)
			{
				cl_event e;
				if (c.shadow) RunAny( *c.k, *c.s, c.rays, c.out, c.n, &e ); else RunNearest( *c.k, *c.s, c.rays, c.out, c.n, &e );
				best = std::min( best, EventMs( e ) );
			}
			c.best.push_back( best );
		}
	}
	for (Config& c : configs)
	{
		std::vector<double> v = c.best;
		std::sort( v.begin(), v.end() );
		const double median = v[v.size() / 2], spread = v.back() / v.front() - 1;
		printf( "time %-17s %8u rays  median %8.3f ms  %8.1f Mrays/s  (rounds %d, spread %.1f%%)\n", c.label, c.n, median,
			c.n / (median * 1e3), rounds, spread * 100 );
	}
	return 0;
}
