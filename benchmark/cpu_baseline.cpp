// CPU traversal and build baseline against Embree 4 (ruben-001; method in board/todos/ruben-001.md).
// ruben-002: BVH8_CPU any-hit variants that differ only in child visit order (o8* layouts), and visit counts (--count 1).
#define NO_INDEXED_GEOMETRY // as the benchmark harness: BVH leaves are plain triangle loops
#define NO_CUSTOM_GEOMETRY
#define NO_VOXEL_SUPPORT
#define INST_IDX_BITS 4 // the hit record then ends at byte 64 of a Ray, so rays fit 64-byte slots as in the harness
#define TINYBVH_IMPLEMENTATION
#ifdef _WIN32
#define _CRT_SECURE_NO_WARNINGS // sscanf
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <intrin.h>
#else
#include <sched.h>
#include <unistd.h>
#include <cpuid.h>
#include <malloc.h> // mallopt, for the ruben-003 malloc variants
#include <sys/mman.h> // mmap, madvise: ruben-003 fault benchmark and pre-touch allocator
#include <sys/resource.h> // getrusage: page faults per build
#include <gnu/libc-version.h>
#endif
#include <atomic>
#include <climits>
#include <condition_variable>
#include <deque>
#include <mutex>
#include "tiny_bvh.h"
#include "embree4/rtcore.h"
#include <immintrin.h>
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <string>
#include <thread>
#include <vector>

using namespace tinybvh;
typedef std::chrono::steady_clock Clock;

static const int rayCount = 1 << 20; // 1024 x 1024, RAY_BATCH_SIZE in the harness
static const char* allScenes = "sponza,bistro,conference,bunny,dragon";
static const char* allRaySets = "primary,diffuse,ao";
static const char* allLayouts = "bvh2,bvh4,bvh4p,bvh8,e1,e8,e1avx2,e8avx2";

// options
static std::vector<std::string> sceneList, raySetList, layoutList;
static int timedRuns = 9, processCount = 3, pinCpu = 2, childIdx = -1;
static bool timeBuilds = true, useFtz = true, countMode = false;

static double Seconds( const Clock::time_point a ) { return std::chrono::duration<double>( Clock::now() - a ).count(); }

static std::vector<std::string> Split( const std::string& s )
{
	std::vector<std::string> out;
	for (size_t a = 0; a <= s.size();)
	{
		size_t b = s.find( ',', a );
		if (b == std::string::npos) b = s.size();
		if (b > a) out.push_back( s.substr( a, b - a ) );
		a = b + 1;
	}
	return out;
}

static bool Has( const std::vector<std::string>& v, const char* s ) { return std::find( v.begin(), v.end(), s ) != v.end(); }
static bool HasPrefix( const std::vector<std::string>& v, const char* p )
{
	for (const std::string& s : v) if (s.rfind( p, 0 ) == 0) return true;
	return false;
}

// thread pinning; builds run unpinned, so build threads (TinyBVH pool, TBB) never inherit the pin
#ifdef _WIN32
static void PinTo( const int cpu ) { SetThreadAffinityMask( GetCurrentThread(), (DWORD_PTR)1 << cpu ); Sleep( 0 ); }
static void Unpin()
{
	DWORD_PTR process, system;
	GetProcessAffinityMask( GetCurrentProcess(), &process, &system );
	SetThreadAffinityMask( GetCurrentThread(), process );
}
static int CurrentCpu() { return (int)GetCurrentProcessorNumber(); }
#else
static cpu_set_t fullMask;
static void PinTo( const int cpu ) { cpu_set_t s; CPU_ZERO( &s ); CPU_SET( cpu, &s ); sched_setaffinity( 0, sizeof( s ), &s ); }
static void Unpin() { sched_setaffinity( 0, sizeof( fullMask ), &fullMask ); }
static int CurrentCpu() { return sched_getcpu(); }
#endif

static std::string CpuName()
{
	char brand[49] = {};
	for (unsigned i = 0; i < 3; i++)
	{
		unsigned r[4] = {};
	#ifdef _WIN32
		__cpuid( (int*)r, (int)(0x80000002 + i) );
	#else
		__get_cpuid( 0x80000002 + i, &r[0], &r[1], &r[2], &r[3] );
	#endif
		memcpy( brand + 16 * i, r, 16 );
	}
	return brand;
}

static std::string OsName()
{
#ifdef _WIN32
	return "Windows";
#else
	std::ifstream f( "/etc/os-release" );
	std::string line;
	while (std::getline( f, line )) if (line.rfind( "PRETTY_NAME=", 0 ) == 0)
	{
		std::string v = line.substr( 12 );
		v.erase( std::remove( v.begin(), v.end(), '"' ), v.end() );
		return v;
	}
	return "Linux";
#endif
}

static std::string CompilerName()
{
	char b[256];
#if defined __clang__
	snprintf( b, sizeof( b ), "clang %s", __clang_version__ );
#elif defined __GNUC__
	snprintf( b, sizeof( b ), "gcc %s", __VERSION__ );
#elif defined _MSC_VER
	snprintf( b, sizeof( b ), "msvc %d", _MSC_VER );
#else
	snprintf( b, sizeof( b ), "unknown compiler" );
#endif
	std::string isa;
#ifdef __AVX2__
	isa += " avx2";
#endif
#ifdef __FMA__
	isa += " fma";
#endif
#ifdef __AVX512F__
	isa += " avx512f";
#endif
	return std::string( b ) + ", compiled for" + (isa.empty() ? std::string( " baseline x86-64" ) : isa);
}

// scenes: same files and cameras as benchmark/primitive_set.cpp; camera 0 for primary and diffuse, camera 1 for AO
struct SceneDef
{
	std::string name;
	const char* file[2] = {};
	bvhvec3 pos[2], dir[2];
};

static bool GetScene( const std::string& name, SceneDef& s )
{
	s.name = name;
	if (name == "sponza")
	{
		s.file[0] = "./testdata/cryteksponza.bin";
		s.pos[0] = bvhvec3( -15.24f, 21.5f, 2.54f ), s.dir[0] = tinybvh_normalize( bvhvec3( 0.826f, -0.438f, -0.356f ) );
		s.pos[1] = bvhvec3( -34.0f, 5.0f, 11.26f ), s.dir[1] = tinybvh_normalize( bvhvec3( 0.9427f, 0.0292f, -0.3324f ) );
	}
	else if (name == "bistro")
	{
		s.file[0] = "./testdata/bistro_ext_part1.bin", s.file[1] = "./testdata/bistro_ext_part2.bin";
		s.pos[0] = bvhvec3( -24.2f, -8.2f, -2.0f ), s.dir[0] = tinybvh_normalize( bvhvec3( -13.55f, -8.26f, -1.74f ) - s.pos[0] );
		s.pos[1] = bvhvec3( -19.8f, 16.4f, -9.3f ), s.dir[1] = tinybvh_normalize( bvhvec3( -15.17f, -9.57f, -11.34f ) - s.pos[1] );
	}
	else if (name == "conference")
	{
		s.file[0] = "./testdata/conference.bin";
		s.pos[0] = bvhvec3( -18.0f, -1.3f, -6.7f ), s.dir[0] = tinybvh_normalize( bvhvec3( -9.93f, -2.66f, -2.09f ) - s.pos[0] );
		s.pos[1] = bvhvec3( -1.4f, -3.4f, 10.7f ), s.dir[1] = tinybvh_normalize( bvhvec3( -4.13f, -4.03f, 15.14f ) - s.pos[1] );
	}
	else if (name == "bunny")
	{
		s.file[0] = "./testdata/bunny10k.bin";
		s.pos[0] = bvhvec3( -14.3f, 15.1f, 12.6f ), s.dir[0] = tinybvh_normalize( bvhvec3( -7.63f, 12.0f, 5.26f ) - s.pos[0] );
		s.pos[1] = bvhvec3( -9.3f, 25.4f, 3.7f ), s.dir[1] = tinybvh_normalize( bvhvec3( -5.34f, 15.95f, 0.79f ) - s.pos[1] );
	}
	else if (name == "dragon")
	{
		s.file[0] = "./testdata/dragon.bin";
		s.pos[0] = bvhvec3( -4.3f, 3.2f, -5.8f ), s.dir[0] = tinybvh_normalize( bvhvec3( -0.39f, 2.09f, -2.48f ) - s.pos[0] );
		s.pos[1] = bvhvec3( -4.8f, 2.1f, -7.2f ), s.dir[1] = tinybvh_normalize( bvhvec3( -0.53f, 0.80f, -1.88f ) - s.pos[1] );
	}
	else return false;
	return true;
}

struct Mesh
{
	bvhvec4* verts = 0; // three per triangle
	uint32_t* indices = 0; // 0, 1, 2, ...: Embree's index buffer
	uint32_t primCount = 0;
	~Mesh() { if (verts) free64( verts ); delete[] indices; }
};

static bool LoadMesh( Mesh& m, const char* file )
{
	std::ifstream s( file, std::ios::binary | std::ios::ate );
	const long long stored = s ? ((long long)s.tellg() - 4) / 48 : 0; // triangles actually in the file
	int n = 0;
	if (!s.seekg( 0 ) || !s.read( (char*)&n, 4 ) || n <= 0) return false;
	if (n > stored && n == 3 * stored) n = (int)stored; // bunny10k.bin stores its vertex count; the harness reads past the end
	if (n > stored) return false;
	bvhvec4* data = (bvhvec4*)malloc64( ((size_t)m.primCount + n) * 48 );
	if (m.verts) memcpy( data, m.verts, (size_t)m.primCount * 48 ), free64( m.verts );
	m.verts = data;
	s.read( (char*)(m.verts + (size_t)m.primCount * 3), (size_t)n * 48 );
	m.primCount += n;
	return (bool)s;
}

// ray sets: the generators of benchmark/ray_distribution.cpp, with two changes for reproducibility:
// the RNG restarts per set, and vector components are drawn in a fixed order.
struct RaySet
{
	std::string name;
	std::vector<bvhvec3> O, D;
	std::vector<float> tmax;
	uint64_t hash = 0;
};

static uint32_t seed = 0x12345678;
static uint32_t RandomUInt() { seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5; return seed; }
static float RandomFloat() { return RandomUInt() * 2.3283064365387e-10f; }

static bvhvec3 DiffuseReflection( const bvhvec3 N )
{
	bvhvec3 R;
	do
	{
		const float x = RandomFloat() * 2 - 1, y = RandomFloat() * 2 - 1, z = RandomFloat() * 2 - 1;
		R = bvhvec3( x, y, z );
	} while (tinybvh_dot( R, R ) > 1);
	return tinybvh_normalize( tinybvh_dot( R, N ) > 0 ? R : -R );
}

struct View { bvhvec3 eye, p1, p2, p3; };
static View MakeView( const bvhvec3 pos, const bvhvec3 dir )
{
	View v;
	v.eye = pos;
	const bvhvec3 right = tinybvh_normalize( tinybvh_cross( bvhvec3( 0, 1, 0 ), dir ) );
	const bvhvec3 up = 0.8f * tinybvh_cross( dir, right ), C = pos + 2.0f * dir;
	v.p1 = C - right + up, v.p2 = C + right + up, v.p3 = C - right - up;
	return v;
}

static uint64_t Fnv( uint64_t h, const void* p, const size_t n )
{
	const unsigned char* b = (const unsigned char*)p;
	for (size_t i = 0; i < n; i++) h = (h ^ b[i]) * 1099511628211ull;
	return h;
}

static void GenerateRays( RaySet& rs, const std::string& kind, const Mesh& m, const SceneDef& sc, const BVH* genBvh )
{
	const int scrWidth = 1024, tilesPerRow = scrWidth / 4;
	const float uvScale = 1.0f / scrWidth;
	rs.name = kind;
	rs.O.resize( rayCount ), rs.D.resize( rayCount ), rs.tmax.resize( rayCount );
	seed = 0x12345678;
	if (kind == "primary")
	{
		// common origin, 4x4 pixel tiles on a virtual screen
		const View v = MakeView( sc.pos[0], sc.dir[0] );
		for (int i = 0, ty = 0; ty < tilesPerRow; ty++) for (int tx = 0; tx < tilesPerRow; tx++)
			for (int y = 0; y < 4; y++) for (int x = 0; x < 4; x++, i++)
			{
				const float u = (float)(x + tx * 4) * uvScale, w = (float)(y + ty * 4) * uvScale;
				const bvhvec3 P = v.p1 + u * (v.p2 - v.p1) + w * (v.p3 - v.p1);
				rs.O[i] = v.eye, rs.D[i] = tinybvh_normalize( P - v.eye ), rs.tmax[i] = BVH_FAR;
			}
	}
	else
	{
		// diffuse: one uniform hemisphere bounce per primary hit (every 3rd pixel, camera 0)
		// ao: four short rays per primary hit (every 4th pixel, camera 1), length 5% of the scene
		const bool ao = kind == "ao";
		const View v = MakeView( sc.pos[ao ? 1 : 0], sc.dir[ao ? 1 : 0] );
		const bvhvec3 extent = genBvh->aabbMax - genBvh->aabbMin;
		const float sceneSize = extent[tinybvh_maxdim( extent )], epsilon = sceneSize * 1e-6f;
		const int step = ao ? 4 : 3, perHit = ao ? 4 : 1;
		const float len = ao ? sceneSize * 0.05f : BVH_FAR;
		int i = 0;
		while (i < rayCount) for (int y = 0; y < scrWidth && i < rayCount; y += step) for (int x = 0; x < scrWidth && i < rayCount; x += step)
		{
			const float u = (float)x * uvScale, w = (float)y * uvScale;
			const bvhvec3 P = v.p1 + u * (v.p2 - v.p1) + w * (v.p3 - v.p1);
			Ray ray( v.eye, tinybvh_normalize( P - v.eye ) );
			genBvh->Intersect( ray );
			if (ray.hit.t > 1e20f) continue;
			const bvhvec3 I = v.eye + ray.hit.t * ray.D;
			const uint32_t t = ray.hit.prim * 3;
			const bvhvec3 a = m.verts[t], b = m.verts[t + 1], c = m.verts[t + 2];
			bvhvec3 N = tinybvh_normalize( tinybvh_cross( b - a, a - c ) );
			if (tinybvh_dot( ray.D, N ) > 0) N *= -1.0f;
			for (int j = 0; j < perHit && i < rayCount; j++, i++)
				rs.O[i] = I + epsilon * N, rs.D[i] = DiffuseReflection( N ), rs.tmax[i] = len;
		}
	}
	uint64_t h = 14695981039346656037ull;
	for (int i = 0; i < rayCount; i++)
	{
		const float f[7] = { rs.O[i].x, rs.O[i].y, rs.O[i].z, rs.D[i].x, rs.D[i].y, rs.D[i].z, rs.tmax[i] };
		h = Fnv( h, f, sizeof( f ) );
	}
	rs.hash = h;
}

// timing: one warm-up pass, then timedRuns timed passes over all rays
struct Stat { double median = 0, p25 = 0; };
static Stat Summarize( std::vector<double> t )
{
	std::sort( t.begin(), t.end() );
	Stat s;
	const size_t n = t.size();
	s.median = (n & 1) ? t[n / 2] : 0.5 * (t[n / 2 - 1] + t[n / 2]);
	s.p25 = t[(n - 1) / 4];
	return s;
}

template <class F> static Stat TimePasses( const F& pass )
{
	pass();
	std::vector<double> t;
	for (int r = 0; r < timedRuns; r++)
	{
		const auto a = Clock::now();
		pass();
		t.push_back( Seconds( a ) );
	}
	return Summarize( t );
}

struct TraceResult { Stat nearest, any; uint32_t hits = 0, occluded = 0; };

template <class T> static TraceResult TraceSingle( const T& bvh, const RaySet& rs )
{
	// rays in 64-byte slots, as AccStruc::IntersectBatch in the harness; two spare slots because a Ray is larger
	struct alignas(64) Slot { unsigned char b[64]; };
	std::vector<Slot> slot( rayCount + 2 );
	for (int i = 0; i < rayCount; i++) { Ray r( rs.O[i], rs.D[i], rs.tmax[i] ); memcpy( &slot[i], &r, 64 ); }
	const float* tmax = rs.tmax.data();
	TraceResult res;
	res.nearest = TimePasses( [&]() {
		for (int i = 0; i < rayCount; i++) { Ray& r = *(Ray*)&slot[i]; r.hit.t = tmax[i]; bvh.Intersect( r ); }
	} );
	for (int i = 0; i < rayCount; i++) res.hits += ((Ray*)&slot[i])->hit.t < tmax[i] ? 1 : 0;
	uint32_t occ = 0;
	res.any = TimePasses( [&]() {
		occ = 0;
		for (int i = 0; i < rayCount; i++) { Ray& r = *(Ray*)&slot[i]; r.hit.t = tmax[i]; occ += bvh.IsOccluded( r ) ? 1 : 0; }
	} );
	res.occluded = occ;
	return res;
}

// ruben-002: BVH8_CPU any-hit kernels outside the library that differ only in the order in which hit children are
// visited. OCC_LANE is the library's order (highest hit lane first, then down); its copy is timed as a control.
enum { OCC_LANE = 0, OCC_SORT = 1, OCC_NEAR = 2, OCC_LANEUP = 3, OCC_FAR = 4, OCC_FARONE = 5, OCC_FAR2 = 6, OCC_FARONE3 = 7, OCC_OCT = 8, OCC_AUTO = 9 };
// OCC_AUTO: far first (OCC_FARONE3; OCC_FAR for BVH4) only for a ray that starts inside the root bounds and is longer
// than a tenth of their diagonal, else the library's lane order; set per scene from the BVH's root bounds
static bvhvec3 autoMin, autoMax;
static float autoLong = 0;
struct Visits { uint64_t nodes = 0, leaves = 0, two = 0, more = 0; }; // two, more: nodes with 2 and with 3+ hit children
typedef BVH8_CPU::CacheLine Block;
typedef BVH8_CPU::BVHNode Node8;
typedef BVH8_CPU::BVHTriLeaf Leaf8;

static inline uint32_t Ctz( const uint32_t x )
{
#if defined _MSC_VER && !defined __clang__
	unsigned long i;
	_BitScanForward( &i, x );
	return (uint32_t)i;
#else
	return (uint32_t)__builtin_ctz( x );
#endif
}

#define RB_SORT8( shuffle, blend ) { const __m256i other = shuffle; \
	d = _mm256_blend_epi32( _mm256_min_epi32( d, other ), _mm256_max_epi32( d, other ), blend ); }

template <bool posX, bool posY, bool posZ, int ORDER, bool COUNT> static bool OccludedOctant( const Block* data, const Ray& ray, Visits& v )
{
	ALIGNED( 64 ) uint32_t nodeStack[TINYBVH_STACK_SIZE * 4 + 8];
	int32_t stackPtr = 0;
	uint32_t nodeIdx = 0;
	const __m256 zero8 = _mm256_setzero_ps(), t8 = _mm256_set1_ps( ray.hit.t );
	const __m256 rx8 = _mm256_set1_ps( ray.O.x * ray.rD.x ), rdx8 = _mm256_set1_ps( ray.rD.x );
	const __m256 ry8 = _mm256_set1_ps( ray.O.y * ray.rD.y ), rdy8 = _mm256_set1_ps( ray.rD.y );
	const __m256 rz8 = _mm256_set1_ps( ray.O.z * ray.rD.z ), rdz8 = _mm256_set1_ps( ray.rD.z );
	const __m256i lane8 = _mm256_setr_epi32( 0, 1, 2, 3, 4, 5, 6, 7 );
	const tinybvh_leafray leafRay( ray );
	while (1)
	{
		while (!(nodeIdx & BVH8_CPU::LEAF_BIT)) ISLIKELY
		{
			if constexpr (COUNT) v.nodes++;
			const Node8* n = (const Node8*)(data + nodeIdx);
			const __m256i c8 = _mm256_load_si256( (const __m256i*)n->child );
			const __m256 tx1 = _mm256_fmsub_ps( _mm256_load_ps( posX ? n->xmin : n->xmax ), rdx8, rx8 );
			const __m256 ty1 = _mm256_fmsub_ps( _mm256_load_ps( posY ? n->ymin : n->ymax ), rdy8, ry8 );
			const __m256 tz1 = _mm256_fmsub_ps( _mm256_load_ps( posZ ? n->zmin : n->zmax ), rdz8, rz8 );
			const __m256 tx2 = _mm256_fmsub_ps( _mm256_load_ps( posX ? n->xmax : n->xmin ), rdx8, rx8 );
			const __m256 ty2 = _mm256_fmsub_ps( _mm256_load_ps( posY ? n->ymax : n->ymin ), rdy8, ry8 );
			const __m256 tz2 = _mm256_fmsub_ps( _mm256_load_ps( posZ ? n->zmax : n->zmin ), rdz8, rz8 );
			const __m256 tmin = _mm256_max_ps( _mm256_max_ps( tx1, ty1 ), _mm256_max_ps( tz1, zero8 ) );
			const __m256 tmax = _mm256_min_ps( _mm256_min_ps( tx2, ty2 ), _mm256_min_ps( tz2, t8 ) );
			const __m256 mask8 = _mm256_cmp_ps( tmin, tmax, _CMP_LE_OQ );
			const uint32_t mask = _mm256_movemask_ps( mask8 );
			const uint32_t validNodes = tinybvh_popc( mask );
			if (validNodes == 1) nodeIdx = n->child[tinybvh_bfind( mask )];
			else if (validNodes > 0)
			{
				if constexpr (COUNT) { if (validNodes == 2) v.two++; else v.more++; }
				if constexpr (ORDER == OCC_FAR2 || ORDER == OCC_FARONE3) if (validNodes == 2)
				{
					// two children: the farther by entry distance, from two lane extracts; ties take the higher lane
					const uint32_t lane0 = tinybvh_bfind( mask ), lane1 = Ctz( mask );
					const float d0 = _mm_cvtss_f32( _mm256_castps256_ps128( _mm256_permutevar8x32_ps( tmin, _mm256_set1_epi32( (int32_t)lane0 ) ) ) );
					const float d1 = _mm_cvtss_f32( _mm256_castps256_ps128( _mm256_permutevar8x32_ps( tmin, _mm256_set1_epi32( (int32_t)lane1 ) ) ) );
					nodeIdx = n->child[d0 >= d1 ? lane0 : lane1];
					nodeStack[stackPtr++] = n->child[d0 >= d1 ? lane1 : lane0];
					continue;
				}
				if constexpr (ORDER == OCC_LANE || ORDER == OCC_FAR2)
				{
					nodeIdx = (uint32_t)_mm_cvtsi128_si32( _mm256_castsi256_si128(
						_mm256_permutevar8x32_epi32( c8, _mm256_set1_epi32( (int32_t)tinybvh_bfind( mask ) ) ) ) );
					const __m256i cpi = _mm256_load_si256( (const __m256i*)idxLUT256[255 - mask] );
					_mm256_storeu_si256( (__m256i*)(nodeStack + stackPtr), _mm256_permutevar8x32_epi32( c8, cpi ) );
				}
				else if constexpr (ORDER == OCC_OCT)
				{
					// per-octant near-to-far child order kept in the node padding (OctOrderCopy): the farthest hit child
					// is the highest hit position, and the others go on the stack in position order, as lanes do in OCC_LANE
					constexpr int q = (posX ? 1 : 0) + (posY ? 2 : 0) + (posZ ? 4 : 0);
					const __m256i idx8 = _mm256_and_si256( _mm256_srli_epi32( _mm256_load_si256( (const __m256i*)n->unused ), 3 * q ), _mm256_set1_epi32( 7 ) );
					const uint32_t sm = (uint32_t)_mm256_movemask_ps( _mm256_castsi256_ps( _mm256_permutevar8x32_epi32( _mm256_castps_si256( mask8 ), idx8 ) ) );
					const __m256i cs8 = _mm256_permutevar8x32_epi32( c8, idx8 );
					nodeIdx = (uint32_t)_mm_cvtsi128_si32( _mm256_castsi256_si128(
						_mm256_permutevar8x32_epi32( cs8, _mm256_set1_epi32( (int32_t)tinybvh_bfind( sm ) ) ) ) );
					const __m256i cpi = _mm256_load_si256( (const __m256i*)idxLUT256[255 - sm] );
					_mm256_storeu_si256( (__m256i*)(nodeStack + stackPtr), _mm256_permutevar8x32_epi32( cs8, cpi ) );
				}
				else if constexpr (ORDER == OCC_LANEUP)
				{
					// lowest hit lane first, then up, as BVH4_CPU; scalar pushes, for the visit counts only
					nodeIdx = n->child[Ctz( mask )];
					int32_t top = stackPtr + (int32_t)validNodes - 1;
					for (uint32_t m = mask & (mask - 1); m; m &= m - 1) nodeStack[--top] = n->child[Ctz( m )];
				}
				else if constexpr (ORDER == OCC_FARONE || ORDER == OCC_FARONE3)
				{
					// farthest child next, the others in lane order: one max reduction instead of a sort; misses get -1
					const __m256i key8 = _mm256_or_si256( _mm256_and_si256( _mm256_castps_si256( tmin ), _mm256_set1_epi32( -8 ) ), lane8 );
					__m256i m8 = _mm256_blendv_epi8( _mm256_set1_epi32( -1 ), key8, _mm256_castps_si256( mask8 ) );
					m8 = _mm256_max_epi32( m8, _mm256_shuffle_epi32( m8, _MM_SHUFFLE( 2, 3, 0, 1 ) ) );
					m8 = _mm256_max_epi32( m8, _mm256_shuffle_epi32( m8, _MM_SHUFFLE( 1, 0, 3, 2 ) ) );
					m8 = _mm256_max_epi32( m8, _mm256_permute2x128_si256( m8, m8, 1 ) );
					const uint32_t farthest = (uint32_t)_mm_cvtsi128_si32( _mm256_castsi256_si128( m8 ) ) & 7;
					nodeIdx = n->child[farthest];
					const __m256i cpi = _mm256_load_si256( (const __m256i*)idxLUT256[255 - (mask & ~(1u << farthest))] );
					_mm256_storeu_si256( (__m256i*)(nodeStack + stackPtr), _mm256_permutevar8x32_epi32( c8, cpi ) );
				}
				else
				{
					// keys as in the closest-hit kernel: entry distance with the lane in the low 3 bits; misses sort last
					const __m256i key8 = _mm256_or_si256( _mm256_and_si256( _mm256_castps_si256( tmin ), _mm256_set1_epi32( -8 ) ), lane8 );
					__m256i d = _mm256_blendv_epi8( _mm256_set1_epi32( 0x7fffffff ), key8, _mm256_castps_si256( mask8 ) );
					if constexpr (ORDER == OCC_FAR) if (validNodes == 2)
					{
						// two children: the farther by key, as the network would order them
						const uint32_t lane0 = tinybvh_bfind( mask ), lane1 = Ctz( mask );
						const uint32_t key0 = (uint32_t)_mm_cvtsi128_si32( _mm256_castsi256_si128( _mm256_permutevar8x32_epi32( key8, _mm256_set1_epi32( (int32_t)lane0 ) ) ) );
						const uint32_t key1 = (uint32_t)_mm_cvtsi128_si32( _mm256_castsi256_si128( _mm256_permutevar8x32_epi32( key8, _mm256_set1_epi32( (int32_t)lane1 ) ) ) );
						nodeIdx = n->child[key0 > key1 ? lane0 : lane1];
						nodeStack[stackPtr++] = n->child[key0 > key1 ? lane1 : lane0];
						continue;
					}
					if constexpr (ORDER == OCC_NEAR)
					{
						// nearest child next, the others in lane order: one min reduction instead of a sort
						__m256i m8 = _mm256_min_epi32( d, _mm256_shuffle_epi32( d, _MM_SHUFFLE( 2, 3, 0, 1 ) ) );
						m8 = _mm256_min_epi32( m8, _mm256_shuffle_epi32( m8, _MM_SHUFFLE( 1, 0, 3, 2 ) ) );
						m8 = _mm256_min_epi32( m8, _mm256_permute2x128_si256( m8, m8, 1 ) );
						const uint32_t nearest = (uint32_t)_mm_cvtsi128_si32( _mm256_castsi256_si128( m8 ) ) & 7;
						nodeIdx = n->child[nearest];
						const __m256i cpi = _mm256_load_si256( (const __m256i*)idxLUT256[255 - (mask & ~(1u << nearest))] );
						_mm256_storeu_si256( (__m256i*)(nodeStack + stackPtr), _mm256_permutevar8x32_epi32( c8, cpi ) );
					}
					else if constexpr (ORDER == OCC_FAR)
					{
						// farthest child next, then the nearer ones: the sorting network, ascending, so the next farthest is on top
						RB_SORT8( _mm256_shuffle_epi32( d, _MM_SHUFFLE( 2, 3, 0, 1 ) ), 0x66 );
						RB_SORT8( _mm256_shuffle_epi32( d, _MM_SHUFFLE( 1, 0, 3, 2 ) ), 0x3c );
						RB_SORT8( _mm256_shuffle_epi32( d, _MM_SHUFFLE( 2, 3, 0, 1 ) ), 0x5a );
						RB_SORT8( _mm256_permute2x128_si256( d, d, 1 ), 0xf0 );
						RB_SORT8( _mm256_shuffle_epi32( d, _MM_SHUFFLE( 1, 0, 3, 2 ) ), 0xcc );
						RB_SORT8( _mm256_shuffle_epi32( d, _MM_SHUFFLE( 2, 3, 0, 1 ) ), 0xaa );
						const uint32_t farthest = (uint32_t)_mm_cvtsi128_si32( _mm256_castsi256_si128(
							_mm256_permutevar8x32_epi32( d, _mm256_set1_epi32( (int32_t)validNodes - 1 ) ) ) ) & 7;
						nodeIdx = n->child[farthest];
						_mm256_storeu_si256( (__m256i*)(nodeStack + stackPtr), _mm256_permutevar8x32_epi32( c8, d ) );
					}
					else
					{
						// the closest-hit kernel's sorting network: nearest child next, the rest pushed far to near
						RB_SORT8( _mm256_shuffle_epi32( d, _MM_SHUFFLE( 2, 3, 0, 1 ) ), 0x66 );
						RB_SORT8( _mm256_shuffle_epi32( d, _MM_SHUFFLE( 1, 0, 3, 2 ) ), 0x3c );
						RB_SORT8( _mm256_shuffle_epi32( d, _MM_SHUFFLE( 2, 3, 0, 1 ) ), 0x5a );
						const __m128i otherMin = _mm_shuffle_epi32( _mm256_extracti128_si256( d, 1 ), _MM_SHUFFLE( 3, 3, 3, 3 ) );
						const uint32_t nearest = (uint32_t)_mm_cvtsi128_si32( _mm_min_epi32( _mm256_castsi256_si128( d ), otherMin ) ) & 7;
						nodeIdx = n->child[nearest];
						RB_SORT8( _mm256_permute2x128_si256( d, d, 1 ), 0xf0 );
						RB_SORT8( _mm256_shuffle_epi32( d, _MM_SHUFFLE( 1, 0, 3, 2 ) ), 0xcc );
						RB_SORT8( _mm256_shuffle_epi32( d, _MM_SHUFFLE( 2, 3, 0, 1 ) ), 0xaa );
						const __m256i order = _mm256_permutevar8x32_epi32( d, _mm256_sub_epi32( _mm256_set1_epi32( (int32_t)validNodes - 1 ), lane8 ) );
						_mm256_storeu_si256( (__m256i*)(nodeStack + stackPtr), _mm256_permutevar8x32_epi32( c8, order ) );
					}
				}
				stackPtr += validNodes - 1;
			}
			else
			{
				if (!stackPtr) ISUNLIKELY return false;
				nodeIdx = nodeStack[--stackPtr];
			}
		}
		if (stackPtr) ISLIKELY
		{
			const char* next = (const char*)(data + (nodeStack[stackPtr - 1] & 0x1fffffff));
			_mm_prefetch( next, _MM_HINT_T0 ), _mm_prefetch( next + 128, _MM_HINT_T0 );
		}
		if constexpr (COUNT) v.leaves++;
		const Leaf8* leaf = (const Leaf8*)(data + (nodeIdx & 0x1fffffff));
		if (tinybvh_leaf_occluded_nodiv( leaf, leafRay, ray, 0, 0 )) return true;
		if (!stackPtr) ISUNLIKELY return false;
		nodeIdx = nodeStack[--stackPtr];
	}
}
#undef RB_SORT8

static inline bool LongInside( const Ray& ray )
{
	return ray.hit.t > autoLong && ray.O.x >= autoMin.x && ray.O.y >= autoMin.y && ray.O.z >= autoMin.z &&
		ray.O.x <= autoMax.x && ray.O.y <= autoMax.y && ray.O.z <= autoMax.z;
}

// octant dispatch as in the library's BVH8_CPU::IsOccluded
template <int ORDER, bool COUNT> static bool Occluded( const Block* data, const Ray& ray, Visits& v )
{
	if constexpr (ORDER == OCC_AUTO) return LongInside( ray ) ? Occluded<OCC_FARONE3, COUNT>( data, ray, v ) : Occluded<OCC_LANE, COUNT>( data, ray, v );
	else
	{
		const bool posX = ray.rD.x >= 0, posY = ray.rD.y >= 0, posZ = ray.rD.z >= 0;
		if (posX)
		{
			if (posY) return posZ ? OccludedOctant<true, true, true, ORDER, COUNT>( data, ray, v ) : OccludedOctant<true, true, false, ORDER, COUNT>( data, ray, v );
			return posZ ? OccludedOctant<true, false, true, ORDER, COUNT>( data, ray, v ) : OccludedOctant<true, false, false, ORDER, COUNT>( data, ray, v );
		}
		if (posY) return posZ ? OccludedOctant<false, true, true, ORDER, COUNT>( data, ray, v ) : OccludedOctant<false, true, false, ORDER, COUNT>( data, ray, v );
		return posZ ? OccludedOctant<false, false, true, ORDER, COUNT>( data, ray, v ) : OccludedOctant<false, false, false, ORDER, COUNT>( data, ray, v );
	}
}

// visit counts of the library's BVH8_CPU closest-hit kernel: its box test, its child order (two children by entry
// distance, more by the sorting network's keys) and its stack culling after a hit; untimed
template <bool posX, bool posY, bool posZ> static void NearestOctant( const Block* data, Ray& ray, Visits& v )
{
	uint32_t nodeStack[TINYBVH_STACK_SIZE * 4 + 8];
	float distStack[TINYBVH_STACK_SIZE * 4 + 8];
	int32_t stackPtr = 0;
	uint32_t nodeIdx = 0;
	const __m256 zero8 = _mm256_setzero_ps();
	__m256 t8 = _mm256_set1_ps( ray.hit.t );
	const __m256 rx8 = _mm256_set1_ps( ray.O.x * ray.rD.x ), rdx8 = _mm256_set1_ps( ray.rD.x );
	const __m256 ry8 = _mm256_set1_ps( ray.O.y * ray.rD.y ), rdy8 = _mm256_set1_ps( ray.rD.y );
	const __m256 rz8 = _mm256_set1_ps( ray.O.z * ray.rD.z ), rdz8 = _mm256_set1_ps( ray.rD.z );
	const tinybvh_leafray leafRay( ray );
	while (1)
	{
		while (!(nodeIdx & BVH8_CPU::LEAF_BIT))
		{
			v.nodes++;
			const Node8* n = (const Node8*)(data + nodeIdx);
			const __m256 tx1 = _mm256_fmsub_ps( _mm256_load_ps( posX ? n->xmin : n->xmax ), rdx8, rx8 );
			const __m256 ty1 = _mm256_fmsub_ps( _mm256_load_ps( posY ? n->ymin : n->ymax ), rdy8, ry8 );
			const __m256 tz1 = _mm256_fmsub_ps( _mm256_load_ps( posZ ? n->zmin : n->zmax ), rdz8, rz8 );
			const __m256 tx2 = _mm256_fmsub_ps( _mm256_load_ps( posX ? n->xmax : n->xmin ), rdx8, rx8 );
			const __m256 ty2 = _mm256_fmsub_ps( _mm256_load_ps( posY ? n->ymax : n->ymin ), rdy8, ry8 );
			const __m256 tz2 = _mm256_fmsub_ps( _mm256_load_ps( posZ ? n->zmax : n->zmin ), rdz8, rz8 );
			const __m256 tmin = _mm256_max_ps( _mm256_max_ps( tx1, ty1 ), _mm256_max_ps( tz1, zero8 ) );
			const __m256 tmax = _mm256_min_ps( _mm256_min_ps( tx2, ty2 ), _mm256_min_ps( tz2, t8 ) );
			const uint32_t mask = _mm256_movemask_ps( _mm256_cmp_ps( tmin, tmax, _CMP_LE_OQ ) );
			ALIGNED( 32 ) float dist[8];
			_mm256_store_ps( dist, tmin );
			const uint32_t validNodes = tinybvh_popc( mask );
			if (validNodes == 1) nodeIdx = n->child[tinybvh_bfind( mask )];
			else if (validNodes == 2)
			{
				const uint32_t lane0 = tinybvh_bfind( mask ), lane1 = Ctz( mask );
				const bool first = dist[lane0] < dist[lane1];
				nodeIdx = n->child[first ? lane0 : lane1];
				nodeStack[stackPtr] = n->child[first ? lane1 : lane0], distStack[stackPtr++] = first ? dist[lane1] : dist[lane0];
			}
			else if (validNodes > 0)
			{
				uint32_t key[8], k = 0;
				for (uint32_t m = mask; m; m &= m - 1)
				{
					const uint32_t lane = Ctz( m );
					uint32_t bits;
					memcpy( &bits, dist + lane, 4 );
					key[k++] = (bits & ~7u) | lane;
				}
				std::sort( key, key + k );
				nodeIdx = n->child[key[0] & 7];
				for (uint32_t j = k - 1; j > 0; j--) nodeStack[stackPtr] = n->child[key[j] & 7], distStack[stackPtr++] = dist[key[j] & 7];
			}
			else
			{
				if (!stackPtr) return;
				nodeIdx = nodeStack[--stackPtr];
			}
		}
		v.leaves++;
		const Leaf8* leaf = (const Leaf8*)(data + (nodeIdx & 0x1fffffff));
		if (tinybvh_leaf_closest_nodiv( leaf, leafRay, ray, 0, 0 ))
		{
			t8 = _mm256_set1_ps( ray.hit.t );
			int32_t out = 0;
			for (int32_t i = 0; i < stackPtr; i++) if (distStack[i] <= ray.hit.t) nodeStack[out] = nodeStack[i], distStack[out++] = distStack[i];
			stackPtr = out;
		}
		if (!stackPtr) return;
		nodeIdx = nodeStack[--stackPtr];
	}
}

static void NearestVisits( const Block* data, Ray& ray, Visits& v )
{
	const bool posX = ray.rD.x >= 0, posY = ray.rD.y >= 0, posZ = ray.rD.z >= 0;
	if (posX)
	{
		if (posY) { if (posZ) NearestOctant<true, true, true>( data, ray, v ); else NearestOctant<true, true, false>( data, ray, v ); }
		else if (posZ) NearestOctant<true, false, true>( data, ray, v ); else NearestOctant<true, false, false>( data, ray, v );
	}
	else if (posY) { if (posZ) NearestOctant<false, true, true>( data, ray, v ); else NearestOctant<false, true, false>( data, ray, v ); }
	else if (posZ) NearestOctant<false, false, true>( data, ray, v ); else NearestOctant<false, false, false>( data, ray, v );
}

// children of every node in descending (largestFirst) or ascending order of subtree triangle references; empty
// slots stay last. Descending is Embree's order: its builder sorts the children so, and its any-hit traversal
// takes the last hit lane first, so it visits the smallest subtree first.
static uint32_t SortBySubtreeSize( Block* data, const uint32_t ref, const bool largestFirst )
{
	if (ref & BVH8_CPU::LEAF_BIT)
	{
		const Leaf8* leaf = (const Leaf8*)(data + (ref & 0x1fffffff));
		uint32_t tris = 1;
		for (int l = 1; l < 8; l++) tris += leaf->primIdx[l] != leaf->primIdx[l - 1] ? 1 : 0; // unused slots repeat the last triangle
		return tris;
	}
	Node8* n = (Node8*)(data + ref);
	int64_t key[8];
	uint32_t total = 0;
	for (int i = 0; i < 8; i++)
	{
		const bool empty = n->xmin[i] > n->xmax[i];
		const uint32_t tris = empty ? 0 : SortBySubtreeSize( data, n->child[i], largestFirst );
		key[i] = empty ? -1 : (int64_t)tris, total += tris;
	}
	int perm[8] = { 0, 1, 2, 3, 4, 5, 6, 7 };
	std::stable_sort( perm, perm + 8, [&]( const int a, const int b ) {
		if ((key[a] < 0) != (key[b] < 0)) return key[b] < 0;
		return largestFirst ? key[a] > key[b] : key[a] < key[b];
	} );
	const Node8 orig = *n;
	for (int i = 0; i < 8; i++)
	{
		const int s = perm[i];
		n->xmin[i] = orig.xmin[s], n->xmax[i] = orig.xmax[s], n->ymin[i] = orig.ymin[s], n->ymax[i] = orig.ymax[s];
		n->zmin[i] = orig.zmin[s], n->zmax[i] = orig.zmax[s], n->child[i] = orig.child[s];
	}
	return total;
}

static Block* SizeOrderedCopy( const BVH8_CPU& bvh, const bool largestFirst )
{
	Block* data = (Block*)malloc64( (size_t)bvh.usedBlocks * 64 );
	memcpy( data, bvh.bvh8Data, (size_t)bvh.usedBlocks * 64 );
	SortBySubtreeSize( data, 0, largestFirst );
	return data;
}

// per-octant near-to-far child order in each node's padding, for OCC_OCT: for octant q, bits 3q..3q+2 of unused[s]
// hold the lane at position s, ordered by the children's near corners projected on the octant diagonal (as BVH4_CPU's perm)
static void OctOrder( Block* data, const uint32_t ref )
{
	if (ref & BVH8_CPU::LEAF_BIT) return;
	Node8* n = (Node8*)(data + ref);
	for (int s = 0; s < 8; s++) n->unused[s] = 0;
	for (int q = 0; q < 8; q++)
	{
		float key[8];
		int lane[8] = { 0, 1, 2, 3, 4, 5, 6, 7 };
		for (int i = 0; i < 8; i++) key[i] = n->xmin[i] > n->xmax[i] ? 1e30f : // empty slots last
			(q & 1 ? n->xmin[i] : -n->xmax[i]) + (q & 2 ? n->ymin[i] : -n->ymax[i]) + (q & 4 ? n->zmin[i] : -n->zmax[i]);
		std::stable_sort( lane, lane + 8, [&]( const int a, const int b ) { return key[a] < key[b]; } );
		for (int s = 0; s < 8; s++) n->unused[s] |= (uint32_t)lane[s] << (3 * q);
	}
	for (int i = 0; i < 8; i++) if (!(n->xmin[i] > n->xmax[i])) OctOrder( data, n->child[i] );
}

static Block* OctOrderCopy( const BVH8_CPU& bvh )
{
	Block* data = (Block*)malloc64( (size_t)bvh.usedBlocks * 64 );
	memcpy( data, bvh.bvh8Data, (size_t)bvh.usedBlocks * 64 );
	OctOrder( data, 0 );
	return data;
}

template <int ORDER> static TraceResult TraceVariant( const Block* data, const RaySet& rs )
{
	// any hit only, in the same 64-byte slots as TraceSingle; nearest is the library's, timed as layout bvh8
	struct alignas(64) Slot { unsigned char b[64]; };
	std::vector<Slot> slot( rayCount + 2 );
	for (int i = 0; i < rayCount; i++) { Ray r( rs.O[i], rs.D[i], rs.tmax[i] ); memcpy( &slot[i], &r, 64 ); }
	const float* tmax = rs.tmax.data();
	TraceResult res;
	res.nearest.median = res.nearest.p25 = -1;
	uint32_t occ = 0;
	Visits unused;
	res.any = TimePasses( [&]() {
		occ = 0;
		for (int i = 0; i < rayCount; i++) { Ray& r = *(Ray*)&slot[i]; r.hit.t = tmax[i]; occ += Occluded<ORDER, false>( data, r, unused ) ? 1 : 0; }
	} );
	res.occluded = occ;
	return res;
}

// BVH4_CPU any hit: OCC_LANE is the library's order (lowest hit lane first, then up). OCC_FAR walks the node's
// per-octant child order (perm, which the closest-hit kernel walks near to far) from far to near.
typedef BVH4_CPU::CacheLine Block4;
typedef BVH4_CPU::BVHNode Node4;

template <bool posX, bool posY, bool posZ, int ORDER, bool COUNT> static bool Occluded4Octant( const Block4* data, const Ray& ray, Visits& v )
{
	ALIGNED( 64 ) uint32_t nodeStack[TINYBVH_STACK_SIZE * 2];
	int32_t stackPtr = 0;
	uint32_t nodeIdx = 0;
	constexpr int signShift = (posX ? 2 : 0) + (posY ? 4 : 0) + (posZ ? 8 : 0);
	const __m128 t4 = _mm_set1_ps( ray.hit.t );
	const __m128 rx4 = _mm_set1_ps( ray.O.x * ray.rD.x ), rdx4 = _mm_set1_ps( ray.rD.x );
	const __m128 ry4 = _mm_set1_ps( ray.O.y * ray.rD.y ), rdy4 = _mm_set1_ps( ray.rD.y );
	const __m128 rz4 = _mm_set1_ps( ray.O.z * ray.rD.z ), rdz4 = _mm_set1_ps( ray.rD.z );
	const __m128 zero4 = _mm_setzero_ps();
	const tinybvh_leafray leafRay( ray );
	while (1)
	{
		while (!(nodeIdx & BVH4_CPU::LEAF_BIT))
		{
			if constexpr (COUNT) v.nodes++;
			const Node4* n = (const Node4*)(data + nodeIdx);
			const uint32_t* child = n->child;
			const __m128 tx1 = _mm_fmsub_ps( _mm_load_ps( posX ? n->xmin : n->xmax ), rdx4, rx4 );
			const __m128 ty1 = _mm_fmsub_ps( _mm_load_ps( posY ? n->ymin : n->ymax ), rdy4, ry4 );
			const __m128 tz1 = _mm_fmsub_ps( _mm_load_ps( posZ ? n->zmin : n->zmax ), rdz4, rz4 );
			const __m128 tx2 = _mm_fmsub_ps( _mm_load_ps( posX ? n->xmax : n->xmin ), rdx4, rx4 );
			const __m128 ty2 = _mm_fmsub_ps( _mm_load_ps( posY ? n->ymax : n->ymin ), rdy4, ry4 );
			const __m128 tz2 = _mm_fmsub_ps( _mm_load_ps( posZ ? n->zmax : n->zmin ), rdz4, rz4 );
			const __m128 tmin = _mm_max_ps( _mm_max_ps( zero4, tx1 ), _mm_max_ps( ty1, tz1 ) );
			const __m128 tmax = _mm_min_ps( _mm_min_ps( tx2, t4 ), _mm_min_ps( ty2, tz2 ) );
			uint32_t m, c0, c1, c2, c3;
			if constexpr (ORDER == OCC_FAR)
			{
				// slot s holds the child at sorted position s; position 0 is the farthest for this octant
				const uint32_t* perm = n->perm;
				c3 = child[(perm[3] >> signShift) & 3], c2 = child[(perm[2] >> signShift) & 3];
				c1 = child[(perm[1] >> signShift) & 3], c0 = child[(perm[0] >> signShift) & 3];
				const __m128i index = _mm_srli_epi32( _mm_load_si128( (const __m128i*)perm ), signShift );
				m = (uint32_t)_mm_movemask_ps( _mm_permutevar_ps( _mm_cmple_ps( tmin, tmax ), index ) );
			}
			else
			{
				m = (uint32_t)_mm_movemask_ps( _mm_cmple_ps( tmin, tmax ) );
				c0 = child[0], c1 = child[1], c2 = child[2], c3 = child[3];
			}
			// slot 0 first, then up: pushed so the next slot is on top
			if (m & 1)
			{
				if (m & 8) nodeStack[stackPtr++] = c3;
				if (m & 4) nodeStack[stackPtr++] = c2;
				if (m & 2) nodeStack[stackPtr++] = c1;
				nodeIdx = c0;
			}
			else if (m & 2)
			{
				if (m & 8) nodeStack[stackPtr++] = c3;
				if (m & 4) nodeStack[stackPtr++] = c2;
				nodeIdx = c1;
			}
			else if (m & 4)
			{
				if (m & 8) nodeStack[stackPtr++] = c3;
				nodeIdx = c2;
			}
			else if (m & 8) nodeIdx = c3; else
			{
				if (!stackPtr) return false;
				nodeIdx = nodeStack[--stackPtr];
			}
		}
		if constexpr (COUNT) v.leaves++;
		const BVH4_CPU::BVHTriLeaf* leaf = (const BVH4_CPU::BVHTriLeaf*)(data + (nodeIdx & 0x1fffffff));
		if (tinybvh_leaf_occluded( leaf, leafRay, ray, 0, 0 )) return true;
		if (!stackPtr) return false;
		nodeIdx = nodeStack[--stackPtr];
	}
}

template <int ORDER, bool COUNT> static bool Occluded4( const Block4* data, const Ray& ray, Visits& v )
{
	if constexpr (ORDER == OCC_AUTO) return LongInside( ray ) ? Occluded4<OCC_FAR, COUNT>( data, ray, v ) : Occluded4<OCC_LANE, COUNT>( data, ray, v );
	else
	{
		const bool posX = ray.rD.x >= 0, posY = ray.rD.y >= 0, posZ = ray.rD.z >= 0;
		if (posX)
		{
			if (posY) return posZ ? Occluded4Octant<true, true, true, ORDER, COUNT>( data, ray, v ) : Occluded4Octant<true, true, false, ORDER, COUNT>( data, ray, v );
			return posZ ? Occluded4Octant<true, false, true, ORDER, COUNT>( data, ray, v ) : Occluded4Octant<true, false, false, ORDER, COUNT>( data, ray, v );
		}
		if (posY) return posZ ? Occluded4Octant<false, true, true, ORDER, COUNT>( data, ray, v ) : Occluded4Octant<false, true, false, ORDER, COUNT>( data, ray, v );
		return posZ ? Occluded4Octant<false, false, true, ORDER, COUNT>( data, ray, v ) : Occluded4Octant<false, false, false, ORDER, COUNT>( data, ray, v );
	}
}

template <int ORDER> static TraceResult TraceVariant4( const Block4* data, const RaySet& rs )
{
	struct alignas(64) Slot { unsigned char b[64]; };
	std::vector<Slot> slot( rayCount + 2 );
	for (int i = 0; i < rayCount; i++) { Ray r( rs.O[i], rs.D[i], rs.tmax[i] ); memcpy( &slot[i], &r, 64 ); }
	const float* tmax = rs.tmax.data();
	TraceResult res;
	res.nearest.median = res.nearest.p25 = -1;
	uint32_t occ = 0;
	Visits unused;
	res.any = TimePasses( [&]() {
		occ = 0;
		for (int i = 0; i < rayCount; i++) { Ray& r = *(Ray*)&slot[i]; r.hit.t = tmax[i]; occ += Occluded4<ORDER, false>( data, r, unused ) ? 1 : 0; }
	} );
	res.occluded = occ;
	return res;
}

template <int ORDER> static void CountOne4( const SceneDef& sc, const RaySet& rs, const char* name, const BVH4_CPU& bvh4 )
{
	uint32_t libOcc = 0, occ = 0;
	Visits v;
	for (int i = 0; i < rayCount; i++)
	{
		const Ray r( rs.O[i], rs.D[i], rs.tmax[i] );
		libOcc += bvh4.IsOccluded( r ) ? 1 : 0;
		occ += Occluded4<ORDER, true>( bvh4.bvh4Data, r, v ) ? 1 : 0;
	}
	printf( "C %s %s %s %.3f %.3f %u%s\n", sc.name.c_str(), rs.name.c_str(), name, (double)v.nodes / rayCount, (double)v.leaves / rayCount,
		occ, occ == libOcc ? "" : " MISMATCH" );
}

template <int ORDER> static void CountOne( const SceneDef& sc, const RaySet& rs, const char* name, const Block* data, const uint32_t libOcc )
{
	Visits v;
	uint32_t occ = 0;
	for (int i = 0; i < rayCount; i++) { const Ray r( rs.O[i], rs.D[i], rs.tmax[i] ); occ += Occluded<ORDER, true>( data, r, v ) ? 1 : 0; }
	printf( "C %s %s %s %.3f %.3f %u%s; nodes with 2 / 3+ hit children per ray %.3f %.3f\n", sc.name.c_str(), rs.name.c_str(), name,
		(double)v.nodes / rayCount, (double)v.leaves / rayCount, occ, occ == libOcc ? "" : " MISMATCH", (double)v.two / rayCount, (double)v.more / rayCount );
}

static void CountVisits( const SceneDef& sc, const RaySet& rs, const BVH8_CPU& bvh8, const Block* sizeData, const Block* sizeRData,
	const Block* octData, const BVH4_CPU* bvh4 )
{
	if (bvh4) CountOne4<OCC_LANE>( sc, rs, "bvh4lane", *bvh4 ), CountOne4<OCC_FAR>( sc, rs, "bvh4far", *bvh4 ), CountOne4<OCC_AUTO>( sc, rs, "bvh4auto", *bvh4 );
	// per ray: interior nodes and leaves visited; the occluded count must equal the library kernel's
	uint32_t libOcc = 0, hits = 0;
	for (int i = 0; i < rayCount; i++) { const Ray r( rs.O[i], rs.D[i], rs.tmax[i] ); libOcc += bvh8.IsOccluded( r ) ? 1 : 0; }
	Visits v;
	for (int i = 0; i < rayCount; i++)
	{
		Ray r( rs.O[i], rs.D[i], rs.tmax[i] );
		NearestVisits( bvh8.bvh8Data, r, v );
		hits += r.hit.t < rs.tmax[i] ? 1 : 0;
	}
	printf( "C %s %s nearest %.3f %.3f %u\n", sc.name.c_str(), rs.name.c_str(), (double)v.nodes / rayCount, (double)v.leaves / rayCount, hits );
	CountOne<OCC_LANE>( sc, rs, "lane", bvh8.bvh8Data, libOcc );
	CountOne<OCC_LANEUP>( sc, rs, "laneup", bvh8.bvh8Data, libOcc );
	CountOne<OCC_NEAR>( sc, rs, "near", bvh8.bvh8Data, libOcc );
	CountOne<OCC_SORT>( sc, rs, "sort", bvh8.bvh8Data, libOcc );
	CountOne<OCC_FAR>( sc, rs, "far", bvh8.bvh8Data, libOcc );
	CountOne<OCC_FARONE>( sc, rs, "farone", bvh8.bvh8Data, libOcc );
	CountOne<OCC_FAR2>( sc, rs, "far2", bvh8.bvh8Data, libOcc );
	CountOne<OCC_FARONE3>( sc, rs, "farone3", bvh8.bvh8Data, libOcc );
	CountOne<OCC_OCT>( sc, rs, "oct", octData, libOcc );
	CountOne<OCC_AUTO>( sc, rs, "auto", bvh8.bvh8Data, libOcc );
	CountOne<OCC_LANE>( sc, rs, "size", sizeData, libOcc );
	CountOne<OCC_LANE>( sc, rs, "sizer", sizeRData, libOcc );
	fflush( stdout );
}

static TraceResult TracePackets( const BVH4_CPU& bvh, const RaySet& rs )
{
	// WiVeC bundles of TINYBVH_BUNDLE_RAYS consecutive rays, in place (the harness copies each bundle first)
	std::vector<Ray> rays( rayCount );
	for (int i = 0; i < rayCount; i++) rays[i] = Ray( rs.O[i], rs.D[i], rs.tmax[i] );
	const float* tmax = rs.tmax.data();
	TraceResult res;
	res.nearest = TimePasses( [&]() {
		for (int i = 0; i < rayCount; i += TINYBVH_BUNDLE_RAYS)
		{
			for (int j = 0; j < TINYBVH_BUNDLE_RAYS; j++) rays[i + j].hit.t = tmax[i + j];
			bvh.IntersectBundle( &rays[i] );
		}
	} );
	for (int i = 0; i < rayCount; i++) res.hits += rays[i].hit.t < tmax[i] ? 1 : 0;
	uint32_t occ = 0;
	res.any = TimePasses( [&]() {
		occ = 0;
		bool occluded[TINYBVH_BUNDLE_RAYS];
		for (int i = 0; i < rayCount; i += TINYBVH_BUNDLE_RAYS)
		{
			for (int j = 0; j < TINYBVH_BUNDLE_RAYS; j++) rays[i + j].hit.t = tmax[i + j];
			bvh.IsOccludedBundle( &rays[i], occluded );
			for (int j = 0; j < TINYBVH_BUNDLE_RAYS; j++) occ += occluded[j] ? 1 : 0;
		}
	} );
	res.occluded = occ;
	return res;
}

static TraceResult TraceEmbree1( RTCScene scene, const RaySet& rs )
{
	const float* tmax = rs.tmax.data();
	TraceResult res;
	{
		std::vector<RTCRayHit> rh( rayCount );
		for (int i = 0; i < rayCount; i++)
		{
			RTCRayHit& h = rh[i];
			h.ray.org_x = rs.O[i].x, h.ray.org_y = rs.O[i].y, h.ray.org_z = rs.O[i].z, h.ray.tnear = 0;
			h.ray.dir_x = rs.D[i].x, h.ray.dir_y = rs.D[i].y, h.ray.dir_z = rs.D[i].z, h.ray.time = 0;
			h.ray.tfar = tmax[i], h.ray.mask = 0xffffffffu, h.ray.id = 0, h.ray.flags = 0;
			h.hit.geomID = RTC_INVALID_GEOMETRY_ID, h.hit.instID[0] = RTC_INVALID_GEOMETRY_ID;
		}
		res.nearest = TimePasses( [&]() {
			for (int i = 0; i < rayCount; i++)
			{
				rh[i].ray.tfar = tmax[i], rh[i].hit.geomID = RTC_INVALID_GEOMETRY_ID;
				rtcIntersect1( scene, &rh[i] );
			}
		} );
		for (int i = 0; i < rayCount; i++) res.hits += rh[i].hit.geomID != RTC_INVALID_GEOMETRY_ID ? 1 : 0;
	}
	{
		std::vector<RTCRay> r( rayCount );
		for (int i = 0; i < rayCount; i++)
		{
			r[i].org_x = rs.O[i].x, r[i].org_y = rs.O[i].y, r[i].org_z = rs.O[i].z, r[i].tnear = 0;
			r[i].dir_x = rs.D[i].x, r[i].dir_y = rs.D[i].y, r[i].dir_z = rs.D[i].z, r[i].time = 0;
			r[i].tfar = tmax[i], r[i].mask = 0xffffffffu, r[i].id = 0, r[i].flags = 0;
		}
		uint32_t occ = 0;
		res.any = TimePasses( [&]() {
			occ = 0;
			for (int i = 0; i < rayCount; i++) { r[i].tfar = tmax[i]; rtcOccluded1( scene, &r[i] ); occ += r[i].tfar < 0 ? 1 : 0; }
		} );
		res.occluded = occ;
	}
	return res;
}

alignas(64) static const int validMask[16] = { -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1 };

template <int W> struct Packet;
template <> struct Packet<8>
{
	typedef RTCRayHit8 HitType;
	typedef RTCRay8 RayType;
	static void Intersect( RTCScene s, HitType* h, RTCIntersectArguments* a ) { rtcIntersect8( validMask, s, h, a ); }
	static void Occluded( RTCScene s, RayType* r, RTCOccludedArguments* a ) { rtcOccluded8( validMask, s, r, a ); }
};
template <> struct Packet<16>
{
	typedef RTCRayHit16 HitType;
	typedef RTCRay16 RayType;
	static void Intersect( RTCScene s, HitType* h, RTCIntersectArguments* a ) { rtcIntersect16( validMask, s, h, a ); }
	static void Occluded( RTCScene s, RayType* r, RTCOccludedArguments* a ) { rtcOccluded16( validMask, s, r, a ); }
};

template <int W> static TraceResult TraceEmbreePackets( RTCScene scene, const RaySet& rs, const bool coherent )
{
	// packets of W consecutive rays; 'coherent' passes RTC_RAY_QUERY_FLAG_COHERENT, else Embree's defaults (incoherent)
	const int packets = rayCount / W;
	const float* tmax = rs.tmax.data();
	RTCIntersectArguments iargs;
	RTCOccludedArguments oargs;
	rtcInitIntersectArguments( &iargs ), rtcInitOccludedArguments( &oargs );
	iargs.flags = oargs.flags = RTC_RAY_QUERY_FLAG_COHERENT;
	RTCIntersectArguments* ia = coherent ? &iargs : 0;
	RTCOccludedArguments* oa = coherent ? &oargs : 0;
	TraceResult res;
	{
		std::vector<typename Packet<W>::HitType> rh( packets );
		for (int p = 0; p < packets; p++) for (int k = 0; k < W; k++)
		{
			const int i = p * W + k;
			auto& r = rh[p].ray;
			r.org_x[k] = rs.O[i].x, r.org_y[k] = rs.O[i].y, r.org_z[k] = rs.O[i].z, r.tnear[k] = 0;
			r.dir_x[k] = rs.D[i].x, r.dir_y[k] = rs.D[i].y, r.dir_z[k] = rs.D[i].z, r.time[k] = 0;
			r.tfar[k] = tmax[i], r.mask[k] = 0xffffffffu, r.id[k] = 0, r.flags[k] = 0;
			rh[p].hit.geomID[k] = RTC_INVALID_GEOMETRY_ID, rh[p].hit.instID[0][k] = RTC_INVALID_GEOMETRY_ID;
		}
		res.nearest = TimePasses( [&]() {
			for (int p = 0; p < packets; p++)
			{
				for (int k = 0; k < W; k++) rh[p].ray.tfar[k] = tmax[p * W + k], rh[p].hit.geomID[k] = RTC_INVALID_GEOMETRY_ID;
				Packet<W>::Intersect( scene, &rh[p], ia );
			}
		} );
		for (int p = 0; p < packets; p++) for (int k = 0; k < W; k++) res.hits += rh[p].hit.geomID[k] != RTC_INVALID_GEOMETRY_ID ? 1 : 0;
	}
	{
		std::vector<typename Packet<W>::RayType> r( packets );
		for (int p = 0; p < packets; p++) for (int k = 0; k < W; k++)
		{
			const int i = p * W + k;
			r[p].org_x[k] = rs.O[i].x, r[p].org_y[k] = rs.O[i].y, r[p].org_z[k] = rs.O[i].z, r[p].tnear[k] = 0;
			r[p].dir_x[k] = rs.D[i].x, r[p].dir_y[k] = rs.D[i].y, r[p].dir_z[k] = rs.D[i].z, r[p].time[k] = 0;
			r[p].tfar[k] = tmax[i], r[p].mask[k] = 0xffffffffu, r[p].id[k] = 0, r[p].flags[k] = 0;
		}
		uint32_t occ = 0;
		res.any = TimePasses( [&]() {
			occ = 0;
			for (int p = 0; p < packets; p++)
			{
				for (int k = 0; k < W; k++) r[p].tfar[k] = tmax[p * W + k];
				Packet<W>::Occluded( scene, &r[p], oa );
				for (int k = 0; k < W; k++) occ += r[p].tfar[k] < 0 ? 1 : 0;
			}
		} );
		res.occluded = occ;
	}
	return res;
}

// builds: every timed build goes into a fresh object or scene, after one discarded warm-up build
struct BuildTimes { std::vector<double> ms; double sah = -1, epo = -1; };

static void Configure( BVHBuildSettings& s, const bool binned, const bool spatial, const bool optimize )
{
	s.useSIMDifavailable = true, s.enableThreading = true;
	s.binnedBVH = binned, s.useSpatialSplits = spatial, s.postOptimize = optimize;
}

template <class T> static T* TimeTinyBuilds( BuildTimes& bt, const Mesh& m, const bool binned, const bool spatial, const bool optimize,
	const bool warmUp, const int runs )
{
	T* keep = 0;
	double total = 0;
	for (int r = warmUp ? -1 : 0; r < runs; r++)
	{
		T* b = new T();
		Configure( b->settings, binned, spatial, optimize );
		const auto a = Clock::now();
		b->Build( m.verts, m.primCount );
		const double ms = 1000 * Seconds( a );
		delete keep;
		keep = b;
		if (r < 0) continue;
		bt.ms.push_back( ms ), total += ms;
		if (r >= 2 && total > 10000) break; // at least three runs; stop adding after 10 s
	}
	return keep;
}

static void EmbreeError( void*, enum RTCError code, const char* str ) { fprintf( stderr, "embree error %d: %s\n", (int)code, str ? str : "" ); }

static RTCScene NewEmbreeScene( RTCDevice device, const Mesh& m, const RTCBuildQuality quality, double& ms )
{
	RTCScene scene = rtcNewScene( device );
	rtcSetSceneBuildQuality( scene, quality );
	RTCGeometry geom = rtcNewGeometry( device, RTC_GEOMETRY_TYPE_TRIANGLE );
	rtcSetGeometryBuildQuality( geom, quality );
	rtcSetSharedGeometryBuffer( geom, RTC_BUFFER_TYPE_VERTEX, 0, RTC_FORMAT_FLOAT3, m.verts, 0, sizeof( bvhvec4 ), (size_t)m.primCount * 3 );
	rtcSetSharedGeometryBuffer( geom, RTC_BUFFER_TYPE_INDEX, 0, RTC_FORMAT_UINT3, m.indices, 0, 3 * sizeof( uint32_t ), m.primCount );
	rtcCommitGeometry( geom );
	rtcAttachGeometry( scene, geom );
	rtcReleaseGeometry( geom );
	const auto a = Clock::now();
	rtcCommitScene( scene ); // the BVH build
	ms = 1000 * Seconds( a );
	return scene;
}

static RTCScene TimeEmbreeBuilds( BuildTimes& bt, RTCDevice device, const Mesh& m, const RTCBuildQuality quality, const int runs )
{
	RTCScene keep = 0;
	double total = 0;
	for (int r = -1; r < runs; r++)
	{
		double ms;
		RTCScene scene = NewEmbreeScene( device, m, quality, ms );
		if (keep) rtcReleaseScene( keep );
		keep = scene;
		if (r < 0) continue;
		bt.ms.push_back( ms ), total += ms;
		if (r >= 2 && total > 10000) break;
	}
	return keep;
}

static void PrintBuild( const SceneDef& sc, const char* name, const BuildTimes& bt )
{
	std::vector<double> t = bt.ms;
	std::sort( t.begin(), t.end() );
	const size_t n = t.size();
	const double median = n == 0 ? 0 : (n & 1) ? t[n / 2] : 0.5 * (t[n / 2 - 1] + t[n / 2]);
	printf( "B %s %s %.3f %.3f %d %.4f %.4f\n", sc.name.c_str(), name, median, n ? t[0] : 0.0, (int)n, bt.sah, bt.epo );
}

static int RunChild()
{
#ifndef _WIN32
	sched_getaffinity( 0, sizeof( fullMask ), &fullMask );
#endif
	if (useFtz) _mm_setcsr( _mm_getcsr() | 0x8040 ); else _mm_setcsr( _mm_getcsr() & ~0x8040u ); // FTZ (bit 15) and DAZ (bit 6)
	Ray probe;
	if ((size_t)((char*)&probe.hit.prim - (char*)&probe) + sizeof( probe.hit.prim ) > 64 || sizeof( bvhvec4 ) != 16)
	{
		fprintf( stderr, "layout assumption broken: hit record beyond byte 64 of a Ray, or bvhvec4 is not 16 bytes\n" );
		return 1;
	}
	RTCDevice devAuto = rtcNewDevice( 0 ), devAvx2 = rtcNewDevice( "isa=avx2" );
	if (!devAuto || !devAvx2) { fprintf( stderr, "embree: rtcNewDevice failed\n" ); return 1; }
	rtcSetDeviceErrorFunction( devAuto, EmbreeError, 0 );
	rtcSetDeviceErrorFunction( devAvx2, EmbreeError, 0 );
	printf( "I embree %d, native ray4/8/16: auto %d/%d/%d, isa=avx2 %d/%d/%d; mxcsr 0x%04x\n",
		(int)rtcGetDeviceProperty( devAuto, RTC_DEVICE_PROPERTY_VERSION ),
		(int)rtcGetDeviceProperty( devAuto, RTC_DEVICE_PROPERTY_NATIVE_RAY4_SUPPORTED ),
		(int)rtcGetDeviceProperty( devAuto, RTC_DEVICE_PROPERTY_NATIVE_RAY8_SUPPORTED ),
		(int)rtcGetDeviceProperty( devAuto, RTC_DEVICE_PROPERTY_NATIVE_RAY16_SUPPORTED ),
		(int)rtcGetDeviceProperty( devAvx2, RTC_DEVICE_PROPERTY_NATIVE_RAY4_SUPPORTED ),
		(int)rtcGetDeviceProperty( devAvx2, RTC_DEVICE_PROPERTY_NATIVE_RAY8_SUPPORTED ),
		(int)rtcGetDeviceProperty( devAvx2, RTC_DEVICE_PROPERTY_NATIVE_RAY16_SUPPORTED ), _mm_getcsr() );
	fflush( stdout );
	const bool needBvh2 = timeBuilds || Has( layoutList, "bvh2" );
	const bool needBvh4 = timeBuilds || Has( layoutList, "bvh4" ) || Has( layoutList, "bvh4p" ) || HasPrefix( layoutList, "o4" ) ||
		(countMode && Has( layoutList, "bvh4" ));
	const bool needBvh8 = timeBuilds || countMode || Has( layoutList, "bvh8" ) || Has( layoutList, "bvh8noftz" ) || HasPrefix( layoutList, "o8" );
	const bool needAuto = timeBuilds || Has( layoutList, "e1" ) || Has( layoutList, "e8" ) || Has( layoutList, "e1noftz" ) ||
		Has( layoutList, "e8c" ) || Has( layoutList, "e16c" );
	const bool needAvx2 = Has( layoutList, "e1avx2" ) || Has( layoutList, "e8avx2" );
	bool pinReported = false;
	for (const std::string& sceneName : sceneList)
	{
		SceneDef sc;
		if (!GetScene( sceneName, sc )) { fprintf( stderr, "unknown scene %s\n", sceneName.c_str() ); return 1; }
		Unpin();
		Mesh m;
		const auto loadStart = Clock::now();
		for (int f = 0; f < 2; f++) if (sc.file[f] && !LoadMesh( m, sc.file[f] )) { fprintf( stderr, "cannot load %s\n", sc.file[f] ); return 1; }
		m.indices = new uint32_t[(size_t)m.primCount * 3];
		for (uint32_t i = 0; i < m.primCount * 3; i++) m.indices[i] = i;
		printf( "S %s %u %.3f\n", sc.name.c_str(), m.primCount, Seconds( loadStart ) );
		// ray sets; bounce and AO rays come from a single-threaded (deterministic) default build
		std::vector<RaySet> sets( raySetList.size() );
		const auto genStart = Clock::now();
		{
			BVH* genBvh = 0;
			if (Has( raySetList, "diffuse" ) || Has( raySetList, "ao" ))
			{
				genBvh = new BVH();
				genBvh->settings.useSIMDifavailable = true, genBvh->settings.enableThreading = false;
				genBvh->Build( m.verts, m.primCount );
			}
			for (size_t s = 0; s < raySetList.size(); s++)
			{
				GenerateRays( sets[s], raySetList[s], m, sc, genBvh );
				printf( "H %s %s %016llx\n", sc.name.c_str(), sets[s].name.c_str(), (unsigned long long)sets[s].hash );
			}
			delete genBvh;
		}
		printf( "R %s %.3f\n", sc.name.c_str(), Seconds( genStart ) );
		fflush( stdout );
		// builds
		BVH* bvh2 = 0;
		BVH4_CPU* bvh4 = 0;
		BVH8_CPU* bvh8 = 0;
		RTCScene sceneAuto = 0, sceneAvx2 = 0;
		const bool metrics = childIdx == 0; // SAH and EPO depend only on the tree: one process computes them
		if (timeBuilds)
		{
			BuildTimes bt;
			delete TimeTinyBuilds<BVH>( bt, m, false, false, false, true, 5 );
			PrintBuild( sc, "bvh2-bonsai", bt ), bt = BuildTimes();
			BVH* binned = TimeTinyBuilds<BVH>( bt, m, true, false, false, true, 5 );
			if (metrics) bt.sah = binned->SAHCost(), bt.epo = binned->EPOCost();
			delete binned;
			PrintBuild( sc, "bvh2-binned", bt ), bt = BuildTimes();
			bvh2 = TimeTinyBuilds<BVH>( bt, m, true, true, true, false, 1 );
			if (metrics) bt.sah = bvh2->SAHCost(), bt.epo = bvh2->EPOCost();
			PrintBuild( sc, "bvh2-sbvh-opt", bt ), bt = BuildTimes();
			bvh4 = TimeTinyBuilds<BVH4_CPU>( bt, m, true, true, true, false, 1 );
			if (metrics) bt.sah = bvh4->bvh4.SAHCost();
			PrintBuild( sc, "bvh4-sbvh-opt", bt ), bt = BuildTimes();
			bvh8 = TimeTinyBuilds<BVH8_CPU>( bt, m, true, true, true, false, 1 );
			if (metrics) bt.sah = bvh8->bvh8.SAHCost(), bt.epo = bvh8->bvh8.bvh.EPOCost();
			PrintBuild( sc, "bvh8-sbvh-opt", bt ), bt = BuildTimes();
			rtcReleaseScene( TimeEmbreeBuilds( bt, devAuto, m, RTC_BUILD_QUALITY_LOW, 5 ) );
			PrintBuild( sc, "embree-low", bt ), bt = BuildTimes();
			rtcReleaseScene( TimeEmbreeBuilds( bt, devAuto, m, RTC_BUILD_QUALITY_MEDIUM, 5 ) );
			PrintBuild( sc, "embree-medium", bt ), bt = BuildTimes();
			sceneAuto = TimeEmbreeBuilds( bt, devAuto, m, RTC_BUILD_QUALITY_HIGH, 3 );
			PrintBuild( sc, "embree-high", bt );
		}
		else
		{
			BuildTimes unused;
			if (needBvh2) bvh2 = TimeTinyBuilds<BVH>( unused, m, true, true, true, false, 1 );
			if (needBvh4) bvh4 = TimeTinyBuilds<BVH4_CPU>( unused, m, true, true, true, false, 1 );
			if (needBvh8) bvh8 = TimeTinyBuilds<BVH8_CPU>( unused, m, true, true, true, false, 1 );
			double ms;
			if (needAuto) sceneAuto = NewEmbreeScene( devAuto, m, RTC_BUILD_QUALITY_HIGH, ms );
		}
		if (needAvx2) { double ms; sceneAvx2 = NewEmbreeScene( devAvx2, m, RTC_BUILD_QUALITY_HIGH, ms ); }
		// ruben-002: copies of the BVH8 node data with each node's children in subtree-size order
		Block* sizeData = 0, * sizeRData = 0;
		if (bvh8 && (countMode || Has( layoutList, "o8size" ) || Has( layoutList, "o8sizeauto" ))) sizeData = SizeOrderedCopy( *bvh8, true );
		if (bvh8 && (countMode || Has( layoutList, "o8sizer" ))) sizeRData = SizeOrderedCopy( *bvh8, false );
		Block* octData = bvh8 && (countMode || Has( layoutList, "o8oct" )) ? OctOrderCopy( *bvh8 ) : 0;
		if (bvh8 || bvh4)
		{
			autoMin = bvh8 ? bvh8->aabbMin : bvh4->aabbMin, autoMax = bvh8 ? bvh8->aabbMax : bvh4->aabbMax;
			autoLong = 0.1f * tinybvh_length( autoMax - autoMin );
			printf( "I %s root bounds (%.2f %.2f %.2f)-(%.2f %.2f %.2f); auto variants order far first beyond %.3f\n", sc.name.c_str(),
				autoMin.x, autoMin.y, autoMin.z, autoMax.x, autoMax.y, autoMax.z, autoLong );
		}
		if (countMode) for (const RaySet& rs : sets) CountVisits( sc, rs, *bvh8, sizeData, sizeRData, octData, bvh4 );
		fflush( stdout );
		// traversal, pinned; layout order reverses in odd processes
		PinTo( pinCpu );
		if (!pinReported) printf( "I pinned to cpu %d, running on cpu %d\n", pinCpu, CurrentCpu() ), pinReported = true;
		std::vector<std::string> order = countMode ? std::vector<std::string>() : layoutList;
		if (childIdx & 1) std::reverse( order.begin(), order.end() );
		for (const RaySet& rs : sets) for (const std::string& layout : order)
		{
			const bool noFtz = layout.find( "noftz" ) != std::string::npos;
			const unsigned csr = _mm_getcsr();
			if (noFtz) _mm_setcsr( csr & ~0x8040u );
			TraceResult r;
			bool ok = true;
			if (layout == "bvh2" && bvh2) r = TraceSingle( *bvh2, rs );
			else if (layout == "bvh4" && bvh4) r = TraceSingle( *bvh4, rs );
			else if (layout == "bvh4p" && bvh4) r = TracePackets( *bvh4, rs );
			else if ((layout == "bvh8" || layout == "bvh8noftz") && bvh8) r = TraceSingle( *bvh8, rs );
			else if ((layout == "e1" || layout == "e1noftz") && sceneAuto) r = TraceEmbree1( sceneAuto, rs );
			else if (layout == "e8" && sceneAuto) r = TraceEmbreePackets<8>( sceneAuto, rs, false );
			else if (layout == "e8c" && sceneAuto) r = TraceEmbreePackets<8>( sceneAuto, rs, true );
			else if (layout == "e16c" && sceneAuto) r = TraceEmbreePackets<16>( sceneAuto, rs, true );
			else if (layout == "e1avx2" && sceneAvx2) r = TraceEmbree1( sceneAvx2, rs );
			else if (layout == "e8avx2" && sceneAvx2) r = TraceEmbreePackets<8>( sceneAvx2, rs, false );
			else if (layout == "o8lane" && bvh8) r = TraceVariant<OCC_LANE>( bvh8->bvh8Data, rs );
			else if (layout == "o8sort" && bvh8) r = TraceVariant<OCC_SORT>( bvh8->bvh8Data, rs );
			else if (layout == "o8near" && bvh8) r = TraceVariant<OCC_NEAR>( bvh8->bvh8Data, rs );
			else if (layout == "o8far" && bvh8) r = TraceVariant<OCC_FAR>( bvh8->bvh8Data, rs );
			else if (layout == "o8farone" && bvh8) r = TraceVariant<OCC_FARONE>( bvh8->bvh8Data, rs );
			else if (layout == "o8far2" && bvh8) r = TraceVariant<OCC_FAR2>( bvh8->bvh8Data, rs );
			else if (layout == "o8farone3" && bvh8) r = TraceVariant<OCC_FARONE3>( bvh8->bvh8Data, rs );
			else if (layout == "o8oct" && octData) r = TraceVariant<OCC_OCT>( octData, rs );
			else if (layout == "o8auto" && bvh8) r = TraceVariant<OCC_AUTO>( bvh8->bvh8Data, rs );
			else if (layout == "o8sizeauto" && sizeData) r = TraceVariant<OCC_AUTO>( sizeData, rs );
			else if (layout == "o4auto" && bvh4) r = TraceVariant4<OCC_AUTO>( bvh4->bvh4Data, rs );
			else if (layout == "o4lane" && bvh4) r = TraceVariant4<OCC_LANE>( bvh4->bvh4Data, rs );
			else if (layout == "o4far" && bvh4) r = TraceVariant4<OCC_FAR>( bvh4->bvh4Data, rs );
			else if (layout == "o8size" && sizeData) r = TraceVariant<OCC_LANE>( sizeData, rs );
			else if (layout == "o8sizer" && sizeRData) r = TraceVariant<OCC_LANE>( sizeRData, rs );
			else ok = false;
			_mm_setcsr( csr );
			if (!ok) { fprintf( stderr, "unknown or unbuilt layout %s\n", layout.c_str() ); continue; }
			printf( "T %s %s %s %.9f %.9f %.9f %.9f %u %u\n", sc.name.c_str(), rs.name.c_str(), layout.c_str(),
				r.nearest.median, r.nearest.p25, r.any.median, r.any.p25, r.hits, r.occluded );
			fflush( stdout );
		}
		Unpin();
		if (sizeData) free64( sizeData );
		if (sizeRData) free64( sizeRData );
		if (octData) free64( octData );
		delete bvh2;
		delete bvh4;
		delete bvh8;
		if (sceneAuto) rtcReleaseScene( sceneAuto );
		if (sceneAvx2) rtcReleaseScene( sceneAvx2 );
	}
	rtcReleaseDevice( devAuto );
	rtcReleaseDevice( devAvx2 );
	return 0;
}

// parent: runs the children one after another and prints the summary
struct Values
{
	std::vector<double> v;
	double Median() const
	{
		std::vector<double> t = v;
		std::sort( t.begin(), t.end() );
		const size_t n = t.size();
		return n == 0 ? 0 : (n & 1) ? t[n / 2] : 0.5 * (t[n / 2 - 1] + t[n / 2]);
	}
	double Min() const { return v.empty() ? 0 : *std::min_element( v.begin(), v.end() ); }
	double Max() const { return v.empty() ? 0 : *std::max_element( v.begin(), v.end() ); }
};

struct TraceAgg { Values nearest, any, nearRatio, anyRatio, libRatio; std::vector<uint32_t> hits, occluded; };
struct BuildAgg { Values median, minimum; int runs = 0; double sah = -1, epo = -1; };

static std::string Agree( const std::vector<uint32_t>& v )
{
	char b[64];
	bool same = true;
	for (uint32_t x : v) same &= x == v[0];
	if (same) { snprintf( b, sizeof( b ), "%u", v.empty() ? 0u : v[0] ); return b; }
	std::string s;
	for (size_t i = 0; i < v.size(); i++) snprintf( b, sizeof( b ), "%s%u", i ? "/" : "", v[i] ), s += b;
	return s;
}

static int RunParent( const char* exe, const std::string& args )
{
	printf( "cpu_baseline: %d processes x %d timed passes of %d rays per measurement; Mrays/s from each process's median pass,\n",
		processCount, timedRuns, rayCount );
	printf( "  then the median over processes with [min-max] of the process medians; e1x: ratio to Embree rtcIntersect1 (auto ISA), same process\n" );
	printf( "machine: %s; %s; %u hardware threads; %s; pinned cpu %d; ftz/daz %s\n", CpuName().c_str(), OsName().c_str(),
		std::thread::hardware_concurrency(), CompilerName().c_str(), pinCpu, useFtz ? "on" : "off" );
	if (countMode) printf( "untimed counts per ray: count <scene> <set> <variant> <interior nodes> <leaves> <occluded, or hits for nearest>\n" );
	fflush( stdout );
	const auto start = Clock::now();
	std::vector<std::vector<std::string>> out( processCount );
	int failures = 0;
	for (int p = 0; p < processCount; p++)
	{
		char cmd[4096];
	#ifdef _WIN32
		snprintf( cmd, sizeof( cmd ), "\"\"%s\" %s --child %d\"", exe, args.c_str(), p );
		FILE* f = _popen( cmd, "r" );
	#else
		snprintf( cmd, sizeof( cmd ), "\"%s\" %s --child %d", exe, args.c_str(), p );
		FILE* f = popen( cmd, "r" );
	#endif
		if (!f) { printf( "process %d: cannot start\n", p ); failures++; continue; }
		char line[8192];
		while (fgets( line, sizeof( line ), f ))
		{
			size_t n = strlen( line );
			while (n && (line[n - 1] == '\n' || line[n - 1] == '\r')) line[--n] = 0;
			out[p].push_back( line );
		}
	#ifdef _WIN32
		const int status = _pclose( f );
	#else
		const int status = pclose( f );
	#endif
		if (status != 0) printf( "process %d: failed, status %d\n", p, status ), failures++;
	}
	// aggregate, keeping the order of first appearance
	std::vector<std::string> sceneOrder, traceOrder, buildOrder;
	std::map<std::string, std::string> sceneInfo;
	std::map<std::string, std::map<std::string, std::vector<std::string>>> hashes; // scene -> set -> per process
	std::map<std::string, TraceAgg> traces;
	std::map<std::string, BuildAgg> builds;
	for (int p = 0; p < processCount; p++)
	{
		std::map<std::string, std::pair<double, double>> e1; // scene + set -> e1 nearest/any Mrays/s, this process
		std::map<std::string, double> lib; // scene + set + width -> library bvh8 / bvh4 any-hit Mrays/s, this process
		for (const std::string& l : out[p]) if (l.rfind( "T ", 0 ) == 0)
		{
			char sc[64], rs[64], lay[64];
			double nm, np, am, ap;
			unsigned h, o;
			if (sscanf( l.c_str(), "T %63s %63s %63s %lf %lf %lf %lf %u %u", sc, rs, lay, &nm, &np, &am, &ap, &h, &o ) != 9) continue;
			if (!strcmp( lay, "e1" )) e1[std::string( sc ) + " " + rs] = { rayCount / nm * 1e-6, rayCount / am * 1e-6 };
			if (!strcmp( lay, "bvh8" )) lib[std::string( sc ) + " " + rs + " 8"] = rayCount / am * 1e-6;
			if (!strcmp( lay, "bvh4" )) lib[std::string( sc ) + " " + rs + " 4"] = rayCount / am * 1e-6;
		}
		for (const std::string& l : out[p])
		{
			char a[64], b[64], c[64];
			if (l.rfind( "I ", 0 ) == 0) { if (p == 0) printf( "process 0: %s\n", l.c_str() + 2 ); continue; }
			if (l.rfind( "C ", 0 ) == 0) { if (p == 0) printf( "count %s\n", l.c_str() + 2 ); continue; }
			if (l.rfind( "S ", 0 ) == 0)
			{
				unsigned tris;
				double load;
				if (sscanf( l.c_str(), "S %63s %u %lf", a, &tris, &load ) != 3) continue;
				if (std::find( sceneOrder.begin(), sceneOrder.end(), a ) == sceneOrder.end())
				{
					sceneOrder.push_back( a );
					snprintf( c, sizeof( c ), "%u tris, load %.2f s", tris, load );
					sceneInfo[a] = c;
				}
			}
			else if (l.rfind( "H ", 0 ) == 0)
			{
				char h[64];
				if (sscanf( l.c_str(), "H %63s %63s %63s", a, b, h ) == 3) hashes[a][b].push_back( h );
			}
			else if (l.rfind( "R ", 0 ) == 0 && p == 0)
			{
				double gen;
				if (sscanf( l.c_str(), "R %63s %lf", a, &gen ) == 2) snprintf( c, sizeof( c ), ", rays made in %.1f s", gen ), sceneInfo[a] += c;
			}
			else if (l.rfind( "T ", 0 ) == 0)
			{
				double nm, np, am, ap;
				unsigned h, o;
				if (sscanf( l.c_str(), "T %63s %63s %63s %lf %lf %lf %lf %u %u", a, b, c, &nm, &np, &am, &ap, &h, &o ) != 9) continue;
				const std::string key = std::string( a ) + " " + b + " " + c;
				if (!traces.count( key )) traceOrder.push_back( key );
				TraceAgg& t = traces[key];
				const bool timedNear = nm > 0; // the o8 layouts time any hit only
				const double nearM = timedNear ? rayCount / nm * 1e-6 : 0, anyM = rayCount / am * 1e-6;
				if (timedNear) t.nearest.v.push_back( nearM ), t.hits.push_back( h );
				t.any.v.push_back( anyM ), t.occluded.push_back( o );
				auto e = e1.find( std::string( a ) + " " + b );
				if (e != e1.end())
				{
					if (timedNear) t.nearRatio.v.push_back( nearM / e->second.first );
					t.anyRatio.v.push_back( anyM / e->second.second );
				}
				if (c[0] == 'o' && (c[1] == '8' || c[1] == '4'))
				{
					auto g = lib.find( std::string( a ) + " " + b + " " + c[1] );
					if (g != lib.end()) t.libRatio.v.push_back( anyM / g->second );
				}
			}
			else if (l.rfind( "B ", 0 ) == 0)
			{
				double med, mn, sah, epo;
				int runs;
				if (sscanf( l.c_str(), "B %63s %63s %lf %lf %d %lf %lf", a, b, &med, &mn, &runs, &sah, &epo ) != 7) continue;
				const std::string key = std::string( a ) + " " + b;
				if (!builds.count( key )) buildOrder.push_back( key );
				BuildAgg& g = builds[key];
				g.median.v.push_back( med ), g.minimum.v.push_back( mn ), g.runs = runs;
				if (sah >= 0) g.sah = sah;
				if (epo >= 0) g.epo = epo;
			}
		}
	}
	for (const std::string& scene : sceneOrder)
	{
		std::string rays;
		bool same = true;
		for (auto& set : hashes[scene])
		{
			for (const std::string& h : set.second) same &= h == set.second[0];
			rays += " " + set.first + " " + set.second[0];
		}
		printf( "scene %s: %s; ray hashes%s (%s across processes)\n", scene.c_str(), sceneInfo[scene].c_str(), rays.c_str(), same ? "same" : "DIFFERENT" );
		for (const std::string& key : traceOrder) if (key.rfind( scene + " ", 0 ) == 0)
		{
			const TraceAgg& t = traces[key];
			char ratio[64] = "e1x n/a", nearText[64] = "near     n/a", libText[48] = "";
			if (!t.nearest.v.empty()) snprintf( nearText, sizeof( nearText ), "near %7.2f [%.2f-%.2f]", t.nearest.Median(), t.nearest.Min(), t.nearest.Max() );
			if (!t.anyRatio.v.empty())
			{
				if (t.nearRatio.v.empty()) snprintf( ratio, sizeof( ratio ), "e1x -/%.2f", t.anyRatio.Median() );
				else snprintf( ratio, sizeof( ratio ), "e1x %.2f/%.2f", t.nearRatio.Median(), t.anyRatio.Median() );
			}
			// libx: any hit relative to the library kernel of the same width (bvh8, bvh4) in the same process, median [min-max]
			if (!t.libRatio.v.empty()) snprintf( libText, sizeof( libText ), " libx %.3f [%.3f-%.3f]", t.libRatio.Median(), t.libRatio.Min(), t.libRatio.Max() );
			printf( "trace %-30s %s any %7.2f [%.2f-%.2f] %s%s hits %s occl %s\n", key.c_str(), nearText,
				t.any.Median(), t.any.Min(), t.any.Max(), ratio, libText, t.hits.empty() ? "-" : Agree( t.hits ).c_str(),
				Agree( t.occluded ).c_str() );
		}
		for (const std::string& key : buildOrder) if (key.rfind( scene + " ", 0 ) == 0)
		{
			const BuildAgg& g = builds[key];
			char metrics[96] = "";
			if (g.sah >= 0) snprintf( metrics, sizeof( metrics ), " sah %.2f", g.sah );
			if (g.epo >= 0) snprintf( metrics + strlen( metrics ), sizeof( metrics ) - strlen( metrics ), " epo %.2f", g.epo );
			printf( "build %-26s %10.1f ms [%.1f-%.1f] min %.1f, %d runs/process%s\n", key.c_str(), g.median.Median(),
				g.median.Min(), g.median.Max(), g.minimum.Min(), g.runs, metrics );
		}
	}
	printf( "done: %d processes, %d failed, %.1f s\n", processCount, failures, Seconds( start ) );
	return failures ? 1 : 0;
}

// ruben-003: --buildscan 1 times the builders against the thread count, with phase times and page faults per build.
static int scanThreads = 24, scanRuns = 5;
static bool buildScan = false, scanPin = true;
static std::string scanMem = "default"; // default, keep (heap only, never trimmed: memory reused across builds), thp (glibc.malloc.hugetlb=1)

// Lab pool: the host plus N - 1 workers behind BVHContext's spawn, barrier and parallel_for hooks; it records when each thread is busy.
struct BusyMark { Clock::time_point t; int cpu; bool busy; };
struct Profile { double wall = 0, busy = 0, serial = 0; };
static thread_local int labThread = -1; // the calling thread's index in the lab pool; 0 is the host
static bool IsZen5( const int cpu ) { return (cpu >= 0 && cpu < 4) || (cpu >= 12 && cpu < 16); } // fastcpu, Linux numbering

static void PinToSet( const std::vector<int>& cpus )
{
#ifdef _WIN32
	DWORD_PTR mask = 0;
	for (const int c : cpus) mask |= (DWORD_PTR)1 << c;
	SetThreadAffinityMask( GetCurrentThread(), mask );
#else
	cpu_set_t s;
	CPU_ZERO( &s );
	for (const int c : cpus) CPU_SET( c, &s );
	sched_setaffinity( 0, sizeof( s ), &s );
#endif
}

class LabPool
{
public:
	struct Job { void (*fn)(void*) = 0; bool spawned = false; alignas(16) unsigned char payload[96]; };
	struct alignas(64) PerThread { std::vector<BusyMark> v; size_t n = 0; };
	LabPool( const int n, const std::vector<int>& pinned ) : threads( n ), cpus( pinned ), per( n )
	{
		for (PerThread& p : per) p.v.resize( 1 << 16 );
		labThread = 0;
		for (int i = 1; i < n; i++) workers.emplace_back( [this, i] { WorkerMain( i ); } );
	}
	~LabPool()
	{
		{ std::lock_guard<std::mutex> l( lock ); quit.store( true ); }
		wake.notify_all();
		for (std::thread& w : workers) w.join();
		labThread = -1;
	}
	void Spawn( void (*fn)(void*), const void* payload, const uint32_t size )
	{
		Job j;
		if (size > sizeof( j.payload )) { fprintf( stderr, "lab pool: spawn payload of %u bytes\n", size ); exit( 1 ); }
		j.fn = fn, j.spawned = true, memcpy( j.payload, payload, size );
		pending.fetch_add( 1, std::memory_order_acq_rel );
		Push( j, false );
	}
	void Barrier()
	{
		Mark( false );
		Job job;
		while (pending.load( std::memory_order_acquire ) > 0) { if (Pop( job )) Run( job ); else _mm_pause(); }
		Mark( true );
	}
	void ParallelFor( const uint32_t n, void (*fn)(uint32_t, void*), void* payload )
	{
		if (n == 0) return;
		if (threads == 1 || n == 1) { for (uint32_t i = 0; i < n; i++) fn( i, payload ); return; }
		ForState* s = new ForState;
		s->n = n, s->fn = fn, s->payload = payload;
		const uint32_t helpers = std::min( n - 1, (uint32_t)threads - 1 );
		s->refs.store( 1 + (int)helpers );
		Job j;
		j.fn = ForHelper, memcpy( j.payload, &s, sizeof( s ) );
		for (uint32_t h = 0; h < helpers; h++) Push( j, true ); // ahead of spawned subtrees: the caller waits for these
		ForItems( s );
		if (s->done.load( std::memory_order_acquire ) < n)
		{
			Mark( false ); // waits for items that other threads claimed; takes up no other work meanwhile
			while (s->done.load( std::memory_order_acquire ) < n) _mm_pause();
			Mark( true );
		}
		ForRelease( s );
	}
	void BeginBuild()
	{
		Quiesce();
		for (PerThread& p : per) p.n = 0;
		overflow = false, recording.store( true );
		Mark( true );
	}
	void EndBuild() { Mark( false ), recording.store( false ), Quiesce(); }
	// busy thread time per window [bounds[i], bounds[i + 1]), and the share of busy time on Zen 5 cores
	std::vector<Profile> Analyze( const std::vector<Clock::time_point>& bounds, double& zen5 ) const
	{
		struct Ev { Clock::time_point t; int d; };
		std::vector<Ev> ev;
		double onZen5 = 0, all = 0;
		for (const PerThread& p : per)
		{
			bool busy = false;
			Clock::time_point since = bounds.front();
			int cpu = -1;
			for (size_t k = 0; k < p.n; k++)
			{
				const BusyMark& m = p.v[k];
				if (m.busy == busy) continue;
				busy = m.busy, ev.push_back( { m.t, busy ? 1 : -1 } );
				if (busy) { since = m.t, cpu = m.cpu; continue; }
				const double d = std::chrono::duration<double>( m.t - since ).count();
				all += d, onZen5 += IsZen5( cpu ) ? d : 0;
			}
			if (busy) ev.push_back( { bounds.back(), -1 } );
		}
		std::sort( ev.begin(), ev.end(), []( const Ev& a, const Ev& b ) { return a.t < b.t; } );
		std::vector<Profile> w( bounds.size() - 1 );
		int k = 0;
		size_t win = 0;
		Clock::time_point prev = bounds.front();
		auto advance = [&]( const Clock::time_point to )
		{
			while (prev < to && win < w.size())
			{
				const Clock::time_point end = std::min( to, bounds[win + 1] );
				if (end > prev)
				{
					const double d = std::chrono::duration<double>( end - prev ).count();
					w[win].wall += d, w[win].busy += k * d, w[win].serial += k <= 1 ? d : 0;
					prev = end;
				}
				if (prev >= bounds[win + 1]) win++;
			}
		};
		for (const Ev& e : ev)
		{
			if (e.t > prev) advance( e.t );
			k += e.d;
		}
		advance( bounds.back() );
		zen5 = all > 0 ? onZen5 / all : 0;
		return w;
	}
	bool overflow = false;
private:
	struct ForState { std::atomic<uint32_t> next{ 0 }, done{ 0 }; std::atomic<int> refs{ 1 }; uint32_t n = 0; void (*fn)(uint32_t, void*) = 0; void* payload = 0; };
	static void ForItems( ForState* s )
	{
		for (uint32_t i; (i = s->next.fetch_add( 1, std::memory_order_relaxed )) < s->n; )
			s->fn( i, s->payload ), s->done.fetch_add( 1, std::memory_order_release );
	}
	static void ForRelease( ForState* s ) { if (s->refs.fetch_sub( 1, std::memory_order_acq_rel ) == 1) delete s; }
	static void ForHelper( void* p ) { ForState* s; memcpy( &s, p, sizeof( s ) ); ForItems( s ); ForRelease( s ); }
	void Mark( const bool busy )
	{
		if (!recording.load( std::memory_order_relaxed ) || labThread < 0) return;
		PerThread& p = per[labThread];
		if (p.n < p.v.size()) p.v[p.n++] = { Clock::now(), CurrentCpu(), busy }; else overflow = true;
	}
	void Push( const Job& j, const bool front )
	{
		bool notify;
		{
			std::lock_guard<std::mutex> l( lock );
			if (front) queue.push_front( j ); else queue.push_back( j );
			queued.fetch_add( 1, std::memory_order_release );
			notify = parked > 0;
		}
		if (notify) wake.notify_one();
	}
	bool Pop( Job& j )
	{
		if (queued.load( std::memory_order_acquire ) == 0) return false;
		std::lock_guard<std::mutex> l( lock );
		if (queue.empty()) return false;
		j = queue.front(), queue.pop_front(), queued.fetch_sub( 1, std::memory_order_relaxed );
		return true;
	}
	void Run( Job& j )
	{
		running.fetch_add( 1, std::memory_order_acq_rel );
		Mark( true );
		j.fn( j.payload );
		Mark( false );
		if (j.spawned) pending.fetch_sub( 1, std::memory_order_acq_rel );
		running.fetch_sub( 1, std::memory_order_acq_rel );
	}
	void Quiesce() // runs stale parallel-for helpers, so no thread records into the next build
	{
		Job job;
		while (true)
		{
			if (Pop( job )) { Run( job ); continue; }
			if (running.load( std::memory_order_acquire ) == 0) break;
			_mm_pause();
		}
	}
	void WorkerMain( const int i )
	{
		labThread = i;
		if (!cpus.empty()) PinTo( cpus[i] ); else Unpin();
		Job job;
		while (true)
		{
			if (Pop( job )) { Run( job ); continue; }
			const Clock::time_point until = Clock::now() + std::chrono::microseconds( 100 ); // spin as the builtin pool does, then park
			while (queued.load( std::memory_order_acquire ) == 0 && !quit.load( std::memory_order_relaxed ) && Clock::now() < until) _mm_pause();
			if (queued.load( std::memory_order_acquire ) > 0) continue;
			std::unique_lock<std::mutex> l( lock );
			if (quit.load()) return;
			if (!queue.empty()) continue;
			parked++;
			wake.wait( l, [this] { return quit.load() || !queue.empty(); } );
			parked--;
			if (quit.load()) return;
		}
	}
	int threads;
	std::vector<int> cpus; // cpus[i]: the core of thread i; empty: unpinned
	std::vector<PerThread> per;
	std::vector<std::thread> workers;
	std::mutex lock;
	std::condition_variable wake;
	std::deque<Job> queue;
	int parked = 0;
	std::atomic<int> queued{ 0 }, running{ 0 };
	std::atomic<int64_t> pending{ 0 }; // spawned jobs not finished; the barrier waits for zero
	std::atomic<bool> quit{ false }, recording{ false };
};

static void LabSpawn( void (*fn)(void*), const void* payload, uint32_t size, void* u ) { ((LabPool*)u)->Spawn( fn, payload, size ); }
static void LabBarrier( void* u ) { ((LabPool*)u)->Barrier(); }
static void LabParallelFor( uint32_t n, void (*fn)(uint32_t, void*), void* payload, void* u ) { ((LabPool*)u)->ParallelFor( n, fn, payload ); }
static BVHContext LabContext( LabPool* pool )
{
	BVHContext c;
	c.spawn = LabSpawn, c.barrier = LabBarrier, c.parallel_for = LabParallelFor, c.userdata = pool;
	return c;
}

// the cores of an N-thread scan point: the host on CPU 2, then Zen 5 cores, their SMT siblings, Zen 5c cores (fastcpu numbering)
static std::vector<int> ScanCpus( const int n )
{
	if (n == 8) return { 2, 3, 0, 1, 14, 15, 12, 13 };
	static const int order[24] = { 2, 3, 0, 1, 4, 5, 6, 7, 8, 9, 10, 11, 14, 15, 12, 13, 16, 17, 18, 19, 20, 21, 22, 23 };
	return std::vector<int>( order, order + std::max( 1, std::min( n, 24 ) ) );
}

struct Usage { double user = 0, sys = 0, minflt = 0; };
static Usage GetUsage()
{
	Usage r;
#ifndef _WIN32
	rusage u;
	getrusage( RUSAGE_SELF, &u );
	r.user = u.ru_utime.tv_sec * 1e3 + u.ru_utime.tv_usec * 1e-3, r.sys = u.ru_stime.tv_sec * 1e3 + u.ru_stime.tv_usec * 1e-3;
	r.minflt = (double)u.ru_minflt;
#endif
	return r;
}

// Phase copies: the steps of BVH::Build with timestamps between them. Explicit instantiation may name private members,
// so the library's own private steps are called; only BuildBonsai / BuildBonsaiTrees are copied, from tiny_bvh_base.h.
template <class Tag, typename Tag::type M> struct Expose { friend typename Tag::type Get( Tag ) { return M; } };
#define EXPOSE( tag, T, member ) struct tag { using type = T; friend type Get( tag ); }; template struct Expose<tag, &member>;
typedef impl::BVHBase<float, uint32_t> BVHBaseF;
EXPOSE( XPrepare, void (BVH::*)(const bvhvec4slice&, const uint32_t*, uint32_t, uint32_t), BVH::PrepareSIMDBuild )
EXPOSE( XSubtree, void (BVH::*)(uint32_t, uint32_t, bool, bool), BVH::BuildSIMDSubtree )
EXPOSE( XFinalize, void (BVH::*)(), BVH::BuildSIMDFinalize )
EXPOSE( XCell, void (BVH::*)(uint32_t, bool), BVH::BuildBonsaiCell )
EXPOSE( XPrune, uint32_t (BVH::*)(uint32_t, float, BVH::BVHNode*, uint32_t*) const, BVH::BonsaiPrune )
EXPOSE( XStartCounter, void (BVH::*)(), BVH::StartNodeCounter )
EXPOSE( XNodePtr, std::atomic<uint32_t>* BVH::*, BVH::atomicNewNodePtr )
EXPOSE( XScratch, uint32_t* BVH::*, BVH::scratchPad )
EXPOSE( XHQPrepare, void (BVH::*)(const bvhvec4slice&, const uint32_t*, uint32_t), BVH::PrepareHQBuild )
EXPOSE( XHQBuild, void (BVH::*)(), BVH::BuildHQ )
EXPOSE( XOrdered, bool BVHBaseF::*, BVHBaseF::orderedNodes )
EXPOSE( XLeafsSplit, uint32_t BVHBaseF::*, BVHBaseF::leafsSplit )

typedef std::vector<Clock::time_point> Marks;
static void* LibAlloc( const BVH& b, const size_t size )
{
	if (size == 0) return nullptr;
	void* p = b.context.malloc( size, b.context.userdata );
	if (!p) { fprintf( stderr, "out of memory\n" ); exit( 1 ); }
	return p;
}
static void LibFree( const BVH& b, void* p ) { if (b.context.free && p) b.context.free( p, b.context.userdata ); }
template <typename F> static void LibParallelFor( const BVH& b, const bool threads, const uint32_t n, const F& body )
{
	if (threads && n > 1) tinybvh_parallel_for( b.context, n, body ); else for (uint32_t i = 0; i < n; i++) body( i );
}
static uint32_t LibTaskCount( const bool threads, const uint32_t n, const uint32_t perTask, const uint32_t maxTasks )
{
	const uint32_t t = threads ? n / perTask : 0;
	return t < 2 ? 1 : std::min( maxTasks, t );
}
static uint32_t LibSliceStart( const uint32_t n, const uint32_t s, const uint32_t slices ) { return (uint32_t)(((uint64_t)n * s) / slices); }
static bvhvec4slice MeshSlice( const Mesh& m ) { return bvhvec4slice( m.verts, m.primCount * 3, sizeof( bvhvec4 ) ); }

// BuildBonsaiTrees (tiny_bvh_base.h), default top tree (BONSAI_TOP_BINNED); marks: mini trees, prune, top tree, copy
static void PhasedBonsaiTrees( BVH& b, const uint32_t C, Marks& t )
{
	const BVH::BVHNode& root = b.bvhNode[0];
	const uint32_t prims = b.triCount;
	b.newNodePtr = 2 * C;
	if (b.threadedBuild) (b.*Get( XNodePtr() ))->store( 2 * C );
	auto forEachCell = [&]( const uint32_t* cellOrder, const uint32_t n, const auto& body )
	{
		if (n == 0) return;
		std::atomic<uint32_t> next{ 0 };
		LibParallelFor( b, b.threadedBuild, std::min( n, (uint32_t)MT_BONSAI_TASKS ), [&]( uint32_t )
		{
			for (uint32_t k; (k = next.fetch_add( 1, std::memory_order_relaxed )) < n; ) body( cellOrder ? cellOrder[k] : k );
		} );
	};
	uint32_t* order = (uint32_t*)LibAlloc( b, 2 * (size_t)C * sizeof( uint32_t ) ), * promotedFirst = order + C;
	if (b.threadedBuild)
	{
		uint32_t bucket[65] = { 0 };
		for (uint32_t c = 0; c < C; c++) bucket[63 - tinybvh_bfind( b.bvhNode[2 + c].triCount )]++;
		for (uint32_t k = 0, sum = 0; k < 64; k++) { const uint32_t n = bucket[k]; bucket[k] = sum, sum += n; }
		for (uint32_t c = 0; c < C; c++) order[bucket[63 - tinybvh_bfind( b.bvhNode[2 + c].triCount )]++] = c;
	}
	const uint32_t spawnPrims = std::max( (uint32_t)(2 * MT_SPAWN_MIN_PRIMS), prims / (uint32_t)MT_BONSAI_TASKS );
	uint32_t cells = 0, spawned = 0;
	for (uint32_t k = 0; k < C; k++)
	{
		const uint32_t c = b.threadedBuild ? order[k] : k;
		if (!b.threadedBuild || b.bvhNode[2 + c].triCount <= spawnPrims) { order[cells++] = c; continue; }
		const impl::BVHBuildSubtreeArgs<float, uint32_t> a = { &b, 2 + c, 0 };
		tinybvh_spawn( b.context, &impl::BVHBuildBonsaiCell<float, uint32_t>, &a, sizeof( a ) ), spawned++;
	}
	forEachCell( order, cells, [&]( uint32_t c ) { (b.*Get( XCell() ))(2 + c, false); } );
	if (spawned) tinybvh_barrier( b.context );
	t.push_back( Clock::now() ); // mini trees
	float threshold = bvh_far<float>;
	if (b.settings.bonsaiPruneFactor > 0)
	{
		float areaSum = 0;
		for (uint32_t c = 0; c < C; c++) areaSum += b.bvhNode[2 + c].SurfaceArea();
		threshold = b.settings.bonsaiPruneFactor * areaSum / (float)C;
	}
	auto prune = Get( XPrune() );
	forEachCell( 0, C, [&]( uint32_t c ) { promotedFirst[c] = (b.*prune)(2 + c, threshold, 0, 0); } );
	uint32_t R = 0;
	for (uint32_t c = 0; c < C; c++) { const uint32_t n = promotedFirst[c]; promotedFirst[c] = R, R += n; }
	BVH::BVHNode* promoted = (BVH::BVHNode*)LibAlloc( b, R * sizeof( BVH::BVHNode ) );
	uint32_t* vacated = (uint32_t*)LibAlloc( b, (R - C + 1) * sizeof( uint32_t ) );
	forEachCell( 0, C, [&]( uint32_t c ) { (b.*prune)(2 + c, threshold, promoted + promotedFirst[c], vacated + promotedFirst[c] - c); } );
	LibFree( b, order );
	t.push_back( Clock::now() ); // prune
	{
		BVH top( b.context );
		top.settings = b.settings, top.settings.usePresplitting = false, top.settings.keepSplitting = true, top.settings.autoOrient = false;
		top.c_trav = 0, top.c_int = 1;
		top.triCount = top.idxCount = R, top.allocatedNodes = 2 * R;
		top.fragment = (BVH::Fragment*)LibAlloc( top, R * sizeof( BVH::Fragment ) );
		top.primIdx = (uint32_t*)LibAlloc( top, R * sizeof( uint32_t ) );
		top.bvhNode = (BVH::BVHNode*)LibAlloc( top, 2 * R * sizeof( BVH::BVHNode ) );
		for (uint32_t r = 0; r < R; r++)
		{
			BVH::Fragment& f = top.fragment[r];
			f.bmin = promoted[r].aabbMin, f.bmax = promoted[r].aabbMax, f.primIdx = r, f.clipped = 0, top.primIdx[r] = r;
		}
		top.bvhNode[0] = root, top.bvhNode[0].leftFirst = 0, top.bvhNode[0].triCount = R;
		memset( &top.bvhNode[1], 0, sizeof( BVH::BVHNode ) );
		top.newNodePtr = 2, top.threadedBuild = b.threadedBuild;
		(top.*Get( XStartCounter() ))();
		uint32_t*& scratch = top.*Get( XScratch() );
		if (b.threadedBuild) scratch = (uint32_t*)LibAlloc( top, R * sizeof( uint32_t ) );
		(top.*Get( XSubtree() ))(0, 0, true, true);
		(top.*Get( XFinalize() ))();
		if (scratch) LibFree( top, scratch ), scratch = 0;
		t.push_back( Clock::now() ); // top tree
		auto pairSlot = [&]( uint32_t n ) { const uint32_t q = (n - 2) >> 1; return q < C - 1 ? 2 + 2 * q : vacated[q - (C - 1)]; };
		for (uint32_t n = 0; n < top.newNodePtr; n++) if (n != 1)
		{
			const BVH::BVHNode& src = top.bvhNode[n];
			BVH::BVHNode& dst = b.bvhNode[n == 0 ? 0 : (pairSlot( n ) + (n & 1))];
			if (src.triCount > 1) { fprintf( stderr, "phased Bonsai: a top tree leaf holds several mini trees\n" ); exit( 1 ); }
			if (src.isLeaf()) dst = promoted[top.primIdx[src.leftFirst]];
			else dst = src, dst.leftFirst = pairSlot( src.leftFirst );
		}
		LibFree( b, promoted );
		LibFree( b, vacated );
	}
	t.push_back( Clock::now() ); // copy, and the top tree's release
}

// BVH::Build for Bonsai: PrepareSIMDBuild, a copy of BuildBonsai, BuildSIMDFinalize; marks: prep, grid, mini, prune, top, copy, final
static void PhasedBonsai( BVH& b, const Mesh& m, Marks& t )
{
	t.push_back( Clock::now() );
	(b.*Get( XPrepare() ))(MeshSlice( m ), nullptr, 0, 0);
	t.push_back( Clock::now() ); // prep
	const BVH::BVHNode& root = b.bvhNode[0];
	const uint32_t prims = b.triCount;
	const bvhvec3 ext = root.aabbMax - root.aabbMin;
	const float maxExt = std::max( std::max( ext.x, ext.y ), ext.z );
	const uint64_t target = (uint64_t)prims / std::max( 1u, b.settings.bonsaiGridPrims );
	uint32_t dim[3] = { 1, 1, 1 };
	if (maxExt > 0) for (uint32_t res = 2; res <= 1024 && (uint64_t)dim[0] * dim[1] * dim[2] < target; res++)
		for (int a = 0; a < 3; a++) dim[a] = std::max( 1u, (uint32_t)(ext[a] / maxExt * (float)res + 0.5f) );
	const uint32_t G = dim[0] * dim[1] * dim[2];
	uint32_t C = 1;
	if (G > 1)
	{
		bvhvec3 scale;
		for (int a = 0; a < 3; a++) scale[a] = ext[a] > 0 ? (float)dim[a] / (2 * ext[a]) : 0;
		const bvhvec3 gridMin2 = root.aabbMin * 2.0f;
		auto cellOf = [&]( const BVH::Fragment& f ) -> uint32_t
		{
			const bvhvec3 c = (f.bmin + f.bmax - gridMin2) * scale;
			const uint32_t x = std::min( (uint32_t)std::max( (int32_t)c.x, 0 ), dim[0] - 1 );
			const uint32_t y = std::min( (uint32_t)std::max( (int32_t)c.y, 0 ), dim[1] - 1 );
			const uint32_t z = std::min( (uint32_t)std::max( (int32_t)c.z, 0 ), dim[2] - 1 );
			return x + dim[0] * (y + dim[1] * z);
		};
		const uint32_t slices = LibTaskCount( b.threadedBuild, prims, MT_PREP_TASK_PRIMS, MT_PREP_MAX_TASKS );
		uint32_t* hist = (uint32_t*)LibAlloc( b, (size_t)slices * G * sizeof( uint32_t ) );
		uint32_t* cellIdx = (uint32_t*)(b.bvhNode + 2);
		LibParallelFor( b, b.threadedBuild, slices, [&]( uint32_t s )
		{
			uint32_t* h = hist + (size_t)s * G;
			memset( h, 0, G * sizeof( uint32_t ) );
			for (uint32_t i = LibSliceStart( prims, s, slices ), last = LibSliceStart( prims, s + 1, slices ); i < last; i++) h[cellIdx[i] = cellOf( b.fragment[i] )]++;
		} );
		const uint32_t maxCells = std::min( G, prims );
		uint32_t* cellFirst = (uint32_t*)LibAlloc( b, 2 * (size_t)maxCells * sizeof( uint32_t ) );
		uint32_t* cellCount = cellFirst + maxCells;
		C = 0;
		for (uint32_t g = 0, offset = 0; g < G; g++)
		{
			const uint32_t start = offset;
			for (uint32_t s = 0; s < slices; s++) { uint32_t& h = hist[(size_t)s * G + g]; const uint32_t n = h; h = offset, offset += n; }
			if (offset > start) cellFirst[C] = start, cellCount[C++] = offset - start;
		}
		LibParallelFor( b, b.threadedBuild, slices, [&]( uint32_t s )
		{
			uint32_t* h = hist + (size_t)s * G;
			for (uint32_t i = LibSliceStart( prims, s, slices ), last = LibSliceStart( prims, s + 1, slices ); i < last; i++) b.primIdx[h[cellIdx[i]]++] = i;
		} );
		LibFree( b, hist );
		if (C > 1) for (uint32_t c = 0; c < C; c++) b.bvhNode[2 + c].leftFirst = cellFirst[c], b.bvhNode[2 + c].triCount = cellCount[c];
		LibFree( b, cellFirst );
	}
	t.push_back( Clock::now() ); // grid
	if (C > 1) PhasedBonsaiTrees( b, C, t ); else
	{
		(b.*Get( XSubtree() ))(0, 0, true, true); // small input, or everything in one cell: a regular build
		for (int k = 0; k < 4; k++) t.push_back( Clock::now() );
	}
	(b.*Get( XFinalize() ))();
	b.*Get( XOrdered() ) = b.settings.binnedBVH;
	b.*Get( XLeafsSplit() ) = 0;
	t.push_back( Clock::now() ); // final
}

// BVH::Build for the binned SIMD builder, in its own steps; marks: prep, host (the host's share of the splits), join (the barrier)
static void PhasedBinned( BVH& b, const Mesh& m, Marks& t )
{
	t.push_back( Clock::now() );
	(b.*Get( XPrepare() ))(MeshSlice( m ), nullptr, 0, 0);
	t.push_back( Clock::now() );
	(b.*Get( XSubtree() ))(0, 0, true, true);
	t.push_back( Clock::now() );
	(b.*Get( XFinalize() ))();
	b.*Get( XOrdered() ) = b.settings.binnedBVH;
	b.*Get( XLeafsSplit() ) = 0;
	t.push_back( Clock::now() );
}

// BVH8_CPU::Build in its own steps; marks: hqprep, sbvh (the SBVH splits), opt, conv (collapse to BVH8_CPU)
static void PhasedBvh8( BVH8_CPU& l, const Mesh& m, Marks& t )
{
	t.push_back( Clock::now() );
	MBVH<8>& w = l.bvh8;
	BVH& b = w.bvh;
	w.context = l.context, w.settings = l.settings, w.settings.autoOrient = false, w.c_int = l.c_int, w.c_trav = l.c_trav;
	b.context = l.context, b.settings = l.settings, b.settings.autoOrient = false, b.c_int = l.c_int, b.c_trav = l.c_trav;
	b.hqLeafPrims = (uint32_t)BVH8_CPU::BVHTriLeaf::PRIMS;
	b.settings.keepSplitting = true, b.settings.postOptimize = false;
	(b.*Get( XHQPrepare() ))(MeshSlice( m ), nullptr, 0);
	t.push_back( Clock::now() );
	(b.*Get( XHQBuild() ))();
	b.*Get( XLeafsSplit() ) = std::max( 1u, b.hqLeafPrims );
	t.push_back( Clock::now() );
	b.Optimize( l.settings.optimizeIterations );
	t.push_back( Clock::now() );
	l.ConvertFrom( w );
	t.push_back( Clock::now() );
}

struct ScanRow
{
	std::vector<double> ms, flt, usr, sys, par, ser, z5;
	std::vector<const char*> names; // phases
	std::vector<std::vector<double>> pms, ppar, pser;
	void SetPhases( const char* const* n, const int count ) { names.assign( n, n + count ), pms.resize( count ), ppar.resize( count ), pser.resize( count ); }
};
static double Med( std::vector<double> v )
{
	if (v.empty()) return -1;
	std::sort( v.begin(), v.end() );
	const size_t n = v.size();
	return (n & 1) ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

// timed builds after one warm-up, each into a fresh object (or, with rebuild, into the same one); at least 3, stop after 10 s
template <class T, class F> static T* TimeScanBuild( ScanRow& row, const BVHContext& ctx, LabPool* pool, const bool rebuild, const F& build )
{
	T* keep = 0;
	double total = 0;
	for (int r = -1; r < scanRuns; r++)
	{
		T* b = rebuild && keep ? keep : new T( ctx );
		Marks marks;
		if (pool) pool->BeginBuild();
		const Usage u0 = GetUsage();
		const Clock::time_point a = Clock::now();
		build( *b, marks );
		const Clock::time_point z = Clock::now();
		const Usage u1 = GetUsage();
		if (pool) pool->EndBuild();
		if (b != keep) delete keep, keep = b;
		if (r < 0) continue;
		const double ms = 1000 * std::chrono::duration<double>( z - a ).count();
		row.ms.push_back( ms ), row.flt.push_back( u1.minflt - u0.minflt ), row.usr.push_back( u1.user - u0.user ), row.sys.push_back( u1.sys - u0.sys );
		const bool phased = marks.size() == row.names.size() + 1 && !row.names.empty();
		if (phased) for (size_t i = 0; i < row.names.size(); i++) row.pms[i].push_back( 1000 * std::chrono::duration<double>( marks[i + 1] - marks[i] ).count() );
		if (pool)
		{
			double zen5;
			const std::vector<Profile> w = pool->Analyze( phased ? marks : Marks{ a, z }, zen5 );
			Profile all;
			for (const Profile& p : w) all.wall += p.wall, all.busy += p.busy, all.serial += p.serial;
			row.par.push_back( all.wall > 0 ? all.busy / all.wall : 0 ), row.ser.push_back( 1000 * all.serial ), row.z5.push_back( zen5 );
			if (phased) for (size_t i = 0; i < w.size(); i++) row.ppar[i].push_back( w[i].wall > 0 ? w[i].busy / w[i].wall : 0 ), row.pser[i].push_back( 1000 * w[i].serial );
			if (pool->overflow) fprintf( stderr, "lab pool: busy marks overflowed\n" );
		}
		total += ms;
		if (r >= 2 && total > 10000) break;
	}
	return keep;
}

static void TimeScanEmbree( ScanRow& row, RTCDevice device, const Mesh& m, const RTCBuildQuality quality )
{
	RTCScene keep = 0;
	double total = 0;
	for (int r = -1; r < scanRuns; r++)
	{
		double ms;
		const Usage u0 = GetUsage();
		RTCScene scene = NewEmbreeScene( device, m, quality, ms );
		const Usage u1 = GetUsage();
		if (keep) rtcReleaseScene( keep );
		keep = scene;
		if (r < 0) continue;
		row.ms.push_back( ms ), row.flt.push_back( u1.minflt - u0.minflt ), row.usr.push_back( u1.user - u0.user ), row.sys.push_back( u1.sys - u0.sys );
		total += ms;
		if (r >= 2 && total > 10000) break;
	}
	if (keep) rtcReleaseScene( keep );
}

static void PrintScanRow( const SceneDef& sc, const std::string& cfg, const char* builder, const ScanRow& r )
{
	const double lo = r.ms.empty() ? 0 : *std::min_element( r.ms.begin(), r.ms.end() );
	printf( "X %s %s %s ms=%.5g min=%.5g n=%d flt=%.0f usr=%.5g sys=%.5g", sc.name.c_str(), cfg.c_str(), builder, Med( r.ms ), lo, (int)r.ms.size(),
		Med( r.flt ), Med( r.usr ), Med( r.sys ) );
	if (!r.par.empty()) printf( " par=%.3g ser=%.4g z5=%.2f", Med( r.par ), Med( r.ser ), Med( r.z5 ) );
	for (size_t i = 0; i < r.names.size(); i++)
		printf( "%s%s:%.4g:%.3g:%.4g", i ? "," : " ph=", r.names[i], Med( r.pms[i] ), Med( r.ppar[i] ), Med( r.pser[i] ) );
	printf( "\n" );
	fflush( stdout );
}

// capacity of a set of cores for build work: single-threaded Bonsai builds of the first 200k triangles, alone on the host's core
// and then on every core of the set at once; capacity = sum over cores of (time alone / time with all cores busy)
static double Capacity( const std::vector<int>& cpus, const Mesh& m, double& alone )
{
	const uint32_t prims = std::min( m.primCount, 200000u );
	auto one = [&]()
	{
		BVH b;
		b.settings.useSIMDifavailable = true, b.settings.enableThreading = false;
		const Clock::time_point a = Clock::now();
		b.Build( m.verts, prims );
		return Seconds( a );
	};
	const int n = (int)cpus.size();
	PinTo( cpus[0] );
	std::vector<double> t;
	for (int r = 0; r < 4; r++) t.push_back( one() );
	t.erase( t.begin() ), alone = Med( t );
	std::vector<double> each( n );
	std::atomic<int> ready{ 0 };
	auto body = [&]( const int i )
	{
		PinTo( cpus[i] );
		ready.fetch_add( 1 );
		while (ready.load() < n) _mm_pause();
		std::vector<double> mine;
		for (int r = 0; r < 3; r++) mine.push_back( one() );
		each[i] = Med( mine );
	};
	std::vector<std::thread> th;
	for (int i = 1; i < n; i++) th.emplace_back( body, i );
	body( 0 );
	for (std::thread& x : th) x.join();
	double c = 0;
	for (const double e : each) c += alone / e;
	PinToSet( cpus );
	return c;
}

// Pre-touch allocator (--mem touch / touchthp): blocks of 1 MB and up are faulted in by the build's pool, one contiguous
// 2 MB slice per task, before the builder writes them; touchthp maps them itself with MADV_HUGEPAGE.
static int touchMode = 0; // 1: touch, 2: THP and touch
static LabPool* touchPool = 0; // the lab pool of the build, or null for the builtin pool
static std::mutex touchLock;
static std::map<void*, size_t> touchMapped; // touchthp blocks, for munmap
static void PreTouch( char* p, const size_t size )
{
	const size_t slice = (size_t)2 << 20;
	const uint32_t n = (uint32_t)((size + slice - 1) / slice);
	const BVHContext ctx = touchPool ? LabContext( touchPool ) : BVHContext();
	tinybvh_parallel_for( ctx, n, [&]( uint32_t i ) { for (size_t o = i * slice, e = std::min( size, o + slice ); o < e; o += 4096) ((volatile char*)p)[o] = 0; } );
}
static void* TouchMalloc( size_t size, void* )
{
	if (size < ((size_t)1 << 20)) return malloc64( size );
#ifndef _WIN32
	if (touchMode == 2)
	{
		const size_t huge = (size_t)2 << 20, len = (size + huge - 1) & ~(huge - 1);
		char* raw = (char*)mmap( 0, len + huge, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0 );
		if (raw == (char*)MAP_FAILED) { fprintf( stderr, "touchthp: mmap failed\n" ); exit( 1 ); }
		char* p = (char*)(((uintptr_t)raw + huge - 1) & ~(uintptr_t)(huge - 1));
		if (p > raw) munmap( raw, p - raw );
		if (p + len < raw + len + huge) munmap( p + len, raw + len + huge - (p + len) );
		madvise( p, len, MADV_HUGEPAGE );
		PreTouch( p, len );
		std::lock_guard<std::mutex> l( touchLock );
		touchMapped[p] = len;
		return p;
	}
#endif
	char* p = (char*)malloc64( size );
	PreTouch( p, size );
	return p;
}
static void TouchFree( void* p, void* )
{
	if (!p) return;
#ifndef _WIN32
	{
		std::lock_guard<std::mutex> l( touchLock );
		auto it = touchMapped.find( p );
		if (it != touchMapped.end()) { munmap( p, it->second ); touchMapped.erase( it ); return; }
	}
#endif
	free64( p );
}

// fault benchmark (--faultbench 1): N pinned threads write a fresh 256 MB mapping once. slices: each thread its own contiguous
// slice; pairs: 64-byte items from a shared counter, as AllocNodePair hands out node pairs; chunks: 64 KB from the counter.
static int RunFaultBench()
{
#ifdef _WIN32
	printf( "faultbench: Linux only\n" );
	return 0;
#else
	sched_getaffinity( 0, sizeof( fullMask ), &fullMask );
	const size_t bytes = (size_t)256 << 20;
	const char* patterns[5] = { "slices", "pairs", "chunks", "slices-thp", "pairs-thp" };
	for (const int n : { 1, 4, 8, 12, 24 }) for (int pat = 0; pat < 5; pat++)
	{
		const std::vector<int> cpus = ScanCpus( n );
		std::vector<double> ms, flt, sys;
		for (int trial = -1; trial < 5; trial++)
		{
			char* p = (char*)mmap( 0, bytes, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0 );
			if (p == (char*)MAP_FAILED) { fprintf( stderr, "faultbench: mmap failed\n" ); return 1; }
			if (pat >= 3) madvise( p, bytes, MADV_HUGEPAGE );
			std::atomic<size_t> next{ 0 };
			std::atomic<int> ready{ 0 }, go{ 0 };
			std::vector<Clock::time_point> done( n );
			const int kind = pat % 3;
			auto body = [&]( const int i )
			{
				PinTo( cpus[i] );
				ready.fetch_add( 1 );
				while (!go.load()) _mm_pause();
				if (kind == 0)
				{
					const size_t pages = bytes / 4096, a = pages * i / n, b = pages * (i + 1) / n;
					for (size_t k = a; k < b; k++) ((volatile char*)p)[k * 4096] = 1;
				}
				else if (kind == 1) for (size_t k; (k = next.fetch_add( 1, std::memory_order_relaxed )) < bytes / 64; ) memset( p + k * 64, 1, 64 );
				else for (size_t k; (k = next.fetch_add( 1, std::memory_order_relaxed )) < bytes / 65536; ) memset( p + k * 65536, 1, 65536 );
				done[i] = Clock::now();
			};
			std::vector<std::thread> th;
			for (int i = 1; i < n; i++) th.emplace_back( body, i );
			while (ready.load() < n - 1) _mm_pause();
			const Usage u0 = GetUsage();
			const Clock::time_point a = Clock::now();
			go.store( 1 );
			body( 0 );
			for (std::thread& x : th) x.join();
			const Usage u1 = GetUsage();
			const Clock::time_point z = *std::max_element( done.begin(), done.end() );
			munmap( p, bytes );
			if (trial < 0) continue;
			ms.push_back( 1000 * std::chrono::duration<double>( z - a ).count() ), flt.push_back( u1.minflt - u0.minflt ), sys.push_back( u1.sys - u0.sys );
		}
		Unpin();
		printf( "F %s %d ms=%.4g flt=%.0f sys=%.4g\n", patterns[pat], n, Med( ms ), Med( flt ), Med( sys ) );
		fflush( stdout );
	}
	return 0;
#endif
}

enum : uint32_t { B_BONSAI = 1, B_BONSAI_PH = 2, B_BINNED = 4, B_BINNED_PH = 8, B_BVH8 = 16, B_BVH8_PH = 32, B_SERIAL = 64, B_VALIDATE = 128 };
static const char* bonsaiPhases[] = { "prep", "grid", "mini", "prune", "top", "copy", "final" };
static const char* binnedPhases[] = { "prep", "host", "join" };
static const char* bvh8Phases[] = { "hqprep", "sbvh", "opt", "conv" };

static void RunTinyBuilders( const SceneDef& sc, const std::string& cfg, const BVHContext& ctx, LabPool* pool, const Mesh& m, const uint32_t set, const bool rebuild )
{
	auto plain = [&]( const bool binned, const bool threads ) { return [&m, binned, threads]( BVH& b, Marks& ) {
		Configure( b.settings, binned, false, false ), b.settings.enableThreading = threads, b.Build( m.verts, m.primCount ); }; };
	auto check = [&]( const char* name, const double sahLib, const double sahPh, const uint32_t nodesLib, const uint32_t nodesPh ) {
		printf( "V %s %s %.6f %.6f %u %u\n", sc.name.c_str(), name, sahLib, sahPh, nodesLib, nodesPh ); };
	BVH* libTree = 0, * phTree = 0;
	if (set & B_BONSAI) { ScanRow r; libTree = TimeScanBuild<BVH>( r, ctx, pool, rebuild, plain( false, true ) ); PrintScanRow( sc, cfg, "bonsai", r ); }
	if (set & B_BONSAI_PH)
	{
		ScanRow r;
		r.SetPhases( bonsaiPhases, 7 );
		phTree = TimeScanBuild<BVH>( r, ctx, pool, false, [&]( BVH& b, Marks& t ) { Configure( b.settings, false, false, false ), PhasedBonsai( b, m, t ); } );
		PrintScanRow( sc, cfg, "bonsai-ph", r );
	}
	if ((set & B_VALIDATE) && libTree && phTree) check( "bonsai", libTree->SAHCost(), phTree->SAHCost(), libTree->NodeCount(), phTree->NodeCount() );
	delete libTree, delete phTree, libTree = phTree = 0;
	if (set & B_BINNED) { ScanRow r; libTree = TimeScanBuild<BVH>( r, ctx, pool, rebuild, plain( true, true ) ); PrintScanRow( sc, cfg, "binned", r ); }
	if (set & B_BINNED_PH)
	{
		ScanRow r;
		r.SetPhases( binnedPhases, 3 );
		phTree = TimeScanBuild<BVH>( r, ctx, pool, false, [&]( BVH& b, Marks& t ) { Configure( b.settings, true, false, false ), PhasedBinned( b, m, t ); } );
		PrintScanRow( sc, cfg, "binned-ph", r );
	}
	if ((set & B_VALIDATE) && libTree && phTree) check( "binned", libTree->SAHCost(), phTree->SAHCost(), libTree->NodeCount(), phTree->NodeCount() );
	delete libTree, delete phTree;
	BVH8_CPU* lib8 = 0, * ph8 = 0;
	if (set & B_BVH8)
	{
		ScanRow r;
		lib8 = TimeScanBuild<BVH8_CPU>( r, ctx, pool, rebuild, [&]( BVH8_CPU& l, Marks& ) { Configure( l.settings, true, true, true ), l.Build( m.verts, m.primCount ); } );
		PrintScanRow( sc, cfg, "bvh8", r );
	}
	if (set & B_BVH8_PH)
	{
		ScanRow r;
		r.SetPhases( bvh8Phases, 4 );
		ph8 = TimeScanBuild<BVH8_CPU>( r, ctx, pool, false, [&]( BVH8_CPU& l, Marks& t ) { Configure( l.settings, true, true, true ), PhasedBvh8( l, m, t ); } );
		PrintScanRow( sc, cfg, "bvh8-ph", r );
	}
	if ((set & B_VALIDATE) && lib8 && ph8) check( "bvh8", lib8->bvh8.SAHCost(), ph8->bvh8.SAHCost(), lib8->bvh8.usedNodes, ph8->bvh8.usedNodes );
	delete lib8, delete ph8;
	if (set & B_SERIAL)
	{
		ScanRow r;
		delete TimeScanBuild<BVH>( r, ctx, pool, false, plain( false, false ) );
		PrintScanRow( sc, cfg, "bonsai-st", r ), r = ScanRow();
		delete TimeScanBuild<BVH>( r, ctx, pool, false, plain( true, false ) );
		PrintScanRow( sc, cfg, "binned-st", r );
	}
}

static int RunScanChild()
{
#ifndef _WIN32
	sched_getaffinity( 0, sizeof( fullMask ), &fullMask );
	if (scanMem == "keep") mallopt( M_MMAP_MAX, 0 ), mallopt( M_TRIM_THRESHOLD, INT_MAX ); // heap only, never trimmed: freed memory is reused
#endif
	if (useFtz) _mm_setcsr( _mm_getcsr() | 0x8040 );
	SceneDef sc;
	if (sceneList.size() != 1 || !GetScene( sceneList[0], sc )) { fprintf( stderr, "buildscan child: one known scene expected\n" ); return 1; }
	Mesh m;
	for (int f = 0; f < 2; f++) if (sc.file[f] && !LoadMesh( m, sc.file[f] )) { fprintf( stderr, "cannot load %s\n", sc.file[f] ); return 1; }
	m.indices = new uint32_t[(size_t)m.primCount * 3];
	for (uint32_t i = 0; i < m.primCount * 3; i++) m.indices[i] = i;
	const int n = scanThreads;
	const bool def = scanMem == "default";
	const std::vector<int> cpus = ScanCpus( n );
	const std::string tag = std::string( scanPin ? "p" : "f" ) + std::to_string( n ) +
		(scanMem == "keep" ? "k" : scanMem == "thp" ? "t" : scanMem == "touch" ? "x" : scanMem == "touchthp" ? "y" : "");
	touchMode = scanMem == "touch" ? 1 : scanMem == "touchthp" ? 2 : 0;
	if (scanPin) PinToSet( cpus ); else Unpin(); // threads started from here on inherit this mask
	if (scanPin && def)
	{
		double alone;
		const double capacity = Capacity( cpus, m, alone );
		printf( "C %s %s %.4f %.4g\n", sc.name.c_str(), tag.c_str(), capacity, 1000 * alone );
	}
	if (def)
	{
		// Embree with threads=N, before any pinning to one core: its worker threads inherit the host's mask
		for (int h = 0; h < (!scanPin && n == 24 ? 2 : 1); h++)
		{
			char conf[64];
			snprintf( conf, sizeof( conf ), h ? "threads=%d,hugepages=0" : "threads=%d", n );
			RTCDevice device = rtcNewDevice( conf );
			if (!device) { fprintf( stderr, "embree: rtcNewDevice( %s ) failed\n", conf ); return 1; }
			rtcSetDeviceErrorFunction( device, EmbreeError, 0 );
			const RTCBuildQuality quality[3] = { RTC_BUILD_QUALITY_LOW, RTC_BUILD_QUALITY_MEDIUM, RTC_BUILD_QUALITY_HIGH };
			const char* name[3] = { "elow", "emed", "ehigh" };
			for (int q = 0; q < 3; q++) { ScanRow r; TimeScanEmbree( r, device, m, quality[q] ); PrintScanRow( sc, "E" + tag + (h ? "h" : ""), name[q], r ); }
			rtcReleaseDevice( device );
		}
	}
	if (n == 24)
	{
		// the library's own pool and allocator; one build starts the pool before the host is pinned, so its workers are not
		BVHContext ctx = BVHContext();
		if (touchMode) ctx.malloc = TouchMalloc, ctx.free = TouchFree, touchPool = 0;
		{ BVH w( ctx ); w.Build( m.verts, m.primCount ); }
		if (scanPin) PinTo( cpus[0] );
		RunTinyBuilders( sc, "B" + tag, ctx, 0, m, def ? B_BONSAI | B_BONSAI_PH | B_BINNED | B_BINNED_PH | B_BVH8 | B_BVH8_PH : B_BONSAI | B_BINNED | B_BVH8, false );
		if (def && !scanPin) RunTinyBuilders( sc, "B" + tag + "r", ctx, 0, m, B_BONSAI | B_BINNED | B_BVH8, true );
		if (scanPin) PinToSet( cpus );
	}
	{
		LabPool pool( n, scanPin ? cpus : std::vector<int>() );
		BVHContext ctx = LabContext( &pool );
		if (touchMode) ctx.malloc = TouchMalloc, ctx.free = TouchFree, touchPool = &pool;
		if (scanPin) PinTo( cpus[0] );
		uint32_t set = def ? B_BONSAI | B_BONSAI_PH | B_BINNED | B_BINNED_PH | B_BVH8 | B_BVH8_PH : B_BONSAI_PH | B_BINNED_PH | B_BVH8_PH;
		if (def && n == 1) set |= B_SERIAL;
		if (def && !scanPin && n == 24 && childIdx == 0) set |= B_VALIDATE;
		RunTinyBuilders( sc, "L" + tag, ctx, &pool, m, set, false );
	}
	return 0;
}

struct ScanAgg
{
	std::vector<double> ms, flt, usr, sys, par, ser, z5;
	std::vector<std::string> phases;
	std::map<std::string, std::vector<double>> pms, ppar, pser;
};

static std::string ReadFirstLine( const char* file )
{
	std::ifstream f( file );
	std::string s;
	if (f) std::getline( f, s );
	return s.empty() ? "n/a" : s;
}

static std::string scanCfgs = "p1,p4,p8,p12,p24,f4,f8,f12,f24,p1k,f24k,f24t", rawScene;
static bool faultBench = false;

static int RunScanParent( const char* exe )
{
	struct Cfg { int n; bool pin; const char* mem; };
	std::vector<Cfg> cfgs;
	for (const std::string& c : Split( scanCfgs ))
	{
		const char last = c.back();
		const char* mem = last == 'k' ? "keep" : last == 't' ? "thp" : last == 'x' ? "touch" : last == 'y' ? "touchthp" : "default";
		cfgs.push_back( { std::max( 1, atoi( c.c_str() + 1 ) ), c[0] == 'p', mem } );
	}
	if (faultBench)
	{
		char cmd[4096];
		snprintf( cmd, sizeof( cmd ), "\"%s\" --faultbench 1 --child 0", exe );
	#ifdef _WIN32
		FILE* f = 0;
	#else
		FILE* f = popen( cmd, "r" );
	#endif
		char line[1024];
		printf( "F <pattern> <threads> ms=<time to write 256 MB of fresh pages, median of 5> flt=<faults> sys=<sys ms>\n" );
		while (f && fgets( line, sizeof( line ), f )) fputs( line, stdout );
	#ifndef _WIN32
		if (f) pclose( f );
	#endif
		fflush( stdout );
	}
	printf( "buildscan: %d processes per point; each: 1 warm-up and up to %d timed builds (at least 3; none added after 10 s), median;\n", processCount, scanRuns );
	printf( "  shown: median of the process medians [min-max of the process medians]\n" );
	printf( "machine: %s; %s; %u hardware threads; %s; ftz/daz %s\n", CpuName().c_str(), OsName().c_str(), std::thread::hardware_concurrency(),
		CompilerName().c_str(), useFtz ? "on" : "off" );
#ifndef _WIN32
	printf( "memory: glibc %s; thp enabled %s; thp defrag %s; nr_hugepages %s\n", gnu_get_libc_version(),
		ReadFirstLine( "/sys/kernel/mm/transparent_hugepage/enabled" ).c_str(), ReadFirstLine( "/sys/kernel/mm/transparent_hugepage/defrag" ).c_str(),
		ReadFirstLine( "/proc/sys/vm/nr_hugepages" ).c_str() );
#endif
	fflush( stdout );
	const Clock::time_point start = Clock::now();
	std::map<std::string, ScanAgg> agg; // key: scene, builder, cfg
	std::map<std::string, std::vector<double>> capacity, aloneMs; // key: scene, cfg
	std::vector<std::string> checks;
	int failures = 0;
	for (int p = 0; p < processCount; p++) for (const std::string& scene : sceneList) for (const Cfg& c : cfgs)
	{
		char cmd[4096];
	#ifdef _WIN32
		if (strcmp( c.mem, "default" )) continue;
		snprintf( cmd, sizeof( cmd ), "\"\"%s\" --buildscan 1 --scenes %s --threads %d --mode %s --mem %s --buildruns %d --ftz %d --child %d\"",
			exe, scene.c_str(), c.n, c.pin ? "pin" : "free", c.mem, scanRuns, useFtz ? 1 : 0, p );
		FILE* f = _popen( cmd, "r" );
	#else
		snprintf( cmd, sizeof( cmd ), "%s\"%s\" --buildscan 1 --scenes %s --threads %d --mode %s --mem %s --buildruns %d --ftz %d --child %d",
			strcmp( c.mem, "thp" ) ? "" : "GLIBC_TUNABLES=glibc.malloc.hugetlb=1 ", exe, scene.c_str(), c.n, c.pin ? "pin" : "free", c.mem, scanRuns, useFtz ? 1 : 0, p );
		FILE* f = popen( cmd, "r" );
	#endif
		if (!f) { printf( "! cannot start: %s\n", cmd ), failures++; continue; }
		char line[16384];
		while (fgets( line, sizeof( line ), f ))
		{
			std::vector<std::string> tok;
			for (char* s = strtok( line, " \r\n" ); s; s = strtok( 0, " \r\n" )) tok.push_back( s );
			if (tok.empty()) continue;
			if (tok[0] == "C" && tok.size() >= 5) capacity[tok[1] + " " + tok[2]].push_back( atof( tok[3].c_str() ) ), aloneMs[tok[1] + " " + tok[2]].push_back( atof( tok[4].c_str() ) );
			if (tok[0] == "V" && tok.size() >= 7 && p == 0) checks.push_back( tok[1] + " " + tok[2] + " sah " + tok[3] + " / " + tok[4] + ", nodes " + tok[5] + " / " + tok[6] );
			if (tok[0] != "X" || tok.size() < 5) continue;
			if (tok[1] == rawScene && (tok[3] == "bonsai" || tok[3] == "binned"))
			{
				std::string r = "R p" + std::to_string( p ) + " " + tok[2] + " " + tok[3];
				for (size_t i = 4; i < tok.size(); i++) if (!tok[i].compare( 0, 3, "ms=" ) || !tok[i].compare( 0, 4, "flt=" ) || !tok[i].compare( 0, 4, "sys=" )) r += " " + tok[i];
				printf( "%s\n", r.c_str() );
			}
			ScanAgg& a = agg[tok[1] + " " + tok[3] + " " + tok[2]];
			for (size_t i = 4; i < tok.size(); i++)
			{
				const size_t eq = tok[i].find( '=' );
				if (eq == std::string::npos) continue;
				const std::string key = tok[i].substr( 0, eq ), val = tok[i].substr( eq + 1 );
				const double v = atof( val.c_str() );
				if (key == "ms") a.ms.push_back( v ); else if (key == "flt") a.flt.push_back( v ); else if (key == "usr") a.usr.push_back( v );
				else if (key == "sys") a.sys.push_back( v ); else if (key == "par") a.par.push_back( v ); else if (key == "ser") a.ser.push_back( v );
				else if (key == "z5") a.z5.push_back( v );
				else if (key == "ph")
				{
					std::string list = val + ",";
					for (size_t q = 0, e; (e = list.find( ',', q )) != std::string::npos; q = e + 1)
					{
						const std::string item = list.substr( q, e - q );
						const size_t c1 = item.find( ':' ), c2 = item.find( ':', c1 + 1 ), c3 = item.find( ':', c2 + 1 );
						if (c3 == std::string::npos) continue;
						const std::string ph = item.substr( 0, c1 );
						if (std::find( a.phases.begin(), a.phases.end(), ph ) == a.phases.end()) a.phases.push_back( ph );
						a.pms[ph].push_back( atof( item.substr( c1 + 1 ).c_str() ) ), a.ppar[ph].push_back( atof( item.substr( c2 + 1 ).c_str() ) );
						a.pser[ph].push_back( atof( item.substr( c3 + 1 ).c_str() ) );
					}
				}
			}
		}
	#ifdef _WIN32
		const int code = _pclose( f );
	#else
		const int code = pclose( f );
	#endif
		if (code != 0) printf( "! child failed (status %d): %s\n", code, cmd ), failures++;
		fflush( stdout );
	}
	static const char* builders[] = { "bonsai", "bonsai-ph", "binned", "binned-ph", "bvh8", "bvh8-ph", "bonsai-st", "binned-st", "elow", "emed", "ehigh" };
	static const char* order[] = { "Lp1", "Lp4", "Lp8", "Lp12", "Lp24", "Lf4", "Lf8", "Lf12", "Lf24", "Lp1k", "Lf24k", "Lf24t", "Lp8x", "Lp24x", "Lf24x", "Lf24y",
		"Bp24", "Bf24", "Bf24r", "Bf24k", "Bf24t", "Bp24x", "Bf24x", "Bf24y", "Ep1", "Ep4", "Ep8", "Ep12", "Ep24", "Ef4", "Ef8", "Ef12", "Ef24", "Ef24h" };
	auto range = []( const std::vector<double>& v, std::string& s )
	{
		char b[96];
		snprintf( b, sizeof( b ), "%.4g[%.4g-%.4g]", Med( v ), *std::min_element( v.begin(), v.end() ), *std::max_element( v.begin(), v.end() ) );
		s += b;
	};
	printf( "S <scene> <builder> <cfg>=<build ms>[range]; cfg: L lab pool, B builtin pool, E Embree threads=N; p pinned, f free; N threads;\n"
		"  k heap kept (mallopt), t glibc THP malloc, r rebuild into the same object, h Embree hugepages=0\n" );
	printf( "D <scene> <builder> <cfg>=<faults per build>/<user ms>/<sys ms>[/<parallelism>/<ms with at most one busy thread>/<Zen 5 share>]\n" );
	printf( "P <scene> <builder> <phase> <cfg>=<ms>[/<parallelism>/<ms with at most one busy thread>]\n" );
	for (const std::string& scene : sceneList)
	{
		for (const char* b : builders)
		{
			std::string s, d;
			for (const char* c : order)
			{
				auto it = agg.find( scene + " " + b + " " + c );
				if (it == agg.end() || it->second.ms.empty()) continue;
				const ScanAgg& a = it->second;
				s += std::string( " " ) + c + "=", range( a.ms, s );
				char x[160];
				snprintf( x, sizeof( x ), " %s=%.0f/%.4g/%.4g", c, Med( a.flt ), Med( a.usr ), Med( a.sys ) ), d += x;
				if (!a.par.empty()) snprintf( x, sizeof( x ), "/%.3g/%.4g/%.2f", Med( a.par ), Med( a.ser ), Med( a.z5 ) ), d += x;
			}
			if (s.empty()) continue;
			printf( "S %s %s%s\n", scene.c_str(), b, s.c_str() );
			printf( "D %s %s%s\n", scene.c_str(), b, d.c_str() );
		}
		for (const char* b : { "bonsai-ph", "binned-ph", "bvh8-ph" })
		{
			std::vector<std::string> phases;
			for (const char* c : order) { auto it = agg.find( scene + " " + b + " " + c ); if (it != agg.end() && phases.empty()) phases = it->second.phases; }
			for (const std::string& ph : phases)
			{
				std::string s;
				for (const char* c : order)
				{
					auto it = agg.find( scene + " " + b + " " + c );
					if (it == agg.end() || it->second.pms[ph].empty()) continue;
					const ScanAgg& a = it->second;
					char x[160];
					const double par = Med( a.ppar.at( ph ) );
					if (par >= 0) snprintf( x, sizeof( x ), " %s=%.4g/%.3g/%.4g", c, Med( a.pms.at( ph ) ), par, Med( a.pser.at( ph ) ) );
					else snprintf( x, sizeof( x ), " %s=%.4g", c, Med( a.pms.at( ph ) ) );
					s += x;
				}
				printf( "P %s %s %s%s\n", scene.c_str(), b, ph.c_str(), s.c_str() );
			}
		}
		std::string cs;
		for (const char* c : order)
		{
			auto it = capacity.find( scene + " " + (c + 1) );
			if (c[0] != 'L' || it == capacity.end()) continue;
			cs += std::string( " " ) + (c + 1) + "=", range( it->second, cs );
			char x[64];
			snprintf( x, sizeof( x ), "/%.4g", Med( aloneMs[scene + " " + (c + 1)] ) ), cs += x;
		}
		if (!cs.empty()) printf( "C %s capacity (alone ms)%s\n", scene.c_str(), cs.c_str() );
	}
	for (const std::string& v : checks) printf( "V %s\n", v.c_str() );
	printf( "buildscan: %d child failures, %.0f s\n", failures, Seconds( start ) );
	return failures ? 1 : 0;
}

int main( int argc, char** argv )
{
	std::string scenes = allScenes, rays = allRaySets, layouts = allLayouts, pass;
	for (int i = 1; i < argc; i += 2) // every option takes a value
	{
		const std::string a = argv[i], v = i + 1 < argc ? argv[i + 1] : "";
		bool forward = true;
		if (a == "--scenes") scenes = v == "all" ? allScenes : v;
		else if (a == "--rays") rays = v == "all" ? allRaySets : v;
		else if (a == "--layouts")
		{
			layouts = v;
			const size_t p = layouts.find( "all" );
			if (p != std::string::npos) layouts.replace( p, 3, allLayouts );
		}
		else if (a == "--runs") timedRuns = std::max( 1, atoi( v.c_str() ) );
		else if (a == "--processes") processCount = std::max( 1, atoi( v.c_str() ) ), forward = false;
		else if (a == "--pin") pinCpu = atoi( v.c_str() );
		else if (a == "--builds") timeBuilds = atoi( v.c_str() ) != 0;
		else if (a == "--ftz") useFtz = atoi( v.c_str() ) != 0;
		else if (a == "--count") countMode = atoi( v.c_str() ) != 0;
		else if (a == "--child") childIdx = atoi( v.c_str() ), forward = false;
		else if (a == "--buildscan") buildScan = atoi( v.c_str() ) != 0;
		else if (a == "--threads") scanThreads = std::max( 1, atoi( v.c_str() ) );
		else if (a == "--mode") scanPin = v != "free";
		else if (a == "--mem") scanMem = v;
		else if (a == "--buildruns") scanRuns = std::max( 1, atoi( v.c_str() ) );
		else if (a == "--scancfgs") scanCfgs = v;
		else if (a == "--raw") rawScene = v;
		else if (a == "--faultbench") faultBench = atoi( v.c_str() ) != 0;
		else
		{
			printf( "usage: cpu_baseline [--scenes %s|all] [--rays %s|all]\n"
				"  [--layouts %s,e8c,e16c,e1noftz,bvh8noftz,o8lane,o8sort,o8near,o8far,o8farone,o8far2,o8farone3,o8oct,o8auto,\n"
				"   o8size,o8sizer,o8sizeauto,o4lane,o4far,o4auto|all]\n"
				"  [--runs 9] [--processes 3] [--pin 2] [--builds 1] [--ftz 1] [--count 0]\n"
				"  or: cpu_baseline --buildscan 1 --scenes conference,dragon,bistro [--processes 3] [--buildruns 5]\n", allScenes, allRaySets, allLayouts );
			return 1;
		}
		if (forward) pass += " " + a + " " + v;
	}
	sceneList = Split( scenes ), raySetList = Split( rays ), layoutList = Split( layouts );
	if (faultBench && childIdx >= 0) return RunFaultBench();
	if (buildScan) return childIdx >= 0 ? RunScanChild() : RunScanParent( argv[0] );
	if (childIdx >= 0) return RunChild();
	return RunParent( argv[0], pass );
}
