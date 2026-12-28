// Instancing demo on the GPU, with OpenCL: two flocks of spaceships near the Moon; the small one hunts the large one. The
// same scene as demo_instancing_cpu.cpp. Each flock has its own BLAS, which all its ships share. Each frame, the CPU moves
// the ships and builds a new TLAS over them, and copies that to the GPU: 64 bytes per ship and the nodes of the TLAS; see
// BuildTLAS. The BLASes stay as they are. The GPU traces and shades. The Moon is a coarse sphere with a height map
// (BVH_Displaced). Four cameras take turns: an overview, on a hunter, on the Moon, and near a passing ship.
// Kernel code: demo_instancing_gpu.cl, which includes kernels/tlasblas.cl. Build using:
// Windows: cl /O2 /EHsc /std:c++17 /arch:AVX2 /I. /I.. /I../external/OpenCL/inc demo_instancing_gpu.cpp user32.lib gdi32.lib ../external/OpenCL/lib/OpenCL.lib
// Linux:   g++ -O2 -std=c++17 -mavx2 -mfma -pthread -I. -I.. demo_instancing_gpu.cpp -o demo_instancing_gpu -lX11 -lOpenCL
//          (needs your distribution's OpenCL headers and library)
// Apple:   clang++ -O2 -std=c++17 -I. -I.. demo_instancing_gpu.cpp -o demo_instancing_gpu -framework Cocoa -framework OpenCL
// Hunters: "Gatchaman / Phoenix" by timblewee, sketchfab.com/timblewee (CC BY 4.0, converted). The others: "Verta Flat Wing"
// by VertaScan, sketchfab.com/VertaScan (CC BY 4.0, converted). Earth: Solar System Scope, solarsystemscope.com/textures
// (CC BY 4.0, clouds added). Moon and stars: NASA's Scientific Visualization Studio.

#define FENSTER_APP_IMPLEMENTATION // fenster opens the window and calls Init, Tick and Shutdown.
#define SCRWIDTH 960
#define SCRHEIGHT 720
#include "external/fenster.h" // Header-only, cross-platform graphics.
#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"
#define TINY_OCL_IMPLEMENTATION // The same for tinyocl, the small OpenCL wrapper that comes with TinyBVH.
#include "tiny_ocl.h"
#define STB_IMAGE_IMPLEMENTATION // stb_image loads the images.
#include "external/stb_image.h"
#include <cmath> // sinf, cosf, sqrtf, powf, frexpf, ldexpf
#include <cstdio> // printf
#include <cstdlib> // exit
#include <cstring> // memcpy
#include <fstream> // ifstream, to load the ships
#include <string> // string
#include <vector> // vector

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

static const int SHIPS = 512, HUNTERS = 128, SHOTS = 11; // ships 0..127 hunt the others
static const float PI = 3.14159265f, SHIP_SIZE = 0.003f; // the Moon has radius 1; a hunter is 5 of its own units long
static const float RELIEF = 2; // the mountains are this many times too high
static const float PACE = 0.3f, SECONDS = 5; // all movement is slowed down to PACE; a camera gets SECONDS / PACE seconds

static std::string Find( const std::string& file ) // in ./, ../ or ../../
{
	for (const char* p : { "", "../", "../../" }) if (std::ifstream( p + file )) return p + file;
	printf( "%s: not found\n", file.c_str() );
	exit( 1 );
}

// The textures: all in one array, in linear light. Each has its smaller versions (mipmaps) after it.
struct Texture { uint32_t first, width, height, levels; }; // struct Texture in the kernel file
static std::vector<Texture> textures;
static std::vector<uint32_t> texels;
static uint32_t Pack( const bvhvec3& c ) // 9 bits for each colour, and 5 for the exponent that they share
{
	const float most = tinybvh_max( c.x, tinybvh_max( c.y, c.z ) );
	int e;
	frexpf( most, &e ), e = tinybvh_max( e, -15 ); // most < 2^e
	const float s = ldexpf( 1, 9 - e );
	return (uint32_t)(c.x * s) + ((uint32_t)(c.y * s) << 9) + ((uint32_t)(c.z * s) << 18) + ((uint32_t)(e + 15) << 27);
}
static void Load( const std::string& file, const bool linear = false ) // linear: the image holds numbers, not a colour
{
	int w, h, n;
	stbi_ldr_to_hdr_gamma( linear ? 1.0f : 2.2f );
	stbi_ldr_to_hdr_scale( file == "sky.jpg" ? 2.0f : 1.0f ); // the bright stars are brighter than white
	bvhvec3* d = (bvhvec3*)stbi_loadf( Find( "testdata/instancing/" + file ).c_str(), &w, &h, &n, 3 );
	textures.push_back( { (uint32_t)texels.size(), (uint32_t)w, (uint32_t)h, 0 } );
	while (1)
	{
		for (int i = 0; i < w * h; i++) texels.push_back( Pack( d[i] ) );
		textures.back().levels++;
		if (w == 1 || h == 1) break;
		for (int y = 0; y < h / 2; y++) for (int x = 0; x < w / 2; x++) // the next level: half the size
		{
			const bvhvec3* t = &d[2 * x + 2 * y * w];
			d[x + y * (w / 2)] = 0.25f * (t[0] + t[1] + t[w] + t[w + 1]);
		}
		w /= 2, h /= 2;
	}
	stbi_image_free( d );
}

// The scene.
struct Vertex { bvhvec3 P, N; float u, v; uint32_t material; }; // this and the next: the same structs are in the kernel file
struct Material { bvhvec3 color; float rough, metal, glow, panels, unused; }; // panels: 1 if the texture with the panels is on it
static std::vector<Vertex> vertices; // of both ships: first the hunter, then the other one
static std::vector<Material> materials;
static std::vector<uint32_t> indices, firstIndex; // firstIndex: of each ship
static BVH_Displaced moonBVH;
static BVH_GPU shipBVH[2];
static BVHBase* blasses[] = { &moonBVH, &shipBVH[0], &shipBVH[1] };
static std::vector<BLASInstance> instances; // 0: the Moon; 1 and up: the ships
static BVH_GPU tlas;
struct Instance { bvhvec4 rows[3]; uint32_t blas, mask, index, record; }; // struct Instance in kernels/common.cl
static std::vector<Instance> records( SHIPS + 1 ); // the instances, for the GPU

struct Ship { bvhvec3 P, V, up, force; int neighbours; };
static std::vector<Ship> ships( SHIPS );
struct Shot { bvhvec3 P, V; float life; }; // life: seconds until it reaches its target
static Shot shots[SHOTS];
static float now = 0; // PACE times the seconds since the start

static void MakeMoon()
{
	int w, h, n;
	uint8_t* map = stbi_load( Find( "testdata/instancing/moon_relief.png" ).c_str(), &w, &h, &n, 1 );
	std::vector<float> heights( w * h ); // bottom row first
	for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) heights[x + (h - 1 - y) * w] = map[x + y * w] / 255.0f;
	for (int x = 0; x < w; x++) heights[x] = heights[x + (h - 1) * w] = 0.43f; // one height at each pole
	stbi_image_free( map );
	const int U = 128, V = 64; // the coarse sphere
	std::vector<bvhvec4> P;
	std::vector<bvhvec3> N;
	std::vector<bvhvec2> uv;
	std::vector<uint32_t> index;
	for (int y = 0; y <= V; y++) for (int x = 0; x <= U; x++)
	{
		const float a = 2 * PI * ((float)(x % U) / U - 0.5f), b = PI * ((float)y / V - 0.5f), r = y % V ? cosf( b ) : 0;
		N.push_back( bvhvec3( r * cosf( a ), sinf( b ), -r * sinf( a ) ) ), P.push_back( bvhvec4( N.back(), 0 ) );
		uv.push_back( bvhvec2( (float)x / U, (float)y / V ) );
		const uint32_t i = x + y * (U + 1);
		if (x == U || y == V) continue;
		if (y > 0) index.insert( index.end(), { i, i + 1, i + U + 2 } );
		if (y < V - 1) index.insert( index.end(), { i, i + U + 2, i + U + 1 } );
	}
	// The map holds steps of 80 metres above 9 km below the Moon's mean radius of 1737.4 km.
	moonBVH.displacementSettings.heightScale = RELIEF * 255 * 80.0f / 1737400;
	moonBVH.displacementSettings.heightOffset = RELIEF * -9000.0f / 1737400;
	moonBVH.displacementSettings.level = 5; // 4^5 small triangles in each large one
	moonBVH.displacementSettings.curvedBase = true; // so it is round between the corners
	moonBVH.displacementSettings.gpuItemLevel = 0; // this and the next three: what works best on the GPU, next to other BLASes
	moonBVH.displacementSettings.compactBoxes = true;
	moonBVH.displacementSettings.band = BVH_Displaced::BAND_ON;
	moonBVH.displacementSettings.slab = BVH_Displaced::SLAB_OFF;
	moonBVH.Build( P.data(), N.data(), uv.data(), (uint32_t)P.size(), index.data(), (uint32_t)index.size() / 3, heights.data(), w, h );
	printf( "Moon: %zu triangles, displaced to %.1f million, %.0f MB\n", index.size() / 3, index.size() / 3 * 1024 / 1e6f, moonBVH.Bytes() / 1e6f );
}

static void LoadShip( const char* file, BVH_GPU& bvh )
{
	struct Packed { int16_t P[3], u, v; int8_t N[3]; uint8_t material; }; // a vertex in the file
	std::ifstream f( Find( std::string( "testdata/instancing/" ) + file ), std::ios::binary );
	uint32_t size[3]; // vertices, triangles, materials
	f.read( (char*)size, 12 );
	std::vector<Packed> packed( size[0] );
	const uint32_t firstVertex = (uint32_t)vertices.size(), firstMaterial = (uint32_t)materials.size(), first = (uint32_t)indices.size();
	materials.resize( firstMaterial + size[2] ), indices.resize( first + size[1] * 3 ), firstIndex.push_back( first );
	f.read( (char*)&materials[firstMaterial], size[2] * sizeof( Material ) );
	f.read( (char*)packed.data(), size[0] * sizeof( Packed ) ), f.read( (char*)&indices[first], size[1] * 12 );
	for (const Packed& p : packed)
		vertices.push_back( { 0.0001f * bvhvec3( p.P[0], p.P[1], p.P[2] ), bvhvec3( p.N[0], p.N[1], p.N[2] ) * (1 / 127.0f),
			0.001f * p.u, 0.001f * p.v, firstMaterial + p.material } );
	std::vector<bvhvec4> corners; // three per triangle, for the BVH
	for (uint32_t i = first; i < indices.size(); i++) indices[i] += firstVertex, corners.push_back( bvhvec4( vertices[indices[i]].P, 0 ) );
	bvh.Build( corners.data(), size[1] );
	printf( "%s: %u triangles\n", file, size[1] );
}

// The route of the large flock: loops over the sunny side, with a climb to 3.6 times the Moon's radius every 40 s.
static bvhvec3 Route( const float time )
{
	static const bvhvec3 C = tinybvh_normalize( bvhvec3( 0.6f, 0.3f, 0.8f ) );
	static const bvhvec3 X = tinybvh_normalize( tinybvh_cross( bvhvec3( 0, 1, 0 ), C ) ), Y = tinybvh_cross( C, X );
	const float a = (time - 4) * 2 * PI / (8 * SECONDS), climb = powf( 0.5f + 0.5f * cosf( a ), 9 ), wide = 1 - 0.7f * climb;
	return (1.2f + 2.4f * climb) * tinybvh_normalize( C + wide * (1.1f * sinf( 1.62f * a ) * X + 0.5f * sinf( 2.43f * a ) * Y) );
}
static bvhvec3 RouteV( const float time ) { return 10 * (Route( time + 0.1f ) - Route( time )); } // the speed there

static float Random() // -1..1
{
	static uint32_t seed = 0x12345678;
	seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5;
	return seed * 4.6566129e-10f - 1;
}

// Boids: each ship looks at the ships near it and at the Moon. The large flock follows its route. The hunters are 1.4 times as
// fast. They always turn towards the middle of the large flock, but not fast enough to stay there: they fly through it, turn
// around, and come back.
static void MoveShips( const float dt )
{
	static const float FAST = 1.95f, TURN = 1; // of the hunters: speed, compared to that of the route, and force
	now += dt;
	const bvhvec3 goal = Route( now ), goalV = RouteV( now );
	bvhvec3 prey( 0 ); // the middle of the large flock
	for (int i = HUNTERS; i < SHIPS; i++) prey += ships[i].P * (1.0f / (SHIPS - HUNTERS));
	tinybvh_parallel_for( tlas.context, SHIPS, [&]( uint32_t i )
	{
		Ship& s = ships[i];
		const bool hunter = i < HUNTERS;
		bvhvec3 sumP( 0 ), sumV( 0 ), apart( 0 );
		int n = 0;
		for (int j = 0; j < SHIPS; j++) if (j != (int)i)
		{
			const Ship& o = ships[j];
			const bool friends = (j < HUNTERS) == hunter;
			const bvhvec3 d = o.P - s.P;
			const float d2 = tinybvh_dot( d, d ), space = friends ? 0.07f : 0.15f;
			if (d2 < space * space) apart += d * (-1 / (d2 + 1e-5f));
			if (friends && d2 < 0.3f * 0.3f) sumP += o.P, sumV += o.V, n++;
		}
		s.force = apart * 0.02f; // separation: don't get too close, and stay away from the other flock
		if (n > 0) s.force += (sumP * (1.0f / n) - s.P) * 0.6f; // cohesion: stay together
		if (n > 0) s.force += (sumV * (1.0f / n) - s.V) * 1.2f; // alignment: fly the same way
		const bvhvec3 out = tinybvh_normalize( s.P );
		const float r = tinybvh_length( s.P ), wanted = tinybvh_length( goal ) * (0.95f + 0.1f * (i % 32) / 32); // in layers
		const bvhvec3 to = (hunter ? prey : goal) - s.P, ahead = to - tinybvh_dot( to, out ) * out;
		if (hunter)
		{
			const bvhvec3 D = tinybvh_normalize( s.V ), d = tinybvh_normalize( ahead );
			const bvhvec3 side = d - tinybvh_dot( d, D ) * D; // turn, without slowing down
			s.force += TURN * tinybvh_min( 1.0f, 2 - 2 * tinybvh_dot( d, D ) ) * tinybvh_normalize( side + 0.01f * tinybvh_cross( D, out ) );
			s.force += 8 * (FAST * tinybvh_length( goalV ) - tinybvh_length( s.V )) * D;
		}
		else s.force += ahead * (1.0f / tinybvh_max( 1.0f, 3 * tinybvh_length( ahead ) )) + 0.5f * (goalV - s.V); // follow the route
		s.force += 0.2f * bvhvec3( sinf( 9 * s.P.y + now ), sinf( 9 * s.P.z + now ), sinf( 9 * s.P.x + now ) ); // swirl a bit
		s.force += out * (3 * (wanted - r) - tinybvh_dot( s.V, s.V ) / r); // at the wanted height
		if (r < 1.1f) s.force += out * (150 * (1.1f - r)); // but do not fly into the Moon
		s.neighbours = n;
	} );
	for (Ship& s : ships)
	{
		s.V += dt * s.force, s.P += dt * s.V;
		s.up = tinybvh_normalize( s.up + 3 * dt * (tinybvh_normalize( s.P ) + 4 * s.force - s.up) ); // lean into a turn
	}
}

// Whenever a shot is done, a random hunter fires a new one at a ship in front of it.
static void MoveShots( const float dt )
{
	static const float SPEED = 0.8f;
	static float wait = 0;
	wait -= dt;
	for (Shot& s : shots)
	{
		s.P += dt * s.V, s.life -= dt;
		if (s.life > 0 || wait > 0) continue;
		const Ship& a = ships[(int)(fabsf( Random() ) * 0.999f * HUNTERS)];
		const Ship& b = ships[HUNTERS + (int)(fabsf( Random() ) * 0.999f * (SHIPS - HUNTERS))];
		const bvhvec3 d = b.P - a.P;
		const float l = tinybvh_length( d ), t = l / SPEED;
		if (l > 1.4f || tinybvh_dot( d, a.V ) < 0.7f * l * tinybvh_length( a.V )) continue;
		s.V = a.V + SPEED * tinybvh_normalize( d + t * (b.V - a.V) ); // aim at where it will be
		s.P = a.P + 4 * SHIP_SIZE * tinybvh_normalize( s.V ), s.life = t, wait = 0.05f;
	}
}

// One matrix per ship, then a new TLAS over all of them, for the GPU too. The BLASes stay as they are.
static void BuildTLAS()
{
	for (int i = 0; i < SHIPS; i++)
	{
		const Ship& s = ships[i];
		const bvhvec3 x = tinybvh_normalize( s.V ), z = tinybvh_normalize( tinybvh_cross( x, s.up ) ), y = tinybvh_cross( z, x );
		bvhmat4& M = instances[i + 1].transform; // the columns: ahead, up, right, position
		for (int r = 0; r < 3; r++)
			M[r * 4] = x[r] * SHIP_SIZE, M[r * 4 + 1] = y[r] * SHIP_SIZE, M[r * 4 + 2] = z[r] * SHIP_SIZE, M[r * 4 + 3] = s.P[r];
	}
	tlas.Build( instances.data(), (uint32_t)instances.size(), blasses, 3 );
	// The GPU wants the instances in the order of the TLAS leaves, with the matrix from the world to the ship, made by Build.
	for (uint32_t i = 0; i <= SHIPS; i++)
	{
		const uint32_t k = tlas.bvh.primIdx[i];
		const bvhmat4& M = instances[k].invTransform;
		for (int r = 0; r < 3; r++) records[i].rows[r] = bvhvec4( M[r * 4], M[r * 4 + 1], M[r * 4 + 2], M[r * 4 + 3] );
		records[i].blas = instances[k].blasIdx, records[i].mask = instances[k].mask, records[i].index = k;
		records[k].record = i; // the field is called dummy in the kernel; the shading uses it to find instance k
	}
}

// The GPU side.
struct BLASDesc { uint32_t type, nodes, prims, more[5]; }; // struct BLASDesc there; offsets in blocks of 16 bytes
static std::vector<bvhvec4> gpuShots( SHOTS * 2 );
static std::vector<uint32_t> image( SCRWIDTH * SCRHEIGHT );
static tinyocl::Kernel* render = 0;
static tinyocl::Buffer* tlasBuffer = 0, * recordBuffer = 0, * shotBuffer = 0, * imageBuffer = 0; // these change every frame
static tinyocl::Buffer* sceneData[9]; // these don't

static uint32_t Append( std::vector<bvhvec4>& pool, const void* data, const uint64_t bytes ) // returns the first block
{
	const size_t first = pool.size();
	pool.resize( first + (size_t)(bytes + 15) / 16, bvhvec4( 0 ) );
	memcpy( (void*)(pool.data() + first), data, (size_t)bytes );
	return (uint32_t)first;
}

static void InitGPU()
{
	// All data of the Moon in one buffer; the BLASDesc says where each part starts. See kernels/traverse_displaced.cl.
	const BVH_Displaced& b = moonBVH;
	const struct { uint32_t level, triangles; float step, lowest; } info = { b.Level(), b.triCount, b.H16Step(), b.H16Lo() };
	std::vector<float> heights( (size_t)b.GPUHeightFloats() );
	b.GetGPUHeights( heights.data() );
	std::vector<bvhvec4> moon;
	std::vector<BLASDesc> descs( 3 ); // the Moon and the two ships
	descs[0].type = 6, descs[0].nodes = Append( moon, b.GetGPUItemNodes(), b.GPUItemNodeBytes() ); // 6: a BVH_Displaced
	descs[0].prims = Append( moon, b.GetGPUFaces(), b.GPUFaceBytes() );
	descs[0].more[0] = Append( moon, b.GetGPUItems(), b.GPUItemBytes() );
	descs[0].more[1] = Append( moon, b.GetGPUBoxes(), b.GPUBoxBytes() );
	descs[0].more[2] = Append( moon, &info, 16 ), Append( moon, heights.data(), b.GPUHeightBytes() );
	descs[0].more[3] = Append( moon, b.GetGPUCorners(), b.GPUCornerBytes() );
	std::vector<bvhvec4> nodes, triangles; // of both ships
	for (int i = 0; i < 2; i++)
	{
		descs[i + 1].nodes = Append( nodes, shipBVH[i].bvhNode, shipBVH[i].usedNodes * sizeof( BVH_GPU::BVHNode ) );
		descs[i + 1].prims = Append( triangles, shipBVH[i].orderedVerts.data, shipBVH[i].orderedVerts.count * sizeof( bvhvec4 ) );
		descs[i + 1].more[0] = firstIndex[i]; // for the shading
	}
	if (!tinyocl::Kernel::InitCL()) printf( "no OpenCL GPU found\n" ), exit( 1 );
	int count = 0;
	float total = 0;
	auto upload = [&]( const void* data, const size_t bytes )
	{
		const uint32_t flags = tinyocl::Buffer::READONLY | tinyocl::Buffer::DEVICEONLY;
		sceneData[count++] = new tinyocl::Buffer( (uint32_t)bytes, (void*)data, flags );
		total += bytes * 1e-6f;
	};
	upload( descs.data(), descs.size() * sizeof( BLASDesc ) );
	upload( nodes.data(), nodes.size() * sizeof( bvhvec4 ) ), upload( triangles.data(), triangles.size() * sizeof( bvhvec4 ) );
	upload( moon.data(), moon.size() * sizeof( bvhvec4 ) );
	upload( vertices.data(), vertices.size() * sizeof( Vertex ) ), upload( indices.data(), indices.size() * 4 );
	upload( materials.data(), materials.size() * sizeof( Material ) );
	upload( textures.data(), textures.size() * sizeof( Texture ) ), upload( texels.data(), texels.size() * 4 );
	printf( "On the GPU: %.0f MB, of which %.0f MB for the Moon\n", total, moon.size() * 16e-6f );
	tlasBuffer = new tinyocl::Buffer( tlas.allocatedNodes * sizeof( BVH_GPU::BVHNode ), tlas.bvhNode, tinyocl::Buffer::READONLY );
	recordBuffer = new tinyocl::Buffer( (uint32_t)(records.size() * sizeof( Instance )), records.data(), tinyocl::Buffer::READONLY );
	shotBuffer = new tinyocl::Buffer( SHOTS * 32, gpuShots.data(), tinyocl::Buffer::READONLY );
	imageBuffer = new tinyocl::Buffer( SCRWIDTH * SCRHEIGHT * 4, image.data() );
	// The options of kernels/tlasblas.cl: the BLAS types that we use, and what traverse_displaced.cl needs to know. A hit holds
	// the triangle and the instance in 32 bits: 20 for the triangle leaves 12 for the instance.
	const std::string options = "#define BLAS_CWBVH 0\n#define BLAS_DISPLACED 1\n#define INST_IDX_SHFT 20\n#define DISP_BAND\n"
		"#define DISP_COMPACT_BOXES\n#define DISP_TREE_STACK " + std::to_string( b.GPUStackSize() ) +
		"\n#define DISP_CURVED " + std::to_string( b.GPUHeightFloats() - b.CurveFloats() ) + "u\n#define SHOTS " + std::to_string( SHOTS );
	render = new tinyocl::Kernel( Find( "examples_new/demo_instancing_gpu.cl" ).c_str(), "render", options.c_str() );
}

void Init()
{
	MakeMoon(), LoadShip( "hunter.bin", shipBVH[0] ), LoadShip( "army.bin", shipBVH[1] );
	for (const char* file : { "army.jpg", "moon_color.jpg", "earth.jpg", "sky.jpg" }) Load( file ); // 0..3 in the kernel file
	for (int i = 0; i < SHIPS; i++)
	{
		Ship& s = ships[i];
		s.P = Route( i < HUNTERS ? -1.3f : 0 ) + 0.2f * bvhvec3( Random(), Random(), Random() ), s.V = RouteV( 0 );
		s.up = tinybvh_normalize( s.P ), s.neighbours = 0;
	}
	instances.push_back( BLASInstance( 0 ) );
	for (int i = 0; i < SHIPS; i++) instances.push_back( BLASInstance( i < HUNTERS ? 1 : 2 ) );
	BuildTLAS(), InitGPU();
}

// The four cameras. At each switch we pick a ship with many others around it.
struct Camera { bvhvec3 eye, ahead, up; float zoom; }; // a small zoom would stretch the Earth near the corners
static bvhvec3 Later( const int ship, const float t ) // about where a ship of the large flock is after t seconds
{
	return ships[ship].P + Route( now + t ) - Route( now );
}
static Camera MoveCamera()
{
	static int current = -1, pick = 0;
	static Camera c;
	const int turn = (int)(now / SECONDS), type = turn & 3;
	const bool start = turn != current;
	if (start)
	{
		current = turn;
		float best = -1e30f;
		for (int i = type == 1 ? 0 : HUNTERS; i < (type == 1 ? HUNTERS : SHIPS); i++)
		{
			const Ship& s = ships[i];
			float value = (float)s.neighbours - (type == 1 ? 0 : 300 * fabsf( tinybvh_length( Later( i, SECONDS / 2 ) ) - 1.12f )); // near the Moon
			if (type == 1) for (const Ship& o : ships) // on a hunter: with many ships in front of it
			{
				const bvhvec3 d = o.P - s.P;
				const float l = tinybvh_length( d );
				if (l < 0.8f && tinybvh_dot( d, s.V ) > 0.9f * l * tinybvh_length( s.V )) value += 3;
			}
			if (value > best) best = value, pick = i;
		}
	}
	const Ship& s = ships[pick];
	const bvhvec3 forward = tinybvh_normalize( s.V );
	if (type == 0) // the overview
	{
		const float a = 1.42f + 0.05f * sinf( 0.1f * now );
		c.eye = bvhvec3( 7.5f * cosf( a ), 1.65f, 7.5f * sinf( a ) ), c.up = bvhvec3( 0, 1, 0 ), c.zoom = 3.2f;
		c.ahead = tinybvh_normalize( 0.25f * Route( now ) - c.eye );
	}
	else if (type == 1) // just in front of a ship
		c.eye = s.P + 2.7f * SHIP_SIZE * forward, c.ahead = tinybvh_normalize( forward - 0.2f * s.up ), c.up = s.up, c.zoom = 2;
	else if (type == 2) // on the Moon, looking up at the ships that pass by
	{
		if (start)
		{
			const bvhvec3 p = Later( pick, SECONDS / 2 ), side = tinybvh_normalize( tinybvh_cross( p, s.V ) );
			c.up = tinybvh_normalize( p + 0.12f * side ), c.zoom = 1.8f;
			Ray down( c.up * 1.1f, -c.up );
			moonBVH.Intersect( down );
			c.eye = c.up * (1.1f - down.hit.t + 0.008f);
		}
		const bvhvec3 d = tinybvh_normalize( s.P - c.eye );
		c.ahead = tinybvh_normalize( d + tinybvh_max( 0.0f, 0.3f - tinybvh_dot( d, c.up ) ) * c.up ); // the horizon stays low
	}
	else if (type == 3) // a quarter of the Moon's radius above it, following a ship that passes by
	{
		if (start)
		{
			const bvhvec3 p = Later( pick, SECONDS / 2 ), side = tinybvh_normalize( tinybvh_cross( p, s.V ) );
			c.eye = 1.25f * tinybvh_normalize( p + 0.08f * side ), c.up = tinybvh_normalize( c.eye );
		}
		const bvhvec3 d = tinybvh_normalize( s.P - c.eye );
		c.ahead = tinybvh_normalize( d - tinybvh_max( 0.0f, 0.35f + tinybvh_dot( d, c.up ) ) * c.up ), c.zoom = 2.2f; // keep the Moon in view
	}
	return c;
}

void Tick( float deltaTime, fenster&, uint32_t* buf ) // deltaTime: seconds since the previous frame
{
	for (float t = PACE * tinybvh_min( deltaTime, 0.5f ); t > 0; t -= 0.04f) MoveShips( tinybvh_min( t, 0.04f ) ), MoveShots( tinybvh_min( t, 0.04f ) );
	BuildTLAS();
	const Camera c = MoveCamera();
	const bvhvec3 right = tinybvh_normalize( tinybvh_cross( c.ahead, c.up ) ), up = tinybvh_cross( right, c.ahead );
	for (int i = 0; i < SHOTS; i++)
		gpuShots[i * 2] = bvhvec4( shots[i].P, shots[i].life ), gpuShots[i * 2 + 1] = bvhvec4( tinybvh_normalize( shots[i].V ), 0 );
	// Copy what has changed to the GPU, and run the kernel: one thread per pixel.
	tlasBuffer->CopyToDevice( 0, tlas.usedNodes * sizeof( BVH_GPU::BVHNode ) );
	recordBuffer->CopyToDevice(), shotBuffer->CopyToDevice();
	tinyocl::Buffer** d = sceneData;
	render->SetArguments( tlasBuffer, recordBuffer, d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7], d[8], shotBuffer, imageBuffer,
		bvhvec4( c.eye, c.zoom ), bvhvec4( c.ahead, 0 ), bvhvec4( right, 0 ), bvhvec4( up, 0 ), SCRWIDTH, SCRHEIGHT );
	render->Run( SCRWIDTH * SCRHEIGHT, 64 ); // in tiles of 8 x 8 pixels, which must fit the window
	imageBuffer->CopyFromDevice(); // waits for the kernel, then copies the image back
	memcpy( buf, image.data(), SCRWIDTH * SCRHEIGHT * 4 );
}

void Shutdown() {}
