// Subdivision surfaces on the GPU: minimal_subdiv.cpp, with the rays traced by OpenCL. The CPU builds the two
// BVH_Displaced objects from the Catmull-Clark cage as before (a cube with sharp top edges, semi-sharp vertical edges and
// smooth bottom edges); the GPU traverses their data with the displacement kernel. Left: the subdivision surface (the
// smooth limit surface that repeated Catmull-Clark refinement of the cage converges to). Right:
// the same with procedural raised tiles. Kernel code: minimal_subdiv_gpu.cl / kernels/traverse_displaced.cl. Build using:
// Windows: cl /O2 /EHsc /std:c++17 /I. /I.. /I../external/OpenCL/inc minimal_subdiv_gpu.cpp user32.lib gdi32.lib ../external/OpenCL/lib/OpenCL.lib
// Linux:   g++ -O2 -std=c++17 -pthread -I. -I.. minimal_subdiv_gpu.cpp -o minimal_subdiv_gpu -lX11 -lOpenCL
// Apple:   clang++ -O2 -std=c++17 -I. -I.. minimal_subdiv_gpu.cpp -o minimal_subdiv_gpu -framework Cocoa -framework OpenCL

#define FENSTER_APP_IMPLEMENTATION // fenster opens the window and calls Init, Tick and Shutdown.
#define SCRWIDTH 1600
#define SCRHEIGHT 800
#include "external/fenster.h" // Header-only, cross-platform graphics.
#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"
#define TINY_OCL_IMPLEMENTATION // The same for tinyocl, the small OpenCL wrapper that comes with TinyBVH.
#include "tiny_ocl.h"
#include <cmath> // sinf, cosf, floorf
#include <cstdio> // printf
#include <cstdlib> // exit
#include <cstring> // memcpy
#include <fstream> // ifstream, to read the kernel source
#include <sstream> // stringstream, the same
#include <string> // string, to try ../ when a file is not in ./
#include <vector> // vector, for the height map and the image

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

// The cage, its creases and the height map: the same as in minimal_subdiv.cpp.
static const bvhvec4 corners[8] = { { -1, -1, -1, 0 }, { 1, -1, -1, 0 }, { -1, 1, -1, 0 }, { 1, 1, -1, 0 },
	{ -1, -1, 1, 0 }, { 1, -1, 1, 0 }, { -1, 1, 1, 0 }, { 1, 1, 1, 0 } };
static const uint32_t quads[24] = { 0, 2, 3, 1, 4, 5, 7, 6, 0, 1, 5, 4, 2, 6, 7, 3, 0, 4, 6, 2, 1, 3, 7, 5 };
static const uint32_t sizes[6] = { 4, 4, 4, 4, 4, 4 };
static bvhvec2 uvs[24];
static const uint32_t creaseEdges[16] = { 2, 3, 3, 7, 7, 6, 6, 2, 0, 2, 1, 3, 4, 6, 5, 7 };
static const float creaseSharpness[8] = { SubdivMesh::SHARP, SubdivMesh::SHARP, SubdivMesh::SHARP, SubdivMesh::SHARP,
	2, 2, 2, 2 };
static const int MAP = 256, TILES = 4;
static std::vector<float> heights( MAP * MAP );
static BVH_Displaced cubes[2]; // the subdivision surface, and the same displaced
static bvhvec3 eye, side, up, view, topLeft, topRight, bottomLeft;

static void MakeHeightMap()
{
	for (int y = 0; y < MAP; y++) for (int x = 0; x < MAP; x++)
	{
		const float u = (x + 0.5f) * TILES / MAP, v = (y + 0.5f) * TILES / MAP; // in tiles
		const float lu = u - floorf( u ), lv = v - floorf( v ); // 0..1 within the tile
		const float edge = tinybvh_min( tinybvh_min( lu, 1 - lu ), tinybvh_min( lv, 1 - lv ) ); // to the nearest groove
		const float t = tinybvh_clamp( (edge - 0.03f) / 0.09f, 0.0f, 1.0f ), rise = t * t * (3 - 2 * t); // smoothstep
		const float dome = 1 - 2 * ((lu - 0.5f) * (lu - 0.5f) + (lv - 0.5f) * (lv - 0.5f)); // the tile bulges a little
		heights[x + y * MAP] = rise * (0.7f + 0.3f * dome);
	}
}

// The GPU side: per cube a kernel, compiled for that BVH_Displaced, and buffers with its data; and the image.
struct GPUCube { tinyocl::Kernel* render; tinyocl::Buffer* data[7]; };
static GPUCube gpu[2];
static tinyocl::Buffer* gpuImage = 0;
static std::vector<uint32_t> image( SCRWIDTH * SCRHEIGHT );
struct Part { uint32_t x, y, width, height; }; // an OpenCL uint4 argument: a half's corner and size

static void InitGPU()
{
	// Pick the GPU (NVIDIA, then AMD, then any other) and read the traversal and the kernel, compiled as one program.
	if (!tinyocl::Kernel::InitCL()) { printf( "no OpenCL GPU found\n" ); exit( 1 ); }
	std::stringstream source;
	for (const char* file : { "kernels/traverse_displaced.cl", "examples_new/minimal_subdiv_gpu.cl" })
	{
		std::stringstream part;
		for (const char* prefix : { "", "../", "../../" }) if (part.str().empty()) // try ./, ../ and ../../
			part.clear(), part << std::ifstream( std::string( prefix ) + file ).rdbuf();
		if (part.str().empty()) { printf( "%s: not found\n", file ); exit( 1 ); }
		source << part.str() << "\n";
	}
	const std::string text = source.str();
	const char* src = text.c_str();
	// GPUOptions() tells the kernel the data's sizes and variant (see minimal_displaced_gpu.cpp). They differ per
	// BVH_Displaced, so each cube gets its own program, from the same source.
	const unsigned ro = tinyocl::Buffer::READONLY | tinyocl::Buffer::DEVICEONLY; // the data: copied to the GPU here, once
	for (int i = 0; i < 2; i++)
	{
		BVH_Displaced& bvh = cubes[i];
		cl_program program = clCreateProgramWithSource( tinyocl::Kernel::GetContext(), 1, &src, 0, 0 );
		const std::string options = std::string( bvh.GPUOptions() ) + (tinyocl::Kernel::isNVidia ? BVH_Displaced::GPU_OPTIONS_NVIDIA : "");
		if (clBuildProgram( program, 0, 0, options.c_str(), 0, 0 ) != CL_SUCCESS) // on an error, print the log and stop
		{
			static char log[16384];
			clGetProgramBuildInfo( program, tinyocl::Kernel::GetDevice(), CL_PROGRAM_BUILD_LOG, sizeof( log ), log, 0 );
			printf( "%s\n", log );
			exit( 1 );
		}
		gpu[i].render = new tinyocl::Kernel( program, (char*)"render" );
		// BVH_Displaced's GPU data, read-only on the GPU, as in minimal_displaced_gpu.cpp: the trees, the corners, the faces,
		// the cells' child boxes, the heights (for a subdivision surface always the baked table) and the sizes.
		// The kernel's base tree is over each face's level-1 cells (displacementSettings.gpuItemLevel, 1 by default).
		tinyocl::Buffer** gpuData = gpu[i].data;
		gpuData[0] = new tinyocl::Buffer( bvh.GPUItemNodeCount() * (unsigned)sizeof( BVH_Displaced::Node ), (void*)bvh.GetGPUItemNodes(), ro );
		gpuData[1] = new tinyocl::Buffer( bvh.GPUItemCount() * (unsigned)sizeof( BVH_Displaced::GPUItem ), (void*)bvh.GetGPUItems(), ro );
		gpuData[2] = new tinyocl::Buffer( bvh.triCount * 3 * 2 * (unsigned)sizeof( bvhvec4 ), (void*)bvh.GetGPUCorners(), ro );
		gpuData[3] = new tinyocl::Buffer( bvh.triCount * BVH_Displaced::GPU_FACE_FLOAT4 * (unsigned)sizeof( bvhvec4 ), (void*)bvh.GetGPUFaces(), ro );
		gpuData[4] = new tinyocl::Buffer( (unsigned)bvh.GPUBoxBytes(), (void*)bvh.GetGPUBoxes(), ro );
		std::vector<float> gpuHeights( (size_t)bvh.GPUHeightFloats() );
		bvh.GetGPUHeights( gpuHeights.data() );
		gpuData[5] = new tinyocl::Buffer( (unsigned)(gpuHeights.size() * 4), gpuHeights.data(), ro );
		gpuData[6] = new tinyocl::Buffer( 8 * 4, (void*)bvh.GetGPUMeta(), ro );
	}
	gpuImage = new tinyocl::Buffer( SCRWIDTH * SCRHEIGHT * 4, image.data() );
}

void Init()
{
	// The two cubes, as in minimal_subdiv.cpp: subdivLevels refines the cage exactly, 4 times, into the base mesh (3072
	// triangles); level splits each base triangle into 4^level micro-triangles along the normals (approximate near
	// creases): level 3, and level 4 with the height map.
	MakeHeightMap();
	for (int f = 0; f < 6; f++)
		uvs[f * 4] = bvhvec2( 0, 0 ), uvs[f * 4 + 1] = bvhvec2( 1, 0 ), uvs[f * 4 + 2] = bvhvec2( 1, 1 ), uvs[f * 4 + 3] = bvhvec2( 0, 1 );
	SubdivMesh cage;
	cage.positions = corners, cage.vertexCount = 8, cage.faceSizes = sizes, cage.faceCount = 6, cage.indices = quads;
	cage.creaseEdges = creaseEdges, cage.creaseSharpness = creaseSharpness, cage.creaseCount = 8;
	cage.uvs = uvs;
	for (int i = 0; i < 2; i++)
	{
		BVH_Displaced& bvh = cubes[i];
		bvh.displacementSettings.subdivLevels = 4;
		bvh.displacementSettings.level = i == 0 ? 3 : 4;
		bvh.displacementSettings.heightScale = 0.04f;
		if (i == 0) bvh.Build( cage ); else bvh.Build( cage, heights.data(), MAP, MAP );
		printf( "cube %d: %u triangles, level %u, %.1f MB\n", i + 1, bvh.triCount, bvh.Level(), bvh.Bytes() / 1e6 );
	}
	// The camera, as in minimal_subdiv.cpp: the screen corners of one half, one unit in front of the eye.
	eye = 2.8f * tinybvh_normalize( bvhvec3( 0, 1, 1.8f ) );
	view = tinybvh_normalize( bvhvec3( 0, 0, 0 ) - eye );
	side = tinybvh_normalize( tinybvh_cross( view, bvhvec3( 0, 1, 0 ) ) ); // side: to the right (tiny_ocl.h has std::right in scope)
	up = tinybvh_cross( side, view );
	const bvhvec3 center = eye + view;
	topLeft = center - side + up, topRight = center + side + up, bottomLeft = center - side - up;
	InitGPU();
}

// Turn a vector into the spinning cube's space (see minimal_subdiv.cpp); c, s: of minus the spin angle.
static bvhvec3 Turn( const bvhvec3 p, const float c, const float s ) { return bvhvec3( c * p.x + s * p.z, p.y, c * p.z - s * p.x ); }

void Tick( float deltaTime, fenster&, uint32_t* buf ) // deltaTime: seconds since the previous frame
{
	static float time = 0;
	time += deltaTime;
	const float angle = time * 6.2831853f / 20, c = cosf( -angle ), s = sinf( -angle );
	const bvhvec3 toLight = Turn( tinybvh_normalize( up - side - 1.5f * view ), c, s ); // from the upper left, in front
	// One kernel run per half, one GPU thread per pixel, in work-groups of 8 x 8 pixels (see minimal_displaced_gpu.cpp).
	// The global size is rounded up to whole groups; the kernel skips the threads past the half.
	for (uint32_t h = 0; h < 2; h++)
	{
		const GPUCube& g = gpu[h];
		const Part part = { h * SCRWIDTH / 2, 0, SCRWIDTH / 2, SCRHEIGHT };
		g.render->SetArguments( g.data[0], g.data[1], g.data[2], g.data[3], g.data[4], g.data[5], g.data[6], gpuImage, part,
			bvhvec4( eye, 0 ), bvhvec4( topLeft, 0 ), bvhvec4( topRight, 0 ), bvhvec4( bottomLeft, 0 ), bvhvec4( toLight, 0 ),
			bvhvec2( c, s ) );
		g.render->Run2D( tinyocl::oclint2( (SCRWIDTH / 2 + 7) / 8 * 8, (SCRHEIGHT + 7) / 8 * 8 ), tinyocl::oclint2( 8, 8 ) );
	}
	gpuImage->CopyFromDevice(); // waits for the kernel, then copies the image back
	memcpy( buf, image.data(), SCRWIDTH * SCRHEIGHT * 4 );
	for (int i = 0; i < SCRHEIGHT; i++) buf[SCRWIDTH / 2 - 1 + i * SCRWIDTH] = buf[SCRWIDTH / 2 + i * SCRWIDTH] = 0;
}

void Shutdown() {}
