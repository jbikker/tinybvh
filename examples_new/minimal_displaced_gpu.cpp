// Displacement mapping on the GPU, with OpenCL: minimal_displaced.cpp, where the CPU only builds each BVH_Displaced. One
// sphere, four times: top left, not displaced; top right, displaced from the flat base triangles; bottom left, from a
// curved base (curvedBase); bottom right, the same without the texture.
// Kernel code: minimal_displaced_gpu.cl / kernels/traverse_displaced.cl. Build using:
// Windows: cl /O2 /EHsc /std:c++17 /I. /I.. /I../external/OpenCL/inc minimal_displaced_gpu.cpp user32.lib gdi32.lib ../external/OpenCL/lib/OpenCL.lib
// Linux:   g++ -O2 -std=c++17 -pthread -I. -I.. minimal_displaced_gpu.cpp -o minimal_displaced_gpu -lX11 -lOpenCL
//          (needs your distribution's OpenCL headers and library)
// Apple:   clang++ -O2 -std=c++17 -I. -I.. minimal_displaced_gpu.cpp -o minimal_displaced_gpu -framework Cocoa -framework OpenCL

#define FENSTER_APP_IMPLEMENTATION // fenster opens the window and calls Init, Tick and Shutdown.
#define SCRWIDTH 1600
#define SCRHEIGHT 900
#include "external/fenster.h" // Header-only, cross-platform graphics.
#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"
#define TINY_OCL_IMPLEMENTATION // The same for tinyocl, the small OpenCL wrapper that comes with TinyBVH.
#include "tiny_ocl.h"
#define STB_IMAGE_IMPLEMENTATION // stb_image loads the PNG images.
#include "external/stb_image.h"
#include <cmath> // sinf, cosf, atanf, sqrtf
#include <cstdio> // printf
#include <cstdlib> // exit
#include <cstring> // memcpy
#include <fstream> // ifstream, to read the kernel source
#include <sstream> // stringstream, the same
#include <string> // string, to try ../ when a file is not in ./
#include <vector> // vector, for the mesh and the images

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

// The input of BVH_Displaced, as in minimal_displaced.cpp, and a colour texture.
static std::vector<bvhvec4> positions;
static std::vector<bvhvec3> normals;
static std::vector<bvhvec2> uvs;
static std::vector<uint32_t> indices, texels; // three indices per triangle; texels: 0xRRGGBB, top row first
static std::vector<float> heights; // 0..1, bottom row first
static int textureWidth, textureHeight, mapWidth, mapHeight;
static BVH_Displaced spheres[3]; // height 0 (the base mesh), displaced flat, displaced curved
static bvhvec3 eye, right, up, view, topLeft, topRight, bottomLeft;

static const int SPLITS = 4;
static const bvhvec3 faces[6][3] = { // per face: n, a, b; a x b = n, so the triangles are counter-clockwise
	{ { 1, 0, 0 }, { 0, 0, -1 }, { 0, 1, 0 } }, { { -1, 0, 0 }, { 0, 0, 1 }, { 0, 1, 0 } }, // seen from outside
	{ { 0, 0, 1 }, { 1, 0, 0 }, { 0, 1, 0 } }, { { 0, 0, -1 }, { -1, 0, 0 }, { 0, 1, 0 } },
	{ { 0, 1, 0 }, { 1, 0, 0 }, { 0, 0, -1 } }, { { 0, -1, 0 }, { 1, 0, 0 }, { 0, 0, 1 } } };
static void AddVertex( const int f, const bvhvec3 d )
{
	const bvhvec3 n = faces[f][0], a = faces[f][1], b = faces[f][2];
	const float k = 0.63661977f; // 1 / (pi / 2)
	indices.push_back( (uint32_t)positions.size() );
	positions.push_back( bvhvec4( d.x, d.y, d.z, 0 ) ), normals.push_back( d );
	uvs.push_back( bvhvec2( 0.5f + k * atanf( tinybvh_dot( d, a ) / tinybvh_dot( d, n ) ),
		0.5f + k * atanf( tinybvh_dot( d, b ) / tinybvh_dot( d, n ) ) ) );
}
static void Split( const int f, const bvhvec3 p0, const bvhvec3 p1, const bvhvec3 p2, const int splits )
{
	if (splits == 0) { AddVertex( f, p0 ), AddVertex( f, p1 ), AddVertex( f, p2 ); return; }
	const bvhvec3 m01 = tinybvh_normalize( p0 + p1 ), m12 = tinybvh_normalize( p1 + p2 );
	const bvhvec3 m20 = tinybvh_normalize( p2 + p0 );
	Split( f, p0, m01, m20, splits - 1 ), Split( f, m01, p1, m12, splits - 1 );
	Split( f, m20, m12, p2, splits - 1 ), Split( f, m01, m12, m20, splits - 1 );
}
static void MakeSphere()
{
	for (int f = 0; f < 6; f++)
	{
		const bvhvec3 n = faces[f][0], a = faces[f][1], b = faces[f][2];
		const bvhvec3 c00 = tinybvh_normalize( n - a - b ), c10 = tinybvh_normalize( n + a - b );
		const bvhvec3 c01 = tinybvh_normalize( n - a + b ), c11 = tinybvh_normalize( n + a + b );
		Split( f, c00, c10, c11, SPLITS ), Split( f, c00, c11, c01, SPLITS );
	}
}
static std::string prefix; // where the data was found: "", "../" or "../../"
static bool LoadData( const char* colorFile, const char* heightFile )
{
	MakeSphere();
	int n;
	unsigned char* color = 0, * height = 0;
	for (const char* p : { "", "../", "../../" }) if (!color) // try ./, ../ and ../../
		prefix = p, color = stbi_load( (prefix + colorFile).c_str(), &textureWidth, &textureHeight, &n, 3 );
	if (color) height = stbi_load( (prefix + heightFile).c_str(), &mapWidth, &mapHeight, &n, 1 ); // grey: 1 channel
	if (!color || !height) return false;
	for (int i = 0; i < textureWidth * textureHeight; i++)
		texels.push_back( (color[i * 3] << 16) + (color[i * 3 + 1] << 8) + color[i * 3 + 2] );
	for (int y = mapHeight - 1; y >= 0; y--) for (int x = 0; x < mapWidth; x++)
		heights.push_back( height[x + y * mapWidth] / 255.0f );
	stbi_image_free( color ), stbi_image_free( height );
	return true;
}

// On the GPU: per sphere a kernel, compiled for it, and its data; the colour texture and the image.
struct GPUSphere { tinyocl::Kernel* render; tinyocl::Buffer* data[7]; };
static GPUSphere gpu[3];
static tinyocl::Buffer* gpuTexels = 0, * gpuImage = 0;
static std::vector<uint32_t> image( SCRWIDTH * SCRHEIGHT );
struct Size { uint32_t x, y; }; // an OpenCL uint2 argument
struct Quarter { uint32_t x, y, width, height; }; // an OpenCL uint4 argument: a quarter's corner and size

static void InitGPU()
{
	// Pick the GPU (NVIDIA, then AMD, then any other) and read the traversal and the kernel, compiled as one program.
	if (!tinyocl::Kernel::InitCL()) { printf( "no OpenCL GPU found\n" ); exit( 1 ); }
	std::stringstream source;
	for (const char* file : { "kernels/traverse_displaced.cl", "examples_new/minimal_displaced_gpu.cl" })
	{
		std::stringstream part;
		part << std::ifstream( prefix + file ).rdbuf();
		if (part.str().empty()) { printf( "%s: not found\n", file ); exit( 1 ); }
		source << part.str() << "\n";
	}
	const std::string text = source.str();
	const char* src = text.c_str();
	// GPUOptions() describes the data to the kernel. It differs per BVH_Displaced, so each sphere gets its own program.
	const unsigned ro = tinyocl::Buffer::READONLY | tinyocl::Buffer::DEVICEONLY; // the data: copied to the GPU here, once
	for (int i = 0; i < 3; i++)
	{
		BVH_Displaced& bvh = spheres[i];
		cl_program program = clCreateProgramWithSource( tinyocl::Kernel::GetContext(), 1, &src, 0, 0 );
		const std::string options = std::string( bvh.GPUOptions() ) + (tinyocl::Kernel::isNVidia ? bvh.GPUOptionsNVIDIA() : "");
		if (clBuildProgram( program, 0, 0, options.c_str(), 0, 0 ) != CL_SUCCESS) // on an error, print the log and stop
		{
			static char log[16384];
			clGetProgramBuildInfo( program, tinyocl::Kernel::GetDevice(), CL_PROGRAM_BUILD_LOG, sizeof( log ), log, 0 );
			printf( "%s\n", log );
			exit( 1 );
		}
		gpu[i].render = new tinyocl::Kernel( program, (char*)"render" );
		// The data: the nodes and the triangle list (or the items, see gpuItemLevel and band), the corners, the triangles'
		// frames, their boxes, the heights, and the sizes and settings.
		auto upload = [&]( uint64_t bytes, const void* data ) { return new tinyocl::Buffer( (unsigned)bytes, (void*)data, ro ); };
		const bool items = bvh.GPUItemCount() > 0;
		tinyocl::Buffer** gpuData = gpu[i].data;
		gpuData[0] = items ? upload( bvh.GPUItemNodeBytes(), bvh.GetGPUItemNodes() ) : upload( bvh.GPUNodeBytes(), bvh.GetGPUNodes() );
		gpuData[1] = items ? upload( bvh.GPUItemBytes(), bvh.GetGPUItems() ) : upload( bvh.GPUFaceListBytes(), bvh.GetGPUFaceList() );
		gpuData[2] = upload( bvh.GPUCornerBytes(), bvh.GetGPUCorners() );
		gpuData[3] = upload( bvh.GPUFaceBytes(), bvh.GetGPUFaces() );
		gpuData[4] = upload( bvh.GPUBoxBytes(), bvh.GetGPUBoxes() );
		std::vector<float> gpuHeights( (size_t)bvh.GPUHeightFloats() ); // baked heights or the map, then the curved base
		bvh.GetGPUHeights( gpuHeights.data() );
		gpuData[5] = upload( bvh.GPUHeightBytes(), gpuHeights.data() );
		gpuData[6] = upload( bvh.GPUMetaBytes(), bvh.GetGPUMeta() );
	}
	gpuTexels = new tinyocl::Buffer( (unsigned)texels.size() * 4, texels.data(), ro );
	gpuImage = new tinyocl::Buffer( SCRWIDTH * SCRHEIGHT * 4, image.data() );
}

void Init()
{
	if (!LoadData( "testdata/displacement/panel_color.png", "testdata/displacement/panel_height.png" ))
	{
		printf( "testdata/displacement/panel_color.png or panel_height.png: not found\n" );
		exit( 1 );
	}
	// Sphere 1 is not displaced; 2 is displaced from the flat triangles, 3 from a smooth surface through the vertices.
	for (int i = 0; i < 3; i++)
	{
		BVH_Displaced& bvh = spheres[i];
		bvh.displacementSettings.level = i == 0 ? 1 : 6; // 4^level micro-triangles per triangle
		bvh.displacementSettings.heightScale = i == 0 ? 0 : 0.03f; // the sphere has radius 1
		bvh.displacementSettings.curvedBase = i == 2;
		bvh.Build( positions.data(), normals.data(), uvs.data(), (uint32_t)positions.size(), indices.data(),
			(uint32_t)indices.size() / 3, heights.data(), mapWidth, mapHeight );
		printf( "sphere %d: %u triangles, level %u, %.1f MB\n", i + 1, bvh.triCount, bvh.Level(), bvh.Bytes() / 1e6 );
	}
	// The camera, as in minimal_displaced.cpp. A quarter has the window's shape, so these corners serve all four.
	const float h = 1.1f * SCRHEIGHT / SCRWIDTH;
	eye = sqrtf( 1 + 1 / (h * h) ) * tinybvh_normalize( bvhvec3( 0, 0.6f, 2.2f ) );
	view = tinybvh_normalize( bvhvec3( 0, 0, 0 ) - eye );
	right = tinybvh_normalize( tinybvh_cross( view, bvhvec3( 0, 1, 0 ) ) );
	up = tinybvh_cross( right, view );
	const bvhvec3 center = eye + view, screenUp = ((float)SCRHEIGHT / SCRWIDTH) * up;
	topLeft = center - right + screenUp, topRight = center + right + screenUp, bottomLeft = center - right - screenUp;
	InitGPU();
}

// Turn a vector into the spinning ball's space (see minimal_displaced.cpp); c, s: of minus the spin angle.
static bvhvec3 Turn( const bvhvec3 p, const float c, const float s )
{
	return bvhvec3( c * p.x + s * p.z, p.y, c * p.z - s * p.x );
}

void Tick( float deltaTime, fenster&, uint32_t* buf ) // deltaTime: seconds since the previous frame
{
	static float time = 0;
	time += deltaTime;
	const float angle = time * 6.2831853f / 20, c = cosf( -angle ), s = sinf( -angle );
	const bvhvec3 toLight = Turn( tinybvh_normalize( up - right - view ), c, s ); // from the upper left
	// One kernel run per quarter, one GPU thread per pixel; quarter 4 is sphere 3 again, untextured.
	const Size texSize = { (uint32_t)textureWidth, (uint32_t)textureHeight };
	for (uint32_t q = 0; q < 4; q++)
	{
		const GPUSphere& g = gpu[q < 3 ? q : 2];
		const Quarter quarter = { (q & 1) * SCRWIDTH / 2, (q >> 1) * SCRHEIGHT / 2, SCRWIDTH / 2, SCRHEIGHT / 2 };
		g.render->SetArguments( g.data[0], g.data[1], g.data[2], g.data[3], g.data[4], g.data[5], g.data[6], gpuTexels,
			gpuImage, texSize, quarter, q < 3 ? 1u : 0u, bvhvec4( eye, 0 ), bvhvec4( topLeft, 0 ), bvhvec4( topRight, 0 ),
			bvhvec4( bottomLeft, 0 ), bvhvec4( toLight, 0 ), bvhvec2( c, s ) );
		// Groups of 8 x 8 pixels keep nearby rays together. They may reach past the quarter; the kernel skips those pixels.
		g.render->Run2D( tinyocl::oclint2( SCRWIDTH / 2, (SCRHEIGHT / 2 + 7) / 8 * 8 ), tinyocl::oclint2( 8, 8 ) );
	}
	gpuImage->CopyFromDevice(); // waits for the kernel, then copies the image back
	memcpy( buf, image.data(), SCRWIDTH * SCRHEIGHT * 4 );
	// A black cross, 2 pixels wide, between the four images.
	for (int i = 0; i < SCRWIDTH; i++) buf[i + (SCRHEIGHT / 2 - 1) * SCRWIDTH] = buf[i + SCRHEIGHT / 2 * SCRWIDTH] = 0;
	for (int i = 0; i < SCRHEIGHT; i++) buf[SCRWIDTH / 2 - 1 + i * SCRWIDTH] = buf[SCRWIDTH / 2 + i * SCRWIDTH] = 0;
}

void Shutdown() {}
