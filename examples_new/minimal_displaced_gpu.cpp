// Displacement mapping on the GPU: minimal_displaced.cpp, with the rays traced by OpenCL. The CPU builds the
// BVH_Displaced as before (a sphere of 3072 triangles, made from a cube, with a sci-fi panel on each face), whose data
// the CPU and the GPU traverse alike; that data goes to the GPU once, and a kernel (minimal_displaced_gpu.cl, next to this file) traces a
// primary ray and a shadow ray per pixel and shades it, every frame. The tracing itself is TinyBVH's
// kernels/traverse_displaced.cl. Build using:
// Windows: cl /O2 /EHsc /std:c++17 /I. /I.. /I../external/OpenCL/inc minimal_displaced_gpu.cpp user32.lib gdi32.lib ../external/OpenCL/lib/OpenCL.lib
// Linux:   g++ -O2 -std=c++17 -pthread -I. -I.. minimal_displaced_gpu.cpp -o minimal_displaced_gpu -lX11 -lOpenCL
// Apple:   clang++ -O2 -std=c++17 -I. -I.. minimal_displaced_gpu.cpp -o minimal_displaced_gpu -framework Cocoa -framework OpenCL
// Add -DFILL_SCREEN=1 (cl: /DFILL_SCREEN=1) for a closer eye, where the sphere fills the whole window.

#define FENSTER_APP_IMPLEMENTATION // fenster opens the window and calls Init, Tick and Shutdown.
#define SCRWIDTH 1280
#define SCRHEIGHT 800
#ifndef FILL_SCREEN
#define FILL_SCREEN 1 // 1: the eye moves in until the sphere covers the whole window, corners included
#endif
#include "external/fenster.h" // Header-only, cross-platform graphics.
#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"
#define TINY_OCL_IMPLEMENTATION // The same for tinyocl, the small OpenCL wrapper that comes with TinyBVH.
#include "tiny_ocl.h"
#define STB_IMAGE_IMPLEMENTATION // stb_image loads the PNG images.
#include "external/stb_image.h"
#include <cmath> // sinf, cosf, atanf
#include <cstdio> // printf
#include <cstdlib> // exit
#include <cstring> // memcpy
#include <fstream> // ifstream, to read the kernel source
#include <sstream> // stringstream, the same
#include <string> // string, to try ../ when a file is not in ./
#include <vector> // vector, for the mesh and the images

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

// The input of BVH_Displaced, as in minimal_displaced.cpp: an indexed mesh with normals and texture coordinates, and
// a height map whose width and height are powers of two. Plus a colour texture, for shading.
static std::vector<bvhvec4> positions;
static std::vector<bvhvec3> normals;
static std::vector<bvhvec2> uvs;
static std::vector<uint32_t> indices, texels; // three indices per triangle; texels: 0xRRGGBB, top row first
static std::vector<float> heights; // 0..1, bottom row first
static int textureWidth, textureHeight, mapWidth, mapHeight;
static BVH_Displaced bvh;
static bvhvec3 eye, side, up, view, topLeft, topRight, bottomLeft;

// The sphere from a cube and the data loading: the same as in minimal_displaced.cpp.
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

// The GPU side: the kernel, and buffers with BVH_Displaced's data, the colour texture and the image.
static tinyocl::Kernel* render = 0;
static tinyocl::Buffer* gpuData[9], * gpuImage = 0;
static std::vector<bvhvec4> corners; // per corner of a base triangle: position and scale, normal, uv
static uint32_t meta[104]; // sizes and settings, as kernels/traverse_displaced.cl reads them
static std::vector<uint32_t> image( SCRWIDTH * SCRHEIGHT );
struct Size { uint32_t x, y; }; // an OpenCL uint2 argument

static void InitGPU()
{
	// Pick the GPU (NVIDIA, then AMD, then any other) and compile the traversal and the kernel as one program. For the
	// CPU's floats: correctly rounded division and square roots, and no fast-math options.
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
	cl_program program = clCreateProgramWithSource( tinyocl::Kernel::GetContext(), 1, &src, 0, 0 );
	// GPUOptions() tells the kernel the data's sizes and variant: the levels of the per-triangle trees, its stack size,
	// where the baked heights start (when Build stored every micro-vertex's height, displacementSettings.bakeLimit) and
	// where the height ranges of the tree nodes come from (2 bytes per node).
	const std::string options = std::string( "-cl-fp32-correctly-rounded-divide-sqrt " ) + bvh.GPUOptions();
	if (clBuildProgram( program, 0, 0, options.c_str(), 0, 0 ) != CL_SUCCESS) // on an error, print the log and stop
	{
		static char log[16384];
		clGetProgramBuildInfo( program, tinyocl::Kernel::GetDevice(), CL_PROGRAM_BUILD_LOG, sizeof( log ), log, 0 );
		printf( "%s\n", log );
		exit( 1 );
	}
	render = new tinyocl::Kernel( program, (char*)"render" );
	// BVH_Displaced's GPU data, read-only on the GPU: the 4-wide tree over the base triangles and the triangle list its
	// leaves index, per triangle the box and frame its tree's boxes are computed from, the tree's sub-triangles (the
	// same for every triangle) and the nodes' 2-byte height ranges, the corners (three per triangle: position and the
	// length of its displacement direction, normal, texture coordinates), the height map with its min-max mipmap (and
	// the baked heights), and the sizes and settings.
	const bvhvec3* p = bvh.GetCornerPositions(), * n = bvh.GetCornerNormals();
	const bvhvec2* uv = bvh.GetCornerUVs();
	for (uint32_t c = 0; c < bvh.triCount * 3; c++)
		corners.push_back( bvhvec4( p[c], bvh.GetCornerScales()[c] ) ), corners.push_back( bvhvec4( n[c], 0 ) ),
		corners.push_back( bvhvec4( uv[c].x, uv[c].y, 0, 0 ) );
	const unsigned ro = tinyocl::Buffer::READONLY | tinyocl::Buffer::DEVICEONLY; // copied to the GPU here, once
	gpuData[0] = new tinyocl::Buffer( bvh.GPUNodeCount() * (unsigned)sizeof( BVH_Displaced::Node ), (void*)bvh.GetGPUNodes(), ro );
	gpuData[1] = new tinyocl::Buffer( bvh.triCount * 4, (void*)bvh.GetGPUFaceList(), ro );
	gpuData[2] = new tinyocl::Buffer( (unsigned)(corners.size() * sizeof( bvhvec4 )), corners.data(), ro );
	gpuData[3] = new tinyocl::Buffer( bvh.triCount * BVH_Displaced::GPU_FACE_FLOAT4 * (unsigned)sizeof( bvhvec4 ), (void*)bvh.GetGPUFaces(), ro );
	gpuData[4] = new tinyocl::Buffer( (unsigned)bvh.GPUSubCount() * 4, (void*)bvh.GetGPUSubs(), ro );
	gpuData[5] = new tinyocl::Buffer( (unsigned)bvh.GPURangeBytes(), (void*)bvh.GetGPURanges(), ro );
	std::vector<float> mapData( bvh.GetHeightMap(), bvh.GetHeightMap() + bvh.MapFloats() ); // the map, then the baked heights
	if (bvh.GetMicroHeights()) mapData.insert( mapData.end(), bvh.GetMicroHeights(), bvh.GetMicroHeights() + (size_t)bvh.triCount * bvh.MicroHeightsPerFace() );
	gpuData[6] = new tinyocl::Buffer( (unsigned)(mapData.size() * 4), mapData.data(), ro );
	const BVH_Displaced::DisplacementSettings& ds = bvh.displacementSettings;
	meta[0] = bvh.MapWidth(), meta[1] = bvh.MapHeight(), meta[2] = bvh.MipLevels(), meta[3] = 1u << bvh.Level();
	memcpy( meta + 4, &ds.heightScale, 4 ), memcpy( meta + 5, &ds.heightOffset, 4 ), memcpy( meta + 6, &ds.creaseCos, 4 );
	meta[7] = 0; // not read (it held the march's skipping setting until ruben-045)
	for (uint32_t L = 0; L < bvh.MipLevels(); L++) meta[8 + L] = bvh.MipOffset( L ), meta[40 + L] = bvh.MipWidth( L ), meta[72 + L] = bvh.MipHeight( L );
	gpuData[7] = new tinyocl::Buffer( sizeof( meta ), meta, ro );
	gpuData[8] = new tinyocl::Buffer( (unsigned)texels.size() * 4, texels.data(), ro );
	gpuImage = new tinyocl::Buffer( SCRWIDTH * SCRHEIGHT * 4, image.data() );
}

void Init()
{
	if (!LoadData( "testdata/displacement/panel_color.png", "testdata/displacement/panel_height.png" ))
	{
		printf( "testdata/displacement/panel_color.png or panel_height.png: not found\n" );
		exit( 1 );
	}
	bvh.displacementSettings.level = 6; // 4^6 = 4096 micro-triangles per base triangle
	bvh.displacementSettings.heightScale = 0.03f; // the sphere has radius 1
	bvh.Build( positions.data(), normals.data(), uvs.data(), (uint32_t)positions.size(), indices.data(),
		(uint32_t)indices.size() / 3, heights.data(), mapWidth, mapHeight );
	printf( "%u triangles, level %u, %.1f MB\n", bvh.triCount, bvh.Level(), bvh.Bytes() / 1e6 );
	// The camera, as in minimal_displaced.cpp: the screen corners, one unit in front of the eye.
	eye = bvhvec3( 0, 0.6f, 2.2f );
#if FILL_SCREEN
	// The corner rays leave the eye at tan = sqrt(1 + 0.75^2) = 1.25 from the view direction. The sphere (radius 1, its
	// heights only go outward) covers them when 1 / distance > sin( atan( 1.25 ) ) = 0.78, so distance < 1.28; 1.2
	// leaves a margin. The same direction as the normal view, so the light and the framing stay alike.
	eye = 1.2f * tinybvh_normalize( eye );
#endif
	view = tinybvh_normalize( bvhvec3( 0, 0, 0 ) - eye );
	side = tinybvh_normalize( tinybvh_cross( view, bvhvec3( 0, 1, 0 ) ) ); // side: to the right (tiny_ocl.h has std::right in scope)
	up = tinybvh_cross( side, view );
	const bvhvec3 center = eye + view, screenUp = ((float)SCRHEIGHT / SCRWIDTH) * up;
	topLeft = center - side + screenUp, topRight = center + side + screenUp, bottomLeft = center - side - screenUp;
	InitGPU();
}

// Turn a vector into the spinning ball's space (see minimal_displaced.cpp); c, s: of minus the spin angle.
static bvhvec3 Turn( const bvhvec3 p, const float c, const float s ) { return bvhvec3( c * p.x + s * p.z, p.y, c * p.z - s * p.x ); }

void Tick( float deltaTime, fenster&, uint32_t* buf ) // deltaTime: seconds since the previous frame
{
	static float time = 0;
	time += deltaTime;
	const float angle = time * 6.2831853f / 20, c = cosf( -angle ), s = sinf( -angle );
	const bvhvec3 toLight = Turn( tinybvh_normalize( up - side - view ), c, s ); // from the upper left
	// One GPU thread per pixel. The kernel gets the data, the texture size, the camera and the light.
	const Size texSize = { (uint32_t)textureWidth, (uint32_t)textureHeight };
	render->SetArguments( gpuData[0], gpuData[1], gpuData[2], gpuData[3], gpuData[4], gpuData[5], gpuData[6], gpuData[7], gpuData[8], gpuImage,
		texSize, bvhvec4( eye, 0 ), bvhvec4( topLeft, 0 ), bvhvec4( topRight, 0 ), bvhvec4( bottomLeft, 0 ),
		bvhvec4( toLight, 0 ), bvhvec2( c, s ) );
	render->Run2D( tinyocl::oclint2( SCRWIDTH, SCRHEIGHT ) );
	gpuImage->CopyFromDevice(); // waits for the kernel, then copies the image back
	memcpy( buf, image.data(), SCRWIDTH * SCRHEIGHT * 4 );
}

void Shutdown() {}
