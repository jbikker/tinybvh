// minimal_render through the C API: the same textured head, light and threads, but TinyBVH is used only through
// tiny_bvh_c.h, plain C with opaque handles, plain structs and result codes, as a C program or a binding would use it.
// The library is tiny_bvh_c.cpp, compiled once as C++17 and linked in: a C program compiles it with a C++ compiler
// and links it from C, as tests/test_tiny_bvh_c.c shows. The window code (fenster) needs C++, so this file is C++
// too; it does not include tiny_bvh.h. Build from examples_new/ (from the repository root: tiny_bvh_c.cpp instead of
// ../tiny_bvh_c.cpp) using:
// Windows: cl /O2 /EHsc /std:c++17 /I. /I.. minimal_render_capi.cpp ../tiny_bvh_c.cpp user32.lib gdi32.lib
// Linux:   g++ -O2 -std=c++17 -pthread -I. -I.. minimal_render_capi.cpp ../tiny_bvh_c.cpp -o minimal_render_capi -lX11
// Apple:   clang++ -O2 -std=c++17 -I. -I.. minimal_render_capi.cpp ../tiny_bvh_c.cpp -o minimal_render_capi -framework Cocoa

#define FENSTER_APP_IMPLEMENTATION // fenster opens the window and calls Init, Tick and Shutdown.
#define SCRWIDTH 800
#define SCRHEIGHT 600
#include "external/fenster.h" // Header-only, cross-platform graphics.
#include "tiny_bvh_c.h" // The C API. No TINYBVH_IMPLEMENTATION here: TinyBVH itself is in tiny_bvh_c.cpp.
#include <atomic> // atomic, for an error code that any thread may set
#include <cmath> // sqrtf, cosf, floorf, fminf, fmaxf
#include <cstdio> // printf, snprintf
#include <cstdlib> // exit
#include <fstream> // ifstream, to load the mesh
#include <string> // string, to try ../ when a file is not in ./
#include <thread> // thread, to use all CPU cores
#include <vector> // vector, for the mesh data and the threads

// The C API has no vector types: the example brings its own, with just the operations it needs.
struct float2 { float x, y; };
struct float3 { float x, y, z; };
static float2 operator+( float2 a, float2 b ) { return { a.x + b.x, a.y + b.y }; }
static float2 operator*( float s, float2 a ) { return { s * a.x, s * a.y }; }
static float3 operator+( float3 a, float3 b ) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
static float3 operator-( float3 a, float3 b ) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
static float3 operator*( float s, float3 a ) { return { s * a.x, s * a.y, s * a.z }; }
static float3 operator*( float3 a, float3 b ) { return { a.x * b.x, a.y * b.y, a.z * b.z }; }
static float Dot( float3 a, float3 b ) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static float3 Cross( float3 a, float3 b )
{
	return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x };
}
static float3 Normalize( float3 a ) { return (1 / sqrtf( Dot( a, a ) )) * a; }

// The mesh, as written by tools/obj2blob. Geometry: three vertices per triangle, the input for the BVH: four floats
// each, as the C API wants them; the fourth holds the triangle's material index, which TinyBVH ignores. Shading data,
// per triangle vertex: texture coordinates and normals.
struct alignas( 16 ) Vertex { float x, y, z; uint32_t material; }; // the C API wants vertices 16-byte aligned
struct BlobMaterial { uint32_t color; int32_t texture; uint32_t flags; float opacity; };
struct BlobTexture { uint32_t width, height, firstTexel, pad; };
static std::vector<Vertex> verts;
static std::vector<float2> uvs;
static std::vector<float3> normals;
static std::vector<BlobMaterial> materials;
static std::vector<BlobTexture> textures;
static std::vector<uint32_t> texels; // all texture pixels, 0xAARRGGBB, top row first
static tbvh_bvh* bvh = 0; // an opaque handle; the layout is chosen when it is created
static std::atomic<int> rayError( 0 ); // a tbvh_result, set by a thread when tbvh_intersect fails
// The camera, fixed: the eye, its unit axes, and three corners of the screen. The direction towards the light.
static float3 eye = { 0, -0.02f, 0.34f }, right, up, view, topLeft, topRight, bottomLeft, toLight;

// Helpers: load a .blob (version 2, with normals: obj2blob -normals) from ./, ../ or ../../; stop with the C API's
// description of a failure; unpack a 0xRRGGBB colour to 0..1, and pack it again; print text with a 5x5 font ('+' to
// 'Z'), scaled by s.
static bool LoadBlob( const char* file )
{
	std::ifstream s( file, std::ios::binary );
	if (!s) s.open( std::string( "../" ) + file, std::ios::binary );
	if (!s) s.open( std::string( "../../" ) + file, std::ios::binary );
	uint32_t hdr[6]; // magic "TBLB", version, triangle count, material count, texture count, texel count
	if (!s.read( (char*)hdr, sizeof( hdr ) ) || hdr[0] != 0x424c4254 || hdr[1] != 2) return false;
	verts.resize( hdr[2] * 3 ), uvs.resize( hdr[2] * 3 ), normals.resize( hdr[2] * 3 );
	materials.resize( hdr[3] ), textures.resize( hdr[4] ), texels.resize( hdr[5] );
	s.read( (char*)verts.data(), verts.size() * 16 ), s.read( (char*)uvs.data(), uvs.size() * 8 );
	s.read( (char*)normals.data(), normals.size() * 12 );
	s.read( (char*)materials.data(), materials.size() * 16 ), s.read( (char*)textures.data(), textures.size() * 16 );
	s.read( (char*)texels.data(), texels.size() * 4 );
	return true;
}
static void Check( tbvh_result r, const char* call )
{
	if (r != TBVH_SUCCESS) printf( "%s: %s\n", call, tbvh_get_last_error() ), exit( 1 );
}
static float3 Unpack( uint32_t c )
{
	return (1 / 255.0f) * float3{ (float)((c >> 16) & 255), (float)((c >> 8) & 255), (float)(c & 255) };
}
static uint32_t Pack( float3 c )
{
	int r = (int)fminf( c.x * 255, 255.0f ), g = (int)fminf( c.y * 255, 255.0f ), b = (int)fminf( c.z * 255, 255.0f );
	return (r << 16) + (g << 8) + b;
}
static void Print( uint32_t* buf, int w, int x, int y, const char* t, uint32_t c, int s = 2 )
{
	const char* f = "@DND@@@@DH@@N@@@@@@DABDHPNSUYNDLDDN^ANP_^ANA^RR_BB_P^A^NP^QN_BDHHNQNQNNQOAN@D@D@@@@@@@@@@@@@@@@@"
		"@@@@@@@@@@@@@@NQ_QQ^Q^Q^OPPPO^QQQ^_P^P__P^PPOPWQNQQ_QQNDDDNGBBRLRTXTRPPPP_Q[UQQQYUSQNQQQN^Q^PPNQ"
		"URM^Q^RQOPNA^_DDDDQQQQNQQQJDQQU[QQJDJQQJDDD_BDH_";
	for (; *t; t++, x += 6 * s) if (*t > 32) for (int v = 0; v < 5 * s; v++) for (int u = 0; u < 5 * s; u++)
		if (f[(*t - 43) * 5 + v / s] >> (4 - u / s) & 1) buf[x + u + (y + v) * w] = c;
}

void Init()
{
	// Check once that this header matches the library: the structs cross the API as they are.
	if (!tbvh_abi_ok()) printf( "tiny_bvh_c.h does not match the library\n" ), exit( 1 );
	// Load the mesh and build the BVH over its triangles. The BVH does not copy the vertices: keep them alive.
	if (!LoadBlob( "testdata/head.blob" ))
	{
		printf( "testdata/head.blob: not found, or not a version 2 blob; rebuild it with obj2blob -normals\n" );
		exit( 1 );
	}
	// Or e.g. TBVH_LAYOUT_BVH4_CPU: faster rays (with AVX2, when tiny_bvh_c.cpp is compiled with it), slower builds.
	Check( tbvh_create( TBVH_LAYOUT_BVH, 0, &bvh ), "tbvh_create" );
	tbvh_geometry geometry = {}; // no indices: triangle i is vertices 3i .. 3i + 2
	geometry.vertices = &verts[0].x, geometry.vertex_count = (uint32_t)verts.size();
	geometry.vertex_stride = sizeof( Vertex ); // bytes from vertex to vertex: 16
	Check( tbvh_build( bvh, &geometry, TBVH_QUALITY_DEFAULT ), "tbvh_build" );
	// Aim the camera at the middle of the head: the screen corners, one unit in front of the eye.
	view = Normalize( float3{ 0, -0.08f, -0.06f } - eye );
	right = Normalize( Cross( view, float3{ 0, 1, 0 } ) );
	up = Cross( right, view );
	float3 center = eye + view, screenUp = ((float)SCRHEIGHT / SCRWIDTH) * up; // the screen is 4:3
	topLeft = center - right + screenUp, topRight = center + right + screenUp, bottomLeft = center - right - screenUp;
}

// The surface colour at a hit: the triangle's material colour, times its texture at the hit point if it has one.
// first: the hit triangle's first vertex; u, v: the barycentric coordinates of the hit in that triangle.
static float3 Albedo( const uint32_t first, const float u, const float v )
{
	const BlobMaterial& material = materials[verts[first].material];
	if (material.texture < 0) return Unpack( material.color );
	// Interpolate the texture coordinates of the three vertices at the hit point, then wrap them to 0..1.
	float2 uv = (1 - u - v) * uvs[first] + u * uvs[first + 1] + v * uvs[first + 2];
	uv = float2{ uv.x - floorf( uv.x ), uv.y - floorf( uv.y ) };
	// Fetch the nearest texel. Row 0 is the top of the image, but v = 0 is its bottom.
	const BlobTexture& texture = textures[material.texture];
	const uint32_t x = (uint32_t)fminf( uv.x * texture.width, texture.width - 1.0f );
	const uint32_t y = (uint32_t)fminf( (1 - uv.y) * texture.height, texture.height - 1.0f );
	return Unpack( material.color ) * Unpack( texels[texture.firstTexel + x + y * texture.width] );
}

// The colour of a pixel that sees a hit: the surface colour, lit by the light. The normal at the hit point is the
// interpolation of the triangle's three vertex normals, for smooth lighting across the triangles.
// The BVH only knows the geometry; ray.hit.prim finds the shading data of the triangle that was hit.
static uint32_t Shade( const tbvh_ray& ray )
{
	const uint32_t first = ray.hit.prim * 3; // the hit triangle's first vertex
	const float u = ray.hit.u, v = ray.hit.v; // barycentric coordinates of the hit in its triangle
	float3 N = Normalize( (1 - u - v) * normals[first] + u * normals[first + 1] + v * normals[first + 2] );
	return Pack( fmaxf( 0.0f, Dot( N, toLight ) ) * Albedo( first, u, v ) );
}

// Render every step-th line of the screen, starting at line first. Each thread renders its own lines.
static void RenderLines( uint32_t* buf, int first, int step )
{
	for (int y = first; y < SCRHEIGHT; y += step) for (int x = 0; x < SCRWIDTH; x++)
	{
		float u = (x + 0.5f) / SCRWIDTH, v = (y + 0.5f) / SCRHEIGHT; // the center of the pixel
		float3 D = Normalize( topLeft + u * (topRight - topLeft) + v * (bottomLeft - topLeft) - eye );
		tbvh_ray ray; // tbvh_ray_init also sets the reciprocal direction, which traversal reads
		tbvh_ray_init( &ray, eye.x, eye.y, eye.z, D.x, D.y, D.z, TBVH_FAR );
		// Many threads may traverse one handle at once. The result: the traversal cost, or a negated tbvh_result.
		const int32_t cost = tbvh_intersect( bvh, &ray );
		if (cost < 0) rayError = -cost;
		buf[x + y * SCRWIDTH] = ray.hit.t < TBVH_FAR ? Shade( ray ) : 0; // a hit, or the black background
	}
}

void Tick( float deltaTime, fenster&, uint32_t* buf ) // deltaTime: seconds since the previous frame
{
	// One directional light, from above the camera, swinging from right to left and back in about 12 seconds.
	static float time = 0;
	time += deltaTime;
	toLight = Normalize( cosf( 0.5f * time ) * right + 0.5f * up - view );
	// One thread per CPU core; each renders every n-th line. Wait for all of them before the frame is shown.
	// Starting new threads every frame is simple, but not the fastest: a real renderer keeps them running.
	static const int cores = (int)std::thread::hardware_concurrency(), threadCount = cores > 0 ? cores : 1; // 0: unknown
	std::vector<std::thread> threads;
	for (int i = 0; i < threadCount; i++) threads.emplace_back( RenderLines, buf, i, threadCount );
	for (std::thread& thread : threads) thread.join();
	if (rayError) printf( "tbvh_intersect: %s\n", tbvh_result_string( (tbvh_result)rayError.load() ) ), exit( 1 );
	// The frame rate in the top-right corner, in 15x15 pixel digits, averaged a little so it is readable.
	static float fps = 0;
	if (deltaTime > 0) fps = 0.95f * fps + 0.05f / deltaTime;
	char text[16];
	const int length = snprintf( text, sizeof( text ), "%.0f FPS", fps );
	Print( buf, SCRWIDTH, SCRWIDTH - 10 - (length * 18 - 3), 10, text, 0xffffff, 3 );
}

void Shutdown() { tbvh_destroy( bvh ); } // frees the BVH; the mesh vectors free themselves
