// A minimal renderer with TinyBVH: one BVH over the triangles of a textured mesh, one ray per pixel, and the shading
// data of the triangle that the ray hits (texture coordinates, smooth normals, a material), stored apart from the
// geometry. All CPU cores trace rays at the same time, so a frame takes only milliseconds. Build using:
// Windows: cl /O2 /EHsc /std:c++17 /I. /I.. minimal_render.cpp user32.lib gdi32.lib
// Linux:   g++ -O2 -std=c++17 -pthread -I. -I.. minimal_render.cpp -o minimal_render -lX11
// Apple:   clang++ -O2 -std=c++17 -I. -I.. minimal_render.cpp -o minimal_render -framework Cocoa

#define FENSTER_APP_IMPLEMENTATION // fenster opens the window and calls Init, Tick and Shutdown.
#define SCRWIDTH 800
#define SCRHEIGHT 600
#include "external/fenster.h" // Header-only, cross-platform graphics.
#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"
#include <cmath> // cosf, floorf
#include <cstdio> // printf, snprintf
#include <fstream> // ifstream, to load the mesh
#include <string> // string, to try ../ when a file is not in ./
#include <thread> // thread, to use all CPU cores
#include <vector> // vector, for the mesh data and the threads

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

// The mesh, as written by tools/obj2blob. Geometry: three vertices per triangle, the input for the BVH; w holds the
// triangle's material index. Shading data, per triangle vertex: texture coordinates and normals.
struct BlobMaterial { uint32_t color; int32_t texture; uint32_t flags; float opacity; };
struct BlobTexture { uint32_t width, height, firstTexel, pad; };
static std::vector<bvhvec4> verts;
static std::vector<bvhvec2> uvs;
static std::vector<bvhvec3> normals;
static std::vector<BlobMaterial> materials;
static std::vector<BlobTexture> textures;
static std::vector<uint32_t> texels; // all texture pixels, 0xAARRGGBB, top row first
static BVH bvh; // Or e.g. BVH4_CPU: Faster rays, but slower builds.
// The camera, fixed: the eye, its unit axes, and three corners of the screen. The direction towards the light.
static bvhvec3 eye( 0, -0.02f, 0.34f ), right, up, view, topLeft, topRight, bottomLeft, toLight;

// Helpers: load a .blob (version 2, with normals: obj2blob -normals) from ./ or ../; unpack a 0xRRGGBB colour to
// 0..1, and pack it again; print text with a 5x5 font ('+' to 'Z'), scaled by s.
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
static bvhvec3 Unpack( uint32_t c )
{
	return bvhvec3( (float)((c >> 16) & 255), (float)((c >> 8) & 255), (float)(c & 255) ) * (1 / 255.0f);
}
static uint32_t Pack( bvhvec3 c )
{
	c *= 255;
	int r = (int)tinybvh_min( c.x, 255.0f ), g = (int)tinybvh_min( c.y, 255.0f ), b = (int)tinybvh_min( c.z, 255.0f );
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
	// Load the mesh and build the BVH over its triangles. The BVH does not copy the vertices: keep them alive.
	if (!LoadBlob( "testdata/head.blob" ))
	{
		printf( "testdata/head.blob: not found, or not a version 2 blob; rebuild it with obj2blob -normals\n" );
		exit( 1 );
	}
	bvh.Build( verts.data(), (uint32_t)verts.size() / 3 );
	// Aim the camera at the middle of the head: the screen corners, one unit in front of the eye.
	view = tinybvh_normalize( bvhvec3( 0, -0.08f, -0.06f ) - eye );
	right = tinybvh_normalize( tinybvh_cross( bvhvec3( 0, 1, 0 ), view ) );
	up = tinybvh_cross( view, right );
	bvhvec3 center = eye + view, screenUp = ((float)SCRHEIGHT / SCRWIDTH) * up; // the screen is 4:3
	topLeft = center - right + screenUp, topRight = center + right + screenUp, bottomLeft = center - right - screenUp;
}

// The surface colour at a hit: the triangle's material colour, times its texture at the hit point if it has one.
// first: the hit triangle's first vertex; u, v: the barycentric coordinates of the hit in that triangle.
static bvhvec3 Albedo( const uint32_t first, const float u, const float v )
{
	const BlobMaterial& material = materials[tinybvh_as_uint( verts[first].w )];
	if (material.texture < 0) return Unpack( material.color );
	// Interpolate the texture coordinates of the three vertices at the hit point, then wrap them to 0..1.
	bvhvec2 uv = (1 - u - v) * uvs[first] + u * uvs[first + 1] + v * uvs[first + 2];
	uv = bvhvec2( uv.x - floorf( uv.x ), uv.y - floorf( uv.y ) );
	// Fetch the nearest texel. Row 0 is the top of the image, but v = 0 is its bottom.
	const BlobTexture& texture = textures[material.texture];
	const uint32_t x = tinybvh_min( (uint32_t)(uv.x * texture.width), texture.width - 1 );
	const uint32_t y = tinybvh_min( (uint32_t)((1 - uv.y) * texture.height), texture.height - 1 );
	return Unpack( material.color ) * Unpack( texels[texture.firstTexel + x + y * texture.width] );
}

// The colour of a pixel that sees a hit: the surface colour, lit by the light. The normal at the hit point is the
// interpolation of the triangle's three vertex normals, for smooth lighting across the triangles.
// The BVH only knows the geometry; ray.hit.prim finds the shading data of the triangle that was hit.
static uint32_t Shade( const Ray& ray )
{
	const uint32_t first = ray.hit.prim * 3; // the hit triangle's first vertex
	const float u = ray.hit.u, v = ray.hit.v; // barycentric coordinates of the hit in its triangle
	bvhvec3 N = tinybvh_normalize( (1 - u - v) * normals[first] + u * normals[first + 1] + v * normals[first + 2] );
	return Pack( Albedo( first, u, v ) * tinybvh_max( 0.0f, tinybvh_dot( N, toLight ) ) );
}

// Render every step-th line of the screen, starting at line first. Each thread renders its own lines.
static void RenderLines( uint32_t* buf, int first, int step )
{
	for (int y = first; y < SCRHEIGHT; y += step) for (int x = 0; x < SCRWIDTH; x++)
	{
		float u = (x + 0.5f) / SCRWIDTH, v = (y + 0.5f) / SCRHEIGHT; // the center of the pixel
		bvhvec3 pixel = topLeft + u * (topRight - topLeft) + v * (bottomLeft - topLeft);
		Ray ray( eye, tinybvh_normalize( pixel - eye ) );
		bvh.Intersect( ray ); // Intersect only reads the BVH, so many threads can use it at once.
		buf[x + y * SCRWIDTH] = ray.hit.t < BVH_FAR ? Shade( ray ) : 0; // a hit, or the black background
	}
}

void Tick( float deltaTime, fenster&, uint32_t* buf ) // deltaTime: seconds since the previous frame
{
	// One directional light, from above the camera, swinging from right to left and back in about 12 seconds.
	static float time = 0;
	time += deltaTime;
	toLight = tinybvh_normalize( cosf( 0.5f * time ) * right + 0.5f * up - view );
	// One thread per CPU core; each renders every n-th line. Wait for all of them before the frame is shown.
	// Starting new threads every frame is simple, but not the fastest: a real renderer keeps them running.
	static const int threadCount = tinybvh_max( 1, (int)std::thread::hardware_concurrency() );
	std::vector<std::thread> threads;
	for (int i = 0; i < threadCount; i++) threads.emplace_back( RenderLines, buf, i, threadCount );
	for (std::thread& thread : threads) thread.join();
	// The frame rate in the top-right corner, in 15x15 pixel digits, averaged a little so it is readable.
	static float fps = 0;
	if (deltaTime > 0) fps = 0.95f * fps + 0.05f / deltaTime;
	char text[16];
	const int length = snprintf( text, sizeof( text ), "%.0f FPS", fps );
	Print( buf, SCRWIDTH, SCRWIDTH - 10 - (length * 18 - 3), 10, text, 0xffffff, 3 );
}

void Shutdown() {}
