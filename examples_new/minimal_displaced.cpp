// Displacement mapping with TinyBVH: BVH_Displaced takes a textured mesh and a height map.
// Here: a sphere of 3072 triangles, made from a cube, with a sci-fi panel (a colour texture and a
// height map) on each of the six faces, shown four times: top left, textured only; top right, displaced
// from the flat base triangles; bottom left, displaced from a curved base (curvedBase); bottom right, the
// same untextured, so the geometry shows. Sphere 1 is a BVH_Displaced too, with heightScale 0: the base
// mesh, traced by the same code. Build using:
// Windows: cl /O2 /EHsc /std:c++17 /I. /I.. minimal_displaced.cpp user32.lib gdi32.lib
// Linux:   g++ -O2 -std=c++17 -pthread -I. -I.. minimal_displaced.cpp -o minimal_displaced -lX11
// Apple:   clang++ -O2 -std=c++17 -I. -I.. minimal_displaced.cpp -o minimal_displaced -framework Cocoa

#define FENSTER_APP_IMPLEMENTATION // fenster opens the window and calls Init, Tick and Shutdown.
#define SCRWIDTH 800
#define SCRHEIGHT 600
#include "external/fenster.h" // Header-only, cross-platform graphics.
#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"
#define STB_IMAGE_IMPLEMENTATION // stb_image loads the PNG images.
#include "external/stb_image.h"
#include <cmath> // sinf, cosf, atanf, powf, floorf, sqrtf
#include <cstdio> // printf
#include <cstdlib> // exit
#include <string> // string, to try ../ when a file is not in ./
#include <vector> // vector, for the mesh and the images

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

// The input of BVH_Displaced: a textured, indexed mesh with normals and texture coordinates.
static std::vector<bvhvec4> positions;
static std::vector<bvhvec3> normals;
static std::vector<bvhvec2> uvs;
static std::vector<uint32_t> indices, texels; // three indices per triangle; texels: 0xRRGGBB, top row first
static std::vector<float> heights; // 0..1, bottom row first
static int textureWidth, textureHeight, mapWidth, mapHeight;
static BVH_Displaced spheres[3]; // height 0 (the base mesh), displaced flat, displaced curved
static bvhvec3 eye, right, up, view, topLeft, topRight, bottomLeft;

// A sphere of radius 1, starting from a cube, recursively subdivided.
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
	// The edge midpoints, on the sphere. Two faces that share an edge compute the same points: p + q == q + p.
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
		const bvhvec3 c00 = tinybvh_normalize( n - a - b ), c10 = tinybvh_normalize( n + a - b ); // the face's corners
		const bvhvec3 c01 = tinybvh_normalize( n - a + b ), c11 = tinybvh_normalize( n + a + b );
		Split( f, c00, c10, c11, SPLITS ), Split( f, c00, c11, c01, SPLITS );
	}
}

// Load the mesh and the images. To use other data, replace this function: fill positions, normals, uvs, indices, the
// colour texture and the height map (power-of-two sizes only).
static bool LoadData( const char* colorFile, const char* heightFile )
{
	MakeSphere();
	int n;
	std::string prefix;
	unsigned char* color = 0, * height = 0;
	for (const char* p : { "", "../", "../../" }) if (!color) // try ./, ../ and ../../
		prefix = p, color = stbi_load( (prefix + colorFile).c_str(), &textureWidth, &textureHeight, &n, 3 );
	if (color) height = stbi_load( (prefix + heightFile).c_str(), &mapWidth, &mapHeight, &n, 1 ); // grey: 1 channel
	if (!color || !height) return false;
	for (int i = 0; i < textureWidth * textureHeight; i++)
		texels.push_back( (color[i * 3] << 16) + (color[i * 3 + 1] << 8) + color[i * 3 + 2] );
	// BVH_Displaced wants row 0 of the height map at v = 0, the bottom of the image.
	for (int y = mapHeight - 1; y >= 0; y--) for (int x = 0; x < mapWidth; x++)
		heights.push_back( height[x + y * mapWidth] / 255.0f );
	stbi_image_free( color ), stbi_image_free( height );
	return true;
}

void Init()
{
	if (!LoadData( "testdata/displacement/panel_color.png", "testdata/displacement/panel_height.png" ))
	{
		printf( "testdata/displacement/panel_color.png or panel_height.png: not found\n" );
		exit( 1 );
	}
	// Spheres 2 and 3: each base triangle is split into 4^6 = 4096 micro-triangles, about 2 texels each; heights move
	// the surface along the vertex normals. Sphere 3 adds curvedBase: displaced from a smooth surface through the
	// vertices, not from the flat triangles. Sphere 1: heightScale 0 keeps the micro-triangles in the base triangles,
	// so level 1 (4 per triangle) is enough.
	for (int i = 0; i < 3; i++)
	{
		BVH_Displaced& bvh = spheres[i];
		bvh.displacementSettings.level = i == 0 ? 1 : 6;
		bvh.displacementSettings.heightScale = i == 0 ? 0 : 0.03f; // the sphere has radius 1
		bvh.displacementSettings.curvedBase = i == 2;
		bvh.Build( positions.data(), normals.data(), uvs.data(), (uint32_t)positions.size(), indices.data(),
			(uint32_t)indices.size() / 3, heights.data(), mapWidth, mapHeight );
		printf( "sphere %d: %u triangles, level %u, %.1f MB\n", i + 1, bvh.triCount, bvh.Level(), bvh.Bytes() / 1e6 );
	}
	// The camera, fixed, a little above the equator, looking at the centre: the screen corners, one unit in front.
	// The eye's distance makes the sphere (radius 1) 1.1 times as tall as its quarter, so it just reaches past the
	// edges: seen from distance d it spans tan = 1 / sqrt( d^2 - 1 ) above the centre, the quarter 3/4 (its shape).
	const float h = 1.1f * SCRHEIGHT / SCRWIDTH;
	eye = sqrtf( 1 + 1 / (h * h) ) * tinybvh_normalize( bvhvec3( 0, 0.6f, 2.2f ) );
	view = tinybvh_normalize( bvhvec3( 0, 0, 0 ) - eye );
	right = tinybvh_normalize( tinybvh_cross( view, bvhvec3( 0, 1, 0 ) ) ); // right-handed: right = view x up
	up = tinybvh_cross( right, view );
	const bvhvec3 center = eye + view, screenUp = ((float)SCRHEIGHT / SCRWIDTH) * up; // each quarter is 4:3 too
	topLeft = center - right + screenUp, topRight = center + right + screenUp, bottomLeft = center - right - screenUp;
}

// The colour texture at the hit: interpolate the texture coordinates of the base triangle that was hit.
// hit.prim is the base triangle; hit.u and hit.v are the barycentric coordinates of the hit on it.
static bvhvec3 Albedo( const Ray& ray )
{
	const uint32_t* tri = &indices[ray.hit.prim * 3];
	const float u = ray.hit.u, v = ray.hit.v;
	bvhvec2 uv = (1 - u - v) * uvs[tri[0]] + u * uvs[tri[1]] + v * uvs[tri[2]];
	uv = bvhvec2( uv.x - floorf( uv.x ), uv.y - floorf( uv.y ) );
	const int x = tinybvh_min( (int)(uv.x * textureWidth), textureWidth - 1 );
	const int y = tinybvh_min( (int)((1 - uv.y) * textureHeight), textureHeight - 1 ); // row 0: the top
	const uint32_t c = texels[x + y * textureWidth];
	return bvhvec3( (float)((c >> 16) & 255), (float)((c >> 8) & 255), (float)(c & 255) ) * (1 / 255.0f);
}

// The ball spins around the y axis. Instead of turning the ball, which would mean a new BVH every frame, turn the
// rays and the light the other way: into the ball's own space. c, s: cosine and sine of minus the spin angle.
static bvhvec3 Turn( const bvhvec3 p, const float c, const float s )
{
	return bvhvec3( c * p.x + s * p.z, p.y, c * p.z - s * p.x );
}

// Render every step-th line of the screen, starting at line first. Each job renders its own lines.
// toLight is in the ball's space already. Each quarter of the screen is a full view of one sphere.
static void RenderLines( uint32_t* buf, const bvhvec3 toLight, const float c, const float s, int first, int step )
{
	const int w = SCRWIDTH / 2, h = SCRHEIGHT / 2; // the size of a quarter
	for (int y = first; y < SCRHEIGHT; y += step) for (int x = 0; x < SCRWIDTH; x++)
	{
		const int quarter = (x >= w ? 1 : 0) + (y >= h ? 2 : 0); // 0 1 on top, 2 3 below
		const BVH_Displaced& bvh = spheres[quarter < 3 ? quarter : 2]; // 4 is 3 again, untextured
		const float u = (x % w + 0.5f) / w, v = (y % h + 0.5f) / h; // the center of the pixel, in its quarter
		const bvhvec3 pixel = topLeft + u * (topRight - topLeft) + v * (bottomLeft - topLeft);
		Ray ray( Turn( eye, c, s ), Turn( tinybvh_normalize( pixel - eye ), c, s ) );
		bvh.Intersect( ray ); // Intersect and IsOccluded only read the BVH, so many threads can use it at once.
		if (ray.hit.t == BVH_FAR) { buf[x + y * SCRWIDTH] = 0; continue; } // the black background
		// Light: the normal of the micro-triangle that was hit, and a shadow ray from the hit towards the light.
		const bvhvec3 N = bvh.GetNormal( ray ), hit = ray.O + ray.hit.t * ray.D;
		// The displaced surface follows the flat base triangles, which shows them on a coarse mesh. For smooth light,
		// GetShadingNormal tilts that normal by the interpolated vertex normal minus the base triangle's normal.
		const bvhvec3 Ns = bvh.GetShadingNormal( ray );
		float light = tinybvh_max( 0.0f, tinybvh_dot( Ns, toLight ) ), highlight = 0;
		// The shadow ray with its primary ray: from that hit, it skips the surface right around its start.
		if (light > 0 && bvh.IsOccluded( Ray( hit + 0.0001f * N, toLight ), ray )) light = 0;
		// Blinn-Phong highlights: bright where the normal is close to halfway between the light and the eye.
		const bvhvec3 halfway = tinybvh_normalize( toLight - ray.D );
		if (light > 0) highlight = powf( tinybvh_max( 0.0f, tinybvh_dot( Ns, halfway ) ), 60 );
		const float white = 0.8f * highlight;
		const bvhvec3 albedo = quarter < 3 ? Albedo( ray ) : bvhvec3( 1, 1, 1 );
		const bvhvec3 color = (albedo * (0.3f + light) + bvhvec3( white, white, white )) * 255;
		buf[x + y * SCRWIDTH] = ((int)tinybvh_min( color.x, 255.0f ) << 16)
			+ ((int)tinybvh_min( color.y, 255.0f ) << 8) + (int)tinybvh_min( color.z, 255.0f );
	}
}

void Tick( float deltaTime, fenster&, uint32_t* buf ) // deltaTime: seconds since the previous frame
{
	// The ball turns once in 20 seconds. The camera and the light stay where they are (see Init).
	static float time = 0;
	time += deltaTime;
	const float angle = time * 6.2831853f / 20, c = cosf( -angle ), s = sinf( -angle );
	const bvhvec3 toLight = Turn( tinybvh_normalize( up - right - view ), c, s ); // from the upper left
	// tinybvh_parallel_for runs a job for i = 0..63, on TinyBVH's thread pool if built with threads, otherwise serially;
	// job i renders every 64th line.
	tinybvh_parallel_for( spheres[0].context, 64, [=]( uint32_t i ) { RenderLines( buf, toLight, c, s, (int)i, 64 ); } );
	// A black cross, 2 pixels wide, between the four images.
	for (int i = 0; i < SCRWIDTH; i++) buf[i + (SCRHEIGHT / 2 - 1) * SCRWIDTH] = buf[i + SCRHEIGHT / 2 * SCRWIDTH] = 0;
	for (int i = 0; i < SCRHEIGHT; i++) buf[SCRWIDTH / 2 - 1 + i * SCRWIDTH] = buf[SCRWIDTH / 2 + i * SCRWIDTH] = 0;
}

void Shutdown() {}
