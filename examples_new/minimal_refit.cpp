// Refitting a BVH for a deforming mesh: the Stanford dragon twists around its longest axis, the head one way and the
// tail the other, and untwists again. The triangles move but stay the same triangles, so the BVH keeps its tree and
// Refit only updates the boxes. With these build lines (no AVX2) that is much faster than a new Build; an AVX2 build
// on many cores can build this mesh as fast as one thread refits it. White triangles, ambient occlusion with 4 rays
// per pixel, on all CPU cores. Build using:
// Windows: cl /O2 /EHsc /std:c++17 /I. /I.. minimal_refit.cpp user32.lib gdi32.lib
// Linux:   g++ -O2 -std=c++17 -pthread -I. -I.. minimal_refit.cpp -o minimal_refit -lX11
// Apple:   clang++ -O2 -std=c++17 -I. -I.. minimal_refit.cpp -o minimal_refit -framework Cocoa

#define FENSTER_APP_IMPLEMENTATION // fenster opens the window and calls Init, Tick and Shutdown.
#define SCRWIDTH 800
#define SCRHEIGHT 600
#include "external/fenster.h" // Header-only, cross-platform graphics.
#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#define NORMALIZE_RAY_DIR // The Ray constructor normalizes the direction: AO rays have a length of 2 units.
#include "tiny_bvh.h"
#include <cmath> // sinf, cosf
#include <cstdio> // printf
#include <cstdlib> // exit
#include <fstream> // ifstream, to load the dragon
#include <string> // string, to try ../ when a file is not in ./
#include <vector> // vector, for the triangles

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

// The dragon as loaded, and the twisted copy that the BVH is built over and refitted to: three vertices per triangle.
// The BVH points into verts, which is rewritten every frame: keep it alive.
static std::vector<bvhvec4> dragon, verts;
static BVH bvh; // BVH4_CPU and BVH8_CPU can Refit too, but they convert the whole tree again after each refit.
// The twist: around the line through center along z, the dragon's longest axis; halfLength: center to either end.
static bvhvec3 center;
static float halfLength;
// The camera, fixed: the eye and three corners of the screen.
static bvhvec3 eye, topLeft, topRight, bottomLeft;
// 16 fixed directions for ambient occlusion, around the z axis; they are turned to each hit's normal.
static const bvhvec3 aoDirections[16] = {
	{ 0.35f, 0.00f, 0.94f }, { 0.00f, 0.35f, 0.94f }, { -0.35f, 0.00f, 0.94f }, { 0.00f, -0.35f, 0.94f },
	{ 0.57f, 0.23f, 0.79f }, { -0.23f, 0.57f, 0.79f }, { -0.57f, -0.23f, 0.79f }, { 0.23f, -0.57f, 0.79f },
	{ 0.56f, 0.56f, 0.61f }, { -0.56f, 0.56f, 0.61f }, { -0.56f, -0.56f, 0.61f }, { 0.56f, -0.56f, 0.61f },
	{ 0.36f, 0.86f, 0.35f }, { -0.86f, 0.36f, 0.35f }, { -0.36f, -0.86f, 0.35f }, { 0.86f, -0.36f, 0.35f } };

// Helpers: load a .bin triangle soup from ./, ../ or ../../.
static std::vector<bvhvec4> Load( const char* file )
{
	std::ifstream s( file, std::ios::binary );
	if (!s) s.open( std::string( "../" ) + file, std::ios::binary );
	if (!s) s.open( std::string( "../../" ) + file, std::ios::binary );
	uint32_t n = 0;
	s.read( (char*)&n, 4 );
	std::vector<bvhvec4> v( n * 3 );
	s.read( (char*)v.data(), n * 48 );
	return v;
}

void Init()
{
	// Load the dragon and find its bounds: z is its longest axis.
	dragon = Load( "testdata/dragon.bin" ), verts = dragon;
	if (dragon.empty()) printf( "testdata/dragon.bin not found\n" ), exit( 1 );
	bvhvec3 lo( 1e30f ), hi( -1e30f );
	for (const bvhvec4& v : dragon) lo = tinybvh_min( lo, bvhvec3( v ) ), hi = tinybvh_max( hi, bvhvec3( v ) );
	center = 0.5f * (lo + hi), halfLength = 0.5f * (hi.z - lo.z);
	// Build the BVH once. Refit keeps this tree, so it must be one that Refit accepts: not BuildHQ (spatial splits).
	bvh.Build( verts.data(), (uint32_t)verts.size() / 3 );
	// Aim the camera at the dragon's side: the screen corners, one unit in front of the eye.
	eye = center + bvhvec3( 8, 1.5f, 0 );
	const bvhvec3 view = tinybvh_normalize( center - eye );
	const bvhvec3 right = tinybvh_normalize( tinybvh_cross( view, bvhvec3( 0, 1, 0 ) ) );
	const bvhvec3 up = tinybvh_cross( right, view );
	bvhvec3 middle = eye + view, screenUp = ((float)SCRHEIGHT / SCRWIDTH) * up; // the screen is 4:3
	topLeft = middle - right + screenUp, topRight = middle + right + screenUp, bottomLeft = middle - right - screenUp;
}

// Twist every step-th triangle, starting at triangle first, from the original dragon.
static void Twist( int first, int step, float intensity )
{
	for (size_t i = first * 3; i < dragon.size(); i += step * 3) for (size_t j = i; j < i + 3; j++)
	{
		const bvhvec4& v = dragon[j];
		const float angle = intensity * 0.8726646f * (center.z - v.z) / halfLength; // 0.8726646 radians: 50 degrees
		const float c = cosf( angle ), s = sinf( angle ), x = v.x - center.x, y = v.y - center.y;
		verts[j] = bvhvec4( center.x + c * x - s * y, center.y + s * x + c * y, v.z, v.w );
	}
}

// Ambient occlusion at a hit, with 16 fixed directions per 2x2 pixels.
static float AmbientOcclusion( const Ray& ray, int block )
{
	const bvhvec4* v = &verts[ray.hit.prim * 3];
	bvhvec3 N = tinybvh_normalize( tinybvh_cross( bvhvec3( v[1] ) - bvhvec3( v[0] ), bvhvec3( v[2] ) - bvhvec3( v[0] ) ) );
	if (tinybvh_dot( N, ray.D ) > 0) N = -N; // the side of the triangle that the ray sees
	const bvhvec3 I = ray.O + ray.hit.t * ray.D + 1e-4f * N; // a bit off the surface, so it does not occlude itself
	// Bring the directions into the tangent frame around N.
	const float s = N.z >= 0 ? 1.0f : -1.0f, a = -1 / (s + N.z), b = N.x * N.y * a;
	const bvhvec3 T( 1 + s * N.x * N.x * a, s * b, -s * N.x ), B( b, s + N.y * N.y * a, -N.y );
	int open = 0;
	for (int ring = 0; ring < 4; ring++)
	{
		const bvhvec3& d = aoDirections[ring * 4 + ((block + ring) & 3)];
		if (!bvh.IsOccluded( Ray( I, d.x * T + d.y * B + d.z * N, 2 ) )) open++; // 2: the length of the ray
	}
	return open * 0.25f;
}

// Render every step-th line of the screen, starting at line first. Each job renders its own lines.
static void RenderLines( uint32_t* buf, int first, int step )
{
	for (int y = first; y < SCRHEIGHT; y += step) for (int x = 0; x < SCRWIDTH; x++)
	{
		float u = (x + 0.5f) / SCRWIDTH, v = (y + 0.5f) / SCRHEIGHT; // the center of the pixel
		bvhvec3 pixel = topLeft + u * (topRight - topLeft) + v * (bottomLeft - topLeft);
		Ray ray( eye, pixel - eye );
		bvh.Intersect( ray ); // Intersect and IsOccluded only read the BVH, so many threads can use it at once.
		const int block = (x & 1) + 2 * (y & 1); // the pixel's place in its 2x2 block
		const int grey = ray.hit.t < BVH_FAR ? (int)(255 * AmbientOcclusion( ray, block )) : 0x30; // or the background
		buf[x + y * SCRWIDTH] = grey * 0x010101;
	}
}

void Tick( float deltaTime, fenster&, uint32_t* buf ) // deltaTime: seconds since the previous frame
{
	// The twist intensity follows a cosine: from 0 to 1 and back to 0 every 12 seconds.
	static float time = 0;
	time += deltaTime;
	const float intensity = 3.0f * cosf( time * 6.2831853f / 12 + 1.5707965 );
	// tinybvh_parallel_for runs a job for i = 0..63 on TinyBVH's own thread pool.
	tinybvh_parallel_for( bvh.context, 64, [=]( uint32_t i ) { Twist( (int)i, 64, intensity ); } );
	// The triangles moved: Refit updates the boxes of the BVH, bottom-up, without changing the tree. The further the
	// mesh deforms from the shape it was built for, the more the refitted boxes overlap, and the slower the rays.
	bvh.Refit();
	tinybvh_parallel_for( bvh.context, 64, [=]( uint32_t i ) { RenderLines( buf, (int)i, 64 ); } );
}

void Shutdown() {}
