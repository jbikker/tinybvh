// Rebuilding a BVH every frame: a Lego car explodes. Every triangle is a fragment that spins around its own
// barycenter and flies away from the car's center at its own speed. Each frame moves the triangles, builds a new
// BVH over them and renders it on all CPU cores. The build lines enable AVX2: without it, Build falls back to the
// scalar builder, about 3x slower for this car (1.3 ms with AVX2 on a laptop, 4 ms without). Build using:
// Windows: cl /O2 /EHsc /std:c++17 /arch:AVX2 /I. /I.. minimal_rebuild.cpp user32.lib gdi32.lib
// Linux:   g++ -O2 -std=c++17 -mavx2 -mfma -pthread -I. -I.. minimal_rebuild.cpp -o minimal_rebuild -lX11
// Apple:   clang++ -O2 -std=c++17 -I. -I.. minimal_rebuild.cpp -o minimal_rebuild -framework Cocoa

#define FENSTER_APP_IMPLEMENTATION // fenster opens the window and calls Init, Tick and Shutdown.
#define SCRWIDTH 800
#define SCRHEIGHT 600
#include "external/fenster.h" // Header-only, cross-platform graphics.
#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"
#include <cmath> // sinf, cosf, fmodf, fabsf
#include <fstream> // ifstream, to load the car
#include <string> // string, to try ../ when a file is not in ./
#include <thread> // thread, to use all CPU cores
#include <vector> // vector, for the triangles, the fragments and the threads

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

// The car as loaded, and the moved copy that the BVH is built over: three vertices per triangle, the colour in w
// (0xRRGGBB; the car's texture is not used). The BVH points into verts, which is rewritten every frame: keep it alive.
static std::vector<bvhvec4> car, verts;
// Per triangle: its barycenter, its velocity, and the axis and speed (radians per second) of its spin.
struct Fragment { bvhvec3 center, velocity, axis; float spin; };
static std::vector<Fragment> fragments;
static BVH bvh; // Or e.g. BVH4_CPU: Faster rays, but slower builds.
// The camera, fixed: the eye, its unit axes and three corners of the screen.
static bvhvec3 eye( 6, 4, 7 ), right, up, view, topLeft, topRight, bottomLeft;

// Helpers: load a .bin triangle soup from ./ or ../; a random number in 0..1; rotate v around the unit axis k, given
// the cosine c and sine s of the angle (Rodrigues); unpack a 0xRRGGBB colour to 0..1, and pack it again.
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
static float R() { return rand() / (float)RAND_MAX; }
static bvhvec3 Rotate( const bvhvec3& v, const bvhvec3& k, float c, float s )
{
	return v * c + tinybvh_cross( k, v ) * s + k * (tinybvh_dot( k, v ) * (1 - c));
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

void Init()
{
	// Load the car (centered at the origin) and give every triangle a fragment: away from the center at 0.5 to 2.5
	// units per second, spinning around a random axis at up to 2 turns per second.
	car = Load( "testdata/legocar.bin" ), verts = car;
	for (size_t i = 0; i < car.size(); i += 3)
	{
		const bvhvec3 center = (bvhvec3( car[i] ) + bvhvec3( car[i + 1] ) + bvhvec3( car[i + 2] )) * (1.0f / 3);
		const bvhvec3 axis = tinybvh_normalize( bvhvec3( R() - 0.5f, R() - 0.5f, R() - 0.5f ) );
		fragments.push_back( { center, (0.5f + 2 * R()) * tinybvh_normalize( center ), axis, 12.6f * R() } );
	}
	// Aim the camera at the car: the screen corners, one unit in front of the eye.
	view = tinybvh_normalize( bvhvec3( 0 ) - eye );
	right = tinybvh_normalize( tinybvh_cross( view, bvhvec3( 0, 1, 0 ) ) ), up = tinybvh_cross( right, view );
	bvhvec3 center = eye + view, screenUp = ((float)SCRHEIGHT / SCRWIDTH) * up; // the screen is 4:3
	topLeft = center - right + screenUp, topRight = center + right + screenUp, bottomLeft = center - right - screenUp;
}

// Move every triangle to time t (seconds since the explosion): spin it around its barycenter, then move the
// barycenter along the fragment's velocity. The colour stays in w.
static void Explode( float t )
{
	for (size_t i = 0; i < fragments.size(); i++)
	{
		const Fragment& f = fragments[i];
		const float c = cosf( t * f.spin ), s = sinf( t * f.spin ); // once per fragment, for its three vertices
		for (size_t j = i * 3; j < i * 3 + 3; j++)
			verts[j] = bvhvec4( f.center + t * f.velocity + Rotate( bvhvec3( car[j] ) - f.center, f.axis, c, s ), car[j].w );
	}
}

// The colour of a pixel that sees a hit: the triangle's colour, darker when the triangle is seen at an angle.
static uint32_t Shade( const Ray& ray )
{
	const bvhvec4* v = &verts[ray.hit.prim * 3];
	bvhvec3 N = tinybvh_normalize( tinybvh_cross( bvhvec3( v[1] ) - bvhvec3( v[0] ), bvhvec3( v[2] ) - bvhvec3( v[0] ) ) );
	return Pack( Unpack( tinybvh_as_uint( v[0].w ) ) * fabsf( tinybvh_dot( N, ray.D ) ) );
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
		buf[x + y * SCRWIDTH] = ray.hit.t < BVH_FAR ? Shade( ray ) : 0x303030; // a hit, or the background
	}
}

void Tick( float deltaTime, fenster&, uint32_t* buf ) // deltaTime: seconds since the previous frame
{
	// Every 6 seconds: one second of whole car, then 5 seconds of explosion.
	static float time = 0;
	time += deltaTime;
	Explode( tinybvh_max( 0.0f, fmodf( time, 6 ) - 1 ) );
	// Build a new BVH over the moved triangles. Build reuses the old tree's memory, so it does not allocate every
	// frame. It is single-threaded below 50,000 triangles (MT_BUILD_THRESHOLD), so for this car. Refit would be
	// cheaper, but as the fragments separate, refitted boxes grow and overlap; a rebuild stays tight. For meshes that
	// only deform, see minimal_refit.
	bvh.Build( verts.data(), (uint32_t)verts.size() / 3 );
	// One thread per CPU core; each renders every n-th line. Wait for all of them before the frame is shown.
	// Starting new threads every frame is simple, but not the fastest: a real renderer keeps them running.
	static const int threadCount = tinybvh_max( 1, (int)std::thread::hardware_concurrency() );
	std::vector<std::thread> threads;
	for (int i = 0; i < threadCount; i++) threads.emplace_back( RenderLines, buf, i, threadCount );
	for (std::thread& thread : threads) thread.join();
}

void Shutdown() {}
