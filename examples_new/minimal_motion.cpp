// Motion blur with TinyBVH: a BVH_Motion is built over two copies of the scene, at the start and at the end of the
// shutter time. Each ray has a random time in between and sees the triangles at that time: moving and bending cars
// smear, while the parked car and Sponza, the same in both copies, stay sharp. Build using:
// Windows: cl /O2 /EHsc /std:c++17 /I. /I.. minimal_motion.cpp user32.lib gdi32.lib
// Linux:   g++ -O2 -std=c++17 -pthread -I. -I.. minimal_motion.cpp -o minimal_motion -lX11
// Apple:   clang++ -O2 -std=c++17 -I. -I.. minimal_motion.cpp -o minimal_motion -framework Cocoa

#define FENSTER_APP_IMPLEMENTATION // fenster opens the window and calls Init, Tick and Shutdown.
#define SCRWIDTH 800
#define SCRHEIGHT 600
#include "external/fenster.h" // Header-only, cross-platform graphics.
#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"
#include <fstream> // ifstream, to load the scene
#include <string> // string, to try ../ when a file is not in ./
#include <vector> // vector, for the triangles

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

// The cars: position on the floor, heading in degrees, distance moved during the shutter, bend at time 0 and 1.
struct Car { float x, z, heading, distance, bend0, bend1; };
static const Car cars[] = {
	{ -7.4f, -1.2f, 100, 0, 0, 0 },			// parked: sharp
	{ -9.4f, 0.9f, -135, 1.5f, 0, 0 },		// fast: smeared over half its length
	{ -13.0f, -2.4f, -116, 0, 10, 20 },		// bends in place, from 10 to 20 degrees
	{ -15.2f, -1.7f, 180, 0.15f, 0, 0 },	// slow
	{ -10.4f, 3.1f, -45, 0.24f, 0, 0 },		// slow
};
// The scene at time 0 and at time 1: three vertices per triangle, the colour in w (0xRRGGBB).
static std::vector<bvhvec4> scene0, scene1, car;
static BVH_Motion bvh;
static bvhvec3 eye( -11, 7, 1.4f ), topLeft, topRight, bottomLeft;
static bvhvec3 pixels[SCRWIDTH * SCRHEIGHT]; // the sum of all samples per pixel
static int frames = 0;

// Helpers: load a .bin triangle soup from ./ or ../; place a car in both copies of the scene; a random number in
// 0..1; the colour and normal of a triangle (its time-0 copy), for simple shading; a colour packed as 0xRRGGBB.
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
static void Place( const Car& c )
{
	const float a = c.heading * 3.14159265f / 180;
	for (int k = 0; k < 2; k++) for (bvhvec4 v : car) // k: the copy at time 0 or time 1
	{
		bvhvec3 p = v; // the car is 10 long, tail at z = -5; a bend puts its centerline on an arc
		const float bend = (k ? c.bend1 : c.bend0) * 3.14159265f / 180, radius = bend > 0 ? 10 / bend : 0, r = radius - p.x;
		if (bend > 0) p = bvhvec3( radius - r * cosf( (p.z + 5) / radius ), p.y, r * sinf( (p.z + 5) / radius ) - 5 );
		bvhvec3 pos = bvhvec3( c.x, 0.83f, c.z ) + (k ? c.distance : 0) * bvhvec3( cosf( a ), 0, sinf( a ) );
		bvhvec3 world = pos + 0.3f * bvhvec3( p.x * sinf( a ) + p.z * cosf( a ), p.y, p.z * sinf( a ) - p.x * cosf( a ) );
		(k ? scene1 : scene0).push_back( bvhvec4( world, v.w ) );
	}
}
static float R() { return rand() / (float)RAND_MAX; }
static bvhvec3 Shade( const Ray& ray )
{
	const bvhvec4* v = &scene0[ray.hit.prim * 3]; // the triangle at time 0: close enough for shading
	bvhvec3 N = tinybvh_normalize( tinybvh_cross( bvhvec3( v[1] ) - bvhvec3( v[0] ), bvhvec3( v[2] ) - bvhvec3( v[0] ) ) );
	uint32_t c = tinybvh_as_uint( v[0].w );
	bvhvec3 colour( (float)(c >> 16), (float)((c >> 8) & 255), (float)(c & 255) );
	return colour * (fabsf( tinybvh_dot( N, ray.D ) ) / 255);
}
static uint32_t ToRGB( bvhvec3 c )
{
	int r = (int)tinybvh_min( c.x, 255.0f ), g = (int)tinybvh_min( c.y, 255.0f ), b = (int)tinybvh_min( c.z, 255.0f );
	return (r << 16) + (g << 8) + b;
}

void Init()
{
	// Sponza, made white, does not move: the same in both copies. Each car is placed twice, at its start and end pose.
	scene0 = Load( "testdata/cryteksponza.bin" );
	for (bvhvec4& v : scene0) v.w = tinybvh_as_float( 0xffffffu );
	scene1 = scene0;
	car = Load( "testdata/legocar.bin" );
	for (const Car& c : cars) Place( c );
	// Triangle i is the same triangle in scene0 and scene1; BVH_Motion moves each vertex in a straight line between them.
	// Build over both copies. The BVH does not copy the vertices: keep them alive.
	bvh.Build( scene0.data(), scene1.data(), (uint32_t)scene0.size() / 3 );
	// A fixed camera, looking down at the cars on the floor of Sponza.
	bvhvec3 view = tinybvh_normalize( bvhvec3( 0, -7, -1 ) );
	bvhvec3 right = tinybvh_normalize( tinybvh_cross( view, bvhvec3( 0, 1, 0 ) ) );
	bvhvec3 up = 0.8f * tinybvh_cross( right, view ), center = eye + 1.2f * view;
	topLeft = center - right + up, topRight = center + right + up, bottomLeft = center - right - up;
}

void Tick( float, fenster&, uint32_t* buf )
{
	// One ray per pixel per frame, each at a random time in the shutter (0..1). Their average shows the blur.
	frames++;
	// TODO: Run on multiple cores for faster convergence.
	for (int y = 0; y < SCRHEIGHT; y++) for (int x = 0; x < SCRWIDTH; x++)
	{
		float u = (x + R()) / SCRWIDTH, v = (y + R()) / SCRHEIGHT; // a random point in the pixel
		bvhvec3 target = topLeft + u * (topRight - topLeft) + v * (bottomLeft - topLeft);
		Ray ray( eye, tinybvh_normalize( target - eye ) );
		ray.time = R(); // a random moment in the shutter: 0 = scene0, 1 = scene1
		bvh.Intersect( ray );
		bvhvec3& sum = pixels[x + y * SCRWIDTH];
		sum += ray.hit.t < BVH_FAR ? Shade( ray ) : bvhvec3( 0.6f, 0.7f, 1 ); // a hit, or the sky
		buf[x + y * SCRWIDTH] = ToRGB( sum * (255.0f / frames) ); // the average so far
	}
}

void Shutdown() {}
