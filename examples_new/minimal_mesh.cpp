// Slices and indexed geometry: TinyBVH builds over vertex data where the application already keeps it. A material
// test ball comes from an OBJ file as 29,439 shared vertices and 57,152 indexed triangles. A bvhvec4slice tells the
// BVH where the positions are in the vertex struct. Nothing is copied: a triangle soup would take 171,456 vertices.
// Build using:
// Windows: cl /O2 /EHsc /std:c++17 /I. /I.. minimal_mesh.cpp user32.lib gdi32.lib
// Linux:   g++ -O2 -std=c++17 -pthread -I. -I.. minimal_mesh.cpp -o minimal_mesh -lX11
// Apple:   clang++ -O2 -std=c++17 -I. -I.. minimal_mesh.cpp -o minimal_mesh -framework Cocoa

#define FENSTER_APP_IMPLEMENTATION // fenster opens the window and calls Init, Tick and Shutdown.
#define SCRWIDTH 800
#define SCRHEIGHT 600
#include "external/fenster.h" // Header-only, cross-platform graphics.
#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"
#include <cmath> // sinf, cosf, floorf
#include <cstdio> // printf
#include <cstdlib> // exit
#include <fstream> // ifstream
#include <sstream> // istringstream
#include <string> // string, getline, stoul
#include <vector> // vector

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

// The mesh, as the application keeps it: vertices, and three indices per triangle. TinyBVH reads a position as a
// bvhvec4 (w unused).
struct Vertex { bvhvec4 position; bvhvec2 uv; bvhvec3 normal; };
static std::vector<Vertex> vertices;
static std::vector<uint32_t> indices;
static BVH bvh; // The BVH keeps a pointer to the vertices and the indices: keep both alive.
static bvhvec3 center, eye, topLeft, topRight, bottomLeft, toLight;
static float radius; // the distance from the ball's center to its farthest corner

// Load an OBJ file (v, vn, vt and f) from ./, ../ or ../../. The file is z up; the demo is y up.
static bool LoadObj( const char* file )
{
	std::ifstream s( file );
	if (!s) s.open( std::string( "../" ) + file );
	if (!s) s.open( std::string( "../../" ) + file );
	std::string line, a, b, c;
	size_t positions = 0, normals = 0, uvs = 0;
	// The vertex that the count-th v, vn or vt line fills; the first of the three lines adds it.
	auto slot = [&]( size_t& count ) -> Vertex&
	{
		if (count == vertices.size()) vertices.push_back( {} );
		return vertices[count++];
	};
	while (std::getline( s, line ))
	{
		std::istringstream words( line );
		std::string tag;
		float x = 0, y = 0, z = 0;
		words >> tag;
		if (tag == "v" && words >> x >> y >> z) slot( positions ).position = bvhvec4( x, z, -y, 0 );
		else if (tag == "vn" && words >> x >> y >> z) slot( normals ).normal = bvhvec3( x, z, -y );
		else if (tag == "vt" && words >> x >> y) slot( uvs ).uv = bvhvec2( x, y );
		// This loader assumes triangles only, with each corner written a/a/a: the same index for v, vt and vn, so one
		// Vertex holds all three (as in matball2.obj). Other OBJ files load wrongly. OBJ counts from 1; stoul reads
		// "346/346/346" as 346.
		else if (tag == "f" && words >> a >> b >> c)
			for (const std::string& corner : { a, b, c }) indices.push_back( (uint32_t)std::stoul( corner ) - 1 );
	}
	return !indices.empty() && positions == normals && positions == uvs;
}

void Init()
{
	if (!LoadObj( "testdata/matball2.obj" ))
	{
		printf( "testdata/matball2.obj: missing, or not a triangle OBJ with matching v, vt and vn\n" );
		exit( 1 );
	}
	// The slice: the first position, the vertex count, and the bytes from one position to the next.
	bvhvec4slice positions( &vertices[0].position, vertices.size(), sizeof( Vertex ) );
	bvh.Build( positions, indices.data(), (uint32_t)indices.size() / 3 );
	// The camera uses the ball's bounds, which the BVH keeps: the box of its root node.
	center = 0.5f * (bvh.aabbMin + bvh.aabbMax), radius = tinybvh_length( bvh.aabbMax - center );
}

// A procedural texture: white, with red lines every 1/16 of u (vertical) and blue lines every 1/16 of v (horizontal).
static bvhvec3 Texture( const bvhvec2 uv )
{
	const float fu = uv.x * 16 - floorf( uv.x * 16 ), fv = uv.y * 16 - floorf( uv.y * 16 ); // where in its cell, 0..1
	if (fu < 0.08f) return bvhvec3( 1, 0.1f, 0.1f ); // red
	if (fv < 0.08f) return bvhvec3( 0.1f, 0.2f, 1 ); // blue
	return bvhvec3( 1 ); // white
}

// Shade a hit: interpolate the normal and uv of the triangle's three vertices, light the texture, add some ambient.
static uint32_t Shade( const Ray& ray )
{
	const uint32_t* triangle = &indices[ray.hit.prim * 3]; // the hit triangle's three vertex indices
	const Vertex &v0 = vertices[triangle[0]], &v1 = vertices[triangle[1]], &v2 = vertices[triangle[2]];
	const float u = ray.hit.u, v = ray.hit.v, w = 1 - u - v; // barycentric coordinates of the hit
	const bvhvec3 N = tinybvh_normalize( w * v0.normal + u * v1.normal + v * v2.normal );
	const bvhvec2 uv = w * v0.uv + u * v1.uv + v * v2.uv;
	const float light = 0.15f + 0.85f * tinybvh_max( 0.0f, tinybvh_dot( N, toLight ) );
	const bvhvec3 colour = light * Texture( uv );
	return ((int)(255 * colour.x) << 16) + ((int)(255 * colour.y) << 8) + (int)(255 * colour.z);
}

// Render every step-th line of the screen, starting at line first.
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
	// The camera circles the ball once every 12 seconds, a little above it. The light is above, behind and to the
	// left of the camera.
	static float time = 0;
	time += deltaTime;
	const float angle = time * 6.2831853f / 12;
	eye = center + radius * bvhvec3( 1.4f * sinf( angle ), 0.5f, 1.4f * cosf( angle ) );
	const bvhvec3 view = tinybvh_normalize( center - eye );
	const bvhvec3 right = tinybvh_normalize( tinybvh_cross( view, bvhvec3( 0, 1, 0 ) ) );
	const bvhvec3 up = tinybvh_cross( right, view );
	toLight = tinybvh_normalize( up - 0.5f * view - 0.5f * right );
	// The screen corners, one unit in front of the eye; the screen is 4:3.
	bvhvec3 middle = eye + view, screenUp = ((float)SCRHEIGHT / SCRWIDTH) * up;
	topLeft = middle - right + screenUp, topRight = middle + right + screenUp, bottomLeft = middle - right - screenUp;
	// tinybvh_parallel_for runs a job for i = 0..63 on TinyBVH's own thread pool; job i renders every 64th line.
	tinybvh_parallel_for( bvh.context, 64, [=]( uint32_t i ) { RenderLines( buf, (int)i, 64 ); } );
}

void Shutdown() {}
