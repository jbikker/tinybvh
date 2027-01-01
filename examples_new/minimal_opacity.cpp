// Opacity micromaps with TinyBVH: cut holes in triangles without adding triangles. Each triangle gets N subdivisions per
// edge, N^2 micro-triangles, one bit each, filled from an alpha map; a ray that hits a transparent micro-triangle goes on.
// A filter hook then tests the alpha map exactly where the micromap is not sure.
// Here: a torus with a 4 x 4 grid of round holes, floating over a floor; the circling light shines through the holes.
// Build using:
// Windows: cl /O2 /EHsc /std:c++17 /I. /I.. minimal_opacity.cpp user32.lib gdi32.lib
// Linux:   g++ -O2 -std=c++17 -pthread -I. -I.. minimal_opacity.cpp -o minimal_opacity -lX11
// Apple:   clang++ -O2 -std=c++17 -I. -I.. minimal_opacity.cpp -o minimal_opacity -framework Cocoa

#define FENSTER_APP_IMPLEMENTATION // fenster opens the window and calls Init, Tick and Shutdown.
#define SCRWIDTH 800
#define SCRHEIGHT 600
#include "external/fenster.h" // Header-only, cross-platform graphics.
#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"
#include <cmath> // sinf, cosf, sqrtf, floorf
#include <vector> // vector, for the triangles

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

static const float R = 1, r = 0.4f; // the torus: the ring's radius and the tube's
static const int RING = 64, TUBE = 32; // quads around the ring and around the tube
static const int MAP = 128, N = 8; // the alpha map's size; the micromap: N subdivisions per edge, N^2 micro-triangles
static const int WORDS = (N * N + 31) / 32; // 32-bit words per triangle: 2 for N = 8, so 8 bytes per triangle
static const uint8_t THRESHOLD = 128; // alpha >= THRESHOLD is opaque
static std::vector<bvhvec4> triangles; // three vertices per triangle: the torus, then two for the floor
static std::vector<bvhvec2> uvs; // three texture coordinates per triangle
static std::vector<uint32_t> micromaps; // per triangle WORDS words of bits; 1: opaque
static uint8_t alpha[MAP * MAP]; // the alpha map: 255 is opaque, 0 is a hole
static BVH bvh;
static bvhvec3 eye, topLeft, topRight, bottomLeft;

// A point of the torus at angles a (around the ring) and b (around the tube).
static bvhvec4 Torus( float a, float b ) { return bvhvec4( (R + r * cosf( b )) * cosf( a ), r * sinf( b ), (R + r * cosf( b )) * sinf( a ), 0 ); }
static void AddTriangle( bvhvec4 p0, bvhvec4 p1, bvhvec4 p2, bvhvec2 t0, bvhvec2 t1, bvhvec2 t2 )
{
	triangles.push_back( p0 ), triangles.push_back( p1 ), triangles.push_back( p2 );
	uvs.push_back( t0 ), uvs.push_back( t1 ), uvs.push_back( t2 );
}

// The filter hook: TinyBVH calls it for each candidate hit that the micromap did not reject, with the hit's barycentric
// u and v. Return true to accept the hit, false to let the ray go on. Here: look up the alpha map at the hit's texture
// coordinates, so the holes get their exact round edge. The same works for any alpha-tested geometry.
static bool AlphaTest( const Ray&, const uint32_t prim, const float, const float u, const float v, void* )
{
	if (prim >= triangles.size() / 3 - 2) return true; // the floor has no texture
	const bvhvec2 uv = (1 - u - v) * uvs[prim * 3] + u * uvs[prim * 3 + 1] + v * uvs[prim * 3 + 2];
	const int x = (int)((uv.x - floorf( uv.x )) * MAP) % MAP, y = (int)((uv.y - floorf( uv.y )) * MAP) % MAP;
	return alpha[x + y * MAP] >= THRESHOLD;
}

void Init()
{
	// The alpha map: opaque, with a 4 x 4 grid of round holes of radius 11 texels.
	for (int y = 0; y < MAP; y++) for (int x = 0; x < MAP; x++)
	{
		const int dx = x % 32 - 16, dy = y % 32 - 16; // to the centre of this cell of the grid
		alpha[x + y * MAP] = dx * dx + dy * dy > 11 * 11 ? 255 : 0;
	}
	// The torus, quad by quad. The map is tiled 8 x 4: it wraps eight times around the ring and four times around the
	// tube, which is about 2.5 times shorter, so the holes are roughly round.
	const float pi2 = 6.2831853f;
	for (int i = 0; i < RING; i++) for (int j = 0; j < TUBE; j++)
	{
		const float a0 = pi2 * i / RING, a1 = pi2 * (i + 1) / RING, b0 = pi2 * j / TUBE, b1 = pi2 * (j + 1) / TUBE;
		const bvhvec2 t00( 8.0f * i / RING, 4.0f * j / TUBE ), t11( 8.0f * (i + 1) / RING, 4.0f * (j + 1) / TUBE );
		const bvhvec2 t10( t11.x, t00.y ), t01( t00.x, t11.y );
		AddTriangle( Torus( a0, b0 ), Torus( a1, b0 ), Torus( a1, b1 ), t00, t10, t11 );
		AddTriangle( Torus( a0, b0 ), Torus( a1, b1 ), Torus( a0, b1 ), t00, t11, t01 );
	}
	const float F = 4, H = -1; // the floor: a square of 8 x 8 units below the torus, without holes
	AddTriangle( bvhvec4( -F, H, -F, 0 ), bvhvec4( -F, H, F, 0 ), bvhvec4( F, H, F, 0 ), {}, {}, {} );
	AddTriangle( bvhvec4( -F, H, -F, 0 ), bvhvec4( F, H, F, 0 ), bvhvec4( F, H, -F, 0 ), {}, {}, {} );
	// The micromaps: TinyBVH samples the alpha map at the triangles' texture coordinates, 1 bit per micro-triangle. A
	// micro-triangle is opaque if any of its samples is, so a 0 bit is surely transparent, a 1 bit only 'maybe opaque'.
	const uint32_t triCount = (uint32_t)triangles.size() / 3;
	micromaps.resize( triCount * WORDS );
	BuildOpacityMicroMaps( micromaps.data(), N, uvs.data(), triCount, alpha, MAP, MAP, THRESHOLD );
	for (int i = 0; i < 2 * WORDS; i++) micromaps[(triCount - 2) * WORDS + i] = ~0u; // the floor has no texture: opaque
	bvh.Build( triangles.data(), triCount );
	// From now on Intersect and IsOccluded skip the transparent parts. The BVH keeps the pointer, so micromaps must
	// outlive the BVH and must not be resized.
	bvh.SetOpacityMicroMaps( micromaps.data(), N );
	// The micromap rejects the surely transparent hits cheaply; the hook decides the 'maybe opaque' ones exactly. Without
	// the hook the holes come out up to 2 texels smaller, with stepped edges. A larger N means fewer hook calls.
	bvh.filter = AlphaTest;
	// The camera, fixed, above and in front of the torus: the screen corners, one unit in front of the eye.
	eye = bvhvec3( 0, 2.2f, 3.2f );
	const bvhvec3 view = tinybvh_normalize( bvhvec3( 0, -0.3f, 0 ) - eye );
	const bvhvec3 right = tinybvh_normalize( tinybvh_cross( view, bvhvec3( 0, 1, 0 ) ) ), up = tinybvh_cross( right, view );
	const bvhvec3 center = eye + view, screenUp = ((float)SCRHEIGHT / SCRWIDTH) * up;
	topLeft = center - right + screenUp, topRight = center + right + screenUp, bottomLeft = center - right - screenUp;
}

// Render every step-th line of the screen, starting at line first. Each job renders its own lines.
static void RenderLines( uint32_t* buf, const bvhvec3 light, int first, int step )
{
	const uint32_t floorTri = (uint32_t)triangles.size() / 3 - 2;
	for (int y = first; y < SCRHEIGHT; y += step) for (int x = 0; x < SCRWIDTH; x++)
	{
		const float u = (x + 0.5f) / SCRWIDTH, v = (y + 0.5f) / SCRHEIGHT; // the center of the pixel
		const bvhvec3 pixel = topLeft + u * (topRight - topLeft) + v * (bottomLeft - topLeft);
		Ray ray( eye, tinybvh_normalize( pixel - eye ) );
		bvh.Intersect( ray ); // Intersect and IsOccluded only read the BVH, so many threads can use it at once.
		if (ray.hit.t == BVH_FAR) { buf[x + y * SCRWIDTH] = 0x203040; continue; } // the background
		// The normal: up for the floor; for the torus, away from the nearest point on the ring's centre circle.
		const bvhvec3 P = ray.O + ray.hit.t * ray.D;
		const bool onFloor = ray.hit.prim >= floorTri;
		bvhvec3 Nrm = onFloor ? bvhvec3( 0, 1, 0 ) : tinybvh_normalize( P - R * tinybvh_normalize( bvhvec3( P.x, 0, P.z ) ) );
		if (tinybvh_dot( Nrm, ray.D ) > 0) Nrm = -Nrm; // through a hole the ray may see the inside of the tube
		// Light, with a shadow ray towards the light: it passes through the holes too.
		const bvhvec3 toLight = light - P;
		const float distance = tinybvh_length( toLight );
		const bvhvec3 L = toLight * (1 / distance);
		float diffuse = tinybvh_max( 0.0f, tinybvh_dot( Nrm, L ) );
		if (diffuse > 0 && bvh.IsOccluded( Ray( P + 0.0005f * Nrm, L, distance ) )) diffuse = 0;
		const bvhvec3 albedo = onFloor ? bvhvec3( 0.8f, 0.8f, 0.8f ) : bvhvec3( 0.3f, 0.7f, 0.9f );
		const bvhvec3 c = albedo * (0.15f + 0.85f * diffuse) * 255;
		buf[x + y * SCRWIDTH] = ((int)c.x << 16) + ((int)c.y << 8) + (int)c.z;
	}
}

void Tick( float deltaTime, fenster&, uint32_t* buf ) // deltaTime: seconds since the previous frame
{
	// The light circles above the torus once in 10 seconds.
	static float time = 0;
	time += deltaTime;
	const float angle = time * 6.2831853f / 10;
	const bvhvec3 light( 1.5f * cosf( angle ), 3, 1.5f * sinf( angle ) );
	// tinybvh_parallel_for runs a job for i = 0..63, on TinyBVH's thread pool if built with threads, otherwise serially;
	// job i renders every 64th line.
	tinybvh_parallel_for( bvh.context, 64, [=]( uint32_t i ) { RenderLines( buf, light, (int)i, 64 ); } );
}

void Shutdown() {}
