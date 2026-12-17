// Collision queries with TinyBVH: a stream of blue balls and red capsules is thrown into Sponza. Each fixed step,
// BVH::OverlapSphere and BVH::OverlapCapsule list the triangles that an object touches, and the object is pushed out
// of each of them. The physics is position-based (Verlet): a ball is one point, a capsule two points at a fixed distance,
// so it tumbles without any rotation code. Sponza is shaded with ambient occlusion, 16 rays per 2x2 pixels; the AO rays
// do not see the objects. The objects are traced directly (ray-capsule) and lit by one light, without shadow rays.
// Build using:
// Windows: cl /O2 /EHsc /std:c++17 /I. /I.. minimal_physics.cpp user32.lib gdi32.lib
// Linux:   g++ -O2 -std=c++17 -pthread -I. -I.. minimal_physics.cpp -o minimal_physics -lX11
// Apple:   clang++ -O2 -std=c++17 -I. -I.. minimal_physics.cpp -o minimal_physics -framework Cocoa

#define FENSTER_APP_IMPLEMENTATION // fenster opens the window and calls Init, Tick and Shutdown.
#define SCRWIDTH 800
#define SCRHEIGHT 600
#include "external/fenster.h" // Header-only, cross-platform graphics.
#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#define NORMALIZE_RAY_DIR // The Ray constructor normalizes the direction: AO rays have a length of 2 units.
#include "tiny_bvh.h"
#include <cmath> // sqrtf
#include <cstdio> // printf
#include <cstdlib> // exit
#include <fstream> // ifstream, to load Sponza
#include <string> // string, to try ../ when a file is not in ./
#include <vector> // vector, for the triangles

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

static std::vector<bvhvec4> scene; // Sponza: three vertices per triangle; the BVH points into it, so keep it alive.
static BVH bvh; // for the collision queries
static BVH4_CPU fast; // for the rays: a 4-wide BVH with SIMD traversal, about twice as fast here
static bvhvec3 eye, topLeft, topRight, bottomLeft; // the camera, fixed: the eye and three corners of the screen
// 16 fixed directions for ambient occlusion, around the z axis; they are turned to each hit's normal.
static const bvhvec3 aoDirections[16] = {
	{ 0.35f, 0.00f, 0.94f }, { 0.00f, 0.35f, 0.94f }, { -0.35f, 0.00f, 0.94f }, { 0.00f, -0.35f, 0.94f },
	{ 0.57f, 0.23f, 0.79f }, { -0.23f, 0.57f, 0.79f }, { -0.57f, -0.23f, 0.79f }, { 0.23f, -0.57f, 0.79f },
	{ 0.56f, 0.56f, 0.61f }, { -0.56f, 0.56f, 0.61f }, { -0.56f, -0.56f, 0.61f }, { 0.56f, -0.56f, 0.61f },
	{ 0.36f, 0.86f, 0.35f }, { -0.86f, 0.36f, 0.35f }, { -0.36f, -0.86f, 0.35f }, { 0.86f, -0.36f, 0.35f } };

// The objects. A body is a segment p[0]-p[1] with a radius: a ball has p[1] == p[0]. old: the points one step ago,
// so p - old is the velocity (Verlet). The 51st object replaces the oldest, so there are never more than 50.
struct Body { bvhvec3 p[2], old[2]; bool capsule; };
static const int MAX_BODIES = 50;
static const float STEP = 1.0f / 120, BALL_R = 0.8f, CAPSULE_R = 0.5f, CAPSULE_LENGTH = 1.0f; // Sponza: 100 units long
static Body bodies[MAX_BODIES];
static int thrown = 0; // bodies thrown so far: body thrown % MAX_BODIES is next
static uint32_t seed = 1; // the same throws every run
static float Random( float lo, float hi )
{
	seed = seed * 1664525 + 1013904223;
	return lo + (hi - lo) * (seed >> 8) * (1.0f / 16777216);
}

// Load a .bin triangle soup from ./, ../ or ../../.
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
	scene = Load( "testdata/cryteksponza.bin" );
	if (scene.empty()) printf( "testdata/cryteksponza.bin not found\n" ), exit( 1 );
	bvh.Build( scene.data(), (uint32_t)scene.size() / 3 ); // Overlap* is exact on a Build tree (no spatial splits)
	fast.Build( scene.data(), (uint32_t)scene.size() / 3 );
	// The camera at the end of the nave, looking down at the courtyard: the screen corners, one unit in front of the eye.
	eye = bvhvec3( -32, 7, -1 );
	const bvhvec3 view = tinybvh_normalize( bvhvec3( 5, 3, -1 ) - eye );
	const bvhvec3 right = tinybvh_normalize( tinybvh_cross( view, bvhvec3( 0, 1, 0 ) ) );
	const bvhvec3 up = tinybvh_cross( right, view ), middle = eye + view;
	const bvhvec3 screenUp = ((float)SCRHEIGHT / SCRWIDTH) * up; // the screen is 4:3
	topLeft = middle - right + screenUp, topRight = middle + right + screenUp, bottomLeft = middle - right - screenUp;
}

// The point of triangle abc closest to p. Ericson, Real-Time Collision Detection, 5.1.5.
static bvhvec3 ClosestOnTriangle( const bvhvec3& p, const bvhvec3& a, const bvhvec3& b, const bvhvec3& c )
{
	const bvhvec3 ab = b - a, ac = c - a, ap = p - a, bp = p - b, cp = p - c;
	const float d1 = tinybvh_dot( ab, ap ), d2 = tinybvh_dot( ac, ap ), d3 = tinybvh_dot( ab, bp );
	const float d4 = tinybvh_dot( ac, bp ), d5 = tinybvh_dot( ab, cp ), d6 = tinybvh_dot( ac, cp );
	if (d1 <= 0 && d2 <= 0) return a; // the corners
	if (d3 >= 0 && d4 <= d3) return b;
	if (d6 >= 0 && d5 <= d6) return c;
	const float vc = d1 * d4 - d3 * d2, vb = d5 * d2 - d1 * d6, va = d3 * d6 - d5 * d4;
	if (vc <= 0 && d1 >= 0 && d3 <= 0) return a + (d1 / (d1 - d3)) * ab; // the edges
	if (vb <= 0 && d2 >= 0 && d6 <= 0) return a + (d2 / (d2 - d6)) * ac;
	if (va <= 0 && d4 >= d3 && d5 >= d6) return b + ((d4 - d3) / ((d4 - d3) + (d5 - d6))) * (c - b);
	const float sum = va + vb + vc;
	return sum > 0 ? a + (vb / sum) * ab + (vc / sum) * ac : a; // inside (a sliver: a corner will do)
}

// Move the point at s (0..1) along body b by delta: a ball moves; a capsule's two points move so that the point at s
// moves by delta (the least total change: position-based dynamics with equal masses).
static void Push( Body& b, const float s, const bvhvec3& delta )
{
	if (!b.capsule) { b.p[0] += delta, b.p[1] = b.p[0]; return; }
	const float w = (1 - s) * (1 - s) + s * s;
	b.p[0] += ((1 - s) / w) * delta, b.p[1] += (s / w) * delta;
}

// Push body b out of every triangle it touches; returns the sum of the push directions (zero: no contact).
static bvhvec3 CollideScene( Body& b )
{
	uint32_t prims[64];
	const float r = b.capsule ? CAPSULE_R : BALL_R;
	const uint32_t count = b.capsule ? bvh.OverlapCapsule( b.p[0], b.p[1], r, prims, 64 )
		: bvh.OverlapSphere( b.p[0], r, prims, 64 ); // the triangles touching the body: at most 64 are written
	bvhvec3 normals( 0 );
	for (uint32_t i = 0; i < tinybvh_min( count, 64u ); i++)
	{
		const bvhvec3 a( scene[prims[i] * 3] ), v1( scene[prims[i] * 3 + 1] ), v2( scene[prims[i] * 3 + 2] );
		// The closest points of segment and triangle: a few rounds of nearest point on one, then on the other.
		const bvhvec3 D = b.p[1] - b.p[0];
		float s = 0.5f;
		bvhvec3 q = ClosestOnTriangle( b.p[0], a, v1, v2 );
		if (b.capsule) for (int round = 0; round < 3; round++)
			q = ClosestOnTriangle( b.p[0] + s * D, a, v1, v2 ),
			s = tinybvh_clamp( tinybvh_dot( q - b.p[0], D ) / tinybvh_dot( D, D ), 0.0f, 1.0f );
		else s = 0;
		const bvhvec3 d = b.p[0] + s * D - q; // from the triangle to the segment
		const float dist = tinybvh_length( d );
		if (dist >= r || dist < 1e-6f) continue; // an earlier push already freed it, or the segment is in the triangle
		Push( b, s, ((r - dist) / dist) * d ), normals += d * (1 / dist); // the next triangle sees the moved body
	}
	return normals;
}

// The closest points of segments p0-p1 and q0-q1, at s and t. Ericson, 5.1.9.
static void ClosestOnSegments( const bvhvec3& p0, const bvhvec3& p1, const bvhvec3& q0, const bvhvec3& q1, float& s, float& t )
{
	const bvhvec3 d1 = p1 - p0, d2 = q1 - q0, r = p0 - q0;
	const float a = tinybvh_dot( d1, d1 ), e = tinybvh_dot( d2, d2 ), f = tinybvh_dot( d2, r ), c = tinybvh_dot( d1, r );
	const float bb = tinybvh_dot( d1, d2 ), den = a * e - bb * bb;
	s = a > 0 && den > 0 ? tinybvh_clamp( (bb * f - c * e) / den, 0.0f, 1.0f ) : 0;
	t = e > 0 ? (bb * s + f) / e : 0;
	if (t < 0) t = 0, s = a > 0 ? tinybvh_clamp( -c / a, 0.0f, 1.0f ) : 0;
	else if (t > 1) t = 1, s = a > 0 ? tinybvh_clamp( (bb - c) / a, 0.0f, 1.0f ) : 0;
}

// One fixed step of the simulation.
static void Step( int step )
{
	// Every 18 steps (0.15 s), throw one more object from high above the courtyard: balls and capsules in turn.
	if (step % 18 == 0)
	{
		Body& b = bodies[thrown % MAX_BODIES];
		b.capsule = thrown++ & 1;
		const bvhvec3 v( Random( -8, 8 ), Random( 0, 3 ), Random( -3, 3 ) ), axis( Random( -1, 1 ), Random( -1, 1 ), Random( -1, 1 ) );
		b.p[0] = bvhvec3( Random( -4, 4 ), 28, Random( -3, 3 ) );
		b.p[1] = b.capsule ? b.p[0] + CAPSULE_LENGTH * tinybvh_normalize( axis + bvhvec3( 0, 0.01f, 0 ) ) : b.p[0];
		b.old[0] = b.p[0] - STEP * v, b.old[1] = b.p[1] - STEP * v;
	}
	const int count = tinybvh_min( thrown, MAX_BODIES );
	bvhvec3 velocity[MAX_BODIES][2];
	for (int i = 0; i < count; i++) for (int j = 0; j < 2; j++) // Verlet: keep the velocity, add gravity
	{
		Body& b = bodies[i];
		velocity[i][j] = b.p[j] - b.old[j] + bvhvec3( 0, -30 * STEP * STEP, 0 ); // gravity: 30 units/s^2
		b.old[j] = b.p[j], b.p[j] += velocity[i][j];
	}
	// Contacts, three rounds: the other bodies, then the capsule length and the scene, so the scene has the last word.
	bvhvec3 normals[MAX_BODIES] = {};
	for (int round = 0; round < 3; round++)
	{
		for (int i = 0; i < count; i++) for (int k = i + 1; k < count; k++) // each body moves half the overlap
		{
			Body& b = bodies[i], & o = bodies[k];
			float s, t;
			ClosestOnSegments( b.p[0], b.p[1], o.p[0], o.p[1], s, t );
			const bvhvec3 d = (b.p[0] + s * (b.p[1] - b.p[0])) - (o.p[0] + t * (o.p[1] - o.p[0]));
			const float dist = tinybvh_length( d ), r = (b.capsule ? CAPSULE_R : BALL_R) + (o.capsule ? CAPSULE_R : BALL_R);
			if (dist >= r || dist < 1e-6f) continue;
			Push( b, s, (0.5f * (r - dist) / dist) * d ), Push( o, t, (-0.5f * (r - dist) / dist) * d );
		}
		for (int i = 0; i < count; i++)
		{
			Body& b = bodies[i];
			if (b.capsule) // keep the two points CAPSULE_LENGTH apart
			{
				const bvhvec3 d = b.p[1] - b.p[0];
				const float length = tinybvh_length( d );
				const bvhvec3 half = (length > 0 ? 0.5f * (length - CAPSULE_LENGTH) / length : 0.0f) * d;
				b.p[0] += half, b.p[1] = b.p[1] - half;
			}
			normals[i] += CollideScene( b );
		}
	}
	// A body that touched the scene bounces a little and slows down along the surface.
	for (int i = 0; i < count; i++) if (tinybvh_dot( normals[i], normals[i] ) > 0)
	{
		const bvhvec3 n = tinybvh_normalize( normals[i] );
		for (int j = 0; j < 2; j++)
		{
			const bvhvec3 v = velocity[i][j];
			const float vn = tinybvh_dot( v, n );
			if (vn < 0) bodies[i].old[j] = bodies[i].p[j] - (0.98f * (v - vn * n) - 0.3f * vn * n);
		}
	}
	// A deep overlap pushes hard, and a push is a velocity in Verlet: limit the speed to 25 units/s.
	for (int i = 0; i < count; i++) for (int j = 0; j < 2; j++)
	{
		const bvhvec3 v = bodies[i].p[j] - bodies[i].old[j];
		const float speed = tinybvh_length( v ) / STEP;
		if (speed > 25) bodies[i].old[j] = bodies[i].p[j] - (25 / speed) * v;
	}
}

// Ambient occlusion at a hit, with 16 fixed directions per 2x2 pixels, as in minimal_refit.cpp.
static float AmbientOcclusion( const Ray& ray, int block )
{
	const bvhvec4* v = &scene[ray.hit.prim * 3];
	bvhvec3 N = tinybvh_normalize( tinybvh_cross( bvhvec3( v[1] ) - bvhvec3( v[0] ), bvhvec3( v[2] ) - bvhvec3( v[0] ) ) );
	if (tinybvh_dot( N, ray.D ) > 0) N = -N; // the side of the triangle that the ray sees
	const bvhvec3 I = ray.O + ray.hit.t * ray.D + 1e-4f * N; // a bit off the surface, so it does not occlude itself
	const float s = N.z >= 0 ? 1.0f : -1.0f, a = -1 / (s + N.z), b = N.x * N.y * a; // the tangent frame around N
	const bvhvec3 T( 1 + s * N.x * N.x * a, s * b, -s * N.x ), B( b, s + N.y * N.y * a, -N.y );
	int open = 0;
	for (int ring = 0; ring < 4; ring++)
	{
		const bvhvec3& d = aoDirections[ring * 4 + ((block + ring) & 3)];
		if (!fast.IsOccluded( Ray( I, d.x * T + d.y * B + d.z * N, 2 ) )) open++; // 2: the length of the ray
	}
	return open * 0.25f;
}

// Where a ray (D normalized) enters the capsule pa-pb of radius r, or BVH_FAR; a ball has pa == pb. Inigo Quilez.
static float IntersectCapsule( const bvhvec3& O, const bvhvec3& D, const bvhvec3& pa, const bvhvec3& pb, const float r )
{
	const bvhvec3 ba = pb - pa, oa = O - pa;
	const float baba = tinybvh_dot( ba, ba ), bard = tinybvh_dot( ba, D ), baoa = tinybvh_dot( ba, oa );
	bvhvec3 oc = oa; // the end sphere to test: at pa, unless the cylinder says pb
	if (baba > 0) // the cylinder between the end spheres
	{
		const float a = baba - bard * bard, b = baba * tinybvh_dot( D, oa ) - baoa * bard;
		const float c = baba * tinybvh_dot( oa, oa ) - baoa * baoa - r * r * baba, h = b * b - a * c;
		if (h < 0) return BVH_FAR;
		const float t = (-b - sqrtf( h )) / a, y = baoa + t * bard;
		if (y > 0 && y < baba) return t > 0 ? t : BVH_FAR;
		if (y >= baba) oc = O - pb;
	}
	const float b = tinybvh_dot( D, oc ), h = b * b - (tinybvh_dot( oc, oc ) - r * r);
	return h > 0 && -b - sqrtf( h ) > 0 ? -b - sqrtf( h ) : BVH_FAR;
}

// Render every step-th line of the screen, starting at line first. Each job renders its own lines.
static void RenderLines( uint32_t* buf, int first, int step )
{
	const int count = tinybvh_min( thrown, MAX_BODIES );
	const bvhvec3 toLight = tinybvh_normalize( bvhvec3( 0.4f, 1, 0.3f ) );
	for (int y = first; y < SCRHEIGHT; y += step) for (int x = 0; x < SCRWIDTH; x++)
	{
		float u = (x + 0.5f) / SCRWIDTH, v = (y + 0.5f) / SCRHEIGHT; // the center of the pixel
		bvhvec3 pixel = topLeft + u * (topRight - topLeft) + v * (bottomLeft - topLeft);
		Ray ray( eye, pixel - eye );
		fast.Intersect( ray ); // Intersect and IsOccluded only read the BVH, so many threads can use it at once.
		int nearest = -1; // the nearest object in front of the scene, if any
		for (int i = 0; i < count; i++)
		{
			const Body& b = bodies[i];
			const float t = IntersectCapsule( ray.O, ray.D, b.p[0], b.p[1], b.capsule ? CAPSULE_R : BALL_R );
			if (t < ray.hit.t) ray.hit.t = t, nearest = i;
		}
		uint32_t color = 0x303030; // the background
		if (nearest >= 0) // an object: its normal points away from the nearest point on its segment
		{
			const Body& b = bodies[nearest];
			const bvhvec3 P = ray.O + ray.hit.t * ray.D, D = b.p[1] - b.p[0];
			const float s = b.capsule ? tinybvh_clamp( tinybvh_dot( P - b.p[0], D ) / tinybvh_dot( D, D ), 0.0f, 1.0f ) : 0;
			const float light = 0.25f + 0.75f * tinybvh_max( 0.0f, tinybvh_dot( tinybvh_normalize( P - b.p[0] - s * D ), toLight ) );
			const bvhvec3 c = (b.capsule ? bvhvec3( 1, 0.2f, 0.15f ) : bvhvec3( 0.2f, 0.4f, 1 )) * (255 * light);
			color = ((uint32_t)c.x << 16) + ((uint32_t)c.y << 8) + (uint32_t)c.z;
		}
		else if (ray.hit.t < BVH_FAR) color = (uint32_t)(255 * AmbientOcclusion( ray, (x & 1) + 2 * (y & 1) )) * 0x010101;
		buf[x + y * SCRWIDTH] = color;
	}
}

void Tick( float deltaTime, fenster&, uint32_t* buf ) // deltaTime: seconds since the previous frame
{
	// Fixed steps of 1/120 s until the simulation has caught up with the clock: the same throws and bounces every run.
	static float time = 0;
	static int steps = 0;
	time += deltaTime;
	while (steps * STEP < time) Step( steps++ );
	// tinybvh_parallel_for runs a job for i = 0..63 on TinyBVH's own thread pool; job i renders every 64th line.
	tinybvh_parallel_for( bvh.context, 64, [=]( uint32_t i ) { RenderLines( buf, (int)i, 64 ); } );
}

void Shutdown() {}
