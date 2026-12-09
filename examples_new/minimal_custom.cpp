// A BVH over custom primitives: the final scene of Peter Shirley's "Ray Tracing in One Weekend", path traced on all
// CPU cores. TinyBVH builds the BVH from the spheres' boxes and calls back for each ray / sphere test; the floor is a
// plane, intersected separately. The image converges while the window is open. Build using:
// Windows: cl /O2 /EHsc /std:c++17 /I. /I.. minimal_custom.cpp user32.lib gdi32.lib
// Linux:   g++ -O2 -std=c++17 -pthread -I. -I.. minimal_custom.cpp -o minimal_custom -lX11
// Apple:   clang++ -O2 -std=c++17 -I. -I.. minimal_custom.cpp -o minimal_custom -framework Cocoa

#define FENSTER_APP_IMPLEMENTATION // fenster opens the window and calls Init, Tick and Shutdown.
#define SCRWIDTH 800
#define SCRHEIGHT 450
#include "external/fenster.h" // Header-only, cross-platform graphics.
#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#define NORMALIZE_RAY_DIR // The Ray constructor normalizes the direction: the sphere test needs unit directions.
#include "tiny_bvh.h"
#include <cmath> // sqrtf, tanf, powf
#include <thread> // thread, to use all CPU cores
#include <vector> // vector, for the spheres and the threads

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

// The scene of "Ray Tracing in One Weekend" v4.0.2, "A Final Render" (raytracing.github.io), with a floor plane.
enum Material { DIFFUSE, METAL, GLASS }; // glass has refraction index 1.5
struct Sphere { bvhvec3 center; float radius; Material material; bvhvec3 albedo; float fuzz; };
static std::vector<Sphere> spheres;
static BVH bvh; // Custom primitives need BVH: the faster layouts, like BVH4_CPU, take triangles only.
// The book's camera: at (13, 2, 3), looking at the origin, vfov 20, in focus at 10, defocus angle 0.6 degrees.
static const bvhvec3 eye( 13, 2, 3 );
static bvhvec3 right, up, topLeft, pixelRight, pixelDown;
static float lensRadius;
static bvhvec3 accumulator[SCRWIDTH * SCRHEIGHT]; // the sum of all samples per pixel
static int frames = 0;

// Helpers: random numbers (xorshift, seeded by a Wang hash); a mirror reflection; the sphere callbacks; packing.
static uint32_t Hash( uint32_t s ) { s = s ^ 61 ^ s >> 16, s *= 9, s ^= s >> 4, s *= 0x27d4eb2d; return s ^ s >> 15; }
static float Random( uint32_t& s ) { s ^= s << 13, s ^= s >> 17, s ^= s << 5; return s * 2.3283064365e-10f; }
static bvhvec3 RandomUnitVector( uint32_t& s )
{
again:
	bvhvec3 p( Random( s ) * 2 - 1, Random( s ) * 2 - 1, Random( s ) * 2 - 1 );
	float l2 = tinybvh_dot( p, p );
	if (l2 < 1e-12f || l2 > 1) goto again; // outside the unit sphere: try again
	return p * (1 / sqrtf( l2 ));
}
static bvhvec3 Reflect( const bvhvec3& v, const bvhvec3& N ) { return v - 2 * tinybvh_dot( v, N ) * N; }
static bool SphereIntersect( Ray& ray, const uint32_t i, void* )
{
	const bvhvec3 oc = ray.O - spheres[i].center;
	const float b = tinybvh_dot( oc, ray.D ), c = tinybvh_dot( oc, oc ) - spheres[i].radius * spheres[i].radius;
	const float h = b * b - c; // computed once: a fused multiply-add must not make a near miss a hit
	if (h < 0) return false;
	const float d = sqrtf( h ), t = -b - d > 1e-3f ? -b - d : -b + d; // the far root if the ray starts inside
	if (t < 1e-3f || t >= ray.hit.t) return false;
	ray.hit.t = t, ray.hit.prim = i;
	return true;
}
static void SphereBounds( const uint32_t i, bvhvec3& boundsMin, bvhvec3& boundsMax, void* )
{
	const bvhvec3 r( spheres[i].radius );
	boundsMin = spheres[i].center - r, boundsMax = spheres[i].center + r;
}
static int Gamma( float v ) { return (int)(sqrtf( tinybvh_min( v, 1.0f ) ) * 255); } // gamma 2, as in the book
static uint32_t Pack( const bvhvec3& c ) { return (Gamma( c.x ) << 16) + (Gamma( c.y ) << 8) + Gamma( c.z ); }

void Init()
{
	// The book's layout: a 22 x 22 grid of small spheres with random offsets, kept clear of the metal sphere.
	// 80% diffuse (albedo random * random), 15% metal (albedo 0.5..1, fuzz 0..0.5), 5% glass. Then the three big ones.
	uint32_t seed = 12345;
	for (int a = -11; a < 11; a++) for (int b = -11; b < 11; b++)
	{
		const float chooseMaterial = Random( seed );
		const bvhvec3 center( a + 0.9f * Random( seed ), 0.2f, b + 0.9f * Random( seed ) );
		if (tinybvh_length( center - bvhvec3( 4, 0.2f, 0 ) ) <= 0.9f) continue;
		const bvhvec3 r1( Random( seed ), Random( seed ), Random( seed ) );
		const bvhvec3 r2( Random( seed ), Random( seed ), Random( seed ) );
		Sphere s = { center, 0.2f, GLASS, bvhvec3( 1 ), 0 };
		if (chooseMaterial < 0.8f) s.material = DIFFUSE, s.albedo = r1 * r2;
		else if (chooseMaterial < 0.95f) s.material = METAL, s.albedo = 0.5f * r1 + bvhvec3( 0.5f ), s.fuzz = 0.5f * r2.x;
		spheres.push_back( s );
	}
	spheres.push_back( { bvhvec3( 0, 1, 0 ), 1, GLASS, bvhvec3( 1 ), 0 } );
	spheres.push_back( { bvhvec3( -4, 1, 0 ), 1, DIFFUSE, bvhvec3( 0.4f, 0.2f, 0.1f ), 0 } );
	spheres.push_back( { bvhvec3( 4, 1, 0 ), 1, METAL, bvhvec3( 0.7f, 0.6f, 0.5f ), 0 } );
	// Build the BVH over the spheres' boxes, then tell it how to intersect a sphere.
	bvh.Build( SphereBounds, (uint32_t)spheres.size() );
	bvh.customIntersect = SphereIntersect;
	// Aim the camera. The screen is SCRWIDTH x SCRHEIGHT pixels, in the plane of focus.
	const float focus = 10, height = 2 * focus * tanf( 10 * 3.14159265f / 180 ), width = height * SCRWIDTH / SCRHEIGHT;
	const bvhvec3 view = tinybvh_normalize( bvhvec3( 0 ) - eye );
	right = tinybvh_normalize( tinybvh_cross( view, bvhvec3( 0, 1, 0 ) ) ), up = tinybvh_cross( right, view );
	topLeft = eye + focus * view - 0.5f * width * right + 0.5f * height * up;
	pixelRight = right * (width / SCRWIDTH), pixelDown = up * (-height / SCRHEIGHT);
	lensRadius = focus * tanf( 0.3f * 3.14159265f / 180 );
}

// One path: follow the ray from surface to surface until it reaches the sky, multiplying the colours of what it
// hits. Each surface sends the path on as in the book: diffuse in a random direction around the normal, metal in the
// mirror direction blurred by fuzz, glass reflected or refracted, chosen with Schlick's approximation.
static bvhvec3 Trace( Ray ray, uint32_t& seed )
{
	bvhvec3 colour( 1 );
	for (int depth = 0; depth < 50; depth++) // the book's maximum depth
	{
		bvh.Intersect( ray ); // the nearest sphere, if any
		const float tFloor = ray.D.y < 0 ? -ray.O.y / ray.D.y : BVH_FAR; // the floor: the plane y = 0
		if (tFloor == BVH_FAR && ray.hit.t == BVH_FAR) // nothing hit: the book's sky, from white to blue
		{
			const float a = 0.5f * (ray.D.y + 1);
			return colour * ((1 - a) * bvhvec3( 1 ) + a * bvhvec3( 0.5f, 0.7f, 1 ));
		}
		const bool floor = tFloor < ray.hit.t;
		const bvhvec3 I = ray.O + tinybvh_min( tFloor, ray.hit.t ) * ray.D;
		const Sphere* s = floor ? 0 : &spheres[ray.hit.prim];
		bvhvec3 N = floor ? bvhvec3( 0, 1, 0 ) : (I - s->center) * (1 / s->radius);
		bvhvec3 D; // the direction in which the path continues
		const bool outside = tinybvh_dot( ray.D, N ) < 0; // false: the ray leaves a glass sphere
		if (!outside) N = -N;
		if (floor || s->material == DIFFUSE)
		{
			D = N + RandomUnitVector( seed );
			if (tinybvh_dot( D, D ) < 1e-12f) D = N;
		}
		else if (s->material == METAL)
		{
			D = Reflect( ray.D, N ) + s->fuzz * RandomUnitVector( seed );
			if (tinybvh_dot( D, N ) <= 0) return bvhvec3( 0 ); // fuzz sent it into the sphere: absorbed
		}
		else // glass: Schlick's approximation of the reflectance; refraction split in perpendicular and parallel parts
		{
			const float eta = outside ? 1 / 1.5f : 1.5f, cosine = tinybvh_min( tinybvh_dot( -ray.D, N ), 1.0f );
			const float r0 = (1 - eta) / (1 + eta), reflectance = r0 * r0 + (1 - r0 * r0) * powf( 1 - cosine, 5 );
			const bvhvec3 perpendicular = eta * (ray.D + cosine * N);
			const float parallel2 = 1 - tinybvh_dot( perpendicular, perpendicular ); // < 0: cannot refract
			if (parallel2 < 0 || reflectance > Random( seed )) D = Reflect( ray.D, N );
			else D = perpendicular - sqrtf( parallel2 ) * N;
		}
		colour = colour * (floor ? bvhvec3( 0.5f ) : s->albedo); // the floor is grey
		ray = Ray( I, D ); // spheres closer than 0.001 are ignored, so the ray does not hit its own surface
	}
	return bvhvec3( 0 );
}

// Render every step-th line of the screen, starting at line first: one path per pixel, through a random point in
// the pixel and from a random point on the lens.
static void RenderLines( uint32_t* buf, int first, int step )
{
	for (int y = first; y < SCRHEIGHT; y += step) for (int x = 0; x < SCRWIDTH; x++)
	{
		uint32_t seed = Hash( (uint32_t)(x + y * SCRWIDTH) + (uint32_t)frames * (SCRWIDTH * SCRHEIGHT) ) | 1; // never 0
		float lensX, lensY;
		do lensX = Random( seed ) * 2 - 1, lensY = Random( seed ) * 2 - 1; while (lensX * lensX + lensY * lensY > 1);
		const bvhvec3 origin = eye + lensRadius * (lensX * right + lensY * up);
		const bvhvec3 target = topLeft + (x + Random( seed )) * pixelRight + (y + Random( seed )) * pixelDown;
		bvhvec3& sum = accumulator[x + y * SCRWIDTH];
		sum += Trace( Ray( origin, target - origin ), seed );
		buf[x + y * SCRWIDTH] = Pack( sum * (1.0f / frames) ); // the average so far
	}
}

void Tick( float, fenster&, uint32_t* buf )
{
	// One more sample per pixel. One thread per CPU core; each renders every n-th line.
	// Starting new threads every frame is simple, but not the fastest: a real renderer keeps them running.
	frames++;
	static const int threadCount = tinybvh_max( 1, (int)std::thread::hardware_concurrency() );
	std::vector<std::thread> threads;
	for (int i = 0; i < threadCount; i++) threads.emplace_back( RenderLines, buf, i, threadCount );
	for (std::thread& thread : threads) thread.join();
}

void Shutdown() {}
