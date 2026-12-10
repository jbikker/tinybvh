// A BVH over custom primitives in double precision: the scene of minimal_custom, moved 10 million units away from
// the origin. There, a float only holds whole numbers: minimal_custom moved this far, in float, renders as flat
// blocks, with no spheres at all. A double still resolves a few billionths of a unit. The usual, cheaper fix is to
// subtract the eye from everything and stay in float; double is for scenes that cannot be rebased like that, for
// example one BVH that serves viewers far apart. BVH_Double, RayEx and bvhdbl3 are the double counterparts of BVH,
// Ray and bvhvec3. Path traced on all CPU cores; the image converges while the window is open. Build using:
// Windows: cl /O2 /EHsc /std:c++17 /I. /I.. minimal_double.cpp user32.lib gdi32.lib
// Linux:   g++ -O2 -std=c++17 -pthread -I. -I.. minimal_double.cpp -o minimal_double -lX11
// Apple:   clang++ -O2 -std=c++17 -I. -I.. minimal_double.cpp -o minimal_double -framework Cocoa

#define FENSTER_APP_IMPLEMENTATION // fenster opens the window and calls Init, Tick and Shutdown.
#define SCRWIDTH 800
#define SCRHEIGHT 450
#include "external/fenster.h" // Header-only, cross-platform graphics.
#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#define NORMALIZE_RAY_DIR // The Ray constructor normalizes the direction: the sphere test needs unit directions.
#include "tiny_bvh.h"
#include <cmath> // sqrt, sqrtf, tan, pow
#include <thread> // thread, to use all CPU cores
#include <vector> // vector, for the spheres and the threads

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

// The scene of "Ray Tracing in One Weekend" v4.0.2, "A Final Render" (raytracing.github.io), with a floor plane,
// centered on a point far from the origin. Positions and distances are doubles; colours can stay floats.
static const bvhdbl3 world( 1e7, 1e7, 1e7 ); // the scene's origin: in float, 1e7 + 0.2 rounds to 1e7
enum Material { DIFFUSE, METAL, GLASS }; // glass has refraction index 1.5
struct Sphere { bvhdbl3 center; double radius; Material material; bvhvec3 albedo; float fuzz; };
static std::vector<Sphere> spheres;
static BVH_Double bvh; // Custom primitives in double precision; BVH_Double also takes triangles.
// The book's camera: at (13, 2, 3), looking at the origin, vfov 20, in focus at 10, defocus angle 0.6 degrees.
static const bvhdbl3 eye = world + bvhdbl3( 13, 2, 3 );
static bvhdbl3 right, up, topLeft, pixelRight, pixelDown;
static double lensRadius;
static bvhvec3 accumulator[SCRWIDTH * SCRHEIGHT]; // the sum of all samples per pixel
static int frames = 0;

// Helpers: random numbers (xorshift, seeded by a Wang hash); a mirror reflection; the sphere callbacks; packing.
static uint32_t Hash( uint32_t s ) { s = s ^ 61 ^ s >> 16, s *= 9, s ^= s >> 4, s *= 0x27d4eb2d; return s ^ s >> 15; }
static double Random( uint32_t& s ) { s ^= s << 13, s ^= s >> 17, s ^= s << 5; return s * 2.3283064365386963e-10; }
static bvhdbl3 RandomUnitVector( uint32_t& s )
{
again:
	bvhdbl3 p( Random( s ) * 2 - 1, Random( s ) * 2 - 1, Random( s ) * 2 - 1 );
	double l2 = tinybvh_dot( p, p );
	if (l2 < 1e-12 || l2 > 1) goto again; // outside the unit sphere: try again
	return p * (1 / sqrt( l2 ));
}
static bvhdbl3 Reflect( const bvhdbl3& v, const bvhdbl3& N ) { return v - 2 * tinybvh_dot( v, N ) * N; }
static bool SphereIntersect( RayEx& ray, const uint64_t i, void* )
{
	// Both are near 1e7: in float, their difference would keep no fraction. This is why positions must be double.
	const bvhdbl3 oc = ray.O - spheres[i].center;
	const double b = tinybvh_dot( oc, ray.D ), c = tinybvh_dot( oc, oc ) - spheres[i].radius * spheres[i].radius;
	const double h = b * b - c; // computed once: a fused multiply-add must not make a near miss a hit
	if (h < 0) return false;
	const double d = sqrt( h ), t = -b - d > 1e-3 ? -b - d : -b + d; // the far root if the ray starts inside
	if (t < 1e-3 || t >= ray.hit.t) return false;
	ray.hit.t = t, ray.hit.prim = i;
	return true;
}
static void SphereBounds( const uint64_t i, bvhdbl3& boundsMin, bvhdbl3& boundsMax, void* )
{
	const bvhdbl3 r( spheres[i].radius );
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
		const float chooseMaterial = (float)Random( seed );
		const bvhdbl3 center( a + 0.9 * Random( seed ), 0.2, b + 0.9 * Random( seed ) );
		if (tinybvh_length( center - bvhdbl3( 4, 0.2, 0 ) ) <= 0.9) continue;
		const bvhvec3 r1( (float)Random( seed ), (float)Random( seed ), (float)Random( seed ) );
		const bvhvec3 r2( (float)Random( seed ), (float)Random( seed ), (float)Random( seed ) );
		Sphere s = { world + center, 0.2, GLASS, bvhvec3( 1 ), 0 };
		if (chooseMaterial < 0.8f) s.material = DIFFUSE, s.albedo = r1 * r2;
		else if (chooseMaterial < 0.95f) s.material = METAL, s.albedo = 0.5f * r1 + bvhvec3( 0.5f ), s.fuzz = 0.5f * r2.x;
		spheres.push_back( s );
	}
	spheres.push_back( { world + bvhdbl3( 0, 1, 0 ), 1, GLASS, bvhvec3( 1 ), 0 } );
	spheres.push_back( { world + bvhdbl3( -4, 1, 0 ), 1, DIFFUSE, bvhvec3( 0.4f, 0.2f, 0.1f ), 0 } );
	spheres.push_back( { world + bvhdbl3( 4, 1, 0 ), 1, METAL, bvhvec3( 0.7f, 0.6f, 0.5f ), 0 } );
	// Build the BVH over the spheres' boxes, then tell it how to intersect a sphere.
	bvh.Build( SphereBounds, spheres.size() );
	bvh.customIntersect = SphereIntersect;
	// Aim the camera. The screen is SCRWIDTH x SCRHEIGHT pixels, in the plane of focus.
	const double pi = 3.14159265358979, focus = 10, height = 2 * focus * tan( 10 * pi / 180 );
	const double width = height * SCRWIDTH / SCRHEIGHT;
	const bvhdbl3 view = tinybvh_normalize( world - eye );
	right = tinybvh_normalize( tinybvh_cross( view, bvhdbl3( 0, 1, 0 ) ) ), up = tinybvh_cross( right, view );
	topLeft = eye + focus * view - 0.5 * width * right + 0.5 * height * up;
	pixelRight = right * (width / SCRWIDTH), pixelDown = up * (-height / SCRHEIGHT);
	lensRadius = focus * tan( 0.3 * pi / 180 );
}

// One path: follow the ray from surface to surface until it reaches the sky, multiplying the colours of what it
// hits. Each surface sends the path on as in the book: diffuse in a random direction around the normal, metal in the
// mirror direction blurred by fuzz, glass reflected or refracted, chosen with Schlick's approximation.
static bvhvec3 Trace( RayEx ray, uint32_t& seed )
{
	bvhvec3 colour( 1 );
	for (int depth = 0; depth < 50; depth++) // the book's maximum depth
	{
		bvh.Intersect( ray ); // the nearest sphere, if any
		const double tFloor = ray.D.y < 0 ? (world.y - ray.O.y) / ray.D.y : BVH_DBL_FAR; // the floor: y = world.y
		if (tFloor == BVH_DBL_FAR && ray.hit.t == BVH_DBL_FAR) // nothing hit: the book's sky, from white to blue
		{
			const float a = 0.5f * (float)(ray.D.y + 1);
			return colour * ((1 - a) * bvhvec3( 1 ) + a * bvhvec3( 0.5f, 0.7f, 1 ));
		}
		const bool floor = tFloor < ray.hit.t;
		const bvhdbl3 I = ray.O + tinybvh_min( tFloor, ray.hit.t ) * ray.D;
		const Sphere* s = floor ? 0 : &spheres[ray.hit.prim];
		bvhdbl3 N = floor ? bvhdbl3( 0, 1, 0 ) : (I - s->center) * (1 / s->radius);
		bvhdbl3 D; // the direction in which the path continues
		const bool outside = tinybvh_dot( ray.D, N ) < 0; // false: the ray leaves a glass sphere
		if (!outside) N = -N;
		if (floor || s->material == DIFFUSE)
		{
			D = N + RandomUnitVector( seed );
			if (tinybvh_dot( D, D ) < 1e-12) D = N;
		}
		else if (s->material == METAL)
		{
			D = Reflect( ray.D, N ) + s->fuzz * RandomUnitVector( seed );
			if (tinybvh_dot( D, N ) <= 0) return bvhvec3( 0 ); // fuzz sent it into the sphere: absorbed
		}
		else // glass: Schlick's approximation of the reflectance; refraction split in perpendicular and parallel parts
		{
			const double eta = outside ? 1 / 1.5 : 1.5, cosine = tinybvh_min( tinybvh_dot( -ray.D, N ), 1.0 );
			const double r0 = (1 - eta) / (1 + eta), reflectance = r0 * r0 + (1 - r0 * r0) * pow( 1 - cosine, 5 );
			const bvhdbl3 perpendicular = eta * (ray.D + cosine * N);
			const double parallel2 = 1 - tinybvh_dot( perpendicular, perpendicular ); // < 0: cannot refract
			if (parallel2 < 0 || reflectance > Random( seed )) D = Reflect( ray.D, N );
			else D = perpendicular - sqrt( parallel2 ) * N;
		}
		colour = colour * (floor ? bvhvec3( 0.5f ) : s->albedo); // the floor is grey
		ray = RayEx( I, D ); // spheres closer than 0.001 are ignored, so the ray does not hit its own surface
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
		double lensX, lensY;
		do lensX = Random( seed ) * 2 - 1, lensY = Random( seed ) * 2 - 1; while (lensX * lensX + lensY * lensY > 1);
		const bvhdbl3 origin = eye + lensRadius * (lensX * right + lensY * up);
		const bvhdbl3 target = topLeft + (x + Random( seed )) * pixelRight + (y + Random( seed )) * pixelDown;
		bvhvec3& sum = accumulator[x + y * SCRWIDTH];
		// target - origin: both are near 1e7, so in float the difference would keep no fraction. Double keeps it.
		sum += Trace( RayEx( origin, target - origin ), seed );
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
