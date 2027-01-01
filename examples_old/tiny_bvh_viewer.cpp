#if 1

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
static BVH4_CPU bvh; // Or e.g. BVH4_CPU: Faster rays, but slower builds.
// The camera, fixed: the eye, its unit axes, and three corners of the screen. The direction towards the light.
static bvhvec3 eye( 0, -0.02f, 0.34f ), right, up, view, topLeft, topRight, bottomLeft, toLight;

// Helpers: load a .blob (version 2, with normals: obj2blob -normals) from ./ or ../; unpack a 0xRRGGBB colour to
// 0..1, and pack it again; print text with a 5x5 font ('+' to 'Z'), scaled by s.
static bool LoadBlob( const char* file )
{
	std::ifstream s( file, std::ios::binary );
	if (!s) s.open( std::string( "../" ) + file, std::ios::binary );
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

#else

// Physics Demo
// - Custom primitives (spheres)
// - Per-frame rebuild of sphere BLAS
// - TLAS over sphere BLAS + static triangle BLAS
// - Sphere collision detection
// - Ray collision handling

#define FENSTER_APP_IMPLEMENTATION
#define SCRWIDTH 1600
#define SCRHEIGHT 900
#include "external/fenster.h" // https://github.com/zserge/fenster

#define TINYBVH_IMPLEMENTATION
#define INST_IDX_BITS 10
#include "tiny_bvh.h"
#include <fstream>
#include <vector>

using namespace tinybvh;

// Application variables

BVH4_CPU bvh;							// Level BLAS, for rendering. Can be: BVH, BVH4_CPU, BVH8_CPU, BVH8_CWBVH.
BVH ballBVH;							// BLAS over the balls (custom geometry); rebuilt every frame.
BVH tlas;								// TLAS over the level and the balls; rebuilt every frame.
BLASInstance instances[2];				// Instance 0: level, instance 1: balls. Identity transforms.
BVHBase* blasList[2] = { &bvh, &ballBVH };
enum { LEVEL_INST = 0, BALL_INST = 1 };
bvhvec4* verts = 0;						// Triangle data. Three bvhvec4 vertices per triangle.
BVH collisionBVH;						// Physics only: plain BVH over the level without water (blended materials).
std::vector<bvhvec4> collisionVerts;	// Its triangles.
int triCount = 0;						// Triangle count.
const BVHContext jobs;					// TinyBVH's built-in thread pool, used for physics and rendering.
bvhvec3 eye( 0, 30, 0 ), p1, p2, p3;	// View pyramid; p1 is top-left, p2 is top-right, p3 is bottom-left.
bvhvec3 view( -1, 0, 0 );				// Initial view direction.

// Textured scene, as written by tools/obj2blob.
// When a blob is loaded, verts[i].w holds a material index instead of a color.
static const uint32_t BLOB_MAGIC = 0x424c4254, BLOB_VERSION = 1; // "TBLB"
enum { MAT_ALPHA_MASK = 1, MAT_ALPHA_BLEND = 2 };
struct BlobMaterial { uint32_t color; int32_t texture; uint32_t flags; float opacity; };
struct BlobTexture { uint32_t width, height, firstTexel, pad; };
bvhvec2* uvs = 0; // Texture coordinates, three per triangle; null if no blob is loaded.
std::vector<BlobMaterial> materials;
std::vector<BlobTexture> textures;
std::vector<uint32_t> texels; // All texture pixels, 0xAARRGGBB, top row first.

// Block of balls: BLOCK_X * BLOCK_Y * BLOCK_Z spheres on a regular 3D raster.
static constexpr int BLOCK_X = 3, BLOCK_Y = 24, BLOCK_Z = 3, BALL_COUNT = BLOCK_X * BLOCK_Y * BLOCK_Z;
static const bvhvec3 ballPalette[6] = {
	bvhvec3( 0.1f, 1, 0.1f ), bvhvec3( 1, 0.1f, 0.1f ), bvhvec3( 1, 1, 0.1f ),
	bvhvec3( 0.1f, 0.2f, 1 ), bvhvec3( 0.1f ), bvhvec3( 1 ) }; // nearly black, white
struct Ball {
	bvhvec3 pos; float r;
	bvhvec3 prev; uint32_t color; // prev: position one step ago (Verlet)
	bvhvec3 spawn; float restTime;
	bvhvec4 orientation = bvhvec4( 0, 0, 0, 1 ); // unit quaternion (x, y, z, w); only used to draw the spots
	bvhvec3 spin = bvhvec3( 0 ); // angular velocity, radians per second
};
static const int spotColor[6] = { 3, 0, 1, 2, -1, -1 };
static const bvhvec3 spotDir[12] = {
	bvhvec3( 0, 0.5257f, 0.8507f ), bvhvec3( 0, 0.5257f, -0.8507f ), bvhvec3( 0, -0.5257f, 0.8507f ), bvhvec3( 0, -0.5257f, -0.8507f ),
	bvhvec3( 0.5257f, 0.8507f, 0 ), bvhvec3( 0.5257f, -0.8507f, 0 ), bvhvec3( -0.5257f, 0.8507f, 0 ), bvhvec3( -0.5257f, -0.8507f, 0 ),
	bvhvec3( 0.8507f, 0, 0.5257f ), bvhvec3( -0.8507f, 0, 0.5257f ), bvhvec3( 0.8507f, 0, -0.5257f ), bvhvec3( -0.8507f, 0, -0.5257f )
};
Ball balls[BALL_COUNT];
const bvhvec3 ballLight = tinybvh_normalize( bvhvec3( 1, 3, 2 ) );		// light direction for ball shading

// Quaternion helpers for the ball orientation. Thanks Claude.
bvhvec4 QuatMul( const bvhvec4& a, const bvhvec4& b )
{
	return bvhvec4( a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
		a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z );
}
bvhvec3 QuatRotate( const bvhvec4& q, const bvhvec3& v ) // q * v * conj( q )
{
	const bvhvec3 u( q.x, q.y, q.z ), t = 2.0f * tinybvh_cross( u, v );
	return v + q.w * t + tinybvh_cross( u, t );
}

// Elevator shaft in dock.blob: open from the top (y = 170) down to the floor (y = -15).
const bvhvec3 shaftTop( 10, 170, -287.5f );
const float shaftWidth = 35;
bool plugElevatorPit = true;

// Physics. Units are the level's; gravity is chosen so a fall through the shaft takes ~2s.
static constexpr float PHYS_DT = 1.0f / 240;		// fixed time step
static constexpr int PHYS_MAX_STEPS = 6;			// per frame; on slow frames the simulation slows down.
static constexpr int MESH_RAYS = 256;				// rays per ball per step, center to hull
static constexpr float MESH_RAY_REACH = 1.25f;		// ray length, relative to the ball radius
static constexpr int SOLVER_ITERATIONS = 2;			// constraint passes per step
static constexpr float GRAVITY_TILT = 0.15f;		// ~8.6 degrees
static constexpr float GRAVITY_SIDE = 0.06f;		// small +x component, so balls do not get stuck against containers.
const bvhvec3 gravity = tinybvh_normalize( bvhvec3( GRAVITY_SIDE, -cosf( GRAVITY_TILT ), sinf( GRAVITY_TILT ) ) ) * 100.0f;
const float waterLevel = -15, RESPAWN_DEPTH = 50;
const float RESPAWN_REST_TIME = 2, REST_SPEED = 1; // seconds; units per second
const float damping = 0.9999f;						// velocity retained per step (air drag); 0.999 capped rolling at ~20 units/s
const float friction = 0.0002f;						// tangential velocity lost per contact per step (rolling resistance)
const float restitution = 0.3f;						// fraction of the impact speed a ball keeps when it hits the mesh
const float BUMP_RATE = 0.5f, BUMP_MIN_SPEED = 5, BUMP_MIN_ANGLE = 0.15f, BUMP_MAX_ANGLE = 0.45f; // 1/s; units/s; radians
const float BOUNCE_MIN_SPEED = 5;					// units per second; slower impacts do not bounce, so resting balls stay put

// Scene management - Load a textured blob.
bool LoadBlob( const char* file )
{
	std::fstream s{ file, s.binary | s.in };
	uint32_t hdr[6]; // magic, version, triCount, materialCount, textureCount, texelCount
	if (!s.read( (char*)hdr, sizeof( hdr ) ) || hdr[0] != BLOB_MAGIC || hdr[1] != BLOB_VERSION) return false; // bad
	triCount = (int)hdr[2];
	verts = (bvhvec4*)malloc64( (size_t)triCount * 48 );
	uvs = (bvhvec2*)malloc64( (size_t)triCount * 24 );
	materials.resize( hdr[3] ), textures.resize( hdr[4] ), texels.resize( hdr[5] );
	s.read( (char*)verts, (size_t)triCount * 48 );
	s.read( (char*)uvs, (size_t)triCount * 24 );
	s.read( (char*)materials.data(), materials.size() * sizeof( BlobMaterial ) );
	s.read( (char*)textures.data(), textures.size() * sizeof( BlobTexture ) );
	s.read( (char*)texels.data(), texels.size() * 4 );
	return true;
}

// Balls - custom geometry callbacks for ballBVH. As in tiny_bvh_custom.cpp; ray.D is unit length.
bool BallIntersect( Ray& ray, const uint32_t primID, void* )
{
	const bvhvec3 oc = ray.O - balls[primID].pos;
	const float b = tinybvh_dot( oc, ray.D ), r = balls[primID].r;
	const float c = tinybvh_dot( oc, oc ) - r * r, d = b * b - c;
	if (d <= 0) return false;
	const float t = -b - sqrtf( d ); // near root only; rays never start inside a ball.
	const bool hit = t < ray.hit.t && t > 0;
	if (hit) ray.hit.t = t, ray.hit.prim = primID;
	return hit;
}
bool BallIsOccluded( const Ray& ray, const uint32_t primID, void* )
{
	const bvhvec3 oc = ray.O - balls[primID].pos;
	const float b = tinybvh_dot( oc, ray.D ), r = balls[primID].r;
	const float c = tinybvh_dot( oc, oc ) - r * r, d = b * b - c;
	if (d <= 0) return false;
	const float t = -b - sqrtf( d );
	return t < ray.hit.t && t > 0;
}
void BallAABB( const uint32_t primID, bvhvec3& boundsMin, bvhvec3& boundsMax, void* )
{
	boundsMin = balls[primID].pos - bvhvec3( balls[primID].r );
	boundsMax = balls[primID].pos + bvhvec3( balls[primID].r );
}

// Balls - place them on the raster, centered on 'center', and assign colors.
void InitBalls( const bvhvec3 center, const float radius, const float spacing )
{
	uint32_t color[BALL_COUNT];
	color[0] = 4, color[1] = 5; // black, white
	for (int i = 2; i < BALL_COUNT; i++) color[i] = (i - 2) & 3;
	uint32_t seed = 0x12345678; // fixed seed: the same block every run
	for (int i = BALL_COUNT - 1; i > 0; i--) // Fisher-Yates shuffle
	{
		seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5;
		const int j = (int)(seed % (uint32_t)(i + 1));
		const uint32_t t = color[i]; color[i] = color[j], color[j] = t;
	}
	const bvhvec3 half = 0.5f * spacing * bvhvec3( BLOCK_X - 1, BLOCK_Y - 1, BLOCK_Z - 1 );
	for (int i = 0, z = 0; z < BLOCK_Z; z++) for (int y = 0; y < BLOCK_Y; y++) for (int x = 0; x < BLOCK_X; x++, i++)
	{
		balls[i].pos = center + bvhvec3( x * spacing, y * spacing, z * spacing ) - half;
		balls[i].prev = balls[i].pos, balls[i].spawn = balls[i].pos, balls[i].restTime = 0; // at rest
		balls[i].r = radius, balls[i].color = color[i];
	}
}

// Physics - random unit vector; xorshift32 state per caller.
bvhvec3 RandomDirection( uint32_t& seed )
{
	auto rnd = [&]() { seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5; return (seed >> 8) * (1.0f / 16777216.0f); };
	const float z = 2 * rnd() - 1, phi = 6.2831853f * rnd(), s = sqrtf( tinybvh_max( 0.0f, 1 - z * z ) );
	return bvhvec3( s * cosf( phi ), s * sinf( phi ), z );
}

// Physics - closest point on triangle (a, b, c) to p. Ericson, Real-Time Collision Detection, 5.1.5.
bvhvec3 ClosestPointOnTriangle( const bvhvec3& p, const bvhvec3& a, const bvhvec3& b, const bvhvec3& c )
{
	const bvhvec3 ab = b - a, ac = c - a, ap = p - a;
	const float d1 = tinybvh_dot( ab, ap ), d2 = tinybvh_dot( ac, ap );
	if (d1 <= 0 && d2 <= 0) return a;
	const bvhvec3 bp = p - b;
	const float d3 = tinybvh_dot( ab, bp ), d4 = tinybvh_dot( ac, bp );
	if (d3 >= 0 && d4 <= d3) return b;
	const float vc = d1 * d4 - d3 * d2;
	if (vc <= 0 && d1 >= 0 && d3 <= 0) return a + ab * (d1 / (d1 - d3));
	const bvhvec3 cp = p - c;
	const float d5 = tinybvh_dot( ab, cp ), d6 = tinybvh_dot( ac, cp );
	if (d6 >= 0 && d5 <= d6) return c;
	const float vb = d5 * d2 - d1 * d6;
	if (vb <= 0 && d2 >= 0 && d6 <= 0) return a + ac * (d2 / (d2 - d6));
	const float va = d3 * d6 - d5 * d4;
	if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
	const float denom = 1 / (va + vb + vc);
	return a + ab * (vb * denom) + ac * (vc * denom);
}

// Physics - ball vs mesh. Returns the outward contact normal, or zero if there was no contact.
bvhvec3 ResolveMesh( Ball& ball, uint32_t& seed )
{
	if (!collisionBVH.IntersectSphere( ball.pos, ball.r )) return bvhvec3( 0 ); // cheap but exact sphere/triangle early-out.
	uint32_t prim[MESH_RAYS];
	int candidates = 0;
	for (int i = 0; i < MESH_RAYS; i++)
	{
		Ray ray( ball.pos, RandomDirection( seed ), ball.r * MESH_RAY_REACH );
		collisionBVH.Intersect( ray );
		if (ray.hit.t >= ball.r * MESH_RAY_REACH) continue;
		// ball intersects a triangle.
		const uint32_t p = ray.hit.prim & PRIM_IDX_MASK;
		bool known = false;
		for (int j = 0; j < candidates && !known; j++) known = prim[j] == p;
		if (!known) prim[candidates++] = p;
	}
	const bvhvec3 start = ball.pos;
	for (int i = 0; i < candidates; i++)
	{
		const bvhvec3 q = ClosestPointOnTriangle( ball.pos, collisionVerts[prim[i] * 3], collisionVerts[prim[i] * 3 + 1], collisionVerts[prim[i] * 3 + 2] );
		const bvhvec3 d = ball.pos - q;
		const float dist2 = tinybvh_dot( d, d );
		if (dist2 >= ball.r * ball.r || dist2 == 0) continue;
		const float dist = sqrtf( dist2 );
		ball.pos += d * ((ball.r - dist) / dist);
	}
	const bvhvec3 push = ball.pos - start;
	return tinybvh_dot( push, push ) > 0 ? tinybvh_normalize( push ) : bvhvec3( 0 );
}

// Physics - ball vs ball. Not part of the BVH work: 216 balls is few enough for all pairs.
void ResolveBalls()
{
	for (int i = 0; i < BALL_COUNT; i++) for (int j = i + 1; j < BALL_COUNT; j++)
	{
		const bvhvec3 d = balls[j].pos - balls[i].pos;
		const float minDist = balls[i].r + balls[j].r, dist2 = tinybvh_dot( d, d );
		if (dist2 >= minDist * minDist || dist2 == 0) continue;
		const float dist = sqrtf( dist2 );
		const bvhvec3 push = d * (0.5f * (minDist - dist) / dist);
		balls[i].pos = balls[i].pos - push, balls[j].pos += push;
	}
}

// Physics - one fixed time step: Verlet integration, then position constraints.
void PhysicsStep()
{
	static uint32_t stepIdx = 0;
	stepIdx++;
	// integrate: x' = x + (x - x_prev) * damping + g * dt^2.
	bvhvec3 vIn[BALL_COUNT];
	for (int i = 0; i < BALL_COUNT; i++)
	{
		Ball& ball = balls[i];
		bvhvec3 v = (ball.pos - ball.prev) * damping + gravity * (PHYS_DT * PHYS_DT);
		const float len = tinybvh_length( v ), maxLen = 0.5f * ball.r;
		if (len > maxLen) v *= maxLen / len;
		ball.prev = ball.pos, ball.pos += v, vIn[i] = v;
		if (ball.pos.y < waterLevel - RESPAWN_DEPTH) ball.pos = ball.prev = ball.spawn, ball.restTime = 0, ball.spin = bvhvec3( 0 );
	}
	// constraints; the mesh goes last so that walls win over ball-ball pushes.
	bvhvec3 normal[BALL_COUNT];
	for (int iter = 0; iter < SOLVER_ITERATIONS; iter++)
	{
		ResolveBalls();
		tinybvh_parallel_for( jobs, BALL_COUNT, [&]( const uint32_t i )
			{
				uint32_t seed = (i + 1) * 0x9e3779b9u ^ (stepIdx * 2 + iter) * 0x85ebca6bu;
				seed = seed ? seed : 1; // xorshift state must not be zero
				const bvhvec3 N = ResolveMesh( balls[i], seed );
				if (iter == 0 || tinybvh_dot( N, N ) > 0) normal[i] = N;
			} );
	}
	// mesh contacts.
	const float minSpeed = BOUNCE_MIN_SPEED * PHYS_DT;
	for (int i = 0; i < BALL_COUNT; i++) if (tinybvh_dot( normal[i], normal[i] ) > 0)
	{
		const bvhvec3 N = normal[i];
		const float vn = tinybvh_dot( vIn[i], N ); // < 0: moving into the surface
		const bvhvec3 gStep = gravity * (PHYS_DT * PHYS_DT), gt = gStep - N * tinybvh_dot( gStep, N );
		const bvhvec3 vt = vIn[i] - N * vn - gt * (2.0f / 7.0f);
		const float vnOut = vn < -minSpeed ? -restitution * vn : tinybvh_max( vn, 0.0f );
		bvhvec3 vOut = vt * (1 - friction) + N * vnOut;
		// a bump in the floor: turn part of the rolling velocity upwards.
		static uint32_t s = 0x2545f491;
		const float speed = tinybvh_length( vt );
		if (N.y > 0.7f && vnOut == 0 && speed > BUMP_MIN_SPEED * PHYS_DT)
		{
			auto rnd = [&]() { s ^= s << 13, s ^= s >> 17, s ^= s << 5; return (s >> 8) * (1.0f / 16777216.0f); };
			if (rnd() < BUMP_RATE * PHYS_DT)
			{
				const float a = BUMP_MIN_ANGLE + (BUMP_MAX_ANGLE - BUMP_MIN_ANGLE) * rnd();
				vOut = vt * (cosf( a ) * (1 - friction)) + N * (speed * sinf( a ));
			}
		}
		balls[i].prev = balls[i].pos - vOut;
		// rolling without slipping: the spin follows from the velocity along the surface.
		balls[i].spin = tinybvh_cross( N, vOut - N * tinybvh_dot( vOut, N ) ) * (1 / (PHYS_DT * balls[i].r));
	}
	// orientation: integrate the spin.
	for (int i = 0; i < BALL_COUNT; i++)
	{
		Ball& ball = balls[i];
		const bvhvec4 w( ball.spin.x, ball.spin.y, ball.spin.z, 0 );
		const bvhvec4 dq = QuatMul( w, ball.orientation ) * (0.5f * PHYS_DT);
		bvhvec4 q( ball.orientation.x + dq.x, ball.orientation.y + dq.y, ball.orientation.z + dq.z, ball.orientation.w + dq.w );
		ball.orientation = q * (1 / sqrtf( q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w ));
	}
	// stuck balls go back to the top.
	for (int i = 0; i < BALL_COUNT; i++)
	{
		Ball& ball = balls[i];
		const bool resting = tinybvh_length( ball.pos - ball.prev ) < REST_SPEED * PHYS_DT;
		ball.restTime = resting ? ball.restTime + PHYS_DT : 0;
		if (ball.restTime > RESPAWN_REST_TIME) ball.pos = ball.prev = ball.spawn, ball.restTime = 0, ball.spin = bvhvec3( 0 );
	}
}

// Balls - per-frame update: advance the simulation in fixed steps.
void UpdateBalls( const float dt )
{
	static float pending = 0;
	pending += dt;
	int steps = 0;
	while (pending >= PHYS_DT && steps < PHYS_MAX_STEPS) PhysicsStep(), pending -= PHYS_DT, steps++;
	if (steps == PHYS_MAX_STEPS) pending = 0; // too slow to keep up; drop the backlog
}

// Per-frame BVH work: rebuild the ball BLAS from the current positions, then the TLAS.
void RebuildDynamic()
{
	ballBVH.Build( &BallAABB, BALL_COUNT );
	tlas.Build( instances, 2, blasList, 2 );
}

// Geometry access.
bvhvec3 rgb32_to_vec3( const unsigned c ) { return bvhvec3( (float)((c >> 16) & 255), (float)((c >> 8) & 255), (float)(c & 255) ) * (1 / 255.f); }
bvhvec3 TriangleColor( const unsigned idx ) { return rgb32_to_vec3( *(unsigned*)&verts[idx * 3].w ); }
bvhvec3 TriangleNormal( const unsigned idx )
{
	bvhvec3 a = verts[idx * 3], b = verts[idx * 3 + 1], c = verts[idx * 3 + 2];
	return tinybvh_normalize( tinybvh_cross( b - a, a - c ) );
}

// Surface color (rgb) and opacity (w) at the hit point of a ray. Nearest texel, wrapped uv.
bvhvec4 SurfaceColor( const Ray& ray )
{
	const uint32_t prim = ray.hit.prim & PRIM_IDX_MASK;
	if ((ray.hit.prim >> INST_IDX_SHFT) == BALL_INST)
	{
		// balls are opaque; simple diffuse shading so they read as spheres.
		const Ball& ball = balls[prim];
		const bvhvec3 N = tinybvh_normalize( ray.O + ray.hit.t * ray.D - ball.pos );
		const float light = 0.35f + 0.65f * tinybvh_max( 0.0f, tinybvh_dot( N, ballLight ) );
		uint32_t color = ball.color;
		if (spotColor[color] >= 0)
		{
			// the normal in ball space: rotate by the inverse (conjugate) orientation.
			const bvhvec4& q = ball.orientation;
			const bvhvec3 local = QuatRotate( bvhvec4( -q.x, -q.y, -q.z, q.w ), N );
			for (int i = 0; i < 12; i++) if (tinybvh_dot( local, spotDir[i] ) > 0.97f) { color = spotColor[color]; break; }
		}
		return bvhvec4( ballPalette[color] * light, 1 );
	}
	if (!uvs) return bvhvec4( TriangleColor( prim ), 1 );
	const BlobMaterial& mat = materials[tinybvh_as_uint( verts[prim * 3].w )];
	bvhvec3 color = rgb32_to_vec3( mat.color );
	float alpha = 1;
	if (mat.texture >= 0)
	{
		const bvhvec2* t = uvs + prim * 3;
		const bvhvec2 uv = (1 - ray.hit.u - ray.hit.v) * t[0] + ray.hit.u * t[1] + ray.hit.v * t[2];
		const BlobTexture& tex = textures[mat.texture];
		const float fu = uv.x - floorf( uv.x ), fv = uv.y - floorf( uv.y );
		const uint32_t x = tinybvh_min( (uint32_t)(fu * tex.width), tex.width - 1 );
		const uint32_t y = tinybvh_min( (uint32_t)((1 - fv) * tex.height), tex.height - 1 ); // obj: v = 0 is the bottom
		const uint32_t texel = texels[tex.firstTexel + x + y * tex.width];
		color = color * rgb32_to_vec3( texel );
		if (mat.flags & MAT_ALPHA_MASK) alpha = (texel >> 24) < 128 ? 0.0f : 1.0f;
	}
	if (mat.flags & MAT_ALPHA_BLEND) alpha *= mat.opacity;
	return bvhvec4( color, alpha );
}

// Application initialization
void Init()
{
	// prepare scene
	LoadBlob( "./testdata/dock.blob" );
	bvh.settings.postOptimize = true;
	bvh.BuildHQ( verts, triCount );
	// collision mesh: everything but water.
	for (int i = 0; i < triCount; i++) if (!uvs || !(materials[tinybvh_as_uint( verts[i * 3].w )].flags & MAT_ALPHA_BLEND))
		collisionVerts.insert( collisionVerts.end(), verts + i * 3, verts + i * 3 + 3 );
	// plug elevator pit
	const bvhvec4 a( -7.5f, 0, -305, 0 ), b( 27.5f, 0, -305, 0 ), c( 27.5f, 0, -270, 0 ), d( -7.5f, 0, -270, 0 );
	collisionVerts.insert( collisionVerts.end(), { a, b, c, a, c, d /* a quad. */ } );
	collisionBVH.Build( collisionVerts.data(), (uint32_t)collisionVerts.size() / 3 );
	const float ballRadius = 4, ballSpacing = 9, columnHalf = 0.5f * (BLOCK_Y - 1) * ballSpacing + ballRadius;
	InitBalls( shaftTop + bvhvec3( 0, 10 + columnHalf, 0 ), ballRadius, ballSpacing );
	ballBVH.customIntersect = &BallIntersect, ballBVH.customIsOccluded = &BallIsOccluded;
	instances[LEVEL_INST] = BLASInstance( 0 );
	instances[BALL_INST] = BLASInstance( 1 );
	RebuildDynamic();
	// load serialized camera position / direction from file
	std::fstream s = std::fstream{ "camera.bin", s.binary | s.in };
	if (!s.is_open()) return;
	s.read( (char*)&eye, sizeof( eye ) );
	s.read( (char*)&view, sizeof( view ) );
}

// Keyboard handling: WASD for movement, R,F: up/down, cursors: rotate.
void UpdateCamera( float dt, fenster& f )
{
	static bvhvec3 right, up;
	const float speed = dt * 50;
	if (f.keys['A']) eye += right * -1.0f * speed; else if (f.keys['D']) eye += right * speed;
	if (f.keys['W']) eye += view * speed; else if (f.keys['S']) eye += view * -1.0f * speed;
	if (f.keys['R']) eye += up * speed * 2; else if (f.keys['F']) eye += up * -1.0f * speed * 2;
	if (f.keys[20]) view = tinybvh_normalize( view + right * -1.0f * dt );
	if (f.keys[19]) view = tinybvh_normalize( view + right * dt );
	if (f.keys[17]) view = tinybvh_normalize( view + up * -1.0f * dt );
	if (f.keys[18]) view = tinybvh_normalize( view + up * dt );
	// recalculate right, up
	right = tinybvh_normalize( tinybvh_cross( bvhvec3( 0, 1, 0 ), view ) ), up = 0.8f * tinybvh_cross( view, right );
	bvhvec3 center = eye + 1.2f * view;
	constexpr static float aspect = (float)SCRWIDTH / (float)SCRHEIGHT;
	p1 = center - aspect * right + up, p2 = center + aspect * right + up, p3 = center - aspect * right - up;
}

// Render one tile of TILESIZE x TILESIZE pixels; called for all tiles on the thread pool.
static constexpr int TILESIZE = 20, XTILES = SCRWIDTH / TILESIZE, YTILES = SCRHEIGHT / TILESIZE;
void TraceTile( uint32_t* buf, const int tile )
{
	const int tx = tile % XTILES, ty = tile / XTILES;
	for (int y = 0; y < TILESIZE; y++) for (int x = 0; x < TILESIZE; x++)
	{
		const int pixel_x = tx * TILESIZE + x, pixel_y = ty * TILESIZE + y;
		const int pixelIdx = pixel_x + pixel_y * SCRWIDTH;
		const float u = (float)pixel_x / SCRWIDTH, v = (float)pixel_y / SCRHEIGHT;
		const bvhvec3 D = tinybvh_normalize( p1 + u * (p2 - p1) + v * (p3 - p1) - eye );
		Ray ray( eye, D );
		bvhvec3 sky( 0.6f, 0.7f, 1 ), E = sky; // E stays sky if every step hit a translucent texel
		for (int step = 0; step < 4; step++)
		{
			tlas.Intersect( ray );
			if (ray.hit.t == BVH_FAR) { E = sky; break; }
			const bvhvec4 surface = SurfaceColor( ray ); // level or ball, by hit instance
			if (surface.w > 0.5f) { E = surface.w * bvhvec3( surface ); break; }
			// texel was translucent; continue
			const float t = ray.hit.t;
			ray = Ray( ray.O + ray.D * (t + 0.0001f), ray.D );
		}
		float r = 255.0f * E.x, g = 255.0f * E.y, b = 255.0f * E.z;
		buf[pixelIdx] = (int)b + ((int)g << 8) + ((int)r << 16);
	}
}

// Application Tick - render and update window contents.
void Tick( float delta_time_s, fenster& f, uint32_t* buf )
{
	UpdateCamera( delta_time_s, f );
	static bool go = false;
	if (GetAsyncKeyState( VK_SPACE )) go = true;
	if (go) UpdateBalls( delta_time_s );
	RebuildDynamic();
	tinybvh_parallel_for( jobs, XTILES * YTILES, [buf]( const uint32_t tile ) { TraceTile( buf, (int)tile ); } );
}

// Application Shutdown - save camera to file for next run.
void Shutdown()
{
	std::fstream s = std::fstream{ "camera.bin", s.binary | s.out };
	s.write( (char*)&eye, sizeof( eye ) );
	s.write( (char*)&view, sizeof( view ) );
}

#endif