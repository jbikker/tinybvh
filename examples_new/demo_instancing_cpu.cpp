// Instancing demo: two flocks of spaceships near the Moon; the small one hunts the large one. All ships share one BLAS. Each
// frame moves the ships, writes one matrix per ship and builds a new TLAS over them; see Tick. The Moon is a coarse sphere
// with a height map (BVH_Displaced). Four cameras take turns: an overview, on a hunter, on the Moon,
// and near a passing ship. Build using:
// Windows: cl /O2 /EHsc /std:c++17 /arch:AVX2 /I. /I.. demo_instancing_cpu.cpp user32.lib gdi32.lib
// Linux:   g++ -O2 -std=c++17 -mavx2 -mfma -pthread -I. -I.. demo_instancing_cpu.cpp -o demo_instancing_cpu -lX11
// Apple:   clang++ -O2 -std=c++17 -I. -I.. demo_instancing_cpu.cpp -o demo_instancing_cpu -framework Cocoa
// Ship: "Northstar fighter ship" by Mark Bai, sketchfab.com/bcfbox (CC BY 4.0, converted). Earth: Solar System Scope,
// solarsystemscope.com/textures (CC BY 4.0, clouds added). Moon and stars: NASA's Scientific Visualization Studio.

#define FENSTER_APP_IMPLEMENTATION // fenster opens the window and calls Init, Tick and Shutdown.
#define SCRWIDTH 960
#define SCRHEIGHT 720
#include "external/fenster.h" // Header-only, cross-platform graphics.
#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"
#define STB_IMAGE_IMPLEMENTATION // stb_image loads the images.
#include "external/stb_image.h"
#include <cmath> // sinf, cosf, atan2f, asinf, sqrtf, powf, floorf, log2f
#include <cstdio> // printf
#include <cstdlib> // exit
#include <fstream> // ifstream, to load the ship
#include <string> // string
#include <vector> // vector

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

static const int SHIPS = 512, HUNTERS = 128, SHOTS = 8; // ships 0..127 hunt the others
static const float PI = 3.14159265f, SHIP_SIZE = 0.005f; // the Moon has radius 1; a ship is 5 of its own units long
static const float RELIEF = 2; // the mountains are this many times too high
static const float SECONDS = 5; // per camera
static const bvhvec3 RED( 1, 0.06f, 0.04f ); // the light of a shot
static const bvhvec3 toSun = tinybvh_normalize( bvhvec3( 1, 0.35f, 0.5f ) ), SUN( 3.6f, 3.5f, 3.3f );

// An image with its smaller versions (mipmaps), in linear light.
struct Texture
{
	struct Level { int w, h; std::vector<bvhvec3> texels; };
	std::vector<Level> levels;
	void MakeLevels()
	{
		while (levels.back().w > 1 && levels.back().h > 1)
		{
			const Level& a = levels.back();
			Level b = { a.w / 2, a.h / 2, std::vector<bvhvec3>( (a.w / 2) * (a.h / 2) ) };
			for (int y = 0; y < b.h; y++) for (int x = 0; x < b.w; x++)
			{
				const bvhvec3* t = &a.texels[2 * x + 2 * y * a.w];
				b.texels[x + y * b.w] = 0.25f * (t[0] + t[1] + t[a.w] + t[a.w + 1]);
			}
			levels.push_back( b );
		}
	}
	bvhvec3 Sample( float u, float v, const float texelSize ) const // bilinear; texelSize: the size of a pixel, in uv
	{
		const float lod = log2f( tinybvh_max( 1.0f, texelSize * levels[0].w ) );
		const Level& l = levels[tinybvh_min( (int)(lod + 0.5f), (int)levels.size() - 1 )];
		u = u * l.w - 0.5f, v = v * l.h - 0.5f;
		const int x = (int)floorf( u ), y = (int)floorf( v );
		const float fx = u - x, fy = v - y;
		auto at = [&]( const int i, const int j ) { return l.texels[((i % l.w) + l.w) % l.w + (((j % l.h) + l.h) % l.h) * l.w]; };
		return (1 - fy) * ((1 - fx) * at( x, y ) + fx * at( x + 1, y )) + fy * ((1 - fx) * at( x, y + 1 ) + fx * at( x + 1, y + 1 ));
	}
};

static std::string Find( const std::string& file ) // in ./, ../ or ../../
{
	for (const char* p : { "", "../", "../../" }) if (std::ifstream( p + ("testdata/instancing/" + file) )) return p + ("testdata/instancing/" + file);
	printf( "testdata/instancing/%s: not found\n", file.c_str() );
	exit( 1 );
}
static Texture Load( const char* file, const bool linear = false ) // linear: the image holds numbers, not a colour
{
	int w, h, n;
	stbi_ldr_to_hdr_gamma( linear ? 1.0f : 2.2f );
	float* d = stbi_loadf( Find( file ).c_str(), &w, &h, &n, 3 );
	Texture t;
	t.levels.push_back( { w, h, std::vector<bvhvec3>( (bvhvec3*)d, (bvhvec3*)d + w * h ) } );
	stbi_image_free( d ), t.MakeLevels();
	return t;
}

// The scene.
struct Vertex { bvhvec3 P, N; float u, v; };
struct Material { Texture color, metal; }; // metal: green is roughness, blue is metal
static std::vector<Vertex> shipVertices;
static std::vector<bvhvec4> shipTriangles; // three corners per triangle, for the BVH
static std::vector<uint32_t> shipIndices;
static std::vector<uint8_t> shipMaterial; // per triangle
static Material materials[4];
static Texture moonColor, earth, sky;
static BVH_Displaced moonBVH;
static BVH8_CPU shipBVH;
static BVHBase* blasses[] = { &moonBVH, &shipBVH };
static std::vector<BLASInstance> instances; // 0: the Moon; 1 and up: the ships
static BVH tlas;

struct Ship { bvhvec3 P, V, up, force; int neighbours; };
static std::vector<Ship> ships( SHIPS );
struct Shot { bvhvec3 P, V; float life; }; // life: seconds until it reaches its target
static Shot shots[SHOTS];
static float now = 0; // seconds since the start

static void MakeMoon()
{
	int w, h, n;
	uint16_t* map = stbi_load_16( Find( "moon_height.png" ).c_str(), &w, &h, &n, 1 );
	std::vector<float> heights( w * h ); // bottom row first
	for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) heights[x + (h - 1 - y) * w] = map[x + y * w] / 65535.0f;
	for (int x = 0; x < w; x++) heights[x] = heights[x + (h - 1) * w] = 0.3f; // one height at each pole
	stbi_image_free( map );
	const int U = 128, V = 64; // the coarse sphere
	std::vector<bvhvec4> P;
	std::vector<bvhvec3> N;
	std::vector<bvhvec2> uv;
	std::vector<uint32_t> index;
	for (int y = 0; y <= V; y++) for (int x = 0; x <= U; x++)
	{
		const float a = 2 * PI * ((float)(x % U) / U - 0.5f), b = PI * ((float)y / V - 0.5f), r = y % V ? cosf( b ) : 0;
		N.push_back( bvhvec3( r * cosf( a ), sinf( b ), -r * sinf( a ) ) ), P.push_back( bvhvec4( N.back(), 0 ) );
		uv.push_back( bvhvec2( (float)x / U, (float)y / V ) );
		const uint32_t i = x + y * (U + 1);
		if (x == U || y == V) continue;
		if (y > 0) index.insert( index.end(), { i, i + 1, i + U + 2 } );
		if (y < V - 1) index.insert( index.end(), { i, i + U + 2, i + U + 1 } );
	}
	// The map holds half metres above 10 km below the Moon's mean radius of 1737.4 km.
	moonBVH.displacementSettings.heightScale = RELIEF * 65535 * 0.5f / 1737400;
	moonBVH.displacementSettings.heightOffset = RELIEF * -10000.0f / 1737400;
	moonBVH.displacementSettings.level = 5; // 4^5 small triangles in each large one
	moonBVH.displacementSettings.curvedBase = true; // so it is round between the corners
	moonBVH.Build( P.data(), N.data(), uv.data(), (uint32_t)P.size(), index.data(), (uint32_t)index.size() / 3, heights.data(), w, h );
	printf( "Moon: %zu triangles, displaced to %.1f million, %.0f MB\n", index.size() / 3, index.size() / 3 * 1024 / 1e6f, moonBVH.Bytes() / 1e6f );
}

static void LoadShip()
{
	std::ifstream f( Find( "ship.bin" ), std::ios::binary );
	uint32_t size[2]; // vertices, triangles
	f.read( (char*)size, 8 );
	shipVertices.resize( size[0] ), shipIndices.resize( size[1] * 3 ), shipMaterial.resize( size[1] );
	f.read( (char*)shipVertices.data(), size[0] * sizeof( Vertex ) );
	f.read( (char*)shipIndices.data(), size[1] * 12 ), f.read( (char*)shipMaterial.data(), size[1] );
	for (uint32_t i : shipIndices) shipTriangles.push_back( bvhvec4( shipVertices[i].P, 0 ) );
	shipBVH.Build( shipTriangles.data(), size[1] );
	printf( "Ship: %u triangles, %d times\n", size[1], SHIPS );
	materials[0] = { Load( "ship0_color.jpg" ), Load( "ship0_metal.png", true ) };
	materials[1] = { Load( "ship1_color.png" ), Load( "ship1_metal.png", true ) };
	materials[2] = { Load( "ship2_color.png" ), Load( "ship2_metal.png", true ) };
	materials[3] = { Load( "ship3_color.jpg" ), Load( "ship3_metal.png", true ) };
}

// The route of the large flock: loops over the sunny side, with a climb to 3.6 times the Moon's radius every 40 s.
static bvhvec3 Route( const float time )
{
	static const bvhvec3 C = tinybvh_normalize( bvhvec3( 0.6f, 0.3f, 0.8f ) );
	static const bvhvec3 X = tinybvh_normalize( tinybvh_cross( bvhvec3( 0, 1, 0 ), C ) ), Y = tinybvh_cross( C, X );
	const float a = (time - 4) * 2 * PI / (8 * SECONDS), climb = powf( 0.5f + 0.5f * cosf( a ), 14 ), wide = 1 - 0.7f * climb;
	return (1.2f + 2.4f * climb) * tinybvh_normalize( C + wide * (1.1f * sinf( 2 * a ) * X + 0.5f * sinf( 3 * a ) * Y) );
}
static bvhvec3 Goal( const int ship, const float time ) { return Route( ship < HUNTERS ? time - 1.3f : time ); } // hunters follow

static float Random() // -1..1
{
	static uint32_t seed = 0x12345678;
	seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5;
	return seed * 4.6566129e-10f - 1;
}

void Init()
{
	MakeMoon(), LoadShip();
	moonColor = Load( "moon_color.jpg" ), earth = Load( "earth.jpg" ), sky = Load( "sky.hdr" );
	for (Texture::Level& l : sky.levels) for (bvhvec3& c : l.texels) c = c * (2.4f * c.y / (c.y + 0.35f)); // a darker background
	for (int i = 0; i < SHIPS; i++)
	{
		Ship& s = ships[i];
		s.P = Goal( i, 0 ) + 0.2f * bvhvec3( Random(), Random(), Random() ), s.V = 10 * (Goal( i, 0.1f ) - Goal( i, 0 ));
		s.up = tinybvh_normalize( s.P ), s.neighbours = 0;
	}
	instances.push_back( BLASInstance( 0 ) );
	for (int i = 0; i < SHIPS; i++) instances.push_back( BLASInstance( 1 ) );
}

// Boids: each ship looks at the ships near it, at the route of its flock, and at the Moon.
static void MoveShips( const float dt )
{
	now += dt;
	tinybvh_parallel_for( tlas.context, SHIPS, [&]( uint32_t i )
	{
		Ship& s = ships[i];
		bvhvec3 sumP( 0 ), sumV( 0 ), apart( 0 );
		int n = 0;
		for (int j = 0; j < SHIPS; j++) if (j != (int)i)
		{
			const Ship& o = ships[j];
			const bool friends = (j < HUNTERS) == (i < HUNTERS);
			const bvhvec3 d = o.P - s.P;
			const float d2 = tinybvh_dot( d, d ), space = friends ? 0.07f : 0.15f;
			if (d2 < space * space) apart += d * (-1 / (d2 + 1e-5f));
			if (friends && d2 < 0.3f * 0.3f) sumP += o.P, sumV += o.V, n++;
		}
		s.force = apart * 0.02f; // separation: don't get too close, and stay away from the other flock
		if (n > 0) s.force += (sumP * (1.0f / n) - s.P) * 0.6f; // cohesion: stay together
		if (n > 0) s.force += (sumV * (1.0f / n) - s.V) * 1.2f; // alignment: fly the same way
		const bvhvec3 goal = Goal( i, now ), goalV = 10 * (Goal( i, now + 0.1f ) - goal), out = tinybvh_normalize( s.P );
		const float r = tinybvh_length( s.P ), wanted = tinybvh_length( goal ) * (0.95f + 0.1f * (i % 32) / 32); // in layers
		const bvhvec3 to = goal - s.P, ahead = to - tinybvh_dot( to, out ) * out;
		s.force += ahead * (1.0f / tinybvh_max( 1.0f, 3 * tinybvh_length( ahead ) )) + 0.5f * (goalV - s.V); // follow the route
		s.force += 0.2f * bvhvec3( sinf( 9 * s.P.y + now ), sinf( 9 * s.P.z + now ), sinf( 9 * s.P.x + now ) ); // swirl a bit
		s.force += out * (3 * (wanted - r) - tinybvh_dot( s.V, s.V ) / r); // at the wanted height
		if (r < 1.08f) s.force += out * (20 * (1.08f - r)); // but do not fly into the Moon
		s.neighbours = n;
	} );
	for (Ship& s : ships)
	{
		s.V += dt * s.force, s.P += dt * s.V;
		s.up = tinybvh_normalize( s.up + 3 * dt * (tinybvh_normalize( s.P ) + 4 * s.force - s.up) ); // lean into a turn
	}
}

// Whenever a shot is done, a random hunter fires a new one at a ship in front of it.
static void MoveShots( const float dt )
{
	static const float SPEED = 0.8f;
	static float wait = 0;
	wait -= dt;
	for (Shot& s : shots)
	{
		s.P += dt * s.V, s.life -= dt;
		if (s.life > 0 || wait > 0) continue;
		const Ship& a = ships[(int)(fabsf( Random() ) * 0.999f * HUNTERS)];
		const Ship& b = ships[HUNTERS + (int)(fabsf( Random() ) * 0.999f * (SHIPS - HUNTERS))];
		const bvhvec3 d = b.P - a.P;
		const float l = tinybvh_length( d ), t = l / SPEED;
		if (l > 1.4f || tinybvh_dot( d, a.V ) < 0.7f * l * tinybvh_length( a.V )) continue;
		s.V = a.V + SPEED * tinybvh_normalize( d + t * (b.V - a.V) ); // aim at where it will be
		s.P = a.P + 4 * SHIP_SIZE * tinybvh_normalize( s.V ), s.life = t, wait = 0.08f;
	}
}

// One matrix per ship, then a new TLAS over all of them. The BLASes stay as they are.
static void BuildTLAS()
{
	for (int i = 0; i < SHIPS; i++)
	{
		const Ship& s = ships[i];
		const bvhvec3 x = tinybvh_normalize( s.V ), z = tinybvh_normalize( tinybvh_cross( x, s.up ) ), y = tinybvh_cross( z, x );
		bvhmat4& M = instances[i + 1].transform; // the columns: ahead, up, right, position
		for (int r = 0; r < 3; r++)
			M[r * 4] = x[r] * SHIP_SIZE, M[r * 4 + 1] = y[r] * SHIP_SIZE, M[r * 4 + 2] = z[r] * SHIP_SIZE, M[r * 4 + 3] = s.P[r];
	}
	tlas.Build( instances.data(), (uint32_t)instances.size(), blasses, 2 );
}

// The four cameras. At each switch we pick a ship with many others around it.
struct Camera { bvhvec3 eye, ahead, up; float zoom; }; // a small zoom would stretch the Earth near the corners
static bvhvec3 Later( const int ship, const float t ) // about where it is after t seconds
{
	return ships[ship].P + Goal( ship, now + t ) - Goal( ship, now );
}
static Camera MoveCamera()
{
	static int current = -1, pick = 0;
	static Camera c;
	const int turn = (int)(now / SECONDS), type = turn & 3;
	const bool start = turn != current;
	if (start)
	{
		current = turn;
		float best = -1e30f;
		for (int i = 0; i < (type == 1 ? HUNTERS : SHIPS); i++)
		{
			const Ship& s = ships[i];
			float value = (float)s.neighbours - (type == 1 ? 0 : 300 * fabsf( tinybvh_length( Later( i, SECONDS / 2 ) ) - 1.12f )); // near the Moon
			if (type == 1) for (const Ship& o : ships) // on a hunter: with many ships in front of it
			{
				const bvhvec3 d = o.P - s.P;
				const float l = tinybvh_length( d );
				if (l < 0.8f && tinybvh_dot( d, s.V ) > 0.9f * l * tinybvh_length( s.V )) value += 3;
			}
			if (value > best) best = value, pick = i;
		}
	}
	const Ship& s = ships[pick];
	const bvhvec3 forward = tinybvh_normalize( s.V );
	if (type == 0) // the overview
	{
		const float a = 1.42f + 0.05f * sinf( 0.1f * now );
		c.eye = bvhvec3( 7.5f * cosf( a ), 1.65f, 7.5f * sinf( a ) ), c.up = bvhvec3( 0, 1, 0 ), c.zoom = 3.2f;
		c.ahead = tinybvh_normalize( 0.25f * Route( now ) - c.eye );
	}
	else if (type == 1) // just in front of a ship
		c.eye = s.P + 2.7f * SHIP_SIZE * forward, c.ahead = tinybvh_normalize( forward - 0.2f * s.up ), c.up = s.up, c.zoom = 2;
	else if (type == 2) // on the Moon, looking up at the ships that pass by
	{
		if (start)
		{
			const bvhvec3 p = Later( pick, SECONDS / 2 ), side = tinybvh_normalize( tinybvh_cross( p, s.V ) );
			c.up = tinybvh_normalize( p + 0.12f * side ), c.zoom = 1.8f;
			Ray down( c.up * 1.1f, -c.up );
			moonBVH.Intersect( down );
			c.eye = c.up * (1.1f - down.hit.t + 0.008f);
		}
		const bvhvec3 d = tinybvh_normalize( s.P - c.eye );
		c.ahead = tinybvh_normalize( d + tinybvh_max( 0.0f, 0.3f - tinybvh_dot( d, c.up ) ) * c.up ); // the horizon stays low
	}
	else if (type == 3) // a quarter of the Moon's radius above it, following a ship that passes by
	{
		if (start)
		{
			const bvhvec3 p = Later( pick, SECONDS / 2 ), side = tinybvh_normalize( tinybvh_cross( p, s.V ) );
			c.eye = 1.25f * tinybvh_normalize( p + 0.08f * side ), c.up = tinybvh_normalize( c.eye );
		}
		const bvhvec3 d = tinybvh_normalize( s.P - c.eye );
		c.ahead = tinybvh_normalize( d - tinybvh_max( 0.0f, 0.35f + tinybvh_dot( d, c.up ) ) * c.up ), c.zoom = 2.2f; // keep the Moon in view
	}
	return c;
}

static float Noise( const bvhvec3& p ) // smooth, 0..1
{
	const bvhvec3 f( floorf( p.x ), floorf( p.y ), floorf( p.z ) ), d = p - f, k = d * d * (bvhvec3( 3 ) - 2 * d);
	float sum = 0;
	for (int i = 0; i < 8; i++)
	{
		const int x = i & 1, y = (i >> 1) & 1, z = i >> 2;
		uint32_t h = ((int)f.x + x) * 73856093u ^ ((int)f.y + y) * 19349663u ^ ((int)f.z + z) * 83492791u;
		h = (h ^ (h >> 13)) * 1274126177u, h ^= h >> 16;
		sum += (x ? k.x : 1 - k.x) * (y ? k.y : 1 - k.y) * (z ? k.z : 1 - k.z) * (h & 0xffff) / 65535.0f;
	}
	return sum;
}

// The red light of the shots on a surface, without shadows.
static bvhvec3 ShotLight( const bvhvec3& P, const bvhvec3& N )
{
	float sum = 0;
	for (const Shot& s : shots) if (s.life > 0)
	{
		const bvhvec3 L = s.P - P;
		const float d2 = tinybvh_dot( L, L ) + 1e-5f;
		sum += 0.008f * tinybvh_max( 0.0f, tinybvh_dot( N, L ) ) / (d2 * sqrtf( d2 ));
	}
	return sum * RED;
}

// The shots themselves: short glowing lines, at least a few pixels wide.
static bvhvec3 Glow( const Ray& ray, const float pixel )
{
	float sum = 0;
	for (const Shot& s : shots) if (s.life > 0)
	{
		const bvhvec3 A = tinybvh_normalize( s.V ), w = s.P - ray.O; // the point on the line that is closest to the ray
		const float b = tinybvh_dot( ray.D, A ), k = (b * tinybvh_dot( w, ray.D ) - tinybvh_dot( w, A )) / (1.0001f - b * b);
		const bvhvec3 q = w + tinybvh_clamp( k, -0.03f, 0.0f ) * A;
		const float t = tinybvh_dot( q, ray.D ), r = tinybvh_max( 0.001f, 1.2f * pixel * t );
		if (t < 0 || t > ray.hit.t) continue;
		const bvhvec3 d = q - t * ray.D;
		const float f = r * r / (r * r + tinybvh_dot( d, d ));
		sum += 6 * f * f;
	}
	return sum * RED;
}

// The light along a ray. pixel: the size of a pixel at distance 1.
static bvhvec3 Trace( Ray& ray, const float pixel )
{
	const bvhvec3 D = ray.D;
	tlas.Intersect( ray );
	if (ray.hit.t == BVH_FAR)
	{
		static const bvhvec3 EARTH( -69, -3, -155 ); // far away and round: we don't need a BVH for it
		static const float R = 3.67f; // the real size; the real distance is 221
		const bvhvec3 o = ray.O - EARTH;
		const float b = tinybvh_dot( o, D ), d = b * b - tinybvh_dot( o, o ) + R * R;
		if (d > 0 && b < 0)
		{
			const bvhvec3 N = (o + (-b - sqrtf( d )) * D) * (1 / R);
			const float u = 0.5f + atan2f( -N.z, N.x ) / (2 * PI), v = 0.5f - asinf( tinybvh_clamp( N.y, -1.0f, 1.0f ) ) / PI;
			const float edge = powf( 1 + tinybvh_dot( N, D ), 3 ); // the blue air
			const bvhvec3 c = earth.Sample( u, v, pixel * 170 / (2 * PI * R) ) + edge * bvhvec3( 0.15f, 0.35f, 0.8f );
			return c * SUN * (0.4f * tinybvh_max( 0.0f, tinybvh_dot( N, toSun ) + 0.05f ));
		}
		return sky.Sample( 0.5f + atan2f( D.z, D.x ) / (2 * PI), 0.5f - asinf( tinybvh_clamp( D.y, -1.0f, 1.0f ) ) / PI, 0 );
	}
	const bvhvec3 P = ray.O + ray.hit.t * D, out = tinybvh_normalize( P );
	const float size = pixel * ray.hit.t; // of the pixel, there
	if (ray.hit.inst == 0) // the Moon
	{
		const float u = 0.5f + atan2f( -out.z, out.x ) / (2 * PI), v = 0.5f - asinf( tinybvh_clamp( out.y, -1.0f, 1.0f ) ) / PI;
		bvhvec3 N = moonBVH.GetShadingNormal( ray ), color = moonColor.Sample( u, v, size / (2 * PI) );
		const bvhvec3 G = moonBVH.GetNormal( ray );
		// Up close the maps are too coarse: add small bumps, but none that are smaller than a pixel.
		for (float f = 300, a = 0.45f; f < 60000 && f * size < 0.5f; f *= 2.3f, a *= 0.85f)
		{
			const bvhvec3 q = P * f;
			const float n = Noise( q ), e = 0.1f, k = a * tinybvh_min( 1.0f, 2 - 4 * f * size );
			const bvhvec3 slope( Noise( q + bvhvec3( e, 0, 0 ) ) - n, Noise( q + bvhvec3( 0, e, 0 ) ) - n, Noise( q + bvhvec3( 0, 0, e ) ) - n );
			N = N - (k / e) * (slope - tinybvh_dot( slope, N ) * N), color = color * (1 + 0.35f * k * (n - 0.5f));
		}
		N = tinybvh_normalize( N );
		const bvhvec3 red = ShotLight( P, N );
		const float d = tinybvh_dot( N, toSun );
		if (d <= 0 || tlas.IsOccluded( Ray( P + 0.0003f * G, toSun ) )) return color * (red + bvhvec3( 0.012f ));
		return color * (SUN * d + red + bvhvec3( 0.012f ));
	}
	// A ship: interpolate the corners of the triangle, then turn the normal with the ship.
	const uint32_t* i = &shipIndices[ray.hit.prim * 3];
	const Vertex& a = shipVertices[i[0]], & b = shipVertices[i[1]], & c = shipVertices[i[2]];
	const float u = ray.hit.u, v = ray.hit.v, w = 1 - u - v;
	bvhvec3 N = tinybvh_normalize( tinybvh_transform_vector( w * a.N + u * b.N + v * c.N, instances[ray.hit.inst].transform ) );
	bvhvec3 G = tinybvh_normalize( tinybvh_transform_vector( tinybvh_cross( b.P - a.P, c.P - a.P ), instances[ray.hit.inst].transform ) );
	if (tinybvh_dot( G, D ) > 0) G = -G;
	if (tinybvh_dot( N, G ) < 0) N = -N;
	const float s = w * a.u + u * b.u + v * c.u, t = w * a.v + u * b.v + v * c.v, texel = size / (SHIP_SIZE * 5);
	const Material& m = materials[shipMaterial[ray.hit.prim]];
	const bvhvec3 color = m.color.Sample( s, t, texel ), metal = m.metal.Sample( s, t, texel );
	const bvhvec3 diffuse = color * (1 - metal.z), F0 = bvhvec3( 0.04f * (1 - metal.z) ) + metal.z * color;
	const bvhvec3 local = w * a.P + u * b.P + v * c.P; // in the ship's own space: to find the inside of the engine, which glows
	const bool engine = local.x < -1.7f && (local.y - 0.25f) * (local.y - 0.25f) + local.z * local.z < 0.15f * 0.15f;
	bvhvec3 light = engine ? bvhvec3( 0.6f, 1.4f, 3 ) : bvhvec3( 0 );
	// Sunlight that comes back from the Moon, and a little from all sides.
	const float moonlight = 0.5f * tinybvh_max( 0.0f, tinybvh_dot( out, toSun ) ) * (0.5f - 0.5f * tinybvh_dot( N, out ));
	light += (diffuse + F0) * (ShotLight( P, N ) + bvhvec3( moonlight + 0.03f ));
	const float d = tinybvh_dot( N, toSun );
	if (d > 0 && !tlas.IsOccluded( Ray( P + 0.0001f * G, toSun ) ))
	{
		const bvhvec3 H = tinybvh_normalize( toSun - D ); // GGX highlights
		const float h = tinybvh_max( 0.0f, tinybvh_dot( N, H ) ), r = tinybvh_max( 0.25f, metal.y ), r4 = r * r * r * r, q = h * h * (r4 - 1) + 1;
		light += SUN * (diffuse + F0 * (r4 / (4 * q * q))) * d;
	}
	return light;
}

void Tick( float deltaTime, fenster&, uint32_t* buf ) // deltaTime: seconds since the previous frame
{
	for (float t = tinybvh_min( deltaTime, 0.5f ); t > 0; t -= 0.04f) MoveShips( tinybvh_min( t, 0.04f ) ), MoveShots( tinybvh_min( t, 0.04f ) );
	BuildTLAS();
	const Camera c = MoveCamera();
	const bvhvec3 right = tinybvh_normalize( tinybvh_cross( c.ahead, c.up ) ), up = tinybvh_cross( right, c.ahead );
	tinybvh_parallel_for( tlas.context, SCRHEIGHT, [&]( uint32_t y ) { for (int x = 0; x < SCRWIDTH; x++)
	{
		bvhvec3 sum( 0 );
		for (int i = 0; i < 4; i++) // 4 rays per pixel
		{
			const float dx = (i & 1) * 0.5f + (i >> 1) * 0.25f + 0.125f, dy = (i >> 1) * 0.5f + (i & 1) * 0.25f + 0.125f;
			const float px = ((x + dx) * 2 - SCRWIDTH) / SCRHEIGHT, py = 1 - (y + dy) / SCRHEIGHT * 2;
			const float pixel = 2 / (c.zoom * SCRHEIGHT);
			Ray ray( c.eye, tinybvh_normalize( c.zoom * c.ahead + px * right + py * up ) );
			const bvhvec3 l = Trace( ray, pixel ); // sets the distance in the ray, for Glow
			sum += tinybvh_min( l + Glow( ray, pixel ), bvhvec3( 2 ) );
		}
		auto tone = []( float q ) { return (uint32_t)(255 * tinybvh_min( 1.0f, powf( q / (1 + 0.25f * q) * 1.15f, 1 / 2.2f ) )); };
		sum *= 0.25f, buf[x + y * SCRWIDTH] = (tone( sum.x ) << 16) + (tone( sum.y ) << 8) + tone( sum.z );
	} } );
}

void Shutdown() {}
