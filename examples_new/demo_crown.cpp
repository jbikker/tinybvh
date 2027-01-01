// Path tracing demo: the Austrian Imperial Crown on a white cloth with long, soft hairs. One TLAS holds three kinds
// of geometry: triangles in a BVH4_CPU, Bezier curves for the hairs in a BVH_Hair, and pearls, which are ellipsoids, as
// custom primitives in a BVH. Rendered on the CPU.
// SPACE shows the next view; the image gets better as long as the view stays.
// Needs testdata/crown.z. tools/pack_crown.cpp makes it from the crown of github.com/mmp/pbrt-v4-scenes.
// Model courtesy of Martin Lubich, www.loramel.net.
// Build using:
// Windows: cl /O2 /EHsc /std:c++17 /arch:AVX2 /I. /I.. demo_crown.cpp user32.lib gdi32.lib
// Linux:   g++ -O2 -std=c++17 -mavx2 -mfma -pthread -I. -I.. demo_crown.cpp -o demo_crown -lX11
// Apple:   clang++ -O2 -std=c++17 -I. -I.. demo_crown.cpp -o demo_crown -framework Cocoa

#define FENSTER_APP_IMPLEMENTATION // fenster opens the window and calls Init, Tick and Shutdown.
#define SCRWIDTH 960
#define SCRHEIGHT 720
#include "external/fenster.h" // Header-only, cross-platform graphics.
#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"
#define STB_IMAGE_IMPLEMENTATION // stb_image unpacks the crown and its textures.
#include "external/stb_image.h"
#include <cmath> // sinf, cosf, powf, expf, sqrtf, floorf, atan2f
#include <cstdio> // printf
#include <cstdlib> // exit
#include <cstring> // memcpy
#include <fstream> // ifstream, to load the crown
#include <string> // string
#include <vector> // vector

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

static const float PI = 3.14159265f;

struct Random // xorshift
{
	uint32_t s;
	Random( const uint32_t seed ) // a hash, so that seeds that are close give unrelated numbers
	{
		s = (seed ^ 61) ^ (seed >> 16), s *= 9, s ^= s >> 4, s *= 0x27d4eb2d, s ^= s >> 15, s += s == 0;
	}
	float operator()() { s ^= s << 13, s ^= s >> 17, s ^= s << 5; return (s >> 8) * (1.0f / 16777216.0f); }
	float operator()( const float a, const float b ) { return a + (b - a) * (*this)(); }
};

// ---- The crown ----

struct Texture
{
	int w = 0, h = 0;
	std::vector<bvhvec3> texels; // linear light: the square of what the file holds
	bvhvec3 Color( const bvhvec2& uv ) const
	{
		const int x = (int)((uv.x - floorf( uv.x )) * w), y = (int)((uv.y - floorf( uv.y )) * h);
		return texels[tinybvh_min( x, w - 1 ) + tinybvh_min( y, h - 1 ) * w];
	}
};

enum Kind { GOLD, DIFFUSE, COATED, STONE }; // COATED: diffuse with a thin layer of varnish
struct Material
{
	const char* name; // in crown.z
	Kind kind;
	bvhvec3 color; // STONE: how fast it absorbs light, per unit of length
	float rough = 0.05f; // GOLD: 0 for a mirror
	Texture texture = {}; // GOLD: a mask, white for gold, black for enamel of this color; others: times this color
};
static const bvhvec3 ENAMEL( 0.6f, 0.025f, 0.025f );
static Material materials[] = {
	{ "gold", GOLD, ENAMEL }, // all materials that are not in this list
	{ "pearl", COATED, { 0.65f, 0.6f, 0.6f } }, { "pearl_rosetta", COATED, { 0.65f, 0.6f, 0.6f } },
	{ "pearl_rosetta_tray_front_normal", COATED, { 0.65f, 0.6f, 0.6f } },
	{ "crack", DIFFUSE, { 0.8f, 0.8f, 0.8f } }, { "velvet", DIFFUSE, { 0.15f, 0.0015f, 0.0015f } },
	{ "mitra_inlay", COATED, { 1.5f, 1.5f, 1.5f } }, { "arc_rosetta_red", COATED, ENAMEL },
	{ "mitra_right_front", GOLD, ENAMEL, 0.2f }, { "mitra_right_back", GOLD, ENAMEL, 0.2f },
	{ "bl_clamp_a", GOLD, ENAMEL }, { "b_lily_arc", GOLD, ENAMEL }, { "gold_lower_arc", GOLD, ENAMEL },
	{ "gold_upper_arc", GOLD, ENAMEL }, { "socket_clamp", GOLD, ENAMEL }, { "socket_clamp1", GOLD, ENAMEL },
	{ "rosetta_deco_deco_mask.png", GOLD, { 0.7f, 0.7f, 0.7f } },
	{ "big_ruby", STONE, { 0.3f, 9, 8 } }, { "small_ruby", STONE, { 0.3f, 14, 12 } },
	{ "saphire", STONE, { 2.2f, 1.1f, 0.12f } }, { "zirkon", STONE, { 0.1f, 0.1f, 0.1f } },
	{ "diamond", STONE, { 0.1f, 0.1f, 0.1f } }, { "diamond_tray_normal_SPEC.", STONE, { 0.1f, 0.1f, 0.1f } } };
static uint8_t FindMaterial( const char* name )
{
	const int n = sizeof( materials ) / sizeof( Material );
	for (int i = 1; i < n; i++) if (!strcmp( name, materials[i].name )) return (uint8_t)i;
	return 0;
}

struct Mesh // indexed triangles
{
	std::vector<bvhvec4> P;
	std::vector<bvhvec3> N;
	std::vector<bvhvec2> uv;
	std::vector<uint32_t> index;
	std::vector<uint8_t> material; // per triangle
};
struct Light { bvhvec3 corner, side1, side2, N; float area; };
static Mesh crown, cloth;
static std::vector<Light> lights;

struct Pearl // an ellipsoid; ToUnit makes it a unit sphere around the origin
{
	bvhvec3 center;
	float a, b, c, d, e, f;
	bvhvec3 ToUnit( const bvhvec3& v ) const { return bvhvec3( a * v.x + b * v.y + c * v.z, d * v.y + e * v.z, f * v.z ); }
	bvhvec3 Normal( const bvhvec3& p ) const
	{
		const bvhvec3 u = ToUnit( p - center );
		return tinybvh_normalize( bvhvec3( a * u.x, b * u.x + d * u.y, c * u.x + e * u.y + f * u.z ) );
	}
};
static std::vector<Pearl> pearls;

// TinyBVH calls these three functions for the pearls: bounds for the build, the nearest hit, and any hit.
static void PearlBounds( const uint32_t i, bvhvec3& lo, bvhvec3& hi, void* )
{
	const Pearl& p = pearls[i]; // the inverse of ToUnit has these rows: (A, B, C), (0, D, E) and (0, 0, F)
	const float A = 1 / p.a, D = 1 / p.d, F = 1 / p.f, B = -p.b * A * D, E = -p.e * D * F, C = (p.b * p.e * D - p.c) * A * F;
	const bvhvec3 h = 1.0001f * bvhvec3( sqrtf( A * A + B * B + C * C ), sqrtf( D * D + E * E ), F );
	lo = p.center - h, hi = p.center + h;
}
static bool PearlHit( const Ray& ray, const uint32_t i, float& t )
{
	const bvhvec3 O = pearls[i].ToUnit( ray.O - pearls[i].center ), D = pearls[i].ToUnit( ray.D ); // t stays the same
	const float a = 1 / tinybvh_dot( D, D ), b = tinybvh_dot( O, D ) * a;
	const bvhvec3 nearest = O - b * D; // of the points on the ray, to the origin
	const float h = (1 - tinybvh_dot( nearest, nearest )) * a;
	if (h <= 0) return false;
	t = -b - sqrtf( h );
	if (t <= 0) t = -b + sqrtf( h ); // from the inside
	return t > 0 && t < ray.hit.t;
}
static bool PearlIntersect( Ray& ray, const uint32_t i, void* )
{
	float t;
	if (!PearlHit( ray, i, t )) return false;
	ray.hit.t = t, ray.hit.prim = i;
	return true;
}
static bool PearlOccluded( const Ray& ray, const uint32_t i, void* ) { float t; return PearlHit( ray, i, t ); }

struct Shape { uint32_t vertices, triangles; bvhvec3 corner; float step; };
struct Copy { bvhmat4 T; uint32_t shape; char material[32]; }; // a shape, moved and turned

static const uint8_t* in; // where we are in the unpacked file
template <class T> static std::vector<T> List()
{
	uint32_t n;
	memcpy( &n, in, 4 );
	std::vector<T> v( n );
	memcpy( v.data(), in + 4, n * sizeof( T ) ), in += 4 + n * sizeof( T );
	return v;
}
static std::vector<int> Numbers() // 24 bits each: first all low bytes, then the middle ones, then the high ones
{
	uint32_t n;
	memcpy( &n, in, 4 ), in += 4;
	std::vector<int> v( n );
	for (uint32_t i = 0; i < n; i++) v[i] = in[i] + (in[i + n] << 8) + (in[i + 2 * n] << 16);
	in += 3 * n;
	return v;
}

static void LoadCrown() // tools/pack_crown.cpp describes the file
{
	std::string z;
	for (const char* p : { "", "../", "../../" }) if (z.empty())
	{
		std::ifstream file( p + std::string( "testdata/crown.z" ), std::ios::binary );
		z.assign( std::istreambuf_iterator<char>( file ), std::istreambuf_iterator<char>() );
	}
	if (z.empty()) printf( "testdata/crown.z not found\n" ), exit( 1 );
	int size = 0;
	uint8_t* data = (uint8_t*)stbi_zlib_decode_malloc_guesssize( z.data(), (int)z.size(), 32 << 20, &size );
	uint32_t a = 1, b = 0, sum = 0; // the checksum that ends the file; stb_image doesn't look at it
	for (int i = 0; i < size; i++) a = (a + data[i]) % 65521, b = (b + a) % 65521;
	for (size_t i = z.size() < 4 ? 0 : z.size() - 4; i < z.size(); i++) sum = (sum << 8) + (uint8_t)z[i];
	if (!data || sum != (b << 16) + a) printf( "testdata/crown.z is damaged: get it again\n" ), exit( 1 );
	in = data;
	lights = List<Light>(), pearls = List<Pearl>();
	const std::vector<Shape> shapes = List<Shape>();
	const std::vector<Copy> copies = List<Copy>();
	std::vector<int> corner[3], delta[7]; // of all triangles; of all vertices: position, normal and uv, minus a guess
	for (std::vector<int>& c : corner) c = Numbers();
	for (std::vector<int>& d : delta) d = Numbers();
	std::vector<Mesh> meshes;
	uint32_t t = 0, v = 0;
	for (const Shape& s : shapes)
	{
		Mesh m;
		std::vector<int> q[7]; // the numbers that delta stands for
		int last[3] = {}, n[3]; // the previous triangle and this one
		for (const uint32_t end = t + s.triangles; t < end; t++, memcpy( last, n, 12 )) for (int k = 0; k < 3; k++)
		{
			// 0: a new vertex; 1..3: one of the previous triangle; more: an older one.
			const int c = corner[k][t], count = (int)q[0].size();
			n[k] = c == 0 ? count : c < 4 ? last[c - 1] : count + 3 - c, m.index.push_back( n[k] );
			if (c) continue;
			// The guess is the previous vertex, or a parallelogram over the edge that we share with the previous triangle.
			const bool shared = k == 2 && corner[0][t] && corner[0][t] < 4 && corner[1][t] && corner[1][t] < 4;
			const int other = last[0] + last[1] + last[2] - n[0] - n[1];
			for (int i = 0; i < 7; i++)
			{
				const int d = delta[i][v], guess = shared ? q[i][n[0]] + q[i][n[1]] - q[i][other] : count ? q[i].back() : 0;
				q[i].push_back( guess + (d & 1 ? -(d + 1) / 2 : d / 2) );
			}
			v++;
		}
		for (uint32_t i = 0; i < s.vertices; i++)
		{
			m.P.push_back( s.corner + s.step * bvhvec3( (float)q[0][i], (float)q[1][i], (float)q[2][i] ) );
			bvhvec3 N( q[3][i] / 2047.0f, q[4][i] / 2047.0f, 0 ); // a point on an octahedron, unfolded
			N.z = 1 - fabsf( N.x ) - fabsf( N.y );
			const float fold = tinybvh_max( 0.0f, -N.z );
			N.x += N.x < 0 ? fold : -fold, N.y += N.y < 0 ? fold : -fold;
			m.N.push_back( N ), m.uv.push_back( bvhvec2( q[5][i] / 4096.0f, q[6][i] / 4096.0f ) );
		}
		meshes.push_back( m );
	}
	for (const Copy& c : copies)
	{
		const Mesh& m = meshes[c.shape];
		for (uint32_t i : m.index) crown.index.push_back( (uint32_t)crown.P.size() + i );
		for (const bvhvec4& P : m.P) crown.P.push_back( tinybvh_transform_point( P, c.T ) );
		for (const bvhvec3& N : m.N) crown.N.push_back( tinybvh_normalize( tinybvh_transform_vector( N, c.T ) ) );
		crown.uv.insert( crown.uv.end(), m.uv.begin(), m.uv.end() );
		crown.material.insert( crown.material.end(), m.index.size() / 3, FindMaterial( c.material ) );
	}
	stbi_set_flip_vertically_on_load( 1 );
	while (in < data + size)
	{
		Texture& x = materials[FindMaterial( (const char*)in )].texture;
		in += 32;
		const std::vector<uint8_t> file = List<uint8_t>(); // png or jpeg
		int n;
		uint8_t* c = stbi_load_from_memory( file.data(), (int)file.size(), &x.w, &x.h, &n, 3 );
		for (int i = 0; i < x.w * x.h * 3; i += 3)
		{
			const bvhvec3 color = bvhvec3( c[i], c[i + 1], c[i + 2] ) * (1 / 255.0f);
			x.texels.push_back( color * color );
		}
		stbi_image_free( c );
	}
	stbi_image_free( data );
}

// ---- The cloth and its hairs ----

static const float CENTER = 1.1f, RIM = 6.4f; // the crown stands on a ring with this radius, around (0, 0, CENTER)

static float Noise( const float x, const float y ) // value noise, 0..1
{
	auto h = []( float a, float b ) { return Random( (uint32_t)(int)a * 374761393u + (uint32_t)(int)b * 668265263u )(); };
	const float ix = floorf( x ), iy = floorf( y ), fx = x - ix, fy = y - iy;
	const float sx = fx * fx * (3 - 2 * fx), sy = fy * fy * (3 - 2 * fy);
	const float a = (1 - sx) * h( ix, iy ) + sx * h( ix + 1, iy ), b = (1 - sx) * h( ix, iy + 1 ) + sx * h( ix + 1, iy + 1 );
	return (1 - sy) * a + sy * b;
}

// The height of the cloth: flat below the crown, which sinks in a bit; then it bends down over the support, with folds.
static float ClothHeight( const float x, const float z )
{
	const float r = sqrtf( x * x + (z - CENTER) * (z - CENTER) ), a = atan2f( z - CENTER, x ), out = tinybvh_max( 0.0f, r - 8 );
	const float fold = sinf( 5 * a + 1 ) + 0.8f * sinf( 9 * a + 2.6f + 0.2f * r ) + 0.6f * sinf( 14 * a + 0.5f - 0.3f * r );
	const float dent = 0.3f * expf( -(r - 8.2f) * (r - 8.2f) );
	return -0.1f + dent - 0.85f * out * out / (out + 6) + 0.3f * fold * out * out / (out * out + 16);
}

static void MakeCloth()
{
	const int n = 400;
	const float size = 25;
	for (int y = 0; y <= n; y++) for (int x = 0; x <= n; x++)
	{
		const float px = (2.0f * x / n - 1) * size, pz = (2.0f * y / n - 1) * size + CENTER, e = 0.05f;
		cloth.P.push_back( bvhvec4( px, ClothHeight( px, pz ), pz, 0 ) );
		cloth.N.push_back( tinybvh_normalize( bvhvec3( ClothHeight( px - e, pz ) - ClothHeight( px + e, pz ), 2 * e,
			ClothHeight( px, pz - e ) - ClothHeight( px, pz + e ) ) ) );
		const uint32_t i = x + y * (n + 1);
		if (x < n && y < n) for (uint32_t k : { i, i + n + 1, i + 1, i + 1, i + n + 1, i + n + 2 }) cloth.index.push_back( k );
	}
}

// Hairs grow in tufts. The hairs of a tuft rise, bend over in about the same direction, and lie down on their neighbours.
static std::vector<bvhvec4> MakeHairs( const BVH4_CPU& crownBVH, const BVH& pearlBVH )
{
	const float SPACING = 0.4f, REACH = 18; // between tufts; how far from the crown's centre there are hairs
	const int HAIRS = 90; // per tuft
	std::vector<bvhvec4> curves;
	Random random( 1 );
	const int n = (int)(REACH / SPACING);
	for (int j = -n; j <= n; j++) for (int i = -n; i <= n; i++)
	{
		const bvhvec2 tuft( (i + random( -0.5f, 0.5f )) * SPACING, (j + random( -0.5f, 0.5f )) * SPACING );
		const float r = sqrtf( tuft.x * tuft.x + tuft.y * tuft.y );
		if (r < RIM - 1 || r > REACH) continue;
		const float a = 9 * Noise( 0.45f * tuft.x + 50, 0.45f * tuft.y + 50 ) + random( -1.8f, 1.8f );
		const float edge = tinybvh_clamp( (RIM + 1.8f - r) / 1.8f, 0.0f, 1.0f ); // 1 at the crown, where hairs are pressed out
		const bvhvec2 lean = bvhvec2( cosf( a ), sinf( a ) ) + tuft * ((0.35f + 2.5f * edge) / r);
		const float length = random( 0.7f, 1.35f ) * (1 - 0.35f * edge), rise = random( 0.5f, 1.4f ) * (1 - 0.4f * edge);
		const float bend = random( -0.4f, 0.4f ), leanLength = sqrtf( lean.x * lean.x + lean.y * lean.y );
		for (int k = 0; k < HAIRS; k++)
		{
			const float ra = random( 0, 2 * PI ), rr = 0.42f * sqrtf( random() ), stray = random() < 0.1f ? 3.0f : 1;
			const bvhvec2 offset = bvhvec2( cosf( ra ), sinf( ra ) ) * rr, root = tuft + offset;
			bvhvec2 d = lean + offset * 0.9f + bvhvec2( random( -0.55f, 0.55f ), random( -0.55f, 0.55f ) ) * stray; // a fan
			d = d * (1 / tinybvh_max( 0.01f, sqrtf( d.x * d.x + d.y * d.y ) ));
			const bvhvec2 side( -d.y, d.x );
			const float l = length * random( 0.5f, 1.3f ), up = l * rise * random( 0.6f, 1.4f );
			const float curl = l * (bend + random( -0.35f, 0.35f ));
			const float radius = 0.02f * random( 0.7f, 1.3f );
			const float along[4] = { 0, 0.1f, 0.6f, random( 0.75f, 0.95f ) }, sideways[4] = { 0, 0, 1, random( -0.5f, 0.3f ) };
			const float height[4] = { 0, 0.5f, 0.6f, random( 0.05f, 0.25f ) };
			for (int c = 0; c < 4; c++)
			{
				bvhvec2 p = root + d * (along[c] * l) + side * (sideways[c] * curl);
				if (c == 3) p = p + (tuft + lean * (0.75f * length / leanLength) - p) * 0.2f; // the tips come together
				curves.push_back( bvhvec4( p.x, ClothHeight( p.x, p.y + CENTER ) + height[c] * up, p.y + CENTER,
					radius * (1 - 0.2f * c) ) );
			}
		}
	}
	// No hair goes through the crown: those that do are left out.
	const uint32_t count = (uint32_t)curves.size() / 4;
	std::vector<uint8_t> keep( count, 1 );
	tinybvh_parallel_for( crownBVH.context, count, [&]( uint32_t i ) { for (int s = 0; s < 12; s++)
	{
		const bvhvec3 a = BVH_Hair::CurvePoint( &curves[i * 4], s / 12.0f );
		const bvhvec3 b = BVH_Hair::CurvePoint( &curves[i * 4], (s + 1) / 12.0f );
		const float l = tinybvh_length( b - a );
		const Ray ray( a, (b - a) * (1 / l), l );
		if (crownBVH.IsOccluded( ray ) || pearlBVH.IsOccluded( ray )) keep[i] = 0;
	} } );
	std::vector<bvhvec4> kept;
	for (uint32_t i = 0; i < count; i++) if (keep[i]) kept.insert( kept.end(), &curves[i * 4], &curves[i * 4] + 4 );
	return kept;
}

// ---- Rendering ----

struct View { bvhvec3 eye, target; float zoom; };
static const View views[] = { { { 0, 5.5f, 24 }, { 0, 8.6f, 0 }, 2 }, // the whole crown
	{ { 3.5f, 3.2f, 15 }, { 2.2f, 0.7f, 7 }, 2.2f }, // the hairs at its edge
	{ { -11, 11, 21 }, { 0, 8.5f, 1 }, 1.8f } };
static int view = 0, frame = 0; // frame: frames rendered for this view
static std::vector<bvhvec3> sums( SCRWIDTH * SCRHEIGHT ); // the sum of those frames
static BVH4_CPU crownBVH, clothBVH;
static BVH_Hair hairBVH;
static BVH pearlBVH, tlas; // custom primitives need this layout
static BVHBase* blasses[] = { &crownBVH, &clothBVH, &hairBVH, &pearlBVH };
static BLASInstance instances[] = { BLASInstance( 0 ), BLASInstance( 1 ), BLASInstance( 2 ), BLASInstance( 3 ) };

void Init()
{
	Timer timer;
	LoadCrown(), MakeCloth();
	printf( "crown: %zu triangles and %zu pearls, loaded in %.1f s\n", crown.index.size() / 3, pearls.size(), timer.elapsed() );
	timer.reset();
	crownBVH.Build( crown.P.data(), crown.index.data(), (uint32_t)crown.index.size() / 3 );
	clothBVH.Build( cloth.P.data(), cloth.index.data(), (uint32_t)cloth.index.size() / 3 );
	printf( "crown and cloth: built in %.1f s\n", timer.elapsed() ), timer.reset();
	pearlBVH.Build( PearlBounds, (uint32_t)pearls.size() );
	pearlBVH.customIntersect = PearlIntersect, pearlBVH.customIsOccluded = PearlOccluded;
	const std::vector<bvhvec4> curves = MakeHairs( crownBVH, pearlBVH );
	const uint32_t hairs = (uint32_t)curves.size() / 4;
	printf( "hairs: %u, made in %.1f s\n", hairs, timer.elapsed() ), timer.reset();
	hairBVH.hairSettings.chordTolerance = 1; // coarser pieces than the default: half the memory
	hairBVH.Build( curves.data(), hairs );
	const float buildTime = timer.elapsed(), pieces = (float)hairBVH.PieceCount(), piece = (float)hairBVH.PieceBytes();
	const float bytes = hairs * 4.0f * sizeof( bvhvec4 ) + pieces * (piece + sizeof( BVH_Hair::Piece )) +
		(float)hairBVH.usedNodes * sizeof( BVH_Hair::Node );
	printf( "hairs: %u pieces, built in %.1f s, %.0f MB\n", hairBVH.PieceCount(), buildTime, bytes / 1e6f );
	tlas.Build( instances, 4, blasses, 4 );
}

static bvhvec3 Backdrop( const bvhvec3& D ) // dark blue-grey, with a glow behind the crown
{
	const float x = D.x + 0.05f, y = D.y + 0.05f, glow = D.z < 0 ? expf( -8 * (x * x + 1.5f * y * y) ) : 0;
	const float room = tinybvh_clamp( D.z + 0.6f, 0.0f, 1.0f ); // brighter behind the camera: only the gold shows that
	return bvhvec3( 0.012f, 0.022f, 0.03f ) + glow * bvhvec3( 0.13f, 0.19f, 0.22f ) + bvhvec3( 0.22f * room );
}

static const bvhvec3 LIGHT( 10, 9.4f, 8.8f );
static bvhvec3 LightOrBackdrop( const Ray& ray ) // for a ray that hits nothing
{
	for (const Light& l : lights)
	{
		const float d = tinybvh_dot( l.N, ray.D );
		if (d >= 0) continue; // they shine to one side
		const bvhvec3 p = ray.O + ray.D * (tinybvh_dot( l.N, l.corner - ray.O ) / d) - l.corner;
		const float u = tinybvh_dot( p, l.side1 ) / tinybvh_dot( l.side1, l.side1 );
		const float v = tinybvh_dot( p, l.side2 ) / tinybvh_dot( l.side2, l.side2 );
		if (tinybvh_dot( l.N, l.corner - ray.O ) < 0 && u > 0 && u < 1 && v > 0 && v < 1) return LIGHT;
	}
	return Backdrop( ray.D );
}

static bvhvec3 SphereDirection( Random& random )
{
	const float z = random( -1, 1 ), a = random( 0, 2 * PI ), r = sqrtf( 1 - z * z );
	return bvhvec3( r * cosf( a ), r * sinf( a ), z );
}
static bvhvec3 Reflect( const bvhvec3& D, const bvhvec3& N ) { return D - 2 * tinybvh_dot( D, N ) * N; }

// The light along a ray. At diffuse surfaces and hairs we send a ray to a light; all other light comes from the path itself.
static bvhvec3 Trace( const Ray& first, Random& random )
{
	Ray ray = first;
	bvhvec3 through( 1 ), light( 0 );
	bool direct = true, soft = false; // direct: this ray may not see the lights: the camera doesn't, and diffuse surfaces
	// took their light with a shadow ray. soft: the path has been at such a surface.
	for (int bounce = 0; bounce < 24; bounce++)
	{
		tlas.Intersect( ray );
		if (ray.hit.t == BVH_FAR)
		{
			bvhvec3 c = through * (direct ? Backdrop( ray.D ) : LightOrBackdrop( ray ));
			if (soft) c = tinybvh_min( c, bvhvec3( 2 ) ); // light by way of a mirror: dots, so limit them
			return light + c;
		}
		const bvhvec3 hit = ray.O + ray.hit.t * ray.D;
		bvhvec3 N, color, T; // T: the direction of a hair
		float radius = 0;
		if (ray.hit.inst == 2)
		{
			const bvhvec4* curve = hairBVH.GetCurves() + 4 * hairBVH.GetCurve( ray.hit.prim );
			N = hairBVH.GetNormal( ray ), radius = BVH_Hair::CurvePoint( curve, ray.hit.u ).w;
			const float t = tinybvh_min( ray.hit.u, 0.95f );
			T = tinybvh_normalize( bvhvec3( BVH_Hair::CurvePoint( curve, t + 0.05f ) ) - bvhvec3( BVH_Hair::CurvePoint( curve, t ) ) );
			color = bvhvec3( 0.97f, 0.96f, 0.93f );
		}
		else
		{
			static const uint8_t PEARL = FindMaterial( "pearl" );
			const Material& m = materials[ray.hit.inst == 0 ? crown.material[ray.hit.prim] : PEARL]; // not for the cloth
			bvhvec3 G; // the normal of the triangle; N is the smooth one
			bvhvec2 uv( 0, 0 );
			if (ray.hit.inst == 3) N = G = pearls[ray.hit.prim].Normal( hit );
			else
			{
				const Mesh& mesh = ray.hit.inst == 0 ? crown : cloth;
				const uint32_t* i = &mesh.index[ray.hit.prim * 3];
				const float u = ray.hit.u, v = ray.hit.v, w = 1 - u - v;
				N = tinybvh_normalize( w * mesh.N[i[0]] + u * mesh.N[i[1]] + v * mesh.N[i[2]] );
				const bvhvec3 e1 = mesh.P[i[1]] - mesh.P[i[0]], e2 = mesh.P[i[2]] - mesh.P[i[0]];
				G = tinybvh_normalize( tinybvh_cross( e1, e2 ) );
				if (tinybvh_dot( G, N ) < 0) G = -G;
				if (ray.hit.inst == 0) uv = w * mesh.uv[i[0]] + u * mesh.uv[i[1]] + v * mesh.uv[i[2]];
			}
			const bool inside = tinybvh_dot( G, ray.D ) > 0;
			color = bvhvec3( 0.8f );
			if (ray.hit.inst != 1)
			{
				if (m.kind == STONE) // flat facets; the path goes on, through the surface or back
				{
					if (inside) through = through * bvhvec3( expf( -m.color.x * ray.hit.t ), expf( -m.color.y * ray.hit.t ),
						expf( -m.color.z * ray.hit.t ) ), G = -G;
					const float n = inside ? 1.9f : 1 / 1.9f, c = -tinybvh_dot( G, ray.D ), k = 1 - n * n * (1 - c * c);
					const float ct = k > 0 ? sqrtf( k ) : 0, f0 = 0.096f; // f0: ((1.9 - 1) / (1.9 + 1))^2
					const float fresnel = k > 0 ? f0 + (1 - f0) * powf( 1 - (inside ? ct : c), 5 ) : 1;
					if (random() < fresnel) ray = Ray( hit + 1e-4f * G, Reflect( ray.D, G ) );
					else ray = Ray( hit - 1e-4f * G, tinybvh_normalize( n * ray.D + (n * c - ct) * G ) );
					direct = false;
					continue;
				}
				if (inside) G = -G, N = -N;
				const bool gold = m.kind == GOLD && (!m.texture.w || m.texture.Color( uv ).x > 0.25f);
				color = m.texture.w && m.kind != GOLD ? m.color * m.texture.Color( uv ) : m.color;
				const float c = 1 - tinybvh_max( 0.0f, -tinybvh_dot( N, ray.D ) ), schlick = c * c * c * c * c;
				if (gold || (m.kind != DIFFUSE && random() < 0.04f + 0.96f * schlick)) // a mirror; the gold is a bit rough
				{
					const bvhvec3 rough = gold ? tinybvh_normalize( N + m.rough * SphereDirection( random ) ) : N;
					bvhvec3 R = Reflect( ray.D, rough );
					if (tinybvh_dot( R, G ) <= 0) R = Reflect( ray.D, G );
					const bvhvec3 GOLDEN( 1, 0.71f, 0.29f );
					if (gold) through = through * (GOLDEN + (bvhvec3( 1 ) - GOLDEN) * schlick);
					ray = Ray( hit + 1e-4f * G, tinybvh_normalize( R ) ), direct = false;
					continue;
				}
			}
			else if (inside) N = -N, G = -G;
			radius = 0;
		}
		// A diffuse surface. A hair is half diffuse; the other half of the light goes through it and leaves on any side.
		const bool round = radius > 0 && random() < 0.5f;
		auto origin = [&]( const bvhvec3& D ) // outside the hair, on the side where the ray leaves
		{
			if (!round) return hit + (radius > 0 ? 0.02f * radius : 1e-3f) * N;
			return hit - radius * N + 1.05f * radius * tinybvh_normalize( D - tinybvh_dot( D, T ) * T );
		};
		auto scatter = [&]( const bvhvec3& D ) // the part of the light from D that goes to the eye, per steradian
		{
			const float d = tinybvh_dot( D, T );
			return round ? sqrtf( tinybvh_max( 0.0f, 1 - d * d ) ) / (PI * PI) : tinybvh_max( 0.0f, tinybvh_dot( N, D ) ) / PI;
		};
		through = through * color;
		// Light: take a point on each light, and send a shadow ray to one of them, more often to one that gives more light.
		float total = 0, dist = 0;
		bvhvec3 toLight( 0 );
		for (const Light& l : lights)
		{
			const bvhvec3 L = l.corner + random() * l.side1 + random() * l.side2 - hit;
			const float d = tinybvh_length( L );
			const bvhvec3 dir = L * (1 / d);
			const float s = -tinybvh_dot( dir, l.N ) * scatter( dir ) * l.area / (d * d);
			if (s <= 0) continue;
			total += s;
			if (random() * total < s) toLight = dir, dist = d; // each light has a chance of s / total
		}
		if (total > 0 && !tlas.IsOccluded( Ray( origin( toLight ), toLight, dist ) )) light += through * LIGHT * total;
		// The next direction: along the cosine for a diffuse surface, any direction for light that went through a hair.
		bvhvec3 D = SphereDirection( random );
		if (round) through *= 4 * PI * scatter( D ); else D = tinybvh_normalize( D + 1.001f * N );
		if (bounce > 3) // end some paths, more often if they matter less
		{
			const float p = tinybvh_min( 0.95f, tinybvh_max( through.x, tinybvh_max( through.y, through.z ) ) );
			if (random() > p) break;
			through *= 1 / p;
		}
		ray = Ray( origin( D ), D ), direct = soft = true;
	}
	return light;
}

void Tick( float, fenster& f, uint32_t* buf )
{
	static bool wasDown = false;
	const bool down = f.keys[' '] != 0;
	if (down && !wasDown) view = (view + 1) % (sizeof( views ) / sizeof( View )), frame = 0;
	wasDown = down;
	const bvhvec3 eye = views[view].eye, ahead = tinybvh_normalize( views[view].target - eye );
	const bvhvec3 right = tinybvh_normalize( tinybvh_cross( ahead, bvhvec3( 0, 1, 0 ) ) ), up = tinybvh_cross( right, ahead );
	tinybvh_parallel_for( tlas.context, SCRHEIGHT, [&]( uint32_t y ) { for (int x = 0; x < SCRWIDTH; x++)
	{
		Random random( (x + y * SCRWIDTH) * 1973 + frame * 9277 );
		const float px = ((x + random()) * 2 - SCRWIDTH) / SCRHEIGHT, py = 1 - (y + random()) / SCRHEIGHT * 2;
		bvhvec3& sum = sums[x + y * SCRWIDTH];
		if (frame == 0) sum = bvhvec3( 0 );
		sum += Trace( Ray( eye, tinybvh_normalize( views[view].zoom * ahead + px * right + py * up ) ), random );
		const bvhvec3 c = sum * (0.9f / (frame + 1));
		auto tone = []( float q ) { return (uint32_t)(255 * tinybvh_min( 1.0f, powf( q / (1 + 0.55f * q), 1 / 2.2f ) )); };
		buf[x + y * SCRWIDTH] = (tone( c.x ) << 16) + (tone( c.y ) << 8) + tone( c.z );
	} } );
	frame++;
}

void Shutdown() {}
