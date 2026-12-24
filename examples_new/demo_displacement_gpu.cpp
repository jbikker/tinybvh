// Displacement mapping demo on the GPU, with OpenCL. In the Sibenik cathedral, the tree and the gold plate have displacement
// maps: they are BVH_Displaced BLASses. Everything flat is one BVH_GPU BLAS, with normal maps on the stones and the floor.
// The CPU loads the scene and builds the BVHs; the GPU traces and shades, one kernel run per frame. Rays only: primary rays,
// mirror rays for the gold, and shadow rays to a point light and to a spotlight behind the round window, which has the colours
// of its glass and shines through a light haze. The lamps along the walls have an IES profile that keeps their light on the wall
// above them, so they need no shadow rays. The indirect light comes from lightmaps, calculated before by tools/bake_sibenik.cpp:
// build and run that first. The kernel adds moss and water to the bark, and light that shines through the leaves.
// The camera circles the tree; SPACE switches to four fixed views, which get sharper for 16 frames, and back.
// Kernel code: demo_displacement_gpu.cl, kernels/tlasblas.cl and kernels/traverse_displaced.cl.
// Needs testdata/sibenik (by Marko Dabrovic, CC BY-NC: not part of TinyBVH) and testdata/bark_willow (CC0).
// Build using:
// Windows: cl /O2 /EHsc /std:c++17 /arch:AVX2 /I. /I.. /I../external/OpenCL/inc demo_displacement_gpu.cpp user32.lib gdi32.lib ../external/OpenCL/lib/OpenCL.lib
// Linux:   g++ -O2 -std=c++17 -mavx2 -mfma -pthread -I. -I.. demo_displacement_gpu.cpp -o demo_displacement_gpu -lX11 -lOpenCL
// Apple:   clang++ -O2 -std=c++17 -I. -I.. demo_displacement_gpu.cpp -o demo_displacement_gpu -framework Cocoa -framework OpenCL

#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"
#define STB_IMAGE_IMPLEMENTATION // stb_image loads the images.
#include "external/stb_image.h"
#include <cmath> // sinf, cosf, powf, expf, sqrtf, floorf, lroundf
#include <cstdio> // printf
#include <cstdlib> // exit, atoi
#include <cstring> // memcpy, strstr
#include <fstream> // ifstream, to load the cathedral
#include <map> // map, to find equal vertices
#include <sstream> // istringstream
#include <string> // string
#include <tuple> // make_tuple
#include <vector> // vector

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

static const float PI = 3.14159265f;

// ---- Textures ----

// A colour texture with a height map of the same size. Row 0 is v = 0, the bottom, as BVH_Displaced wants it.
struct Texture
{
	int w = 0, h = 0;
	std::vector<uint32_t> colors; // 0xRRGGBB, for the bark with the height in the highest byte
	std::vector<float> heights; // 0..1
	std::vector<uint32_t> normals; // the same as a normal map: 0xXXYYZZ, with 128 for 0 and 255 for 1
	// Bilinear, wrapping, texel centres at (x + 0.5) / w: what BVH_Displaced does with the heights.
	template <typename T, typename F> T Sample( float u, float v, F texel ) const
	{
		u = (u - floorf( u )) * w - 0.5f, v = (v - floorf( v )) * h - 0.5f;
		const int x = (int)floorf( u ), y = (int)floorf( v );
		const float fx = u - x, fy = v - y;
		const int x0 = (x + w) % w, x1 = (x + 1) % w, y0 = (y + h) % h, y1 = (y + 1) % h;
		return (1 - fy) * ((1 - fx) * texel( x0 + y0 * w ) + fx * texel( x1 + y0 * w ))
			+ fy * ((1 - fx) * texel( x0 + y1 * w ) + fx * texel( x1 + y1 * w ));
	}
	float Height( float u, float v ) const { return Sample<float>( u, v, [&]( int i ) { return heights[i]; } ); }
	bvhvec3 Color( float u, float v ) const // linear light: about the square of what the file holds
	{
		const bvhvec3 c = Sample<bvhvec3>( u, v, [&]( int i ) { const uint32_t t = colors[i];
			return bvhvec3( (float)((t >> 16) & 255), (float)((t >> 8) & 255), (float)(t & 255) ) * (1 / 255.0f); } );
		return c * c;
	}
};

static uint32_t Pack( const bvhvec3& c ) // 0..1 to 0xRRGGBB
{
	const bvhvec3 s = tinybvh_min( c, bvhvec3( 1 ) ) * 255;
	return ((uint32_t)s.x << 16) + ((uint32_t)s.y << 8) + (uint32_t)s.z;
}
static std::string root; // "", "../" or "../../": where testdata is
static Texture LoadTexture( const std::string& colorFile, const std::string& heightFile = "" )
{
	Texture t;
	int n, w = 0, h = 0;
	stbi_set_flip_vertically_on_load( 1 );
	unsigned char* c = stbi_load( (root + colorFile).c_str(), &t.w, &t.h, &n, 3 );
	unsigned short* d = heightFile.empty() ? 0 : stbi_load_16( (root + heightFile).c_str(), &w, &h, &n, 1 );
	if (!c || (!heightFile.empty() && (!d || w != t.w || h != t.h)))
		printf( "%s or %s: not found\n", colorFile.c_str(), heightFile.c_str() ), exit( 1 );
	for (int i = 0; i < t.w * t.h; i++) t.colors.push_back( (c[i * 3] << 16) + (c[i * 3 + 1] << 8) + c[i * 3 + 2] );
	if (d) for (int i = 0; i < t.w * t.h; i++) t.heights.push_back( d[i] / 65535.0f );
	stbi_image_free( c ), stbi_image_free( d );
	return t;
}

// Turn a height map into a normal map. scale: from the lowest to the highest point, metres: the size of the map on a wall.
static void AddNormalMap( Texture& t, const float scale, const float metres )
{
	auto h = [&]( int x, int y ) { return t.heights[(x + t.w) % t.w + (y + t.h) % t.h * t.w]; };
	for (int y = 0; y < t.h; y++) for (int x = 0; x < t.w; x++)
	{
		const float dx = h( x + 1, y ) - h( x - 1, y ), dy = h( x, y + 1 ) - h( x, y - 1 );
		const bvhvec3 N = tinybvh_normalize( bvhvec3( -dx * t.w, -dy * t.h, 2 * metres / scale ) );
		t.normals.push_back( Pack( N * 0.5f + bvhvec3( 0.5f ) ) );
	}
}

// Value noise that repeats every nx by ny cells, 0..1.
static float Hash( const int x, const int y )
{
	uint32_t n = x * 374761393u + y * 668265263u;
	n = (n ^ (n >> 13)) * 1274126177u;
	return ((n ^ (n >> 16)) & 0xffffff) / 16777216.0f;
}
static float Noise( const float x, const float y, const int nx, const int ny )
{
	const int ix = (int)floorf( x ), iy = (int)floorf( y );
	const float fx = x - ix, fy = y - iy, sx = fx * fx * (3 - 2 * fx), sy = fy * fy * (3 - 2 * fy);
	auto h = [&]( int a, int b ) { return Hash( (a % nx + nx) % nx, (b % ny + ny) % ny ); };
	return (1 - sy) * ((1 - sx) * h( ix, iy ) + sx * h( ix + 1, iy ))
		+ sy * ((1 - sx) * h( ix, iy + 1 ) + sx * h( ix + 1, iy + 1 ));
}

// One bark map for a whole trunk, from a small scan: four shifted copies, two of them mirrored; noise picks one per
// spot and the higher bark wins near a border. The scan repeats 'around' times around the trunk and 'along' along it.
static Texture BakeBark( const Texture& scan, const int w, const int h, const int around, const int along )
{
	Texture t;
	t.w = w, t.h = h, t.colors.resize( w * h ), t.heights.resize( w * h );
	float lo = 1, hi = 0; // the scan uses a part of the range only
	for (float s : scan.heights) lo = tinybvh_min( lo, s ), hi = tinybvh_max( hi, s );
	tinybvh_parallel_for( BVHContext(), h, [&]( uint32_t y ) { for (int x = 0; x < w; x++)
	{
		const float u = (x + 0.5f) / w * around, v = (y + 0.5f) / h * along;
		float height[4], weight[4], best = 0, sum = 0, blend = 0;
		auto U = [&]( int i ) { return (i & 1 ? -u : u) + 0.37f * i; };
		auto V = [&]( int i ) { return v + 0.43f * i; };
		for (int i = 0; i < 4; i++)
			height[i] = (scan.Height( U( i ), V( i ) ) - lo) / (hi - lo),
			weight[i] = 1.6f * Noise( 3 * u + 5 * i, 3 * v + 11 * i, 3 * around, 3 * along ) + 0.35f * height[i],
			best = tinybvh_max( best, weight[i] );
		bvhvec3 color( 0 );
		for (int i = 0; i < 4; i++)
		{
			const float k = tinybvh_max( 0.0f, weight[i] - best + 0.12f );
			if (k > 0) sum += k, blend += k * height[i], color += k * scan.Color( U( i ), V( i ) );
		}
		const float bumps = Noise( 2 * u, 2 * v, 2 * around, 2 * along ); // larger bumps than the scan has
		t.heights[x + y * w] = 0.78f * blend / sum + 0.22f * bumps;
		color *= (0.75f + 0.5f * Noise( 3 * u, 2 * v, 3 * around, 2 * along )) / sum;
		t.colors[x + y * w] = Pack( bvhvec3( sqrtf( color.x ), sqrtf( color.y ), sqrtf( color.z ) ) ) +
			((uint32_t)(tinybvh_clamp( t.heights[x + y * w], 0.0f, 1.0f ) * 255) << 24);
	} } );
	return t;
}

static Texture MakeWood() // the grain runs along u
{
	Texture t;
	t.w = 2048, t.h = 512;
	for (int y = 0; y < t.h; y++) for (int x = 0; x < t.w; x++)
	{
		const float u = (float)x / t.w, v = (float)y / t.h;
		const float r = 9 * v + 3.2f * Noise( 4 * u, 3 * v, 4, 3 ) + 0.5f * Noise( 16 * u, 9 * v, 16, 9 ), f = r - floorf( r );
		const float ring = f < 0.8f ? f / 0.8f : (1 - f) * 5; // slowly darker, then a sharp edge
		const float fibre = 0.6f * Noise( 24 * u, 160 * v, 24, 160 ) + 0.4f * Noise( 60 * u, 256 * v, 60, 256 );
		t.colors.push_back( Pack( bvhvec3( 0.59f, 0.35f, 0.19f ) * ((1 - 0.45f * ring * ring) * (0.72f + 0.5f * fibre)) ) );
	}
	return t;
}

// The gold plate: a square with 13 rows of 12 or 11 spheres, sunk into the plate: 40% of the diameter sticks out.
static const float PLATE = 2.2f, PITCH = PLATE / 12.4f, RADIUS = 0.39f * PITCH; // in metres
static bvhvec3 PlateNormal( const float u, const float v, float* height = 0 ) // height: 0 on the plate, 1 at a top
{
	const float x = (u - 0.5f) * PLATE / PITCH, y = (v - 0.5f) * PLATE / PITCH; // in pitches
	const float row = roundf( y / 0.93f ), shift = ((int)row & 1) ? 0.0f : 0.5f, column = roundf( x - shift ) + shift;
	const float dx = (x - column) * PITCH / RADIUS, dy = (y - row * 0.93f) * PITCH / RADIUS, d2 = dx * dx + dy * dy;
	const bool sphere = fabsf( column ) < 5.6f && fabsf( row ) < 6.5f && d2 < 0.96f; // 0.96: 1 - 0.2 * 0.2
	const bvhvec3 N = sphere ? bvhvec3( dx, dy, sqrtf( 1 - d2 ) ) : bvhvec3( 0, 0, 1 );
	if (height) *height = sphere ? (N.z - 0.2f) / 0.8f : 0;
	return N;
}

// ---- Geometry ----

struct Material { const Texture* texture; bvhvec3 color, glow; bool gold, leaf = false; }; // leaf: light shines through
struct Mesh // three vertices per triangle
{
	std::vector<bvhvec4> P;
	std::vector<bvhvec3> N;
	std::vector<bvhvec2> uv;
	std::vector<uint32_t> material; // one per triangle
};
struct Object : Mesh // one instance in the TLAS
{
	int level = 0; // of the micro-triangles; 0: not displaced
	float heightScale = 0, heightOffset = 0; // metres
};
static std::vector<Material> materials;
static std::vector<Object> objects( 1 ); // objects[0]: everything flat; then the trunk, the branches and the gold plate
static Texture stone, marble, column, bark, twig, wood, plate, glass;

static void AddVertex( Mesh& m, const bvhvec3& P, const bvhvec2& uv ) { m.P.push_back( P ), m.uv.push_back( uv ); }
static void AddCorner( Mesh& m, const Mesh& from, const size_t i )
{
	AddVertex( m, from.P[i], from.uv[i] ), m.N.push_back( from.N[i] );
}

// Vertex normals: the mean of the triangles around the vertex, except those across an edge sharper than the limit.
static void AddNormals( Mesh& m, const float cosLimit )
{
	std::map<std::tuple<long, long, long>, std::vector<size_t>> corners; // per position: the triangles there
	auto key = [&]( size_t i ) { const bvhvec4 p = m.P[i] * 2000.0f;
		return std::make_tuple( lroundf( p.x ), lroundf( p.y ), lroundf( p.z ) ); };
	std::vector<bvhvec3> cross; // the normal of each triangle, as long as twice its area
	for (size_t i = 0; i < m.P.size(); i++) corners[key( i )].push_back( i / 3 );
	for (size_t i = 0; i < m.P.size(); i += 3)
		cross.push_back( tinybvh_cross( bvhvec3( m.P[i + 1] - m.P[i] ), bvhvec3( m.P[i + 2] - m.P[i] ) ) );
	for (size_t i = 0; i < m.P.size(); i++)
	{
		bvhvec3 sum( 0 );
		const bvhvec3& own = cross[i / 3];
		for (size_t t : corners[key( i )])
			if (tinybvh_dot( own, cross[t] ) > cosLimit * tinybvh_length( own ) * tinybvh_length( cross[t] )) sum += cross[t];
		m.N.push_back( tinybvh_normalize( sum ) );
	}
}

// Everything flat is one object, with a material per triangle: many overlapping objects in a TLAS are much slower.
static void AddTo( Object& o, const Mesh& mesh, const Material& material )
{
	for (size_t i = 0; i < mesh.P.size(); i++) AddCorner( o, mesh, i );
	o.material.resize( o.P.size() / 3, (uint32_t)materials.size() ), materials.push_back( material );
}
static void AddDisplaced( const Mesh& mesh, const Material& material, const int level, const float scale, const float offset )
{
	Object o;
	o.level = level, o.heightScale = scale, o.heightOffset = offset;
	AddTo( o, mesh, material ), objects.push_back( o );
}

// ---- The scene ----

static void AddCathedral()
{
	std::ifstream file( root + "testdata/sibenik/sibenik.obj" );
	std::vector<bvhvec3> v;
	std::vector<bvhvec2> vt;
	std::map<std::string, Mesh> meshes; // per material
	Mesh* mesh = 0;
	for (std::string line, word; std::getline( file, line );)
	{
		std::istringstream s( line );
		s >> word;
		float x, y, z;
		if (word == "v") s >> x >> y >> z, v.push_back( bvhvec3( x, y, z ) );
		else if (word == "vt") s >> x >> y, vt.push_back( bvhvec2( x, y ) );
		else if (word == "usemtl") s >> word, mesh = &meshes[word];
		else if (word == "f")
		{
			std::vector<std::pair<int, int>> f; // position and uv of each corner
			for (; s >> word; ) f.push_back( { atoi( word.c_str() ), atoi( word.c_str() + word.find( '/' ) + 1 ) } );
			for (size_t i = 2; i < f.size(); i++) for (size_t k : { (size_t)0, i - 1, i })
				AddVertex( *mesh, v[f[k].first - 1], f[k].second > 0 ? vt[f[k].second - 1] : bvhvec2( 0, 0 ) );
		}
	}
	for (auto& [name, m] : meshes)
	{
		if (name == "zid_vani") continue; // the outside walls
		AddNormals( m, 0.8f );
		Material a = { &stone, bvhvec3( 0.6f ), bvhvec3( 0 ), false };
		if (name == "pod") a.texture = &marble; // the floor
		else if (name == "stupovi" || name == "rozeta" || name == "kamen_zid_parapet") a.texture = &column;
		else if (name != "kamen_zid" && name != "kamen_zid_prozor" && name != "pod_rub") a.texture = 0;
		if (name == "pod_tepih") a.color = bvhvec3( 0.35f, 0.02f, 0.02f ); // the carpet
		if (name == "sprljci") a.color = bvhvec3( 0.05f ); // the window bars
		if (name == "staklo") a.glow = bvhvec3( 1.5f, 1.8f, 2.3f ); // the windows
		if (name == "staklo_crveno") a.glow = bvhvec3( 2, 0.2f, 0.1f );
		if (name == "staklo_zeleno") a.glow = bvhvec3( 0.2f, 1.4f, 0.3f );
		if (name == "staklo_plavo") a.glow = bvhvec3( 0.2f, 0.4f, 2.4f );
		if (name == "staklo_zuto") a.glow = bvhvec3( 2, 1.5f, 0.3f );
		AddTo( objects[0], m, a );
	}
}

// A small green plant: a stem with leaves that turn around it, each a folded strip that droops at the tip.
static void AddSprout( const bvhvec3& base )
{
	const bvhvec3 axis = tinybvh_normalize( bvhvec3( 0.25f, 1, 0.2f ) ), bend( 0.1f, 0, 0.04f );
	const float height = 0.45f;
	const int LEAVES = 8, PARTS = 10;
	Mesh stem, leaves;
	auto ring = [&]( int side, int j )
	{
		const float t = j / 5.0f, a = 2 * PI * side / 6, r = 0.012f - 0.0075f * t;
		AddVertex( stem, base + height * t * axis + 0.75f * t * t * bend + bvhvec3( r * cosf( a ), 0, -r * sinf( a ) ), bvhvec2( 0, 0 ) );
	};
	for (int j = 0; j < 5; j++) for (int i = 0; i < 6; i++)
		ring( i, j ), ring( i + 1, j ), ring( i + 1, j + 1 ), ring( i, j ), ring( i + 1, j + 1 ), ring( i, j + 1 );
	for (int i = 0; i < LEAVES; i++)
	{
		const float t = 0.3f + 0.7f * i / (LEAVES - 1), a = 2.4f * i, length = 0.285f - 0.135f * t, rise = 0.35f + 0.8f * t * t;
		const bvhvec3 foot = base + height * t * axis + 0.75f * t * t * bend, X( cosf( a ), 0, sinf( a ) ), Y( X.z, 0, -X.x );
		auto vertex = [&]( int part, int side ) // side: -1, 0 or 1; 0 is the fold
		{
			const float f = (float)part / PARTS, width = 0.3f * length * sinf( PI * powf( f, 0.75f ) );
			AddVertex( leaves, foot + length * f * X + (side * width) * Y + bvhvec3( 0, length * (rise * f - 0.6f * f * f) +
				(side ? 0.3f * width : 0), 0 ), bvhvec2( f, (float)side ) );
		};
		for (int j = 0; j < PARTS; j++) for (int side = -1; side < 1; side++)
			vertex( j, side ), vertex( j, side + 1 ), vertex( j + 1, side + 1 ),
			vertex( j, side ), vertex( j + 1, side + 1 ), vertex( j + 1, side );
	}
	AddNormals( stem, 0.3f ), AddNormals( leaves, 0.5f );
	AddTo( objects[0], stem, { 0, bvhvec3( 0.16f, 0.24f, 0.06f ), 0, false } );
	AddTo( objects[0], leaves, { 0, bvhvec3( 0.1f, 0.23f, 0.03f ), 0, false, true } );
}

// A tree is a set of limbs: paths with a radius (w) at each point. All of them together make one smooth shape.
struct Limb { std::vector<bvhvec4> path; int sides, rings; float twist, broken; };
static std::vector<Limb> limbs; // limbs[0] is the trunk

static float TreeDistance( const bvhvec3& p ) // from p to the bark, negative inside
{
	float d = 1e30f;
	for (const Limb& limb : limbs)
	{
		float e = 1e30f;
		for (size_t i = 1; i < limb.path.size(); i++)
		{
			const bvhvec3 a = limb.path[i - 1], b = limb.path[i], ab = b - a;
			const float t = tinybvh_clamp( tinybvh_dot( p - a, ab ) / tinybvh_dot( ab, ab ), 0.0f, 1.0f );
			e = tinybvh_min( e, tinybvh_length( p - a - t * ab ) - limb.path[i - 1].w - t * (limb.path[i].w - limb.path[i - 1].w) );
		}
		const float k = tinybvh_max( 0.0f, 0.3f - fabsf( d - e ) ); // a smooth minimum: limbs flow into each other
		d = tinybvh_min( d, e ) - k * k * (1 / 1.2f);
	}
	return d;
}

static bvhvec4 PathPoint( const std::vector<bvhvec4>& p, const float t ) // a smooth curve through the points, t: 0..1
{
	const int last = (int)p.size() - 1, i = tinybvh_min( (int)(t * last), last - 1 );
	const float f = t * last - i, f2 = f * f, f3 = f2 * f;
	const bvhvec4 a = i ? p[i - 1] : 2 * p[0] - p[1], d = i + 2 <= last ? p[i + 2] : 2 * p[last] - p[last - 1];
	return 0.5f * ((2 * f2 - f3 - f) * a + (2 - 5 * f2 + 3 * f3) * p[i] + (f + 4 * f2 - 3 * f3) * p[i + 1] + (f3 - f2) * d);
}

// The mesh of one limb: a tube around its path, pushed out to the surface of the whole tree. The map covers it once;
// each limb has its own part of it, as the map repeats every 1: the lightmap needs that.
static void AddLimb( Mesh& m, const Limb& limb, const int seed )
{
	float length = 0;
	for (size_t i = 1; i < limb.path.size(); i++) length += tinybvh_length( bvhvec3( limb.path[i] - limb.path[i - 1] ) );
	const bvhvec3 along = limb.path.back() - limb.path[0];
	const bvhvec3 up = fabsf( along.y ) > 0.8f * tinybvh_length( along ) ? bvhvec3( 1, 0, 0 ) : bvhvec3( 0, 1, 0 );
	const bool trunk = seed == 0;
	auto vertex = [&]( int side, int ring ) // the rings after the last one go down into the broken end
	{
		const int i = side % limb.sides, j = tinybvh_min( ring, limb.rings ), deep = ring - j;
		const float t = (float)j / limb.rings, a = 2 * PI * i / limb.sides;
		const bvhvec4 c = PathPoint( limb.path, t );
		const bvhvec3 C = c, Z = tinybvh_normalize( bvhvec3( PathPoint( limb.path, tinybvh_min( 1.0f, t + 0.02f ) ) -
			PathPoint( limb.path, tinybvh_max( 0.0f, t - 0.02f ) ) ) );
		const bvhvec3 X = tinybvh_normalize( tinybvh_cross( up, Z ) ), Y = tinybvh_cross( Z, X ), D = cosf( a ) * X + sinf( a ) * Y;
		float r = 0;
		for (int k = 0; k < 24; k++) r = tinybvh_min( r - 0.9f * TreeDistance( C + r * D ), 1.6f * c.w );
		const float b = a + limb.twist * t * length + seed; // folds that wind around the limb
		r *= 1 + (trunk ? 0.12f * sinf( 5 * b ) + 0.05f * sinf( 9 * b + 1 ) : 0.07f * sinf( 3 * b )) + 0.08f * (Hash( i + 31 * j, seed ) - 0.5f);
		const float h = j == limb.rings ? limb.broken * (Hash( i, seed + 7 ) - 0.4f) : 0;
		const float shrink[] = { 1, 0.74f, 0.45f }, sink[] = { 0, 0.1f, 1.2f };
		AddVertex( m, C + (h * (deep ? 0.6f : 1.0f) - sink[deep] * c.w) * Z + shrink[deep] * r * D,
			bvhvec2( 2.0f * seed + (float)side / limb.sides, t + 0.06f * deep ) );
	};
	const int rings = limb.rings + (limb.broken > 0 ? 2 : 0);
	for (int j = 0; j < rings; j++) for (int i = 0; i < limb.sides; i++)
		vertex( i, j ), vertex( i + 1, j ), vertex( i + 1, j + 1 ), vertex( i, j ), vertex( i + 1, j + 1 ), vertex( i, j + 1 );
	if (limb.broken > 0) for (int i = 0; i < limb.sides; i++)
		vertex( i, rings ), vertex( i + 1, rings ), AddVertex( m, bvhvec3( limb.path.back() ) - 1.2f * limb.path.back().w *
			tinybvh_normalize( bvhvec3( limb.path.back() - limb.path[limb.path.size() - 2] ) ), bvhvec2( 2.0f * seed + 0.5f, 1.15f ) );
}

// A root: out of the trunk, over or under the floor (at y = -15.3), 'arch' metres above it in the middle.
static void AddRoot( const float angle, const float reach, const float radius, const float arch )
{
	const bvhvec4 foot = PathPoint( limbs[0].path, 0.17f );
	auto P = [&]( float d, float turn, float y, float r )
		{ return bvhvec4( foot.x + d * cosf( angle + turn ), y, foot.z + d * sinf( angle + turn ), r ); };
	limbs.push_back( { { P( 0.35f, 0, -14.3f, 1.1f * radius ), P( 0.45f * reach, 0.08f, -15.12f + arch, radius ),
		P( 0.75f * reach, 0.28f, -15.3f + 0.4f * arch, 0.7f * radius ), P( reach, 0.42f, -15.42f, 0.3f * radius ) }, 9, 8, 0.6f, 0 } );
}

static void AddTree() // a tree that leans and winds, on raised roots, snapped by a storm
{
	bvhvec3 sprout;
	limbs.push_back( { { { -3.5f, -15.2f, -0.55f, 0.5f }, { -3.5f, -14.4f, -0.45f, 0.56f }, { -3.75f, -13.2f, -0.05f, 0.47f },
		{ -3.8f, -12.1f, 0.45f, 0.45f }, { -3.55f, -11.1f, 0.55f, 0.38f }, { -3.4f, -10, 0.35f, 0.3f } }, 22, 20, 0.9f, 1.3f } );
	for (int i = 0; i < 7; i++)
		AddRoot( 1.6f + 0.9f * i + 0.4f * Hash( i, 13 ), 1.5f + 0.8f * Hash( i, 14 ), 0.15f + 0.07f * Hash( i, 5 ), 0.2f + 0.2f * Hash( i, 6 ) );
	limbs.push_back( { { { -3.8f, -12.3f, 0.35f, 0.32f }, { -4.15f, -11.95f, 1.05f, 0.25f }, { -4.55f, -11.6f, 1.65f, 0.2f },
		{ -4.55f, -11, 2.15f, 0.16f }, { -4.4f, -10.5f, 2.25f, 0.13f } }, 12, 11, 0.9f, 0.2f } ), sprout = bvhvec3( -4.42f, -10.6f, 2.24f );
	limbs.push_back( { { { -3.55f, -11.3f, 0.5f, 0.25f }, { -3.8f, -10.8f, -0.15f, 0.17f }, { -3.75f, -10.1f, -0.55f, 0.11f } }, 10, 7, 0.8f, 0.25f } );
	limbs.push_back( { { { -3.7f, -13.2f, 0, 0.25f }, { -3.1f, -12.75f, -0.25f, 0.17f }, { -2.9f, -12.5f, -0.3f, 0.15f } }, 10, 5, 0.8f, 0.2f } );
	Mesh trunk, others;
	for (size_t i = 0; i < limbs.size(); i++) if (limbs[i].rings) AddLimb( i ? others : trunk, limbs[i], (int)i );
	AddNormals( trunk, 0.3f ), AddNormals( others, 0.3f );
	AddDisplaced( trunk, { &bark, 0, 0, false }, 6, 0.15f, -0.075f );
	AddDisplaced( others, { &twig, 0, 0, false }, 6, 0.08f, -0.04f );
	AddSprout( sprout );
}

static void AddPlate( const bvhvec3 center )
{
	const float s = PLATE / 2;
	Mesh gold, frame;
	for (const bvhvec2& p : { bvhvec2( -s, -s ), bvhvec2( s, -s ), bvhvec2( s, s ), bvhvec2( -s, -s ), bvhvec2( s, s ),
		bvhvec2( -s, s ) })
		AddVertex( gold, center + bvhvec3( p.x, p.y, 0 ), p * (1 / PLATE) + bvhvec2( 0.5f, 0.5f ) ),
			gold.N.push_back( bvhvec3( 0, 0, 1 ) );
	AddDisplaced( gold, { &plate, bvhvec3( 1, 0.72f, 0.3f ), 0, true }, 10, 0.8f * RADIUS, 0 );
	// The frame: a profile (x: outwards, y: up from the plate), along the four sides, with mitred corners.
	const bvhvec2 profile[] = { { 0, -0.02f }, { 0, 0.065f }, { 0.055f, 0.1f }, { 0.145f, 0.125f },
		{ 0.18f, 0.105f }, { 0.18f, -0.09f } };
	const bvhvec3 dirs[4] = { { 1, 0, 0 }, { 0, 1, 0 }, { -1, 0, 0 }, { 0, -1, 0 } };
	for (int side = 0; side < 4; side++) for (int k = 0; k < 5; k++)
	{
		auto vertex = [&]( int end, int i )
		{
			const float d = s + profile[i].x, along = end ? d : -d;
			AddVertex( frame, center + along * dirs[side] + d * dirs[(side + 3) & 3] + bvhvec3( 0, 0, profile[i].y ),
				bvhvec2( along / 3 + 0.31f * side, (profile[i].x + profile[i].y) / 0.42f + 0.23f * side ) );
		};
		vertex( 0, k ), vertex( 1, k + 1 ), vertex( 1, k ), vertex( 0, k ), vertex( 0, k + 1 ), vertex( 1, k + 1 );
	}
	AddNormals( frame, 0.85f ), AddTo( objects[0], frame, { &wood, 0, 0, false } );
}

// ---- The lights ----

struct Light { bvhvec4 position, color, direction; }; // struct Light in our kernel file
static Light lights[3]; // a point light, a spotlight that shines through the round window with the coloured glass, and the wall lamps

// Lamps on the floor along both side walls, that shine straight up. lights[2] is the whole row: the x of the first, y, z and the
// distance between them; the colour and their number per wall; and the x of the gold plate, that has no lamp under it.
// Their IES profile: the intensity at 0, 3, 6 .. 45 degrees from straight up. This one is a narrow beam with a softer wing on each side.
static const float profile[16] = { 1, 0.8f, 0.45f, 0.18f, 0.07f, 0.04f, 0.05f, 0.1f, 0.17f, 0.15f, 0.06f, 0.01f };
static void AddWallLamps( const bvhvec4& row, const bvhvec3& color, const int count, const float plateX )
{
	Mesh ring, glow;
	for (int i = 0; i < 2 * count; i++)
	{
		const bvhvec3 c( row.x + (i / 2) * row.w, row.y, i & 1 ? row.z : -row.z );
		if (c.z < 0 && fabsf( c.x - plateX ) < 1) continue;
		for (int k = 0; k < 12; k++)
		{
			const float a = PI * k / 6, b = PI * (k + 1) / 6;
			const bvhvec3 A( cosf( a ), 0, -sinf( a ) ), B( cosf( b ), 0, -sinf( b ) ), up( 0, 0.05f, 0 );
			const bvhvec3 p[] = { c, c + 0.07f * A, c + 0.07f * B, c + 0.07f * A, c + 0.11f * A + up, c + 0.11f * B + up, c + 0.07f * A,
				c + 0.11f * B + up, c + 0.07f * B, c + 0.12f * A - up, c + 0.12f * B - up, c + 0.11f * B + up, c + 0.12f * A - up,
				c + 0.11f * B + up, c + 0.11f * A + up };
			for (int j = 0; j < 15; j++) AddVertex( j < 3 ? glow : ring, p[j], bvhvec2( 0, 0 ) );
		}
	}
	AddNormals( ring, 0.6f ), AddNormals( glow, 0.6f );
	AddTo( objects[0], ring, { 0, bvhvec3( 0.05f ), 0, false } );
	AddTo( objects[0], glow, { 0, 0, color * (2.5f / color.x), false } );
	lights[2] = { row, bvhvec4( color, (float)count ), bvhvec4( plateX, 0, 0, 0 ) };
}

// The lamp is 'before' metres outside a round window. Its light has the colours of the glass, seen from the lamp: a small
// texture. It starts just inside the window, so shadow rays never see the glass or anything outside.
static void AddSpotLight( const bvhvec3& window, const float radius, const bvhvec3& target, const bvhvec3& color, const float before )
{
	const bvhvec3 D = tinybvh_normalize( target - window ), X = tinybvh_normalize( bvhvec3( -D.z, 0, D.x ) ), Y = tinybvh_cross( X, D );
	const bvhvec3 lamp = window - before * D;
	const float start = before + 0.5f * radius;
	BVH bvh;
	bvh.Build( objects[0].P.data(), (uint32_t)objects[0].P.size() / 3 );
	glass.w = glass.h = 32;
	for (int i = 0; i < 32 * 32; i++)
	{
		bvhvec3 sum( 0 );
		for (int k = 0; k < 64; k++) // look out through the window, to the lamp
		{
			const float x = (i % 32 + (k % 8 + 0.5f) / 8) / 16 - 1, y = (i / 32 + (k / 8 + 0.5f) / 8) / 16 - 1;
			const bvhvec3 L = tinybvh_normalize( before * D + radius * (x * X + y * Y) );
			Ray ray( lamp + start * L, -1.0f * L );
			bvh.Intersect( ray );
			const bvhvec3 glow = ray.hit.t < 1e30f ? materials[objects[0].material[ray.hit.prim]].glow : bvhvec3( 0 );
			sum += (0.6f * glow + bvhvec3( 0.4f / 3 * (glow.x + glow.y + glow.z) )) * (1 / (2.4f * 64)); // a bit less colourful
		}
		glass.colors.push_back( Pack( bvhvec3( sqrtf( sum.x ), sqrtf( sum.y ), sqrtf( sum.z ) ) ) );
	}
	// The w's: the material with that texture, where the light starts, and the cosine at the edge of the cone.
	lights[1] = { bvhvec4( lamp, (float)materials.size() ), bvhvec4( color, start ), bvhvec4( D, before / sqrtf( before * before + radius * radius ) ) };
	materials.push_back( { &glass, 0, 0, false } );
}

// ---- Loading ----

static void LoadScene()
{
	for (const char* p : { "../../", "../", "" }) if (std::ifstream( p + std::string( "testdata/sibenik/sibenik.obj" ) )) root = p;
	if (!std::ifstream( root + "testdata/sibenik/sibenik.obj" ))
		printf( "testdata/sibenik/sibenik.obj not found: this demo needs the Sibenik model (CC BY-NC)\n" ), exit( 1 );
	const std::string sibenik = "testdata/sibenik/", willow = "testdata/bark_willow/bark_willow_02_";
	stone = LoadTexture( sibenik + "kamen.png", sibenik + "kamen-bump.png" );
	marble = LoadTexture( sibenik + "mramor6x6.png", sibenik + "mramor6x6-bump.png" );
	AddNormalMap( stone, 0.07f, 4.2f ), AddNormalMap( marble, 0.03f, 1.8f );
	column = LoadTexture( sibenik + "KAMEN-stup.png" );
	const Texture scan = LoadTexture( willow + "diff_2k.jpg", willow + "disp_2k.png" );
	bark = BakeBark( scan, 2048, 4096, 2, 4 ), twig = BakeBark( scan, 1024, 1024, 1, 2 ), wood = MakeWood();
	plate.w = plate.h = 2048, plate.heights.resize( plate.w * plate.h );
	for (int i = 0; i < plate.w * plate.h; i++)
		PlateNormal( (i % plate.w + 0.5f) / plate.w, (i / plate.w + 0.5f) / plate.h, &plate.heights[i] );
	AddCathedral(), AddTree(), AddPlate( bvhvec3( -0.8f, -12.2f, -7.27f ) );
	lights[0] = { bvhvec4( 5.5f, -6, -2.5f, -1 ), bvhvec4( 13, 12, 13, 0 ), bvhvec4( 0, 0, 0, -2 ) };
	AddSpotLight( bvhvec3( -19.7f, -2.6f, 0 ), 1.8f, bvhvec3( -4.42f, -10.4f, 0.7f ), bvhvec3( 8200, 4900, 2500 ), 40 ); // its ring of clear glass is on the sprout
	for (Material& m : materials) m.glow = m.glow * bvhvec3( 0.38f, 0.46f, 0.72f ); // dusk; after the spotlight, which has the colours of the glass by day
	AddWallLamps( bvhvec4( -15.8f, -15.1f, 6.95f, 3.7f ), bvhvec3( 48, 27, 12 ), 6, -0.8f );
}

// For the trunk, the branches and the gold plate.
static BVH_Displaced* BuildDisplaced( const Object& o )
{
	const uint32_t vertices = (uint32_t)o.P.size();
	const Texture& t = *materials[o.material[0]].texture;
	std::vector<uint32_t> indices( vertices );
	for (uint32_t i = 0; i < vertices; i++) indices[i] = i;
	BVH_Displaced* bvh = new BVH_Displaced();
	bvh->displacementSettings.level = o.level;
	bvh->displacementSettings.heightScale = o.heightScale, bvh->displacementSettings.heightOffset = o.heightOffset;
	// In a GPU TLAS all objects share these settings: they become build options of the kernel.
	bvh->displacementSettings.gpuItemLevel = 0, bvh->displacementSettings.compactBoxes = true;
	bvh->displacementSettings.band = BVH_Displaced::BAND_ON, bvh->displacementSettings.slab = BVH_Displaced::SLAB_OFF;
	bvh->Build( o.P.data(), o.N.data(), o.uv.data(), vertices, indices.data(), vertices / 3, t.heights.data(), t.w, t.h );
	return bvh;
}

#ifndef LIGHTMAP_FILE
#define LIGHTMAP_FILE "testdata/sibenik/lightmaps.bin" // made by tools/bake_sibenik.cpp
#endif

#ifndef BAKING // tools/bake_sibenik.cpp includes this file for the scene above, and does without the rest
#define FENSTER_APP_IMPLEMENTATION // fenster opens the window and calls Init, Tick and Shutdown.
#define SCRWIDTH 960
#define SCRHEIGHT 540
#include "external/fenster.h" // Header-only, cross-platform graphics.
#define TINY_OCL_IMPLEMENTATION // The same for tinyocl, the small OpenCL wrapper that comes with TinyBVH.
#include "tiny_ocl.h"

// ---- The GPU side ----

static std::vector<BLASInstance> instances;
static std::vector<BVHBase*> blasses; // one per object: a BVH_GPU if it is flat, else a BVH_Displaced
static BVH_GPU tlas;

struct Instance { bvhvec4 rows[3]; uint32_t blas, mask, index, dummy; }; // struct Instance in kernels/tlasblas.cl
struct BLASDesc { uint32_t type, nodes, prims, dummy[5]; }; // struct BLASDesc there; offsets in blocks of 16 bytes
struct GPUMaterial { bvhvec4 color, glow; uint32_t texels, width, height, normals; }; // struct Material in our kernel file
struct GPUTriangle { float corners[3][7], tangent[3], side; uint32_t material; }; // struct Triangle there
struct Size { uint32_t x, y; }; // an OpenCL uint2 argument
static tinyocl::Kernel* render = 0;
static const int SHADOWMAP = 1024; // texels along each side of the spotlight's shadow map, for the haze: 5 mm each at the tree
static tinyocl::Buffer* gpuData[12], * gpuSums = 0, * gpuImage = 0;
static std::vector<uint32_t> image( SCRWIDTH * SCRHEIGHT );

// The lightmaps, made by tools/bake_sibenik.cpp, which describes the file.
static std::vector<bvhvec2> lightUV; // three per triangle, for the triangles of all objects in order
static std::vector<uint64_t> lightTexels; // two per texel, each of four 16-bit floats: the light and its direction
static uint32_t lightSize[2]; // width and height
static void LoadLightmaps()
{
	const std::string name = root + LIGHTMAP_FILE;
	const char* how = "run tools/bake_sibenik (see tools/bake_sibenik.cpp) to make it";
	std::ifstream f( name, std::ios::binary );
	uint32_t head[4] = {}, triangles = 0;
	Light used[3] = {};
	for (const Object& o : objects) triangles += (uint32_t)o.P.size() / 3;
	if (!f) printf( "%s not found: %s\n", name.c_str(), how ), exit( 1 );
	f.read( (char*)head, sizeof( head ) ), f.read( (char*)used, sizeof( used ) );
	bool same = f && head[0] == triangles;
	for (int i = 0; i < 36; i++) same &= fabsf( ((float*)used)[i] - ((const float*)lights)[i] ) < 0.001f;
	if (!same) printf( "%s is for another version of the scene: %s\n", name.c_str(), how ), exit( 1 );
	lightSize[0] = head[1], lightSize[1] = head[2];
	lightUV.resize( triangles * 3 ), lightTexels.resize( (size_t)head[1] * head[2] * 2 );
	f.read( (char*)lightUV.data(), lightUV.size() * 8 ), f.read( (char*)lightTexels.data(), lightTexels.size() * 8 );
	if (!f) printf( "%s is too short: %s\n", name.c_str(), how ), exit( 1 );
}

static uint32_t Append( std::vector<bvhvec4>& pool, const void* data, const uint64_t bytes ) // returns the first block
{
	const size_t first = pool.size();
	pool.resize( first + (size_t)(bytes + 15) / 16, bvhvec4( 0 ) );
	memcpy( (void*)(pool.data() + first), data, (size_t)bytes );
	return (uint32_t)first;
}

static void InitGPU()
{
	// All objects of one BLAS type share their buffers: 'displaced' holds the data of every BVH_Displaced, 'nodes' and
	// 'triangles' that of the plain objects. A BLASDesc says where an object's data starts (see kernels/tlasblas.cl).
	std::vector<bvhvec4> displaced, nodes, triangles;
	std::vector<BLASDesc> descs;
	std::vector<GPUTriangle> shading; // what the kernel needs of a triangle to shade it, for all objects
	uint32_t stack = 0;
	for (size_t k = 0; k < objects.size(); k++)
	{
		const Object& o = objects[k];
		BLASDesc d = {};
		if (o.level)
		{
			const BVH_Displaced& b = *(BVH_Displaced*)blasses[k];
			struct { uint32_t level, triangles; float step, lo; } head = { b.Level(), b.triCount, b.H16Step(), b.H16Lo() };
			std::vector<float> heights( (size_t)b.GPUHeightFloats() );
			b.GetGPUHeights( heights.data() );
			d.type = 6, d.nodes = Append( displaced, b.GetGPUItemNodes(), b.GPUItemNodeBytes() );
			d.prims = Append( displaced, b.GetGPUFaces(), b.GPUFaceBytes() );
			d.dummy[0] = Append( displaced, b.GetGPUItems(), b.GPUItemBytes() );
			d.dummy[1] = Append( displaced, b.GetGPUBoxes(), 16ull * b.triCount * b.GPUBoxesPerFace() ); // without the slope bytes
			d.dummy[2] = Append( displaced, &head, 16 ), Append( displaced, heights.data(), b.GPUHeightBytes() );
			d.dummy[3] = Append( displaced, b.GetGPUCorners(), b.GPUCornerBytes() );
			stack = tinybvh_max( stack, b.GPUStackSize() );
			if (!strstr( b.GPUOptions(), "COMPACT" )) printf( "a BVH_Displaced has no compact boxes\n" ), exit( 1 );
		}
		else
		{
			const BVH_GPU& b = *(BVH_GPU*)blasses[k];
			d.nodes = Append( nodes, b.bvhNode, b.usedNodes * sizeof( BVH_GPU::BVHNode ) );
			d.prims = Append( triangles, b.orderedVerts.data, b.orderedVerts.count * sizeof( bvhvec4 ) );
		}
		d.dummy[4] = (uint32_t)shading.size(), descs.push_back( d ); // the traversal does not use this one
		for (size_t i = 0; i < o.P.size(); i += 3)
		{
			// The tangent is the way u grows over the triangle, for the normal map; side: -1 if the map is mirrored.
			const bvhvec3 e1 = o.P[i + 1] - o.P[i], e2 = o.P[i + 2] - o.P[i];
			const bvhvec2 a = o.uv[i + 1] - o.uv[i], b = o.uv[i + 2] - o.uv[i];
			const float side = a.x * b.y - a.y * b.x < 0 ? -1.0f : 1.0f;
			const bvhvec3 T = side * (b.y * e1 - a.y * e2), t = T * (1 / tinybvh_max( tinybvh_length( T ), 1e-20f ));
			const std::vector<bvhvec3>& N = o.N;
			const std::vector<bvhvec2>& uv = o.uv;
			GPUTriangle g = { {}, { t.x, t.y, t.z }, side, o.material[i / 3] };
			for (int c = 0; c < 3; c++)
			{
				const bvhvec2 m = lightUV[shading.size() * 3 + c];
				const float corner[7] = { N[i + c].x, N[i + c].y, N[i + c].z, uv[i + c].x, uv[i + c].y, m.x, m.y };
				memcpy( g.corners[c], corner, sizeof( corner ) );
			}
			shading.push_back( g );
		}
	}
	std::vector<GPUMaterial> surfaces;
	std::vector<uint32_t> texels;
	std::map<const Texture*, uint32_t> firstTexel;
	for (const Material& m : materials)
	{
		GPUMaterial g = { bvhvec4( m.color, m.gold ? 1.0f : 0.0f ), bvhvec4( m.glow, m.leaf ? 1.0f : 0.0f ), 0, 0, 0, 0 };
		if (m.texture && !m.texture->colors.empty())
		{
			const Texture& t = *m.texture;
			if (!firstTexel.count( &t )) firstTexel[&t] = (uint32_t)texels.size(),
				texels.insert( texels.end(), t.colors.begin(), t.colors.end() ),
				texels.insert( texels.end(), t.normals.begin(), t.normals.end() );
			g.texels = firstTexel[&t], g.width = t.w, g.height = t.h;
			if (!t.normals.empty()) g.normals = g.texels + t.w * t.h;
		}
		surfaces.push_back( g );
	}
	// The instances in the order of the TLAS leaves. Nothing is moved or turned here, so each has the identity matrix.
	std::vector<Instance> records;
	for (uint32_t i = 0; i < (uint32_t)instances.size(); i++)
	{
		const uint32_t k = tlas.bvh.primIdx[i];
		records.push_back( { { bvhvec4( 1, 0, 0, 0 ), bvhvec4( 0, 1, 0, 0 ), bvhvec4( 0, 0, 1, 0 ) }, k, ~0u, k, 0 } );
	}
	// Copy it all to the GPU.
	if (!tinyocl::Kernel::InitCL()) printf( "no OpenCL GPU found\n" ), exit( 1 );
	cl_ulong most = 0, memory = 0;
	clGetDeviceInfo( tinyocl::Kernel::GetDevice(), CL_DEVICE_MAX_MEM_ALLOC_SIZE, sizeof( most ), &most, 0 );
	clGetDeviceInfo( tinyocl::Kernel::GetDevice(), CL_DEVICE_GLOBAL_MEM_SIZE, sizeof( memory ), &memory, 0 );
	uint64_t total = 0;
	int count = 0;
	auto upload = [&]( const auto& data )
	{
		const uint64_t bytes = data.size() * sizeof( data[0] );
		tinyocl::Buffer* b = bytes > most || (total += bytes) > memory ? 0 : new tinyocl::Buffer( (uint32_t)bytes,
			(void*)data.data(), tinyocl::Buffer::READONLY | tinyocl::Buffer::DEVICEONLY );
		if (!b || !*b->GetDevicePtr()) printf( "the GPU has no room for a buffer of %.0f MB\n", bytes * 1e-6 ), exit( 1 );
		gpuData[count++] = b;
	};
	std::vector<BVH_GPU::BVHNode> tlasNodes( tlas.bvhNode, tlas.bvhNode + tlas.usedNodes );
	upload( tlasNodes ), upload( records ), upload( descs ), upload( nodes ), upload( triangles ), upload( displaced );
	upload( surfaces ), upload( shading ), upload( texels ), upload( std::vector<Light>( lights, lights + 3 ) );
	upload( lightTexels );
	gpuData[count] = new tinyocl::Buffer( SHADOWMAP * SHADOWMAP * 4, 0, tinyocl::Buffer::DEVICEONLY ), total += SHADOWMAP * SHADOWMAP * 4;
	printf( "on the GPU: %.0f MB, of which %.0f MB for the displaced surfaces\n", total * 1e-6, displaced.size() * 16e-6 );
	gpuSums = new tinyocl::Buffer( SCRWIDTH * SCRHEIGHT * 16 );
	gpuImage = new tinyocl::Buffer( SCRWIDTH * SCRHEIGHT * 4, image.data() );
	// The kernel: tlasblas.cl, the traversal it includes, and our own file, as one program.
	auto read = [&]( const char* file )
	{
		std::stringstream s;
		s << std::ifstream( root + file ).rdbuf();
		if (s.str().empty()) printf( "%s: not found\n", file ), exit( 1 );
		return s.str() + "\n";
	};
	std::string source = read( "kernels/tlasblas.cl" );
	const std::string include = "#include \"traverse_displaced.cl\"";
	source.replace( source.find( include ), include.size(), read( "kernels/traverse_displaced.cl" ) );
	source += "constant float profile[16] = {";
	for (float f : profile) source += " " + std::to_string( f ) + "f,";
	source += " };\n" + read( "examples_new/demo_displacement_gpu.cl" );
	const char* text = source.c_str();
	const std::string options = "-DBLAS_CWBVH=0 -DBLAS_DISPLACED=1 -DDISP_COMPACT_BOXES -DDISP_BAND -DDISP_TREE_STACK=" +
		std::to_string( stack ) + " -DSHADOWMAP=" + std::to_string( SHADOWMAP ) + (tinyocl::Kernel::isNVidia ? " -DISNVIDIA" : tinyocl::Kernel::isAMD ? " -DISAMD" : "");
	cl_program program = clCreateProgramWithSource( tinyocl::Kernel::GetContext(), 1, &text, 0, 0 );
	if (clBuildProgram( program, 0, 0, options.c_str(), 0, 0 ) != CL_SUCCESS) // on an error, print the log and stop
	{
		static char log[16384];
		clGetProgramBuildInfo( program, tinyocl::Kernel::GetDevice(), CL_PROGRAM_BUILD_LOG, sizeof( log ), log, 0 );
		printf( "%s\n", log ), exit( 1 );
	}
	render = new tinyocl::Kernel( program, (char*)"render" );
	tinyocl::Kernel shadows( program, (char*)"shadows" );
	tinyocl::Buffer** d = gpuData;
	shadows.SetArguments( d[0], d[1], d[2], d[3], d[4], d[5], d[9], d[11] );
	shadows.Run( SHADOWMAP * SHADOWMAP, 64 );
	clFinish( tinyocl::Kernel::GetQueue() );
}

// ---- Rendering ----

struct View { bvhvec3 eye, target; };
static const View views[] = { { { -8.8f, -13.3f, 2.2f }, { -2.9f, -12, 0.3f } }, // the tree
	{ { 0.9f, -12.7f, -4.6f }, { -0.65f, -12.2f, -7.27f } }, // the gold plate
	{ { -13.2f, -13.2f, 2.6f }, { 2, -10.6f, -0.9f } }, { { 4.2f, -12.6f, -2.4f }, { -8, -11.6f, 1.2f } } }; // the nave
static int view = -1, frame = 0; // view -1: the camera moves; frame: frames rendered for this view
// The camera's way around the tree, a key every 4 seconds. Where keys are close together it is slow: at the gold plate.
static const View orbit[] = {
	{ { -8.6f, -12.9f, 2.3f }, { -3.7f, -11.8f, 0.4f } }, { { -6.6f, -12, 3 }, { -4, -11, 1 } },
	{ { -3.4f, -10.8f, 3.2f }, { -4.6f, -10.3f, 2 } }, { { -0.9f, -12.3f, 2 }, { -6.5f, -9.9f, 1 } },
	{ { 0.4f, -13.8f, 1.3f }, { -3.4f, -13.7f, -0.1f } }, { { 0.6f, -13.5f, -1.6f }, { -3, -13.3f, -1 } },
	{ { -0.6f, -12.6f, -2.8f }, { -2.4f, -12.3f, -5.6f } }, { { -1.9f, -12.5f, -3.6f }, { -0.9f, -12.2f, -7.2f } },
	{ { -2.4f, -12.5f, -4.2f }, { -0.9f, -12.2f, -7.2f } }, { { -2.9f, -12.5f, -3.6f }, { -1.1f, -12.2f, -7 } },
	{ { -2.7f, -12.8f, -2.3f }, { 3.8f, -13.9f, 2.2f } }, { { -5.6f, -12.9f, -2.4f }, { -3, -12.2f, -0.6f } },
	{ { -8.2f, -13.2f, -0.8f }, { -3.7f, -12, 0.1f } } };
static View Orbit( const float seconds ) // a closed Catmull-Rom curve through the keys
{
	const int keys = sizeof( orbit ) / sizeof( View ), i = (int)(seconds / 4);
	const float t = seconds / 4 - i, t2 = t * t, t3 = t2 * t;
	const float w[4] = { 2 * t2 - t3 - t, 2 - 5 * t2 + 3 * t3, t + 4 * t2 - 3 * t3, t3 - t2 };
	View v = { bvhvec3( 0 ), bvhvec3( 0 ) };
	for (int k = 0; k < 4; k++)
	{
		const View& key = orbit[(i + k + keys - 1) % keys];
		v.eye += 0.5f * w[k] * key.eye, v.target += 0.5f * w[k] * key.target;
	}
	return v;
}
static const int FRAMES = 16;
void Init()
{
	Timer timer;
	LoadScene(), LoadLightmaps();
	for (const Object& o : objects)
	{
		if (o.level) { blasses.push_back( BuildDisplaced( o ) ); continue; }
		BVH_GPU* bvh = new BVH_GPU();
		bvh->Build( o.P.data(), (uint32_t)o.P.size() / 3 ), blasses.push_back( bvh );
	}
	for (size_t i = 0; i < objects.size(); i++) instances.push_back( BLASInstance( (uint32_t)i ) );
	tlas.Build( instances.data(), (uint32_t)instances.size(), blasses.data(), (uint32_t)blasses.size() );
	InitGPU();
	printf( "%zu objects, ready after %.1f s\n", objects.size(), timer.elapsed() );
}

void Tick( float elapsed, fenster& f, uint32_t* buf )
{
	static bool wasDown = false;
	const bool down = f.keys[' '] != 0;
	static float seconds = 0;
	if (down && !wasDown) view = view == 3 ? -1 : view + 1, frame = 0;
	wasDown = down;
	if (view < 0) frame = 0, seconds += elapsed;
	if (frame == FRAMES) return; // done
	const View v = view < 0 ? Orbit( seconds ) : views[view];
	const bvhvec3 eye = v.eye, ahead = tinybvh_normalize( v.target - eye );
	const bvhvec3 right = tinybvh_normalize( tinybvh_cross( ahead, bvhvec3( 0, 1, 0 ) ) ), up = tinybvh_cross( right, ahead );
	const Size size = { SCRWIDTH, SCRHEIGHT };
	tinyocl::Buffer** d = gpuData;
	render->SetArguments( d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7], d[8], d[9], d[10], d[11], gpuSums, gpuImage, bvhvec4( eye, 0 ),
		bvhvec4( ahead, 0 ), bvhvec4( right, 0 ), bvhvec4( up, 0 ), size, Size{ lightSize[0], lightSize[1] },
		(uint32_t)frame, view < 0 ? 4u : 1u ); // rays per pixel: more if the image cannot get sharper over time
	render->Run( SCRWIDTH * SCRHEIGHT, 64 ); // the window's width is a multiple of 8 and its height of 4: see the kernel's tiles
	gpuImage->CopyFromDevice(); // waits for the kernel, then copies the image back
	memcpy( buf, image.data(), SCRWIDTH * SCRHEIGHT * 4 );
	frame++;
}

void Shutdown() {}
#endif
