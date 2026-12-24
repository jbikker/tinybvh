// Displacement mapping demo: the Sibenik cathedral, with real stone and marble relief from the model's own bump maps, a
// low-poly tree trunk with scanned bark, and a gold plate of two triangles with 150 spheres on it, in a wooden frame.
// Every displaced surface is a BVH_Displaced in one TLAS. Rendered on the CPU with rays only: primary rays, shadow rays,
// ambient occlusion rays, and mirror rays for the gold. SPACE shows the next view; an image gets sharper for 16 frames.
// Needs testdata/sibenik (by Marko Dabrovic, CC BY-NC: not part of TinyBVH) and testdata/bark_willow (CC0).
// Build using:
// Windows: cl /O2 /EHsc /std:c++17 /arch:AVX2 /I. /I.. demo_displacement.cpp user32.lib gdi32.lib
// Linux:   g++ -O2 -std=c++17 -mavx2 -mfma -pthread -I. -I.. demo_displacement.cpp -o demo_displacement -lX11
// Apple:   clang++ -O2 -std=c++17 -I. -I.. demo_displacement.cpp -o demo_displacement -framework Cocoa

#define FENSTER_APP_IMPLEMENTATION // fenster opens the window and calls Init, Tick and Shutdown.
#define SCRWIDTH 960
#define SCRHEIGHT 540
#include "external/fenster.h" // Header-only, cross-platform graphics.
#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"
#define STB_IMAGE_IMPLEMENTATION // stb_image loads the images.
#include "external/stb_image.h"
#include <cmath> // sinf, cosf, powf, expf, sqrtf, floorf, log2f, lroundf
#include <cstdio> // printf
#include <cstdlib> // exit, atoi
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
	std::vector<uint32_t> colors; // 0xRRGGBB
	std::vector<float> heights; // 0..1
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
			return bvhvec3( (float)(t >> 16), (float)((t >> 8) & 255), (float)(t & 255) ) * (1 / 255.0f); } );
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
		t.colors[x + y * w] = Pack( bvhvec3( sqrtf( color.x ), sqrtf( color.y ), sqrtf( color.z ) ) );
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

struct Mesh { std::vector<bvhvec4> P; std::vector<bvhvec3> N; std::vector<bvhvec2> uv; }; // three vertices per triangle
struct Object // one instance in the TLAS
{
	Mesh mesh;
	BVHBase* bvh = 0; // a BVH_Displaced if displaced, else a BVH; kept until the end
	bool displaced = false, gold = false;
	const Texture* texture = 0;
	bvhvec3 color = bvhvec3( 0.6f ), glow = bvhvec3( 0 );
};
static std::vector<Object> objects;
static std::vector<BLASInstance> instances;
static std::vector<BVHBase*> blasses;
static BVH tlas;
static Texture stone, marble, column, bark, twig, wood, plate;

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

static Object& AddObject( Mesh&& mesh, const Texture* texture )
{
	Object o;
	o.mesh = std::move( mesh ), o.texture = texture;
	BVH* bvh = new BVH();
	bvh->Build( o.mesh.P.data(), (uint32_t)o.mesh.P.size() / 3 ), o.bvh = bvh;
	objects.push_back( std::move( o ) );
	return objects.back();
}

// Add a displaced mesh. A BVH_Displaced has one level for all its triangles, so there is one per level. The level follows
// from the size of the triangle on the height map: the micro-triangles have edges of two to four texels, but not below 3 mm
// (a few triangles have badly stretched texture coordinates). A needle goes one level lower, so its boxes stay compact.
static void AddDisplaced( const Mesh& mesh, const Texture* texture, const float scale, const float offset )
{
	Mesh levels[BVH_Displaced::MAX_LEVEL + 1];
	for (size_t i = 0; i < mesh.P.size(); i += 3)
	{
		float longest = 0, metres = 0;
		for (int k = 0; k < 3; k++)
		{
			const bvhvec2 d = mesh.uv[i + (k + 1) % 3] - mesh.uv[i + k];
			metres = tinybvh_max( metres, tinybvh_length( bvhvec3( mesh.P[i + (k + 1) % 3] - mesh.P[i + k] ) ) );
			longest = tinybvh_max( longest, sqrtf( d.x * d.x * texture->w * texture->w + d.y * d.y * texture->h * texture->h ) );
		}
		const bvhvec3 cross = tinybvh_cross( bvhvec3( mesh.P[i + 1] - mesh.P[i] ), bvhvec3( mesh.P[i + 2] - mesh.P[i] ) );
		const int needle = metres * metres > 1e5f * tinybvh_length( cross ) ? 1 : 0; // 100,000 times as long as it is wide
		const int level = tinybvh_clamp( (int)log2f( tinybvh_min( longest / 2, metres / 0.003f ) + 1e-6f ) - needle, 4, 10 );
		for (int k = 0; k < 3; k++) AddCorner( levels[level], mesh, i + k );
	}
	for (int level = 4; level <= 10; level++) if (!levels[level].P.empty())
	{
		Object o;
		o.mesh = std::move( levels[level] ), o.texture = texture, o.displaced = true;
		const uint32_t vertices = (uint32_t)o.mesh.P.size();
		std::vector<uint32_t> indices( vertices );
		for (uint32_t i = 0; i < vertices; i++) indices[i] = i;
		BVH_Displaced* bvh = new BVH_Displaced();
		bvh->displacementSettings.level = level;
		bvh->displacementSettings.heightScale = scale, bvh->displacementSettings.heightOffset = offset;
		bvh->Build( o.mesh.P.data(), o.mesh.N.data(), o.mesh.uv.data(), vertices, indices.data(), vertices / 3,
			texture->heights.data(), texture->w, texture->h );
		printf( "  level %2d: %6u triangles, %5.1f M micro-triangles, %4.0f MB\n", level, vertices / 3,
			vertices / 3 * powf( 4, (float)level ) * 1e-6f, bvh->Bytes() * 1e-6f );
		o.bvh = bvh, objects.push_back( std::move( o ) );
	}
}

// ---- Texel-aligned walls ----

// The mortar joints follow the texels, but the model's triangles do not: micro-triangles across a joint make it jagged. So
// flat walls are cut again, into squares of 2^n x 2^n texels with their corners on texel centres. A wall is a plane with
// one mapping: the point at texel (x, y) is O + x A + y B.
struct Wall { bvhvec3 O, A, B, N; float area; std::vector<size_t> triangles; };
typedef std::vector<bvhvec2> Piece; // in texels
static const float MINAREA = 0.5f; // square metres: smaller walls are not cut
static const float SMALLEST = 32; // texels: the smallest square; at the border of a wall the pieces in it stay as they are

static float Area( const Piece& p )
{
	float a = 0;
	for (size_t i = 2; i < p.size(); i++)
		a += (p[i - 1].x - p[0].x) * (p[i].y - p[0].y) - (p[i - 1].y - p[0].y) * (p[i].x - p[0].x);
	return 0.5f * fabsf( a );
}

static Piece Clip( Piece p, const float x, const float y, const float size ) // to a square (Sutherland-Hodgman)
{
	for (int side = 0; side < 4; side++)
	{
		auto inside = [&]( const bvhvec2& a ) { return side == 0 ? a.x - x : side == 1 ? x + size - a.x
			: side == 2 ? a.y - y : y + size - a.y; };
		Piece out;
		for (size_t i = 0; i < p.size(); i++)
		{
			const bvhvec2 a = p[i], b = p[(i + 1) % p.size()];
			const float da = inside( a ), db = inside( b );
			if (da >= 0) out.push_back( a );
			if ((da > 0 && db < 0) || (da < 0 && db > 0)) out.push_back( a + (da / (da - db)) * (b - a) );
		}
		p = out;
	}
	return p;
}

static void Cut( Mesh& out, const Wall& w, const std::vector<Piece>& parts, const float x, const float y, const float size )
{
	auto add = [&]( const bvhvec2& t ) { AddVertex( out, w.O + t.x * w.A + t.y * w.B,
		(t + bvhvec2( 0.5f, 0.5f )) * (1.0f / stone.w) ), out.N.push_back( w.N ); };
	std::vector<Piece> clipped;
	float area = 0;
	for (const Piece& p : parts)
	{
		const Piece c = Clip( p, x, y, size );
		if (Area( c ) > 1e-3f) clipped.push_back( c ), area += Area( c );
	}
	if (clipped.empty()) return;
	if (area > 0.9995f * size * size) // the wall fills the square: two triangles
	{
		bvhvec2 a( x, y ), b( x + size, y ), c( x + size, y + size ), d( x, y + size );
		if (tinybvh_dot( tinybvh_cross( w.A, w.B ), w.N ) < 0) std::swap( b, d ); // a mirrored mapping
		for (const bvhvec2& t : { b, c, a, d, a, c }) add( t );
	}
	else if (size > SMALLEST) for (int i = 0; i < 4; i++)
		Cut( out, w, clipped, x + (i & 1) * size / 2, y + (i >> 1) * size / 2, size / 2 );
	else for (const Piece& p : clipped) for (size_t i = 2; i < p.size(); i++)
		if (Area( { p[0], p[i - 1], p[i] } ) > 1e-3f) add( p[0] ), add( p[i - 1] ), add( p[i] );
}

static Mesh AlignWalls( const Mesh& m )
{
	Mesh out;
	std::vector<Wall> walls;
	auto texel = [&]( size_t i ) { return m.uv[i] * (float)stone.w - bvhvec2( 0.5f, 0.5f ); };
	for (size_t i = 0; i < m.P.size(); i += 3)
	{
		const bvhvec3 P = m.P[i], e1 = m.P[i + 1] - m.P[i], e2 = m.P[i + 2] - m.P[i], C = tinybvh_cross( e1, e2 );
		const bvhvec2 a = texel( i + 1 ) - texel( i ), b = texel( i + 2 ) - texel( i );
		const float det = a.x * b.y - a.y * b.x, area = 0.5f * tinybvh_length( C );
		const bvhvec3 N = C * (0.5f / tinybvh_max( area, 1e-12f ));
		bool flat = fabsf( det ) > 0.05f && area > 1e-5f, found = false;
		for (int k = 0; k < 3; k++) flat &= tinybvh_dot( N, m.N[i + k] ) > 0.9999f;
		if (!flat) { for (int k = 0; k < 3; k++) AddCorner( out, m, i + k ); continue; }
		for (Wall& w : walls) if (!found && tinybvh_dot( w.N, N ) > 0.9999f)
		{
			found = true; // if all three vertices are within 4 mm of where the wall's mapping puts them
			for (int k = 0; k < 3; k++) found &= tinybvh_length( w.O + texel( i + k ).x * w.A + texel( i + k ).y * w.B
				- bvhvec3( m.P[i + k] ) ) < 0.004f;
			if (found) w.triangles.push_back( i ), w.area += area;
		}
		if (found) continue;
		const bvhvec3 A = (b.y * e1 - a.y * e2) * (1 / det), B = (a.x * e2 - b.x * e1) * (1 / det);
		walls.push_back( { P - texel( i ).x * A - texel( i ).y * B, A, B, N, area, { i } } );
	}
	for (const Wall& w : walls)
	{
		if (w.area < MINAREA) { for (size_t i : w.triangles) for (int k = 0; k < 3; k++) AddCorner( out, m, i + k ); continue; }
		std::vector<Piece> parts;
		bvhvec2 lo( 1e9f, 1e9f ), hi( -1e9f, -1e9f );
		for (size_t i : w.triangles)
		{
			parts.push_back( { texel( i ), texel( i + 1 ), texel( i + 2 ) } );
			for (const bvhvec2& t : parts.back()) lo.x = tinybvh_min( lo.x, t.x ), lo.y = tinybvh_min( lo.y, t.y ),
				hi.x = tinybvh_max( hi.x, t.x ), hi.y = tinybvh_max( hi.y, t.y );
		}
		for (float y = floorf( lo.y / 256 ) * 256; y < hi.y; y += 256)
			for (float x = floorf( lo.x / 256 ) * 256; x < hi.x; x += 256) Cut( out, w, parts, x, y, 256 );
	}
	return out;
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
		// Each wall moves along its own normal, so small gaps open where walls meet: 0.2 to 0.4% of the rays leave there. The
		// outside walls stay out: seen through a gap they are brightly lit lines, without them a gap is as dark as a joint.
		if (name == "zid_vani") continue;
		AddNormals( m, 0.8f );
		if (name == "pod") printf( "marble floor\n" ), AddDisplaced( m, &marble, 0.03f, -0.03f );
		else if (name == "kamen_zid") printf( "stone walls\n" ), AddDisplaced( AlignWalls( m ), &stone, 0.07f, -0.06f );
		else if (name == "kamen_zid_prozor" || name == "pod_rub") printf( "more stone\n" ), AddDisplaced( m, &stone, 0.07f, -0.06f );
		else if (name == "stupovi" || name == "rozeta" || name == "kamen_zid_parapet") AddObject( std::move( m ), &column );
		else
		{
			Object& o = AddObject( std::move( m ), 0 );
			if (name == "pod_tepih") o.color = bvhvec3( 0.35f, 0.02f, 0.02f ); // the carpet
			if (name == "sprljci") o.color = bvhvec3( 0.05f ); // the window bars
			if (name == "staklo") o.glow = bvhvec3( 1.5f, 1.8f, 2.3f ); // the windows
			if (name == "staklo_crveno") o.glow = bvhvec3( 2, 0.2f, 0.1f );
			if (name == "staklo_zeleno") o.glow = bvhvec3( 0.2f, 1.4f, 0.3f );
			if (name == "staklo_plavo") o.glow = bvhvec3( 0.2f, 0.4f, 2.4f );
			if (name == "staklo_zuto") o.glow = bvhvec3( 2, 1.5f, 0.3f );
		}
	}
}

// A trunk or a branch: a bent, uneven tube, low-poly, with roots at the bottom if flare > 0. The map covers it once.
static void AddTube( Mesh& m, const bvhvec3 from, const bvhvec3 axis, const bvhvec3 bend, const float length, const int sides,
	const int rings, const float r0, const float r1, const float flare, const float jagged, const int seed )
{
	const bvhvec3 Z = tinybvh_normalize( axis );
	const bvhvec3 X = tinybvh_normalize( tinybvh_cross( fabsf( Z.y ) > 0.9f ? bvhvec3( 1, 0, 0 ) : bvhvec3( 0, 1, 0 ), Z ) );
	const bvhvec3 Y = tinybvh_cross( Z, X );
	auto vertex = [&]( int side, int ring )
	{
		const int i = side % sides; // the last side is the first one again, with u = 1
		const float t = (float)ring / rings, a = 2 * PI * i / sides;
		const float h = powf( t, flare > 0 ? 1.35f : 1 ) * length + (ring == rings ? jagged * (Hash( i, seed ) - 0.3f) : 0);
		const float lobe = sinf( 2.5f * a + 0.6f ), wave = 0.1f * sinf( 2 * a + 2.2f * t + seed ) + 0.07f * sinf( 3 * a - 3 * t );
		const float r = (r0 + (r1 - r0) * t) * (1 + wave) + flare * expf( -1.5f * h ) * (0.45f + 0.55f * fabsf( lobe * lobe * lobe ));
		AddVertex( m, from + h * Z + (t * t) * bend + (r * cosf( a )) * X + (r * sinf( a )) * Y,
			bvhvec2( (float)side / sides, h / length ) );
	};
	for (int j = 0; j < rings; j++) for (int i = 0; i < sides; i++)
		vertex( i, j ), vertex( i + 1, j ), vertex( i + 1, j + 1 ), vertex( i, j ), vertex( i + 1, j + 1 ), vertex( i, j + 1 );
	for (int i = 0; i < sides; i++) // the broken top
		vertex( i, rings ), vertex( i + 1, rings ), AddVertex( m, from + (length - 0.5f * jagged) * Z + bend, bvhvec2( 0.5f, 1.2f ) );
}

static void AddTree()
{
	const bvhvec3 base( -3.5f, -15.45f, 0.3f );
	Mesh trunk, branches;
	AddTube( trunk, base, bvhvec3( 0, 1, 0 ), bvhvec3( 0.5f, 0, 0 ), 5.6f, 16, 10, 0.78f, 0.52f, 0.75f, 1, 1 );
	AddTube( branches, base + bvhvec3( 0.35f, 3.6f, 0.1f ), bvhvec3( 0.75f, 0.62f, 0.35f ), bvhvec3( 0, 0.24f, 0 ), 2, 9, 4,
		0.3f, 0.17f, 0, 0.35f, 2 );
	AddTube( branches, base + bvhvec3( 0.15f, 4.3f, -0.1f ), bvhvec3( -0.55f, 0.7f, -0.6f ), bvhvec3( 0, 0.18f, 0 ), 1.5f, 9, 4,
		0.26f, 0.15f, 0, 0.3f, 3 );
	AddNormals( trunk, 0.3f ), AddNormals( branches, 0.3f );
	printf( "tree\n" ), AddDisplaced( trunk, &bark, 0.16f, -0.08f ), AddDisplaced( branches, &twig, 0.09f, -0.045f );
}

static void AddPlate( const bvhvec3 center )
{
	const float s = PLATE / 2;
	Mesh gold, frame;
	for (const bvhvec2& p : { bvhvec2( -s, -s ), bvhvec2( s, -s ), bvhvec2( s, s ), bvhvec2( -s, -s ), bvhvec2( s, s ),
		bvhvec2( -s, s ) })
		AddVertex( gold, center + bvhvec3( p.x, p.y, 0 ), p * (1 / PLATE) + bvhvec2( 0.5f, 0.5f ) ),
			gold.N.push_back( bvhvec3( 0, 0, 1 ) );
	printf( "gold plate\n" ), AddDisplaced( gold, &plate, 0.8f * RADIUS, 0 );
	objects.back().gold = true, objects.back().color = bvhvec3( 1, 0.72f, 0.3f );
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
		vertex( 0, k ), vertex( 1, k ), vertex( 1, k + 1 ), vertex( 0, k ), vertex( 1, k + 1 ), vertex( 0, k + 1 );
	}
	AddNormals( frame, 0.85f ), AddObject( std::move( frame ), &wood );
}

// ---- Rendering ----

struct View { bvhvec3 eye, target; };
static const View views[] = { { { -7.3f, -13.9f, 2.7f }, { -3.4f, -12.9f, 0.2f } }, // the tree
	{ { 0.9f, -12.7f, -4.6f }, { -0.65f, -12.2f, -7.27f } }, // the gold plate
	{ { -13.2f, -13.2f, 2.6f }, { 2, -10.6f, -0.9f } }, { { 4.2f, -12.6f, -2.4f }, { -8, -11.6f, 1.2f } } }; // the nave
static int view = 0, frame = 0; // frame: frames rendered for this view
static const int FRAMES = 16;
static std::vector<bvhvec3> sums( SCRWIDTH * SCRHEIGHT ); // the sum of those frames
struct Light { bvhvec3 position, color; };
static const Light lights[] = { { { 5.5f, -6, -2.5f }, { 24, 22, 20 } }, { { -14, -9, -4 }, { 5, 7, 11 } } };

void Init()
{
	for (const char* p : { "../../", "../", "" }) if (std::ifstream( p + std::string( "testdata/sibenik/sibenik.obj" ) )) root = p;
	if (!std::ifstream( root + "testdata/sibenik/sibenik.obj" ))
		printf( "testdata/sibenik/sibenik.obj not found: this demo needs the Sibenik model (CC BY-NC)\n" ), exit( 1 );
	Timer timer;
	const std::string sibenik = "testdata/sibenik/", willow = "testdata/bark_willow/bark_willow_02_";
	stone = LoadTexture( sibenik + "kamen.png", sibenik + "kamen-bump.png" );
	marble = LoadTexture( sibenik + "mramor6x6.png", sibenik + "mramor6x6-bump.png" );
	column = LoadTexture( sibenik + "KAMEN-stup.png" );
	const Texture scan = LoadTexture( willow + "diff_2k.jpg", willow + "disp_2k.png" );
	bark = BakeBark( scan, 2048, 4096, 2, 4 ), twig = BakeBark( scan, 1024, 1024, 1, 2 ), wood = MakeWood();
	plate.w = plate.h = 2048, plate.heights.resize( plate.w * plate.h );
	for (int i = 0; i < plate.w * plate.h; i++)
		PlateNormal( (i % plate.w + 0.5f) / plate.w, (i / plate.w + 0.5f) / plate.h, &plate.heights[i] );
	printf( "textures: %.1f s\n", timer.elapsed() );
	AddCathedral(), AddTree(), AddPlate( bvhvec3( -0.8f, -12.2f, -7.27f ) );
	for (size_t i = 0; i < objects.size(); i++) instances.push_back( BLASInstance( (uint32_t)i ) ),
		blasses.push_back( objects[i].bvh );
	tlas.Build( instances.data(), (uint32_t)instances.size(), blasses.data(), (uint32_t)blasses.size() );
	printf( "%zu objects, ready after %.1f s\n", objects.size(), timer.elapsed() );
}

// The light along a ray. A mirror ray goes on from the gold; everything else ends it.
static bvhvec3 Trace( const bvhvec3& eye, const bvhvec3& direction, const int pattern, const int firstRing )
{
	Ray ray( eye, direction );
	bvhvec3 through( 1 ), light( 0 );
	for (int bounce = 0; bounce < 5; bounce++)
	{
		tlas.Intersect( ray );
		if (ray.hit.t == BVH_FAR) break;
		const Object& o = objects[ray.hit.inst];
		const size_t i = ray.hit.prim * 3; // the base triangle
		const float u = ray.hit.u, v = ray.hit.v, w = 1 - u - v;
		const bvhvec2 uv = w * o.mesh.uv[i] + u * o.mesh.uv[i + 1] + v * o.mesh.uv[i + 2];
		const bvhvec3 hit = ray.O + ray.hit.t * ray.D;
		if (o.gold) // a mirror: the exact normal of the spheres, not that of the micro-triangle
		{
			const bvhvec3 N = PlateNormal( uv.x, uv.y );
			const float d = tinybvh_min( 0.0f, tinybvh_dot( N, ray.D ) );
			through = through * (o.color + (bvhvec3( 1 ) - o.color) * powf( 1 + d, 5 )); // Schlick: whiter at an angle
			ray = Ray( hit + 0.002f * N, tinybvh_normalize( ray.D - 2 * d * N ) );
			continue;
		}
		bvhvec3 N, Ns; // N: the surface, to start rays from; Ns: for shading, smooth over the base triangles
		if (o.displaced) N = ((BVH_Displaced*)o.bvh)->GetNormal( ray ), Ns = ((BVH_Displaced*)o.bvh)->GetShadingNormal( ray );
		else N = Ns = tinybvh_normalize( w * o.mesh.N[i] + u * o.mesh.N[i + 1] + v * o.mesh.N[i + 2] );
		if (tinybvh_dot( N, ray.D ) > 0) N = -N, Ns = -Ns;
		const bvhvec3 color = o.texture ? o.texture->Color( uv.x, uv.y ) : o.color, P = hit + 0.002f * N;
		bvhvec3 sum( 0 );
		for (const Light& l : lights)
		{
			const bvhvec3 L = l.position - P;
			const float dist = tinybvh_length( L ), d = tinybvh_dot( Ns, L ) / dist;
			if (d > 0 && !tlas.IsOccluded( Ray( P, L * (1 / dist), dist ) )) sum += l.color * (d / (dist * dist));
		}
		const float s = N.z >= 0 ? 1.0f : -1.0f, a = -1 / (s + N.z), b = N.x * N.y * a; // the tangent frame around N
		const bvhvec3 T( 1 + s * N.x * N.x * a, s * b, -s * N.x ), B( b, s + N.y * N.y * a, -N.y );
		// Ambient light, where the way is free for 5 metres: 2 of 16 fixed directions, on 4 rings around the normal.
		// 16 frames use each direction twice.
		for (int ring = firstRing; ring < 4; ring += 2)
		{
			const float angle = (((pattern + ring) & 3) + ring / 4.0f) * PI / 2, r2 = (ring + 0.5f) / 4, r = sqrtf( r2 );
			const bvhvec3 D = (r * cosf( angle )) * T + (r * sinf( angle )) * B + sqrtf( 1 - r2 ) * N;
			if (!tlas.IsOccluded( Ray( P, D, 5 ) )) sum += bvhvec3( 0.128f, 0.136f, 0.158f );
		}
		light = through * (o.glow + color * sum);
		break;
	}
	return light;
}

void Tick( float, fenster& f, uint32_t* buf )
{
	static bool wasDown = false;
	const bool down = f.keys[' '] != 0;
	if (down && !wasDown) view = (view + 1) % (sizeof( views ) / sizeof( View )), frame = 0;
	wasDown = down;
	if (frame == FRAMES) return; // done
	const bvhvec3 eye = views[view].eye, ahead = tinybvh_normalize( views[view].target - eye );
	const bvhvec3 right = tinybvh_normalize( tinybvh_cross( ahead, bvhvec3( 0, 1, 0 ) ) ), up = tinybvh_cross( right, ahead );
	const float dx = ((frame & 3) + 0.5f) / 4, dy = ((frame >> 2) + 0.5f) / 4; // another spot in the pixel each frame
	tinybvh_parallel_for( tlas.context, SCRHEIGHT, [&]( uint32_t y ) { for (int x = 0; x < SCRWIDTH; x++)
	{
		const float px = (x + dx) / SCRWIDTH * 2 - 1, py = (1 - (y + dy) / SCRHEIGHT * 2) * SCRHEIGHT / SCRWIDTH;
		bvhvec3& sum = sums[x + y * SCRWIDTH];
		if (frame == 0) sum = bvhvec3( 0 );
		sum += Trace( eye, tinybvh_normalize( ahead + px * right + py * up ), (x & 1) + 2 * (y & 1) + frame, (frame >> 2) & 1 );
		const bvhvec3 c = sum * (1.5f / (frame + 1));
		auto tone = []( float q ) { return powf( q / (1 + 0.55f * q), 1 / 2.2f ); };
		buf[x + y * SCRWIDTH] = Pack( bvhvec3( tone( c.x ), tone( c.y ), tone( c.z ) ) );
	} } );
	frame++;
}

void Shutdown() {}
