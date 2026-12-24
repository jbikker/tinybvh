// Calculates the lightmaps of examples_new/demo_displacement_gpu.cpp: the indirect light on everything but the gold plate.
// That is light from the windows, and light from the lamps after at least one bounce. The demo adds the direct light of the
// lamps itself. Path tracing on the CPU: diffuse bounces with Russian roulette, at each of them the light of the lamps, with shadow
// rays except for those along the walls, and light from the windows where a path hits one. Moss and water are left out. The scene is the demo's own code, and the same scene gives the same lightmaps: run
// this again after a change to the scene. The haze is left out.
//
// Build: cl /O2 /EHsc /std:c++17 /arch:AVX2 /I.. bake_sibenik.cpp
//        g++ -O2 -std=c++17 -mavx2 -mfma -pthread -I.. bake_sibenik.cpp -o bake_sibenik
// Usage: bake_sibenik [centimetres per texel, default 15] [paths per texel, default 4096]
//
// Output, LIGHTMAP_FILE, by default testdata/sibenik/lightmaps.bin (derived from the Sibenik model, so CC BY-NC too: not in git):
//   uint32 triangles, width, height, 0
//   Light lights[3]              the lights it was made with, 48 bytes each
//   float uv[triangles * 3][2]   the lightmap's coordinates, 0..1, for all triangles of 'objects' in order
//   half texels[width * height][8]
//     0..2: the light, as the demo multiplies it with a surface's colour (the irradiance divided by pi)
//     4..6: the direction D it comes from, with a length for which dot( N, D ) is 1. For a normal M of a normal map,
//           the light is dot( M, D ) times as much. 3 and 7 are 0.

#define BAKING // the scene only: no window, no OpenCL
#include "../examples_new/demo_displacement_gpu.cpp"
#include <algorithm> // stable_sort, upper_bound
#include <chrono> // steady_clock

static const int WIDTH = 1024, BOUNCES = 32; // roulette ends nearly all paths much earlier
static const float REACH = 1.5f; // texels: how far outside its triangles a texel of a chart may still be used

struct Chart { std::vector<uint32_t> triangles; bvhvec2 lo, hi; int x, y, w, h; }; // a patch of the lightmap, in texels
struct Texel { bvhvec3 P, N, light, from; float distance = 1e9f; int chart = -1; bool valid = false; };

static std::vector<bvhvec4> P; // the triangles of all objects
static std::vector<bvhvec3> N;
static std::vector<bvhvec2> uv, map; // the texture's and the lightmap's coordinates; those of the lightmap in texels
static std::vector<uint32_t> material;
static std::vector<Chart> charts;
static std::vector<uint32_t> ends; // per object: its last triangle + 1
static std::vector<BVHBase*> blasses; // one per object, those of the tree and the gold plate displaced
static std::vector<BLASInstance> instances;
static BVH bvh; // the TLAS

static float Random( uint32_t& seed ) // 0..1, xorshift
{
	seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5;
	return (seed >> 8) / 16777216.0f;
}
static uint32_t Seed( uint32_t i ) // a well-spread seed, never 0
{
	i = (i ^ 61) ^ (i >> 16), i *= 9, i ^= i >> 4, i *= 0x27d4eb2d;
	return (i ^ (i >> 15)) | 1;
}
static bvhvec3 FaceNormal( const uint32_t t ) // as long as twice the area
{
	return tinybvh_cross( bvhvec3( P[t * 3 + 1] - P[t * 3] ), bvhvec3( P[t * 3 + 2] - P[t * 3] ) );
}
static bvhvec3 CosineDirection( const bvhvec3& n, const float r0, const float r1 )
{
	const float s = n.z >= 0 ? 1.0f : -1.0f, a = -1 / (s + n.z), b = n.x * n.y * a;
	const bvhvec3 T( 1 + s * n.x * n.x * a, s * b, -s * n.x ), B( b, s + n.y * n.y * a, -n.y );
	const float r = sqrtf( r0 ), phi = 2 * PI * r1;
	return r * cosf( phi ) * T + r * sinf( phi ) * B + sqrtf( tinybvh_max( 0.0f, 1 - r0 ) ) * n;
}

// ---- Charts ----

static void AddChart( const std::vector<uint32_t>& triangles )
{
	Chart c = { triangles, bvhvec2( 1e9f, 1e9f ), bvhvec2( -1e9f, -1e9f ), 0, 0, 0, 0 };
	for (uint32_t t : triangles) for (int k = 0; k < 3; k++)
	{
		const bvhvec2 m = map[t * 3 + k];
		c.lo.x = tinybvh_min( c.lo.x, m.x ), c.lo.y = tinybvh_min( c.lo.y, m.y );
		c.hi.x = tinybvh_max( c.hi.x, m.x ), c.hi.y = tinybvh_max( c.hi.y, m.y );
	}
	// Coordinates run from the middle of the first texel to within the last one: no lookup touches a neighbouring chart.
	c.w = (int)ceilf( c.hi.x - c.lo.x ) + 1, c.h = (int)ceilf( c.hi.y - c.lo.y ) + 1;
	charts.push_back( c );
}

// Flat objects: a chart is a connected patch that bends at most 45 degrees away from its first triangle, seen from the front.
static void FlatCharts( const uint32_t first, const uint32_t last, const float texel )
{
	typedef std::tuple<long, long, long> Key;
	auto key = [&]( uint32_t i ) { const bvhvec4 p = P[i] * 2000.0f;
		return std::make_tuple( lroundf( p.x ), lroundf( p.y ), lroundf( p.z ) ); };
	std::map<std::pair<Key, Key>, std::vector<uint32_t>> edges; // the triangles along each edge
	auto edge = [&]( uint32_t t, int k ) { const Key a = key( t * 3 + k ), b = key( t * 3 + (k + 1) % 3 );
		return a < b ? std::make_pair( a, b ) : std::make_pair( b, a ); };
	std::vector<bvhvec3> normals( last );
	std::vector<uint32_t> order;
	for (uint32_t t = first; t < last; t++)
	{
		normals[t] = tinybvh_normalize( FaceNormal( t ) ), order.push_back( t );
		for (int k = 0; k < 3; k++) edges[edge( t, k )].push_back( t );
	}
	std::stable_sort( order.begin(), order.end(), []( uint32_t a, uint32_t b )
		{ return tinybvh_length( FaceNormal( a ) ) > tinybvh_length( FaceNormal( b ) ); } );
	std::vector<bool> used( last );
	for (uint32_t seed : order) if (!used[seed])
	{
		const bvhvec3 n = normals[seed];
		const bvhvec3 X = tinybvh_normalize( tinybvh_cross( fabsf( n.y ) > 0.9f ? bvhvec3( 0, 0, 1 ) : bvhvec3( 0, 1, 0 ), n ) );
		const bvhvec3 Y = tinybvh_cross( n, X );
		std::vector<uint32_t> patch = { seed };
		used[seed] = true;
		for (size_t i = 0; i < patch.size(); i++) for (int k = 0; k < 3; k++) for (uint32_t t : edges[edge( patch[i], k )])
			if (!used[t] && material[t] == material[seed] && tinybvh_dot( normals[t], n ) > 0.7f
				&& tinybvh_dot( normals[t], normals[patch[i]] ) > 0.8f) used[t] = true, patch.push_back( t );
		for (uint32_t t : patch) for (int k = 0; k < 3; k++)
		{
			const bvhvec3 p = P[t * 3 + k];
			map[t * 3 + k] = bvhvec2( tinybvh_dot( p, X ), tinybvh_dot( p, Y ) ) * (1 / texel);
		}
		AddChart( patch );
	}
}

// A trunk or a branch: its own texture coordinates cover it once.
static void TreeChart( const uint32_t first, const uint32_t last, const float texel )
{
	double area = 0, width = 0, height = 0; // the mean size of the texture on it, in metres
	std::vector<uint32_t> triangles;
	for (uint32_t t = first; t < last; t++)
	{
		const bvhvec3 e1 = P[t * 3 + 1] - P[t * 3], e2 = P[t * 3 + 2] - P[t * 3];
		const bvhvec2 a = uv[t * 3 + 1] - uv[t * 3], b = uv[t * 3 + 2] - uv[t * 3];
		const float det = a.x * b.y - a.y * b.x, size = tinybvh_length( FaceNormal( t ) );
		triangles.push_back( t );
		if (fabsf( det ) < 1e-8f) continue;
		area += size, width += size * tinybvh_length( b.y * e1 - a.y * e2 ) / fabsf( det );
		height += size * tinybvh_length( a.x * e2 - b.x * e1 ) / fabsf( det );
	}
	const bvhvec2 scale( ceilf( (float)(width / area) / texel ), (float)(height / area) / texel );
	for (uint32_t i = first * 3; i < last * 3; i++) map[i] = uv[i] * scale;
	AddChart( triangles );
}

static int Pack() // rows of charts, the highest first; returns the height of the lightmap
{
	std::stable_sort( charts.begin(), charts.end(), []( const Chart& a, const Chart& b ) { return a.h > b.h; } );
	int x = 0, y = 0, row = 0;
	for (Chart& c : charts)
	{
		if (c.w > WIDTH) printf( "a chart is too wide\n" ), exit( 1 );
		if (x + c.w > WIDTH) x = 0, y += row, row = 0;
		c.x = x, c.y = y, x += c.w, row = tinybvh_max( row, c.h );
		for (uint32_t t : c.triangles) for (int k = 0; k < 3; k++)
			map[t * 3 + k] = map[t * 3 + k] - c.lo + bvhvec2( c.x + 0.5f, c.y + 0.5f );
	}
	return y + row;
}

// ---- Texels ----

// The point of a triangle nearest to p in the lightmap, as weights of its corners. Returns the distance.
static float Nearest( const uint32_t t, const bvhvec2& p, float w[3] )
{
	const bvhvec2* m = &map[t * 3];
	const bvhvec2 a = m[1] - m[0], b = m[2] - m[0], q = p - m[0];
	const float det = a.x * b.y - a.y * b.x;
	if (fabsf( det ) > 1e-6f)
	{
		w[1] = (q.x * b.y - q.y * b.x) / det, w[2] = (a.x * q.y - a.y * q.x) / det, w[0] = 1 - w[1] - w[2];
		if (w[0] >= 0 && w[1] >= 0 && w[2] >= 0) return 0;
	}
	float best = 1e9f;
	for (int k = 0; k < 3; k++) // outside: the nearest point on an edge
	{
		const int l = (k + 1) % 3;
		const bvhvec2 e = m[l] - m[k], d = p - m[k];
		const float f = tinybvh_clamp( (d.x * e.x + d.y * e.y) / tinybvh_max( e.x * e.x + e.y * e.y, 1e-12f ), 0.0f, 1.0f );
		const bvhvec2 r = d - e * f;
		const float distance = sqrtf( r.x * r.x + r.y * r.y );
		if (distance < best) best = distance, w[k] = 1 - f, w[l] = f, w[(k + 2) % 3] = 0;
	}
	return best;
}

static void PlaceTexels( std::vector<Texel>& texels ) // finds the point in the church of each texel
{
	for (size_t i = 0; i < charts.size(); i++) for (uint32_t t : charts[i].triangles)
	{
		const Chart& c = charts[i];
		const Object& o = objects[std::upper_bound( ends.begin(), ends.end(), t ) - ends.begin()];
		const float top = o.level ? o.heightOffset + o.heightScale : 0; // paths start above the relief of the bark
		const bvhvec2* m = &map[t * 3];
		const int x0 = tinybvh_max( c.x, (int)(tinybvh_min( tinybvh_min( m[0].x, m[1].x ), m[2].x ) - REACH - 0.5f) );
		const int y0 = tinybvh_max( c.y, (int)(tinybvh_min( tinybvh_min( m[0].y, m[1].y ), m[2].y ) - REACH - 0.5f) );
		const int x1 = tinybvh_min( c.x + c.w - 1, (int)(tinybvh_max( tinybvh_max( m[0].x, m[1].x ), m[2].x ) + REACH) );
		const int y1 = tinybvh_min( c.y + c.h - 1, (int)(tinybvh_max( tinybvh_max( m[0].y, m[1].y ), m[2].y ) + REACH) );
		for (int y = y0; y <= y1; y++) for (int x = x0; x <= x1; x++)
		{
			Texel& texel = texels[x + y * WIDTH];
			float w[3];
			const float distance = Nearest( t, bvhvec2( x + 0.5f, y + 0.5f ), w );
			if (distance > REACH || distance >= texel.distance) continue;
			// Not right at an edge: 3% of the way to the middle of the triangle, but at most 2 cm.
			const bvhvec3 middle = bvhvec3( P[t * 3] + P[t * 3 + 1] + P[t * 3 + 2] ) * (1 / 3.0f);
			const bvhvec3 p = w[0] * bvhvec3( P[t * 3] ) + w[1] * bvhvec3( P[t * 3 + 1] ) + w[2] * bvhvec3( P[t * 3 + 2] );
			const float away = tinybvh_length( middle - p );
			texel.P = p + tinybvh_min( 0.03f, 0.02f / tinybvh_max( away, 1e-6f ) ) * (middle - p);
			texel.N = tinybvh_normalize( w[0] * N[t * 3] + w[1] * N[t * 3 + 1] + w[2] * N[t * 3 + 2] );
			texel.P += top * texel.N + 0.001f * tinybvh_normalize( FaceNormal( t ) );
			texel.distance = distance, texel.chart = (int)i;
		}
	}
}

// ---- Light ----

static bvhvec3 Direct( const bvhvec3& p, const bvhvec3& n ) // from the lamps, as in demo_displacement_gpu.cl
{
	bvhvec3 sum( 0 );
	for (int i = 0; i < 2; i++)
	{
		const Light& l = lights[i];
		const bvhvec3 to = bvhvec3( l.position ) - p;
		const float distance = tinybvh_length( to );
		const bvhvec3 L = to * (1 / distance);
		const float d = tinybvh_dot( n, L );
		bvhvec3 color = l.color;
		if (l.position.w >= 0) // the spotlight: its colours are a texture
		{
			const bvhvec3 A = l.direction, X = tinybvh_normalize( bvhvec3( -A.z, 0, A.x ) ), Y = tinybvh_cross( X, A );
			const float c = -tinybvh_dot( L, A ), edge = l.direction.w, scale = -0.5f * edge / (c * sqrtf( 1 - edge * edge ));
			if (c <= edge) continue;
			color = color * glass.Color( tinybvh_dot( L, X ) * scale + 0.5f, tinybvh_dot( L, Y ) * scale + 0.5f );
		}
		const float start = l.color.w; // the light starts at this distance from the lamp
		if (d <= 0 || distance < start || bvh.IsOccluded( Ray( p, L, distance - start ) )) continue;
		sum += color * (d / (distance * distance));
	}
	const Light& row = lights[2]; // the lamps along the walls: the two next to p, without shadow rays, as WallLamps in the kernel
	const float k = floorf( (p.x - row.position.x) / row.position.w ), side = p.z < 0 ? -1.0f : 1.0f;
	auto step = []( float a, float b, float x ) { x = tinybvh_clamp( (x - a) / (b - a), 0.0f, 1.0f ); return x * x * (3 - 2 * x); };
	const float inside = step( 3.6f, 4.6f, fabsf( p.z ) ) * (1 - step( -8.4f, -7.9f, p.y ));
	for (float j : { k, k + 1 })
	{
		const float x = row.position.x + j * row.position.w;
		if (j < 0 || j >= row.color.w || (side < 0 && fabsf( x - row.direction.x ) < 1)) continue;
		const bvhvec3 L = bvhvec3( x, row.position.y, side * row.position.z ) - p;
		const float distance = tinybvh_length( L ), angle = acosf( tinybvh_min( -L.y / distance, 1.0f ) ) * (60 / PI);
		if (angle >= 15) continue;
		const int a = (int)angle;
		sum += bvhvec3( row.color ) * (inside * (profile[a] + (angle - a) * (profile[a + 1] - profile[a])) *
			tinybvh_max( 0.0f, tinybvh_dot( n, L ) ) / (distance * distance * distance));
	}
	return sum;
}

static void Gather( Texel& texel, const uint32_t index, const int paths )
{
	uint32_t seed = Seed( index );
	const float shift0 = Random( seed ), shift1 = Random( seed );
	bvhvec3 sum( 0 ), from( 0 );
	int behind = 0; // paths that start with the back of a triangle: the texel is inside a wall or a column
	for (int i = 0; i < paths; i++)
	{
		// The first direction is spread evenly over the paths (the R2 sequence), the later ones are random.
		const double u = shift0 + (i + 1) * 0.7548776662466927, v = shift1 + (i + 1) * 0.5698402909980532;
		const bvhvec3 first = CosineDirection( texel.N, (float)(u - floor( u )), (float)(v - floor( v )) );
		bvhvec3 O = texel.P, D = first, through( 1 ), light( 0 );
		for (int bounce = 0; bounce < BOUNCES; bounce++)
		{
			Ray ray( O, D );
			bvh.Intersect( ray );
			if (ray.hit.t > 1e29f) break;
			const uint32_t object = ray.hit.inst, t = ray.hit.prim + (object ? ends[object - 1] : 0);
			const BVH_Displaced* relief = objects[object].level ? (BVH_Displaced*)blasses[object] : 0;
			const Material& m = materials[material[t]]; // the gold plate counts as a surface with its own colour
			bvhvec3 face = relief ? relief->GetNormal( ray ) : tinybvh_normalize( FaceNormal( t ) );
			const bool back = tinybvh_dot( face, D ) > 0;
			if (back && !m.leaf) { if (bounce == 0) behind++; break; }
			if (back) face = face * -1.0f; // a leaf has two sides
			if (m.glow.x > 0) { light += through * m.glow; break; } // out through a window
			const float b = ray.hit.u, c = ray.hit.v, a = 1 - b - c;
			const bvhvec2 st = a * uv[t * 3] + b * uv[t * 3 + 1] + c * uv[t * 3 + 2];
			through = through * (m.texture && !m.gold ? m.texture->Color( st.x, st.y ) : m.color);
			const bvhvec3 n = relief ? relief->GetShadingNormal( ray ) :
				tinybvh_normalize( a * N[t * 3] + b * N[t * 3 + 1] + c * N[t * 3 + 2] ) * (back ? -1.0f : 1.0f);
			O = O + ray.hit.t * D + 0.001f * face;
			light += through * Direct( O, n );
			if (bounce > 0) // Russian roulette
			{
				const float p = tinybvh_min( 0.95f, tinybvh_max( through.x, tinybvh_max( through.y, through.z ) ) );
				if (Random( seed ) >= p) break;
				through = through * (1 / p);
			}
			const float r0 = Random( seed ), r1 = Random( seed );
			D = CosineDirection( n, r0, r1 );
		}
		sum += light;
		// The paths have a density of cos / pi, which this undoes; near the horizon that is limited, against noise.
		from += (light.x + light.y + light.z) / tinybvh_max( tinybvh_dot( first, texel.N ), 0.1f ) * first;
	}
	// The paths into a wall next to the texel do not count: they are not dark, they are not there.
	texel.light = sum * (1.0f / tinybvh_max( 1, paths - behind )), texel.valid = behind < paths / 4;
	// Keep the direction within 60 degrees of the normal, then give it its length.
	const float up = tinybvh_dot( from, texel.N );
	if (up <= 0) { texel.from = texel.N; return; }
	from = from * (1 / up);
	const bvhvec3 side = from - texel.N;
	texel.from = texel.N + side * tinybvh_min( 1.0f, 1.73f / tinybvh_max( tinybvh_length( side ), 1e-6f ) );
}

static void FillInvalid( std::vector<Texel>& texels, const int height ) // from their neighbours in the same chart
{
	for (bool changed = true; changed; )
	{
		changed = false;
		std::vector<Texel> next = texels;
		for (int y = 0; y < height; y++) for (int x = 0; x < WIDTH; x++)
		{
			const Texel& t = texels[x + y * WIDTH];
			if (t.valid || t.chart < 0) continue;
			bvhvec3 light( 0 ), from( 0 );
			int count = 0;
			for (int j = tinybvh_max( 0, y - 1 ); j <= tinybvh_min( height - 1, y + 1 ); j++)
				for (int i = tinybvh_max( 0, x - 1 ); i <= tinybvh_min( WIDTH - 1, x + 1 ); i++)
				{
					const Texel& other = texels[i + j * WIDTH];
					if (other.valid && other.chart == t.chart) light += other.light, from += other.from, count++;
				}
			if (!count) continue;
			Texel& n = next[x + y * WIDTH];
			n.light = light * (1.0f / count), n.from = from * (1.0f / count), n.valid = changed = true;
		}
		texels.swap( next );
	}
}

static uint16_t Half( const float f ) // to 16 bits: what is too small becomes 0, what is too large the largest value
{
	uint32_t i;
	memcpy( &i, &f, 4 );
	const uint32_t sign = (i >> 16) & 0x8000;
	const int e = (int)(((i & 0x7fffffff) + 0x1000) >> 13) - (112 << 10);
	return (uint16_t)(sign | (e < 1024 ? 0 : e > 0x7bff ? 0x7bff : e));
}

int main( int argc, char** argv )
{
	const float size = (argc > 1 ? (float)atof( argv[1] ) : 15) / 100;
	const int paths = argc > 2 ? atoi( argv[2] ) : 4096;
	if (size < 0.01f || paths < 1) printf( "usage: bake_sibenik [centimetres per texel] [paths per texel]\n" ), exit( 1 );
	LoadScene();
	for (const Object& o : objects)
	{
		P.insert( P.end(), o.P.begin(), o.P.end() ), N.insert( N.end(), o.N.begin(), o.N.end() );
		uv.insert( uv.end(), o.uv.begin(), o.uv.end() );
		material.insert( material.end(), o.material.begin(), o.material.end() ), ends.push_back( (uint32_t)material.size() );
		instances.push_back( BLASInstance( (uint32_t)blasses.size() ) );
		if (o.level) { blasses.push_back( BuildDisplaced( o ) ); continue; }
		BVH8_CPU* flat = new BVH8_CPU();
		flat->Build( o.P.data(), (uint32_t)o.P.size() / 3 ), blasses.push_back( flat );
	}
	bvh.Build( instances.data(), (uint32_t)instances.size(), blasses.data(), (uint32_t)blasses.size() );
	map.resize( P.size(), bvhvec2( 0, 0 ) );
	for (size_t i = 0; i < objects.size(); i++)
	{
		const uint32_t first = i ? ends[i - 1] : 0;
		if (materials[material[first]].gold) continue; // it only reflects: no lightmap
		if (objects[i].level) TreeChart( first, ends[i], size ); else FlatCharts( first, ends[i], size );
	}
	const int height = Pack();
	std::vector<Texel> texels( WIDTH * height );
	PlaceTexels( texels );
	const auto start = std::chrono::steady_clock::now();
	tinybvh_parallel_for( BVHContext(), (uint32_t)texels.size(), [&]( uint32_t i )
		{ if (texels[i].chart >= 0) Gather( texels[i], i, paths ); } );
	size_t used = 0, inside = 0;
	for (const Texel& t : texels) used += t.chart >= 0, inside += t.chart >= 0 && !t.valid;
	FillInvalid( texels, height );
	printf( "%zu charts in %d x %d texels of %.0f cm, %zu used, %zu inside something; %d paths per texel, %.1f s\n",
		charts.size(), WIDTH, height, size * 100, used, inside, paths, std::chrono::duration<float>( std::chrono::steady_clock::now() - start ).count() );
	const std::string name = root + LIGHTMAP_FILE;
	std::ofstream file( name, std::ios::binary );
	const uint32_t header[4] = { (uint32_t)P.size() / 3, (uint32_t)WIDTH, (uint32_t)height, 0 };
	file.write( (const char*)header, sizeof( header ) ), file.write( (const char*)lights, sizeof( lights ) );
	for (const bvhvec2& m : map)
	{
		const float f[2] = { m.x / WIDTH, m.y / height };
		file.write( (const char*)f, sizeof( f ) );
	}
	for (const Texel& t : texels)
	{
		const uint16_t h[8] = { Half( t.light.x ), Half( t.light.y ), Half( t.light.z ), 0,
			Half( t.from.x ), Half( t.from.y ), Half( t.from.z ), 0 };
		file.write( (const char*)h, sizeof( h ) );
	}
	file.close();
	if (!file) printf( "%s: could not write it\n", name.c_str() ), exit( 1 );
	printf( "wrote %s\n", name.c_str() );
	return 0;
}
