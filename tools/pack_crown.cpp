// Packs the Austrian Imperial Crown into one small file for examples_new/demo_crown.cpp.
// The model is the folder 'crown' of github.com/mmp/pbrt-v4-scenes. Model courtesy of Martin Lubich, www.loramel.net.
//
// Build: cl /O2 /MD /EHsc /std:c++17 /I../external /I../external/zlib pack_crown.cpp ../external/zlib/libz-static.lib
//        g++ -O2 -std=c++17 -I../external pack_crown.cpp -o pack_crown -lz
// Usage: pack_crown <the folder crown> <band.jpg> ../testdata/crown.z
// band.jpg is textures/mitra/mitra_border_color.png as a jpeg of 1024 pixels wide, quality 90. Any image program can make it.
//
// What makes the file small:
// - Meshes that are the same but for their place are stored once. Most pearls are stored as ellipsoids.
// - Positions, normals and texture coordinates are integers, and only the difference with a guess is stored.
// - The triangles are in an order in which most of them share an edge with the one before.
// - Textures that are not used are left out, and the masks have one bit per pixel.
//
// Output: a zlib stream. A list is a uint32 count and the items. A list of numbers is a uint32 count, the low bytes of all
// numbers, their middle bytes, and their high bytes. The stream holds:
//   list of lights       float corner[3], side1[3], side2[3], normal[3], area
//   list of ellipsoids   float center[3], a, b, c, d, e, f: the matrix { a b c, 0 d e, 0 0 f } makes it a unit sphere
//   list of shapes       uint32 vertices, triangles; float corner[3], step
//   list of copies       float matrix[16], by rows; uint32 shape; char material[32], cut off if longer
//   3 lists of numbers   for the 3 corners of each triangle of all shapes. 0: the next new vertex; 1..3: that corner of the
//                        previous triangle; 3 + n: the vertex that was new n vertices ago
//   7 lists of numbers   for each vertex of all shapes: x, y, z, octahedral normal (2), u, v. Each is the difference d with a
//                        guess, as 2d, or -2d - 1 if d < 0. The guess is the previous vertex. For the third corner of a
//                        triangle that shares an edge with the previous one, it is the parallelogram over that edge.
//   textures, to the end char material[32]; list of bytes: a png or jpeg file

#ifdef _MSC_VER
#define _CRT_SECURE_NO_WARNINGS
#endif
#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"
#include "zlib.h"
#include <algorithm> // min, max, swap
#include <cmath> // fabs, sqrt, lround
#include <cstdint> // uint8_t, uint32_t
#include <cstdio> // printf
#include <cstdlib> // exit
#include <cstring> // memcpy
#include <fstream> // ifstream, ofstream
#include <iterator> // istreambuf_iterator
#include <map> // map
#include <string> // string
#include <vector> // vector

static const double STEP = 1.0 / 8192; // of positions; larger for shapes of more than 8 units
static const int NORMAL = 2047, UV = 4096; // steps per unit

struct Texture { const char* material, * file; };
static const Texture textures[] = { { "mitra_inlay", 0 /* band.jpg */ }, { "bl_clamp_a", "b_lily/clamp_mask.png" },
	{ "b_lily_arc", "b_lily/arc_mask.png" }, { "gold_lower_arc", "s_lily/lower_arc_mask.png" },
	{ "gold_upper_arc", "s_lily/upper_arc_mask.png" }, { "socket_clamp", "s_lily/socket_clamp_mask.png" },
	{ "socket_clamp1", "s_lily/socket_clamp1_mask.png" }, { "rosetta_deco_deco_mask.png", "pearl_tray/deco_mask.png" } };

struct Mesh
{
	std::string material;
	std::vector<double> v; // 8 per vertex: position, normal, uv
	std::vector<uint32_t> index;
	bool textured = false;
	int Vertices() const { return (int)v.size() / 8; }
};
struct Matrix { float cell[16] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 }; };
struct Light { float corner[3], side1[3], side2[3], N[3], area; };
struct Ellipsoid { float center[3], m[6]; };
struct Shape { uint32_t vertices, triangles; float corner[3], step; };
struct Copy { Matrix T; uint32_t shape; char material[32]; };

static void Fail( const std::string& what ) { printf( "%s\n", what.c_str() ), exit( 1 ); }

static std::string ReadFile( const std::string& name )
{
	std::ifstream f( name, std::ios::binary );
	if (!f) Fail( name + ": can't be read" );
	return std::string( std::istreambuf_iterator<char>( f ), std::istreambuf_iterator<char>() );
}

// ---- Output ----

static std::string out;
template <class T> static void Write( const T& x ) { out.append( (const char*)&x, sizeof( T ) ); }
template <class T> static void WriteList( const std::vector<T>& v )
{
	Write( (uint32_t)v.size() ), out.append( (const char*)v.data(), v.size() * sizeof( T ) );
}
static void WriteNumbers( const std::vector<int>& v )
{
	Write( (uint32_t)v.size() );
	for (int shift = 0; shift < 24; shift += 8) for (int x : v)
	{
		if (x < 0 || x >= 1 << 24) Fail( "a number does not fit in 24 bits" );
		out += (char)(x >> shift);
	}
}
static std::string Deflate( const std::string& s )
{
	uLongf size = compressBound( (uLong)s.size() );
	std::string z( size, 0 );
	if (compress2( (Bytef*)&z[0], &size, (const Bytef*)s.data(), (uLong)s.size(), 9 ) != Z_OK) Fail( "zlib failed" );
	return z.substr( 0, size );
}

// ---- Input ----

static Mesh ReadPly( const std::string& name, const std::string& material )
{
	const std::string s = ReadFile( name );
	const size_t end = s.find( "end_header\n" );
	if (end == std::string::npos) Fail( name + ": not a ply file" );
	auto number = [&]( const char* key )
	{
		const size_t p = s.find( key );
		return p < end ? (uint32_t)atoi( &s[p + strlen( key )] ) : 0;
	};
	const uint32_t vertices = number( "element vertex " ), faces = number( "element face " );
	uint32_t floats = 0; // per vertex: position, normal and sometimes uv
	for (size_t p = s.find( "property float " ); p < end; p = s.find( "property float ", p + 1 )) floats++;
	const char* data = &s[end + 11];
	const size_t bytes = vertices * (size_t)4 * floats + faces * (size_t)13;
	if (floats < 6 || s.size() - end - 11 < bytes) Fail( name + ": unknown layout" );
	Mesh m;
	m.material = material;
	for (const Texture& t : textures) if (material == t.material && floats == 8) m.textured = true;
	for (uint32_t i = 0; i < vertices; i++, data += 4 * floats)
	{
		float v[8] = {};
		memcpy( v, data, 4 * std::min( floats, 8u ) );
		m.v.insert( m.v.end(), v, v + 8 );
	}
	for (uint32_t i = 0; i < faces; i++, data += 13) // a byte, always 3, and three indices
	{
		uint32_t t[3];
		memcpy( t, data + 1, 12 ), m.index.insert( m.index.end(), t, t + 3 );
	}
	return m;
}

// A mask, white where the first channel is at least half, as a png with one bit per pixel.
static std::string PackMask( const std::string& name )
{
	int w, h, n;
	uint8_t* c = stbi_load( name.c_str(), &w, &h, &n, 3 );
	if (!c) Fail( name + ": can't be read" );
	std::string rows, png = "\x89PNG\r\n\x1a\n";
	for (int y = 0; y < h; y++)
	{
		std::string row( 1 + (w + 7) / 8, 0 ); // the first byte is the filter: none
		for (int x = 0; x < w; x++) if (c[(x + y * w) * 3] >= 128) row[1 + x / 8] |= (char)(128 >> (x & 7));
		rows += row;
	}
	stbi_image_free( c );
	auto big = []( uint32_t x ) { return std::string{ (char)(x >> 24), (char)(x >> 16), (char)(x >> 8), (char)x }; };
	auto chunk = [&]( const std::string& type, const std::string& data )
	{
		const std::string s = type + data;
		png += big( (uint32_t)data.size() ) + s + big( (uint32_t)crc32( 0, (const Bytef*)s.data(), (uInt)s.size() ) );
	};
	chunk( "IHDR", big( w ) + big( h ) + std::string( "\1\0\0\0\0", 5 ) ), chunk( "IDAT", Deflate( rows ) ), chunk( "IEND", "" );
	return png;
}

// ---- Geometry ----

// Solves n linear equations; a row of S has n factors and one or more right sides, which become the answers.
static bool Solve( std::vector<std::vector<double>>& S )
{
	const size_t n = S.size(), columns = S[0].size();
	for (size_t i = 0; i < n; i++)
	{
		size_t best = i;
		for (size_t r = i; r < n; r++) if (fabs( S[r][i] ) > fabs( S[best][i] )) best = r;
		std::swap( S[i], S[best] );
		if (fabs( S[i][i] ) < 1e-13) return false;
		for (size_t r = 0; r < n; r++) if (r != i) for (size_t k = columns; k-- > i;) S[r][k] -= S[r][i] / S[i][i] * S[i][k];
	}
	for (size_t i = 0; i < n; i++) for (size_t k = columns; k-- > i;) S[i][k] /= S[i][i];
	return true;
}

// Finds the matrix that moves mesh a to mesh b, if there is one. It must take the normals along too.
static bool FindCopy( const Mesh& a, const Mesh& b, Matrix& T )
{
	double c[3] = {}; // the centre of a
	const int n = a.Vertices();
	if (b.Vertices() != n || a.index != b.index || a.textured != b.textured) return false;
	for (int i = 0; i < n; i++) for (int k = 0; k < 3; k++) c[k] += a.v[i * 8 + k] / n;
	std::vector<std::vector<double>> S( 4, std::vector<double>( 7 ) ); // least squares
	for (int i = 0; i < n; i++)
	{
		const double* p = &a.v[i * 8], * q = &b.v[i * 8];
		const double x[7] = { p[0] - c[0], p[1] - c[1], p[2] - c[2], 1, q[0], q[1], q[2] };
		for (int r = 0; r < 4; r++) for (int k = 0; k < 7; k++) S[r][k] += x[r] * x[k];
		if (a.textured && (fabs( p[6] - q[6] ) > 1e-4 || fabs( p[7] - q[7] ) > 1e-4)) return false;
	}
	if (!Solve( S )) return false;
	double M[3][4];
	for (int k = 0; k < 3; k++)
	{
		for (int j = 0; j < 4; j++) M[k][j] = S[j][4 + k];
		for (int j = 0; j < 3; j++) M[k][3] -= M[k][j] * c[j];
		for (int j = 0; j < 4; j++) T.cell[k * 4 + j] = (float)M[k][j];
	}
	for (int i = 0; i < n; i++)
	{
		const double* p = &a.v[i * 8], * q = &b.v[i * 8];
		double distance = 0, NN = 0, QQ = 0, NQ = 0;
		for (int k = 0; k < 3; k++)
		{
			const double d = M[k][0] * p[0] + M[k][1] * p[1] + M[k][2] * p[2] + M[k][3] - q[k];
			const double N = M[k][0] * p[3] + M[k][1] * p[4] + M[k][2] * p[5];
			distance += d * d, NN += N * N, QQ += q[3 + k] * q[3 + k], NQ += N * q[3 + k];
		}
		if (!(distance < 4e-8 && NQ > (1 - 1e-4) * sqrt( NN * QQ ))) return false;
	}
	return true;
}

// Fits an ellipsoid to some vertices of a mesh. Returns false if it is more than 4% off.
static bool FitEllipsoid( const Mesh& m, const std::vector<int>& vertices, Ellipsoid& e )
{
	double c[3] = {}, size = 0; // solve for points around the origin, of size 1
	for (int i : vertices) for (int k = 0; k < 3; k++) c[k] += m.v[i * 8 + k] / vertices.size();
	for (int i : vertices) for (int k = 0; k < 3; k++) size = std::max( size, fabs( m.v[i * 8 + k] - c[k] ) );
	// Least squares for s: s0 xx + s1 yy + s2 zz + 2 (s3 xy + s4 xz + s5 yz + s6 x + s7 y + s8 z) = 1
	std::vector<std::vector<double>> S( 9, std::vector<double>( 10 ) );
	for (int i : vertices)
	{
		const double x = (m.v[i * 8] - c[0]) / size, y = (m.v[i * 8 + 1] - c[1]) / size, z = (m.v[i * 8 + 2] - c[2]) / size;
		const double t[10] = { x * x, y * y, z * z, 2 * x * y, 2 * x * z, 2 * y * z, 2 * x, 2 * y, 2 * z, 1 };
		for (int a = 0; a < 9; a++) for (int b = 0; b < 10; b++) S[a][b] += t[a] * t[b];
	}
	if (!Solve( S )) return false;
	double s[9];
	for (int i = 0; i < 9; i++) s[i] = S[i][9];
	// The same as (p - o)^T A (p - o) = k; the matrix we need is the Cholesky factor of A / k.
	std::vector<std::vector<double>> A = {
		{ s[0], s[3], s[4], -s[6] }, { s[3], s[1], s[5], -s[7] }, { s[4], s[5], s[2], -s[8] } };
	if (!Solve( A )) return false;
	const double o[3] = { A[0][3], A[1][3], A[2][3] }, k = 1 - (o[0] * s[6] + o[1] * s[7] + o[2] * s[8]);
	const double a = sqrt( s[0] / k ), b = s[3] / k / a, g = s[4] / k / a, d = sqrt( s[1] / k - b * b );
	const double h = (s[5] / k - b * g) / d, f = sqrt( s[2] / k - g * g - h * h ), L[6] = { a, b, g, d, h, f };
	for (int i = 0; i < 3; i++) e.center[i] = (float)(c[i] + o[i] * size);
	for (int i = 0; i < 6; i++) e.m[i] = (float)(L[i] / size);
	for (int i : vertices)
	{
		const double x = m.v[i * 8] - e.center[0], y = m.v[i * 8 + 1] - e.center[1], z = m.v[i * 8 + 2] - e.center[2];
		const double p = e.m[0] * x + e.m[1] * y + e.m[2] * z, q = e.m[3] * y + e.m[4] * z, r = e.m[5] * z;
		if (!(fabs( sqrt( p * p + q * q + r * r ) - 1 ) < 0.04)) return false; // also if there is no answer
	}
	return true;
}

// A mesh holds one or more pearls: parts that are not connected. Moves those that are close to an ellipsoid to a list.
static void TakePearls( Mesh& m, std::vector<Ellipsoid>& pearls )
{
	const int n = m.Vertices(), PEARL = 1920; // triangles; the other parts are not pearls
	std::map<std::vector<double>, int> first; // the first vertex at a position
	std::vector<int> parent( n );
	for (int i = 0; i < n; i++)
		parent[i] = first.emplace( std::vector<double>( &m.v[i * 8], &m.v[i * 8] + 3 ), i ).first->second;
	auto root = [&]( int i ) { while (parent[i] != i) i = parent[i] = parent[parent[i]]; return i; };
	for (size_t t = 0; t < m.index.size(); t += 3) for (int k = 1; k < 3; k++)
		parent[root( m.index[t] )] = root( m.index[t + k] );
	std::map<int, std::vector<int>> parts;
	std::map<int, int> triangles;
	for (int i = 0; i < n; i++) parts[root( i )].push_back( i );
	for (size_t t = 0; t < m.index.size(); t += 3) triangles[root( m.index[t] )]++;
	for (auto& part : parts)
	{
		Ellipsoid e;
		int& t = triangles[part.first];
		if (t == PEARL && FitEllipsoid( m, part.second, e )) pearls.push_back( e ); else t = 0; // 0: stays in the mesh
	}
	std::vector<uint32_t> rest;
	for (size_t t = 0; t < m.index.size(); t += 3)
		if (!triangles[root( m.index[t] )]) rest.insert( rest.end(), &m.index[t], &m.index[t] + 3 );
	m.index = rest;
}

// Orders triangles so that most share an edge with the one before. Goes to the neighbour with the fewest neighbours left.
static std::vector<uint32_t> Strip( const std::vector<uint32_t>& index )
{
	const int n = (int)index.size() / 3;
	std::map<std::pair<uint32_t, uint32_t>, std::vector<int>> edges;
	auto edge = [&]( int t, int k ) -> std::vector<int>&
	{
		return edges[std::minmax<uint32_t>( { index[t * 3 + k], index[t * 3 + (k + 1) % 3] } )];
	};
	for (int t = 0; t < n; t++) for (int k = 0; k < 3; k++) edge( t, k ).push_back( t );
	std::vector<char> done( n );
	auto open = [&]( int t ) // the neighbours of t that are left
	{
		std::vector<int> v;
		for (int k = 0; k < 3; k++) for (int o : edge( t, k )) if (!done[o] && o != t) v.push_back( o );
		return v;
	};
	std::vector<int> stack;
	std::vector<uint32_t> result;
	for (int i = 0, next = 0; i < n; i++)
	{
		std::vector<int> neighbours;
		while (!stack.empty() && neighbours.empty()) // go back if there are none here
		{
			neighbours = open( stack.back() );
			if (neighbours.empty()) stack.pop_back();
		}
		int best = -1;
		size_t fewest = 99;
		for (int o : neighbours) if (open( o ).size() < fewest) fewest = open( o ).size(), best = o;
		if (best < 0) { while (done[next]) next++; best = next; }
		done[best] = 1, stack.push_back( best ), result.insert( result.end(), &index[best * 3], &index[best * 3] + 3 );
	}
	return result;
}

static std::vector<int> corners[3], numbers[7]; // for all shapes

static Shape PackShape( const Mesh& m )
{
	Shape s = {};
	double lo[3] = { 1e9, 1e9, 1e9 }, hi[3] = { -1e9, -1e9, -1e9 }, size = 0;
	for (uint32_t i : m.index) for (int k = 0; k < 3; k++)
		lo[k] = std::min( lo[k], m.v[i * 8 + k] ), hi[k] = std::max( hi[k], m.v[i * 8 + k] );
	for (int k = 0; k < 3; k++) s.corner[k] = (float)lo[k], size = std::max( size, hi[k] - lo[k] );
	s.step = (float)std::max( STEP, size / 65535 );
	std::vector<int> id( m.Vertices(), -1 ); // in the order in which the triangles use them
	std::vector<std::vector<int>> q; // per vertex: what we store, before the guess
	const std::vector<uint32_t> index = Strip( m.index );
	int last[3] = { -1, -1, -1 }; // the previous triangle
	auto find = [&]( uint32_t v ) { for (int k = 0; k < 3; k++) if (id[v] >= 0 && id[v] == last[k]) return k + 1; return 0; };
	for (size_t t = 0; t < index.size(); t += 3)
	{
		uint32_t v[3] = { index[t], index[t + 1], index[t + 2] };
		for (int r = 0; r < 2 && !(find( v[0] ) && find( v[1] )); r++) std::swap( v[0], v[1] ), std::swap( v[1], v[2] ); // turn
		const bool shared = find( v[0] ) && find( v[1] );
		int n[3];
		for (int k = 0; k < 3; k++)
		{
			const int count = (int)q.size(), known = id[v[k]];
			corners[k].push_back( known < 0 ? 0 : find( v[k] ) ? find( v[k] ) : 3 + count - known );
			n[k] = known < 0 ? count : known;
			if (known >= 0) continue;
			id[v[k]] = count;
			const double* p = &m.v[v[k] * 8], l = fabs( p[3] ) + fabs( p[4] ) + fabs( p[5] );
			double x = p[3] / l, y = p[4] / l; // the normal on an octahedron, with the lower half folded out
			if (p[5] < 0)
			{
				const double a = (1 - fabs( y )) * (x < 0 ? -1 : 1), b = (1 - fabs( x )) * (y < 0 ? -1 : 1);
				x = a, y = b;
			}
			std::vector<int> now;
			for (int a = 0; a < 3; a++) now.push_back( (int)lround( (p[a] - s.corner[a]) / s.step ) );
			now.push_back( (int)lround( x * NORMAL ) ), now.push_back( (int)lround( y * NORMAL ) );
			for (int a = 6; a < 8; a++) now.push_back( m.textured ? (int)lround( p[a] * UV ) : 0 );
			for (int a = 0; a < 7; a++)
			{
				int guess = count ? q[count - 1][a] : 0;
				if (k == 2 && shared) guess = q[n[0]][a] + q[n[1]][a] - q[last[0] + last[1] + last[2] - n[0] - n[1]][a];
				const int d = now[a] - guess;
				numbers[a].push_back( d < 0 ? -2 * d - 1 : 2 * d );
			}
			q.push_back( now );
		}
		for (int k = 0; k < 3; k++) last[k] = n[k];
	}
	s.vertices = (uint32_t)q.size(), s.triangles = (uint32_t)index.size() / 3;
	return s;
}

int main( int argc, char** argv )
{
	if (argc != 4) Fail( "usage: pack_crown <the folder crown> <band.jpg> <output file>" );
	const std::string folder = argv[1] + std::string( "/" ), band = ReadFile( argv[2] );
	// The scene file has no transforms: we need the area lights, and the material and file name of each mesh.
	std::ifstream scene( folder + "crown.pbrt" );
	if (!scene) Fail( folder + "crown.pbrt: can't be read" );
	std::vector<Light> lights;
	std::vector<Mesh> meshes;
	std::vector<Ellipsoid> pearls;
	std::string material;
	double N[3] = {}, P[12];
	for (std::string word; scene >> word;)
	{
		const std::string name = word.size() > 2 ? word.substr( 1, word.size() - 2 ) : ""; // without the quotes
		if (word == "\"normal") { scene >> word >> word; for (double& x : N) scene >> x; }
		else if (word == "\"point3")
		{
			scene >> word >> word;
			for (double& x : P) scene >> x;
			Light l;
			double A[3], B[3], area = 0;
			const double length = sqrt( N[0] * N[0] + N[1] * N[1] + N[2] * N[2] );
			for (int k = 0; k < 3; k++) A[k] = P[3 + k] - P[k], B[k] = P[9 + k] - P[k];
			for (int k = 0; k < 3; k++)
			{
				const double x = A[(k + 1) % 3] * B[(k + 2) % 3] - A[(k + 2) % 3] * B[(k + 1) % 3];
				area += x * x, l.corner[k] = (float)P[k], l.N[k] = (float)(N[k] / length);
				l.side1[k] = (float)A[k], l.side2[k] = (float)B[k];
			}
			l.area = (float)sqrt( area ), lights.push_back( l );
		}
		else if (word == "NamedMaterial") scene >> word, material = word.substr( 1, word.size() - 2 );
		else if (name.find( ".ply" ) != std::string::npos && material != "dark_velvet") // that is the cushion
		{
			Mesh m = ReadPly( folder + name, material );
			if (material.compare( 0, 5, "pearl" ) == 0) TakePearls( m, pearls );
			if (!m.index.empty()) meshes.push_back( m );
		}
	}
	if (lights.empty() || meshes.empty()) Fail( "no lights or no meshes in crown.pbrt" );
	lights.erase( lights.begin() ); // this one only lights the backdrop
	std::vector<const Mesh*> originals;
	std::vector<Shape> shapes;
	std::vector<Copy> copies;
	for (const Mesh& m : meshes)
	{
		Copy c = {};
		c.T = Matrix();
		while (c.shape < originals.size() && !FindCopy( *originals[c.shape], m, c.T )) c.shape++;
		if (c.shape == originals.size()) c.T = Matrix(), originals.push_back( &m ), shapes.push_back( PackShape( m ) );
		memcpy( c.material, m.material.c_str(), std::min<size_t>( 31, m.material.size() ) ), copies.push_back( c );
	}
	WriteList( lights ), WriteList( pearls ), WriteList( shapes ), WriteList( copies );
	for (const std::vector<int>& v : corners) WriteNumbers( v );
	for (const std::vector<int>& v : numbers) WriteNumbers( v );
	for (const Texture& t : textures)
	{
		char name[32] = {};
		memcpy( name, t.material, strlen( t.material ) );
		const std::string file = t.file ? PackMask( folder + "textures/" + t.file ) : band;
		Write( name ), Write( (uint32_t)file.size() ), out += file;
	}
	const std::string z = Deflate( out );
	std::ofstream f( argv[3], std::ios::binary );
	if (!f.write( z.data(), z.size() ).flush()) Fail( std::string( argv[3] ) + ": can't be written" );
	printf( "%zu lights, %zu ellipsoids, %zu meshes from %zu shapes with %zu triangles; %zu bytes, packed %zu\n", lights.size(),
		pearls.size(), meshes.size(), shapes.size(), corners[0].size(), out.size(), z.size() );
}
