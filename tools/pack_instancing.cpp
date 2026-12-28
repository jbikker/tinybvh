// Makes the smaller images of testdata/instancing, for examples_new/demo_instancing_cpu.cpp and demo_instancing_gpu.cpp.
//
// Build: cl /O2 /MD /EHsc /std:c++17 /I../external /I../external/zlib pack_instancing.cpp ../external/zlib/libz-static.lib
//        g++ -O2 -std=c++17 -I../external pack_instancing.cpp -o pack_instancing -lz
// Usage: pack_instancing <folder with the large files> <output folder> [small]
// With 'small' the jpegs are of a lower quality, and those of the ships have half the width and height.
//
// Input                                      Output
// sky.hdr           4096 x 2048, HDR         sky.jpg           as dark as the demos show it, divided by 2, gamma 2.2
// moon_height.png   4096 x 2048, 16 bits     moon_relief.png   8 bits: steps of 80 m, from 9 km below the mean radius
//                   half metres, from 10 km below the mean radius
// ship?_metal.png   1024 x 1024              ship?_metal.jpg   green is roughness, blue is metal; red is not used
// ship1_color.png   1024 x 1024              ship1_color.jpg
// *_color.jpg, earth.jpg                     the same names, with 'small' only
//
// The jpegs keep colour as exact as brightness, and at full resolution. Most programs store colour with less precision, and that
// makes small stars grey, and spoils the metal maps, where the colours are numbers.

#ifdef _MSC_VER
#define _CRT_SECURE_NO_WARNINGS
#endif
#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"
#include "zlib.h"
#include <algorithm> // clamp, min, max
#include <cmath> // cosf, powf, lroundf
#include <cstdint> // uint8_t, int16_t, uint32_t
#include <cstdio> // printf
#include <cstdlib> // exit, abs
#include <fstream> // ofstream
#include <string> // string
#include <vector> // vector

typedef std::vector<uint8_t> Bytes;

static void Fail( const std::string& s ) { printf( "%s\n", s.c_str() ), exit( 1 ); }
static void Save( const std::string& file, const Bytes& d )
{
	std::ofstream f( file, std::ios::binary );
	if (!f.write( (const char*)d.data(), d.size() )) Fail( file + ": cannot write" );
	printf( "%s: %.0f KB\n", file.c_str(), d.size() / 1000.0 );
}

// A table of codes for a jpeg file, made for the image: annex K.2 of the standard.
struct Huffman
{
	long count[257] = {}; // of each symbol; 256 is not a symbol, but keeps the code of only ones free
	int lengths[17] = {}, size[256] = {};
	uint32_t code[256] = {};
	Bytes symbols;
	void Make()
	{
		int bits[257] = {}, next[257], n[258] = {};
		for (int& i : next) i = -1;
		count[256] = 1;
		while (1)
		{
			int a = -1, b = -1; // the two with the lowest count
			for (int i = 0; i < 257; i++) if (count[i] && (a < 0 || count[i] <= count[a])) a = i;
			for (int i = 0; i < 257; i++) if (count[i] && i != a && (b < 0 || count[i] <= count[b])) b = i;
			if (b < 0) break;
			count[a] += count[b], count[b] = 0;
			for (bits[a]++; next[a] >= 0; bits[a]++) a = next[a];
			next[a] = b;
			for (bits[b]++; next[b] >= 0; bits[b]++) b = next[b];
		}
		for (int i : bits) n[i]++;
		for (int i = 256; i > 16; i--) while (n[i] > 0) // no code may be longer than 16 bits
		{
			int j = i - 2;
			while (!n[j]) j--;
			n[i] -= 2, n[i - 1]++, n[j + 1] += 2, n[j]--;
		}
		int longest = 16;
		while (!n[longest]) longest--;
		n[longest]--; // of symbol 256
		for (int i = 1; i < 257; i++) for (int j = 0; j < 256; j++) if (bits[j] == i) symbols.push_back( (uint8_t)j );
		uint32_t c = 0, k = 0;
		for (int i = 1; i <= 16; i++, c *= 2)
		{
			lengths[i] = n[i];
			for (int j = 0; j < n[i]; j++, k++) code[symbols[k]] = c++, size[symbols[k]] = i;
		}
	}
};

static Bytes Jpeg( const Bytes& rgb, const int w, const int h, const int quality )
{
	static const int zigzag[64] = {
		0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5,
		12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28,
		35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
		58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63 };
	static const int table[64] = { // the standard's example for brightness, here for colour as well
		16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55,
		14, 13, 16, 24, 40, 57, 69, 56, 14, 17, 22, 29, 51, 87, 80, 62,
		18, 22, 37, 56, 68, 109, 103, 77, 24, 35, 55, 64, 81, 104, 113, 92,
		49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99 };
	int divide[64];
	for (int i = 0; i < 64; i++) divide[i] = std::clamp( (table[i] * (200 - 2 * quality) + 50) / 100, 1, 255 );
	float C[8][8]; // the cosine transform
	for (int u = 0; u < 8; u++) for (int x = 0; x < 8; x++) C[u][x] = (u ? 0.5f : 0.35355339f) * cosf( (2 * x + 1) * u * 3.14159265f / 16 );
	static const float toYCC[3][3] = { { 0.299f, 0.587f, 0.114f }, { -0.168736f, -0.331264f, 0.5f }, { 0.5f, -0.418688f, -0.081312f } };
	std::vector<int16_t> blocks;
	for (int by = 0; by < h; by += 8) for (int bx = 0; bx < w; bx += 8) for (int k = 0; k < 3; k++)
	{
		float b[8][8], t[8][8] = {};
		for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++)
		{
			const uint8_t* p = &rgb[((size_t)std::min( h - 1, by + y ) * w + std::min( w - 1, bx + x )) * 3];
			b[y][x] = toYCC[k][0] * p[0] + toYCC[k][1] * p[1] + toYCC[k][2] * p[2] - (k ? 0 : 128);
		}
		for (int y = 0; y < 8; y++) for (int u = 0; u < 8; u++) for (int x = 0; x < 8; x++) t[y][u] += C[u][x] * b[y][x];
		for (int i = 0; i < 64; i++)
		{
			float sum = 0;
			for (int y = 0; y < 8; y++) sum += C[zigzag[i] >> 3][y] * t[y][zigzag[i] & 7];
			blocks.push_back( (int16_t)lroundf( sum / divide[zigzag[i]] ) );
		}
	}
	Bytes out;
	uint32_t bits = 0;
	int used = 0;
	auto word = [&]( const int v ) { out.push_back( (uint8_t)(v >> 8) ), out.push_back( (uint8_t)v ); };
	auto put = [&]( const uint32_t v, const int n )
	{
		for (int i = n - 1; i >= 0; i--)
		{
			bits = bits * 2 + ((v >> i) & 1);
			if (++used < 8) continue;
			out.push_back( (uint8_t)bits ), used = 0;
			if (out.back() == 255) out.push_back( 0 );
		}
	};
	Huffman first, rest; // for the first number of a block, and for the other 63
	auto scan = [&]( const bool write ) // counts the symbols, or writes them
	{
		auto number = [&]( Huffman& t, const int zeros, const int v )
		{
			int n = 0;
			while (abs( v ) >> n) n++;
			const int s = zeros * 16 + n;
			if (write) put( t.code[s], t.size[s] ), put( (uint32_t)(v < 0 ? v - 1 : v) & ((1u << n) - 1), n ); else t.count[s]++;
		};
		int previous[3] = {};
		for (size_t b = 0; b < blocks.size() / 64; b++)
		{
			const int16_t* c = &blocks[b * 64];
			number( first, 0, c[0] - previous[b % 3] ), previous[b % 3] = c[0];
			int zeros = 0;
			for (int i = 1; i < 64; i++) if (!c[i]) zeros++; else
			{
				for (; zeros > 15; zeros -= 16) number( rest, 15, 0 );
				number( rest, zeros, c[i] ), zeros = 0;
			}
			if (zeros) number( rest, 0, 0 );
		}
	};
	scan( false ), first.Make(), rest.Make();
	word( 0xffd8 ), word( 0xffdb ), word( 67 ), out.push_back( 0 );
	for (int i : zigzag) out.push_back( (uint8_t)divide[i] );
	word( 0xffc0 ), word( 17 ), out.push_back( 8 ), word( h ), word( w ), out.push_back( 3 );
	for (int k = 1; k < 4; k++) out.insert( out.end(), { (uint8_t)k, 0x11, 0 } );
	for (const Huffman* t : { &first, &rest })
	{
		word( 0xffc4 ), word( 19 + (int)t->symbols.size() ), out.push_back( t == &first ? 0 : 16 );
		for (int i = 1; i <= 16; i++) out.push_back( (uint8_t)t->lengths[i] );
		out.insert( out.end(), t->symbols.begin(), t->symbols.end() );
	}
	word( 0xffda ), word( 12 ), out.insert( out.end(), { 3, 1, 0, 2, 0, 3, 0, 0, 63, 0 } );
	scan( true ), put( 127, 7 ), word( 0xffd9 );
	return out;
}

// Each pixel becomes the average of 2 x 2; gamma 2.2 for a colour, 1 for numbers.
static Bytes Half( const Bytes& rgb, int& w, int& h, const float gamma )
{
	Bytes out;
	for (int y = 0; y + 1 < h; y += 2) for (int x = 0; x + 1 < w; x += 2) for (int k = 0; k < 3; k++)
	{
		const uint8_t* p = &rgb[((size_t)y * w + x) * 3 + k];
		float sum = 0;
		for (int i : { 0, 3, w * 3, w * 3 + 3 }) sum += powf( p[i], gamma );
		out.push_back( (uint8_t)(powf( sum / 4, 1 / gamma ) + 0.5f) );
	}
	w /= 2, h /= 2;
	return out;
}

static Bytes Png( const Bytes& grey, const int w, const int h )
{
	Bytes raw; // each line as the difference with the average of the pixels to the left and above
	for (int y = 0; y < h; y++)
	{
		raw.push_back( 3 );
		for (int x = 0; x < w; x++)
		{
			const int left = x ? grey[x - 1 + y * w] : 0, above = y ? grey[x + (y - 1) * w] : 0;
			raw.push_back( (uint8_t)(grey[x + y * w] - (left + above) / 2) );
		}
	}
	uLongf size = compressBound( (uLong)raw.size() );
	Bytes data( size ), out = { 137, 'P', 'N', 'G', 13, 10, 26, 10 }, header;
	if (compress2( data.data(), &size, raw.data(), (uLong)raw.size(), 9 ) != Z_OK) Fail( "zlib failed" );
	data.resize( size );
	auto number = []( Bytes& b, const uint32_t v ) { for (int i = 24; i >= 0; i -= 8) b.push_back( (uint8_t)(v >> i) ); };
	auto chunk = [&]( const std::string& name, const Bytes& d )
	{
		Bytes b( name.begin(), name.end() );
		b.insert( b.end(), d.begin(), d.end() );
		number( out, (uint32_t)d.size() ), out.insert( out.end(), b.begin(), b.end() );
		number( out, (uint32_t)crc32( 0, b.data(), (uInt)b.size() ) );
	};
	number( header, w ), number( header, h ), header.insert( header.end(), { 8, 0, 0, 0, 0 } );
	chunk( "IHDR", header ), chunk( "IDAT", data ), chunk( "IEND", {} );
	return out;
}

int main( int argc, char** argv )
{
	if (argc < 3) Fail( "usage: pack_instancing <folder with the large files> <output folder> [small]" );
	const std::string in = std::string( argv[1] ) + "/", out = std::string( argv[2] ) + "/";
	const bool small = argc > 3 && std::string( argv[3] ) == "small";
	int w, h, n;
	auto read = [&]( const std::string& file )
	{
		const uint8_t* d = stbi_load( (in + file).c_str(), &w, &h, &n, 3 );
		if (!d) Fail( in + file + ": cannot read" );
		return Bytes( d, d + (size_t)w * h * 3 );
	};
	for (const char* name : { "ship0_metal", "ship1_metal", "ship3_metal", "ship1_color" })
	{
		Bytes d = read( name + std::string( ".png" ) );
		const bool metal = std::string( name ).find( "metal" ) != std::string::npos;
		if (metal) for (size_t i = 0; i < d.size(); i += 3) d[i] = d[i + 1];
		if (small) d = Half( d, w, h, metal ? 1 : 2.2f );
		Save( out + name + ".jpg", Jpeg( d, w, h, small ? 90 : 93 ) );
	}
	if (small) for (const char* name : { "ship0_color.jpg", "ship3_color.jpg", "moon_color.jpg", "earth.jpg" })
	{
		Bytes d = read( name );
		if (name[0] == 's') d = Half( d, w, h, 2.2f );
		Save( out + name, Jpeg( d, w, h, name[0] == 's' ? 90 : 80 ) );
	}
	const uint16_t* map = stbi_load_16( (in + "moon_height.png").c_str(), &w, &h, &n, 1 );
	if (!map) Fail( in + "moon_height.png: cannot read" );
	Bytes grey( (size_t)w * h );
	for (size_t i = 0; i < grey.size(); i++) grey[i] = (uint8_t)std::clamp( (map[i] - 2000 + 80) / 160, 0, 255 );
	Save( out + "moon_relief.png", Png( grey, w, h ) );
	const float* sky = stbi_loadf( (in + "sky.hdr").c_str(), &w, &h, &n, 3 );
	if (!sky) Fail( in + "sky.hdr: cannot read" );
	Bytes dark( (size_t)w * h * 3 );
	for (size_t i = 0; i < dark.size(); i++)
	{
		const float g = sky[i / 3 * 3 + 1], v = sky[i] * 2.4f * g / (g + 0.35f);
		dark[i] = (uint8_t)(255 * std::min( 1.0f, powf( v / 2, 1 / 2.2f ) ) + 0.5f);
	}
	Save( out + "sky.jpg", Jpeg( dark, w, h, small ? 85 : 93 ) );
}
