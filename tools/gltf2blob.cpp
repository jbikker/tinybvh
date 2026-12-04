// gltf2blob - converts a glTF 2.0 scene (.gltf + buffers + images, or .glb) into the binary
// blob that tools/obj2blob.cpp writes and LoadBlob in examples/tiny_bvh_viewer.cpp reads.
// Geometry: every mesh primitive reachable from the default scene, with its node's world
// matrix applied to POSITION; modes 4, 5, 6; indexed or not. Materials: baseColorFactor,
// baseColorTexture (its TEXCOORD_n), alphaMode MASK / BLEND. Normals, PBR maps, cameras,
// lights, skins and morph targets are ignored (printed). Sparse accessors are rejected.
// glTF has v = 0 at the top of the image; the blob follows obj (v = 0 at the bottom), so
// v is stored as 1 - v. Textures can be box-filtered down by powers of 2 (--maxtex N).
//
// Build: g++ -O2 -std=c++17 -I.. gltf2blob.cpp -o gltf2blob
//        cl /O2 /std:c++17 /EHsc /I.. gltf2blob.cpp
// Usage: gltf2blob input.gltf output.blob [--maxtex N]
//        gltf2blob --check file.blob input.gltf [--maxtex N]   reload and compare with the glTF
//        gltf2blob --render file.blob out.bmp                   headless textured preview
//
// Blob layout: see tools/obj2blob.cpp (magic "TBLB", version 1).
// Test scene credit: "Crater City - Terrain" by artfromheath, CC-BY-4.0,
// https://sketchfab.com/3d-models/crater-city-terrain-0bdacc08da824abda64701698dd5cdd1

#define _CRT_SECURE_NO_WARNINGS
#define TINYGLTF_IMPLEMENTATION
#define TINYGLTF_NO_STB_IMAGE_WRITE
#define STB_IMAGE_IMPLEMENTATION
#include "external/tiny_gltf.h"
#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <string>
#include <vector>

static const uint32_t BLOB_MAGIC = 0x424c4254; // "TBLB"
static const uint32_t BLOB_VERSION = 1;
enum { MAT_ALPHA_MASK = 1, MAT_ALPHA_BLEND = 2 };
struct BlobHeader { uint32_t magic, version, triCount, materialCount, textureCount, texelCount; };
struct BlobMaterial { uint32_t color; int32_t texture; uint32_t flags; float opacity; };
struct BlobTexture { uint32_t width, height, firstTexel, pad; };

struct Blob
{
	std::vector<float> verts; // 12 per triangle: x, y, z, w (material index bits), three corners
	std::vector<float> uvs;   // 6 per triangle
	std::vector<BlobMaterial> materials;
	std::vector<BlobTexture> textures;
	std::vector<uint32_t> texels;
	uint32_t TriCount() const { return (uint32_t)(verts.size() / 12); }
};

typedef double Mat4[16]; // column major, as glTF

static void MatMul( const Mat4 a, const Mat4 b, Mat4 r )
{
	Mat4 t;
	for (int c = 0; c < 4; c++) for (int k = 0; k < 4; k++)
	{
		double s = 0;
		for (int j = 0; j < 4; j++) s += a[j * 4 + k] * b[c * 4 + j];
		t[c * 4 + k] = s;
	}
	memcpy( r, t, sizeof( Mat4 ) );
}

static void NodeMatrix( const tinygltf::Node& n, Mat4 m )
{
	static const Mat4 I = { 1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1 };
	if (n.matrix.size() == 16) { for (int i = 0; i < 16; i++) m[i] = n.matrix[i]; return; }
	memcpy( m, I, sizeof( Mat4 ) );
	double s[3] = { 1, 1, 1 }, q[4] = { 0, 0, 0, 1 }, t[3] = { 0, 0, 0 };
	if (n.scale.size() == 3) for (int i = 0; i < 3; i++) s[i] = n.scale[i];
	if (n.rotation.size() == 4) for (int i = 0; i < 4; i++) q[i] = n.rotation[i];
	if (n.translation.size() == 3) for (int i = 0; i < 3; i++) t[i] = n.translation[i];
	const double x = q[0], y = q[1], z = q[2], w = q[3];
	const double R[9] = { // column major rotation
		1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w),
		2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w),
		2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y) };
	for (int c = 0; c < 3; c++) for (int r = 0; r < 3; r++) m[c * 4 + r] = R[c * 3 + r] * s[c];
	m[12] = t[0], m[13] = t[1], m[14] = t[2];
}

static double Det3( const Mat4 m )
{
	return m[0] * (m[5] * m[10] - m[9] * m[6]) - m[4] * (m[1] * m[10] - m[9] * m[2]) + m[8] * (m[1] * m[6] - m[5] * m[2]);
}

// Accessor element i, component c, as double; handles stride, component types, normalized.
struct AccessorReader
{
	const unsigned char* base = 0; size_t stride = 0; int type = 0, comps = 0; bool normalized = false; size_t count = 0;
	bool Init( const tinygltf::Model& m, int idx, std::string& err )
	{
		if (idx < 0 || idx >= (int)m.accessors.size()) { err = "accessor index out of range"; return false; }
		const tinygltf::Accessor& a = m.accessors[idx];
		if (a.sparse.isSparse) { err = "sparse accessors are not supported"; return false; }
		if (a.bufferView < 0) { err = "accessor without bufferView"; return false; }
		const tinygltf::BufferView& v = m.bufferViews[a.bufferView];
		const tinygltf::Buffer& b = m.buffers[v.buffer];
		type = a.componentType, comps = tinygltf::GetNumComponentsInType( a.type ), normalized = a.normalized, count = a.count;
		const int csize = tinygltf::GetComponentSizeInBytes( type );
		if (comps <= 0 || csize <= 0) { err = "unsupported accessor type"; return false; }
		stride = v.byteStride ? v.byteStride : (size_t)comps * csize;
		const size_t start = v.byteOffset + a.byteOffset, need = count ? (count - 1) * stride + (size_t)comps * csize : 0;
		if (start + need > b.data.size() || a.byteOffset + need > v.byteLength) { err = "accessor exceeds its buffer"; return false; }
		base = b.data.data() + start;
		return true;
	}
	double Get( size_t i, int c ) const
	{
		const unsigned char* p = base + i * stride;
		switch (type)
		{
		case TINYGLTF_COMPONENT_TYPE_FLOAT: { float f; memcpy( &f, p + c * 4, 4 ); return f; }
		case TINYGLTF_COMPONENT_TYPE_DOUBLE: { double d; memcpy( &d, p + c * 8, 8 ); return d; }
		case TINYGLTF_COMPONENT_TYPE_UNSIGNED_INT: { uint32_t u; memcpy( &u, p + c * 4, 4 ); return normalized ? u / 4294967295.0 : u; }
		case TINYGLTF_COMPONENT_TYPE_INT: { int32_t s; memcpy( &s, p + c * 4, 4 ); return s; }
		case TINYGLTF_COMPONENT_TYPE_UNSIGNED_SHORT: { uint16_t u; memcpy( &u, p + c * 2, 2 ); return normalized ? u / 65535.0 : u; }
		case TINYGLTF_COMPONENT_TYPE_SHORT: { int16_t s; memcpy( &s, p + c * 2, 2 ); return normalized ? (s / 32767.0 < -1 ? -1 : s / 32767.0) : s; }
		case TINYGLTF_COMPONENT_TYPE_UNSIGNED_BYTE: return normalized ? p[c] / 255.0 : p[c];
		case TINYGLTF_COMPONENT_TYPE_BYTE: { const int8_t s = (int8_t)p[c]; return normalized ? (s / 127.0 < -1 ? -1 : s / 127.0) : s; }
		}
		return 0;
	}
};

static uint32_t PackColor( double r, double g, double b, double a )
{
	auto q = []( double v ) { v = v < 0 ? 0 : (v > 1 ? 1 : v); return (uint32_t)(v * 255.0 + 0.5); };
	return (q( a ) << 24) | (q( r ) << 16) | (q( g ) << 8) | q( b );
}

// Halve until both sides are at most maxSize; 2x2 box filter per channel (an odd last row or
// column is folded into its neighbour by clamping).
static void Downsample( std::vector<uint32_t>& px, uint32_t& w, uint32_t& h, uint32_t maxSize )
{
	while (maxSize && (w > maxSize || h > maxSize) && (w > 1 || h > 1))
	{
		const uint32_t nw = w > 1 ? w / 2 : 1, nh = h > 1 ? h / 2 : 1;
		std::vector<uint32_t> out( (size_t)nw * nh );
		for (uint32_t y = 0; y < nh; y++) for (uint32_t x = 0; x < nw; x++)
		{
			const uint32_t x0 = tinybvh::tinybvh_min( 2 * x, w - 1 ), x1 = tinybvh::tinybvh_min( 2 * x + 1, w - 1 );
			const uint32_t y0 = tinybvh::tinybvh_min( 2 * y, h - 1 ), y1 = tinybvh::tinybvh_min( 2 * y + 1, h - 1 );
			const uint32_t s[4] = { px[x0 + y0 * w], px[x1 + y0 * w], px[x0 + y1 * w], px[x1 + y1 * w] };
			uint32_t r = 0;
			for (int ch = 0; ch < 32; ch += 8)
			{
				uint32_t sum = 2; // rounding
				for (int k = 0; k < 4; k++) sum += (s[k] >> ch) & 255;
				r |= (sum / 4) << ch;
			}
			out[x + y * nw] = r;
		}
		px.swap( out ), w = nw, h = nh;
	}
}

static int ImageTexels( const tinygltf::Image& img, std::vector<uint32_t>& px )
{
	const int n = img.component, bytes = img.bits == 16 ? 2 : 1;
	if (img.width <= 0 || img.height <= 0 || n < 1 || n > 4 || (img.bits != 8 && img.bits != 16)) return 0;
	if (img.image.size() < (size_t)img.width * img.height * n * bytes) return 0;
	px.resize( (size_t)img.width * img.height );
	for (size_t p = 0; p < px.size(); p++)
	{
		uint32_t c[4] = { 0, 0, 0, 255 };
		for (int k = 0; k < n; k++)
			c[k] = bytes == 1 ? img.image[p * n + k] : img.image[(p * n + k) * 2 + 1]; // 16 bit: high byte (little endian)
		if (n <= 2) c[3] = n == 2 ? c[1] : 255, c[1] = c[2] = c[0]; // grey (+ alpha)
		px[p] = (c[3] << 24) | (c[0] << 16) | (c[1] << 8) | c[2];
	}
	return 1;
}

struct Converter
{
	const tinygltf::Model& m;
	Blob& out;
	uint32_t maxTex;
	std::vector<int> matTexCoord; // TEXCOORD set per glTF material
	std::map<int, int> imageToTex;
	int defaultMat = -1;
	size_t skippedPrims = 0, degenerate = 0, flippedNodes = 0;
	std::string err;

	Converter( const tinygltf::Model& model, Blob& blob, uint32_t maxSize ) : m( model ), out( blob ), maxTex( maxSize ) {}

	bool Materials()
	{
		for (size_t i = 0; i < m.materials.size(); i++)
		{
			const tinygltf::Material& g = m.materials[i];
			const std::vector<double>& f = g.pbrMetallicRoughness.baseColorFactor;
			const double a = f.size() == 4 ? f[3] : 1;
			BlobMaterial bm;
			bm.color = f.size() == 4 ? PackColor( f[0], f[1], f[2], a ) : 0xffffffff;
			bm.texture = -1, bm.opacity = (float)a, bm.flags = 0;
			if (g.alphaMode == "MASK") { bm.flags |= MAT_ALPHA_MASK; if (g.alphaCutoff != 0.5) printf( "note: material %zu alphaCutoff %.3f; the viewer tests at 0.5\n", i, g.alphaCutoff ); }
			if (g.alphaMode == "BLEND") bm.flags |= MAT_ALPHA_BLEND;
			const int ti = g.pbrMetallicRoughness.baseColorTexture.index;
			matTexCoord.push_back( g.pbrMetallicRoughness.baseColorTexture.texCoord );
			if (ti >= 0 && ti < (int)m.textures.size() && m.textures[ti].source >= 0)
			{
				const int src = m.textures[ti].source;
				auto it = imageToTex.find( src );
				if (it != imageToTex.end()) bm.texture = it->second; else
				{
					std::vector<uint32_t> px;
					if (!ImageTexels( m.images[src], px )) printf( "warning: image %d (%s) unusable; material %zu untextured\n", src, m.images[src].uri.c_str(), i );
					else
					{
						uint32_t w = (uint32_t)m.images[src].width, h = (uint32_t)m.images[src].height;
						const uint32_t w0 = w, h0 = h;
						Downsample( px, w, h, maxTex );
						printf( "texture %zu: %s %ux%u", out.textures.size(), m.images[src].uri.c_str(), w0, h0 );
						if (w != w0 || h != h0) printf( " -> %ux%u", w, h );
						printf( "\n" );
						BlobTexture t = { w, h, (uint32_t)out.texels.size(), 0 };
						out.texels.insert( out.texels.end(), px.begin(), px.end() );
						bm.texture = (int32_t)out.textures.size(), imageToTex[src] = bm.texture, out.textures.push_back( t );
					}
				}
			}
			if (g.pbrMetallicRoughness.metallicRoughnessTexture.index >= 0 || g.normalTexture.index >= 0 || g.occlusionTexture.index >= 0 || g.emissiveTexture.index >= 0)
				printf( "note: material %zu (%s): metallic-roughness, normal, occlusion and emissive maps ignored\n", i, g.name.c_str() );
			out.materials.push_back( bm );
		}
		return true;
	}

	int DefaultMaterial()
	{
		if (defaultMat < 0)
		{
			BlobMaterial d = { 0xffffffff, -1, 0, 1 };
			defaultMat = (int)out.materials.size(), out.materials.push_back( d ), matTexCoord.push_back( 0 );
		}
		return defaultMat;
	}

	bool Primitive( const tinygltf::Primitive& p, const Mat4 world, bool flip )
	{
		if (p.mode != TINYGLTF_MODE_TRIANGLES && p.mode != TINYGLTF_MODE_TRIANGLE_STRIP && p.mode != TINYGLTF_MODE_TRIANGLE_FAN && p.mode != -1)
		{
			skippedPrims++; return true; // points and lines
		}
		if (!p.targets.empty()) printf( "note: morph targets ignored\n" );
		auto pa = p.attributes.find( "POSITION" );
		if (pa == p.attributes.end()) { skippedPrims++; return true; }
		AccessorReader pos, uv, idx;
		if (!pos.Init( m, pa->second, err )) return false;
		const int mat = p.material >= 0 && p.material < (int)m.materials.size() ? p.material : DefaultMaterial();
		const bool textured = out.materials[mat].texture >= 0;
		bool hasUV = false;
		if (textured)
		{
			auto ua = p.attributes.find( "TEXCOORD_" + std::to_string( matTexCoord[mat] ) );
			if (ua != p.attributes.end()) { if (!uv.Init( m, ua->second, err )) return false; hasUV = true; }
			else printf( "warning: textured primitive without TEXCOORD_%d; uv = 0\n", matTexCoord[mat] );
		}
		const bool indexed = p.indices >= 0;
		if (indexed && !idx.Init( m, p.indices, err )) return false;
		const size_t n = indexed ? idx.count : pos.count;
		auto vertex = [&]( size_t k ) { return indexed ? (size_t)idx.Get( k, 0 ) : k; };
		std::vector<size_t> tri;
		const int mode = p.mode == -1 ? TINYGLTF_MODE_TRIANGLES : p.mode;
		if (mode == TINYGLTF_MODE_TRIANGLES) for (size_t k = 0; k + 2 < n; k += 3) tri.insert( tri.end(), { vertex( k ), vertex( k + 1 ), vertex( k + 2 ) } );
		if (mode == TINYGLTF_MODE_TRIANGLE_STRIP) for (size_t k = 0; k + 2 < n; k++)
			if (k & 1) tri.insert( tri.end(), { vertex( k + 1 ), vertex( k ), vertex( k + 2 ) } );
			else tri.insert( tri.end(), { vertex( k ), vertex( k + 1 ), vertex( k + 2 ) } );
		if (mode == TINYGLTF_MODE_TRIANGLE_FAN) for (size_t k = 1; k + 1 < n; k++) tri.insert( tri.end(), { vertex( 0 ), vertex( k ), vertex( k + 1 ) } );
		float w; const uint32_t mi = (uint32_t)mat; memcpy( &w, &mi, 4 );
		for (size_t t = 0; t < tri.size(); t += 3)
		{
			const size_t c[3] = { tri[t], flip ? tri[t + 2] : tri[t + 1], flip ? tri[t + 1] : tri[t + 2] };
			if (c[0] >= pos.count || c[1] >= pos.count || c[2] >= pos.count || (hasUV && (c[0] >= uv.count || c[1] >= uv.count || c[2] >= uv.count)))
			{
				err = "vertex index out of range"; return false;
			}
			if (c[0] == c[1] || c[1] == c[2] || c[0] == c[2]) { degenerate++; continue; } // index-degenerate only
			for (int j = 0; j < 3; j++)
			{
				const double x = pos.Get( c[j], 0 ), y = pos.Get( c[j], 1 ), z = pos.Get( c[j], 2 );
				for (int r = 0; r < 3; r++) out.verts.push_back( (float)(world[r] * x + world[4 + r] * y + world[8 + r] * z + world[12 + r]) );
				out.verts.push_back( w );
				out.uvs.push_back( hasUV ? (float)uv.Get( c[j], 0 ) : 0 );
				out.uvs.push_back( hasUV ? (float)(1 - uv.Get( c[j], 1 )) : 0 ); // glTF v = 0 is the top
			}
		}
		return true;
	}

	bool Node( int ni, const Mat4 parent, int depth )
	{
		if (ni < 0 || ni >= (int)m.nodes.size() || depth > 256) { err = "bad node reference"; return false; }
		const tinygltf::Node& n = m.nodes[ni];
		Mat4 local, world;
		NodeMatrix( n, local ), MatMul( parent, local, world );
		if (n.skin >= 0) printf( "note: skin on node %d ignored (bind pose used)\n", ni );
		if (n.mesh >= 0)
		{
			const bool flip = Det3( world ) < 0;
			if (flip) flippedNodes++;
			for (const tinygltf::Primitive& p : m.meshes[n.mesh].primitives) if (!Primitive( p, world, flip )) return false;
		}
		for (int c : n.children) if (!Node( c, world, depth + 1 )) return false;
		return true;
	}

	bool Run()
	{
		if (!m.extensionsRequired.empty()) for (const std::string& e : m.extensionsRequired) printf( "warning: required extension %s not supported\n", e.c_str() );
		for (const std::string& e : m.extensionsUsed) if (e == "KHR_texture_transform" || e == "KHR_mesh_quantization" || e == "KHR_draco_mesh_compression")
		{
			err = "extension " + e + " is not supported"; return false;
		}
		Materials();
		static const Mat4 I = { 1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1 };
		const int scene = m.defaultScene >= 0 ? m.defaultScene : 0;
		if (m.scenes.empty()) { for (size_t i = 0; i < m.nodes.size(); i++) if (!Node( (int)i, I, 0 )) return false; } // no scene: all nodes as roots
		else for (int r : m.scenes[scene].nodes) if (!Node( r, I, 0 )) return false;
		if (!m.cameras.empty() || !m.lights.empty()) printf( "note: %zu cameras, %zu lights ignored\n", m.cameras.size(), m.lights.size() );
		printf( "note: vertex normals are not stored (TBLB version 1: face normals)\n" );
		return true;
	}
};

static bool LoadGLTF( const char* file, tinygltf::Model& model )
{
	tinygltf::TinyGLTF loader;
	std::string err, warn;
	const std::string f = file;
	const bool glb = f.size() > 4 && (f.substr( f.size() - 4 ) == ".glb" || f.substr( f.size() - 4 ) == ".GLB");
	const bool ok = glb ? loader.LoadBinaryFromFile( &model, &err, &warn, f ) : loader.LoadASCIIFromFile( &model, &err, &warn, f );
	if (!warn.empty()) printf( "tinygltf warning: %s\n", warn.c_str() );
	if (!ok) printf( "error: %s\n", err.c_str() );
	return ok;
}

static bool Convert( const char* file, uint32_t maxTex, Blob& blob )
{
	tinygltf::Model model;
	if (!LoadGLTF( file, model )) return false;
	Converter c( model, blob, maxTex );
	if (!c.Run()) { printf( "error: %s\n", c.err.c_str() ); return false; }
	if (c.skippedPrims) printf( "note: %zu non-triangle primitives skipped\n", c.skippedPrims );
	if (c.degenerate) printf( "note: %zu index-degenerate triangles skipped\n", c.degenerate );
	if (c.flippedNodes) printf( "note: %zu mirrored nodes, winding flipped\n", c.flippedNodes );
	return true;
}

static bool WriteBlob( const char* file, const Blob& b )
{
	const BlobHeader hdr = { BLOB_MAGIC, BLOB_VERSION, b.TriCount(), (uint32_t)b.materials.size(), (uint32_t)b.textures.size(), (uint32_t)b.texels.size() };
	std::ofstream out( file, std::ios::binary );
	if (!out) { printf( "error: cannot write %s\n", file ); return false; }
	out.write( (const char*)&hdr, sizeof( hdr ) );
	out.write( (const char*)b.verts.data(), b.verts.size() * 4 );
	out.write( (const char*)b.uvs.data(), b.uvs.size() * 4 );
	out.write( (const char*)b.materials.data(), b.materials.size() * sizeof( BlobMaterial ) );
	out.write( (const char*)b.textures.data(), b.textures.size() * sizeof( BlobTexture ) );
	out.write( (const char*)b.texels.data(), b.texels.size() * 4 );
	if (!out) { printf( "error: write failed\n" ); return false; }
	return true;
}

// The reader of LoadBlob in examples/tiny_bvh_viewer.cpp, with a size check.
static bool ReadBlob( const char* file, Blob& b )
{
	std::ifstream s( file, std::ios::binary | std::ios::ate );
	if (!s) { printf( "error: cannot open %s\n", file ); return false; }
	const size_t fileSize = (size_t)s.tellg();
	s.seekg( 0 );
	BlobHeader h;
	if (!s.read( (char*)&h, sizeof( h ) ) || h.magic != BLOB_MAGIC || h.version != BLOB_VERSION) { printf( "error: not a TBLB v1 blob\n" ); return false; }
	const size_t expect = sizeof( h ) + (size_t)h.triCount * 72 + h.materialCount * sizeof( BlobMaterial ) + h.textureCount * sizeof( BlobTexture ) + (size_t)h.texelCount * 4;
	if (expect != fileSize) { printf( "error: size %zu, header implies %zu\n", fileSize, expect ); return false; }
	b.verts.resize( (size_t)h.triCount * 12 ), b.uvs.resize( (size_t)h.triCount * 6 );
	b.materials.resize( h.materialCount ), b.textures.resize( h.textureCount ), b.texels.resize( h.texelCount );
	s.read( (char*)b.verts.data(), b.verts.size() * 4 );
	s.read( (char*)b.uvs.data(), b.uvs.size() * 4 );
	s.read( (char*)b.materials.data(), b.materials.size() * sizeof( BlobMaterial ) );
	s.read( (char*)b.textures.data(), b.textures.size() * sizeof( BlobTexture ) );
	s.read( (char*)b.texels.data(), b.texels.size() * 4 );
	return (bool)s;
}

static void Bounds( const Blob& b, float mn[3], float mx[3] )
{
	for (int a = 0; a < 3; a++) mn[a] = 1e30f, mx[a] = -1e30f;
	for (size_t i = 0; i < b.verts.size(); i += 4) for (int a = 0; a < 3; a++)
		mn[a] = tinybvh::tinybvh_min( mn[a], b.verts[i + a] ), mx[a] = tinybvh::tinybvh_max( mx[a], b.verts[i + a] );
}

// Independent checks against the glTF: triangle count from the raw index accessors, world box
// from accessor min / max through the node chain, texels against stb's own decode of the image
// file box-filtered by direct block sums, and a bit-exact compare with a fresh conversion.
static int Check( const char* blobFile, const char* gltfFile, uint32_t maxTex )
{
	Blob b;
	if (!ReadBlob( blobFile, b )) return 1;
	printf( "blob: %u triangles, %zu materials, %zu textures, %zu texels\n", b.TriCount(), b.materials.size(), b.textures.size(), b.texels.size() );
	tinygltf::Model model;
	if (!LoadGLTF( gltfFile, model )) return 1;
	int fails = 0;
	auto verdict = [&]( const char* what, bool ok ) { printf( "%-48s %s\n", what, ok ? "ok" : "FAIL" ); fails += ok ? 0 : 1; };
	// triangle count: every triangle-list primitive instance, indices / 3
	size_t tris = 0;
	std::vector<double> boxMin( 3, 1e300 ), boxMax( 3, -1e300 );
	struct Walk { const tinygltf::Model& m; size_t& tris; std::vector<double>& mn; std::vector<double>& mx;
		void Go( int ni, const Mat4 parent ) {
			Mat4 l, w; NodeMatrix( m.nodes[ni], l ), MatMul( parent, l, w );
			if (m.nodes[ni].mesh >= 0) for (const tinygltf::Primitive& p : m.meshes[m.nodes[ni].mesh].primitives)
			{
				tris += (p.indices >= 0 ? m.accessors[p.indices].count : m.accessors[p.attributes.at( "POSITION" )].count) / 3;
				const tinygltf::Accessor& a = m.accessors[p.attributes.at( "POSITION" )];
				for (int k = 0; k < 8; k++)
				{
					const double v[3] = { (k & 1 ? a.maxValues : a.minValues)[0], (k & 2 ? a.maxValues : a.minValues)[1], (k & 4 ? a.maxValues : a.minValues)[2] };
					for (int r = 0; r < 3; r++)
					{
						const double t = w[r] * v[0] + w[4 + r] * v[1] + w[8 + r] * v[2] + w[12 + r];
						mn[r] = t < mn[r] ? t : mn[r], mx[r] = t > mx[r] ? t : mx[r];
					}
				}
			}
			for (int c : m.nodes[ni].children) Go( c, w );
		} };
	static const Mat4 I = { 1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1 };
	Walk walk = { model, tris, boxMin, boxMax };
	for (int r : model.scenes[model.defaultScene >= 0 ? model.defaultScene : 0].nodes) walk.Go( r, I );
	char line[160];
	snprintf( line, sizeof( line ), "triangle count %u == index count / 3 (%zu)", b.TriCount(), tris );
	verdict( line, tris == b.TriCount() );
	// world box: the accessor box corners are an upper bound for a rotated mesh; with axis-aligned
	// rotations, as here, they are exact.
	float mn[3], mx[3];
	Bounds( b, mn, mx );
	double dev = 0;
	for (int a = 0; a < 3; a++) dev = std::max( dev, std::max( fabs( mn[a] - boxMin[a] ), fabs( mx[a] - boxMax[a] ) ) );
	printf( "world box (%.3f %.3f %.3f) - (%.3f %.3f %.3f)\n", mn[0], mn[1], mn[2], mx[0], mx[1], mx[2] );
	snprintf( line, sizeof( line ), "world box vs accessor min/max (dev %.2g)", dev );
	verdict( line, dev < 1e-4 );
	// texels against stb's decode of each image file, box-filtered by block sums
	std::vector<int> texImages; // blob texture t comes from the t-th distinct base color image, in material order
	for (const tinygltf::Material& g : model.materials)
	{
		const int ti = g.pbrMetallicRoughness.baseColorTexture.index;
		if (ti < 0 || model.textures[ti].source < 0) continue;
		const int src = model.textures[ti].source;
		if (std::find( texImages.begin(), texImages.end(), src ) == texImages.end()) texImages.push_back( src );
	}
	for (size_t t = 0; t < b.textures.size(); t++)
	{
		const tinygltf::Image* img = t < texImages.size() ? &model.images[texImages[t]] : 0;
		if (!img || img->uri.empty()) { printf( "texture %zu: no image file to compare with\n", t ); continue; }
		const std::string dir = std::string( gltfFile ).substr( 0, std::string( gltfFile ).find_last_of( "/\\" ) + 1 );
		int w, h, c;
		unsigned char* px = stbi_load( (dir + img->uri).c_str(), &w, &h, &c, 4 );
		if (!px) { printf( "texture %zu: stb cannot decode %s\n", t, img->uri.c_str() ); fails++; continue; }
		const BlobTexture& bt = b.textures[t];
		const uint32_t fx = (uint32_t)w / bt.width, fy = (uint32_t)h / bt.height;
		bool ok = fx * bt.width == (uint32_t)w && fy * bt.height == (uint32_t)h;
		uint32_t seed = 0x2468ace1, worst = 0;
		for (int k = 0; k < 64 && ok; k++)
		{
			seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5;
			const uint32_t x = seed % bt.width, y = (seed >> 12) % bt.height;
			const uint32_t got = b.texels[bt.firstTexel + x + y * bt.width];
			for (int ch = 0; ch < 4; ch++)
			{
				double sum = 0;
				for (uint32_t v = 0; v < fy; v++) for (uint32_t u = 0; u < fx; u++) sum += px[((y * fy + v) * w + x * fx + u) * 4 + ch];
				const int want = (int)(sum / (fx * fy) + 0.5), have = (int)((got >> (ch == 3 ? 24 : 16 - ch * 8)) & 255);
				worst = std::max( worst, (uint32_t)abs( want - have ) );
			}
		}
		stbi_image_free( px );
		snprintf( line, sizeof( line ), "texture %zu %ux%u vs stb decode /%u (max dev %u)", t, bt.width, bt.height, fx, worst );
		verdict( line, ok && worst <= (fx > 1 ? 2u : 0u) ); // repeated 2x2 rounding vs one block mean
	}
	// UV orientation: the stored v must be 1 - v of the glTF corner; compare with a fresh conversion
	Blob fresh;
	Converter conv( model, fresh, maxTex );
	if (!conv.Run()) { printf( "error: %s\n", conv.err.c_str() ); return 1; }
	verdict( "verts bit-identical to a fresh conversion", fresh.verts.size() == b.verts.size() && !memcmp( fresh.verts.data(), b.verts.data(), b.verts.size() * 4 ) );
	verdict( "uvs bit-identical to a fresh conversion", fresh.uvs.size() == b.uvs.size() && !memcmp( fresh.uvs.data(), b.uvs.data(), b.uvs.size() * 4 ) );
	verdict( "texels identical to a fresh conversion", fresh.texels == b.texels );
	{ // first corner of the first primitive, read raw: v stored as 1 - v
		const tinygltf::Primitive* p0 = 0;
		std::vector<int> stack( model.scenes[0].nodes.begin(), model.scenes[0].nodes.end() );
		while (!stack.empty() && !p0) { const int n = stack.front(); stack.erase( stack.begin() );
			if (model.nodes[n].mesh >= 0) p0 = &model.meshes[model.nodes[n].mesh].primitives[0];
			stack.insert( stack.begin(), model.nodes[n].children.begin(), model.nodes[n].children.end() ); }
		if (p0 && p0->attributes.count( "TEXCOORD_0" ) && p0->indices >= 0)
		{
			AccessorReader ix, uv; std::string e;
			ix.Init( model, p0->indices, e ), uv.Init( model, p0->attributes.at( "TEXCOORD_0" ), e );
			const size_t v0 = (size_t)ix.Get( 0, 0 );
			snprintf( line, sizeof( line ), "first corner uv (%.6f, %.6f) = glTF (u, 1 - v)", b.uvs[0], b.uvs[1] );
			verdict( line, b.uvs[0] == (float)uv.Get( v0, 0 ) && b.uvs[1] == (float)(1 - uv.Get( v0, 1 )) );
		}
	}
	printf( fails ? "check FAILED (%d)\n" : "check passed\n", fails );
	return fails ? 1 : 0;
}

static bool WriteBMP( const char* file, const std::vector<uint32_t>& px, int w, int h )
{
	std::ofstream o( file, std::ios::binary );
	if (!o) return false;
	const int row = (w * 3 + 3) & ~3;
	const uint32_t size = 54 + row * h;
	unsigned char hdr[54] = { 'B', 'M' };
	auto put32 = [&]( int at, uint32_t v ) { for (int i = 0; i < 4; i++) hdr[at + i] = (unsigned char)(v >> (8 * i)); };
	put32( 2, size ), put32( 10, 54 ), put32( 14, 40 ), put32( 18, (uint32_t)w ), put32( 22, (uint32_t)h );
	hdr[26] = 1, hdr[28] = 24, put32( 34, row * h );
	o.write( (const char*)hdr, 54 );
	std::vector<unsigned char> line( row, 0 );
	for (int y = h - 1; y >= 0; y--) // bottom-up
	{
		for (int x = 0; x < w; x++) { const uint32_t c = px[x + y * w]; line[x * 3] = c & 255, line[x * 3 + 1] = (c >> 8) & 255, line[x * 3 + 2] = (c >> 16) & 255; }
		o.write( (const char*)line.data(), row );
	}
	return (bool)o;
}

// Headless preview: primary rays from above the scene, textured as the viewer samples
// (nearest texel, v = 0 at the bottom), face normal lighting from a fixed sun.
static int Render( const char* blobFile, const char* bmpFile )
{
	using namespace tinybvh;
	Blob b;
	if (!ReadBlob( blobFile, b )) return 1;
	const uint32_t n = b.TriCount();
	BVH bvh;
	const auto t0 = std::chrono::steady_clock::now();
	bvh.Build( (bvhvec4*)b.verts.data(), n );
	printf( "BVH over %u triangles in %.0f ms\n", n, std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - t0 ).count() );
	float mn[3], mx[3];
	Bounds( b, mn, mx );
	const bvhvec3 lo( mn[0], mn[1], mn[2] ), hi( mx[0], mx[1], mx[2] ), c = (lo + hi) * 0.5f, ext = hi - lo;
	const float r = tinybvh_max( ext.x, ext.z );
	const bvhvec3 eye = c + bvhvec3( 0.55f * r, 0.45f * r, 0.75f * r ), target = c - bvhvec3( 0, 0.1f * ext.y, 0 );
	const bvhvec3 fwd = tinybvh_normalize( target - eye ), right = tinybvh_normalize( tinybvh_cross( fwd, bvhvec3( 0, 1, 0 ) ) ), up = tinybvh_cross( right, fwd );
	const bvhvec3 sun = tinybvh_normalize( bvhvec3( 0.4f, 1, 0.3f ) );
	const int W = 1280, H = 720;
	std::vector<uint32_t> img( (size_t)W * H );
	size_t hits = 0, backfacing = 0;
	for (int y = 0; y < H; y++) for (int x = 0; x < W; x++)
	{
		const float u = (x + 0.5f) / W * 2 - 1, v = 1 - (y + 0.5f) / H * 2;
		Ray ray( eye, tinybvh_normalize( fwd + 0.9f * u * right + 0.9f * v * (float)H / W * up ) );
		bvh.Intersect( ray );
		uint32_t out = 0xff6890c0; // sky
		if (ray.hit.t < BVH_FAR)
		{
			hits++;
			const uint32_t prim = ray.hit.prim;
			const float* V = b.verts.data() + (size_t)prim * 12;
			const bvhvec3 p0( V[0], V[1], V[2] ), p1( V[4], V[5], V[6] ), p2( V[8], V[9], V[10] );
			bvhvec3 N = tinybvh_normalize( tinybvh_cross( p1 - p0, p2 - p0 ) );
			if (tinybvh_dot( N, ray.D ) > 0) N = N * -1.0f, backfacing++; // double sided
			uint32_t mi; memcpy( &mi, &V[3], 4 );
			const BlobMaterial& mat = b.materials[mi];
			float col[3] = { ((mat.color >> 16) & 255) / 255.0f, ((mat.color >> 8) & 255) / 255.0f, (mat.color & 255) / 255.0f };
			if (mat.texture >= 0)
			{
				const float* T = b.uvs.data() + (size_t)prim * 6, hu = ray.hit.u, hv = ray.hit.v, h0 = 1 - hu - hv;
				const float tu = h0 * T[0] + hu * T[2] + hv * T[4], tv = h0 * T[1] + hu * T[3] + hv * T[5];
				const BlobTexture& tex = b.textures[mat.texture];
				const float fu = tu - floorf( tu ), fv = tv - floorf( tv );
				const uint32_t tx = tinybvh_min( (uint32_t)(fu * tex.width), tex.width - 1 );
				const uint32_t ty = tinybvh_min( (uint32_t)((1 - fv) * tex.height), tex.height - 1 ); // as the viewer
				const uint32_t texel = b.texels[tex.firstTexel + tx + ty * tex.width];
				col[0] *= ((texel >> 16) & 255) / 255.0f, col[1] *= ((texel >> 8) & 255) / 255.0f, col[2] *= (texel & 255) / 255.0f;
			}
			const float light = 0.35f + 0.65f * tinybvh_max( 0.0f, tinybvh_dot( N, sun ) );
			auto q = [&]( float f ) { return (uint32_t)tinybvh_min( 255.0f, sqrtf( f * light ) * 255.0f ); }; // rough gamma
			out = 0xff000000 | (q( col[0] ) << 16) | (q( col[1] ) << 8) | q( col[2] );
		}
		img[x + y * W] = out;
	}
	printf( "%zu of %d pixels hit, %zu of them on back faces\n", hits, W * H, backfacing );
	if (!WriteBMP( bmpFile, img, W, H )) { printf( "error: cannot write %s\n", bmpFile ); return 1; }
	printf( "wrote %s (%dx%d)\n", bmpFile, W, H );
	return 0;
}

int main( int argc, char** argv )
{
	uint32_t maxTex = 0;
	std::vector<const char*> pos;
	for (int i = 1; i < argc; i++)
	{
		if (!strcmp( argv[i], "--maxtex" ) && i + 1 < argc) maxTex = (uint32_t)atoi( argv[++i] );
		else pos.push_back( argv[i] );
	}
	if (pos.size() == 3 && !strcmp( pos[0], "--check" )) return Check( pos[1], pos[2], maxTex );
	if (pos.size() == 3 && !strcmp( pos[0], "--render" )) return Render( pos[1], pos[2] );
	if (pos.size() != 2)
	{
		printf( "usage: gltf2blob input.gltf output.blob [--maxtex N]\n       gltf2blob --check file.blob input.gltf [--maxtex N]\n       gltf2blob --render file.blob out.bmp\n" );
		return 1;
	}
	const auto t0 = std::chrono::steady_clock::now();
	Blob blob;
	if (!Convert( pos[0], maxTex, blob ) || !WriteBlob( pos[1], blob )) return 1;
	const double ms = std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - t0 ).count();
	printf( "%u triangles, %zu materials, %zu textures, %zu texels; %.1f MB in %.0f ms\n", blob.TriCount(), blob.materials.size(), blob.textures.size(),
		blob.texels.size(), (sizeof( BlobHeader ) + blob.verts.size() * 4 + blob.uvs.size() * 4 + blob.materials.size() * 16 + blob.textures.size() * 16 + blob.texels.size() * 4) / 1e6, ms );
	return 0;
}
