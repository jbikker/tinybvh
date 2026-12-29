// Landscape demo, on the GPU with OpenCL: a camera moves through a meadow with trees and a pond. 100 meshes with 17 million
// triangles make 30,000 plants, which is 4 billion triangles. Leaves and grass have holes in their textures, so each hit gets
// an alpha test: the filter hook of kernels/tlas.cl. On AMD GPUs of the RDNA4 family, the GPU's own hardware finds the hits.
// What makes it fast: small plants in the distance are three flat cards, and the light of the sky and a map of the sun's shadows
// are computed once, at the start. Two samples per pixel, and a short blend with the previous pictures against the noise.
// The spacebar pauses: the camera stops, and the picture gets better with every frame. Press it again to go on.
// Kernel code: demo_landscape_gpu.cl. Needs 3 GB of memory on the GPU, and 5 GB of normal memory while it starts.
// The scene is not in the repository. Download gltf_research_scenes_landscape.zip (447 MB) from
//   https://github.com/ErfanMo77/gltf-research-scenes/releases/tag/v1.4.0
// and unpack it in testdata, so that testdata/landscape/gltf/landscape_extended.gltf exists. Build using:
// Windows: cl /O2 /EHsc /bigobj /std:c++17 /arch:AVX2 /I. /I.. /I../external/OpenCL/inc demo_landscape_gpu.cpp user32.lib gdi32.lib ../external/OpenCL/lib/OpenCL.lib
// Linux:   g++ -O2 -std=c++17 -mavx2 -mfma -pthread -I. -I.. demo_landscape_gpu.cpp -o demo_landscape_gpu -lX11 -lOpenCL
//          (needs your distribution's OpenCL headers and library)
// Scene: "Landscape" by Jan-Walter Schliep, Burak Kahraman and Timm Dapper of Laubwerk, www.laubwerk.com (CC BY 4.0), from
// the PBRT scenes, converted to glTF by gltf-research-scenes. Sky: "Qwantani (Pure Sky)" by Greg Zaal and Jarod Guest,
// polyhaven.com (CC0).

#define FENSTER_APP_IMPLEMENTATION // fenster opens the window and calls Init, Tick and Shutdown.
#define SCRWIDTH 1600
#define SCRHEIGHT 900
#include "external/fenster.h" // Header-only, cross-platform graphics.
#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"
#ifdef _WIN32 // On Windows the picture stays on the GPU: OpenCL writes it to a texture of OpenGL, which shows it.
#include <GL/gl.h>
#pragma comment( lib, "opengl32.lib" )
#define TINY_OCL_GLINTEROP
struct GLFWwindow; // tinyocl gets its OpenGL context from the GLFW library; this demo makes its own
GLFWwindow* GetGLFWWindow() { return 0; }
static HGLRC glfwGetWGLContext( GLFWwindow* ) { return wglGetCurrentContext(); }
extern "C" { __declspec(dllexport) DWORD NvOptimusEnablement = 1, AmdPowerXpressRequestHighPerformance = 1; } // of two GPUs, use the fast one
#endif
#define TINY_OCL_IMPLEMENTATION // The same for tinyocl, the small OpenCL wrapper that comes with TinyBVH.
#include "tiny_ocl.h"
#define STB_IMAGE_IMPLEMENTATION // stb_image loads the images.
#include "external/stb_image.h"
#include "external/json.hpp" // reads the glTF file
#include <array> // array
#include <cmath> // powf, tanf
#include <cstdio> // printf
#include <cstdlib> // exit
#include <cstring> // memcpy
#include <fstream> // ifstream
#include <map> // map
#include <string> // string
#include <vector> // vector

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.
using nlohmann::json;

static std::string folder = "testdata/landscape/gltf/";
static json gltf;
static std::vector<char> binary; // the glTF file's data
static BVHContext threads;

static std::string Find( const std::string& file ) // in ./, ../ or ../../
{
	for (const char* p : { "", "../", "../../" }) if (std::ifstream( p + file )) return p + file;
	printf( "%s: not found\n", file.c_str() );
	if (file.find( folder ) == 0) printf( "The scene is a download of 447 MB: gltf_research_scenes_landscape.zip, from\n"
		"https://github.com/ErfanMo77/gltf-research-scenes/releases/tag/v1.4.0\nUnpack it in testdata.\n" );
	exit( 1 );
}
template <class T> static const T* Data( const int accessor )
{
	const json& a = gltf["accessors"][accessor], & view = gltf["bufferViews"][a["bufferView"].get<int>()];
	return (const T*)(binary.data() + view.value( "byteOffset", (size_t)0 ) + a.value( "byteOffset", (size_t)0 ));
}

// What the GPU needs, in the structs of the kernel files.
struct Material { uint32_t firstTexel, size, firstAlpha; float coat; }; // coat: the roughness of a clear coat; 0: none
struct Triangle { uint32_t uv[3], normal[3], material, unused; };
struct Instance { bvhvec4 rows[3]; uint32_t blas, mask, index, firstTriangle; }; // struct Instance in kernels/common.cl
struct BLASDesc { uint32_t type, nodes, tris, more[5]; }; // struct BLASDesc there; offsets in blocks of 16 bytes
static const uint32_t MATERIALS = 256, ALPHA = 1u << 31, LEAF = 1u << 30, WATER = 1u << 29, CARD = 1u << 28;
static std::vector<uint32_t> data; // the materials, the triangles, and one bit per texel for the alpha tests
static std::vector<uint32_t> texels;
static std::vector<uint32_t> flags; // per material
static std::vector<bvhvec4> nodes, tris, sky;
static std::vector<BLASDesc> blasses;
static std::vector<Instance> records;
struct Plant { bvhvec3 lo; float texel; bvhvec3 hi; uint32_t unused, blas[2], first[2]; }; // per record; texel: the size of a card's; [1]: the cards
static std::vector<Plant> plants;
static BVH_GPU tlas;
static bool hardware = false; // hardware: use the ray tracing hardware of RDNA4
static int skyWidth, skyHeight;

static void LoadMaterials()
{
	struct Image { int w, h; stbi_uc* pixels; };
	std::vector<Image> images( gltf["images"].size() );
	tinybvh_parallel_for( threads, (uint32_t)images.size(), [&]( uint32_t i )
	{
		const json& view = gltf["bufferViews"][gltf["images"][i]["bufferView"].get<int>()];
		const stbi_uc* file = (stbi_uc*)binary.data() + view.value( "byteOffset", (size_t)0 );
		int n;
		images[i].pixels = stbi_load_from_memory( file, view["byteLength"], &images[i].w, &images[i].h, &n, 4 );
	} );
	for (const json& m : gltf["materials"])
	{
		const json& pbr = m["pbrMetallicRoughness"], extensions = m.value( "extensions", json::object() );
		const bool alpha = m.value( "alphaMode", "OPAQUE" ) == "MASK";
		Material material = { (uint32_t)texels.size(), 0x10001, 0, 0 };
		if (extensions.contains( "KHR_materials_clearcoat" ))
			material.coat = tinybvh_max( 0.2f, extensions["KHR_materials_clearcoat"].value( "clearcoatRoughnessFactor", 0.0f ) );
		const std::vector<float> color = pbr.value( "baseColorFactor", std::vector<float>( 4, 1.0f ) );
		uint32_t scale[3]; // the colour, 0..255 like the texels
		for (int i = 0; i < 3; i++) scale[i] = (uint32_t)(255 * powf( color[i], 1 / 2.2f ) + 0.5f);
		for (uint32_t& s : scale) s *= m["name"] == "diffuse_119" ? 4 : m["name"] == "coateddiffuse_135" ? 2 : 1; // the soil and the path: almost black
		if (pbr.contains( "baseColorTexture" ))
		{
			const Image& image = images[gltf["textures"][pbr["baseColorTexture"]["index"].get<int>()]["source"].get<int>()];
			const int count = image.w * image.h;
			for (int i = 0; i < count; i++)
			{
				const stbi_uc* p = image.pixels + i * 4;
				uint32_t texel = 0;
				for (int j = 0; j < 3; j++) texel += tinybvh_min( p[j] * scale[j] / 255, 255u ) << (8 * j);
				texels.push_back( texel );
			}
			material.size = image.w + (image.h << 16);
			if (alpha)
			{
				material.firstAlpha = (uint32_t)data.size(); // the triangles still have to go in front of it
				data.resize( data.size() + (count + 31) / 32 );
				for (int i = 0; i < count; i++) if (image.pixels[i * 4 + 3] >= 128) data[material.firstAlpha + i / 32] |= 1u << (i & 31);
			}
		}
		else texels.push_back( scale[0] + (scale[1] << 8) + (scale[2] << 16) ); // one texel with the colour
		memcpy( &data[flags.size() * 4], &material, sizeof( Material ) );
		flags.push_back( (uint32_t)flags.size() + (alpha ? ALPHA : 0) + (extensions.contains( "KHR_materials_diffuse_transmission" ) ? LEAF : 0) +
			(extensions.contains( "KHR_materials_transmission" ) ? WATER : 0) );
	}
	for (Image& image : images) stbi_image_free( image.pixels );
}

static uint32_t PackHalf( const float f ) // to 16 bits
{
	const uint32_t bits = tinybvh_bitcast<uint32_t>( f ) + 0x1000, size = bits & 0x7fffffff;
	return ((bits >> 16) & 0x8000) + (size < 0x38800000 ? 0 : (size - 0x38000000) >> 13);
}
static uint32_t PackNormal( const float* n ) // on an octahedron, folded open
{
	const float s = 1 / (fabsf( n[0] ) + fabsf( n[1] ) + fabsf( n[2] ));
	float x = n[0] * s, y = n[1] * s;
	if (n[2] < 0) { const float a = x; x = (1 - fabsf( y )) * (a >= 0 ? 1 : -1), y = (1 - fabsf( a )) * (y >= 0 ? 1 : -1); }
	return (uint32_t)((x * 0.5f + 0.5f) * 65535) + ((uint32_t)((y * 0.5f + 0.5f) * 65535) << 16);
}

static uint32_t Append( std::vector<bvhvec4>& pool, const void* blocks, const size_t count ) // returns the first block
{
	pool.resize( (pool.size() + 7) & ~(size_t)7, bvhvec4( 0 ) ); // the hardware wants multiples of 128 bytes
	const size_t first = pool.size();
	pool.insert( pool.end(), (const bvhvec4*)blocks, (const bvhvec4*)blocks + count );
	return (uint32_t)first;
}

// Boxes around the 64 largest parts of a mesh. The box around an instance is around these, after its rotation: much smaller
// than the rotated box of the whole mesh. A ray then enters fewer instances.
struct Box { bvhvec3 lo, hi; };
static std::vector<Box> Parts( const BVH& bvh )
{
	std::vector<uint32_t> list( 1, 0 );
	while (list.size() < 64)
	{
		size_t best = 0;
		float area = 0;
		for (size_t i = 0; i < list.size(); i++)
		{
			const BVH::BVHNode& n = bvh.bvhNode[list[i]];
			if (!n.isLeaf() && n.SurfaceArea() > area) area = n.SurfaceArea(), best = i;
		}
		if (area == 0) break; // only leaves
		const uint32_t child = bvh.bvhNode[list[best]].leftFirst;
		list[best] = child, list.push_back( child + 1 );
	}
	std::vector<Box> boxes;
	for (uint32_t i : list) boxes.push_back( { bvh.bvhNode[i].aabbMin, bvh.bvhNode[i].aabbMax } );
	return boxes;
}

struct Mesh { uint32_t blas, firstTriangle, cardBlas, cardTriangle; bvhvec3 size; int resolution; }; // resolution: 0 without cards
struct Corner { bvhvec3 P, N; float u, v; };
static std::vector<Mesh> meshes;
static std::vector<std::vector<Box>> parts; // per BLAS

static uint32_t AddBLAS( const std::vector<bvhvec4>& corners )
{
	BLASDesc d = {};
	BVH bvh;
	bvh.BuildHQ( corners.data(), (uint32_t)corners.size() / 3 );
	parts.push_back( Parts( bvh ) );
	if (hardware)
	{
		CWBVH8_AMD_HW b;
		b.BuildHQ( corners.data(), (uint32_t)corners.size() / 3 );
		d.type = 3, d.nodes = Append( nodes, b.bvh8Data, b.usedBlocks ); // 3: a CWBVH8_AMD_HW; its nodes hold the triangles
	}
	else
	{
		BVH_GPU b;
		bvh.Optimize( 25 ); // 4 seconds in all; the rays are 7% faster
		b.ConvertFrom( bvh );
		d.type = 0, d.nodes = Append( nodes, b.bvhNode, b.usedNodes * 4 ); // 0: a BVH_GPU
		d.tris = Append( tris, b.orderedVerts.data, b.orderedVerts.count );
	}
	blasses.push_back( d );
	return (uint32_t)blasses.size() - 1;
}

// A plant in the distance is three crossed cards, one per axis, with a picture of the plant: each triangle is drawn on the
// card that it faces most, and the surface nearest to the card stays. After the colours of a card come its normals.
static void AddCards( Mesh& mesh, const std::vector<Corner>& c, const Triangle* source, Triangle* card )
{
	bvhvec3 lo( BVH_FAR ), hi( -BVH_FAR );
	for (const Corner& k : c) lo = tinybvh_min( lo, k.P ), hi = tinybvh_max( hi, k.P );
	mesh.size = hi - lo;
	const float longest = tinybvh_max( mesh.size.x, tinybvh_max( mesh.size.y, mesh.size.z ) );
	bool alpha = false;
	for (size_t i = 0; i < c.size() / 3; i++) alpha |= (source[i].material & ALPHA) != 0;
	if (!alpha || longest > 400 || c.size() < 15000) return;
	const int R = mesh.resolution = longest > 60 ? 256 : 128;
	std::vector<bvhvec4> corners;
	for (int a = 0; a < 3; a++)
	{
		const int x = (a + 1) % 3, y = (a + 2) % 3;
		// the card goes through the average place of what it shows, so that low leaves stay low
		float sum = 0, total = 0;
		for (size_t t = 0; t < c.size(); t += 3)
		{
			const bvhvec3 n = tinybvh_cross( c[t + 1].P - c[t].P, c[t + 2].P - c[t].P );
			const float area = fabsf( n[a] );
			if (area >= fabsf( n[x] ) && area >= fabsf( n[y] )) sum += area * (c[t].P[a] + c[t + 1].P[a] + c[t + 2].P[a]) / 3, total += area;
		}
		const float middle = total > 0 ? sum / total : 0.5f * (lo[a] + hi[a]);
		Material m = { (uint32_t)texels.size(), (uint32_t)(R + (R << 16)), (uint32_t)data.size(), 0 };
		texels.resize( texels.size() + R * R * 2 ), data.resize( data.size() + R * R / 32 ); // within what LoadMeshes reserved
		std::vector<float> nearest( R * R, BVH_FAR );
		for (size_t t = 0; t < c.size() / 3; t++)
		{
			const Corner* v = &c[t * 3];
			const bvhvec3 n = tinybvh_cross( v[1].P - v[0].P, v[2].P - v[0].P );
			if (fabsf( n[a] ) < fabsf( n[x] ) || fabsf( n[a] ) < fabsf( n[y] )) continue;
			float px[3], py[3];
			for (int k = 0; k < 3; k++) px[k] = (v[k].P[x] - lo[x]) / mesh.size[x] * R - 0.5f, py[k] = (v[k].P[y] - lo[y]) / mesh.size[y] * R - 0.5f;
			const float area = (px[1] - px[0]) * (py[2] - py[0]) - (px[2] - px[0]) * (py[1] - py[0]);
			if (area == 0) continue;
			const Material& from = ((Material*)data.data())[source[t].material & 255];
			const int w = from.size & 0xffff, h = from.size >> 16;
			const int x0 = tinybvh_max( 0, (int)ceilf( tinybvh_min( px[0], tinybvh_min( px[1], px[2] ) ) ) ), x1 = tinybvh_min( R - 1, (int)floorf( tinybvh_max( px[0], tinybvh_max( px[1], px[2] ) ) ) );
			const int y0 = tinybvh_max( 0, (int)ceilf( tinybvh_min( py[0], tinybvh_min( py[1], py[2] ) ) ) ), y1 = tinybvh_min( R - 1, (int)floorf( tinybvh_max( py[0], tinybvh_max( py[1], py[2] ) ) ) );
			for (int j = y0; j <= y1; j++) for (int i = x0; i <= x1; i++)
			{
				const float b1 = ((i - px[0]) * (py[2] - py[0]) - (px[2] - px[0]) * (j - py[0])) / area, b2 = ((px[1] - px[0]) * (j - py[0]) - (i - px[0]) * (py[1] - py[0])) / area, b0 = 1 - b1 - b2;
				if (b1 < 0 || b2 < 0 || b0 < 0) continue;
				const float distance = fabsf( b0 * v[0].P[a] + b1 * v[1].P[a] + b2 * v[2].P[a] - middle );
				if (distance >= nearest[i + j * R]) continue;
				const float tu = b0 * v[0].u + b1 * v[1].u + b2 * v[2].u, tv = b0 * v[0].v + b1 * v[1].v + b2 * v[2].v;
				const int texel = tinybvh_min( w - 1, (int)((tu - floorf( tu )) * w) ) + tinybvh_min( h - 1, (int)((tv - floorf( tv )) * h) ) * w;
				if ((source[t].material & ALPHA) && !(data[from.firstAlpha + texel / 32] >> (texel & 31) & 1)) continue;
				const bvhvec3 N = b0 * v[0].N + b1 * v[1].N + b2 * v[2].N;
				nearest[i + j * R] = distance;
				texels[m.firstTexel + i + j * R] = texels[from.firstTexel + texel] + (source[t].material & LEAF ? 1u << 24 : 0) + ((uint32_t)(from.coat * 127) << 25);
				texels[m.firstTexel + R * R + i + j * R] = PackNormal( &N.x );
				data[m.firstAlpha + (i + j * R) / 32] |= 1u << (i & 31);
			}
		}
		memcpy( &data[flags.size() * 4], &m, sizeof( Material ) );
		flags.push_back( (uint32_t)flags.size() + ALPHA + CARD );
		for (int k : { 0, 1, 2, 0, 2, 3 })
		{
			const bool right = k == 1 || k == 2, top = k > 1;
			bvhvec4 p( 0 );
			p[a] = middle, p[x] = right ? hi[x] : lo[x], p[y] = top ? hi[y] : lo[y];
			Triangle& t = card[corners.size() / 3];
			t.uv[corners.size() % 3] = PackHalf( right ? 1.0f : 0 ) + (PackHalf( top ? 1.0f : 0 ) << 16), t.material = flags.back();
			corners.push_back( p );
		}
	}
	mesh.cardBlas = AddBLAS( corners );
}

// A leaf is often smaller than its triangle; the rest is hole. This moves the edges of the triangle inwards, until they touch the
// leaf. A ray that hits a hole has to look for the next hit, so the fewer holes it meets, the better.
static void Shrink( Corner* c, const uint32_t material )
{
	static std::map<std::array<float, 7>, bvhvec3> known; // millions of triangles show the same few thousand parts of a texture
	const std::array<float, 7> part = { c[0].u, c[0].v, c[1].u, c[1].v, c[2].u, c[2].v, (float)(material & 255) };
	if (!known.count( part ))
	{
		const Material& m = ((Material*)data.data())[material & 255];
		const int w = m.size & 0xffff, h = m.size >> 16;
		float x[3], y[3];
		for (int k = 0; k < 3; k++) x[k] = c[k].u * w, y[k] = c[k].v * h;
		const float area = (x[1] - x[0]) * (y[2] - y[0]) - (x[2] - x[0]) * (y[1] - y[0]);
		bvhvec3 lo( 1 ); // for each corner, its smallest weight in the leaf
		if (area != 0) for (int j = (int)floorf( tinybvh_min( y[0], tinybvh_min( y[1], y[2] ) ) ); j <= tinybvh_max( y[0], tinybvh_max( y[1], y[2] ) ); j++)
		{
			float from = BVH_FAR, to = -BVH_FAR; // the triangle in this row of texels
			for (int k = 0; k < 3; k++)
			{
				const int n = (k + 1) % 3;
				if (y[k] >= j && y[k] <= j + 1) from = tinybvh_min( from, x[k] ), to = tinybvh_max( to, x[k] );
				for (int edge = j; edge < j + 2; edge++) if ((y[k] < edge) != (y[n] < edge))
				{
					const float at = x[k] + (x[n] - x[k]) * (edge - y[k]) / (y[n] - y[k]);
					from = tinybvh_min( from, at ), to = tinybvh_max( to, at );
				}
			}
			if (from > to) continue;
			auto hole = [&]( const int i ) { const int texel = ((i % w) + w) % w + (((j % h) + h) % h) * w; return !(data[m.firstAlpha + texel / 32] >> (texel & 31) & 1); };
			int first = (int)floorf( from ), last = (int)floorf( to );
			while (first <= last && hole( first )) first++;
			while (first < last && hole( last )) last--;
			if (first <= last) for (int k = 0; k < 4; k++) // the corners of the row's first and last texel
			{
				const float px = (float)(k & 1 ? last + 1 : first) - x[0], py = (float)(j + k / 2) - y[0];
				const float b1 = (px * (y[2] - y[0]) - (x[2] - x[0]) * py) / area, b2 = ((x[1] - x[0]) * py - px * (y[1] - y[0])) / area;
				lo = tinybvh_min( lo, bvhvec3( 1 - b1 - b2, b1, b2 ) );
			}
		}
		known[part] = lo.x == 1 ? bvhvec3( 0 ) : tinybvh_max( lo, bvhvec3( 0 ) ); // all hole: leave it as it is
	}
	const bvhvec3 lo = known[part];
	const float size = 1 - lo.x - lo.y - lo.z;
	const Corner o[3] = { c[0], c[1], c[2] };
	for (int k = 0; k < 3; k++)
	{
		c[k].P = lo.x * o[0].P + lo.y * o[1].P + lo.z * o[2].P + size * o[k].P;
		c[k].N = lo.x * o[0].N + lo.y * o[1].N + lo.z * o[2].N + size * o[k].N;
		c[k].u = lo.x * o[0].u + lo.y * o[1].u + lo.z * o[2].u + size * o[k].u;
		c[k].v = lo.x * o[0].v + lo.y * o[1].v + lo.z * o[2].v + size * o[k].v;
	}
}

static void LoadMeshes()
{
	// The size first, so that the alpha bits can move to their place behind the triangles.
	size_t count = 0;
	for (const json& mesh : gltf["meshes"]) for (const json& p : mesh["primitives"]) count += gltf["accessors"][p["indices"].get<int>()]["count"].get<size_t>() / 3;
	const size_t cards = count; // their triangles come last, six per mesh
	count += gltf["meshes"].size() * 6;
	data.reserve( data.size() + count * 8 + gltf["meshes"].size() * 6144 );
	data.insert( data.begin() + MATERIALS * 4, count * 8, 0 );
	for (size_t i = 0; i < flags.size(); i++) if (flags[i] & ALPHA) data[i * 4 + 2] += (uint32_t)count * 8;
	Triangle* tri = (Triangle*)(data.data() + MATERIALS * 4), * const all = tri;
	std::map<std::string, uint32_t> known; // some meshes only have other colours: those share a BLAS
	for (const json& mesh : gltf["meshes"])
	{
		std::string key;
		for (const json& p : mesh["primitives"]) key += p["attributes"].dump() + p["indices"].dump() + (flags[p["material"].get<int>()] & ALPHA ? p["material"].dump() : " ");
		const bool isNew = !known.count( key );
		Mesh m = { 0, (uint32_t)(tri - all), 0, (uint32_t)(cards + meshes.size() * 6), bvhvec3( 0 ), 0 };
		std::vector<bvhvec4> corners; // three per triangle, for the BVH
		std::vector<Corner> full;
		for (const json& p : mesh["primitives"])
		{
			const json& attributes = p["attributes"], & indices = gltf["accessors"][p["indices"].get<int>()];
			const float* P = Data<float>( attributes["POSITION"] ), * N = Data<float>( attributes["NORMAL"] ), * uv = Data<float>( attributes["TEXCOORD_0"] );
			const uint32_t* wide = Data<uint32_t>( p["indices"] ), material = flags[p["material"].get<int>()];
			const uint16_t* narrow = indices["componentType"] == 5123 ? (const uint16_t*)wide : 0;
			for (size_t n = indices["count"].get<size_t>() / 3, i = 0; i < n; i++, tri++)
			{
				Corner c[3];
				for (int k = 0; k < 3; k++)
				{
					const uint32_t v = narrow ? narrow[i * 3 + k] : wide[i * 3 + k];
					c[k] = { bvhvec3( P[v * 3], P[v * 3 + 1], P[v * 3 + 2] ), bvhvec3( N[v * 3], N[v * 3 + 1], N[v * 3 + 2] ), uv[v * 2], uv[v * 2 + 1] };
				}
				if (material & ALPHA) Shrink( c, material );
				for (int k = 0; k < 3; k++)
				{
					tri->uv[k] = PackHalf( c[k].u ) + (PackHalf( c[k].v ) << 16), tri->normal[k] = PackNormal( &c[k].N.x );
					corners.push_back( bvhvec4( c[k].P, 0 ) ), full.push_back( c[k] );
				}
				tri->material = material;
			}
		}
		if (isNew) known[key] = AddBLAS( corners );
		m.blas = known[key];
		AddCards( m, full, all + m.firstTriangle, all + m.cardTriangle );
		meshes.push_back( m );
	}
	printf( "%zu meshes, %.1f million triangles\n", meshes.size(), count * 1e-6f );
}

// The instances: one per node of the file, or many for a node with EXT_mesh_gpu_instancing. No node moves, so one TLAS will do.
static std::vector<BLASInstance> instances; // blasIdx: the mesh
static void AddInstance( const int mesh, const float* M ) // M: a matrix as in glTF, by column
{
	BLASInstance instance( mesh );
	for (int i = 0; i < 16; i++) instance.transform[i] = M[(i & 3) * 4 + i / 4];
	instance.InvertTransform();
	bvhvec3 lo( BVH_FAR ), hi( -BVH_FAR );
	for (const Box& b : parts[meshes[mesh].blas]) for (int i = 0; i < 8; i++)
	{
		const bvhvec3 corner( i & 1 ? b.hi.x : b.lo.x, i & 2 ? b.hi.y : b.lo.y, i & 4 ? b.hi.z : b.lo.z );
		const bvhvec3 p = tinybvh_transform_point( corner, instance.transform );
		lo = tinybvh_min( lo, p ), hi = tinybvh_max( hi, p );
	}
	instance.aabbMin = lo, instance.aabbMax = hi;
	instances.push_back( instance );
}

static void LoadInstances()
{
	for (const json& node : gltf["nodes"]) if (node.contains( "mesh" ))
	{
		if (node.value( "name", "" ) == "299_diffuse_119") continue; // the birds: they would hang still in the sky
		const std::vector<float> M = node.value( "matrix", std::vector<float>{ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 } );
		if (!node.contains( "extensions" )) { AddInstance( node["mesh"], M.data() ); continue; }
		const json& a = node["extensions"]["EXT_mesh_gpu_instancing"]["attributes"];
		const float* T = Data<float>( a["TRANSLATION"] ), * q = Data<float>( a["ROTATION"] ), * S = Data<float>( a["SCALE"] );
		for (int count = gltf["accessors"][a["TRANSLATION"].get<int>()]["count"], i = 0; i < count; i++, T += 3, q += 4, S += 3)
		{
			if (T[0] > 20 && T[0] < 208 && T[2] > 2067 && T[2] < 2357) continue; // under the jetty: these reeds would grow through its wood
			const float x = q[0], y = q[1], z = q[2], w = q[3]; // a rotation as a quaternion
			const float R[16] = {
				S[0] * (1 - 2 * (y * y + z * z)), S[0] * 2 * (x * y + z * w), S[0] * 2 * (x * z - y * w), 0,
				S[1] * 2 * (x * y - z * w), S[1] * (1 - 2 * (x * x + z * z)), S[1] * 2 * (y * z + x * w), 0,
				S[2] * 2 * (x * z + y * w), S[2] * 2 * (y * z - x * w), S[2] * (1 - 2 * (x * x + y * y)), 0, T[0], T[1], T[2], 1 };
			AddInstance( node["mesh"], R );
		}
	}
	BVH bvh;
	bvh.settings.keepSplitting = true; // one instance per leaf
	bvh.Build( []( const uint32_t i, bvhvec3& lo, bvhvec3& hi, void* ) { lo = instances[i].aabbMin, hi = instances[i].aabbMax; }, (uint32_t)instances.size() );
	bvh.Optimize( 50 );
	tlas.ConvertFrom( bvh );
	// The GPU wants the instances in the order of the TLAS leaves.
	for (uint32_t i = 0; i < bvh.idxCount; i++)
	{
		const uint32_t k = bvh.primIdx[i];
		const Mesh& mesh = meshes[instances[k].blasIdx];
		Instance r = { {}, mesh.blas, ~0u, k, mesh.firstTriangle }; // the last one is called dummy in the kernel
		memcpy( (void*)r.rows, &instances[k].invTransform[0], sizeof( r.rows ) );
		records.push_back( r );
		const float* M = &instances[k].transform[0];
		float size = 0;
		for (int a = 0; a < 3; a++) size = tinybvh_max( size, mesh.size[a] * sqrtf( M[a] * M[a] + M[a + 4] * M[a + 4] + M[a + 8] * M[a + 8] ) );
		plants.push_back( { instances[k].aabbMin, mesh.resolution ? size / mesh.resolution : BVH_FAR, instances[k].aabbMax, 0, { mesh.blas, mesh.cardBlas }, { mesh.firstTriangle, mesh.cardTriangle } } );
	}
	printf( "%zu instances\n", instances.size() );
}

static void LoadSky()
{
	const float PI = 3.14159265f;
	bvhvec4 light[6];
	int n;
	float* d = stbi_loadf( Find( folder + "landscape_environment.hdr" ).c_str(), &skyWidth, &skyHeight, &n, 3 );
	for (int i = 0; i < skyWidth * skyHeight; i++) // without the sun, which has its own ray
		sky.push_back( bvhvec4( 3 * tinybvh_min( bvhvec3( d[i * 3], d[i * 3 + 1], d[i * 3 + 2] ), bvhvec3( 5 ) ), 0 ) );
	stbi_image_free( d );
	// The light on a surface that faces +x, -x, +y, -y, +z or -z and sees the whole sky.
	for (int axis = 0; axis < 6; axis++)
	{
		bvhvec3 sum( 0 );
		float total = 0;
		for (int y = 2; y < skyHeight; y += 4) for (int x = 2; x < skyWidth; x += 4)
		{
			const float theta = (y + 0.5f) / skyHeight * PI, phi = ((x + 0.5f) / skyWidth - 0.5f) * 2 * PI;
			const float D[3] = { sinf( theta ) * cosf( phi ), cosf( theta ), sinf( theta ) * sinf( phi ) }, w = (axis & 1 ? -1 : 1) * D[axis / 2] * sinf( theta );
			if (w > 0) sum += w * (D[1] < 0 ? bvhvec3( 0 ) : bvhvec3( sky[x + y * skyWidth] )), total += w;
		}
		light[axis] = bvhvec4( sum / total, 0 );
	}
	sky.insert( sky.end(), light, light + 6 );
}

struct Camera { bvhvec3 eye; float zoom; bvhvec3 right; float exposure; bvhvec3 up; float focus; bvhvec3 back; float unused; }; // as in the kernels

// The camera's path: a loop through these points, four seconds apart. Position and focus distance in cm; the angles are in degrees, 0 is +z.
struct Key { float x, y, z, yaw, pitch, zoom, exposure, focus; };
static const Key keys[] = {
	{ 3038, 180, -3689, -23, 2, 0.40f, 1, 900 }, { 2650, 185, -2800, -20, -3, 0.42f, 1, 800 }, { 2330, 190, -1950, -35, -4, 0.45f, 1, 700 }, // along the stone path
	{ 1550, 185, -930, -40, -5, 0.45f, 1, 600 }, { 711, 180, 66, -38, -6, 0.45f, 1, 600 }, { 150, 170, 800, -10, -8, 0.45f, 1.1f, 600 },
	{ 60, 140, 1550, 3, -12, 0.45f, 1.6f, 500 }, { 130, 130, 2150, 5, -12, 0.45f, 2.1f, 500 }, // the dock
	{ 250, 150, 3000, 15, -11, 0.45f, 2.5f, 900 }, { 300, 900, 3700, 110, -49, 0.38f, 1.7f, 2000 }, { 495, 2200, 5439, 180, -33, 0.28f, 1.45f, 4000 }, // over the pond, and up
	{ -2600, 2500, 2300, 125, -42, 0.31f, 1.45f, 3700 }, { -4200, 2800, -2000, 70, -42, 0.31f, 1.45f, 4000 }, { -2300, 2600, -4400, 30, -38, 0.32f, 1.45f, 4000 },
	{ 1300, 1700, -4900, 0, -33, 0.34f, 1.35f, 3000 }, { 3038, 900, -4300, -18, -16, 0.38f, 1.2f, 2000 } }; // down between the birches
static Camera CameraAt( const float seconds )
{
	const int count = sizeof( keys ) / sizeof( Key ), i = (int)(seconds / 4);
	const float t = seconds / 4 - i;
	float k[8];
	for (int j = 0; j < 8; j++) // a Catmull-Rom curve
	{
		const float a = (&keys[(i + count - 1) % count].x)[j], b = (&keys[i % count].x)[j], c = (&keys[(i + 1) % count].x)[j], d = (&keys[(i + 2) % count].x)[j];
		k[j] = b + 0.5f * t * (c - a + t * (2 * a - 5 * b + 4 * c - d + t * (3 * (b - c) + d - a)));
	}
	const float yaw = k[3] * 0.0174533f, pitch = k[4] * 0.0174533f;
	const bvhvec3 back( -sinf( yaw ) * cosf( pitch ), -sinf( pitch ), -cosf( yaw ) * cosf( pitch ) );
	const bvhvec3 right = tinybvh_normalize( tinybvh_cross( bvhvec3( 0, 1, 0 ), back ) );
	return { bvhvec3( k[0], k[1], k[2] ), k[5], right, k[6], tinybvh_cross( back, right ), k[7], back, 0 };
}

// The GPU side.
static tinyocl::Kernel* pick = 0, * trace = 0, * resolve = 0, * show = 0, * discs = 0;
static std::vector<tinyocl::Buffer*> scene;
static tinyocl::Buffer* skyGrid = 0, * sunMap = 0, * bounce = 0, * samples = 0, * picture[2], * counts[2], * total = 0, * imageBuffer = 0, * largest = 0, * plantBuffer = 0; // this picture and the previous one
static float cardTexel = 0.5f; // a plant is drawn with cards if their texels are smaller than this many pixels
static std::string options; // for the kernels
static tinyocl::Buffer* texture = 0; // where 'show' puts the picture if it stays on the GPU; else that is imageBuffer
static int frame = 0;
static const int tiles = (SCRWIDTH + 7) / 8 * ((SCRHEIGHT + 7) / 8); // of 8 x 8 pixels
static Camera lastCamera;
static std::vector<uint32_t> image( SCRWIDTH * SCRHEIGHT );

template <class T> static void Upload( std::vector<T>& v, const uint32_t type = tinyocl::Buffer::READONLY | tinyocl::Buffer::DEVICEONLY ) // and free it here
{
	if (v.empty()) v.resize( 16 );
	const uint32_t bytes = (uint32_t)(v.size() * sizeof( T ));
	scene.push_back( new tinyocl::Buffer( bytes, v.data(), type ) );
	std::vector<T>().swap( v );
}

#ifdef _WIN32
static HWND window = 0;
static HDC windowDC = 0;
static bool InitCL() // together with OpenGL, if there is a window and one GPU does both
{
	EnumThreadWindows( GetCurrentThreadId(), []( HWND w, LPARAM ) { if (IsWindowVisible( w )) window = w; return (BOOL)!window; }, 0 );
	DisableProcessWindowsGhosting(); // or a click while the demo loads turns the window white
	PIXELFORMATDESCRIPTOR format = { sizeof( format ), 1, PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER, PFD_TYPE_RGBA, 32 };
	RECT r = { 0, 0, SCRWIDTH, SCRHEIGHT }; // one pixel of the screen for each of the picture: enlarging it, for a screen set to 125% for example, would blur it
	if (window) AdjustWindowRectEx( &r, GetWindowLong( window, GWL_STYLE ), FALSE, GetWindowLong( window, GWL_EXSTYLE ) ), SetWindowPos( window, 0, 0, 0, r.right - r.left, r.bottom - r.top, SWP_NOMOVE | SWP_NOZORDER );
	if (window) windowDC = GetDC( window ), SetPixelFormat( windowDC, ChoosePixelFormat( windowDC, &format ), &format ), wglMakeCurrent( windowDC, wglCreateContext( windowDC ) );
	cl_platform_id platforms[16];
	cl_uint count = 0;
	if (wglGetCurrentContext()) clGetPlatformIDs( 16, platforms, &count );
	for (cl_uint i = 0; i < count; i++)
	{
		const cl_context_properties properties[] = { CL_GL_CONTEXT_KHR, (cl_context_properties)wglGetCurrentContext(), CL_WGL_HDC_KHR, (cl_context_properties)windowDC,
			CL_CONTEXT_PLATFORM, (cl_context_properties)platforms[i], 0 };
		const clGetGLContextInfoKHR_fn getInfo = (clGetGLContextInfoKHR_fn)clGetExtensionFunctionAddressForPlatform( platforms[i], "clGetGLContextInfoKHR" );
		cl_device_id device = 0;
		char name[256] = {};
		if (!getInfo || getInfo( properties, CL_CURRENT_DEVICE_FOR_GL_CONTEXT_KHR, sizeof( device ), &device, 0 ) != CL_SUCCESS || !device) continue;
		clGetPlatformInfo( platforms[i], CL_PLATFORM_NAME, 255, name, 0 );
		if (!tinyocl::Kernel::InitCL( name )) return false;
		GLuint id;
		glGenTextures( 1, &id ), glBindTexture( GL_TEXTURE_2D, id ), glEnable( GL_TEXTURE_2D );
		glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR );
		glTexImage2D( GL_TEXTURE_2D, 0, GL_RGBA8, SCRWIDTH, SCRHEIGHT, 0, GL_RGBA, GL_UNSIGNED_BYTE, 0 );
		texture = new tinyocl::Buffer( id, 0, tinyocl::Buffer::TARGET );
		typedef BOOL( WINAPI* SwapInterval )(int);
		if (SwapInterval f = (SwapInterval)wglGetProcAddress( "wglSwapIntervalEXT" )) f( 0 ); // don't wait for the screen
		return true;
	}
	wglMakeCurrent( 0, 0 );
	return tinyocl::Kernel::InitCL();
}
static void Show() // the texture, in the whole window
{
	RECT r;
	GetClientRect( window, &r ), glViewport( 0, 0, r.right, r.bottom ), glBegin( GL_TRIANGLE_STRIP );
	for (int i = 0; i < 4; i++) glTexCoord2i( i & 1, i >> 1 ), glVertex2i( (i & 1) * 2 - 1, 1 - (i >> 1) * 2 );
	glEnd(), SwapBuffers( windowDC );
	ValidateRect( window, 0 ); // so fenster doesn't paint over it
}
#else
static bool InitCL() { return tinyocl::Kernel::InitCL(); }
static void Show() {}
#endif

void Init()
{
	if (!InitCL()) printf( "no OpenCL GPU found\n" ), exit( 1 );
	hardware = tinyocl::Kernel::isRDNA4;
}

static void LoadScene()
{
	std::ifstream( Find( folder + "landscape_extended.gltf" ) ) >> gltf;
	std::ifstream file( Find( folder + "landscape.bin" ), std::ios::binary | std::ios::ate );
	binary.resize( (size_t)file.tellg() );
	file.seekg( 0 ), file.read( binary.data(), binary.size() );
	data.resize( MATERIALS * 4 );
	LoadMaterials(), LoadMeshes(), LoadInstances(), LoadSky();
	std::vector<char>().swap( binary );
	std::vector<bvhvec4> top( (bvhvec4*)tlas.bvhNode, (bvhvec4*)(tlas.bvhNode + tlas.usedNodes) );
	size_t bytes = 0;
	for (size_t b : { top.size() * 16, records.size() * 64, nodes.size() * 16, tris.size() * 16, data.size() * 4, texels.size() * 4, sky.size() * 16 }) bytes += b;
	printf( "On the GPU: %.2f GB\n", bytes * 1e-9f );
	for (size_t n = records.size(), i = 0; i < n * 3; i++) records.push_back( Instance( records[i] ) ); // four sets, see the kernel 'pick'
	plantBuffer = new tinyocl::Buffer( (uint32_t)(plants.size() * sizeof( Plant )), plants.data(), tinyocl::Buffer::READONLY | tinyocl::Buffer::DEVICEONLY );
	Upload( top ), Upload( records, tinyocl::Buffer::DEVICEONLY ), Upload( blasses ), Upload( nodes ), Upload( tris ), Upload( data ), Upload( texels ), Upload( sky );
	const uint32_t pixels = SCRWIDTH * SCRHEIGHT;
	for (int i = 0; i < 2; i++) picture[i] = new tinyocl::Buffer( pixels * 16 ), counts[i] = new tinyocl::Buffer( pixels * 4 );
	samples = new tinyocl::Buffer( pixels * 16 ), total = new tinyocl::Buffer( pixels * 16 ), imageBuffer = new tinyocl::Buffer( SCRWIDTH * SCRHEIGHT * 4, image.data() ), largest = new tinyocl::Buffer( tiles * 4 );
}

static void PrepareLight() // the light that does not change, and the kernels
{
	options = std::string( "#define STACK_SIZE 64\n#define " ) + (hardware ? "BLAS_AMD_HW_CWBVH8" : "BLAS_AILALAINE") + " 1\n#define SKY_WIDTH " +
		std::to_string( skyWidth ) + "\n#define SKY_HEIGHT " + std::to_string( skyHeight ) + "\n#define WIDTH " + std::to_string( SCRWIDTH ) +
		"\n#define HEIGHT " + std::to_string( SCRHEIGHT ) + "\n#define INSTANCES " + std::to_string( plants.size() ) + (texture ? "\n#define TO_TEXTURE 1\n" : "\n");
	// In parts: Windows stops a kernel that runs for seconds.
	const std::string code = Find( "examples_new/demo_landscape_gpu.cl" );
	tinyocl::Kernel fillSky( code.c_str(), "fill_sky", options.c_str() ), fillSun( code.c_str(), "fill_sun", options.c_str() ), fillBounce( code.c_str(), "fill_bounce", options.c_str() );
	tinyocl::Buffer** s = scene.data();
	const uint32_t cells = 220 * 92 * 220, sunSize = 8192;
	skyGrid = new tinyocl::Buffer( cells ), sunMap = new tinyocl::Buffer( sunSize * sunSize * 4 ), skyGrid->Clear();
	for (int i = 0; i < 85; i++) fillSky.SetArguments( s[0], s[1], s[2], s[3], s[4], s[5], skyGrid, i ), fillSky.Run( (cells + 63) & ~63, 64 ), clFinish( tinyocl::Kernel::GetQueue() );
	for (uint32_t i = 0; i < 64; i++) fillSun.SetArguments( s[0], s[1], s[2], s[3], s[4], s[5], sunMap, i * sunSize * 128 ), fillSun.Run( sunSize * 128, 64 ), clFinish( tinyocl::Kernel::GetQueue() );
	bounce = new tinyocl::Buffer( cells / 4 * 16 ), bounce->Clear(); // an eighth of the cells, with two values
	tinyocl::Buffer* before = new tinyocl::Buffer( cells / 4 * 16 );
	for (int slices : { 30, 30, 85 }) // three bounces
	{
		std::swap( before, bounce ), bounce->Clear();
		for (int i = 0; i < slices; i++) fillBounce.SetArguments( s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7], skyGrid, sunMap, before, bounce, i ), fillBounce.Run( (cells / 4 + 63) & ~63, 64 ), clFinish( tinyocl::Kernel::GetQueue() );
	}
	delete before;
	pick = new tinyocl::Kernel( code.c_str(), "pick", options.c_str() );
	trace = new tinyocl::Kernel( code.c_str(), "trace", options.c_str() ), resolve = new tinyocl::Kernel( code.c_str(), "resolve", options.c_str() );
	discs = new tinyocl::Kernel( code.c_str(), "discs", options.c_str() ), show = new tinyocl::Kernel( code.c_str(), "show", options.c_str() );
}

static void Render( const Camera& camera, const int still = 0 ) // still: 0, or how many frames the camera has been standing still, this one too
{
	tinyocl::Buffer** s = scene.data();
	if (frame == 0) lastCamera = camera;
	const int now = frame & 1, before = 1 - now;
	pick->SetArguments( plantBuffer, s[1], camera, cardTexel ), pick->Run( plants.size() * 4 );
	trace->SetArguments( s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7], skyGrid, sunMap, bounce, samples, camera, frame, still );
	trace->Run( tiles * 64, 64 );
	resolve->SetArguments( samples, picture[before], counts[before], picture[now], counts[now], total, camera, lastCamera, still );
	resolve->Run( SCRWIDTH * SCRHEIGHT );
	discs->SetArguments( picture[now], largest, camera ), discs->Run( tiles );
	show->SetArguments( picture[now], largest, texture ? texture : imageBuffer, camera ), show->Run( SCRWIDTH * SCRHEIGHT );
	if (texture) clFinish( tinyocl::Kernel::GetQueue() ); else imageBuffer->CopyFromDevice(); // also waits for the kernels
	lastCamera = camera, frame++;
}

static void Title( uint32_t* buf, const bool on ) // while the demo loads: an image in the middle of a black window, or only black
{
	memset( buf, 0, SCRWIDTH * SCRHEIGHT * 4 );
	int w = 0, h = 0, n;
	unsigned char* p = 0;
	for (const char* path : { "testdata/tinybvh.png", "../testdata/tinybvh.png", "../../testdata/tinybvh.png" }) if (on && !p) p = stbi_load( path, &w, &h, &n, 3 );
	for (int i = 0; p && i < w * h; i++) buf[(SCRWIDTH - w) / 2 + i % w + ((SCRHEIGHT - h) / 2 + i / w) * SCRWIDTH] = (p[i * 3] << 16) + (p[i * 3 + 1] << 8) + p[i * 3 + 2];
	stbi_image_free( p );
#ifdef _WIN32
	if (texture) glTexSubImage2D( GL_TEXTURE_2D, 0, 0, 0, SCRWIDTH, SCRHEIGHT, GL_BGRA_EXT, GL_UNSIGNED_BYTE, buf ), Show();
#endif
}

void Tick( float deltaTime, fenster& f, uint32_t* buf ) // deltaTime: seconds since the previous frame
{
	static int step = 0; // the demo loads in the first few frames; the ones in between let the window show the title
	if (step < 8)
	{
		if (step == 0) Title( buf, true );
		if (step == 3) LoadScene(), Title( buf, false ); // black for the last seconds
		if (step == 6) PrepareLight();
		step++;
		return;
	}
	static float time = 0;
	static int still = 0, up = 2; // up: how many frames the spacebar has been up. One can be the system's repeat of a key that is down
	if (f.keys[' '] && up > 1) still = still ? 0 : 1; else if (still) still++;
	up = f.keys[' '] ? 0 : up + 1;
	if (!still) time += deltaTime;
	Render( CameraAt( time ), still );
	if (texture) Show(); else memcpy( buf, image.data(), SCRWIDTH * SCRHEIGHT * 4 );
}

void Shutdown() {}
