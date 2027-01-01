// Landscape demo, on the GPU with OpenCL: a camera moves through a meadow with trees and a pond. 100 meshes with 17 million
// triangles make 30,000 plants, which is 4 billion triangles. Leaves and grass have holes in their textures, so each hit gets
// an alpha test: the filter hook of kernels/tlas.cl. On AMD GPUs of the RDNA4 family, the GPU's own hardware finds the hits.
// What makes it fast: plants in the distance are a few flat cards with their picture, and the light of the sky and maps of the sun's
// shadows are computed once, at the start. Each pixel gets one to six rays, the most where the picture is noisy, and as many as the
// GPU can do in 1/30 second. A short blend with the previous pictures and a little depth of field hide the noise that is left.
// The spacebar pauses: the camera stops, and the picture gets better with every frame. Press it again to go on.
// Kernel code: demo_landscape_gpu.cl. Needs 5 GB of memory on the GPU, and 7 GB of normal memory while it starts.
// The scene is not in the repository. Download gltf_research_scenes_landscape.zip (447 MB) from
//   https://github.com/ErfanMo77/gltf-research-scenes/releases/tag/v1.4.0
// and unpack it in testdata, so that testdata/landscape/gltf/landscape_extended.gltf exists. Build using:
// Windows: cl /O2 /MD /EHsc /bigobj /std:c++17 /arch:AVX2 /I. /I.. /I../external/OpenCL/inc /I../external/zlib demo_landscape_gpu.cpp user32.lib gdi32.lib ../external/OpenCL/lib/OpenCL.lib ../external/zlib/libz-static.lib
// Linux:   g++ -O2 -std=c++17 -mavx2 -mfma -pthread -I. -I.. demo_landscape_gpu.cpp -o demo_landscape_gpu -lX11 -lOpenCL -lz
//          (needs your distribution's OpenCL and zlib headers and libraries)
// Scene: "Landscape" by Jan-Walter Schliep, Burak Kahraman and Timm Dapper of Laubwerk, www.laubwerk.com (CC BY 4.0), from
// the PBRT scenes, converted to glTF by gltf-research-scenes. Sky: "Qwantani (Pure Sky)" by Greg Zaal and Jarod Guest,
// polyhaven.com (CC0). The animals go in testdata/landscape_life, as .glb files; without them, the demo runs too. All three are
// CC BY 4.0, from sketchfab.com/3d-models: "Koi Fish" by 7PLUS (koi-fish-236859b809984f52b70c94fd040b9c59), "BUTTERFLY" by Rukh3D
// (butterfly-d642db74a3fa491a8143bd088b408094), "Blue Monarch Butterfly" by Kianga (blue-monarch-butterfly-1684014e89534311b149b165828c23dc).

#define FENSTER_APP_IMPLEMENTATION // fenster opens the window and calls Init, Tick and Shutdown.
#define SCRWIDTH 1920
#define SCRHEIGHT 1080
// For a video of exactly 30 frames per second: writes one round of the camera to this folder, as frame_0000.png and so on, and stops.
// #define EXPORT_FRAMES "landscape_frames"
#define VSYNC // Windows: each frame stays on the screen for the same time, about 1/30 second. Without this line: as fast as it goes.
#include "external/fenster.h" // Header-only, cross-platform graphics.
#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"
#if defined _WIN32 && !defined EXPORT_FRAMES // On Windows the picture stays on the GPU: OpenCL writes it to a texture of OpenGL, which shows it.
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
#include <zlib.h> // gzopen, gzread; compress2 for EXPORT_FRAMES
#include "external/json.hpp" // reads the glTF file
#include <algorithm> // sort
#include <array> // array
#include <cmath> // sinf, sqrtf, powf and so on
#include <cstdio> // printf
#include <cstdlib> // exit
#include <cstring> // memcpy
#include <filesystem> // create_directories, for EXPORT_FRAMES
#include <fstream> // ifstream
#include <map> // map
#include <string> // string
#include <vector> // vector

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.
using nlohmann::json;

static std::string folder = "testdata/landscape/gltf/";
static std::string optimized = "testdata/landscape_optimized/"; // see LoadOptimized
static json gltf;
static std::vector<char> binary; // the glTF file's data
static BVHContext threads;

static std::string Locate( const std::string& file ) // in ./, ../ or ../../; "": it isn't there
{
	for (const char* p : { "", "../", "../../" }) if (std::ifstream( p + file )) return p + file;
	return "";
}
static std::string Find( const std::string& file ) // the same, for a file that the demo can't do without
{
	const std::string path = Locate( file );
	if (!path.empty()) return path;
	printf( "%s: not found\n", file.c_str() );
	if (file.find( folder ) == 0) printf( "The scene is a download of 447 MB: gltf_research_scenes_landscape.zip, from\n"
		"https://github.com/ErfanMo77/gltf-research-scenes/releases/tag/v1.4.0\nUnpack it in testdata.\n" );
	exit( 1 );
}

// Parts of a glTF file.
template <class T> static const T* Data( const int accessor )
{
	const json& a = gltf["accessors"][accessor], & view = gltf["bufferViews"][a["bufferView"].get<int>()];
	return (const T*)(binary.data() + view.value( "byteOffset", (size_t)0 ) + a.value( "byteOffset", (size_t)0 ));
}
static size_t Triangles( const json& primitive ) { return gltf["accessors"][primitive["indices"].get<int>()]["count"].get<size_t>() / 3; }
static std::vector<float> Matrix( const json& node ) // by column
{
	return node.value( "matrix", std::vector<float>{ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 } );
}
static stbi_uc* Decode( const int image, int& w, int& h ) // four bytes per pixel
{
	const json& view = gltf["bufferViews"][gltf["images"][image]["bufferView"].get<int>()];
	const stbi_uc* file = (const stbi_uc*)binary.data() + view.value( "byteOffset", (size_t)0 );
	int n;
	return stbi_load_from_memory( file, view["byteLength"], &w, &h, &n, 4 );
}

// What the GPU needs, in the structs of the kernel files.
struct Material { uint32_t firstTexel, size, firstAlpha; float coat; }; // size: width + height * 65536; coat: the roughness of a clear coat; 0: none
struct Triangle { uint32_t uv[3], normal[3], material; float density; }; // density: of the texels, as a power of two per cm
struct Instance { bvhvec4 rows[3]; uint32_t blas, mask, index, firstTriangle; }; // struct Instance in kernels/common.cl: blasIdx, mask, index, dummy
struct BLASDesc { uint32_t type, nodes, tris, more[5]; }; // struct BLASDesc there; offsets in blocks of 16 bytes
struct Plant // per instance: three versions of its mesh, see AddCards
{
	bvhvec3 lo; float texel; // its box; the size of a texel on its cards, in cm
	bvhvec3 hi; float closer; // how much closer by the layers of cards start
	uint32_t blas[4], first[4]; // the BLAS and its first triangle, 0: in full, 1: as layers of cards, 2: as three cards
};
static const uint32_t MATERIALS = 256; // at most
static const uint32_t ALPHA = 1u << 31, LEAF = 1u << 30, WATER = 1u << 29, CARD = 1u << 28; // kinds of material, above its number
static std::vector<uint32_t> data; // the materials, the triangles, and one bit per texel for the alpha tests
static std::vector<uint32_t> texels;
static std::vector<uint32_t> flags; // per material: its number and its kind
static std::vector<bvhvec4> nodes, tris, sky;
static std::vector<BLASDesc> blasses;
static std::vector<Instance> records;
static std::vector<Plant> plants;
static BVH_GPU tlas;
static bool hardware = false; // use the ray tracing hardware of RDNA4
static int skyWidth, skyHeight;
static const float PI = 3.14159265f;

static uint32_t AddMaterial( const Material& m, const uint32_t kind ) // returns what its triangles get
{
	memcpy( &data[flags.size() * 4], &m, sizeof( Material ) );
	flags.push_back( (uint32_t)flags.size() + kind );
	return flags.back();
}
static const Material& GetMaterial( const uint32_t material ) { return ((const Material*)data.data())[material & 255]; }
static bool Solid( const Material& m, const int texel ) { return data[m.firstAlpha + texel / 32] >> (texel & 31) & 1; }

static uint32_t PackHalf( const float f ) // to 16 bits
{
	const uint32_t bits = tinybvh_bitcast<uint32_t>( f ) + 0x1000, size = bits & 0x7fffffff;
	return ((bits >> 16) & 0x8000) + (size < 0x38800000 ? 0 : (size - 0x38000000) >> 13);
}
static uint32_t PackUV( const float u, const float v ) { return PackHalf( u ) + (PackHalf( v ) << 16); }
static uint32_t PackNormal( const float* n ) // on an octahedron, folded open
{
	const float s = 1 / (fabsf( n[0] ) + fabsf( n[1] ) + fabsf( n[2] ));
	float x = n[0] * s, y = n[1] * s;
	if (n[2] < 0) { const float a = x; x = (1 - fabsf( y )) * (a >= 0 ? 1 : -1), y = (1 - fabsf( a )) * (y >= 0 ? 1 : -1); }
	return (uint32_t)((x * 0.5f + 0.5f) * 65535) + ((uint32_t)((y * 0.5f + 0.5f) * 65535) << 16);
}
static bvhvec3 UnpackNormal( const uint32_t n )
{
	const float x = (n & 0xffff) / 32767.5f - 1, y = (n >> 16) / 32767.5f - 1, z = 1 - fabsf( x ) - fabsf( y ), t = tinybvh_max( -z, 0.0f );
	return tinybvh_normalize( bvhvec3( x + (x >= 0 ? -t : t), y + (y >= 0 ? -t : t), z ) );
}

// Behind each picture come copies of it, each half as large as the one before: for a ray that sees many texels in a pixel, one of
// theirs is the average. Holes don't count. For a card, the normals follow the colours in each copy.
static void AddCopies( size_t from, int w, int h, const uint32_t* alpha, const bool card )
{
	std::vector<float> solid( w * h, 1.0f ), less;
	for (int i = 0; alpha && i < w * h; i++) solid[i] = (float)(alpha[i / 32] >> (i & 31) & 1);
	for (; w > 1 && h > 1; w /= 2, h /= 2, solid.swap( less ))
	{
		const size_t to = from + (size_t)w * h * (card ? 2 : 1), count = (size_t)(w / 2) * (h / 2);
		texels.resize( to + count * (card ? 2 : 1) ), less.assign( count, 0 );
		tinybvh_parallel_for( threads, h / 2, [&]( uint32_t y )
		{
			for (int x = 0; x < w / 2; x++)
			{
				const size_t at = x + (size_t)y * (w / 2);
				float sum = 0, square[3] = {};
				uint32_t top = 0; // a card's flags
				bvhvec3 N( 0 );
				for (int k = 0; k < 4; k++)
				{
					const size_t i = x * 2 + k % 2 + (y * 2 + k / 2) * (size_t)w;
					const uint32_t c = texels[from + i];
					if (solid[i] == 0) continue;
					for (int j = 0; j < 3; j++) { const float v = (float)(c >> (8 * j) & 255); square[j] += solid[i] * v * v; } // about linear
					if (card) N += solid[i] * UnpackNormal( texels[from + (size_t)w * h + i] );
					sum += solid[i], top = c & 0xff000000;
				}
				if (sum == 0) continue;
				for (int j = 0; j < 3; j++) top += (uint32_t)(sqrtf( square[j] / sum ) + 0.5f) << (8 * j);
				texels[to + at] = top, less[at] = sum / 4;
				if (card) texels[to + count + at] = PackNormal( &N.x );
			}
		} );
		from = to;
	}
}

static void LoadMaterials()
{
	struct Image { int w, h; stbi_uc* pixels; };
	std::vector<Image> images( gltf["images"].size() );
	tinybvh_parallel_for( threads, (uint32_t)images.size(), [&]( uint32_t i ) { images[i].pixels = Decode( i, images[i].w, images[i].h ); } );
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
				for (int i = 0; i < count; i++)
					if (image.pixels[i * 4 + 3] >= 128) data[material.firstAlpha + i / 32] |= 1u << (i & 31);
					else texels[material.firstTexel + i] = 0; // so the kernels can see that it is a hole
			}
			AddCopies( material.firstTexel, image.w, image.h, alpha ? &data[material.firstAlpha] : 0, false );
		}
		else texels.push_back( scale[0] + (scale[1] << 8) + (scale[2] << 16) ); // one texel with the colour
		const bool leaf = extensions.contains( "KHR_materials_diffuse_transmission" ), water = extensions.contains( "KHR_materials_transmission" );
		AddMaterial( material, (alpha ? ALPHA : 0) + (leaf ? LEAF : 0) + (water ? WATER : 0) );
	}
	for (Image& image : images) stbi_image_free( image.pixels );
}

static uint32_t Append( std::vector<bvhvec4>& pool, const std::vector<bvhvec4>& blocks ) // returns the place of the first one
{
	pool.resize( (pool.size() + 7) & ~(size_t)7, bvhvec4( 0 ) ); // the hardware wants multiples of 128 bytes
	const size_t first = pool.size();
	pool.insert( pool.end(), blocks.begin(), blocks.end() );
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

struct Mesh
{
	uint32_t blas, firstTriangle; // in full
	uint32_t layersBlas, layersTriangle, cardBlas, cardTriangle; // as layers of cards and as three cards, see AddCards
	int resolution; // of a card's picture, in texels; 0: it has no cards
	bvhvec3 size;
	float closer; // see Plant
	bvhmat4 turn; // see PrepareMesh
};
struct Corner { bvhvec3 P, N; float u, v; };
struct Corners // of a part of a mesh in the glTF file
{
	const float* P, * N, * uv;
	Corners( const json& primitive )
	{
		const json& a = primitive["attributes"];
		P = Data<float>( a["POSITION"] ), N = Data<float>( a["NORMAL"] ), uv = Data<float>( a["TEXCOORD_0"] );
	}
	Corner operator[]( const uint32_t i ) const
	{
		return { bvhvec3( P[i * 3], P[i * 3 + 1], P[i * 3 + 2] ), bvhvec3( N[i * 3], N[i * 3 + 1], N[i * 3 + 2] ), uv[i * 2], uv[i * 2 + 1] };
	}
};
static std::vector<Mesh> meshes;
static std::vector<std::vector<Box>> parts; // per BLAS

// The big meshes can come with a better BVH from a file: tools/bvhopt.cpp took minutes for each. The name of the file is a hash
// of the triangles. Without the file, the demo builds a BVH, like for all other meshes.
static std::string OptimizedFile( const std::vector<bvhvec4>& corners )
{
	uint64_t hash = 0xcbf29ce484222325;
	for (const bvhvec4& c : corners) for (int i = 0; i < 3; i++) hash = (hash ^ tinybvh_as_uint( c[i] )) * 0x100000001b3;
	return optimized + std::to_string( hash ) + ".gz";
}

// What follows from the rest is not in the file: a node's box is the box of its children, and most sides of a leaf's box are those of the
// box of its triangles, so only the difference is there. That and zlib make the files ten times smaller than those of BVH::Save.
static bool LoadOptimized( BVH& bvh, const std::string& name, const std::vector<bvhvec4>& corners )
{
	const gzFile file = gzopen( Locate( name ).c_str(), "rb" );
	if (!file) return false;
	uint32_t size[3] = {};
	gzread( file, size, sizeof( size ) );
	const uint32_t nodeCount = size[0], leaves = size[1], indices = size[2];
	std::vector<uint8_t> packed( nodeCount + 24 * (size_t)leaves + 4 * (size_t)indices );
	const bool complete = nodeCount > 0 && gzread( file, packed.data(), (unsigned)packed.size() ) == (int)packed.size();
	if (gzclose( file ) != Z_OK || !complete) return false;
	// First the number of triangles per node, 0 if it isn't a leaf. Then lists of differences: the lowest bytes of all, then the next
	// ones. The lowest bit of a difference is its sign.
	const uint8_t* counts = packed.data(), * index = counts + nodeCount, * boxes = index + 4 * (size_t)indices;
	auto Get = []( const uint8_t* list, const size_t length, const size_t i )
	{
		const uint32_t v = list[i] + (list[i + length] << 8) + (list[i + length * 2] << 16) + ((uint32_t)list[i + length * 3] << 24);
		return (v >> 1) ^ (0 - (v & 1));
	};
	bvh.bvhNode = (BVH::BVHNode*)tinybvh::malloc64( (nodeCount + 1) * sizeof( BVH::BVHNode ) );
	bvh.primIdx = (uint32_t*)tinybvh::malloc64( indices * 4 );
	uint32_t used = 2, first = 0, leaf = 0, triangle = 0; // node 1 is not in use
	std::vector<uint32_t> stack( 1, 0 );
	for (uint32_t n = 0; n < nodeCount; n++) // left before right
	{
		BVH::BVHNode& node = bvh.bvhNode[stack.back()];
		stack.pop_back(), node.triCount = counts[n], node.leftFirst = node.triCount ? first : used;
		if (!node.triCount) { stack.push_back( used + 1 ), stack.push_back( used ), used += 2; continue; }
		bvhvec3 box[2] = { bvhvec3( BVH_FAR ), bvhvec3( -BVH_FAR ) };
		for (uint32_t i = 0; i < node.triCount; i++, first++)
		{
			bvh.primIdx[first] = triangle += Get( index, indices, first );
			for (int j = 0; j < 3; j++)
			{
				const bvhvec3 corner( corners[triangle * 3 + j] );
				box[0] = tinybvh_min( box[0], corner ), box[1] = tinybvh_max( box[1], corner );
			}
		}
		for (int i = 0; i < 6; i++)
		{
			float& side = box[i / 3][i % 3];
			side = tinybvh_as_float( (side == 0 ? 0 : tinybvh_as_uint( side )) + Get( boxes + i * 4 * (size_t)leaves, leaves, leaf ) );
		}
		node.aabbMin = box[0], node.aabbMax = box[1], leaf++;
	}
	for (uint32_t i = used; i-- > 0;) if (i != 1 && !bvh.bvhNode[i].triCount) // children come after their parent
	{
		BVH::BVHNode& node = bvh.bvhNode[i];
		const BVH::BVHNode& left = bvh.bvhNode[node.leftFirst], & right = bvh.bvhNode[node.leftFirst + 1];
		node.aabbMin = tinybvh_min( left.aabbMin, right.aabbMin ), node.aabbMax = tinybvh_max( left.aabbMax, right.aabbMax );
	}
	bvh.verts = bvhvec4slice( corners.data(), (uint32_t)corners.size() ), bvh.triCount = (uint32_t)corners.size() / 3, bvh.idxCount = indices;
	bvh.usedNodes = bvh.allocatedNodes = used, bvh.aabbMin = bvh.bvhNode[0].aabbMin, bvh.aabbMax = bvh.bvhNode[0].aabbMax;
	return true;
}

struct BLAS { uint32_t type; std::vector<bvhvec4> nodes, tris; std::vector<Box> parts; };
static BLAS BuildBLAS( const std::vector<bvhvec4>& corners, const Triangle* source ) // several threads do this at the same time
{
	BLAS blas = {};
	BVH bvh;
	const uint32_t count = (uint32_t)corners.size() / 3;
	const bool ready = count > 1000 && LoadOptimized( bvh, OptimizedFile( corners ), corners );
	if (!ready) bvh.BuildHQ( corners.data(), count );
	blas.parts = Parts( bvh );
	if (hardware)
	{
		CWBVH8_AMD_HW b;
		b.BuildHQ( corners.data(), count );
		blas.type = 3; // a CWBVH8_AMD_HW: its nodes hold the triangles
		blas.nodes.assign( (bvhvec4*)b.bvh8Data, (bvhvec4*)b.bvh8Data + b.usedBlocks );
	}
	else
	{
		BVH_GPU b;
		if (!ready) bvh.Optimize( 25 ); // the rays are 7% faster
		b.ConvertFrom( bvh );
		blas.type = 0; // a BVH_GPU
		blas.nodes.assign( (bvhvec4*)b.bvhNode, (bvhvec4*)b.bvhNode + b.usedNodes * 4 );
		// Each triangle comes with what the alpha test needs: the size of the texture, and behind it the uvs and the place of the bits.
		std::vector<bvhvec4>& t = blas.tris;
		t.reserve( b.orderedVerts.count / 3 * 4 );
		for (uint32_t i = 0; i < b.orderedVerts.count; i += 3)
		{
			const Triangle& from = source[tinybvh_bitcast<uint32_t>( b.orderedVerts[i].w )];
			const Material& m = GetMaterial( from.material );
			const uint32_t leaf[4] = { from.uv[0], from.uv[1], from.uv[2], from.material & ALPHA ? m.firstAlpha : 0 };
			t.insert( t.end(), &b.orderedVerts[i], &b.orderedVerts[i] + 3 ), t.back().w = tinybvh_bitcast<float>( m.size );
			t.push_back( bvhvec4( 0 ) ), memcpy( (void*)&t.back(), leaf, 16 );
		}
	}
	return blas;
}

static uint32_t AddBLAS( const BLAS& blas )
{
	BLASDesc d = {};
	d.type = blas.type, d.nodes = Append( nodes, blas.nodes );
	if (!blas.tris.empty()) d.tris = Append( tris, blas.tris );
	parts.push_back( blas.parts ), blasses.push_back( d );
	return (uint32_t)blasses.size() - 1;
}

static float Min3( const float* v ) { return tinybvh_min( v[0], tinybvh_min( v[1], v[2] ) ); }
static float Max3( const float* v ) { return tinybvh_max( v[0], tinybvh_max( v[1], v[2] ) ); }
static float Area( const float* x, const float* y ) // of a flat triangle, times two; below 0: clockwise
{
	return (x[1] - x[0]) * (y[2] - y[0]) - (x[2] - x[0]) * (y[1] - y[0]);
}
static bvhvec3 Weights( const float* x, const float* y, const float area, const float dx, const float dy ) // of the corners, at this distance from the first
{
	const float b1 = (dx * (y[2] - y[0]) - (x[2] - x[0]) * dy) / area, b2 = ((x[1] - x[0]) * dy - dx * (y[1] - y[0])) / area;
	return bvhvec3( 1 - b1 - b2, b1, b2 );
}

// A plant in the distance is three crossed cards, one per axis, with a picture of the plant: each triangle is drawn on the
// card that it faces most, and the surface nearest to the card stays. After the colours of a card come its normals.
// Nearer by, there are several layers of cards per axis, next to each other in one picture; each gets an equal part of the leaves.
static int cardLayers = 4, layerScale = 2; // per axis; how much larger their pictures are
static const char* grasses = " meadow_v1 meadow_v2 meadow_v3 meadow_v3dry meadow_v5 "; // these cost the most, so their layers start closer by
static uint32_t AddCards( Mesh& mesh, const std::vector<Corner>& c, const Triangle* source, Triangle* card, const int scale, const int layers )
{
	const size_t count = c.size() / 3;
	bvhvec3 lo( BVH_FAR ), hi( -BVH_FAR );
	for (const Corner& k : c) lo = tinybvh_min( lo, k.P ), hi = tinybvh_max( hi, k.P );
	mesh.size = hi - lo;
	const float longest = Max3( &mesh.size.x );
	bool alpha = false;
	for (size_t i = 0; i < count; i++) alpha |= (source[i].material & ALPHA) != 0;
	if (!alpha || longest > 400 || count < 5000) return 0;
	mesh.resolution = longest > 60 ? 256 : 128;
	const int R = mesh.resolution * scale;
	std::vector<bvhvec4> corners;
	for (int a = 0; a < 3; a++)
	{
		const int x = (a + 1) % 3, y = (a + 2) % 3;
		// The triangles of this axis, in the order of their place on it, in layers of equal area.
		struct Part { float place, area; size_t triangle; };
		std::vector<Part> list;
		float total = 0, before = 0;
		for (size_t t = 0; t < count; t++)
		{
			const Corner* v = &c[t * 3];
			const bvhvec3 n = tinybvh_cross( v[1].P - v[0].P, v[2].P - v[0].P );
			const float area = fabsf( n[a] );
			if (area == 0 || area < fabsf( n[x] ) || area < fabsf( n[y] )) continue;
			list.push_back( { (v[0].P[a] + v[1].P[a] + v[2].P[a]) / 3, area, t } ), total += area;
		}
		std::sort( list.begin(), list.end(), []( const Part& p, const Part& q ) { return p.place < q.place; } );
		std::vector<float> middle( layers ), mass( layers ); // a card goes through the average place of what it shows, so that low leaves stay low
		std::vector<int> layerOf( list.size() );
		for (size_t i = 0; i < list.size(); before += list[i++].area)
		{
			const int k = layerOf[i] = tinybvh_min( layers - 1, (int)(before / total * layers) );
			mass[k] += list[i].area, middle[k] += list[i].area * list[i].place;
		}
		for (int k = 0; k < layers; k++) middle[k] = mass[k] > 0 ? middle[k] / mass[k] : 0.5f * (lo[a] + hi[a]);
		// Their picture.
		const int texelsPerCard = R * R * layers;
		const Material m = { (uint32_t)texels.size(), (uint32_t)(R + (R * layers << 16)), (uint32_t)data.size(), 0 };
		texels.resize( texels.size() + texelsPerCard * 2 ), data.resize( data.size() + texelsPerCard / 32 ); // within what LoadMeshes reserved
		std::vector<float> nearest( texelsPerCard, BVH_FAR );
		for (size_t part = 0; part < list.size(); part++)
		{
			const size_t t = list[part].triangle;
			const int layer = layerOf[part];
			const Corner* v = &c[t * 3];
			float px[3], py[3];
			for (int k = 0; k < 3; k++) px[k] = (v[k].P[x] - lo[x]) / mesh.size[x] * R - 0.5f, py[k] = (v[k].P[y] - lo[y]) / mesh.size[y] * R - 0.5f;
			const float area = Area( px, py );
			if (area == 0) continue;
			const uint32_t material = source[t].material;
			const Material& from = GetMaterial( material );
			const int w = from.size & 0xffff, h = from.size >> 16;
			const int x0 = tinybvh_max( 0, (int)ceilf( Min3( px ) ) ), x1 = tinybvh_min( R - 1, (int)floorf( Max3( px ) ) );
			const int y0 = tinybvh_max( 0, (int)ceilf( Min3( py ) ) ), y1 = tinybvh_min( R - 1, (int)floorf( Max3( py ) ) );
			for (int j = y0; j <= y1; j++) for (int i = x0; i <= x1; i++)
			{
				const bvhvec3 b = Weights( px, py, area, i - px[0], j - py[0] );
				if (b.x < 0 || b.y < 0 || b.z < 0) continue;
				const int to = layer * R * R + i + j * R;
				const float distance = fabsf( b.x * v[0].P[a] + b.y * v[1].P[a] + b.z * v[2].P[a] - middle[layer] );
				if (distance >= nearest[to]) continue;
				const float tu = b.x * v[0].u + b.y * v[1].u + b.z * v[2].u, tv = b.x * v[0].v + b.y * v[1].v + b.z * v[2].v;
				const int texel = tinybvh_min( w - 1, (int)((tu - floorf( tu )) * w) ) + tinybvh_min( h - 1, (int)((tv - floorf( tv )) * h) ) * w;
				if ((material & ALPHA) && !Solid( from, texel )) continue;
				const bvhvec3 N = b.x * v[0].N + b.y * v[1].N + b.z * v[2].N;
				nearest[to] = distance;
				texels[m.firstTexel + to] = texels[from.firstTexel + texel] + (material & LEAF ? 1u << 24 : 0) + ((uint32_t)(from.coat * 127) << 25);
				texels[m.firstTexel + texelsPerCard + to] = PackNormal( &N.x );
				data[m.firstAlpha + to / 32] |= 1u << (to & 31);
			}
		}
		AddCopies( m.firstTexel, R, R * layers, &data[m.firstAlpha], true );
		const uint32_t material = AddMaterial( m, ALPHA + CARD );
		// Two triangles per layer.
		for (int layer = 0; layer < layers; layer++) for (int k : { 0, 1, 2, 0, 2, 3 })
		{
			const bool right = k == 1 || k == 2, top = k > 1;
			bvhvec4 p( 0 );
			p[a] = middle[layer], p[x] = right ? hi[x] : lo[x], p[y] = top ? hi[y] : lo[y];
			Triangle& t = card[corners.size() / 3];
			t.uv[corners.size() % 3] = PackUV( right ? 1.0f : 0, (layer + (top ? 1.0f : 0)) / layers ), t.material = material;
			t.density = log2f( R / sqrtf( mesh.size[x] * mesh.size[y] ) );
			corners.push_back( p );
		}
	}
	return AddBLAS( BuildBLAS( corners, card ) );
}

// A leaf is often smaller than its triangle; the rest is hole. This moves the edges of the triangle inwards, until they touch the
// leaf. A ray that hits a hole has to look for the next hit, so the fewer holes it meets, the better.
static void Shrink( Corner* c, const uint32_t material )
{
	static thread_local std::map<std::array<float, 7>, bvhvec3> known; // millions of triangles show the same few thousand parts of a texture
	const std::array<float, 7> part = { c[0].u, c[0].v, c[1].u, c[1].v, c[2].u, c[2].v, (float)(material & 255) };
	if (!known.count( part ))
	{
		const Material& m = GetMaterial( material );
		const int w = m.size & 0xffff, h = m.size >> 16;
		float x[3], y[3];
		for (int k = 0; k < 3; k++) x[k] = c[k].u * w, y[k] = c[k].v * h;
		const float area = Area( x, y );
		bvhvec3 lo( 1 ); // for each corner, its smallest weight in the leaf
		if (area != 0) for (int j = (int)floorf( Min3( y ) ); j <= Max3( y ); j++)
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
			auto Hole = [&]( const int i ) { return !Solid( m, (i % w + w) % w + (j % h + h) % h * w ); };
			int first = (int)floorf( from ), last = (int)floorf( to );
			while (first <= last && Hole( first )) first++;
			while (first < last && Hole( last )) last--;
			if (first <= last) for (int k = 0; k < 4; k++) // the corners of the row's first and last texel
				lo = tinybvh_min( lo, Weights( x, y, area, (float)(k & 1 ? last + 1 : first) - x[0], (float)(j + k / 2) - y[0] ) );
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

// What moves has its own small meshes: birds and falling leaves, made here, and a koi and two butterflies, from files. An animal has
// one mesh per pose; each frame picks one.
struct Pose { std::vector<Corner> corners; std::vector<uint32_t> materials; size_t wings; }; // materials: per triangle; the first 'wings' corners turn
static std::vector<Pose> poses; // LoadMeshes puts them behind the scene's own meshes
static const int WINGBEAT = 16, LEAVES = 3, SWIM = 32, FLAP = 16; // poses of a bird, colours of leaves, poses of the koi and of a butterfly
static uint32_t firstBird, firstLeaf, firstKoi, firstButterfly[2]; // in 'meshes'; 0: its file is not there

// A material with a picture. f( u, v ): the colour, and in the top byte: is it solid?
template <class F> static uint32_t AddPicture( const int w, const int h, const uint32_t kind, const F& f )
{
	const Material m = { (uint32_t)texels.size(), (uint32_t)(w + (h << 16)), (uint32_t)data.size(), 0 };
	data.resize( data.size() + (w * h + 31) / 32 );
	for (int i = 0; i < w * h; i++)
	{
		const uint32_t c = f( (i % w + 0.5f) / w, (i / w + 0.5f) / h );
		texels.push_back( (kind & ALPHA) && !(c >> 24) ? 0 : c & 0xffffff ), data[m.firstAlpha + i / 32] |= (c >> 24) << (i & 31);
	}
	return AddMaterial( m, kind );
}
static void AddPose( const uint32_t material, const std::vector<Corner>& corners )
{
	poses.push_back( { corners, std::vector<uint32_t>( corners.size() / 3, material ), 0 } );
}
static void Quad( std::vector<Corner>& mesh, const Corner& a, const Corner& b, const Corner& c, const Corner& d )
{
	for (const Corner& k : { a, b, c, a, c, d }) mesh.push_back( k );
}

static std::vector<Corner> Bird( const float beat ) // 90 cm wide; flies to +z. beat: 0..1, where the wings are
{
	std::vector<Corner> mesh;
	auto At = []( const float x, const float y, const float z ) { return Corner{ bvhvec3( x, y, z ), bvhvec3( 0, 1, 0 ), 0, 0 }; };
	const float phase = 2 * PI * beat + 0.3f, heave = -2 * sinf( phase ); // the body goes down when the wings go up
	const float body[6][3] = { { -18, 1, 0 }, { -8, 4, 0 }, { 4, 5, 0 }, { 13, 3, 1 }, { 17, 2.6f, 1.5f }, { 23, 0.1f, 1 } }; // z, radius, height
	for (int i = 0; i < 5; i++) for (int j = 0; j < 6; j++)
	{
		auto Ring = [&]( const int i, const int j )
		{
			const float a = j * 1.0471976f; // 60 degrees
			return At( body[i][1] * cosf( a ), body[i][2] + body[i][1] * sinf( a ) + heave, body[i][0] );
		};
		Quad( mesh, Ring( i, j ), Ring( i, j + 1 ), Ring( i + 1, j + 1 ), Ring( i + 1, j ) );
	}
	Quad( mesh, At( -2, heave, -14 ), At( 2, heave, -14 ), At( 6, heave, -30 ), At( -6, heave, -30 ) ); // the tail
	// Each wing has three parts; the ones further out follow later.
	const float length[3] = { 17, 14, 12 }, front[4] = { 7, 10, 6, -5 }, back[4] = { -9, -8, -8, -9 };
	for (float side : { -1.0f, 1.0f })
	{
		float x = 3, y = 1 + heave, angle = 0.09f + 0.6f * sinf( phase );
		for (int i = 0; i < 3; i++)
		{
			const float x1 = x + length[i] * cosf( angle ), y1 = y + length[i] * sinf( angle );
			Quad( mesh, At( side * x, y, back[i] ), At( side * x, y, front[i] ), At( side * x1, y1, front[i + 1] ), At( side * x1, y1, back[i + 1] ) );
			x = x1, y = y1, angle += 0.35f * sinf( phase - 1.2f );
		}
	}
	return mesh;
}

static std::vector<Corner> Leaf() // a bent square of size 1, with a picture of a leaf
{
	auto At = []( const int i, const int j )
	{
		const float u = i * 0.25f, v = j * 0.25f, x = u - 0.5f, z = v - 0.5f;
		return Corner{ bvhvec3( x, 0.7f * x * x - 0.5f * z * z + 0.5f * x * z, z ), tinybvh_normalize( bvhvec3( -1.4f * x - 0.5f * z, 1, z - 0.5f * x ) ), u, v };
	};
	std::vector<Corner> mesh;
	for (int i = 0; i < 16; i++) Quad( mesh, At( i % 4, i / 4 ), At( i % 4, i / 4 + 1 ), At( i % 4 + 1, i / 4 + 1 ), At( i % 4 + 1, i / 4 ) );
	return mesh;
}
static uint32_t Maple( const float u, const float v, const int color ) // the picture
{
	static const float colors[LEAVES][3] = { { 180, 126, 46 }, { 152, 78, 36 }, { 118, 50, 36 } }; // yellow, orange, red
	const float x = u - 0.5f, y = v - 0.42f, r = sqrtf( x * x + y * y ), a = atan2f( x, y );
	bool solid = fabsf( x ) < 0.012f && y < 0; // the stalk
	float vein = 1;
	for (int i = -2; i < 3; i++) // five lobes, with teeth
	{
		const float length = i == 0 ? 0.56f : abs( i ) == 1 ? 0.5f : 0.33f, along = r * cosf( a - i * 0.95f ), aside = r * fabsf( sinf( a - i * 0.95f ) );
		const float tooth = along * 9 - floorf( along * 9 );
		if (along < 0 || along > length) continue;
		solid |= aside < 0.05f + 0.30f * (length - along) * (0.7f + 0.3f * tooth) - 0.05f * along / length;
		vein = tinybvh_min( vein, aside * 60 );
	}
	const float shade = (0.6f + 0.4f * vein) * (1 - 0.9f * r * r) * (0.86f + 0.14f * sinf( 17 * u + 3 * sinf( 13 * v ) ) * sinf( 19 * v + 2 * sinf( 11 * u ) ));
	uint32_t c = solid ? 1u << 24 : 0;
	for (int i = 0; i < 3; i++) c += (uint32_t)(colors[color][i] * shade) << (8 * i);
	return c;
}

static bool LoadModel( const std::string& name ) // a .glb file, into 'gltf' and 'binary'
{
	const std::string path = "testdata/landscape_life/" + name;
	std::ifstream file( Locate( path ), std::ios::binary );
	uint32_t header[5]; // of the file, and of the part with the JSON text; after that comes the data, with a header of 8 bytes
	if (!file.read( (char*)header, 20 )) { printf( "%s: not found, so this animal is not in the scene\n", path.c_str() ); return false; }
	std::string text( header[3], 0 );
	file.read( &text[0], header[3] ), file.ignore( 8 );
	gltf = json::parse( text ), binary.assign( std::istreambuf_iterator<char>( file ), std::istreambuf_iterator<char>() );
	return true;
}
// An image of the model. ALPHA: the green around it is not solid. grey, bright: how much to soften and to darken its colours.
static uint32_t AddImage( const int i, const uint32_t kind, const float grey = 0, const float bright = 1 )
{
	int w, h;
	stbi_uc* pixels = Decode( i, w, h );
	const uint32_t material = AddPicture( w, h, kind, [&]( const float u, const float v )
	{
		const stbi_uc* c = pixels + ((int)(u * w) + (int)(v * h) * w) * 4;
		const float mean = 0.3f * c[0] + 0.6f * c[1] + 0.1f * c[2];
		uint32_t color = c[1] > c[0] + 20 && c[1] > c[2] + 20 ? 0 : 1u << 24;
		for (int j = 0; j < 3; j++) color += (uint32_t)(bright * (c[j] + grey * (mean - c[j]))) << (8 * j);
		return color;
	} );
	stbi_image_free( pixels );
	return material;
}
// Triangles of the model. place( c ): puts corner c where it belongs.
template <class F> static void AddPart( Pose& pose, const int mesh, const int first, const int last, const uint32_t material, const F& place )
{
	const json& p = gltf["meshes"][mesh]["primitives"][0];
	const Corners from( p );
	const uint32_t* index = Data<uint32_t>( p["indices"] );
	for (int end = tinybvh_min( last, (int)Triangles( p ) ), i = first; i < end; i++)
	{
		for (int k = 0; k < 3; k++)
		{
			Corner c = from[index[i * 3 + k]];
			place( c ), pose.corners.push_back( c );
		}
		pose.materials.push_back( material );
	}
}

static Pose Swim( Pose fish, const float phase ) // bent: a wave runs from its head to its tail
{
	for (Corner& c : fish.corners)
	{
		const float s = 0.5f - c.P.z, wave = 0.02f + 0.1f * s * s, a = phase - 5 * s;
		const float aside = wave * sinf( a ) + 0.14f * c.P.z * c.P.z, slope = 5 * wave * cosf( a ) - 0.2f * s * sinf( a ) + 0.28f * c.P.z; // 0.14: it swims in a circle
		const float cosine = 1 / sqrtf( 1 + slope * slope ), sine = slope * cosine, x = c.P.x, n = c.N.x;
		c.P.x = aside + cosine * x, c.P.z -= sine * x, c.N.x = cosine * n + sine * c.N.z, c.N.z = cosine * c.N.z - sine * n;
	}
	return fish;
}
static void TurnWing( Corner& c, const float angle ) // around the body; up on both sides
{
	const float s = c.P.x > 0 ? sinf( angle ) : -sinf( angle ), k = cosf( angle ), x = c.P.x, n = c.N.x;
	c.P.x = k * x - s * c.P.y, c.P.y = s * x + k * c.P.y, c.N.x = k * n - s * c.N.y, c.N.y = s * n + k * c.N.y;
}
static Pose Flap( Pose butterfly, const float angle )
{
	for (size_t i = 0; i < butterfly.wings; i++) TurnWing( butterfly.corners[i], angle );
	return butterfly;
}
static void MakeLife()
{
	const uint32_t before = (uint32_t)gltf["meshes"].size(); // the scene's own meshes
	const uint32_t black = AddPicture( 1, 1, 0, []( float, float ) { return 0x26282au; } );
	firstBird = before;
	for (int i = 0; i < WINGBEAT; i++) AddPose( black, Bird( (float)i / WINGBEAT ) );
	firstLeaf = before + (uint32_t)poses.size();
	for (int i = 0; i < LEAVES; i++) AddPose( AddPicture( 256, 256, ALPHA + LEAF, [i]( float u, float v ) { return Maple( u, v, i ); } ), Leaf() );
	// The models. Each one gets length or width 1 and flies or swims to +z. The scene's own file waits in the meantime.
	json scene;
	std::vector<char> sceneBinary;
	std::swap( gltf, scene ), std::swap( binary, sceneBinary );
	const int all = 1 << 30;
	if (LoadModel( "koi_fish.glb" ))
	{
		Pose fish = {};
		auto Place = []( Corner& c ) { c.P = bvhvec3( -c.P.z, c.P.y - 0.5f, c.P.x + 0.32f ) * (1 / 6.4f), c.N = bvhvec3( -c.N.z, c.N.y, c.N.x ); };
		AddPart( fish, 0, 0, all, AddImage( 0, 0 ), Place );
		firstKoi = before + (uint32_t)poses.size();
		for (int i = 0; i < SWIM; i++) poses.push_back( Swim( fish, 2 * PI * i / SWIM ) );
	}
	Pose butterfly[2] = {};
	if (LoadModel( "butterfly.glb" ))
	{
		Pose& b = butterfly[0];
		auto Place = []( Corner& c ) { c.P = (c.P - bvhvec3( 0, 17, -5 )) * (1 / 160.0f); };
		AddPart( b, 2, 0, all, AddImage( 3, ALPHA + LEAF ), [&]( Corner& c ) { Place( c ), TurnWing( c, -0.69f ); } ); // the wings are half up; here they get flat
		AddPart( b, 1, 0, all, AddImage( 1, ALPHA + LEAF ), [&]( Corner& c ) { Place( c ), TurnWing( c, -0.55f ); } );
		b.wings = b.corners.size();
		AddPart( b, 0, 0, all, AddImage( 0, 0 ), Place ), AddPart( b, 3, 0, all, AddImage( 5, 0 ), Place ); // the body
		AddPart( b, 4, 0, all, AddImage( 6, 0 ), Place ), AddPart( b, 5, 0, all, black, Place );
	}
	if (LoadModel( "blue_monarch_butterfly.glb" )) // it looks to -z
	{
		Pose& b = butterfly[1];
		auto Place = []( Corner& c ) { c.P = bvhvec3( -c.P.x, c.P.y - 0.0113f, -c.P.z ) * (1 / 0.094f), c.N = bvhvec3( -c.N.x, c.N.y, -c.N.z ); };
		AddPart( b, 0, 24, 2264, AddImage( 0, LEAF, 0.45f, 0.65f ), Place ); // these triangles are the wings; softer, to fit the meadow
		b.wings = b.corners.size();
		const uint32_t body = AddImage( 0, 0 );
		AddPart( b, 0, 0, 24, body, Place ), AddPart( b, 0, 2264, all, body, Place );
	}
	for (int j = 0; j < 2; j++) if (butterfly[j].wings)
	{
		firstButterfly[j] = before + (uint32_t)poses.size();
		for (int i = 0; i < FLAP; i++) poses.push_back( Flap( butterfly[j], -0.4f + 1.7f * i / (FLAP - 1) ) );
	}
	std::swap( gltf, scene ), std::swap( binary, sceneBinary );
}

// A tree is one mesh per material in the file, so a ray near a tree enters them all. That costs time. So meshes that always stand
// together become one, and so do all the meshes that occur once, with the ground: those move to their place in the world.
static void JoinMeshes()
{
	json& all = gltf["meshes"], kept = json::array();
	std::vector<std::string> places( all.size() );
	std::vector<int> count( all.size() );
	for (const json& node : gltf["nodes"]) if (node.contains( "mesh" ))
	{
		const int m = node["mesh"];
		places[m] += node.value( "matrix", json() ).dump() + node.value( "extensions", json() ).dump();
		count[m] += node.contains( "extensions" ) ? 2 : 1; // 2: many, see LoadInstances
	}
	std::map<std::string, int> first; // the mesh that gets the parts of the others
	for (json& node : gltf["nodes"])
	{
		if (!node.contains( "mesh" )) { kept.push_back( node ); continue; }
		const int m = node["mesh"];
		json& prims = all[m]["primitives"];
		if (node.value( "name", "" ) == "299_diffuse_119") { prims.clear(); continue; } // the birds: they would hang still in the sky
		if (count[m] == 1 && node.contains( "matrix" )) for (json& p : prims) p["matrix"] = node["matrix"];
		if (count[m] == 1) places[m] = "once", node.erase( "matrix" );
		if (node.value( "name", "" ) == "314_coateddiffuse_00") // some of its triangles are in the ground too: 1 mm lower, so the ground wins
			prims[0]["matrix"] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, -0.1, 0, 1 };
		const int to = first.insert( { places[m], m } ).first->second;
		if (to == m) { kept.push_back( node ); continue; }
		for (const json& p : prims) all[to]["primitives"].push_back( p );
		prims.clear();
	}
	gltf["nodes"] = kept;
}

struct Prepared { std::vector<Corner> corners; BLAS blas; }; // corners: three per triangle
static Prepared PrepareMesh( const json& mesh, Mesh& m, Triangle* const all, const bool build ) // all: the triangles of all meshes; several threads do this at the same time
{
	Prepared result = {};
	if (mesh["primitives"].empty()) return result; // now a part of another mesh
	std::vector<Corner>& full = result.corners;
	std::vector<bvhvec4> corners; // the same, for the BVH
	Triangle* const first = all + m.firstTriangle, * tri = first;
	for (const json& p : mesh["primitives"])
	{
		const Corners from( p );
		const uint32_t* wide = Data<uint32_t>( p["indices"] ), material = flags[p["material"].get<int>()];
		const uint16_t* narrow = gltf["accessors"][p["indices"].get<int>()]["componentType"] == 5123 ? (const uint16_t*)wide : 0;
		const std::vector<float> M = Matrix( p ); // see JoinMeshes
		const bvhvec3 X( M[0], M[1], M[2] ), Y( M[4], M[5], M[6] ), Z( M[8], M[9], M[10] ), T( M[12], M[13], M[14] );
		for (size_t n = Triangles( p ), i = 0; i < n; i++, tri++)
		{
			Corner c[3];
			for (int k = 0; k < 3; k++) c[k] = from[narrow ? narrow[i * 3 + k] : wide[i * 3 + k]];
			if (material & ALPHA) Shrink( c, material );
			for (int k = 0; k < 3; k++)
			{
				const bvhvec3 P = c[k].P, N = c[k].N;
				c[k].P = P.x * X + P.y * Y + P.z * Z + T;
				c[k].N = N.x * tinybvh_cross( Y, Z ) + N.y * tinybvh_cross( Z, X ) + N.z * tinybvh_cross( X, Y ); // right for a stretched mesh too
				tri->uv[k] = PackUV( c[k].u, c[k].v );
				corners.push_back( bvhvec4( c[k].P, 0 ) ), full.push_back( c[k] );
			}
			tri->material = material;
		}
	}
	// A mesh that lies askew has large boxes: the library knows how to turn it. The instances turn it back.
	BVH bvh;
	bvh.settings.autoOrient = true;
	bvh.Build( corners.data(), (uint32_t)corners.size() / 3 );
	m.turn = bvh.orientation;
	for (size_t i = 0; i < full.size(); i++)
	{
		Corner& c = full[i];
		c.P = tinybvh_transform_vector( c.P, m.turn ), c.N = tinybvh_transform_vector( c.N, m.turn );
		corners[i] = bvhvec4( c.P, 0 ), first[i / 3].normal[i % 3] = PackNormal( &c.N.x );
	}
	for (size_t i = 0; i < full.size(); i += 3)
	{
		const Corner* c = &full[i];
		Triangle& t = first[i / 3];
		const uint32_t size = GetMaterial( t.material ).size;
		const float u1 = c[1].u - c[0].u, v1 = c[1].v - c[0].v, u2 = c[2].u - c[0].u, v2 = c[2].v - c[0].v;
		const float area = tinybvh_length( tinybvh_cross( c[1].P - c[0].P, c[2].P - c[0].P ) );
		t.density = 0.5f * log2f( fabsf( u1 * v2 - u2 * v1 ) * (size & 0xffff) * (size >> 16) / area );
	}
	if (build) result.blas = BuildBLAS( corners, first );
	return result;
}

static void LoadMeshes()
{
	// The number of triangles first, so that the alpha bits can move to their place behind them. In this order: the scene's own, two per
	// card, what moves, and two per layer of cards.
	const json& scene = gltf["meshes"];
	size_t count = 0;
	for (const json& mesh : scene) for (const json& p : mesh["primitives"]) count += Triangles( p );
	const size_t cards = count, moving = cards + scene.size() * 6;
	count = moving;
	for (const Pose& p : poses) count += p.corners.size() / 3;
	const size_t layers = count;
	count += scene.size() * 6 * cardLayers;
	const size_t cardBits = 3 * 256 * 256 / 32; // at most, per mesh
	data.reserve( data.size() + count * 8 + scene.size() * cardBits * (1 + layerScale * layerScale * cardLayers) );
	data.insert( data.begin() + MATERIALS * 4, count * 8, 0 );
	for (size_t i = 0; i < flags.size(); i++) if (flags[i] & ALPHA) data[i * 4 + 2] += (uint32_t)count * 8; // Material::firstAlpha
	Triangle* const all = (Triangle*)(data.data() + MATERIALS * 4);
	std::map<std::string, size_t> known; // some meshes only have other colours: those share a BLAS
	std::vector<size_t> same; // per mesh, the first one with that BLAS
	uint32_t triangle = 0;
	for (const json& mesh : scene)
	{
		std::string key;
		for (const json& p : mesh["primitives"])
			key += p["attributes"].dump() + p["indices"].dump() + (flags[p["material"].get<int>()] & ALPHA ? p["material"].dump() : " ");
		const size_t i = meshes.size();
		same.push_back( key.empty() ? i : known.insert( { key, i } ).first->second );
		Mesh m = {};
		m.firstTriangle = triangle, m.cardTriangle = (uint32_t)(cards + i * 6), m.layersTriangle = (uint32_t)(layers + i * 6 * cardLayers);
		m.closer = strstr( grasses, (" " + mesh.value( "name", "" ) + " ").c_str() ) ? 1.25f : 1;
		meshes.push_back( m );
		for (const json& p : mesh["primitives"]) triangle += (uint32_t)Triangles( p );
	}
	// Many meshes at the same time, but not all: together they need a lot of memory.
	nodes.reserve( count * 2 ), tris.reserve( count * 4 );
	for (size_t first = 0, end = 0; first < meshes.size(); first = end)
	{
		while (end < meshes.size() && meshes[end].firstTriangle < meshes[first].firstTriangle + 8000000) end++;
		std::vector<Prepared> group( end - first );
		tinybvh_parallel_for( threads, (uint32_t)group.size(), [&]( uint32_t i )
		{
			group[i] = PrepareMesh( scene[first + i], meshes[first + i], all, same[first + i] == first + i );
		} );
		for (size_t i = first; i < end; i++)
		{
			const std::vector<Corner>& corners = group[i - first].corners;
			if (corners.empty()) continue;
			Mesh& m = meshes[i];
			m.blas = same[i] == i ? AddBLAS( group[i - first].blas ) : meshes[same[i]].blas;
			m.cardBlas = AddCards( m, corners, all + m.firstTriangle, all + m.cardTriangle, 1, 1 );
			m.layersBlas = AddCards( m, corners, all + m.firstTriangle, all + m.layersTriangle, layerScale, cardLayers );
		}
	}
	printf( "%zu meshes, %.1f million triangles\n", meshes.size(), count * 1e-6f );
	triangle = (uint32_t)moving;
	for (const Pose& pose : poses)
	{
		std::vector<bvhvec4> corners;
		for (size_t i = 0; i < pose.corners.size(); i++)
		{
			const Corner& c = pose.corners[i];
			Triangle& t = all[triangle + i / 3];
			t.uv[i % 3] = PackUV( c.u, c.v ), t.normal[i % 3] = PackNormal( &c.N.x ), t.material = pose.materials[i / 3];
			corners.push_back( bvhvec4( c.P, 0 ) );
		}
		Mesh m = {};
		m.blas = AddBLAS( BuildBLAS( corners, all + triangle ) ), m.firstTriangle = triangle;
		meshes.push_back( m );
		triangle += (uint32_t)corners.size() / 3;
	}
}

// The instances: one per node of the file, or many for a node with EXT_mesh_gpu_instancing. No node moves, so one TLAS will do.
static std::vector<BLASInstance> instances; // blasIdx: the mesh
static void AddInstance( const int mesh, const float* M, std::vector<BLASInstance>& list = instances ) // M: a matrix as in glTF, by column
{
	BLASInstance instance( mesh );
	const bvhmat4& turn = meshes[mesh].turn; // undone here: a rotation, so its transpose does that
	for (int i = 0; i < 16; i++)
	{
		instance.transform[i] = 0;
		for (int k = 0; k < 4; k++) instance.transform[i] += M[k * 4 + i / 4] * turn[(i & 3) * 4 + k];
	}
	instance.InvertTransform();
	bvhvec3 lo( BVH_FAR ), hi( -BVH_FAR );
	for (const Box& b : parts[meshes[mesh].blas]) for (int i = 0; i < 8; i++)
	{
		const bvhvec3 corner( i & 1 ? b.hi.x : b.lo.x, i & 2 ? b.hi.y : b.lo.y, i & 4 ? b.hi.z : b.lo.z );
		const bvhvec3 p = tinybvh_transform_point( corner, instance.transform );
		lo = tinybvh_min( lo, p ), hi = tinybvh_max( hi, p );
	}
	instance.aabbMin = lo, instance.aabbMax = hi;
	list.push_back( instance );
}

static void LoadInstances()
{
	for (const json& node : gltf["nodes"]) if (node.contains( "mesh" ))
	{
		if (!node.contains( "extensions" )) { AddInstance( node["mesh"], Matrix( node ).data() ); continue; }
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
		Instance r = { {}, mesh.blas, ~0u, k, mesh.firstTriangle };
		memcpy( (void*)r.rows, &instances[k].invTransform[0], sizeof( r.rows ) );
		records.push_back( r );
		Plant p = { instances[k].aabbMin, BVH_FAR, instances[k].aabbMax, mesh.closer,
			{ mesh.blas, mesh.layersBlas, mesh.cardBlas }, { mesh.firstTriangle, mesh.layersTriangle, mesh.cardTriangle } };
		const float* M = &instances[k].transform[0];
		float size = 0;
		for (int a = 0; a < 3; a++) size = tinybvh_max( size, mesh.size[a] * sqrtf( M[a] * M[a] + M[a + 4] * M[a + 4] + M[a + 8] * M[a + 8] ) );
		if (mesh.resolution) p.texel = size / mesh.resolution;
		plants.push_back( p );
	}
	printf( "%zu instances\n", instances.size() );
}

static void LoadSky()
{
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
			const float D[3] = { sinf( theta ) * cosf( phi ), cosf( theta ), sinf( theta ) * sinf( phi ) };
			const float w = (axis & 1 ? -1 : 1) * D[axis / 2] * sinf( theta );
			if (w > 0) sum += w * (D[1] < 0 ? bvhvec3( 0 ) : bvhvec3( sky[x + y * skyWidth] )), total += w;
		}
		light[axis] = bvhvec4( sum / total, 0 );
	}
	sky.insert( sky.end(), light, light + 6 );
}

struct Camera { bvhvec3 eye; float zoom; bvhvec3 right; float exposure; bvhvec3 up; float focus; bvhvec3 back; float time; }; // a float16 in the kernels; time: on the path

// The camera's path: a loop through these points, four seconds apart. Position and focus distance in cm; the angles are in degrees, 0 is +z.
struct Key { float x, y, z, yaw, pitch, zoom, exposure, focus; };
static const Key keys[] = { // if you change the part near the ground: the fine map of the sun's shadows in the .cl must cover it
	{ 3038, 180, -3689, -23, 2, 0.40f, 1, 900 }, { 2650, 185, -2800, -20, -3, 0.42f, 1, 800 }, { 2330, 190, -1950, -35, -4, 0.45f, 1, 700 }, // along the stone path
	{ 1550, 185, -930, -40, -5, 0.45f, 1, 600 }, { 711, 180, 66, -38, -6, 0.45f, 1, 600 }, { 150, 170, 800, -10, -8, 0.45f, 1.1f, 600 },
	{ 60, 140, 1550, 3, -12, 0.45f, 1.6f, 500 }, { 130, 130, 2150, 5, -12, 0.45f, 2.1f, 500 }, // the dock
	{ 250, 150, 3000, 15, -11, 0.45f, 2.5f, 900 }, { 300, 900, 3700, 110, -49, 0.38f, 1.7f, 2000 }, { 495, 2200, 5439, 180, -33, 0.28f, 1.45f, 4000 }, // over the pond, and up
	{ -2600, 2500, 2300, 125, -42, 0.31f, 1.45f, 3700 }, { -4200, 2800, -2000, 70, -42, 0.31f, 1.45f, 4000 }, { -2300, 2600, -4400, 30, -38, 0.32f, 1.45f, 4000 },
	{ 1300, 1700, -4900, 0, -33, 0.34f, 1.35f, 3000 }, { 3038, 900, -4300, -18, -16, 0.38f, 1.2f, 2000 } }; // down between the birches
static const float ROUND = 64; // seconds
static void Along( const float* curve, const int count, const int values, const float seconds, float* k ) // a Catmull-Rom curve, once in a round
{
	const float at = seconds / ROUND * count, t = at - floorf( at );
	const int i = (int)floorf( at ) + count;
	for (int j = 0; j < values; j++)
	{
		auto Value = [&]( const int point ) { return curve[point % count * values + j]; };
		const float a = Value( i - 1 ), b = Value( i ), c = Value( i + 1 ), d = Value( i + 2 );
		k[j] = b + 0.5f * t * (c - a + t * (2 * a - 5 * b + 4 * c - d + t * (3 * (b - c) + d - a)));
	}
}
static Camera CameraAt( const float seconds )
{
	float k[8];
	Along( &keys[0].x, sizeof( keys ) / sizeof( Key ), 8, seconds, k );
	const float yaw = k[3] * 0.0174533f, pitch = k[4] * 0.0174533f;
	const bvhvec3 back( -sinf( yaw ) * cosf( pitch ), -sinf( pitch ), -cosf( yaw ) * cosf( pitch ) );
	const bvhvec3 right = tinybvh_normalize( tinybvh_cross( bvhvec3( 0, 1, 0 ), back ) );
	return { bvhvec3( k[0], k[1], k[2] ), k[5], right, k[6], tinybvh_cross( back, right ), k[7], back, seconds - ROUND * floorf( seconds / ROUND ) };
}

// What moves is not in the scene's TLAS: it gets a small one, new for each frame, and rays only in the 8 x 8 tiles that show it.
// Where everything is depends on the time on the camera's path and nothing else, so it stands still when the camera does.
static const int across = (SCRWIDTH + 7) / 8, down = (SCRHEIGHT + 7) / 8, tiles = across * down;
static const int MOVERS = 64; // at most
static std::vector<BLASInstance> movers;
static std::vector<uint32_t> busy( tiles ); // the tiles that show them
static Instance moverRecords[MOVERS];
static bvhvec4 moverNodes[MOVERS * 4];

static float Chance( const uint32_t i ) // 0..1
{
	uint32_t h = (i + 1) * 0x9e3779b1u;
	for (int k = 0; k < 2; k++) h ^= h >> 15, h *= 0x85ebca6bu;
	return (h >> 8) * 5.9604645e-8f;
}
static void Turn( bvhvec3& a, bvhvec3& b, const float angle ) // two axes, in the plane through both
{
	const bvhvec3 old = a;
	a = cosf( angle ) * a + sinf( angle ) * b, b = cosf( angle ) * b - sinf( angle ) * old;
}
static void AddMover( const uint32_t mesh, const bvhvec3& P, const bvhvec3& x, const bvhvec3& y, const bvhvec3& z, const float size )
{
	const float M[16] = { x.x * size, x.y * size, x.z * size, 0, y.x * size, y.y * size, y.z * size, 0, z.x * size, z.y * size, z.z * size, 0, P.x, P.y, P.z, 1 };
	AddInstance( mesh, M, movers );
}

static const float flock[][3] = { { -1900, 1500, 2300 }, { -1900, 1500, 2000 }, { -1700, 1550, 2000 }, { -1500, 1600, 1800 }, { -1500, 1500, 1000 },
	{ -3000, 1150, 0 }, { -4500, 800, -1000 }, { 3300, 600, -4300 } }; // the birds circle around a point that follows this path
static bvhvec3 BirdAt( const int i, const float time )
{
	const float w = 2 * PI / ROUND, a = 4.71f + 3 * w * time;
	float k[3];
	Along( flock[0], 8, 3, time, k );
	auto Drift = [&]( const int j, const float size ) { return size * (2 * Chance( i * 8 + j ) - 1 + 0.35f * sinf( (3 + (i + j) % 4) * w * time + 6 * Chance( i * 8 + j + 3 ) )); };
	return bvhvec3( k[0] + 2500 * cosf( a ) + Drift( 0, 420 ), k[1] + 150 * sinf( a + 1 ) + Drift( 1, 130 ), k[2] + 2500 * sinf( a ) + Drift( 2, 420 ) );
}
static void AddBirds( const float time )
{
	for (int i = 0; i < 9; i++)
	{
		const bvhvec3 P = BirdAt( i, time ), before = BirdAt( i, time - 0.2f ), after = BirdAt( i, time + 0.2f );
		const bvhvec3 z = tinybvh_normalize( after - before ), force = 25.0f * (after + before - 2 * P); // cm/s2
		const bvhvec3 x = tinybvh_normalize( tinybvh_cross( bvhvec3( 0, 981, 0 ) + 1.5f * force, z ) ); // they lean into a turn
		const float beat = fmodf( 2.5f * time + 8 * Chance( i + 99 ), 8 ); // five beats, and then they glide for as long as three
		AddMover( firstBird + (beat < 5 ? (int)(beat * WINGBEAT) % WINGBEAT : 0), P, x, tinybvh_cross( z, x ), z, 0.95f + 0.15f * Chance( i + 50 ) );
	}
}

static const float POND = -80; // just above the water, so that leaves lie on it
static void AddLeaves( const float time ) // each one passes in front of the camera at its own moment, near the pond
{
	const int count = 26;
	for (int i = 0; i < count; i++)
	{
		const float moment = 20.5f + 15 * (i + Chance( i + 200 )) / count, fall = 60 + 30 * Chance( i + 300 );
		if (time < moment - 8) continue;
		const Camera c = CameraAt( moment );
		const float depth = 90 + 260 * Chance( i + 400 ), side = (Chance( i + 500 ) - 0.5f) * 1.3f * depth, up = (Chance( i + 600 ) - 0.4f) * 0.6f * depth;
		bvhvec3 P = c.eye - depth * c.back + side * c.right + up * c.up;
		const float landing = (P.y - POND) / fall, s = tinybvh_min( time - moment, landing ), high = tinybvh_min( 1.0f, (landing - s) * fall / 30 ); // on the water it lies flat
		const float swing = 3.2f + 1.5f * Chance( i + 700 ), phase = swing * s + 6 * Chance( i + 800 );
		bvhvec3 x( 1, 0, 0 ), y( 0, 1, 0 ), z( 0, 0, 1 );
		Turn( x, z, (Chance( i + 900 ) - 0.5f) * 3 * s + 6 * Chance( i + 1000 ) );
		P += s * bvhvec3( -70, -fall, 25 ) + (18 * sinf( phase )) * x + bvhvec3( 0, 5 * high * cosf( 2 * phase ), 0 ); // the wind, and from side to side
		Turn( x, y, high * 0.9f * cosf( phase ) );
		Turn( y, z, i % 3 ? high * 0.6f * sinf( 0.7f * phase ) : high * (landing - s) * 4 ); // a few turn over and over
		const float grown = tinybvh_min( 1.0f, time - moment + 8.01f ); // in its first second it grows: some start in view, far away
		AddMover( firstLeaf + i % LEAVES, P, x, y, z, (9 + 4 * Chance( i + 1100 )) * grown );
	}
}

static void AddKoi( const float time ) // it swims in a circle and passes the camera when that is near. The jump back after a round is out of sight
{
	if (!firstKoi) return;
	const float w = 2 * PI / ROUND, a = 1.7f - 1.4f * w * (time - 33), beat = 52 * time / ROUND + 0.3f * sinf( 5 * w * time ); // the tail goes faster and slower
	const bvhvec3 inward( -cosf( a ), 0, -sinf( a ) );
	bvhvec3 P = bvhvec3( 700, POND - 22 + 5 * sinf( 7 * w * time ), 3250 ) - 250.0f * inward;
	const float up = tinybvh_max( 0.0f, 1 - fabsf( time - 33.9f ) / 1.5f ); // then it comes up and touches the surface; a ring starts there, see the .cl
	P.y += 10 * up * up * (3 - 2 * up);
	AddMover( firstKoi + (int)((beat - floorf( beat )) * SWIM) % SWIM, P, inward, bvhvec3( 0, 1, 0 ), bvhvec3( -inward.z, 0, inward.x ), 85 );
	movers.back().mask = 2, movers.back().aabbMax.y = POND + 2; // light bends at the surface, so it shows higher than it is
}

// The butterflies rise from the grass, dance around each other on the right of the picture, and leave past the camera.
static bvhvec3 ButterflyAt( const int i, const float time )
{
	auto Smooth = []( const float t ) { const float c = tinybvh_max( 0.0f, tinybvh_min( 1.0f, t ) ); return c * c * (3 - 2 * c); };
	const float s = (time - 8) / 10, lead = 2.9f - 2.25f * Smooth( 3.5f * s ) - 1.3f * Smooth( 4 * s - 3 ); // seconds ahead of the camera, on its path
	const Camera c = CameraAt( time + lead );
	const float a = 4.3f * time + 0.9f * sinf( 1.7f * time ) + PI * i, r = 26 + 12 * sinf( 1.3f * time );
	const float rise = tinybvh_min( 1.0f, 4 * s ), aside = Smooth( 3 * s - 2 ), bob = 3 * sinf( 23 * time + 2 * i );
	return c.eye + (r * cosf( a ) + 120 + 110 * aside + 15 * sinf( 0.9f * time )) * c.right + (r * sinf( a )) * tinybvh_normalize( bvhvec3( c.back.x, 0, c.back.z ) )
		+ bvhvec3( 0, 14 * sinf( 0.7f * a + i ) + bob - 25 - 130 * (1 - rise) * (1 - rise), 0 );
}
static void AddButterflies( const float time )
{
	if (time > 8 && time < 19) for (int i = 0; i < 2; i++) if (firstButterfly[i])
	{
		const bvhvec3 P = ButterflyAt( i, time ), v = ButterflyAt( i, time + 0.05f ) - ButterflyAt( i, time - 0.05f );
		const bvhvec3 z = tinybvh_normalize( v + bvhvec3( 0, 0.35f * tinybvh_length( v ), 0 ) ), x = tinybvh_normalize( tinybvh_cross( bvhvec3( 0, 1, 0 ), z ) );
		const float beat = 0.5f + 0.5f * sinf( 46 * time + 9 * sinf( 2.1f * time + 3 * i ) + i ); // 7 times per second, but not evenly
		AddMover( firstButterfly[i] + (int)(beat * (FLAP - 0.01f)), P, x, tinybvh_cross( z, x ), z, 13 );
		movers.back().mask = 5; // 4: stays sharper
	}
}

static uint32_t MoveLife( const Camera& camera ) // fills moverNodes, moverRecords and busy; returns the number of busy tiles
{
	static std::vector<char> mark;
	mark.assign( tiles, 0 ), movers.clear();
	AddBirds( camera.time ), AddLeaves( camera.time ), AddKoi( camera.time ), AddButterflies( camera.time );
	uint32_t count = 0, visible = 0;
	for (const BLASInstance& m : movers)
	{
		// The part of the screen that shows its box. Nothing comes closer than 5 cm; a box may stick through that plane.
		float x[8], y[8], z[8], nearest = BVH_FAR, farthest = 0, x0 = BVH_FAR, y0 = BVH_FAR, x1 = -BVH_FAR, y1 = -BVH_FAR;
		for (int i = 0; i < 8; i++)
		{
			const bvhvec3 v = bvhvec3( i & 1 ? m.aabbMax.x : m.aabbMin.x, i & 2 ? m.aabbMax.y : m.aabbMin.y, i & 4 ? m.aabbMax.z : m.aabbMin.z ) - camera.eye;
			x[i] = tinybvh_dot( v, camera.right ), y[i] = -tinybvh_dot( v, camera.up ), z[i] = -tinybvh_dot( v, camera.back );
			nearest = tinybvh_min( nearest, z[i] ), farthest = tinybvh_max( farthest, z[i] );
		}
		if (farthest < 5) continue;
		for (int i = 0; i < 16; i++)
		{
			const float scale = 0.5f * SCRHEIGHT / camera.zoom / (nearest < 5 && i < 8 ? 5 : tinybvh_max( z[i & 7], 5.0f ));
			x0 = tinybvh_min( x0, x[i & 7] * scale ), x1 = tinybvh_max( x1, x[i & 7] * scale );
			y0 = tinybvh_min( y0, y[i & 7] * scale ), y1 = tinybvh_max( y1, y[i & 7] * scale );
		}
		auto Tile = []( const float at, const int size, const int last ) { return (int)floorf( tinybvh_max( -1.0f, tinybvh_min( (float)last, (at + size / 2) / 8 ) ) ); };
		const int tx0 = tinybvh_max( 0, Tile( x0, SCRWIDTH, across ) ), tx1 = tinybvh_min( across - 1, Tile( x1, SCRWIDTH, across ) );
		const int ty0 = tinybvh_max( 0, Tile( y0, SCRHEIGHT, down ) ), ty1 = tinybvh_min( down - 1, Tile( y1, SCRHEIGHT, down ) );
		if (tx0 > tx1 || ty0 > ty1 || visible == MOVERS) continue;
		for (int j = ty0; j <= ty1; j++) for (int i = tx0; i <= tx1; i++)
		{
			const int tile = i + j * across;
			if (!mark[tile]) mark[tile] = 1, busy[count++] = tile;
		}
		movers[visible++] = BLASInstance( m );
	}
	if (!visible) return 0;
	static BVH bvh;
	static BVH_GPU top;
	bvh.settings.keepSplitting = true; // one per leaf
	bvh.Build( []( const uint32_t i, bvhvec3& lo, bvhvec3& hi, void* ) { lo = movers[i].aabbMin, hi = movers[i].aabbMax; }, visible );
	top.ConvertFrom( bvh );
	memcpy( (void*)moverNodes, top.bvhNode, tinybvh_min( top.usedNodes, (uint32_t)MOVERS ) * 64 );
	for (uint32_t i = 0; i < visible; i++)
	{
		const BLASInstance& m = movers[bvh.primIdx[i]];
		moverRecords[i] = { {}, meshes[m.blasIdx].blas, m.mask, i, meshes[m.blasIdx].firstTriangle };
		memcpy( (void*)moverRecords[i].rows, &m.invTransform[0], sizeof( moverRecords[i].rows ) );
	}
	return count;
}

// The GPU side. The kernels, in the order of a frame; tracePaused is 'trace' for a paused picture.
static tinyocl::Kernel* pick = 0, * find = 0, * trace = 0, * tracePaused = 0, * resolve = 0, * life = 0, * specks = 0, * discs = 0, * show = 0, * fillBounce = 0;
static std::string options; // for all of them
static std::vector<tinyocl::Buffer*> scene; // the TLAS, its instances, the BLASes, their nodes, their triangles, data, texels, sky
static tinyocl::Buffer* plantBuffer = 0;
static tinyocl::Buffer* skyGrid = 0, * sunMap = 0, * bounce = 0; // the light that is computed at the start
static tinyocl::Buffer* hits = 0, * hitRecords = 0, * samples = 0, * noise = 0, * rays = 0; // rays: how many per pixel, for each 8 x 4 pixels
static tinyocl::Buffer* picture[2], * counts[2]; // this picture and the previous one
static tinyocl::Buffer* total = 0; // of a paused picture
static tinyocl::Buffer* moverNodeBuffer = 0, * moverBuffer = 0, * busyBuffer = 0, * shown = 0; // shown: the picture with all that moves in it
static tinyocl::Buffer* largest = 0, * imageBuffer = 0;
static tinyocl::Buffer* texture = 0; // where 'show' puts the picture if it stays on the GPU; else that is imageBuffer
#define PASSES 3 // as in the kernels
static const int PIXELS = SCRWIDTH * SCRHEIGHT, SPECKS = 1600; // SPECKS: of dust, and insects
static std::vector<uint32_t> image( PIXELS );
static float cardTexel = 0.5f; // a plant is drawn with three cards if their texels are smaller than this many pixels
static float layerTexel = 1; // and with layers of cards if those texels are smaller than this; not in a paused picture
static int frame = 0;
static Camera lastCamera;

template <class T> static void Upload( std::vector<T>& v, const uint32_t type = tinyocl::Buffer::READONLY | tinyocl::Buffer::DEVICEONLY ) // and free it here
{
	if (v.empty()) v.resize( 16 );
	const uint32_t bytes = (uint32_t)(v.size() * sizeof( T ));
	scene.push_back( new tinyocl::Buffer( bytes, v.data(), type ) );
	std::vector<T>().swap( v );
}

#ifdef TINY_OCL_GLINTEROP
static HWND window = 0;
static HDC windowDC = 0;
typedef BOOL( WINAPI* SwapInterval )(int);
static SwapInterval swapInterval = 0;
static bool InitCL() // together with OpenGL, if there is a window and one GPU does both
{
	EnumThreadWindows( GetCurrentThreadId(), []( HWND w, LPARAM ) { if (IsWindowVisible( w )) window = w; return (BOOL)!window; }, 0 );
	DisableProcessWindowsGhosting(); // or a click while the demo loads turns the window white
	PIXELFORMATDESCRIPTOR format = { sizeof( format ), 1, PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER, PFD_TYPE_RGBA, 32 };
	if (window)
	{
		RECT r = { 0, 0, SCRWIDTH, SCRHEIGHT }; // one pixel of the screen for each of the picture: on a screen set to 125%, fenster's larger window would blur it
		AdjustWindowRectEx( &r, GetWindowLong( window, GWL_STYLE ), FALSE, GetWindowLong( window, GWL_EXSTYLE ) );
		SetWindowPos( window, 0, 0, 0, r.right - r.left, r.bottom - r.top, SWP_NOMOVE | SWP_NOZORDER );
		windowDC = GetDC( window ), SetPixelFormat( windowDC, ChoosePixelFormat( windowDC, &format ), &format );
		wglMakeCurrent( windowDC, wglCreateContext( windowDC ) );
	}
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
		if ((swapInterval = (SwapInterval)wglGetProcAddress( "wglSwapIntervalEXT" ))) swapInterval( 0 ); // don't wait for the screen
		return true;
	}
	wglMakeCurrent( 0, 0 );
	return tinyocl::Kernel::InitCL();
}
#ifdef VSYNC
static float Sync() // from now on each frame stays on the screen for the same time, at least 0.03 seconds. Returns that time, or 0 if it can't
{
	static HMONITOR known = 0;
	static float period = 0;
	const HMONITOR current = MonitorFromWindow( window, MONITOR_DEFAULTTONEAREST );
	if (current == known) return period; // the rest takes 10 ms
	known = current, period = 0;
	MONITORINFOEXA monitor;
	DEVMODEA mode = {};
	monitor.cbSize = sizeof( monitor ), mode.dmSize = sizeof( mode );
	if (!swapInterval || !GetMonitorInfoA( current, &monitor )) return 0;
	if (!EnumDisplaySettingsA( monitor.szDevice, ENUM_CURRENT_SETTINGS, &mode ) || mode.dmDisplayFrequency < 30) return 0;
	const int refreshes = (int)ceilf( mode.dmDisplayFrequency * 0.03f );
	if (swapInterval( refreshes )) period = refreshes / (float)mode.dmDisplayFrequency;
	return period;
}
#endif
static void Show( const uint32_t* pixels = 0 ) // the texture, in the whole window; with these pixels, if there are any
{
	if (!texture) return; // fenster shows the picture
	if (pixels) glTexSubImage2D( GL_TEXTURE_2D, 0, 0, 0, SCRWIDTH, SCRHEIGHT, GL_BGRA_EXT, GL_UNSIGNED_BYTE, pixels );
	RECT r;
	GetClientRect( window, &r ), glViewport( 0, 0, r.right, r.bottom ), glBegin( GL_TRIANGLE_STRIP );
	for (int i = 0; i < 4; i++) glTexCoord2i( i & 1, i >> 1 ), glVertex2i( (i & 1) * 2 - 1, 1 - (i >> 1) * 2 );
	glEnd(), SwapBuffers( windowDC );
	ValidateRect( window, 0 ); // so fenster doesn't paint over it
}
#else
static bool InitCL() { return tinyocl::Kernel::InitCL(); }
static void Show( const uint32_t* = 0 ) {}
#if defined VSYNC && !defined EXPORT_FRAMES
static float Sync() { return 0; }
#endif
#endif

void Init()
{
	if (!InitCL()) printf( "no OpenCL GPU found\n" ), exit( 1 );
	hardware = tinyocl::Kernel::isRDNA4;
}

static const uint32_t cells = 220 * 92 * 220; // of the grid with the light from the sky; GRID in the kernels
static void PrepareKernels() // and the light that comes straight from the sky and the sun
{
	auto Define = []( const char* name, const size_t value ) { options += std::string( "#define " ) + name + " " + std::to_string( value ) + "\n"; };
	Define( "STACK_SIZE", 64 ), Define( "WIDTH", SCRWIDTH ), Define( "HEIGHT", SCRHEIGHT ), Define( "INSTANCES", plants.size() );
	Define( "SKY_WIDTH", skyWidth ), Define( "SKY_HEIGHT", skyHeight ), Define( "TO_TEXTURE", texture ? 1 : 0 );
	if (hardware) Define( "BLAS_AMD_HW_CWBVH8", 1 ); else Define( "BLAS_AILALAINE", 1 ), Define( "TINYBVH_TRIANGLE_DATA", 1 );
	const std::string code = Find( "examples_new/demo_landscape_gpu.cl" );
	auto Create = [&]( const char* name, const char* more = "" ) { return new tinyocl::Kernel( code.c_str(), name, (options + more).c_str() ); };
	tinyocl::Kernel* fillSky = Create( "fill_sky" ), * fillSun = Create( "fill_sun" );
	tinyocl::Buffer** s = scene.data();
	const uint32_t sunSize = 8192; // two maps of the sun's shadows, with as many texels each
	skyGrid = new tinyocl::Buffer( cells ), sunMap = new tinyocl::Buffer( sunSize * sunSize * 8 ), skyGrid->Clear();
	// In parts: Windows stops a kernel that runs for seconds.
	for (int i = 0; i < 85; i++)
	{
		fillSky->SetArguments( s[0], s[1], s[2], s[3], s[4], s[5], skyGrid, i );
		fillSky->Run( (cells + 63) & ~63, 64 ), clFinish( tinyocl::Kernel::GetQueue() );
	}
	for (uint32_t i = 0; i < 128; i++)
	{
		fillSun->SetArguments( s[0], s[1], s[2], s[3], s[4], s[5], sunMap, i * sunSize * 128 );
		fillSun->Run( sunSize * 128, 64 ), clFinish( tinyocl::Kernel::GetQueue() );
	}
	delete fillSky, delete fillSun;
	fillBounce = Create( "fill_bounce" );
	pick = Create( "pick" ), find = Create( "find", "#define TINYBVH_SHARED_WALK\n#define TINYOCL_NV_MAXRREGCOUNT 64\n" ); // with 64 registers, more rays run at once
	trace = Create( "trace" ), tracePaused = Create( "trace", "#define STILL 1\n" ), resolve = Create( "resolve" );
	life = Create( "life" ), specks = Create( "specks" ), discs = Create( "discs" ), show = Create( "show" );
}

static void LoadScene()
{
	std::ifstream( Find( folder + "landscape_extended.gltf" ) ) >> gltf;
	std::ifstream file( Find( folder + "landscape.bin" ), std::ios::binary | std::ios::ate );
	binary.resize( (size_t)file.tellg() );
	file.seekg( 0 ), file.read( binary.data(), binary.size() );
	data.resize( MATERIALS * 4 );
	JoinMeshes(), LoadMaterials(), MakeLife(), LoadMeshes(), LoadInstances(), LoadSky();
	std::vector<char>().swap( binary );
	std::vector<bvhvec4> top( (bvhvec4*)tlas.bvhNode, (bvhvec4*)(tlas.bvhNode + tlas.usedNodes) );
	size_t bytes = 0;
	for (size_t b : { top.size() * 16, records.size() * 64, nodes.size() * 16, tris.size() * 16, data.size() * 4, texels.size() * 4, sky.size() * 16 }) bytes += b;
	printf( "On the GPU: %.2f GB\n", bytes * 1e-9f );
	for (size_t n = records.size(), i = 0; i < n * 3; i++) records.push_back( Instance( records[i] ) ); // four sets, see the kernel 'pick'
	plantBuffer = new tinyocl::Buffer( (uint32_t)(plants.size() * sizeof( Plant )), plants.data(), tinyocl::Buffer::READONLY | tinyocl::Buffer::DEVICEONLY );
	Upload( top ), Upload( records, tinyocl::Buffer::DEVICEONLY ), Upload( blasses ), Upload( nodes ), Upload( tris ), Upload( data ), Upload( texels ), Upload( sky );
	for (int i = 0; i < 2; i++) picture[i] = new tinyocl::Buffer( PIXELS * 16 ), counts[i] = new tinyocl::Buffer( PIXELS * 4 );
	const uint32_t places = tiles * 64 * PASSES * 2 * 2; // per pixel: two samples in each pass, each with a reflection
	hits = new tinyocl::Buffer( places * 16, 0, tinyocl::Buffer::DEVICEONLY ), hitRecords = new tinyocl::Buffer( places * 4, 0, tinyocl::Buffer::DEVICEONLY );
	samples = new tinyocl::Buffer( PIXELS * 16 ), total = new tinyocl::Buffer( PIXELS * 16 ), noise = new tinyocl::Buffer( PIXELS * 4 );
	rays = new tinyocl::Buffer( tiles * 2 ), memset( rays->GetHostPtr(), 2, tiles * 2 ), rays->CopyToDevice();
	moverNodeBuffer = new tinyocl::Buffer( sizeof( moverNodes ), moverNodes ), moverBuffer = new tinyocl::Buffer( sizeof( moverRecords ), moverRecords );
	busyBuffer = new tinyocl::Buffer( tiles * 4, busy.data() ), shown = new tinyocl::Buffer( PIXELS * 16 );
	largest = new tinyocl::Buffer( tiles * 4 ), imageBuffer = new tinyocl::Buffer( PIXELS * 4, image.data() );
	PrepareKernels();
}

static void PrepareLight() // the light that bounces; this does not change either
{
	bounce = new tinyocl::Buffer( cells / 4 * 16 ), bounce->Clear(); // an eighth of the cells, with two values
	tinyocl::Buffer** s = scene.data();
	tinyocl::Buffer* before = new tinyocl::Buffer( cells / 4 * 16 );
	for (int slices : { 30, 30, 85 }) // three bounces
	{
		std::swap( before, bounce ), bounce->Clear();
		for (int i = 0; i < slices; i++)
		{
			fillBounce->SetArguments( s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7], skyGrid, sunMap, before, bounce, i );
			fillBounce->Run( (cells / 4 + 63) & ~63, 64 ), clFinish( tinyocl::Kernel::GetQueue() );
		}
	}
	delete before, delete fillBounce;
}

// Noisy places get more rays, as many as there is time for: 'effort' goes up slowly while the GPU needs less than 'frameTime' for a frame,
// and down when it needs more. In small steps, so that the picture does not go back and forth between calm and noisy.
static float frameTime = 33; // ms; with VSYNC, Tick adapts it to the screen
static float effort = 20; // the start: about two rays per pixel
static float gpuTime = 0; // of the last frame, in ms
static void Steer()
{
	float step = tinybvh_max( 0.95f, tinybvh_min( 1.02f, powf( frameTime / gpuTime, 0.2f ) ) );
	if (gpuTime > frameTime * 1.05f) step = tinybvh_max( 0.8f, frameTime / gpuTime ); // much too slow: at once
	effort = tinybvh_max( 1.0f, tinybvh_min( 200.0f, effort * step ) );
}

static void Render( const Camera& camera, const int still = 0 ) // still: 0, or how many frames the camera has been standing still, this one too
{
	tinyocl::Buffer** s = scene.data();
	if (frame == 0) lastCamera = camera;
	const int now = frame & 1, before = 1 - now;
	cl_event first = 0, blurred = 0, last = 0;
	pick->SetArguments( plantBuffer, s[1], camera, cardTexel, still ? 0 : layerTexel );
	pick->Run( plants.size() * 4, 0, 0, &first );
	find->SetArguments( s[0], s[1], s[2], s[3], s[4], s[5], hits, hitRecords, rays, camera, frame, still );
	find->Run( tiles * 64, 64 );
	tinyocl::Kernel* shade = still ? tracePaused : trace;
	for (int pass = 0; pass < (still ? 1 : PASSES); pass++) // each shades up to two samples per pixel, where there are that many
	{
		shade->SetArguments( s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7], skyGrid, sunMap, bounce, samples, hits, hitRecords, rays, camera, frame, pass, noise );
		shade->Run( tiles * 64, 64 );
	}
	resolve->SetArguments( samples, picture[before], counts[before], picture[now], counts[now], total, rays, noise, camera, lastCamera, still );
	resolve->Run( PIXELS );
	// What moves goes into a copy: the next frame starts from the picture without it, so nothing that moves leaves a trail.
	clEnqueueCopyBuffer( tinyocl::Kernel::GetQueue(), *picture[now]->GetDevicePtr(), *shown->GetDevicePtr(), 0, 0, PIXELS * 16, 0, 0, 0 );
	if (const uint32_t count = MoveLife( camera ))
	{
		moverNodeBuffer->CopyToDevice(), moverBuffer->CopyToDevice(), busyBuffer->CopyToDevice();
		life->SetArguments( moverNodeBuffer, moverBuffer, s[2], s[3], s[4], s[5], s[6], s[7], skyGrid, sunMap, bounce, busyBuffer, picture[now], shown, camera );
		life->Run( count * 64, 64 );
	}
	specks->SetArguments( sunMap, picture[now], shown, camera ), specks->Run( SPECKS );
	discs->SetArguments( shown, noise, largest, rays, camera, effort ), discs->Run( tiles, 0, 0, &blurred );
	show->SetArguments( shown, largest, texture ? texture : imageBuffer, camera ), show->Run( PIXELS, 0, 0, &last );
	if (texture) clFinish( tinyocl::Kernel::GetQueue() ); else imageBuffer->CopyFromDevice(); // also waits for the kernels
	// The time that this took. Before 'show', the GPU may wait for the screen: that doesn't count.
	auto Time = []( const cl_event e, const cl_profiling_info what ) { cl_ulong t = 0; clGetEventProfilingInfo( e, what, 8, &t, 0 ); return t; };
	gpuTime = (Time( blurred, CL_PROFILING_COMMAND_END ) - Time( first, CL_PROFILING_COMMAND_START ) +
		Time( last, CL_PROFILING_COMMAND_END ) - Time( last, CL_PROFILING_COMMAND_START )) * 1e-6f;
	clReleaseEvent( first ), clReleaseEvent( blurred ), clReleaseEvent( last );
	if (!still) Steer();
	lastCamera = camera, frame++;
}

#ifdef EXPORT_FRAMES
static bool SavePNG( const std::string& name )
{
	std::vector<unsigned char> raw, png = { 0x89, 'P', 'N', 'G', '\r', '\n', 0x1a, '\n' };
	for (int y = 0; y < SCRHEIGHT; y++)
	{
		raw.push_back( 1 ); // each byte minus the one of the pixel on the left: smaller files
		for (int x = 0; x < SCRWIDTH; x++) for (int shift = 16; shift >= 0; shift -= 8)
			raw.push_back( (unsigned char)((image[x + y * SCRWIDTH] >> shift) - (x ? image[x - 1 + y * SCRWIDTH] >> shift : 0)) );
	}
	uLongf size = compressBound( (uLong)raw.size() );
	std::vector<unsigned char> packed( size );
	compress2( packed.data(), &size, raw.data(), (uLong)raw.size(), 6 ), packed.resize( size );
	auto Number = [&]( const uint32_t v ) { for (int i = 24; i >= 0; i -= 8) png.push_back( (unsigned char)(v >> i) ); };
	auto Chunk = [&]( const char* type, const std::vector<unsigned char>& d )
	{
		Number( (uint32_t)d.size() );
		const size_t start = png.size();
		png.insert( png.end(), type, type + 4 ), png.insert( png.end(), d.begin(), d.end() );
		Number( (uint32_t)crc32( 0, png.data() + start, (uInt)(png.size() - start) ) );
	};
	Chunk( "IHDR", { 0, 0, SCRWIDTH >> 8, SCRWIDTH & 255, 0, 0, SCRHEIGHT >> 8, SCRHEIGHT & 255, 8, 2, 0, 0, 0 } ); // 8 bits, RGB
	Chunk( "IDAT", packed ), Chunk( "IEND", {} );
	std::ofstream file( name, std::ios::binary );
	file.write( (const char*)png.data(), (std::streamsize)png.size() ), file.close();
	return !file.fail();
}
static bool ExportFrame( const int i ) // false after the last one
{
	if (i >= (int)(ROUND * 30)) return false;
	Render( CameraAt( i / 30.0f ) );
	if (i < 0) return true; // the frames before the first one: a frame needs the pictures of the previous ones
	char name[32];
	snprintf( name, sizeof( name ), "/frame_%04i.png", i );
	std::filesystem::create_directories( EXPORT_FRAMES );
	if (!SavePNG( std::string( EXPORT_FRAMES ) + name )) printf( "can't write %s%s\n", EXPORT_FRAMES, name ), exit( 1 );
	return true;
}
#endif

static void Title( uint32_t* buf, const bool on ) // while the demo loads: an image in the middle of a black window, or only black
{
	memset( buf, 0, PIXELS * 4 );
	int w = 0, h = 0, n;
	stbi_uc* p = on ? stbi_load( Locate( "testdata/tinybvh.png" ).c_str(), &w, &h, &n, 3 ) : 0;
	for (int i = 0; p && i < w * h; i++)
		buf[(SCRWIDTH - w) / 2 + i % w + ((SCRHEIGHT - h) / 2 + i / w) * SCRWIDTH] = (p[i * 3] << 16) + (p[i * 3 + 1] << 8) + p[i * 3 + 2];
	stbi_image_free( p );
	Show( buf );
}

void Tick( float deltaTime, fenster& f, uint32_t* buf ) // deltaTime: seconds since the previous frame
{
	static int step = 0; // the demo loads in the first few frames; the ones in between let the window show the title
	if (step < 8)
	{
		if (step == 0) Title( buf, true );
		if (step == 3) LoadScene(), Title( buf, false ); // black for the last second or two
		if (step == 6) PrepareLight();
		step++;
		return;
	}
#ifdef EXPORT_FRAMES
	static int next = -8;
	if (!ExportFrame( next++ )) exit( 0 );
#else
#ifdef VSYNC
	static float average = 0;
	const float period = Sync(); // in each frame: the window can move to another screen
	if (period > 0) frameTime = period * 1000 - 1.5f; // a slower frame is no problem: the driver has the next picture ready
	average += 0.1f * (deltaTime - average);
	if (average < period * 1.1f) deltaTime = period; // even steps, unless the GPU can't keep up
#endif
	static float time = 0;
	static int still = 0, up = 2; // up: how many frames the spacebar has been up. One can be the system's repeat of a key that is down
	if (f.keys[' '] && up > 1) still = still ? 0 : 1; else if (still) still++;
	up = f.keys[' '] ? 0 : up + 1;
	if (!still) time += deltaTime;
	Render( CameraAt( time ), still );
	Show();
#endif
	if (!texture) memcpy( buf, image.data(), PIXELS * 4 );
}

void Shutdown() {}
