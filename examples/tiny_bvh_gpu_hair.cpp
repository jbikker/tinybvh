// This example renders hair on the GPU with tinybvh::BVH_Hair: each hair is a cubic Bezier curve, which BVH_Hair cuts
// into capsules (two end spheres and their tangent cone) under a 4-wide BVH. The buffers come straight from its
// read-only accessors and are traced by kernels/traverse_hair.cl, included by kernels/hairviewer.cl.
//
// The viewer shows white hair and a grey bunny body on the Crater City landscape under the sky_15 skydome: one path
// per pixel per frame with cosine-weighted diffuse bounces, jittered primary rays, accumulated while the camera stands
// still. Sky light (HAIR_LIGHTING in kernels/hairviewer.cl):
// - light 1: the hair is lit through its sky visibility, baked per hair piece (terrain and body block the sky). Little
//   noise from the first frames, but it converges to a slightly different image.
// - light 0: the bounce rays find the sky themselves; the reference image, slower to converge.
// - light 2, the viewer's default: light 1 first, then light 0 from a fresh start, shown once it is the cleaner one.
// The first run writes BVH_Hair's cache file (BVH_Hair::Save, cache/hair_*.hairbvh) and the baked visibility next to
// it (*.vis); later runs load both. Delete them to rebuild. Research variants, hit checks and timing:
// tools/research/hairbench.cpp. Terrain: "Crater City - Terrain" by artfromheath, CC-BY-4.0
// (https://sketchfab.com/3d-models/crater-city-terrain-0bdacc08da824abda64701698dd5cdd1).
//
// Command line (no arguments: interactive viewer of the randomized bunny fur; WASD RF and the arrow keys move, 1-3
// pick a view, L the light mode):
//   [gpu <vendor>] [model <file>] [light <0|1|2>] [terrain <0|1>] [render] <hairx:k | hairc:k> ...: BVH_Hair, explicit
//       or compact storage, at most k pieces per leaf (default hairx:2); models: TBHR .bin (pbrt's bunny fur), Cem
//       Yuksel's .hair, the old strand .data files; light: as above (default 2 in the viewer, 0 for render); terrain:
//       the landscape (default 1 in the viewer, 0 for render); gpu: the OpenCL platform by vendor, e.g. AMD (default:
//       the first one)
//   [..] render <variant> <frames> [bounces [exposure [skylight [reference]]]]   headless, per view: frame time and
//       convergence (RMSE against the last frame), and against <reference><view>.ppm if given; writes cache/render<view>.ppm

#define FENSTER_APP_IMPLEMENTATION
#define SCRWIDTH 1280
#define SCRHEIGHT 720
#include "external/fenster.h" // https://github.com/zserge/fenster

// This application uses tinybvh - And this file will include the implementation.
#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
using namespace tinybvh;

// This application uses tinyocl - And this file will include the implementation.
#define TINY_OCL_IMPLEMENTATION
#include "tiny_ocl.h"

// Other includes
#include <fstream>
#include <vector>
#include <chrono>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <string>
#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_JPEG
#ifdef _MSC_VER
#pragma warning( push )
#pragma warning( disable: 4100 ) // unreferenced parameter, inside stb_image at /W4
#endif
#include "external/stb_image.h" // https://github.com/nothings/stb
#ifdef _MSC_VER
#pragma warning( pop )
#endif

// View pyramid for a pinhole camera
struct View { bvhvec4 eye, view; };
static View views[] = { // bunny fur; other models get views from their bounds
	{ bvhvec4( -1.94f, 13.7f, 21.4f, 0 ), bvhvec4( 0.08f, -6.56f, -21.4f, 0 ) }, // pbrt's camera, moved closer (the view here is wider)
	{ bvhvec4( -1.0f, 9.0f, 9.0f, 0 ), bvhvec4( 0.08f, -2.0f, -10.0f, 0 ) }, // close-up
	{ bvhvec4( -24.0f, 9.0f, 0.5f, 0 ), bvhvec4( 1.0f, -0.05f, 0, 0 ) }, // grazing, along the bunny's side
};
constexpr int viewCount = sizeof( views ) / sizeof( View );
// The bunny on the landscape: the terrain spot that lands under its feet, the terrain's scale, and views
static const bvhvec3 terrainSpot( 14.9f, 14.19f, 12.0f ); // a flat spot near the middle: the edges stay out of view
static const float terrainScale = 3.0f;
static const View terrainViews[viewCount] = {
	{ bvhvec4( -14.0f, 8.0f, 40.0f, 0 ), bvhvec4( 14.0f, -2.5f, -40.0f, 0 ) }, // low and wide: the bunny in the snow, hills behind
	// close-up and grazing as above
	{ bvhvec4( -1.0f, 9.0f, 9.0f, 0 ), bvhvec4( 0.08f, -2.0f, -10.0f, 0 ) },
	{ bvhvec4( -24.0f, 9.0f, 0.5f, 0 ), bvhvec4( 1.0f, -0.05f, 0, 0 ) },
};
struct RenderData { bvhvec4 eye, view, p0, p1, p2; } rd;

// Camera pyramid from eye and view direction
void SetView( const bvhvec4 eye, const bvhvec4 view )
{
	rd.eye = eye, rd.view = tinybvh_normalize( view );
	const bvhvec3 right = tinybvh_normalize( tinybvh_cross( rd.view, bvhvec3( 0, 1, 0 ) ) ), up = 0.8f * tinybvh_cross( right, rd.view );
	const bvhvec3 C = rd.eye + 1.2f * rd.view;
	rd.p0 = C - right + up, rd.p1 = C + right + up, rd.p2 = C - right - up;
}

// The hair: 4 Bezier control points per curve (radius in w), its BVH_Hair, and the GPU side
static std::vector<bvhvec4> bezier;
static uint32_t curveCount = 0;
static BVH_Hair hair; // the buffers below point into it
static Buffer* hairNodes = 0, * hairPieces = 0, * hairCurves = 0;

// Bunny body and terrain (triangles in leaf order, 4-wide nodes), skydome, frame buffers
static std::vector<bvhvec4> meshSoup; // 3 vertices per triangle
static Buffer* meshNodes = 0, * meshTris = 0, * skyBuf = 0, * irrBuf = 0, * visBuf = 0;
// The terrain's texture: texels linear, packed as the kernel's body_albedo reads them; UVs, 6 floats per triangle of
// meshSoup (zeros for the body); texSize: width in the low 16 bits, height in the high 16
static std::vector<uint32_t> texels;
static std::vector<float> meshUV;
static uint32_t texSize = 0;
static Buffer* texBuf = 0, * uvBuf = 0;
static int skyW = 0, skyH = 0;
static int lighting = -1; // 0: sky rays, 1: baked hair visibility (HAIR_LIGHTING in kernels/hairviewer.cl), 2: hybrid; -1: the default
static int terrain = -1; // 1: the bunny on the Crater City landscape; -1: the default
static Kernel* renderKernel[2] = {}; // Render with HAIR_LIGHTING 0 and 1
static Buffer* accum[2] = {}, * pixels[2] = {}; // per HAIR_LIGHTING
static std::string hairCache; // BVH_Hair's cache file; the baked visibility is cached next to it
static uint32_t frame = 0; // frames since the last restart (light 2: both phases)
// light 2: light 1 for HYBRID_L1 frames, then light 0 from a fresh start while light 1's last image stays on screen;
// after HYBRID_L0 frames light 0's error is below light 1's in all three views (lisa-001), and it fades in.
constexpr uint32_t HYBRID_L1 = 64, HYBRID_L0 = 128, HYBRID_FADE = 16;
static float exposure = 1.5f;
static int bounces = 3; // diffuse bounces per path; the last one is a shadow ray to the sky
static float skyLight = 2.5f; // scale on the sky as a light source (brighter hair); the visible sky is not scaled

// pbrt bunny fur: one cubic Bezier per strand, diameter linear from width0 to width1, and the bunny mesh.
void LoadBunnyFur( const char* file, const float scale )
{
	std::fstream s{ file, s.binary | s.in };
	char magic[4];
	uint32_t version, ppc, vertCount, triCount;
	float width0, width1;
	s.read( magic, 4 ), s.read( (char*)&version, 4 ), s.read( (char*)&curveCount, 4 ), s.read( (char*)&ppc, 4 );
	s.read( (char*)&width0, 4 ), s.read( (char*)&width1, 4 ), s.read( (char*)&vertCount, 4 ), s.read( (char*)&triCount, 4 );
	if (!s || memcmp( magic, "TBHR", 4 ) || version != 1 || ppc != 4) { printf( "%s: not a TBHR v1 file\n", file ); exit( 1 ); }
	std::vector<bvhvec3> P( curveCount * 4 );
	s.read( (char*)P.data(), curveCount * 4 * sizeof( bvhvec3 ) );
	const float r0 = 0.5f * width0 * scale, r1 = 0.5f * width1 * scale;
	const float radius[4] = { r0, r0 + (r1 - r0) / 3, r0 + 2 * (r1 - r0) / 3, r1 }; // linear in t
	for (uint32_t i = 0; i < curveCount * 4; i++) bezier.push_back( bvhvec4( P[i] * scale, radius[i & 3] ) );
	// the bunny body, in the same object space
	std::vector<bvhvec3> V( vertCount );
	std::vector<uint32_t> idx( triCount * 3 );
	s.read( (char*)V.data(), vertCount * sizeof( bvhvec3 ) ), s.read( (char*)idx.data(), triCount * 12 );
	if (!s) { printf( "%s: mesh data missing\n", file ); exit( 1 ); }
	meshSoup.resize( triCount * 3 );
	for (uint32_t i = 0; i < triCount * 3; i++) meshSoup[i] = bvhvec4( V[idx[i]] * scale, 0 );
	printf( "%s: %u curves, body %u triangles\n", file, curveCount, triCount );
}

// Terrain from a TBLB blob (tools/gltf2blob, read as LoadBlob in tiny_bvh_viewer.cpp): moved so that 'spot' lands
// under the bunny's feet at the origin, then scaled. A textured triangle gets bits 30-31 = 10 in its first vertex's w
// and its UVs in meshUV; the kernel fetches the texture at the hit. 'jpeg' is the full-size texture (4096 x 4096),
// used instead of the blob's 2048 x 2048 copy when it loads. An untextured triangle keeps its material colour per
// vertex (linear RGB 10:10:10, bits 30-31 = 01); the body keeps 0: grey.
// "Crater City - Terrain" by artfromheath, CC-BY-4.0 (testdata/cratercity/license.txt).
void LoadTerrain( const char* file, const char* jpeg, const bvhvec3 spot, const float scale )
{
	std::fstream s{ file, s.binary | s.in };
	uint32_t hdr[6]; // magic "TBLB", version, triCount, materialCount, textureCount, texelCount
	if (!s.read( (char*)hdr, sizeof( hdr ) ) || hdr[0] != 0x424c4254 || hdr[1] != 1) { printf( "%s: not a TBLB v1 blob\n", file ); exit( 1 ); }
	struct Material { uint32_t color; int32_t texture; uint32_t flags; float opacity; };
	struct Texture { uint32_t width, height, firstTexel, pad; };
	const size_t first = meshSoup.size(), n = hdr[2];
	meshSoup.resize( first + n * 3 ), meshUV.resize( (first + n * 3) * 2 ); // the body's UVs stay 0
	std::vector<Material> mats( hdr[3] );
	std::vector<Texture> texs( hdr[4] );
	std::vector<uint32_t> blobTexels( hdr[5] );
	s.read( (char*)(meshSoup.data() + first), n * 48 ), s.read( (char*)(meshUV.data() + first * 2), n * 24 );
	s.read( (char*)mats.data(), mats.size() * sizeof( Material ) ), s.read( (char*)texs.data(), texs.size() * sizeof( Texture ) );
	s.read( (char*)blobTexels.data(), blobTexels.size() * 4 );
	if (!s) { printf( "%s: truncated\n", file ); exit( 1 ); }
	if (texs.size() > 1) { printf( "%s: %zu textures; one is supported\n", file, texs.size() ); exit( 1 ); }
	float lin[256]; // sRGB byte to linear
	for (int i = 0; i < 256; i++) lin[i] = powf( i / 255.0f, 2.2f );
	auto Linear = [&]( const uint32_t c ) { return bvhvec3( lin[(c >> 16) & 255], lin[(c >> 8) & 255], lin[c & 255] ); };
	auto Bits = [&]( const float c ) { return (uint32_t)(tinybvh_clamp( c, 0.0f, 1.0f ) * 1023 + 0.5f); };
	auto Pack = [&]( const bvhvec3 c ) { return 0x40000000u | (Bits( c.x ) << 20) | (Bits( c.y ) << 10) | Bits( c.z ); };
	// the texture: the jpeg if it loads, else the blob's; rows top first in both
	int w = 0, h = 0, c = 0;
	uint8_t* p = texs.size() == 1 ? stbi_load( jpeg, &w, &h, &c, 3 ) : nullptr;
	const bool fromJpeg = p != nullptr;
	if (p)
	{
		texels.resize( (size_t)w * h );
		for (size_t i = 0; i < texels.size(); i++) texels[i] = Pack( bvhvec3( lin[p[i * 3]], lin[p[i * 3 + 1]], lin[p[i * 3 + 2]] ) );
		stbi_image_free( p );
	}
	else if (texs.size() == 1)
	{
		w = (int)texs[0].width, h = (int)texs[0].height, texels.resize( (size_t)w * h );
		for (size_t i = 0; i < texels.size(); i++) texels[i] = Pack( Linear( blobTexels[texs[0].firstTexel + i] ) );
	}
	texSize = (uint32_t)w | (uint32_t)h << 16;
	for (size_t t = 0; t < n; t++)
	{
		const Material& m = mats[tinybvh_as_uint( meshSoup[first + t * 3].w )];
		for (int k = 0; k < 3; k++)
		{
			const uint32_t a = m.texture >= 0 ? (k == 0 ? 0x80000000u : 0) : Pack( Linear( m.color ) );
			bvhvec4& v = meshSoup[first + t * 3 + k];
			v = bvhvec4( (bvhvec3( v ) - spot) * scale, tinybvh_as_float( a ) );
		}
	}
	printf( "%s: %zu triangles, texture %d x %d%s\n", file, n, w, h, fromJpeg ? " (jpeg)" : "" );
}

// Skydome from the float cache of the foliage example's SkyDome (testdata/sky_15.hdr.bin): int width, int height,
// then width * height RGB floats holding the square root of the radiance.
void LoadSky( const char* file )
{
	std::fstream s{ file, s.binary | s.in };
	s.read( (char*)&skyW, 4 ), s.read( (char*)&skyH, 4 );
	if (!s || skyW <= 0 || skyH <= 0) { printf( "%s: no sky\n", file ); exit( 1 ); }
	static std::vector<float> rgb; // the buffer points into it
	rgb.resize( (size_t)skyW * skyH * 3 );
	s.read( (char*)rgb.data(), rgb.size() * 4 );
	for (float& c : rgb) c *= c;
	skyBuf = new Buffer( (uint32_t)(rgb.size() * 4), rgb.data() );
	skyBuf->CopyToDevice();
	printf( "%s: %d x %d\n", file, skyW, skyH );
	if (lighting == 0) { irrBuf = skyBuf; return; } // not read
	// Irradiance maps for the kernel's sky_irradiance (HAIR_LIGHTING 1): per texel centre N of a 64 x 32 equirect map,
	// the sum of radiance x solid angle x max(0, N.L) over the sky reduced to 256 x 128 texels.
	constexpr int DW = 256, DH = 128, IW = 64, IH = 32; // IW, IH: HAIR_IRR_W, HAIR_IRR_H in the kernel
	const float PI = 3.14159265358979f;
	const auto t0 = std::chrono::high_resolution_clock::now();
	auto Dir = [&]( const float u, const float v, const int w, const int h ) {
		const float phi = 2 * PI * u / w, theta = PI * v / h; // as sky_radiance: phi = atan2( z, x ), theta = acos( y )
		return bvhvec3( sinf( theta ) * cosf( phi ), cosf( theta ), sinf( theta ) * sinf( phi ) );
	};
	std::vector<bvhvec3> power( DW * DH, bvhvec3( 0 ) ), dir( DW * DH );
	for (int v = 0; v < skyH; v++)
	{
		const float dOmega = (2 * PI / skyW) * (PI / skyH) * sinf( PI * (v + 0.5f) / skyH );
		bvhvec3* row = power.data() + (size_t)v * DH / skyH * DW;
		for (int u = 0; u < skyW; u++) row[(size_t)u * DW / skyW] += bvhvec3( rgb[((size_t)v * skyW + u) * 3], rgb[((size_t)v * skyW + u) * 3 + 1], rgb[((size_t)v * skyW + u) * 3 + 2] ) * dOmega;
	}
	for (int v = 0; v < DH; v++) for (int u = 0; u < DW; u++) dir[v * DW + u] = Dir( u + 0.5f, v + 0.5f, DW, DH );
	// map 0: the irradiance; maps 1..4 (sky_irradiance_cone): only directions within acos( sqrt( 1 - s ) ) of N, for
	// s = 1, 1/2, 1/4, 1/8 of the cosine-weighted hemisphere, divided by s
	static std::vector<bvhvec4> irr( IW * IH * 5 ); // the buffer points into it
	for (int v = 0; v < IH; v++) for (int u = 0; u < IW; u++)
	{
		const bvhvec3 N = Dir( u + 0.5f, v + 0.5f, IW, IH );
		bvhvec3 E[4] = { bvhvec3( 0 ), bvhvec3( 0 ), bvhvec3( 0 ), bvhvec3( 0 ) };
		const float cosMin[4] = { 0, sqrtf( 0.5f ), sqrtf( 0.75f ), sqrtf( 0.875f ) };
		for (int i = 0; i < DW * DH; i++)
		{
			const float c = tinybvh_dot( N, dir[i] );
			if (c > 0) for (int k = 0; k < 4 && c >= cosMin[k]; k++) E[k] += power[i] * c;
		}
		irr[v * IW + u] = bvhvec4( E[0], 0 );
		for (int k = 0; k < 4; k++) irr[(k + 1) * IW * IH + v * IW + u] = bvhvec4( E[k] * (float)(1 << k), 0 );
	}
	irrBuf = new Buffer( (uint32_t)(irr.size() * sizeof( bvhvec4 )), irr.data() );
	irrBuf->CopyToDevice();
	printf( "sky irradiance maps %d x %d: %.0f ms\n", IW, IH, std::chrono::duration<float>( std::chrono::high_resolution_clock::now() - t0 ).count() * 1000 );
}

// Polylines to cubic Bezier curves, one per polyline segment. catmullRom: uniform Catmull-Rom through the points
// (ends duplicated); otherwise the points are uniform cubic B-spline control points (one curve per 4-point window).
static void PolylinesToCurves( const std::vector<bvhvec4>& pts, const std::vector<uint32_t>& start, const bool catmullRom )
{
	bezier.clear();
	for (size_t s = 0; s + 1 < start.size(); s++)
	{
		const int n = (int)(start[s + 1] - start[s]);
		const bvhvec4* p = pts.data() + start[s];
		auto P = [&]( int i ) { return p[tinybvh_max( 0, tinybvh_min( n - 1, i ) )]; };
		const int curvesHere = catmullRom ? n - 1 : n - 3;
		for (int i = 0; i < curvesHere; i++)
		{
			bvhvec4 B0, B1, B2, B3;
			if (catmullRom) B0 = P( i ), B3 = P( i + 1 ), B1 = B0 + (P( i + 1 ) - P( i - 1 )) * (1.0f / 6), B2 = B3 - (P( i + 2 ) - P( i )) * (1.0f / 6);
			else B0 = (P( i ) + 4.0f * P( i + 1 ) + P( i + 2 )) * (1.0f / 6), B1 = (2.0f * P( i + 1 ) + P( i + 2 )) * (1.0f / 3),
				B2 = (P( i + 1 ) + 2.0f * P( i + 2 )) * (1.0f / 3), B3 = (P( i + 1 ) + 4.0f * P( i + 2 ) + P( i + 3 )) * (1.0f / 6);
			B1.w = B0.w + (B3.w - B0.w) / 3, B2.w = B0.w + 2 * (B3.w - B0.w) / 3; // linear radius
			bezier.push_back( B0 ), bezier.push_back( B1 ), bezier.push_back( B2 ), bezier.push_back( B3 );
		}
	}
	curveCount = (uint32_t)(bezier.size() / 4);
}

// Cem Yuksel's HAIR format (cyHairFile): 128-byte header, then the arrays its flags announce.
void LoadYukselHair( const char* file )
{
	std::fstream s{ file, s.binary | s.in };
	char sig[4], info[88];
	uint32_t hairCount, pointCount, arrays, dSegments;
	float dThickness, dTransparency, dColor[3];
	s.read( sig, 4 ), s.read( (char*)&hairCount, 4 ), s.read( (char*)&pointCount, 4 ), s.read( (char*)&arrays, 4 );
	s.read( (char*)&dSegments, 4 ), s.read( (char*)&dThickness, 4 ), s.read( (char*)&dTransparency, 4 ), s.read( (char*)dColor, 12 ), s.read( info, 88 );
	if (!s || memcmp( sig, "HAIR", 4 ) || !(arrays & 2)) { printf( "%s: not a HAIR file with points\n", file ); exit( 1 ); }
	std::vector<uint16_t> segs( hairCount, (uint16_t)dSegments );
	if (arrays & 1) s.read( (char*)segs.data(), hairCount * 2 );
	std::vector<float> xyz( pointCount * 3 ), thick( pointCount, dThickness );
	s.read( (char*)xyz.data(), pointCount * 12 );
	if (arrays & 4) s.read( (char*)thick.data(), pointCount * 4 );
	std::vector<bvhvec4> pts( pointCount );
	std::vector<uint32_t> start( 1, 0 );
	for (uint32_t i = 0; i < pointCount; i++) pts[i] = bvhvec4( xyz[i * 3], xyz[i * 3 + 1], xyz[i * 3 + 2], 0.5f * thick[i] );
	for (uint32_t h = 0; h < hairCount; h++) start.push_back( start.back() + segs[h] + 1 );
	if (start.back() != pointCount) { printf( "%s: segment counts do not match the point count\n", file ); exit( 1 ); }
	PolylinesToCurves( pts, start, true );
	printf( "%s: %u hairs, %u points, %u curves, thickness %.4f\n", file, hairCount, pointCount, curveCount, dThickness );
}

// The old strand files (testdata/strands_S_*.data): uint count, then per strand uint N and N float3 B-spline points.
// All strands; radius 0.2, ends duplicated once (phantom ends).
void LoadStrandFile( const char* file )
{
	std::fstream s{ file, s.binary | s.in };
	uint32_t count;
	s.read( (char*)&count, 4 );
	std::vector<bvhvec4> pts;
	std::vector<uint32_t> start( 1, 0 );
	for (uint32_t i = 0; i < count && s; i++)
	{
		uint32_t N;
		s.read( (char*)&N, 4 );
		std::vector<bvhvec3> p( N );
		s.read( (char*)p.data(), N * 12 );
		pts.push_back( bvhvec4( p[0], 0.2f ) ); // phantom end
		for (uint32_t j = 0; j < N; j++) pts.push_back( bvhvec4( p[j], 0.2f ) );
		pts.push_back( bvhvec4( p[N - 1], 0.2f ) );
		start.push_back( (uint32_t)pts.size() );
	}
	PolylinesToCurves( pts, start, false );
	printf( "%s: %zu strands, %u curves\n", file, start.size() - 1, curveCount );
}

// Views from the bounds of the curve roots: front, close-up, grazing along the side
void ViewsFromBounds()
{
	bvhvec3 bmin( BVH_FAR ), bmax( -BVH_FAR );
	for (uint32_t i = 0; i < curveCount; i++) bmin = tinybvh_min( bmin, bvhvec3( bezier[i * 4] ) ), bmax = tinybvh_max( bmax, bvhvec3( bezier[i * 4] ) );
	const bvhvec3 c = 0.5f * (bmin + bmax), e = bmax - bmin;
	const float d = tinybvh_max( e.x, tinybvh_max( e.y, e.z ) );
	views[0] = { bvhvec4( c + bvhvec3( 0, 0.15f * d, 1.3f * d ), 0 ), bvhvec4( 0, -0.15f, -1.3f, 0 ) };
	views[1] = { bvhvec4( c + bvhvec3( 0.1f * d, 0.1f * d, 0.75f * d ), 0 ), bvhvec4( -0.1f, -0.1f, -0.75f, 0 ) };
	views[2] = { bvhvec4( c + bvhvec3( 1.4f * d, 0.05f * d, 0.5f * e.z ), 0 ), bvhvec4( -1, -0.03f, 0, 0 ) };
}

// The body's BVH for kernels/hairviewer.cl: 4-wide nodes (child boxes per axis, then four references: 0 for no
// child; msb set for a leaf, count - 1 in bits 27..30, the first triangle in bits 0..26), triangles in leaf order.
struct Node4 { float xmin[4], xmax[4], ymin[4], ymax[4], zmin[4], zmax[4]; uint32_t child[4]; };
static void SetBox4( Node4& n, const int i, const bvhvec3& bmin, const bvhvec3& bmax )
{
	n.xmin[i] = bmin.x, n.ymin[i] = bmin.y, n.zmin[i] = bmin.z, n.xmax[i] = bmax.x, n.ymax[i] = bmax.y, n.zmax[i] = bmax.z;
}
// Leaves of more than 16 triangles become nodes over groups.
static int meshDepth = 0; // levels of 4-wide nodes on the deepest path: the kernel's stack holds up to 3 per level
static uint32_t LeafRef4( std::vector<Node4>& out, const uint32_t first, const uint32_t count, const bvhvec3& bmin, const bvhvec3& bmax, const int depth )
{
	meshDepth = tinybvh_max( meshDepth, depth );
	if (count <= 16) return 0x80000000u | ((count - 1) << 27) | first;
	const uint32_t slot = (uint32_t)out.size(), part = (count + 3) / 4;
	out.push_back( {} );
	uint32_t ref[4] = {}, at = first;
	for (int i = 0; i < 4 && at < first + count; i++, at += part) ref[i] = LeafRef4( out, at, tinybvh_min( part, first + count - at ), bmin, bmax, depth + 1 );
	Node4& n = out[slot];
	for (int i = 0; i < 4; i++) SetBox4( n, i, bmin, bmax ), n.child[i] = ref[i];
	return slot;
}
static uint32_t NodeRef4( std::vector<Node4>& out, const MBVH<4>& m, const uint32_t nodeIdx, const int depth )
{
	const MBVH<4>::MBVHNode& n = m.mbvhNode[nodeIdx];
	if (n.isLeaf()) return LeafRef4( out, n.firstTri, n.triCount, n.aabbMin, n.aabbMax, depth );
	const uint32_t slot = (uint32_t)out.size();
	out.push_back( {} );
	uint32_t ref[4] = {};
	for (uint32_t i = 0; i < n.childCount; i++) ref[i] = NodeRef4( out, m, n.child[i], depth + 1 );
	Node4& o = out[slot];
	for (int i = 0; i < 4; i++)
	{
		if (i < (int)n.childCount) SetBox4( o, i, m.mbvhNode[n.child[i]].aabbMin, m.mbvhNode[n.child[i]].aabbMax );
		else SetBox4( o, i, bvhvec3( 1e30f ), bvhvec3( 1e30f ) );
		o.child[i] = ref[i];
	}
	return slot;
}
void BuildMesh()
{
	if (texels.empty()) texels.push_back( 0 ); // no texture: one texel, never read
	texBuf = new Buffer( (uint32_t)(texels.size() * 4), texels.data() );
	texBuf->CopyToDevice();
	if (meshSoup.empty())
	{
		meshNodes = new Buffer( sizeof( Node4 ), new Node4[1] ), meshTris = new Buffer( 3 * sizeof( bvhvec4 ), new bvhvec4[3] );
		uvBuf = new Buffer( 6 * sizeof( float ), new float[6] );
		return;
	}
	const auto t0 = std::chrono::high_resolution_clock::now();
	BVH bvh;
	bvh.Build( meshSoup.data(), (uint32_t)meshSoup.size() / 3 );
	MBVH<4> m;
	m.ConvertFrom( bvh );
	static std::vector<Node4> out; // the buffers keep pointers to these
	static std::vector<bvhvec4> tris;
	out.clear(), NodeRef4( out, m, 0, 1 );
	printf( "mesh BVH: %zu triangles, %.0f ms, depth %d\n", meshSoup.size() / 3, std::chrono::duration<float>( std::chrono::high_resolution_clock::now() - t0 ).count() * 1000, meshDepth );
	tris.resize( bvh.idxCount * 3 );
	for (uint32_t i = 0; i < bvh.idxCount; i++) for (int j = 0; j < 3; j++) tris[i * 3 + j] = meshSoup[bvh.primIdx[i] * 3 + j];
	meshNodes = new Buffer( (uint32_t)(out.size() * sizeof( Node4 )), out.data() );
	meshTris = new Buffer( (uint32_t)(tris.size() * sizeof( bvhvec4 )), tris.data() );
	meshNodes->CopyToDevice(), meshTris->CopyToDevice();
	static std::vector<float> uvs( bvh.idxCount * 6 ); // in the same leaf order as tris; zeros without a terrain
	if (!meshUV.empty()) for (uint32_t i = 0; i < bvh.idxCount; i++) memcpy( &uvs[i * 6], &meshUV[bvh.primIdx[i] * 6], 6 * sizeof( float ) );
	uvBuf = new Buffer( (uint32_t)(uvs.size() * sizeof( float )), uvs.data() );
	uvBuf->CopyToDevice();
}

void BakeVisibility( const char* defines );

// BVH_Hair for the curves: Load from its cache file, or Build and Save; upload what its accessors give.
// variant: hairx:k (explicit storage) or hairc:k (compact), k = maxLeafPieces 1..15.
void BuildHair( const char* variant )
{
	char form = 0;
	int k = 0;
	if (sscanf( variant, "hair%c:%d", &form, &k ) != 2 || (form != 'x' && form != 'c') || k < 1 || k > 15) { printf( "bad variant '%s'\n", variant ); exit( 1 ); }
	hair.hairSettings.maxLeafPieces = k;
	hair.hairSettings.storage = form == 'c' ? BVH_Hair::STORE_COMPACT : BVH_Hair::STORE_EXPLICIT;
	uint64_t hash = 14695981039346656037ull; // FNV-1a over the curves: the cache file belongs to these curves
	const uint32_t* w = (const uint32_t*)bezier.data();
	for (size_t i = 0; i < bezier.size() * 4; i++) hash = (hash ^ w[i]) * 1099511628211ull;
	char file[128];
	snprintf( file, sizeof( file ), "cache/hair_%016llx_hair%c_%d.hairbvh", (unsigned long long)hash, form, k );
	hairCache = file;
	const auto t0 = std::chrono::high_resolution_clock::now();
	const bool loaded = hair.Load( file, bezier.data(), curveCount );
	if (!loaded)
	{
		hair.Build( bezier.data(), curveCount );
		std::error_code ec;
		std::filesystem::create_directories( "cache", ec );
		hair.Save( file );
	}
	printf( "BVH_Hair %s: %.2f s\n", loaded ? "loaded" : "built", std::chrono::duration<float>( std::chrono::high_resolution_clock::now() - t0 ).count() );
	hairNodes = new Buffer( hair.usedNodes * (uint32_t)sizeof( BVH_Hair::Node ), (void*)hair.GetNodes() );
	hairPieces = new Buffer( hair.PieceCount() * hair.PieceBytes(), (void*)hair.GetPieces() );
	hairCurves = new Buffer( curveCount * 4 * (uint32_t)sizeof( bvhvec4 ), (void*)hair.GetCurves() );
	hairNodes->CopyToDevice(), hairPieces->CopyToDevice(), hairCurves->CopyToDevice();
	printf( "BVH_Hair %s: %.2f pieces per curve, %.1f MB nodes + %.1f MB pieces\n", form == 'c' ? "compact" : "explicit",
		(float)hair.PieceCount() / curveCount, hair.usedNodes * 112 / 1048576.0f, (float)hair.PieceCount() * hair.PieceBytes() / 1048576.0f );
	char defines[320];
	for (int light = 0; light < 2; light++) if (lighting == 2 || lighting == light)
	{
		sprintf( defines, "#define HAIR_LIB 1\n#define HAIR_COMPACT %d\n#define HAIR_BOUNCES %d\n#define HAIR_SKYLIGHT %.3ff\n#define HAIR_LIGHTING %d\n"
			"#define ROCAP_END_DUP 0\n", form == 'c' ? 1 : 0, bounces, skyLight, light );
		renderKernel[light] = new Kernel( "kernels/hairviewer.cl", "Render", defines );
	}
	if (lighting == 0) { visBuf = irrBuf; return; } // not read
	BakeVisibility( defines );
}

// HAIR_LIGHTING 1: each hair piece's sky visibility (one uint per piece, in BVH_Hair's piece order), baked by the
// Visibility kernel or read from its cache file next to BVH_Hair's. The file name holds a hash of the mesh (body and
// terrain) and of the kernel sources, so a change to either bakes again.
static uint64_t Fnv( const void* data, const size_t words, uint64_t hash = 14695981039346656037ull )
{
	for (size_t i = 0; i < words; i++) hash = (hash ^ ((const uint32_t*)data)[i]) * 1099511628211ull;
	return hash;
}
void BakeVisibility( const char* defines )
{
	const auto t0 = std::chrono::high_resolution_clock::now();
	uint64_t hash = 14695981039346656037ull;
	for (const bvhvec4& v : meshSoup) hash = Fnv( &v, 3, hash ); // positions only: the albedo in w does not change the bake
	for (const char* src : { "hairviewer.cl", "traverse_hair.cl", "rocap.cl", "tools.cl" })
	{
		std::ifstream f( std::string( "kernels/" ) + src, std::ios::binary );
		std::string text( (std::istreambuf_iterator<char>( f )), std::istreambuf_iterator<char>() );
		text.resize( (text.size() + 3) & ~(size_t)3 );
		hash = Fnv( text.data(), text.size() / 4, hash );
	}
	const uint32_t count = hair.PieceCount();
	static std::vector<uint32_t> vis; // the buffer points into it
	vis.resize( count );
	visBuf = new Buffer( count * 4, vis.data() );
	char file[256];
	snprintf( file, sizeof( file ), "%.*s_%016llx.vis", (int)hairCache.size() - 8, hairCache.c_str(), (unsigned long long)hash );
	std::fstream in{ file, in.binary | in.in };
	uint32_t n = 0;
	if (in.read( (char*)&n, 4 ) && n == count && in.read( (char*)vis.data(), (size_t)count * 4 ))
	{
		visBuf->CopyToDevice();
		printf( "hair visibility: %s, %.2f s\n", file, std::chrono::duration<float>( std::chrono::high_resolution_clock::now() - t0 ).count() );
		return;
	}
	printf( "baking hair visibility for %u pieces (first run only)", count );
	static Kernel* bake = new Kernel( "kernels/hairviewer.cl", "Visibility", defines );
	for (uint32_t first = 0, batch = 1 << 20; first < count; first += batch)
	{
		const uint32_t m = tinybvh_min( batch, count - first );
		bake->SetArguments( visBuf, first, m, hairNodes, hairPieces, hairCurves, meshNodes, meshTris, meshSoup.empty() ? 0 : 1 );
		bake->Run( (size_t)((m + 63) & ~63u), (size_t)64 );
		clFinish( Kernel::GetQueue() );
		if ((first / batch) % 8 == 7) printf( "." );
	}
	printf( " %.2f s\n", std::chrono::duration<float>( std::chrono::high_resolution_clock::now() - t0 ).count() );
	visBuf->CopyFromDevice();
	std::fstream out{ file, out.binary | out.out };
	out.write( (const char*)&count, 4 ), out.write( (const char*)vis.data(), (size_t)count * 4 );
	if (!out) printf( "cannot write %s\n", file );
}

// Render one sample per pixel with HAIR_LIGHTING 'light' into its accumulator (f = 0 restarts it) and its pixels;
// returns the kernel time in ms if timed.
float RenderFrame( const int light, const uint32_t f, const bool timed )
{
	renderKernel[light]->SetArguments( accum[light], pixels[light], f, hairNodes, hairPieces, hairCurves, meshNodes, meshTris,
		meshSoup.empty() ? 0 : 1, skyBuf, skyW, skyH, exposure, rd.eye, rd.p0, rd.p1, rd.p2, irrBuf, visBuf, texBuf, uvBuf, texSize );
	cl_event e;
	renderKernel[light]->Run2D( oclint2( SCRWIDTH, SCRHEIGHT ), 0, 0, timed ? &e : 0 );
	if (!timed) return 0;
	clWaitForEvents( 1, &e );
	cl_ulong start, end;
	clGetEventProfilingInfo( e, CL_PROFILING_COMMAND_START, sizeof( cl_ulong ), &start, 0 );
	clGetEventProfilingInfo( e, CL_PROFILING_COMMAND_END, sizeof( cl_ulong ), &end, 0 );
	clReleaseEvent( e );
	return (end - start) * 1e-6f;
}

// One frame in the current light mode (frame 0 restarts); returns the image to show, in host memory, if 'show'.
const uint32_t* Frame( float& ms, const bool timed, const bool show = true )
{
	const uint32_t n = frame++;
	if (lighting < 2 || n < HYBRID_L1)
	{
		const int light = lighting ? 1 : 0; // light 2 starts with light 1
		ms = RenderFrame( light, n, timed );
		if (!show && !(lighting == 2 && n == HYBRID_L1 - 1)) return 0;
		pixels[light]->CopyFromDevice();
		return (const uint32_t*)pixels[light]->GetHostPtr();
	}
	ms = RenderFrame( 0, n - HYBRID_L1, timed );
	const uint32_t* still = (const uint32_t*)pixels[1]->GetHostPtr(); // light 1's last image
	if (n < HYBRID_L1 + HYBRID_L0) return still;
	if (!show) return 0;
	pixels[0]->CopyFromDevice();
	const uint32_t* pt = (const uint32_t*)pixels[0]->GetHostPtr();
	const uint32_t a = (n - HYBRID_L1 - HYBRID_L0 + 1) * 256 / HYBRID_FADE; // light 0's share, of 256
	if (a >= 256) return pt;
	static std::vector<uint32_t> mix( SCRWIDTH * SCRHEIGHT );
	for (int i = 0; i < SCRWIDTH * SCRHEIGHT; i++)
	{
		const uint32_t rb = ((still[i] & 0xff00ff) * (256 - a) + (pt[i] & 0xff00ff) * a) >> 8;
		const uint32_t g = ((still[i] & 0xff00) * (256 - a) + (pt[i] & 0xff00) * a) >> 8;
		mix[i] = (rb & 0xff00ff) | (g & 0xff00);
	}
	return mix.data();
}

// RMSE of two images (display values, 0..255, over the three channels)
static double RMSE( const uint32_t* a, const uint32_t* b )
{
	double e2 = 0;
	for (int i = 0; i < SCRWIDTH * SCRHEIGHT; i++) for (int c = 0; c < 24; c += 8)
	{
		const double d = (double)((a[i] >> c) & 255) - (double)((b[i] >> c) & 255);
		e2 += d * d;
	}
	return sqrt( e2 / (3.0 * SCRWIDTH * SCRHEIGHT) );
}

// Binary PPM: write an image, or read one of the same size (false if there is none)
void WritePPM( const char* name, const uint32_t* px )
{
	FILE* f = fopen( name, "wb" );
	if (!f) { printf( "cannot write %s\n", name ); exit( 1 ); }
	fprintf( f, "P6 %d %d 255\n", SCRWIDTH, SCRHEIGHT );
	for (int i = 0; i < SCRWIDTH * SCRHEIGHT; i++) { const uint8_t c[3] = { (uint8_t)(px[i] >> 16), (uint8_t)(px[i] >> 8), (uint8_t)px[i] }; fwrite( c, 1, 3, f ); }
	fclose( f );
}
static bool ReadPPM( const char* name, std::vector<uint32_t>& px )
{
	std::ifstream f( name, std::ios::binary );
	std::string magic;
	int w = 0, h = 0, maxval = 0;
	if (!(f >> magic >> w >> h >> maxval) || magic != "P6" || w != SCRWIDTH || h != SCRHEIGHT || maxval != 255) return false;
	f.get();
	std::vector<uint8_t> rgb( (size_t)w * h * 3 );
	if (!f.read( (char*)rgb.data(), rgb.size() )) return false;
	px.resize( (size_t)w * h );
	for (size_t i = 0; i < px.size(); i++) px[i] = (rgb[i * 3] << 16) | (rgb[i * 3 + 1] << 8) | rgb[i * 3 + 2];
	return true;
}

// Headless render: per view, 'frames' frames from a fresh accumulator; prints the median frame time and the RMSE of
// the image after 1, 2, 4, .. frames against the last one, and of those images and the last one against
// <reference><view>.ppm if a reference is given; writes cache/render<view>.ppm.
void RenderBench( const int frames, const char* reference )
{
	const int N = SCRWIDTH * SCRHEIGHT;
	for (int w = 0; w < viewCount; w++)
	{
		SetView( views[w].eye, views[w].view );
		frame = 0;
		std::vector<float> ms;
		std::vector<std::vector<uint32_t>> snaps;
		std::vector<int> at;
		const uint32_t* last = 0;
		for (int i = 1; i <= frames; i++)
		{
			const bool snap = (i & (i - 1)) == 0 && i < frames; // powers of two
			float t;
			const uint32_t* px = Frame( t, true, snap || i == frames );
			ms.push_back( t );
			if (snap) snaps.emplace_back( px, px + N ), at.push_back( i );
			if (i == frames) last = px;
		}
		char name[256];
		snprintf( name, sizeof( name ), "cache/render%d.ppm", w );
		WritePPM( name, last );
		std::sort( ms.begin(), ms.end() );
		printf( "view %d: %d frames, median %.3f ms per frame (min %.3f); RMSE vs frame %d:", w, frames, ms[ms.size() / 2], ms[0], frames );
		for (size_t s = 0; s < snaps.size(); s++) printf( " %d:%.2f", at[s], RMSE( snaps[s].data(), last ) );
		std::vector<uint32_t> ref;
		snprintf( name, sizeof( name ), "%s%d.ppm", reference ? reference : "", w );
		if (reference && ReadPPM( name, ref ))
		{
			printf( "; vs %s:", name );
			for (size_t s = 0; s < snaps.size(); s++) printf( " %d:%.2f", at[s], RMSE( snaps[s].data(), ref.data() ) );
			printf( " %d:%.3f", frames, RMSE( ref.data(), last ) );
		}
		else if (reference) printf( "; no %s", name );
		printf( "\n" );
	}
	fflush( stdout );
}

// Application init
void Init()
{
	setvbuf( stdout, 0, _IONBF, 0 );
	const auto t0 = std::chrono::high_resolution_clock::now();
	const int N = SCRWIDTH * SCRHEIGHT;
	int argc = __argc;
	char** argv = __argv;
	const char* model = "./testdata/hair/bunnyfur_random.bin"; // the randomized "plush" bunny; "model testdata/hair/bunnyfur.bin" for pbrt's original
	while (argc >= 3 && (!strcmp( argv[1], "model" ) || !strcmp( argv[1], "light" ) || !strcmp( argv[1], "gpu" ) || !strcmp( argv[1], "terrain" )))
	{
		if (argv[1][0] == 'm') model = argv[2];
		else if (argv[1][0] == 'l') lighting = tinybvh_clamp( atoi( argv[2] ), 0, 2 );
		else if (argv[1][0] == 't') terrain = atoi( argv[2] ) ? 1 : 0;
		else Kernel::InitCL( argv[2] );
		argc -= 2, argv += 2;
	}
	const bool headless = argc >= 4 && !strcmp( argv[1], "render" );
	// the viewer: hybrid light on the landscape; render: the reference, the bunny alone, as earlier measurements
	if (lighting < 0) lighting = headless ? 0 : 2;
	if (terrain < 0) terrain = headless ? 0 : 1;
	const char* mode[3] = { "path-traced sky light", "hair lit through its baked sky visibility", "hybrid: light 1, then light 0 once it is cleaner" };
	printf( "light %d: %s\n", lighting, mode[lighting] );
	for (int light = 0; light < 2; light++) if (lighting == 2 || lighting == light)
		pixels[light] = new Buffer( N * sizeof( uint32_t ), new uint32_t[N] ), accum[light] = new Buffer( N * sizeof( bvhvec4 ), new bvhvec4[N] );
	const size_t len = strlen( model );
	const bool bunny = !(len > 5 && (!strcmp( model + len - 5, ".hair" ) || !strcmp( model + len - 5, ".data" )));
	if (len > 5 && !strcmp( model + len - 5, ".hair" )) LoadYukselHair( model ), ViewsFromBounds();
	else if (len > 5 && !strcmp( model + len - 5, ".data" )) LoadStrandFile( model ), ViewsFromBounds();
	else LoadBunnyFur( model, 100.0f ); // object space is about 0.2 units across
	if (terrain) LoadTerrain( "./testdata/cratercity/cratercity.blob", "./testdata/cratercity/textures/Scene_-_Root_baseColor.jpeg", terrainSpot, terrainScale );
	if (terrain && bunny) memcpy( views, terrainViews, sizeof( views ) );
	LoadSky( "./testdata/sky_15.hdr.bin" );
	BuildMesh();
	if (headless && argc >= 5) bounces = tinybvh_max( 1, atoi( argv[4] ) );
	if (headless && argc >= 6) exposure = (float)atof( argv[5] );
	if (headless && argc >= 7) skyLight = (float)atof( argv[6] );
	// default: explicit capsules, at most 2 pieces per leaf (tom-011)
	BuildHair( headless ? argv[2] : argc >= 2 ? argv[1] : "hairx:2" );
	printf( "startup: %.2f s\n", std::chrono::duration<float>( std::chrono::high_resolution_clock::now() - t0 ).count() );
	if (headless)
	{
		RenderBench( atoi( argv[3] ), argc >= 8 ? argv[7] : 0 );
		exit( 0 );
	}
	SetView( views[0].eye, views[0].view );
}

// Keyboard handling
bool UpdateCamera( float delta_time_s, fenster& f )
{
	bvhvec3 right = tinybvh_normalize( tinybvh_cross( rd.view, bvhvec3( 0, 1, 0 ) ) ), up = 0.8f * tinybvh_cross( right, rd.view );
	// get camera controls.
	float moved = 0, spd = 10.0f * delta_time_s;
	bvhvec4 eye = rd.eye, view = rd.view;
	if (f.keys['A'] || f.keys['D']) eye += right * (f.keys['D'] ? spd : -spd), moved = 1;
	if (f.keys['W'] || f.keys['S']) eye += view * (f.keys['W'] ? spd : -spd), moved = 1;
	if (f.keys['R'] || f.keys['F']) eye += up * 2.0f * (f.keys['R'] ? spd : -spd), moved = 1;
	if (f.keys[20]) view = tinybvh_normalize( view + right * -0.1f * spd ), moved = 1;
	if (f.keys[19]) view = tinybvh_normalize( view + right * 0.1f * spd ), moved = 1;
	if (f.keys[17]) view = tinybvh_normalize( view + up * -0.1f * spd ), moved = 1;
	if (f.keys[18]) view = tinybvh_normalize( view + up * 0.1f * spd ), moved = 1;
	SetView( eye, view );
	return moved > 0;
}

// Application Tick
void Tick( float delta_time_s, fenster& f, uint32_t* buf )
{
	// handle user input and update camera; 1-3: views; L: next light mode (if the viewer started in light 2)
	static bool down[256] = {};
	auto Pressed = [&]( int k ) { const bool p = f.keys[k] && !down[k]; down[k] = f.keys[k] != 0; return p; };
	if (UpdateCamera( delta_time_s, f )) frame = 0; // restart the accumulation
	for (int v = 0; v < viewCount; v++) if (Pressed( '1' + v )) SetView( views[v].eye, views[v].view ), frame = 0;
	static const bool hybrid = lighting == 2;
	if (Pressed( 'L' ) && hybrid) lighting = (lighting + 2) % 3, frame = 0; // 2, 1, 0, 2, ..
	float ms;
	memcpy( buf, Frame( ms, false ), SCRWIDTH * SCRHEIGHT * sizeof( uint32_t ) );
	// help line in the window title, four times per second
	static float sinceTitle = 1, avg = 0;
	avg = avg > 0 ? 0.9f * avg + 0.1f * delta_time_s : delta_time_s;
	if ((sinceTitle += delta_time_s) < 0.25f) return;
	sinceTitle = 0;
	const char* shown = lighting == 0 ? "path tracer" : lighting == 1 || frame <= HYBRID_L1 ? "baked sky visibility" :
		frame <= HYBRID_L1 + HYBRID_L0 ? "baked sky visibility (path tracer converging)" : "path tracer";
	char title[256];
	snprintf( title, sizeof( title ), "TinyBVH hair | %s | frame %u | %.1f ms | WASD RF arrows: move, 1-3: views%s%s", shown, frame,
		avg * 1000, hybrid ? ", L: light" : "", terrain ? " | Crater City terrain by artfromheath, CC-BY-4.0" : "" );
	fenster_update_title( &f, title );
}

// Application Shutdown
void Shutdown() { /* nothing here */ }
