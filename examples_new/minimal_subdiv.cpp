// Subdivision surfaces with TinyBVH: BVH_Displaced takes a Catmull-Clark cage, with creases, and traces its limit
// surface: the smooth surface that repeated Catmull-Clark refinement of the cage converges to. Here: a cube of 6 quads
// whose top edges are sharp creases, whose vertical edges are semi-sharp (sharpness 2: sharp for two refinement steps,
// smooth after that) and whose bottom edges are smooth.
// Left: the subdivision surface. Right: the same with a height map on top, procedural raised tiles. Build using:
// Windows: cl /O2 /EHsc /std:c++17 /I. /I.. minimal_subdiv.cpp user32.lib gdi32.lib
// Linux:   g++ -O2 -std=c++17 -pthread -I. -I.. minimal_subdiv.cpp -o minimal_subdiv -lX11
// Apple:   clang++ -O2 -std=c++17 -I. -I.. minimal_subdiv.cpp -o minimal_subdiv -framework Cocoa

#define FENSTER_APP_IMPLEMENTATION // fenster opens the window and calls Init, Tick and Shutdown.
#define SCRWIDTH 1200
#define SCRHEIGHT 600
#include "external/fenster.h" // Header-only, cross-platform graphics.
#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"
#include <cmath> // sinf, cosf, powf, floorf
#include <cstdio> // printf
#include <vector> // vector, for the height map

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

// The cage: 8 corners, 6 quads (counter-clockwise seen from outside), and per face corner a texture coordinate, so
// each face gets the whole height map. Vertex i is at x = bit 0, y = bit 1, z = bit 2 (-1 or +1).
static const bvhvec4 corners[8] = { { -1, -1, -1, 0 }, { 1, -1, -1, 0 }, { -1, 1, -1, 0 }, { 1, 1, -1, 0 },
	{ -1, -1, 1, 0 }, { 1, -1, 1, 0 }, { -1, 1, 1, 0 }, { 1, 1, 1, 0 } };
static const uint32_t quads[24] = { 0, 2, 3, 1, 4, 5, 7, 6, 0, 1, 5, 4, 2, 6, 7, 3, 0, 4, 6, 2, 1, 3, 7, 5 };
static const uint32_t sizes[6] = { 4, 4, 4, 4, 4, 4 };
static bvhvec2 uvs[24];
// The creases: 4 top edges (y = +1), infinitely sharp; 4 vertical edges, semi-sharp. SubdivMesh::corners can also make
// single vertices sharp: the surface then comes to a point there, as a cone does.
static const uint32_t creaseEdges[16] = { 2, 3, 3, 7, 7, 6, 6, 2, 0, 2, 1, 3, 4, 6, 5, 7 };
static const float creaseSharpness[8] = { SubdivMesh::SHARP, SubdivMesh::SHARP, SubdivMesh::SHARP, SubdivMesh::SHARP,
	2, 2, 2, 2 };

// The height map: 4 x 4 raised tiles with grooves between them, 0 on the map's border. Each face of the cage has its
// own texture coordinates, so two faces meet with different parts of the map; 0 on both sides keeps the seam closed.
static const int MAP = 256, TILES = 4;
static std::vector<float> heights( MAP * MAP );
static BVH_Displaced cubes[2]; // the subdivision surface, and the same displaced
static bvhvec3 eye, side, up, view, topLeft, topRight, bottomLeft;

static void MakeHeightMap()
{
	for (int y = 0; y < MAP; y++) for (int x = 0; x < MAP; x++)
	{
		const float u = (x + 0.5f) * TILES / MAP, v = (y + 0.5f) * TILES / MAP; // in tiles
		const float lu = u - floorf( u ), lv = v - floorf( v ); // 0..1 within the tile
		const float edge = tinybvh_min( tinybvh_min( lu, 1 - lu ), tinybvh_min( lv, 1 - lv ) ); // to the nearest groove
		const float t = tinybvh_clamp( (edge - 0.03f) / 0.09f, 0.0f, 1.0f ), rise = t * t * (3 - 2 * t); // smoothstep
		const float dome = 1 - 2 * ((lu - 0.5f) * (lu - 0.5f) + (lv - 0.5f) * (lv - 0.5f)); // the tile bulges a little
		heights[x + y * MAP] = rise * (0.7f + 0.3f * dome);
	}
}

void Init()
{
	MakeHeightMap();
	for (int f = 0; f < 6; f++) // the same corners of the map on every face
		uvs[f * 4] = bvhvec2( 0, 0 ), uvs[f * 4 + 1] = bvhvec2( 1, 0 ), uvs[f * 4 + 2] = bvhvec2( 1, 1 ), uvs[f * 4 + 3] = bvhvec2( 0, 1 );
	SubdivMesh cage;
	cage.positions = corners, cage.vertexCount = 8, cage.faceSizes = sizes, cage.faceCount = 6, cage.indices = quads;
	cage.creaseEdges = creaseEdges, cage.creaseSharpness = creaseSharpness, cage.creaseCount = 8;
	cage.uvs = uvs; // only needed for the height map
	// Two steps. subdivLevels: the cage is refined exactly, 4 times here, into the base mesh (1536 quads, 3072 triangles,
	// corners on the limit surface); more steps give more base triangles. level: each base triangle is split into
	// 4^level micro-triangles, each micro-vertex moved along the base mesh's normal D to near its limit point. That is
	// approximate near creases, where D is averaged over both sides; with fewer subdivLevels the surface shows folds
	// beside the creases. Cube 2 adds the height map along D.
	for (int i = 0; i < 2; i++)
	{
		BVH_Displaced& bvh = cubes[i];
		bvh.displacementSettings.subdivLevels = 4;
		bvh.displacementSettings.level = i == 0 ? 3 : 4;
		bvh.displacementSettings.heightScale = 0.04f; // the cube is 2 units wide
		if (i == 0) bvh.Build( cage ); else bvh.Build( cage, heights.data(), MAP, MAP );
		// How far the micro-vertices are from their limit points, in micro-edge lengths: along the normal (off the surface)
		// and in all (mostly a slide along the surface).
		const BVH_Displaced::BuildReport report = bvh.Report();
		printf( "cube %d: %u triangles, level %u, %.1f MB; from the limit points: at most %.3f micro-edges along the "
			"normal, %.3f in all\n", i + 1, bvh.triCount, bvh.Level(), bvh.Bytes() / 1e6, report.surfaceMax, report.lateralMax );
	}
	// The camera, fixed, above the cube, looking at its centre: the screen corners of one half, one unit in front.
	eye = 2.8f * tinybvh_normalize( bvhvec3( 0, 1, 1.8f ) );
	view = tinybvh_normalize( bvhvec3( 0, 0, 0 ) - eye );
	side = tinybvh_normalize( tinybvh_cross( view, bvhvec3( 0, 1, 0 ) ) ); // to the right
	up = tinybvh_cross( side, view );
	const bvhvec3 center = eye + view; // each half of the window is square
	topLeft = center - side + up, topRight = center + side + up, bottomLeft = center - side - up;
}

// The cube spins around the y axis: turn the rays and the light the other way, into the cube's own space, instead of
// building a new BVH every frame. c, s: cosine and sine of minus the spin angle.
static bvhvec3 Turn( const bvhvec3 p, const float c, const float s ) { return bvhvec3( c * p.x + s * p.z, p.y, c * p.z - s * p.x ); }

// Render every step-th line of the screen, starting at line first. Each job renders its own lines.
static void RenderLines( uint32_t* buf, const bvhvec3 toLight, const float c, const float s, int first, int step )
{
	const int w = SCRWIDTH / 2; // the size of a half
	for (int y = first; y < SCRHEIGHT; y += step) for (int x = 0; x < SCRWIDTH; x++)
	{
		const BVH_Displaced& bvh = cubes[x < w ? 0 : 1];
		const float u = (x % w + 0.5f) / w, v = (y + 0.5f) / SCRHEIGHT; // the center of the pixel, in its half
		const bvhvec3 pixel = topLeft + u * (topRight - topLeft) + v * (bottomLeft - topLeft);
		Ray ray( Turn( eye, c, s ), Turn( tinybvh_normalize( pixel - eye ), c, s ) );
		bvh.Intersect( ray ); // Intersect and IsOccluded only read the BVH, so many threads can use it at once.
		if (ray.hit.t == BVH_FAR) // the background: dark blue, lighter towards the top
		{
			buf[x + y * SCRWIDTH] = (uint32_t)(40 - 25 * v) * 0x10000 + (uint32_t)(50 - 30 * v) * 0x100 + (uint32_t)(80 - 40 * v);
			continue;
		}
		// Light: the normal of the micro-triangle that was hit, a shadow ray, and Blinn-Phong highlights, as in
		// minimal_displaced.cpp. The micro-triangles are small enough to look smooth. (GetShadingNormal does not suit a
		// creased surface: it blends the base triangles' corner normals, which are averaged across the creases.)
		const bvhvec3 N = bvh.GetNormal( ray ), hit = ray.O + ray.hit.t * ray.D;
		float light = tinybvh_max( 0.0f, tinybvh_dot( N, toLight ) ), highlight = 0;
		if (light > 0 && bvh.IsOccluded( Ray( hit + 0.0001f * N, toLight ), ray )) light = 0; // with its primary ray: as minimal_displaced.cpp
		if (light > 0) highlight = powf( tinybvh_max( 0.0f, tinybvh_dot( N, tinybvh_normalize( toLight - ray.D ) ) ), 60 );
		const bvhvec3 color = (bvhvec3( 1, 0.75f, 0.45f ) * (0.25f + 0.8f * light) + bvhvec3( 0.6f * highlight )) * 255;
		buf[x + y * SCRWIDTH] = ((int)tinybvh_min( color.x, 255.0f ) << 16)
			+ ((int)tinybvh_min( color.y, 255.0f ) << 8) + (int)tinybvh_min( color.z, 255.0f );
	}
}

void Tick( float deltaTime, fenster&, uint32_t* buf ) // deltaTime: seconds since the previous frame
{
	// The cube turns once in 20 seconds. The camera and the light stay where they are.
	static float time = 0;
	time += deltaTime;
	const float angle = time * 6.2831853f / 20, c = cosf( -angle ), s = sinf( -angle );
	const bvhvec3 toLight = Turn( tinybvh_normalize( up - side - 1.5f * view ), c, s ); // from the upper left, in front
	// tinybvh_parallel_for runs a job for i = 0..63 on TinyBVH's own thread pool; job i renders every 64th line.
	tinybvh_parallel_for( cubes[0].context, 64, [=]( uint32_t i ) { RenderLines( buf, toLight, c, s, (int)i, 64 ); } );
	for (int i = 0; i < SCRHEIGHT; i++) buf[SCRWIDTH / 2 - 1 + i * SCRWIDTH] = buf[SCRWIDTH / 2 + i * SCRWIDTH] = 0;
}

void Shutdown() {}
