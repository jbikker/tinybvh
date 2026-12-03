// This example renders hair on the GPU. Each hair is a cubic curve, cut into straight capsules (segments with a
// linear radius, as in linear swept spheres) or into curve pieces that are intersected with roving capsules:
// Modeling Hair Strands with Roving Capsules, Reshetov & Hart, 2024.
// Also see: https://www.shadertoy.com/view/4ffXWs - And:
// https://mmzala.github.io/blog/hair-geometry / https://github.com/mmzala/vkhrt
//
// The viewer shows white hair and a grey bunny body under the sky_15 skydome: one cosine-weighted sky sample with a
// shadow ray per pixel per frame, jittered primary rays, accumulated while the camera stands still.
// The first run of a variant writes a build cache (cache/hair_*.bin, about 250 MB for the default); later runs start
// from it in about a second. Delete the file to rebuild.
//
// Command line (no arguments: interactive viewer of pbrt-v4's bunny fur):
//   [model ..] render <variant> <frames> [bounces [exposure [skylight]]]   headless: frame time and convergence (RMSE against the last frame)
//       per view; writes cache/render<n>.ppm
//   [model <file.hair | file.data>] bench <rounds> <launches> <variant> [variant ..]
//       headless: hit check of each variant against curve:1, then the kernel time per view, variants interleaved
//   [model ..] stats 0 0 <variant> [variant ..]   hit check plus node visits and primitive tests per ray
//   [model ..] tlas                              BVH_Hair BLASses in kernels/tlasblas.cl against traverse_hair.cl
//   variants hairc:<k> / hairx:<k>: tinybvh::BVH_Hair, compact or explicit storage, at most k pieces per leaf
//   variants cpuc:<k> / cpux:<k> (bench only): BVH_Hair::Intersect on the CPU, checked against curve:1 and the GPU
//   variant: <cut>:<k>[:<c_int>[:<width>]], with cut
//     seg      k uniform segments per curve          curve      k uniform curve pieces per curve
//     segerr   segments, chord error below k percent of the local radius
//     segarea  k segments per curve on average, split where box area drops most (global budget)
//     segmix   as segarea, starting from segerr:50   curvearea  as segarea, for curve pieces
//   c_int (default 1) steers the leaf size of the SAH build; width 4 (default) or 2 children per node.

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
#include <thread>

// View pyramid for a pinhole camera
struct View { bvhvec4 eye, view; };
static View views[] = { // bunny fur; other models get views from their bounds
	{ bvhvec4( -1.94f, 13.7f, 21.4f, 0 ), bvhvec4( 0.08f, -6.56f, -21.4f, 0 ) }, // pbrt's camera, moved closer (the view here is wider)
	{ bvhvec4( -1.0f, 9.0f, 9.0f, 0 ), bvhvec4( 0.08f, -2.0f, -10.0f, 0 ) }, // close-up
	{ bvhvec4( -24.0f, 9.0f, 0.5f, 0 ), bvhvec4( 1.0f, -0.05f, 0, 0 ) }, // grazing, along the bunny's side
};
constexpr int viewCount = sizeof( views ) / sizeof( View );
struct RenderData { bvhvec4 eye, view, p0, p1, p2; } rd;

// Camera pyramid from eye and view direction
void SetView( const bvhvec4 eye, const bvhvec4 view )
{
	rd.eye = eye, rd.view = tinybvh_normalize( view );
	const bvhvec3 right = tinybvh_normalize( tinybvh_cross( bvhvec3( 0, 1, 0 ), rd.view ) ), up = 0.8f * tinybvh_cross( rd.view, right );
	const bvhvec3 C = rd.eye + 1.2f * rd.view;
	rd.p0 = C - right + up, rd.p1 = C + right + up, rd.p2 = C - right - up;
}

// One way to put the hair on the GPU: cuts, BVH, buffers and kernels.
struct Variant
{
	char name[32] = {};
	bool segments = true; // capsules, or curve pieces with roving capsules
	int cut = 0, k = 25; // cut: 0 uniform, 1 chord error below k percent, 2 area budget, 3 area budget after chord error 50 percent
	float cint = 1;
	int width = 4;
	bool stats = false;
	int lib = 0; // 1: tinybvh::BVH_Hair, compact storage; 2: BVH_Hair, explicit storage (k = maxLeafPieces)
	char info[256] = {};
	std::vector<uint32_t> primCurve; // curve of each primitive, in leaf order
	Kernel* trace = 0, * render = 0;
	Buffer* nodes = 0, * prims = 0, * curveBuf = 0;
	uint32_t primCount = 0, nodeCount = 0;
	float buildSec = 0;
};
static Variant active;
static Buffer* pixels = 0, * hits = 0, * accum = 0;

// Bunny body (triangles in leaf order, 4-wide nodes) and skydome
static std::vector<bvhvec4> meshSoup; // 3 vertices per triangle
static Buffer* meshNodes = 0, * meshTris = 0, * skyBuf = 0;
static int skyW = 0, skyH = 0;
static uint32_t frame = 0;
static float exposure = 1.5f;
static int bounces = 3; // diffuse bounces per path; the last one is a shadow ray to the sky
static float skyLight = 2.5f; // scale on the sky as a light source (brighter hair); the visible sky is not scaled

// Curves in power basis: 4 bvhvec4 per curve (xyz, radius in w); C(t) = a + t (b + t (c + t d))
static uint32_t curveCount = 0;
static bvhvec4* curves = 0;
static std::vector<bvhvec4> bezier; // the same curves as Bezier control points (radius in w), for tinybvh::BVH_Hair
static float rootRadius = 0;
static bvhvec4 CurvePos( const bvhvec4* q, const float t ) { return q[0] + t * (q[1] + t * (q[2] + t * q[3])); }
static bvhvec4 CurveVel( const bvhvec4* q, const float t ) { return q[1] + t * (2.0f * q[2] + 3.0f * t * q[3]); }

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
	bvhvec3* P = new bvhvec3[curveCount * 4];
	s.read( (char*)P, curveCount * 4 * sizeof( bvhvec3 ) );
	curves = new bvhvec4[curveCount * 4];
	const float r0 = 0.5f * width0 * scale, r1 = 0.5f * width1 * scale;
	rootRadius = r0;
	for (uint32_t i = 0; i < curveCount; i++)
	{
		// Bezier to power basis; the radius is linear in t
		const bvhvec3 B0 = P[i * 4] * scale, B1 = P[i * 4 + 1] * scale, B2 = P[i * 4 + 2] * scale, B3 = P[i * 4 + 3] * scale;
		bvhvec4* q = curves + i * 4;
		q[0] = bvhvec4( B0, r0 ), q[1] = bvhvec4( 3.0f * (B1 - B0), r1 - r0 );
		bezier.push_back( bvhvec4( B0, r0 ) ), bezier.push_back( bvhvec4( B1, r0 + (r1 - r0) / 3 ) );
		bezier.push_back( bvhvec4( B2, r0 + 2 * (r1 - r0) / 3 ) ), bezier.push_back( bvhvec4( B3, r1 ) );
		q[2] = bvhvec4( 3.0f * (B2 - 2.0f * B1 + B0), 0 ), q[3] = bvhvec4( B3 - 3.0f * B2 + 3.0f * B1 - B0, 0 );
	}
	delete[] P;
	// the bunny body, in the same object space
	std::vector<bvhvec3> V( vertCount );
	std::vector<uint32_t> idx( triCount * 3 );
	s.read( (char*)V.data(), vertCount * sizeof( bvhvec3 ) ), s.read( (char*)idx.data(), triCount * 12 );
	if (!s) { printf( "%s: mesh data missing\n", file ); exit( 1 ); }
	meshSoup.resize( triCount * 3 );
	for (uint32_t i = 0; i < triCount * 3; i++) meshSoup[i] = bvhvec4( V[idx[i]] * scale, 0 );
	printf( "%s: %u curves, body %u triangles\n", file, curveCount, triCount );
}

// Skydome from the float cache of the foliage example's SkyDome (testdata/sky_15.hdr.bin): int width, int height,
// then width * height RGB floats holding the square root of the radiance.
void LoadSky( const char* file )
{
	std::fstream s{ file, s.binary | s.in };
	s.read( (char*)&skyW, 4 ), s.read( (char*)&skyH, 4 );
	if (!s || skyW <= 0 || skyH <= 0) { printf( "%s: no sky\n", file ); exit( 1 ); }
	std::vector<float> rgb( (size_t)skyW * skyH * 3 );
	s.read( (char*)rgb.data(), rgb.size() * 4 );
	for (float& c : rgb) c *= c;
	skyBuf = new Buffer( (uint32_t)(rgb.size() * 4), rgb.data() );
	skyBuf->CopyToDevice(); // the buffer points into rgb
	printf( "%s: %d x %d\n", file, skyW, skyH );
}

// Polylines to cubic curves, one per polyline segment, in power basis. catmullRom: uniform Catmull-Rom through the
// points (ends duplicated); otherwise the points are uniform cubic B-spline control points (one curve per 4-point window).
static void PolylinesToCurves( const std::vector<bvhvec4>& pts, const std::vector<uint32_t>& start, const bool catmullRom )
{
	std::vector<bvhvec4> out;
	rootRadius = 0, bezier.clear();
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
			out.push_back( B0 ), out.push_back( 3.0f * (B1 - B0) ), out.push_back( 3.0f * (B2 - 2.0f * B1 + B0) );
			out.push_back( B3 - 3.0f * B2 + 3.0f * B1 - B0 );
			rootRadius = tinybvh_max( rootRadius, B0.w );
		}
	}
	curveCount = (uint32_t)(out.size() / 4);
	curves = new bvhvec4[out.size()];
	memcpy( curves, out.data(), out.size() * sizeof( bvhvec4 ) );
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
// All strands (the example used to keep every 100th); radius 0.2, ends duplicated once (phantom ends).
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

// Views from the bounds of the curves: front, close-up, grazing along the side
void ViewsFromBounds()
{
	bvhvec3 bmin( BVH_FAR ), bmax( -BVH_FAR );
	for (uint32_t i = 0; i < curveCount; i++) bmin = tinybvh_min( bmin, bvhvec3( curves[i * 4] ) ), bmax = tinybvh_max( bmax, bvhvec3( curves[i * 4] ) );
	const bvhvec3 c = 0.5f * (bmin + bmax), e = bmax - bmin;
	const float d = tinybvh_max( e.x, tinybvh_max( e.y, e.z ) );
	views[0] = { bvhvec4( c + bvhvec3( 0, 0.15f * d, 1.3f * d ), 0 ), bvhvec4( 0, -0.15f, -1.3f, 0 ) };
	views[1] = { bvhvec4( c + bvhvec3( 0.1f * d, 0.1f * d, 0.75f * d ), 0 ), bvhvec4( -0.1f, -0.1f, -0.75f, 0 ) };
	views[2] = { bvhvec4( c + bvhvec3( 1.4f * d, 0.05f * d, 0.5f * e.z ), 0 ), bvhvec4( -1, -0.03f, 0, 0 ) };
}

// Bezier control points of piece [t0, t1] of curve q
static void PieceBezier( const bvhvec4* q, const float t0, const float t1, bvhvec4* B )
{
	const float h = t1 - t0;
	B[0] = CurvePos( q, t0 ), B[3] = CurvePos( q, t1 );
	B[1] = B[0] + (h / 3) * CurveVel( q, t0 ), B[2] = B[3] - (h / 3) * CurveVel( q, t1 );
}

// Largest distance between curve q and the chord over [ta, tb], relative to the local radius
static float ChordErr( const bvhvec4* q, const float ta, const float tb )
{
	const bvhvec4 A = CurvePos( q, ta ), B = CurvePos( q, tb );
	const bvhvec3 d = bvhvec3( B ) - bvhvec3( A );
	const float L2 = tinybvh_dot( d, d );
	float worst = 0;
	for (int s = 1; s < 16; s++)
	{
		const bvhvec4 P = CurvePos( q, ta + (tb - ta) * s / 16.0f );
		const bvhvec3 v = bvhvec3( P ) - bvhvec3( A );
		const float u = L2 > 0 ? tinybvh_min( 1.0f, tinybvh_max( 0.0f, tinybvh_dot( v, d ) / L2 ) ) : 0;
		worst = tinybvh_max( worst, tinybvh_length( v - u * d ) / P.w );
	}
	return worst;
}

// Cut parameters of curve q: k uniform pieces, or (tol > 0) bisection until the chord error is below tol
static void CutCurve( const bvhvec4* q, const int k, const float tol, std::vector<float>& ts )
{
	ts.clear();
	if (tol <= 0) { for (int j = 0; j <= k; j++) ts.push_back( (float)j / k ); return; }
	ts.push_back( 0 );
	auto split = [&]( auto&& self, const float ta, const float tb, const int depth ) -> void
	{
		if (depth < 8 && ChordErr( q, ta, tb ) > tol) self( self, ta, 0.5f * (ta + tb), depth + 1 ), self( self, 0.5f * (ta + tb), tb, depth + 1 );
		else ts.push_back( tb );
	};
	split( split, 0, 1, 0 );
}

// Box of piece [ta, tb] of curve q: the hull of its Bezier points plus the largest radius (curve piece), or the
// box of the capsule over its chord (segment).
static bvhaabb PieceBox( const bvhvec4* q, const float ta, const float tb, const bool segment )
{
	bvhaabb b;
	if (!segment)
	{
		bvhvec4 B[4];
		PieceBezier( q, ta, tb, B );
		float rmax = 0;
		b.minBounds = bvhvec3( BVH_FAR ), b.maxBounds = bvhvec3( -BVH_FAR );
		for (int m = 0; m < 4; m++) b.minBounds = tinybvh_min( b.minBounds, bvhvec3( B[m] ) ),
			b.maxBounds = tinybvh_max( b.maxBounds, bvhvec3( B[m] ) ), rmax = tinybvh_max( rmax, B[m].w );
		b.minBounds = b.minBounds - bvhvec3( rmax ), b.maxBounds = b.maxBounds + bvhvec3( rmax );
	}
	else
	{
		const bvhvec4 A = CurvePos( q, ta ), B = CurvePos( q, tb );
		b.minBounds = tinybvh_min( bvhvec3( A ) - bvhvec3( A.w ), bvhvec3( B ) - bvhvec3( B.w ) );
		b.maxBounds = tinybvh_max( bvhvec3( A ) + bvhvec3( A.w ), bvhvec3( B ) + bvhvec3( B.w ) );
	}
	return b;
}
static float HalfArea( const bvhaabb& b ) { return tinybvh_halfarea( b.maxBounds - b.minBounds ); }

// Run body( chunk, first, last ) over [0, n) in up to 256 chunks on tinyBVH's job system (the built-in thread pool of
// a default BVHContext). Chunk boundaries depend on n only, so results that are gathered per chunk are deterministic.
template <class F> static void ParallelChunks( const uint32_t n, const F& body )
{
	const uint32_t chunks = tinybvh_max( 1u, tinybvh_min( 256u, n / 1024 ) );
	tinybvh_parallel_for( BVHContext(), chunks, [&]( uint32_t c ) { body( c, (uint32_t)((uint64_t)n * c / chunks), (uint32_t)((uint64_t)n * (c + 1) / chunks) ); } );
}

// Cuts for all curves: curve i has pieces between ts[first[i]], .., ts[first[i + 1] - 1]. See Variant::cut.
// The area budget keeps a max-heap of pieces by the box area their best split (at 1/4, 1/2 or 3/4) saves.
static void MakeCuts( const Variant& v, std::vector<uint32_t>& first, std::vector<float>& ts )
{
	first.assign( curveCount + 1, 0 ), ts.clear();
	std::vector<float> tmp;
	if (v.cut < 2)
	{
		// per chunk of curves on the job system, then concatenated in curve order
		std::vector<std::vector<float>> part( 256 );
		std::vector<uint32_t> count( curveCount );
		ParallelChunks( curveCount, [&]( const uint32_t c, const uint32_t a, const uint32_t b )
		{
			std::vector<float> cut, & out = part[c];
			for (uint32_t i = a; i < b; i++)
			{
				CutCurve( curves + i * 4, v.k, v.cut ? v.k * 0.01f : 0, cut );
				count[i] = (uint32_t)cut.size(), out.insert( out.end(), cut.begin(), cut.end() );
			}
		} );
		for (uint32_t i = 0; i < curveCount; i++) first[i + 1] = first[i] + count[i];
		ts.reserve( first[curveCount] );
		for (auto& c : part) ts.insert( ts.end(), c.begin(), c.end() );
		return;
	}
	struct Piece { uint32_t curve; float ta, tb, tsplit, gain; };
	std::vector<Piece> pieces;
	auto evaluate = [&]( Piece& p )
	{
		const bvhvec4* q = curves + p.curve * 4;
		const float area = HalfArea( PieceBox( q, p.ta, p.tb, v.segments ) );
		p.gain = -1;
		for (int c = 1; c < 4; c++)
		{
			const float tm = p.ta + (p.tb - p.ta) * c * 0.25f;
			const float g = area - HalfArea( PieceBox( q, p.ta, tm, v.segments ) ) - HalfArea( PieceBox( q, tm, p.tb, v.segments ) );
			if (g > p.gain) p.gain = g, p.tsplit = tm;
		}
	};
	const size_t budget = (size_t)v.k * curveCount;
	std::vector<std::pair<float, uint32_t>> heap;
	pieces.reserve( budget ), heap.reserve( budget );
	for (uint32_t i = 0; i < curveCount; i++)
	{
		CutCurve( curves + i * 4, 1, v.cut == 3 ? 0.5f : 0, tmp ); // cut 3 starts from the chord error cuts
		for (size_t j = 1; j < tmp.size(); j++) pieces.push_back( { i, tmp[j - 1], tmp[j], 0, 0 } );
	}
	for (uint32_t i = 0; i < (uint32_t)pieces.size(); i++) evaluate( pieces[i] ), heap.push_back( { pieces[i].gain, i } );
	std::make_heap( heap.begin(), heap.end() );
	while (pieces.size() < budget)
	{
		std::pop_heap( heap.begin(), heap.end() );
		const uint32_t i = heap.back().second;
		heap.pop_back();
		Piece right = pieces[i];
		right.ta = pieces[i].tb = pieces[i].tsplit;
		evaluate( pieces[i] ), evaluate( right );
		pieces.push_back( right );
		heap.push_back( { pieces[i].gain, i } ), std::push_heap( heap.begin(), heap.end() );
		heap.push_back( { right.gain, (uint32_t)pieces.size() - 1 } ), std::push_heap( heap.begin(), heap.end() );
	}
	std::sort( pieces.begin(), pieces.end(), []( const Piece& a, const Piece& b ) { return a.curve < b.curve || (a.curve == b.curve && a.ta < b.ta); } );
	for (size_t j = 0; j < pieces.size(); j++)
	{
		if (j == 0 || pieces[j].curve != pieces[j - 1].curve) first[pieces[j].curve] = (uint32_t)ts.size(), ts.push_back( pieces[j].ta );
		ts.push_back( pieces[j].tb );
	}
	first[curveCount] = (uint32_t)ts.size();
}

// Child references: msb set for a leaf, count - 1 in bits 27..30, the first primitive (leaf order) in bits 0..26.
// Leaves of more than 16 primitives become nodes over groups.
static uint32_t LeafCode( const uint32_t first, const uint32_t count ) { return 0x80000000u | ((count - 1) << 27) | first; }

// 2-wide nodes: child boxes, references in the w components
struct Node2 { bvhvec3 lmin; uint32_t left; bvhvec3 lmax; uint32_t right; bvhvec3 rmin; uint32_t pad0; bvhvec3 rmax; uint32_t pad1; };
static uint32_t LeafRef2( std::vector<Node2>& out, const uint32_t first, const uint32_t count, const bvhvec3& bmin, const bvhvec3& bmax )
{
	if (count <= 16) return LeafCode( first, count );
	const uint32_t slot = (uint32_t)out.size(), half = (count + 1) / 2;
	out.push_back( {} );
	const uint32_t l = LeafRef2( out, first, half, bmin, bmax ), r = LeafRef2( out, first + half, count - half, bmin, bmax );
	Node2& n = out[slot];
	n.lmin = n.rmin = bmin, n.lmax = n.rmax = bmax, n.left = l, n.right = r;
	return slot;
}
static uint32_t NodeRef2( std::vector<Node2>& out, const BVH& bvh, const uint32_t nodeIdx )
{
	const BVH::BVHNode& n = bvh.bvhNode[nodeIdx];
	if (n.isLeaf()) return LeafRef2( out, n.leftFirst, n.triCount, n.aabbMin, n.aabbMax );
	const uint32_t slot = (uint32_t)out.size();
	out.push_back( {} );
	uint32_t a = n.leftFirst, b = n.leftFirst + 1; // larger child first
	const BVH::BVHNode* A = &bvh.bvhNode[a], * B = &bvh.bvhNode[b];
	if (tinybvh_halfarea( A->aabbMax - A->aabbMin ) < tinybvh_halfarea( B->aabbMax - B->aabbMin )) std::swap( a, b ), std::swap( A, B );
	const uint32_t l = NodeRef2( out, bvh, a ), r = NodeRef2( out, bvh, b );
	Node2& o = out[slot];
	o.lmin = A->aabbMin, o.lmax = A->aabbMax, o.rmin = B->aabbMin, o.rmax = B->aabbMax, o.left = l, o.right = r;
	return slot;
}

// 4-wide nodes: child boxes per axis, then the four references (0: no child)
struct Node4 { float xmin[4], xmax[4], ymin[4], ymax[4], zmin[4], zmax[4]; uint32_t child[4]; };
static void SetBox4( Node4& n, const int i, const bvhvec3& bmin, const bvhvec3& bmax )
{
	n.xmin[i] = bmin.x, n.ymin[i] = bmin.y, n.zmin[i] = bmin.z, n.xmax[i] = bmax.x, n.ymax[i] = bmax.y, n.zmax[i] = bmax.z;
}
static uint32_t LeafRef4( std::vector<Node4>& out, const uint32_t first, const uint32_t count, const bvhvec3& bmin, const bvhvec3& bmax )
{
	if (count <= 16) return LeafCode( first, count );
	const uint32_t slot = (uint32_t)out.size(), part = (count + 3) / 4;
	out.push_back( {} );
	uint32_t ref[4] = {}, at = first;
	for (int i = 0; i < 4 && at < first + count; i++, at += part) ref[i] = LeafRef4( out, at, tinybvh_min( part, first + count - at ), bmin, bmax );
	Node4& n = out[slot];
	for (int i = 0; i < 4; i++) SetBox4( n, i, bmin, bmax ), n.child[i] = ref[i];
	return slot;
}
static uint32_t NodeRef4( std::vector<Node4>& out, const MBVH<4>& m, const uint32_t nodeIdx )
{
	const MBVH<4>::MBVHNode& n = m.mbvhNode[nodeIdx];
	if (n.isLeaf()) return LeafRef4( out, n.firstTri, n.triCount, n.aabbMin, n.aabbMax );
	const uint32_t slot = (uint32_t)out.size();
	out.push_back( {} );
	uint32_t ref[4] = {};
	for (uint32_t i = 0; i < n.childCount; i++) ref[i] = NodeRef4( out, m, n.child[i] );
	Node4& o = out[slot];
	for (int i = 0; i < 4; i++)
	{
		if (i < (int)n.childCount) SetBox4( o, i, m.mbvhNode[n.child[i]].aabbMin, m.mbvhNode[n.child[i]].aabbMax );
		else SetBox4( o, i, bvhvec3( 1e30f ), bvhvec3( 1e30f ) );
		o.child[i] = ref[i];
	}
	return slot;
}

// The body's BVH: SAH build over the triangles, 4-wide nodes, triangles in leaf order (empty: one dummy entry).
void BuildMesh()
{
	if (meshSoup.empty())
	{
		meshNodes = new Buffer( sizeof( Node4 ), new Node4[1] ), meshTris = new Buffer( 3 * sizeof( bvhvec4 ), new bvhvec4[3] );
		return;
	}
	BVH bvh;
	bvh.Build( meshSoup.data(), (uint32_t)meshSoup.size() / 3 );
	MBVH<4> m;
	m.ConvertFrom( bvh );
	static std::vector<Node4> out; // the buffers keep pointers to these
	static std::vector<bvhvec4> tris;
	out.clear(), NodeRef4( out, m, 0 );
	tris.resize( bvh.idxCount * 3 );
	for (uint32_t i = 0; i < bvh.idxCount; i++) for (int j = 0; j < 3; j++) tris[i * 3 + j] = meshSoup[bvh.primIdx[i] * 3 + j];
	meshNodes = new Buffer( (uint32_t)(out.size() * sizeof( Node4 )), out.data() );
	meshTris = new Buffer( (uint32_t)(tris.size() * sizeof( bvhvec4 )), tris.data() );
	meshNodes->CopyToDevice(), meshTris->CopyToDevice();
}

// Startup timing: Phase( name ) adds the seconds since the previous call to a summary that Init prints.
static std::chrono::high_resolution_clock::time_point phaseStart = std::chrono::high_resolution_clock::now();
static char phaseLog[512] = "";
static void Phase( const char* name )
{
	const auto now = std::chrono::high_resolution_clock::now();
	const size_t n = strlen( phaseLog );
	snprintf( phaseLog + n, sizeof( phaseLog ) - n, "%s%s %.2f", n ? ", " : "", name, std::chrono::duration<float>( now - phaseStart ).count() );
	phaseStart = now;
}

// Build cache (4-wide variants): cache/hair_<curve hash>_<variant>.bin keeps what is slow to compute and small to
// store: cut counts and cut parameters (1 byte when all are multiples of 1/256, as bisection gives), the leaf
// order of the pieces and the node child references. Everything else, including the child boxes, is rebuilt
// on load. Delete the file to force a rebuild.
static uint64_t CurveHash()
{
	uint64_t h = 14695981039346656037ull;
	const uint32_t* w = (const uint32_t*)curves;
	for (size_t i = 0; i < (size_t)curveCount * 16; i++) h = (h ^ w[i]) * 1099511628211ull;
	return h;
}
static std::string CacheName( const Variant& v )
{
	char name[128];
	snprintf( name, sizeof( name ), "cache/hair_%016llx_%s.bin", (unsigned long long)CurveHash(), v.name );
	for (char* c = name + 6; *c; c++) if (*c == ':') *c = '_';
	return name;
}
struct CacheHeader { char magic[4]; uint32_t version, curveCount, cuts, pieces, nodes, cutBytes; float cint; char info[256]; };
static void SaveHairCache( const Variant& v, const std::vector<uint32_t>& first, const std::vector<float>& ts,
	const std::vector<uint32_t>& leafOrder, const std::vector<Node4>& nodes )
{
	std::error_code ec;
	std::filesystem::create_directories( "cache", ec );
	std::ofstream f( CacheName( v ), std::ios::binary );
	if (!f) return; // no cache, no problem
	CacheHeader h = { { 'T', 'H', 'C', '1' }, 1, curveCount, (uint32_t)ts.size(), (uint32_t)leafOrder.size(), (uint32_t)nodes.size(), 1, v.cint };
	for (const float t : ts) if (t * 256 != floorf( t * 256 )) { h.cutBytes = 4; break; }
	memcpy( h.info, v.info, sizeof( h.info ) );
	f.write( (const char*)&h, sizeof( h ) );
	std::vector<uint16_t> counts( curveCount );
	for (uint32_t i = 0; i < curveCount; i++) counts[i] = (uint16_t)(first[i + 1] - first[i]);
	f.write( (const char*)counts.data(), counts.size() * 2 );
	if (h.cutBytes == 1)
	{
		std::vector<uint8_t> q( ts.size() ); // t = q / 256, and t = 1 as 0 (the last cut of a curve is always 1)
		for (size_t j = 0; j < ts.size(); j++) q[j] = (uint8_t)(ts[j] * 256);
		f.write( (const char*)q.data(), q.size() );
	}
	else f.write( (const char*)ts.data(), ts.size() * 4 );
	f.write( (const char*)leafOrder.data(), leafOrder.size() * 4 );
	for (const Node4& n : nodes) f.write( (const char*)n.child, 16 );
}
static bool LoadHairCache( Variant& v, std::vector<uint32_t>& first, std::vector<float>& ts, std::vector<uint32_t>& leafOrder, std::vector<Node4>& nodes )
{
	if (v.width != 4) return false;
	std::ifstream f( CacheName( v ), std::ios::binary );
	CacheHeader h;
	if (!f || !f.read( (char*)&h, sizeof( h ) ) || memcmp( h.magic, "THC1", 4 ) || h.version != 1 || h.curveCount != curveCount || h.cint != v.cint) return false;
	std::vector<uint16_t> counts( curveCount );
	f.read( (char*)counts.data(), counts.size() * 2 );
	first.assign( curveCount + 1, 0 );
	for (uint32_t i = 0; i < curveCount; i++) first[i + 1] = first[i] + counts[i];
	if (first[curveCount] != h.cuts) return false;
	ts.resize( h.cuts );
	if (h.cutBytes == 1)
	{
		std::vector<uint8_t> q( h.cuts );
		f.read( (char*)q.data(), q.size() );
		for (uint32_t i = 0; i < curveCount; i++) for (uint32_t j = first[i]; j < first[i + 1]; j++)
			ts[j] = j + 1 == first[i + 1] ? 1.0f : q[j] * (1.0f / 256);
	}
	else f.read( (char*)ts.data(), ts.size() * 4 );
	leafOrder.resize( h.pieces ), nodes.resize( h.nodes );
	f.read( (char*)leafOrder.data(), leafOrder.size() * 4 );
	for (Node4& n : nodes) f.read( (char*)n.child, 16 );
	if (!f) return false;
	memcpy( v.info, h.info, sizeof( v.info ) );
	return true;
}

// Build a variant from the curves: cuts, piece boxes, SAH BVH, primitives in leaf order, nodes, kernels.
void BuildVariant( Variant& v )
{
	const auto t0 = std::chrono::high_resolution_clock::now();
	if (v.lib)
	{
		// tinybvh::BVH_Hair: chord tolerance 0.25 (its default), leaf cap k, the chosen storage; upload what its accessors give
		Phase( "before build" );
		BVH_Hair h;
		h.hairSettings.maxLeafPieces = v.k, h.c_int = v.cint;
		h.hairSettings.storage = v.lib == 1 ? BVH_Hair::STORE_COMPACT : BVH_Hair::STORE_EXPLICIT;
		// BVH_Hair's own Save / Load as the build cache: the file name holds the curve hash and the variant
		std::string file = CacheName( v );
		file.replace( file.size() - 4, 4, ".hairbvh" );
		if (!h.Load( file.c_str(), bezier.data(), curveCount ))
		{
			h.Build( bezier.data(), curveCount );
			std::error_code ec;
			std::filesystem::create_directories( "cache", ec );
			h.Save( file.c_str() );
		}
		Phase( "BVH_Hair" );
		v.primCount = h.PieceCount(), v.nodeCount = h.usedNodes;
		v.primCurve.resize( v.primCount );
		for (uint32_t i = 0; i < v.primCount; i++) v.primCurve[i] = h.GetCurve( i );
		snprintf( v.info, sizeof( v.info ), "BVH_Hair %s, pieces per curve %.2f, %.1f MB nodes + %.1f MB pieces", v.lib == 1 ? "compact" : "explicit",
			(float)v.primCount / curveCount, v.nodeCount * 112 / 1048576.0f, (float)v.primCount * h.PieceBytes() / 1048576.0f );
		v.nodes = new Buffer( v.nodeCount * (uint32_t)sizeof( BVH_Hair::Node ), (void*)h.GetNodes() );
		v.prims = new Buffer( v.primCount * h.PieceBytes(), (void*)h.GetPieces() );
		v.curveBuf = new Buffer( curveCount * 4 * (uint32_t)sizeof( bvhvec4 ), (void*)h.GetCurves() );
		v.nodes->CopyToDevice(), v.prims->CopyToDevice(), v.curveBuf->CopyToDevice(); // the buffers point into h
		Phase( "upload" );
		char defines[256];
		sprintf( defines, "#define HAIR_LIB 1\n#define HAIR_COMPACT %d\n#define HAIR_BOUNCES %d\n#define HAIR_SKYLIGHT %.3ff\n#define ROCAP_END_DUP 0\n%s",
			v.lib == 1 ? 1 : 0, bounces, skyLight, v.stats ? "#define HAIR_STATS\n" : "" );
		v.trace = new Kernel( "kernels/hairviewer.cl", "Trace", defines );
		v.render = new Kernel( "kernels/hairviewer.cl", "Render", defines );
		Phase( "kernels" );
		v.buildSec = std::chrono::duration<float>( std::chrono::high_resolution_clock::now() - t0 ).count();
		return;
	}
	std::vector<uint32_t> first, leafOrder; // leafOrder: piece index per leaf-order position
	std::vector<float> ts;
	std::vector<Node2> out2;
	std::vector<Node4> out4;
	Phase( "before build" );
	const bool cached = LoadHairCache( v, first, ts, leafOrder, out4 );
	if (!cached) MakeCuts( v, first, ts );
	Phase( cached ? "cache" : "cuts" );
	// piece p runs from cut pieceAt[p] to pieceAt[p] + 1; curve i has one cut more than it has pieces
	v.primCount = (uint32_t)ts.size() - curveCount;
	std::vector<uint32_t> pieceAt( v.primCount ), cutCurve( ts.size() );
	ParallelChunks( curveCount, [&]( const uint32_t, const uint32_t a, const uint32_t b )
	{
		for (uint32_t i = a; i < b; i++) for (uint32_t j = first[i]; j < first[i + 1]; j++)
		{
			cutCurve[j] = i;
			if (j > first[i]) pieceAt[j - 1 - i] = j - 1;
		}
	} );
	if (!cached)
	{
		bvhaabb* box = new bvhaabb[v.primCount];
		std::vector<double> partArea( 256, 0 );
		ParallelChunks( v.primCount, [&]( const uint32_t c, const uint32_t a, const uint32_t b )
		{
			double sum = 0;
			for (uint32_t p = a; p < b; p++)
			{
				const uint32_t j = pieceAt[p];
				box[p] = PieceBox( curves + cutCurve[j] * 4, ts[j], ts[j + 1], v.segments ), sum += HalfArea( box[p] );
			}
			partArea[c] = sum;
		} );
		double area = 0;
		for (double d : partArea) area += d;
		// chord error over every 16th curve, relative to the local radius (worst per curve)
		std::vector<float> err( (curveCount + 15) / 16 );
		ParallelChunks( (uint32_t)err.size(), [&]( const uint32_t, const uint32_t a, const uint32_t b )
		{
			for (uint32_t e = a; e < b; e++)
			{
				const uint32_t i = e * 16;
				float worst = 0;
				for (uint32_t j = first[i] + 1; j < first[i + 1]; j++) worst = tinybvh_max( worst, ChordErr( curves + i * 4, ts[j - 1], ts[j] ) );
				err[e] = worst;
			}
		} );
		std::sort( err.begin(), err.end() );
		snprintf( v.info, sizeof( v.info ), "pieces per curve %.2f, box half-area sum %.1f, chord error / local radius p50 %.3f p99 %.3f max %.3f%s",
			(float)v.primCount / curveCount, area, err[err.size() / 2], err[err.size() * 99 / 100], err.back(), v.segments ? "" : " (not used: exact curve)" );
		Phase( "boxes" );
		BVH bvh;
		bvh.c_int = v.cint;
		bvh.BuildAABB( (bvhvec4*)box, v.primCount );
		delete[] box;
		Phase( "bvh" );
		leafOrder.assign( bvh.primIdx, bvh.primIdx + bvh.idxCount );
		if (v.width == 4)
		{
			MBVH<4> m;
			m.ConvertFrom( bvh );
			Phase( "mbvh4" );
			out4.reserve( m.usedNodes + 1024 ); // NodeRef4 makes at most one node per MBVH node, plus a few for large leaves
			NodeRef4( out4, m, 0 );
		}
		else
		{
			out2.reserve( bvh.usedNodes / 2 + 16 );
			NodeRef2( out2, bvh, 0 );
		}
		Phase( "nodes" );
		if (v.width == 4) SaveHairCache( v, first, ts, leafOrder, out4 );
		Phase( "save cache" );
	}
	else
	{
		// child boxes from the references: leaf children from their pieces (job system), then node children
		// bottom-up (children follow their parent); a missing child gets the box NodeRef4 writes for it
		ParallelChunks( (uint32_t)out4.size(), [&]( const uint32_t, const uint32_t a, const uint32_t b )
		{
			for (uint32_t n = a; n < b; n++) for (int k = 0; k < 4; k++)
			{
				const uint32_t ref = out4[n].child[k];
				bvhvec3 bmin( 1e30f ), bmax( 1e30f );
				if (ref & 0x80000000)
				{
					bmin = bvhvec3( BVH_FAR ), bmax = bvhvec3( -BVH_FAR );
					const uint32_t cnt = ((ref >> 27) & 15) + 1, firstPrim = ref & 0x7ffffff;
					for (uint32_t i = firstPrim; i < firstPrim + cnt; i++)
					{
						const uint32_t j = pieceAt[leafOrder[i]];
						const bvhaabb pb = PieceBox( curves + cutCurve[j] * 4, ts[j], ts[j + 1], v.segments );
						bmin = tinybvh_min( bmin, pb.minBounds ), bmax = tinybvh_max( bmax, pb.maxBounds );
					}
				}
				if (!ref || (ref & 0x80000000)) SetBox4( out4[n], k, bmin, bmax );
			}
		} );
		for (uint32_t n = (uint32_t)out4.size(); n-- > 0;) for (int k = 0; k < 4; k++)
		{
			const uint32_t ref = out4[n].child[k];
			if (!ref || (ref & 0x80000000)) continue;
			const Node4& c = out4[ref];
			bvhvec3 bmin( BVH_FAR ), bmax( -BVH_FAR );
			for (int m = 0; m < 4; m++) if (c.child[m])
				bmin = tinybvh_min( bmin, bvhvec3( c.xmin[m], c.ymin[m], c.zmin[m] ) ), bmax = tinybvh_max( bmax, bvhvec3( c.xmax[m], c.ymax[m], c.zmax[m] ) );
			SetBox4( out4[n], k, bmin, bmax );
		}
		Phase( "refit" );
	}
	// primitives in leaf order: capsule ends, or (curve, t0, t1)
	const uint32_t count = (uint32_t)leafOrder.size();
	std::vector<bvhvec4> prims( (v.segments ? 2 : 1) * count );
	v.primCurve.resize( count );
	ParallelChunks( count, [&]( const uint32_t, const uint32_t a, const uint32_t b )
	{
		for (uint32_t i = a; i < b; i++)
		{
			const uint32_t j = pieceAt[leafOrder[i]], c = cutCurve[j];
			if (v.segments) prims[2 * i] = CurvePos( curves + c * 4, ts[j] ), prims[2 * i + 1] = CurvePos( curves + c * 4, ts[j + 1] );
			else prims[i] = bvhvec4( *(float*)&c, ts[j], ts[j + 1], 0 );
			v.primCurve[i] = c;
		}
	} );
	Phase( "prims" );
	v.prims = new Buffer( (uint32_t)prims.size() * sizeof( bvhvec4 ), prims.data() );
	v.curveBuf = new Buffer( curveCount * 4 * sizeof( bvhvec4 ), curves );
	if (v.width == 4) v.nodeCount = (uint32_t)out4.size(), v.nodes = new Buffer( v.nodeCount * sizeof( Node4 ), out4.data() );
	else v.nodeCount = (uint32_t)out2.size(), v.nodes = new Buffer( v.nodeCount * sizeof( Node2 ), out2.data() );
	Phase( "buffers" );
	v.prims->CopyToDevice(), v.curveBuf->CopyToDevice(), v.nodes->CopyToDevice(); // the buffers point into local vectors
	Phase( "upload" );
	char defines[256];
	sprintf( defines, "#define HAIR_SEGMENTS %d\n#define HAIR_WIDE %d\n#define HAIR_BOUNCES %d\n#define HAIR_SKYLIGHT %.3ff\n#define ROCAP_END_DUP 0\n%s",
		v.segments ? 1 : 0, v.width, bounces, skyLight, v.stats ? "#define HAIR_STATS" : "" );
	v.trace = new Kernel( "kernels/hairviewer.cl", "Trace", defines );
	v.render = new Kernel( "kernels/hairviewer.cl", "Render", defines );
	Phase( "kernels" );
	v.buildSec = std::chrono::duration<float>( std::chrono::high_resolution_clock::now() - t0 ).count();
}

void FreeVariant( Variant& v )
{
	delete v.nodes, delete v.prims, delete v.curveBuf;
	v.nodes = v.prims = v.curveBuf = 0;
}

// Trace the current view into 'hits'; returns the kernel time in ms if timed.
// AMD only: VGPR, SGPR, spill and scratch counts of a program's Trace and Render kernels, from the code object metadata
// (msgpack: each kernel map's keys are sorted, so .private_segment_fixed_size and .sgpr_count come before .symbol,
// .vgpr_count and .vgpr_spill_count after it).
static uint32_t MsgpackUint( const uint8_t* p )
{
	if (p[0] < 0x80) return p[0];
	if (p[0] == 0xcc) return p[1];
	if (p[0] == 0xcd) return (p[1] << 8) | p[2];
	if (p[0] == 0xce) return ((uint32_t)p[1] << 24) | (p[2] << 16) | (p[3] << 8) | p[4];
	return ~0u;
}
void PrintKernelResources( Kernel* k, const char* label )
{
	if (!Kernel::isAMD || !k) return;
	size_t size = 0;
	clGetProgramInfo( k->GetProgram(), CL_PROGRAM_BINARY_SIZES, sizeof( size ), &size, 0 );
	if (size == 0) return;
	std::vector<uint8_t> bin( size + 64 );
	uint8_t* ptr = bin.data();
	clGetProgramInfo( k->GetProgram(), CL_PROGRAM_BINARIES, sizeof( ptr ), &ptr, 0 );
	auto find = [&]( const char* key, size_t from ) -> size_t {
		const size_t n = strlen( key );
		for (size_t i = from; i + n + 6 < size; i++) if (bin[i] == (0xa0 | n) && !memcmp( &bin[i + 1], key, n )) return i + 1 + n;
		return size;
	};
	auto lastBefore = [&]( const char* key, size_t from, size_t to ) -> uint32_t {
		size_t best = size;
		for (size_t at = find( key, from ); at < to; at = find( key, at )) best = at;
		return best < size ? MsgpackUint( &bin[best] ) : ~0u;
	};
	auto firstAfter = [&]( const char* key, size_t from, size_t to ) -> uint32_t {
		const size_t at = find( key, from );
		return at < to ? MsgpackUint( &bin[at] ) : ~0u;
	};
	size_t prevSymbol = 0;
	for (size_t pos = find( ".symbol", 0 ); pos < size; prevSymbol = pos, pos = find( ".symbol", pos ))
	{
		const uint8_t* q = &bin[pos];
		const bool fix = (q[0] & 0xe0) == 0xa0;
		const uint32_t len = fix ? (q[0] & 31) : q[0] == 0xd9 ? q[1] : 0;
		const std::string name( (const char*)q + (fix ? 1 : 2), len );
		const size_t nextSymbol = find( ".symbol", pos );
		printf( "isa %s %s: vgpr %u sgpr %u vgpr spill %u scratch %u bytes\n", label, name.c_str(), firstAfter( ".vgpr_count", pos, nextSymbol ),
			lastBefore( ".sgpr_count", prevSymbol, pos ), firstAfter( ".vgpr_spill_count", pos, nextSymbol ), lastBefore( ".private_segment_fixed_size", prevSymbol, pos ) );
	}
}

float TraceView( Variant& v, bool timed )
{
	v.trace->SetArguments( hits, v.nodes, v.prims, v.curveBuf, rd.eye, rd.p0, rd.p1, rd.p2 );
	cl_event e;
	v.trace->Run2D( oclint2( SCRWIDTH, SCRHEIGHT ), 0, 0, timed ? &e : 0 );
	if (!timed) return 0;
	clWaitForEvents( 1, &e );
	cl_ulong start, end;
	clGetEventProfilingInfo( e, CL_PROFILING_COMMAND_START, sizeof( cl_ulong ), &start, 0 );
	clGetEventProfilingInfo( e, CL_PROFILING_COMMAND_END, sizeof( cl_ulong ), &end, 0 );
	clReleaseEvent( e );
	return (end - start) * 1e-6f;
}

// Render one sample per pixel into the accumulator (frame 0 restarts it) and the display pixels; returns the
// kernel time in ms if timed.
float RenderFrame( Variant& v, bool timed )
{
	v.render->SetArguments( accum, pixels, frame, v.nodes, v.prims, v.curveBuf, meshNodes, meshTris, meshSoup.empty() ? 0 : 1,
		skyBuf, skyW, skyH, exposure, rd.eye, rd.p0, rd.p1, rd.p2 );
	cl_event e;
	v.render->Run2D( oclint2( SCRWIDTH, SCRHEIGHT ), 0, 0, timed ? &e : 0 );
	frame++;
	if (!timed) return 0;
	clWaitForEvents( 1, &e );
	cl_ulong start, end;
	clGetEventProfilingInfo( e, CL_PROFILING_COMMAND_START, sizeof( cl_ulong ), &start, 0 );
	clGetEventProfilingInfo( e, CL_PROFILING_COMMAND_END, sizeof( cl_ulong ), &end, 0 );
	clReleaseEvent( e );
	return (end - start) * 1e-6f;
}

// Write the display pixels as a binary PPM
void WritePPM( const char* name )
{
	pixels->CopyFromDevice();
	FILE* f = fopen( name, "wb" );
	if (!f) { printf( "cannot write %s\n", name ); exit( 1 ); }
	fprintf( f, "P6 %d %d 255\n", SCRWIDTH, SCRHEIGHT );
	const uint32_t* px = (uint32_t*)pixels->GetHostPtr();
	for (int i = 0; i < SCRWIDTH * SCRHEIGHT; i++) { const uint8_t c[3] = { (uint8_t)(px[i] >> 16), (uint8_t)(px[i] >> 8), (uint8_t)px[i] }; fwrite( c, 1, 3, f ); }
	fclose( f );
}

// Headless render: per view, 'frames' frames from a fresh accumulator; prints the median frame time and the RMSE
// (display values, 0..255) of the image after 1, 4, 16, .. frames against the last one, and writes cache/render<n>.ppm.
void RenderBench( Variant& v, const int frames )
{
	const int N = SCRWIDTH * SCRHEIGHT;
	for (int w = 0; w < viewCount; w++)
	{
		SetView( views[w].eye, views[w].view );
		frame = 0;
		std::vector<float> ms;
		std::vector<std::vector<uint32_t>> snaps;
		std::vector<int> at;
		for (int i = 1; i <= frames; i++)
		{
			ms.push_back( RenderFrame( v, true ) );
			if ((i & (i - 1)) == 0 && i < frames) // powers of two
			{
				pixels->CopyFromDevice();
				snaps.emplace_back( (uint32_t*)pixels->GetHostPtr(), (uint32_t*)pixels->GetHostPtr() + N ), at.push_back( i );
			}
		}
		char name[64];
		snprintf( name, sizeof( name ), "cache/render%d.ppm", w );
		WritePPM( name );
		const uint32_t* last = (uint32_t*)pixels->GetHostPtr();
		std::sort( ms.begin(), ms.end() );
		printf( "view %d: %d frames, median %.3f ms per frame (min %.3f); RMSE vs frame %d:", w, frames, ms[ms.size() / 2], ms[0], frames );
		for (size_t s = 0; s < snaps.size(); s++)
		{
			double e2 = 0;
			for (int i = 0; i < N; i++) for (int c = 0; c < 24; c += 8)
			{
				const double d = (double)((snaps[s][i] >> c) & 255) - (double)((last[i] >> c) & 255);
				e2 += d * d;
			}
			printf( " %d:%.2f", at[s], sqrt( e2 / (3.0 * N) ) );
		}
		printf( "\n" );
	}
	fflush( stdout );
}

bool ParseVariant( const char* s, Variant& v )
{
	char p[16] = {};
	float cint = 1;
	int k = 0, width = 4;
	if (sscanf( s, "%15[a-z]:%d:%f:%d", p, &k, &cint, &width ) < 2 || k < 1 || (width != 2 && width != 4)) return false;
	struct { const char* name; bool segments; int cut; } names[] = { { "seg", true, 0 }, { "segerr", true, 1 }, { "segarea", true, 2 },
		{ "segmix", true, 3 }, { "curve", false, 0 }, { "curvearea", false, 2 }, { "hairc", true, 1 }, { "hairx", true, 1 } };
	for (auto& n : names) if (!strcmp( p, n.name ))
	{
		v.segments = n.segments, v.cut = n.cut, v.k = k, v.cint = cint, v.width = width;
		v.lib = !strcmp( p, "hairc" ) ? 1 : !strcmp( p, "hairx" ) ? 2 : 0;
		if (v.lib && (k > 15 || width != 4)) return false; // maxLeafPieces 1..15, 4-wide nodes
		snprintf( v.name, sizeof( v.name ), "%s", s );
		return true;
	}
	return false;
}

// CPU variants cpux:<k> / cpuc:<k> (ruben-007): tinybvh::BVH_Hair::Intersect on the host, explicit or compact
// storage, leaf cap k, all threads; the same primary rays as kernels/hairviewer.cl's primary_ray. Checked against
// curve:1 as the GPU variants are, and pixel by pixel against the GPU's hairx:<k> (the same BVH, so the same pieces).
void CpuCheck( const char* spec, const std::vector<bvhvec4>* ref )
{
	const int N = SCRWIDTH * SCRHEIGHT;
	char p[16] = {};
	int k = 0;
	if (sscanf( spec, "%15[a-z]:%d", p, &k ) != 2 || k < 1 || k > 15 || (strcmp( p, "cpux" ) && strcmp( p, "cpuc" ))) { printf( "bad variant '%s'\n", spec ); exit( 1 ); }
	const bool compact = !strcmp( p, "cpuc" );
	// the BVH as the GPU variant builds it (and its cache file), so piece indices agree
	Variant g;
	char gspec[32];
	snprintf( gspec, sizeof( gspec ), "%s:%d", compact ? "hairc" : "hairx", k );
	ParseVariant( gspec, g );
	BuildVariant( g );
	BVH_Hair h;
	h.hairSettings.maxLeafPieces = k, h.c_int = g.cint;
	h.hairSettings.storage = compact ? BVH_Hair::STORE_COMPACT : BVH_Hair::STORE_EXPLICIT;
	std::string file = CacheName( g );
	file.replace( file.size() - 4, 4, ".hairbvh" );
	if (!h.Load( file.c_str(), bezier.data(), curveCount )) h.Build( bezier.data(), curveCount );
	printf( "%-14s CPU BVH_Hair::Intersect, %u pieces; vs curve:1 per view (ref hits, lost, extra, other curve, p99 and max |dt| / root radius), then vs %s on the GPU "
		"(hit/miss differ, other piece, p99 and max |dt| / root radius), CPU Mrays/s:", spec, h.PieceCount(), gspec );
	for (int w = 0; w < viewCount; w++)
	{
		SetView( views[w].eye, views[w].view );
		TraceView( g, false );
		hits->CopyFromDevice();
		const std::vector<bvhvec4> gpu( (bvhvec4*)hits->GetHostPtr(), (bvhvec4*)hits->GetHostPtr() + N );
		std::vector<bvhvec4> cpu( N );
		const unsigned threads = tinybvh_max( 1u, std::thread::hardware_concurrency() );
		const auto t0 = std::chrono::high_resolution_clock::now();
		std::vector<std::thread> pool;
		for (unsigned t = 0; t < threads; t++) pool.emplace_back( [&, t]()
		{
			for (int y = t; y < SCRHEIGHT; y += threads) for (int x = 0; x < SCRWIDTH; x++)
			{
				// primary_ray: P = p0 + u (p1 - p0) + v (p2 - p0), u = x / width, v = y / height; D normalized
				const float u = (float)x / SCRWIDTH, v = (float)y / SCRHEIGHT;
				const bvhvec4 P = rd.p0 + u * (rd.p1 - rd.p0) + v * (rd.p2 - rd.p0);
				Ray ray( bvhvec3( rd.eye ), tinybvh_normalize( bvhvec3( P - rd.eye ) ) );
				h.Intersect( ray );
				const uint32_t piece = ray.hit.prim;
				float pw;
				memcpy( &pw, &piece, 4 );
				cpu[x + y * SCRWIDTH] = bvhvec4( ray.hit.t, ray.hit.u, 0, pw );
			}
		} );
		for (std::thread& t : pool) t.join();
		const float sec = std::chrono::duration<float>( std::chrono::high_resolution_clock::now() - t0 ).count();
		int refHits = 0, lost = 0, extra = 0, other = 0, gpuMiss = 0, gpuPiece = 0;
		std::vector<float> dt, dg;
		for (int i = 0; i < N; i++)
		{
			const bool a = ref[w][i].x < 1e30f, b = cpu[i].x < 1e30f, c = gpu[i].x < 1e30f;
			uint32_t pc, pg, cr;
			memcpy( &pc, &cpu[i].w, 4 ), memcpy( &pg, &gpu[i].w, 4 ), memcpy( &cr, &ref[w][i].w, 4 );
			refHits += a, lost += a && !b, extra += b && !a, gpuMiss += b != c;
			if (b && c) { if (pc != pg) gpuPiece++; else dg.push_back( fabsf( cpu[i].x - gpu[i].x ) / rootRadius ); }
			if (!a || !b) continue;
			if (h.GetCurve( pc ) != cr) { other++; continue; }
			dt.push_back( fabsf( cpu[i].x - ref[w][i].x ) / rootRadius );
		}
		std::sort( dt.begin(), dt.end() ), std::sort( dg.begin(), dg.end() );
		auto q = []( const std::vector<float>& v, const bool max ) { return v.empty() ? 0 : max ? v.back() : v[v.size() * 99 / 100]; };
		printf( " [%d %d %d %d %.3f %.3f | %d %d %.2e %.2e | %.1f]", refHits, lost, extra, other, q( dt, false ), q( dt, true ),
			gpuMiss, gpuPiece, q( dg, false ), q( dg, true ), N / sec * 1e-6f );
	}
	printf( "\n" );
	fflush( stdout );
	FreeVariant( g );
}

// Headless benchmark: hit check against curve:1, then 'rounds' rounds; per round, per variant (rotated order) and
// view, the fastest of 'launches' kernel launches. Prints per-round ratios to the first variant and medians.
// Variants cpux:<k> / cpuc:<k> are checked on the CPU (CpuCheck) and not timed.
void Bench( int rounds, int launches, int count, char** specs, const bool stats )
{
	const int N = SCRWIDTH * SCRHEIGHT;
	std::vector<char*> gpuSpecs, cpuSpecs;
	for (int i = 0; i < count; i++) (strncmp( specs[i], "cpu", 3 ) ? gpuSpecs : cpuSpecs).push_back( specs[i] );
	count = (int)gpuSpecs.size(), specs = gpuSpecs.data();
	std::vector<Variant> var( count );
	for (int i = 0; i < count; i++) if (!ParseVariant( specs[i], var[i] )) { printf( "bad variant '%s'\n", specs[i] ); exit( 1 ); }
	for (int i = 0; i < count; i++) var[i].stats = stats;
	// reference hits
	std::vector<bvhvec4> ref[viewCount];
	{
		Variant r;
		ParseVariant( "curve:1", r );
		BuildVariant( r );
		for (int w = 0; w < viewCount; w++)
		{
			SetView( views[w].eye, views[w].view );
			TraceView( r, false );
			hits->CopyFromDevice();
			ref[w].assign( (bvhvec4*)hits->GetHostPtr(), (bvhvec4*)hits->GetHostPtr() + N );
		}
		FreeVariant( r );
	}
	for (char* s : cpuSpecs) CpuCheck( s, ref );
	for (int i = 0; i < count; i++)
	{
		Variant& v = var[i];
		BuildVariant( v );
		PrintKernelResources( v.trace, v.name );
		printf( "%-14s prims %u, nodes %u, build %.1f s; check vs curve:1 per view (ref hits, lost, extra, other curve, p99 and max |dt| / root radius):",
			v.name, v.primCount, v.nodeCount, v.buildSec );
		for (int w = 0; w < viewCount; w++)
		{
			SetView( views[w].eye, views[w].view );
			TraceView( v, false );
			hits->CopyFromDevice();
			const bvhvec4* h = (bvhvec4*)hits->GetHostPtr();
			int refHits = 0, lost = 0, extra = 0, other = 0;
			double nodeSteps = 0, primTests = 0;
			std::vector<float> dt;
			for (int p = 0; p < N; p++)
			{
				if (stats) nodeSteps += *(uint32_t*)&h[p].z >> 16, primTests += *(uint32_t*)&h[p].z & 65535;
				const bool a = ref[w][p].x < 1e30f, b = h[p].x < 1e30f;
				refHits += a, lost += a && !b, extra += b && !a;
				if (!a || !b) continue;
				uint32_t ca = *(uint32_t*)&ref[w][p].w, cb = *(uint32_t*)&h[p].w;
				if (v.segments) cb = v.primCurve[cb]; // segments report the primitive
				if (ca != cb) { other++; continue; }
				dt.push_back( fabsf( h[p].x - ref[w][p].x ) / rootRadius );
			}
			std::sort( dt.begin(), dt.end() );
			printf( " [%d %d %d %d %.3f %.3f]", refHits, lost, extra, other, dt.empty() ? 0 : dt[dt.size() * 99 / 100], dt.empty() ? 0 : dt.back() );
			if (stats) printf( " (nodes %.1f, prims %.1f per ray)", nodeSteps / N, primTests / N );
		}
		printf( "\n  %s\n", v.info );
		fflush( stdout );
	}
	// timing
	if (rounds < 1 || count == 0) return;
	std::vector<std::vector<float>> best( count * viewCount );
	for (int r = 0; r < rounds; r++) for (int j = 0; j < count; j++)
	{
		const int i = (j + r) % count;
		for (int w = 0; w < viewCount; w++)
		{
			SetView( views[w].eye, views[w].view );
			TraceView( var[i], true ); // warm-up
			float fastest = 1e30f;
			for (int l = 0; l < launches; l++) fastest = tinybvh_min( fastest, TraceView( var[i], true ) );
			best[i * viewCount + w].push_back( fastest );
		}
	}
	for (int i = 0; i < count; i++)
	{
		// per round and view, the time relative to the first variant in the same round
		printf( "%-14s ratio to %s (median over rounds, min-max) per view:", var[i].name, var[0].name );
		for (int w = 0; w < viewCount; w++)
		{
			std::vector<float> q;
			for (int r = 0; r < rounds; r++) q.push_back( best[i * viewCount + w][r] / best[w][r] );
			std::sort( q.begin(), q.end() );
			printf( " %.3f [%.3f-%.3f]", q[q.size() / 2], q[0], q.back() );
		}
		printf( "\n" );
	}
	for (int i = 0; i < count; i++)
	{
		printf( "%-14s kernel ms (median of %d rounds of fastest of %d), per view:", var[i].name, rounds, launches );
		float spreadMax = 0;
		for (int w = 0; w < viewCount; w++)
		{
			std::vector<float> b = best[i * viewCount + w];
			std::sort( b.begin(), b.end() );
			printf( " %.3f", b[b.size() / 2] );
			spreadMax = tinybvh_max( spreadMax, b.back() / b[0] - 1 );
		}
		printf( "; max spread %.1f%%\n", spreadMax * 100 );
	}
	fflush( stdout );
}

// TLAS check for BVH_Hair BLASses in kernels/tlasblas.cl (BLAS_HAIR 1): two instances of the hair (identity, and
// rotated, scaled by 0.6, moved by 25 along x) in a BVH_GPU TLAS. The TLAS hits are compared with batch_hair_packed
// (traverse_hair.cl) on the same rays taken into each instance's space, nearest of the two. compact: storage form.
void TlasTest( const bool compact )
{
	BVH_Hair h;
	h.hairSettings.storage = compact ? BVH_Hair::STORE_COMPACT : BVH_Hair::STORE_EXPLICIT;
	h.Build( bezier.data(), curveCount );
	BLASInstance inst[2] = { BLASInstance( 0 ), BLASInstance( 0 ) };
	const float yaw = 0.7f, cy = cosf( yaw ), sy = sinf( yaw ), sc = 0.6f;
	const float T1[16] = { cy * sc, 0, sy * sc, 25, 0, sc, 0, 0, -sy * sc, 0, cy * sc, 0, 0, 0, 0, 1 };
	memcpy( inst[1].transform.cell, T1, sizeof( T1 ) );
	BVHBase* blas[1] = { &h };
	BVH_GPU tlas;
	tlas.Build( inst, 2, blas, 1 ); // updates the instances: bounds, inverse transforms
	// pools, in 16-byte blocks: hair nodes (7 blocks each), capsules (2 each), piece table (2 pieces per block), curves (4 each)
	struct Desc { uint32_t type, nodeOffset, primOffset, dummy[5]; } desc = { 5, 0, 0, { 0, 0, 0, 0, 0 } };
	const uint32_t pieces = h.PieceCount();
	std::vector<bvhvec4> table( (pieces + 1) / 2 );
	memcpy( table.data(), h.GetPieceTable(), (size_t)pieces * 8 );
	bvhvec4 zero[8] = {};
	auto make = []( const void* data, size_t bytes ) { Buffer* b = new Buffer( (uint32_t)bytes, (void*)data ); b->CopyToDevice(); return b; };
	Buffer* tlasNodes = make( tlas.bvhNode, (size_t)tlas.usedNodes * 64 ), * tlasIdx = make( tlas.bvh.primIdx, (size_t)tlas.bvh.idxCount * 4 );
	Buffer* instBuf = make( inst, sizeof( inst ) ), * descBuf = make( &desc, sizeof( desc ) ), * dummy = make( zero, sizeof( zero ) );
	Buffer* hrNodes = make( h.GetNodes(), (size_t)h.usedNodes * sizeof( BVH_Hair::Node ) );
	Buffer* hrPieces = compact ? dummy : make( h.GetPieces(), (size_t)pieces * sizeof( BVH_Hair::Capsule ) );
	Buffer* hrTable = make( table.data(), table.size() * 16 ), * hrCurves = make( h.GetCurves(), (size_t)curveCount * 64 );
	char defines[128];
	snprintf( defines, sizeof( defines ), "#define BLAS_HAIR 1\n#define HAIR_COMPACT %d\n#define INST_IDX_SHFT 27", compact ? 1 : 0 );
	Kernel* tlasKernel = new Kernel( "kernels/tlasblas.cl", "batch_nearest_tlas_packed", defines );
	Kernel* hairKernel = new Kernel( "kernels/traverse_hair.cl", "batch_hair_packed", defines );
	// rays: a camera that sees both instances
	const int N = SCRWIDTH * SCRHEIGHT;
	SetView( bvhvec4( 12, 10, 45, 0 ), bvhvec4( -0.05f, -0.1f, -1, 0 ) );
	std::vector<bvhvec4> rays( N * 2 ), local( N * 2 ), hitT( N ), hitH[2] = { std::vector<bvhvec4>( N ), std::vector<bvhvec4>( N ) };
	uint32_t mask = ~0u;
	for (int y = 0, i = 0; y < SCRHEIGHT; y++) for (int x = 0; x < SCRWIDTH; x++, i++)
	{
		const float u = (float)x / SCRWIDTH, v = (float)y / SCRHEIGHT;
		const bvhvec3 P = bvhvec3( rd.p0 ) + u * (bvhvec3( rd.p1 ) - bvhvec3( rd.p0 )) + v * (bvhvec3( rd.p2 ) - bvhvec3( rd.p0 ));
		rays[i * 2] = bvhvec4( bvhvec3( rd.eye ), 1e30f ), rays[i * 2 + 1] = bvhvec4( tinybvh_normalize( P - bvhvec3( rd.eye ) ), *(float*)&mask );
	}
	Buffer* rayBuf = make( rays.data(), rays.size() * 16 ), * hitBuf = new Buffer( N * 16, hitT.data() );
	tlasKernel->SetArguments( tlasNodes, tlasIdx, instBuf, descBuf, dummy, dummy, dummy, dummy, dummy, dummy, hrNodes, hrPieces, hrTable, hrCurves, rayBuf, hitBuf, (uint32_t)N );
	tlasKernel->Run( N, 64 ), hitBuf->CopyFromDevice();
	// reference: each instance on its own, rays in instance space (unit directions; t scaled back)
	std::vector<float> len[2] = { std::vector<float>( N ), std::vector<float>( N ) };
	for (int k = 0; k < 2; k++)
	{
		for (int i = 0; i < N; i++)
		{
			const bvhvec3 O = tinybvh_transform_point( bvhvec3( rays[i * 2] ), inst[k].invTransform );
			const bvhvec3 D = tinybvh_transform_vector( bvhvec3( rays[i * 2 + 1] ), inst[k].invTransform );
			len[k][i] = tinybvh_length( D );
			local[i * 2] = bvhvec4( O, 1e30f ), local[i * 2 + 1] = bvhvec4( D * (1 / len[k][i]), 0 );
		}
		Buffer* localBuf = make( local.data(), local.size() * 16 ), * out = new Buffer( N * 16, hitH[k].data() );
		hairKernel->SetArguments( hrNodes, compact ? hrTable : hrPieces, hrTable, hrCurves, localBuf, out );
		hairKernel->Run( N, 64 ), out->CopyFromDevice();
		delete localBuf, delete out;
	}
	int hits = 0, missDiff = 0, instDiff = 0, pieceDiff = 0, tDiff = 0, uDiff = 0;
	for (int i = 0; i < N; i++)
	{
		float tRef = 1e30f, uRef = 0;
		uint32_t ref = ~0u, refInst = 0;
		for (int k = 0; k < 2; k++)
		{
			const uint32_t p = *(uint32_t*)&hitH[k][i].w;
			if (p == ~0u) continue;
			const float t = hitH[k][i].x / len[k][i];
			if (t < tRef) tRef = t, uRef = hitH[k][i].y, ref = p, refInst = k;
		}
		const bool a = ref != ~0u, b = hitT[i].x < 1e30f;
		hits += a, missDiff += a != b;
		if (!a || !b) continue;
		const uint32_t w = *(uint32_t*)&hitT[i].w;
		instDiff += (w >> 27) != refInst, pieceDiff += (w & ((1u << 27) - 1)) != ref;
		tDiff += fabsf( hitT[i].x - tRef ) > 1e-5f * tRef, uDiff += fabsf( hitT[i].y - uRef ) > 1e-5f;
	}
	printf( "tlas %s: %d of %d rays hit; differ: hit/miss %d, instance %d, piece %d, t (rel 1e-5) %d, u (1e-5) %d\n",
		compact ? "compact" : "explicit", hits, N, missDiff, instDiff, pieceDiff, tDiff, uDiff );
	PrintKernelResources( tlasKernel, compact ? "tlas compact" : "tlas explicit" );
}

// Application init
void Init()
{
	setvbuf( stdout, 0, _IONBF, 0 );
	const int N = SCRWIDTH * SCRHEIGHT;
	pixels = new Buffer( N * sizeof( uint32_t ), new uint32_t[N] );
	hits = new Buffer( N * sizeof( bvhvec4 ), new bvhvec4[N] );
	accum = new Buffer( N * sizeof( bvhvec4 ), new bvhvec4[N] );
	int argc = __argc;
	char** argv = __argv;
	const char* model = "./testdata/hair/bunnyfur_random.bin"; // the randomized "plush" bunny; "model testdata/hair/bunnyfur.bin" for pbrt's original
	if (argc >= 3 && !strcmp( argv[1], "model" )) model = argv[2], argc -= 2, argv += 2;
	const size_t len = strlen( model );
	if (len > 5 && !strcmp( model + len - 5, ".hair" )) LoadYukselHair( model ), ViewsFromBounds();
	else if (len > 5 && !strcmp( model + len - 5, ".data" )) LoadStrandFile( model ), ViewsFromBounds();
	else LoadBunnyFur( model, 100.0f ); // object space is about 0.2 units across
	if (argc >= 2 && !strcmp( argv[1], "tlas" )) { TlasTest( true ), TlasTest( false ); exit( 0 ); }
	if (argc >= 5 && (!strcmp( argv[1], "bench" ) || !strcmp( argv[1], "stats" )))
	{
		Bench( atoi( argv[2] ), atoi( argv[3] ), argc - 4, argv + 4, !strcmp( argv[1], "stats" ) );
		exit( 0 );
	}
	Phase( "fur" );
	LoadSky( "./testdata/sky_15.hdr.bin" );
	Phase( "sky" );
	BuildMesh();
	Phase( "body" );
	// default: tinybvh::BVH_Hair, explicit capsules, at most 2 pieces per leaf (tom-011: as fast as the own segments of tom-006)
	const bool render = argc >= 4 && !strcmp( argv[1], "render" );
	if (render && argc >= 5) bounces = tinybvh_max( 1, atoi( argv[4] ) );
	if (render && argc >= 6) exposure = (float)atof( argv[5] );
	if (render && argc >= 7) skyLight = (float)atof( argv[6] );
	if (!ParseVariant( render ? argv[2] : "hairx:2", active )) { printf( "bad variant\n" ); exit( 1 ); }
	BuildVariant( active );
	printf( "startup seconds: %s\n", phaseLog );
	if (render)
	{
		RenderBench( active, atoi( argv[3] ) );
		exit( 0 );
	}
	SetView( views[0].eye, views[0].view );
}

// Keyboard handling
bool UpdateCamera( float delta_time_s, fenster& f )
{
	bvhvec3 right = tinybvh_normalize( tinybvh_cross( bvhvec3( 0, 1, 0 ), rd.view ) ), up = 0.8f * tinybvh_cross( rd.view, right );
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
	// handle user input and update camera
	if (UpdateCamera( delta_time_s, f )) frame = 0; // restart the accumulation
	RenderFrame( active, false );
	pixels->CopyFromDevice();
	memcpy( buf, pixels->GetHostPtr(), SCRWIDTH * SCRHEIGHT * sizeof( uint32_t ) );
}

// Application Shutdown
void Shutdown() { /* nothing here */ }
