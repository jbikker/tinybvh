// This example renders hair on the GPU. Each hair is a cubic curve, cut into straight capsules (segments with a
// linear radius, as in linear swept spheres) or into curve pieces that are intersected with roving capsules:
// Modeling Hair Strands with Roving Capsules, Reshetov & Hart, 2024.
// Also see: https://www.shadertoy.com/view/4ffXWs - And:
// https://mmzala.github.io/blog/hair-geometry / https://github.com/mmzala/vkhrt
//
// Command line (no arguments: interactive viewer of pbrt-v4's bunny fur):
//   [model <file.hair | file.data>] bench <rounds> <launches> <variant> [variant ..]
//       headless: hit check of each variant against curve:1, then the kernel time per view, variants interleaved
//   [model ..] stats 0 0 <variant> [variant ..]   hit check plus node visits and primitive tests per ray
//   [model ..] shot <variant>                     write the views to cache/view<n>.ppm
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
	char info[256] = {};
	std::vector<uint32_t> primCurve; // curve of each primitive, in leaf order
	Kernel* trace = 0, * shade = 0;
	Buffer* nodes = 0, * prims = 0, * curveBuf = 0;
	uint32_t primCount = 0, nodeCount = 0;
	float buildSec = 0;
};
static Variant active;
static Buffer* pixels = 0, * hits = 0;

// Curves in power basis: 4 bvhvec4 per curve (xyz, radius in w); C(t) = a + t (b + t (c + t d))
static uint32_t curveCount = 0;
static bvhvec4* curves = 0;
static float rootRadius = 0;
static bvhvec4 CurvePos( const bvhvec4* q, const float t ) { return q[0] + t * (q[1] + t * (q[2] + t * q[3])); }
static bvhvec4 CurveVel( const bvhvec4* q, const float t ) { return q[1] + t * (2.0f * q[2] + 3.0f * t * q[3]); }

// pbrt bunny fur: one cubic Bezier per strand, diameter linear from width0 to width1. The bunny mesh is not drawn.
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
		q[2] = bvhvec4( 3.0f * (B2 - 2.0f * B1 + B0), 0 ), q[3] = bvhvec4( B3 - 3.0f * B2 + 3.0f * B1 - B0, 0 );
	}
	delete[] P;
	printf( "%s: %u curves\n", file, curveCount );
}

// Polylines to cubic curves, one per polyline segment, in power basis. catmullRom: uniform Catmull-Rom through the
// points (ends duplicated); otherwise the points are uniform cubic B-spline control points (one curve per 4-point window).
static void PolylinesToCurves( const std::vector<bvhvec4>& pts, const std::vector<uint32_t>& start, const bool catmullRom )
{
	std::vector<bvhvec4> out;
	rootRadius = 0;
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

// Cuts for all curves: curve i has pieces between ts[first[i]], .., ts[first[i + 1] - 1]. See Variant::cut.
// The area budget keeps a max-heap of pieces by the box area their best split (at 1/4, 1/2 or 3/4) saves.
static void MakeCuts( const Variant& v, std::vector<uint32_t>& first, std::vector<float>& ts )
{
	first.resize( curveCount + 1 ), ts.clear();
	std::vector<float> tmp;
	if (v.cut < 2)
	{
		for (uint32_t i = 0; i < curveCount; i++)
		{
			CutCurve( curves + i * 4, v.k, v.cut ? v.k * 0.01f : 0, tmp );
			first[i] = (uint32_t)ts.size();
			ts.insert( ts.end(), tmp.begin(), tmp.end() );
		}
		first[curveCount] = (uint32_t)ts.size();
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

// Build a variant from the curves: cuts, piece boxes, SAH BVH, primitives in leaf order, nodes, kernels.
void BuildVariant( Variant& v )
{
	const auto t0 = std::chrono::high_resolution_clock::now();
	std::vector<uint32_t> first;
	std::vector<float> ts;
	MakeCuts( v, first, ts );
	std::vector<uint32_t> pieceAt, cutCurve( ts.size() ); // piece p runs from cut pieceAt[p] to pieceAt[p] + 1
	pieceAt.reserve( ts.size() );
	for (uint32_t i = 0; i < curveCount; i++) for (uint32_t j = first[i]; j < first[i + 1]; j++)
	{
		cutCurve[j] = i;
		if (j > first[i]) pieceAt.push_back( j - 1 );
	}
	v.primCount = (uint32_t)pieceAt.size();
	bvhaabb* box = new bvhaabb[v.primCount];
	double area = 0;
	for (uint32_t p = 0; p < v.primCount; p++)
	{
		const uint32_t j = pieceAt[p];
		box[p] = PieceBox( curves + cutCurve[j] * 4, ts[j], ts[j + 1], v.segments ), area += HalfArea( box[p] );
	}
	// chord error over every 16th curve, relative to the local radius (worst per curve)
	std::vector<float> err;
	for (uint32_t i = 0; i < curveCount; i += 16)
	{
		float worst = 0;
		for (uint32_t j = first[i] + 1; j < first[i + 1]; j++) worst = tinybvh_max( worst, ChordErr( curves + i * 4, ts[j - 1], ts[j] ) );
		err.push_back( worst );
	}
	std::sort( err.begin(), err.end() );
	snprintf( v.info, sizeof( v.info ), "pieces per curve %.2f, box half-area sum %.1f, chord error / local radius p50 %.3f p99 %.3f max %.3f%s",
		(float)v.primCount / curveCount, area, err[err.size() / 2], err[err.size() * 99 / 100], err.back(), v.segments ? "" : " (not used: exact curve)" );
	BVH bvh;
	bvh.c_int = v.cint;
	bvh.BuildAABB( (bvhvec4*)box, v.primCount );
	delete[] box;
	// primitives in leaf order: capsule ends, or (curve, t0, t1)
	std::vector<bvhvec4> prims( (v.segments ? 2 : 1) * bvh.idxCount );
	v.primCurve.resize( bvh.idxCount );
	for (uint32_t i = 0; i < bvh.idxCount; i++)
	{
		const uint32_t j = pieceAt[bvh.primIdx[i]], c = cutCurve[j];
		if (v.segments) prims[2 * i] = CurvePos( curves + c * 4, ts[j] ), prims[2 * i + 1] = CurvePos( curves + c * 4, ts[j + 1] );
		else prims[i] = bvhvec4( *(float*)&c, ts[j], ts[j + 1], 0 );
		v.primCurve[i] = c;
	}
	v.prims = new Buffer( (uint32_t)prims.size() * sizeof( bvhvec4 ), prims.data() );
	v.curveBuf = new Buffer( curveCount * 4 * sizeof( bvhvec4 ), curves );
	std::vector<Node2> out2;
	std::vector<Node4> out4;
	if (v.width == 4)
	{
		MBVH<4> m;
		m.ConvertFrom( bvh );
		NodeRef4( out4, m, 0 );
		v.nodeCount = (uint32_t)out4.size();
		v.nodes = new Buffer( v.nodeCount * sizeof( Node4 ), out4.data() );
	}
	else
	{
		out2.reserve( bvh.usedNodes / 2 + 16 );
		NodeRef2( out2, bvh, 0 );
		v.nodeCount = (uint32_t)out2.size();
		v.nodes = new Buffer( v.nodeCount * sizeof( Node2 ), out2.data() );
	}
	v.prims->CopyToDevice(), v.curveBuf->CopyToDevice(), v.nodes->CopyToDevice(); // the buffers point into local vectors
	char defines[160];
	sprintf( defines, "#define HAIR_SEGMENTS %d\n#define HAIR_WIDE %d\n#define ROCAP_END_DUP 0\n%s", v.segments ? 1 : 0, v.width, v.stats ? "#define HAIR_STATS" : "" );
	v.trace = new Kernel( "kernels/hairviewer.cl", "Trace", defines );
	v.shade = new Kernel( "kernels/hairviewer.cl", "Shade", defines );
	v.buildSec = std::chrono::duration<float>( std::chrono::high_resolution_clock::now() - t0 ).count();
}

void FreeVariant( Variant& v )
{
	delete v.nodes, delete v.prims, delete v.curveBuf;
	v.nodes = v.prims = v.curveBuf = 0;
}

// Trace the current view into 'hits'; returns the kernel time in ms if timed.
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

void ShadeView( Variant& v )
{
	v.shade->SetArguments( pixels, hits, v.prims, v.curveBuf, rd.eye, rd.p0, rd.p1, rd.p2 );
	v.shade->Run2D( oclint2( SCRWIDTH, SCRHEIGHT ) );
}

bool ParseVariant( const char* s, Variant& v )
{
	char p[16] = {};
	float cint = 1;
	int k = 0, width = 4;
	if (sscanf( s, "%15[a-z]:%d:%f:%d", p, &k, &cint, &width ) < 2 || k < 1 || (width != 2 && width != 4)) return false;
	struct { const char* name; bool segments; int cut; } names[] = { { "seg", true, 0 }, { "segerr", true, 1 }, { "segarea", true, 2 },
		{ "segmix", true, 3 }, { "curve", false, 0 }, { "curvearea", false, 2 } };
	for (auto& n : names) if (!strcmp( p, n.name ))
	{
		v.segments = n.segments, v.cut = n.cut, v.k = k, v.cint = cint, v.width = width;
		snprintf( v.name, sizeof( v.name ), "%s", s );
		return true;
	}
	return false;
}

// Headless benchmark: hit check against curve:1, then 'rounds' rounds; per round, per variant (rotated order) and
// view, the fastest of 'launches' kernel launches. Prints per-round ratios to the first variant and medians.
void Bench( int rounds, int launches, int count, char** specs, const bool stats )
{
	const int N = SCRWIDTH * SCRHEIGHT;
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
	for (int i = 0; i < count; i++)
	{
		Variant& v = var[i];
		BuildVariant( v );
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
	if (rounds < 1) return;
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

// Application init
void Init()
{
	setvbuf( stdout, 0, _IONBF, 0 );
	const int N = SCRWIDTH * SCRHEIGHT;
	pixels = new Buffer( N * sizeof( uint32_t ), new uint32_t[N] );
	hits = new Buffer( N * sizeof( bvhvec4 ), new bvhvec4[N] );
	int argc = __argc;
	char** argv = __argv;
	const char* model = "./testdata/hair/bunnyfur.bin";
	if (argc >= 3 && !strcmp( argv[1], "model" )) model = argv[2], argc -= 2, argv += 2;
	const size_t len = strlen( model );
	if (len > 5 && !strcmp( model + len - 5, ".hair" )) LoadYukselHair( model ), ViewsFromBounds();
	else if (len > 5 && !strcmp( model + len - 5, ".data" )) LoadStrandFile( model ), ViewsFromBounds();
	else LoadBunnyFur( model, 100.0f ); // object space is about 0.2 units across
	if (argc >= 5 && (!strcmp( argv[1], "bench" ) || !strcmp( argv[1], "stats" )))
	{
		Bench( atoi( argv[2] ), atoi( argv[3] ), argc - 4, argv + 4, !strcmp( argv[1], "stats" ) );
		exit( 0 );
	}
	// default: segments with a chord error below a quarter of the local radius (fastest correct variant, tom-006)
	if (!ParseVariant( argc >= 3 && !strcmp( argv[1], "shot" ) ? argv[2] : "segerr:25", active )) { printf( "bad variant\n" ); exit( 1 ); }
	BuildVariant( active );
	if (argc >= 3 && !strcmp( argv[1], "shot" ))
	{
		// write every view as cache/view<n>.ppm
		for (int w = 0; w < viewCount; w++)
		{
			SetView( views[w].eye, views[w].view );
			TraceView( active, false ), ShadeView( active );
			pixels->CopyFromDevice();
			char name[64];
			snprintf( name, sizeof( name ), "cache/view%d.ppm", w );
			FILE* f = fopen( name, "wb" );
			if (!f) { printf( "cannot write %s\n", name ); exit( 1 ); }
			fprintf( f, "P6 %d %d 255\n", SCRWIDTH, SCRHEIGHT );
			const uint32_t* px = (uint32_t*)pixels->GetHostPtr();
			for (int i = 0; i < N; i++) { const uint8_t c[3] = { (uint8_t)(px[i] >> 16), (uint8_t)(px[i] >> 8), (uint8_t)px[i] }; fwrite( c, 1, 3, f ); }
			fclose( f );
		}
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
	UpdateCamera( delta_time_s, f );
	TraceView( active, false );
	ShadeView( active );
	pixels->CopyFromDevice();
	memcpy( buf, pixels->GetHostPtr(), SCRWIDTH * SCRHEIGHT * sizeof( uint32_t ) );
}

// Application Shutdown
void Shutdown() { /* nothing here */ }
