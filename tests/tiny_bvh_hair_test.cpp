// BVH_Hair: pieces cover every curve and meet the chord tolerance, the 4-wide tree is consistent
// (references, leaf sizes, boxes), explicit and compact storage agree, leaf sizes 1..15, threaded and
// single-thread builds, rebuild and move, Save/Load (round trips and refusals), degenerate inputs, the
// settings checks; traversal against brute force, IsOccluded, GetNormal, secondary rays and a TLAS.
// Synthetic curves only; no test data needed.

#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <vector>
#include <string>
#include <algorithm>
#include <stdexcept>
#include <limits>
#include <filesystem>
#include <fstream>
#include <iterator>

using namespace tinybvh;

#ifndef ENABLE_HAIR_SUPPORT
int main() { printf( "BVH_Hair not in this build - skipped\nall tests passed\n" ); return 0; }
#else

static int failures = 0;
static uint32_t seed = 0x2468ace;
static float Rand() { seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5; return (seed >> 8) * (1.0f / 16777216.0f); }
static void Check( const bool ok, const char* what ) { printf( "%-52s %s\n", what, ok ? "ok" : "FAIL" ); if (!ok) failures++; }

// strands on a unit sphere around 'centre': a root, then three control points along a bent, tapering path
static std::vector<bvhvec4> Strands( const uint32_t count, const bvhvec3 centre = bvhvec3( 0 ) )
{
	std::vector<bvhvec4> c;
	for (uint32_t i = 0; i < count; i++)
	{
		const bvhvec3 n = tinybvh_normalize( bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) + bvhvec3( 1e-3f ) );
		const bvhvec3 bend = bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) * 0.3f;
		const float len = 0.1f + 0.3f * Rand(), r = 0.002f + 0.004f * Rand();
		for (int k = 0; k < 4; k++)
		{
			const float s = k / 3.0f;
			const bvhvec3 p = centre + n + n * (len * s) + bend * (s * s) + bvhvec3( Rand(), Rand(), Rand() ) * 0.01f;
			c.push_back( bvhvec4( p.x, p.y, p.z, r * (1 - 0.6f * s) ) );
		}
	}
	return c;
}

// the build's chord error rule, with the public curve evaluation
static float ChordError( const bvhvec4* b, const float ta, const float tb )
{
	const bvhvec4 A = BVH_Hair::CurvePoint( b, ta ), B = BVH_Hair::CurvePoint( b, tb );
	const bvhvec3 d = bvhvec3( B ) - bvhvec3( A );
	const float L2 = tinybvh_dot( d, d );
	float worst = 0;
	for (int s = 1; s < 16; s++)
	{
		const bvhvec4 P = BVH_Hair::CurvePoint( b, ta + (tb - ta) * s / 16.0f );
		const bvhvec3 v = bvhvec3( P ) - bvhvec3( A );
		const float u = L2 > 0 ? tinybvh_min( 1.0f, tinybvh_max( 0.0f, tinybvh_dot( v, d ) / L2 ) ) : 0;
		worst = tinybvh_max( worst, tinybvh_length( v - u * d ) / P.w );
	}
	return worst;
}

static bool Inside( const bvhvec3& lo, const bvhvec3& hi, const bvhvec3& plo, const bvhvec3& phi )
{
	return lo.x >= plo.x && lo.y >= plo.y && lo.z >= plo.z && hi.x <= phi.x && hi.y <= phi.y && hi.z <= phi.z;
}

struct Stats { uint32_t leaves = 0, maxLeaf = 0, maxPieces = 0; };

// everything Build promises about pieces and nodes; 'valid' marks the curves that must have pieces
static bool Consistent( const BVH_Hair& h, const bvhvec4* curves, const uint32_t curveCount, const std::vector<bool>& valid, Stats* st = 0 )
{
	const uint32_t P = h.PieceCount();
	const BVH_Hair::Piece* table = h.GetPieceTable();
	bool ok = h.usedNodes >= 1 && h.triCount == curveCount;
	// pieces: per curve, ordered by t, from 0 to 1 without gaps; each meets the tolerance or is 1/256 long
	std::vector<std::vector<std::pair<uint16_t, uint16_t>>> perCurve( curveCount );
	for (uint32_t i = 0; i < P && ok; i++)
	{
		const BVH_Hair::Piece& p = table[i];
		if (p.curve >= curveCount || p.t1 <= p.t0) { ok = false; break; }
		perCurve[p.curve].push_back( { p.t0, p.t1 } );
		const float e = ChordError( curves + p.curve * 4, BVH_Hair::PieceT( p.t0 ), BVH_Hair::PieceT( p.t1 ) );
		if (e > h.hairSettings.chordTolerance * 1.0001f && p.t1 - p.t0 != 128) ok = false;
	}
	for (uint32_t c = 0; c < curveCount && ok; c++)
	{
		auto& v = perCurve[c];
		if (v.empty() != !valid[c]) { ok = false; break; }
		std::sort( v.begin(), v.end() );
		for (size_t k = 0; k < v.size(); k++)
			if (v[k].first != (k ? v[k - 1].second : 0)) ok = false;
		if (!v.empty() && v.back().second != 32768) ok = false;
	}
	if (!ok) { printf( "  pieces: inconsistent\n" ); return false; }
	// nodes: walk from the root; every node once, children after their parent, every piece in one leaf,
	// leaves within maxLeafPieces, child boxes inside the slot box, end spheres inside the leaf box
	const BVH_Hair::Node* node = h.GetNodes();
	std::vector<uint32_t> nodeSeen( h.usedNodes, 0 ), pieceSeen( P, 0 );
	struct Item { uint32_t n; bvhvec3 lo, hi; };
	std::vector<Item> stack = { { 0, bvhvec3( -1e30f ), bvhvec3( 1e30f ) } };
	Stats s;
	while (!stack.empty() && ok)
	{
		const Item it = stack.back();
		stack.pop_back();
		if (it.n >= h.usedNodes || nodeSeen[it.n]++) { ok = false; break; }
		const BVH_Hair::Node& n = node[it.n];
		for (int k = 0; k < 4; k++)
		{
			const bvhvec3 lo( n.xmin[k], n.ymin[k], n.zmin[k] ), hi( n.xmax[k], n.ymax[k], n.zmax[k] );
			const uint32_t ref = n.child[k];
			if (ref == 0)
			{
				if (lo.x != 1e30f || hi.x != 1e30f || lo.y != 1e30f || hi.y != 1e30f || lo.z != 1e30f || hi.z != 1e30f) ok = false;
				continue;
			}
			if (!Inside( lo, hi, it.lo, it.hi )) ok = false;
			if (ref & BVH_Hair::LEAF_BIT)
			{
				const uint32_t count = ((ref >> 27) & 15) + 1, first = ref & (BVH_Hair::MAX_PIECES - 1);
				if (count > h.hairSettings.maxLeafPieces || first + count > P) { ok = false; break; }
				s.leaves++, s.maxLeaf = tinybvh_max( s.maxLeaf, count );
				for (uint32_t i = first; i < first + count; i++)
				{
					pieceSeen[i]++;
					const BVH_Hair::Piece& p = table[i];
					for (const uint16_t q : { p.t0, p.t1 })
					{
						const bvhvec4 e = BVH_Hair::CurvePoint( curves + p.curve * 4, BVH_Hair::PieceT( q ) );
						if (!Inside( bvhvec3( e ) - bvhvec3( e.w ), bvhvec3( e ) + bvhvec3( e.w ), lo, hi )) ok = false;
					}
				}
			}
			else if (ref <= it.n) ok = false; // parents before children
			else stack.push_back( { ref, lo, hi } );
		}
	}
	for (uint32_t i = 0; i < h.usedNodes && ok; i++) if (nodeSeen[i] != 1) ok = false;
	for (uint32_t i = 0; i < P && ok; i++) if (pieceSeen[i] != 1) ok = false;
	// explicit storage: the capsule at index i holds the end points of piece i, from CurvePoint
	if (ok && h.hairSettings.storage == BVH_Hair::STORE_EXPLICIT)
	{
		const BVH_Hair::Capsule* cap = (const BVH_Hair::Capsule*)h.GetPieces();
		for (uint32_t i = 0; i < P && ok; i++)
		{
			const BVH_Hair::Piece& p = table[i];
			const bvhvec4 a = BVH_Hair::CurvePoint( curves + p.curve * 4, BVH_Hair::PieceT( p.t0 ) );
			const bvhvec4 b = BVH_Hair::CurvePoint( curves + p.curve * 4, BVH_Hair::PieceT( p.t1 ) );
			ok = memcmp( &cap[i].p0, &a, 16 ) == 0 && memcmp( &cap[i].p1, &b, 16 ) == 0;
		}
	}
	if (ok && h.hairSettings.storage == BVH_Hair::STORE_COMPACT) ok = h.GetPieces() == (const void*)table;
	if (ok && h.PieceBytes() != (h.hairSettings.storage == BVH_Hair::STORE_EXPLICIT ? 32u : 8u)) ok = false;
	if (!ok) printf( "  nodes: inconsistent\n" );
	s.maxPieces = P;
	if (st) *st = s;
	return ok;
}

// the same buffers, bit for bit
static bool Same( const BVH_Hair& a, const BVH_Hair& b, const bool compareCapsules = true )
{
	if (a.PieceCount() != b.PieceCount() || a.usedNodes != b.usedNodes || a.triCount != b.triCount) return false;
	if (memcmp( a.GetNodes(), b.GetNodes(), (size_t)a.usedNodes * sizeof( BVH_Hair::Node ) )) return false;
	if (a.PieceCount() && memcmp( a.GetPieceTable(), b.GetPieceTable(), (size_t)a.PieceCount() * sizeof( BVH_Hair::Piece ) )) return false;
	if (a.triCount && memcmp( a.GetCurves(), b.GetCurves(), (size_t)a.triCount * 64 )) return false;
	if (compareCapsules && a.hairSettings.storage == BVH_Hair::STORE_EXPLICIT && b.hairSettings.storage == BVH_Hair::STORE_EXPLICIT && a.PieceCount())
		if (memcmp( a.GetPieces(), b.GetPieces(), (size_t)a.PieceCount() * sizeof( BVH_Hair::Capsule ) )) return false;
	return true;
}

static bool SameSettings( const BVH_Hair::HairSettings& a, const BVH_Hair::HairSettings& b )
{
	return a.chordTolerance == b.chordTolerance && a.maxLeafPieces == b.maxLeafPieces && a.storage == b.storage && a.primitive == b.primitive;
}

static bool Empty( const BVH_Hair& h )
{
	const BVH_Hair::Node* n = h.GetNodes();
	if (h.PieceCount() != 0 || h.usedNodes != 1 || !n) return false;
	for (int k = 0; k < 4; k++) if (n->child[k] != 0 || n->xmin[k] != 1e30f) return false;
	return true;
}

static void Throw( const char* message ) { throw std::runtime_error( message ); }
template <class F> static bool Fatal( F f ) { try { f(); } catch (const std::runtime_error&) { return true; } return false; }

static std::vector<char> ReadFile( const std::string& f )
{
	std::ifstream s( f, std::ios::binary );
	return std::vector<char>( std::istreambuf_iterator<char>( s ), std::istreambuf_iterator<char>() );
}
static void WriteFile( const std::string& f, const std::vector<char>& d, const size_t bytes )
{
	std::ofstream( f, std::ios::binary ).write( d.data(), (std::streamsize)bytes );
}

// nearest hit over every piece through the leaf test itself
static Ray Brute( const BVH_Hair& h, Ray r )
{
	for (uint32_t p = 0; p < h.PieceCount(); p++) h.IntersectPiece( r, p );
	return r;
}
// the same piece with bit-equal t and u; or a tie at a joint: the neighbouring piece of the same curve, t
// within 1e-6 (Brute's dmax goes through hit.t, which rounds; u may differ slightly). tol > 0: t within tol
// and u free for the same piece too (a TLAS transforms the ray)
static bool SameHit( const BVH_Hair& a, const Ray& x, const BVH_Hair& b, const Ray& y, uint32_t* ties = 0, const float tol = 0 )
{
	const bool missX = x.hit.t >= 1e30f, missY = y.hit.t >= 1e30f;
	if (missX || missY) return missX == missY;
	const BVH_Hair::Piece& p = a.GetPieceTable()[x.hit.prim & PRIM_IDX_MASK], &q = b.GetPieceTable()[y.hit.prim & PRIM_IDX_MASK];
	if (p.curve == q.curve && p.t0 == q.t0 && p.t1 == q.t1) return tol > 0 ? fabsf( x.hit.t - y.hit.t ) <= tol * x.hit.t : x.hit.t == y.hit.t && x.hit.u == y.hit.u;
	if (p.curve != q.curve || (p.t1 != q.t0 && q.t1 != p.t0) || !(fabsf( x.hit.t - y.hit.t ) <= tinybvh_max( tol, 1e-6f ) * x.hit.t)) return false;
	if (ties) (*ties)++;
	return true;
}
// a direction with a positive component along n
static bvhvec3 Hemisphere( const bvhvec3& n )
{
	while (1)
	{
		const bvhvec3 d( Rand() * 2 - 1, Rand() * 2 - 1, Rand() * 2 - 1 );
		const float l = tinybvh_length( d );
		if (l > 0.1f && l < 1 && tinybvh_dot( d, n ) > 0.05f * l) return d * (1 / l);
	}
}

int main()
{
	const uint32_t N = 2000;
	const std::vector<bvhvec4> curves = Strands( N );
	const std::vector<bool> allValid( N, true );
	// both storage forms: consistent, and the same nodes and piece table
	BVH_Hair compact, expl;
	compact.hairSettings.storage = BVH_Hair::STORE_COMPACT, expl.hairSettings.storage = BVH_Hair::STORE_EXPLICIT; // the default is explicit
	compact.Build( curves.data(), N ), expl.Build( curves.data(), N );
	Stats st;
	Check( Consistent( compact, curves.data(), N, allValid, &st ), "compact: pieces and nodes consistent" );
	printf( "  %u curves, %u pieces, %u nodes, %u leaves, largest %u\n", N, compact.PieceCount(), compact.usedNodes, st.leaves, st.maxLeaf );
	Check( compact.PieceCount() > N && compact.GetCurves() != curves.data(), "compact: curves cut, curves copied" );
	Check( Consistent( expl, curves.data(), N, allValid ), "explicit: pieces, nodes and capsules consistent" );
	Check( Same( compact, expl, false ), "explicit and compact: same nodes and pieces" );
	// leaf sizes: the cap holds for 1..15
	bool leavesOk = true;
	uint32_t nodes1 = 0, nodes15 = 0;
	for (uint32_t m = 1; m <= 15; m++)
	{
		BVH_Hair h;
		h.hairSettings.maxLeafPieces = m;
		h.Build( curves.data(), N );
		Stats s;
		leavesOk &= Consistent( h, curves.data(), N, allValid, &s ) && s.maxLeaf <= m;
		if (m == 1) nodes1 = h.usedNodes, leavesOk &= s.leaves == h.PieceCount();
		if (m == 15) nodes15 = h.usedNodes;
	}
	printf( "  nodes: %u with maxLeafPieces 1, %u with 15\n", nodes1, nodes15 );
	Check( leavesOk, "maxLeafPieces 1..15: consistent, cap holds" );
	// expensive traversal steps: the SAH wants large leaves, so the cap is reached and holds
	bool capReached = true;
	for (const uint32_t m : { 3u, 15u })
	{
		BVH_Hair h;
		h.hairSettings.maxLeafPieces = m, h.c_trav = 1000;
		h.Build( curves.data(), N );
		Stats s;
		capReached &= Consistent( h, curves.data(), N, allValid, &s ) && s.maxLeaf == m;
	}
	Check( capReached, "large leaves: the cap is reached and holds" );
	// the checks above catch a box that misses a piece end and a gap in a curve's pieces
	{
		BVH_Hair h;
		h.Build( curves.data(), 50 );
		const std::vector<bool> valid( 50, true );
		BVH_Hair::Node* n = const_cast<BVH_Hair::Node*>(h.GetNodes());
		int slot = 0;
		while (n[0].child[slot] == 0) slot++;
		const float keep = n[0].xmax[slot];
		n[0].xmax[slot] -= 0.01f;
		const bool boxCaught = !Consistent( h, curves.data(), 50, valid );
		n[0].xmax[slot] = keep;
		BVH_Hair::Piece* p = const_cast<BVH_Hair::Piece*>(h.GetPieceTable());
		const uint16_t t0 = p[0].t0;
		p[0].t0 = (uint16_t)(p[0].t0 + 1);
		const bool gapCaught = !Consistent( h, curves.data(), 50, valid );
		p[0].t0 = t0;
		printf( "  (two 'inconsistent' lines above are expected)\n" );
		Check( boxCaught && gapCaught && Consistent( h, curves.data(), 50, valid ), "the consistency check catches a bad box and a gap" );
	}
	// tolerance: a tighter one gives more pieces
	{
		BVH_Hair fine;
		fine.hairSettings.chordTolerance = 0.05f;
		fine.Build( curves.data(), N );
		Check( Consistent( fine, curves.data(), N, allValid ) && fine.PieceCount() > compact.PieceCount(), "chordTolerance 0.05: consistent, more pieces" );
	}
	// threads: the single-thread build is bit-identical; a second build too
	{
		BVH_Hair single, again;
		single.settings.enableThreading = false;
		single.Build( curves.data(), N ), again.Build( curves.data(), N );
		Check( Same( compact, single ) && Same( compact, again ), "single-thread and repeated builds identical" );
	}
	// rebuild with other curves, and far from the origin
	{
		BVH_Hair h;
		h.Build( curves.data(), N );
		const std::vector<bvhvec4> other = Strands( 300, bvhvec3( 1000, -2000, 500 ) );
		h.Build( other.data(), 300 );
		BVH_Hair fresh;
		fresh.Build( other.data(), 300 );
		Check( Consistent( h, other.data(), 300, std::vector<bool>( 300, true ) ) && Same( h, fresh ), "rebuild smaller, far from the origin" );
	}
	// move construction and assignment
	{
		BVH_Hair a, ref;
		a.hairSettings.storage = ref.hairSettings.storage = BVH_Hair::STORE_EXPLICIT;
		a.Build( curves.data(), N ), ref.Build( curves.data(), N );
		BVH_Hair b( std::move( a ) );
		BVH_Hair c;
		c.Build( curves.data(), 10 );
		c = std::move( b );
		Check( Same( c, ref ) && a.GetNodes() == 0 && b.GetNodes() == 0 && a.PieceCount() == 0, "move construction and assignment" );
	}
	// Save/Load: round trips, also into a built object with other settings; refusals leave the object as it was
	const std::string file = (std::filesystem::temp_directory_path() / "tiny_bvh_hair_test.bin").string();
	const std::string bad = (std::filesystem::temp_directory_path() / "tiny_bvh_hair_test_bad.bin").string();
	{
		Check( expl.Save( file.c_str() ), "Save" );
		BVH_Hair fresh, built;
		built.hairSettings.maxLeafPieces = 7;
		built.Build( curves.data(), N / 2 );
		const bool loaded = fresh.Load( file.c_str(), curves.data(), N ) && built.Load( file.c_str(), curves.data(), N );
		Check( loaded && Same( fresh, expl ) && Same( built, expl ), "Load, also into a built object: identical" );
		Check( loaded && SameSettings( fresh.hairSettings, expl.hairSettings ) && SameSettings( built.hairSettings, expl.hairSettings ), "Load: settings are the file's" );
		Check( loaded && Consistent( built, curves.data(), N, allValid ), "Load: capsules rebuilt" );
		Check( compact.Save( file.c_str() ) && fresh.Load( file.c_str(), curves.data(), N ) && Same( fresh, compact ) && fresh.hairSettings.storage == BVH_Hair::STORE_COMPACT, "Save/Load compact" );
		// refusals
		BVH_Hair keep;
		keep.Build( curves.data(), N );
		const std::vector<char> image = ReadFile( file );
		Check( !keep.Load( file.c_str(), curves.data(), N - 1 ) && Same( keep, compact ), "Load refuses a wrong curve count, object kept" );
		std::vector<char> patched = image;
		const size_t formatAt = 4 + 4 + sizeof( BVH_Hair );
		bool refusedFormat = false;
		if (patched.size() > formatAt + 4)
		{
			uint32_t f = BVH_Hair::FORMAT + 1;
			memcpy( patched.data() + formatAt, &f, 4 ), WriteFile( bad, patched, patched.size() );
			refusedFormat = !keep.Load( bad.c_str(), curves.data(), N ) && Same( keep, compact );
		}
		Check( refusedFormat, "Load refuses another format word, object kept" );
		patched = image, patched[3] ^= 0x7f; // the layout byte of the cache header
		WriteFile( bad, patched, patched.size() );
		Check( !keep.Load( bad.c_str(), curves.data(), N ) && Same( keep, compact ), "Load refuses another layout, object kept" );
		WriteFile( bad, image, formatAt / 2 );
		Check( !keep.Load( bad.c_str(), curves.data(), N ) && Same( keep, compact ), "Load refuses a file cut in its header" );
		WriteFile( bad, image, image.size() - 100 );
		BVH_Hair cut;
		Check( !cut.Load( bad.c_str(), curves.data(), N ), "Load refuses a file cut in its data" );
		BVH tri;
		const bvhvec4 t3[3] = { bvhvec4( 0, 0, 0, 0 ), bvhvec4( 1, 0, 0, 0 ), bvhvec4( 0, 1, 0, 0 ) };
		tri.Build( t3, 1 );
		Check( tri.Save( bad.c_str() ) && !keep.Load( bad.c_str(), curves.data(), 1 ) && Same( keep, compact ), "Load refuses a BVH file" );
		Check( !keep.Load( (file + ".missing").c_str(), curves.data(), N ), "Load refuses a missing file" );
	}
	// degenerate inputs: a non-finite value or a radius <= 0 at a control point gives no pieces; the
	// others are cut as they are alone
	{
		std::vector<bvhvec4> mixed = curves;
		mixed.resize( 40 * 4 );
		std::vector<bool> valid( 40, true );
		const float inf = std::numeric_limits<float>::infinity(), nan = std::numeric_limits<float>::quiet_NaN();
		mixed[1 * 4 + 2].w = 0, valid[1] = false;
		mixed[3 * 4 + 0].w = -0.01f, valid[3] = false;
		mixed[5 * 4 + 3].x = nan, valid[5] = false;
		mixed[7 * 4 + 1].y = inf, valid[7] = false;
		mixed[9 * 4 + 1].w = nan, valid[9] = false;
		mixed[11 * 4 + 2].z = -inf, valid[11] = false;
		for (int k = 0; k < 4; k++) mixed[13 * 4 + k] = bvhvec4( 0.5f, 0.5f, 0.5f, 0.01f ); // a point: one piece
		BVH_Hair h;
		h.Build( mixed.data(), 40 );
		uint32_t point = 0;
		for (uint32_t i = 0; i < h.PieceCount(); i++) point += h.GetPieceTable()[i].curve == 13;
		Check( Consistent( h, mixed.data(), 40, valid ) && point == 1, "invalid curves get no pieces; a point gets one" );
		std::vector<bvhvec4> none( 8, bvhvec4( 1, 2, 3, 0 ) );
		BVH_Hair e1, e2;
		e1.Build( none.data(), 2 ), e2.Build( 0, 0 );
		Check( Empty( e1 ) && Empty( e2 ) && e2.triCount == 0, "no valid curves, no curves: one empty node" );
		Check( e1.Save( file.c_str() ) && e2.Load( file.c_str(), none.data(), 2 ) && Empty( e2 ) && e2.triCount == 2, "Save/Load an empty object" );
	}
	// settings outside their range are fatal errors
	{
		tinybvh_set_fatal_error_handler( Throw );
		int fatal = 0;
		for (int i = 0; i < 6; i++)
		{
			BVH_Hair h;
			if (i == 0) h.hairSettings.maxLeafPieces = 0;
			if (i == 1) h.hairSettings.maxLeafPieces = 16;
			if (i == 2) h.hairSettings.chordTolerance = 0;
			if (i == 3) h.hairSettings.chordTolerance = std::numeric_limits<float>::quiet_NaN();
			if (i == 4) h.hairSettings.storage = (BVH_Hair::Storage)2;
			if (i == 5) h.hairSettings.primitive = (BVH_Hair::Primitive)1;
			fatal += Fatal( [&] { h.Build( curves.data(), 10 ); } );
		}
		BVH_Hair h;
		fatal += Fatal( [&] { h.Build( 0, 5 ); } );
		tinybvh_set_fatal_error_handler( nullptr );
		Check( fatal == 7, "bad settings and null curves are fatal errors" );
	}
	// traversal against brute force over all pieces (IntersectPiece), on a smaller set
	{
		const uint32_t M = 300;
		const std::vector<bvhvec4> few = Strands( M );
		const uint32_t leafSizes[4] = { 1, 2, 4, 15 };
		BVH_Hair h[8]; // explicit, compact per leaf size
		for (int i = 0; i < 8; i++)
		{
			h[i].hairSettings.maxLeafPieces = leafSizes[i >> 1];
			h[i].hairSettings.storage = (i & 1) ? BVH_Hair::STORE_COMPACT : BVH_Hair::STORE_EXPLICIT;
			h[i].Build( few.data(), M );
		}
		const BVH_Hair& ref = h[2]; // explicit, leaf size 2
		const uint32_t pieces = ref.PieceCount();
		auto axisPoint = [&]( const BVH_Hair::Piece& p, const float s ) {
			return BVH_Hair::CurvePoint( few.data() + p.curve * 4, BVH_Hair::PieceT( p.t0 ) + s * (BVH_Hair::PieceT( p.t1 ) - BVH_Hair::PieceT( p.t0 )) );
		};
		// rays: from outside at piece axis points (with a jitter of up to 2 r, so some graze or miss), from
		// inside a capsule (an axis point) in random directions, and along a strand from before its root
		std::vector<Ray> rays;
		std::vector<int> kind;
		for (uint32_t i = 0; i < 1500; i++)
		{
			const BVH_Hair::Piece& p = ref.GetPieceTable()[(uint32_t)(Rand() * pieces) % pieces];
			const bvhvec4 a = axisPoint( p, Rand() );
			const bvhvec3 T = bvhvec3( a ) + bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) * (4 * a.w);
			const bvhvec3 O = tinybvh_normalize( bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) + bvhvec3( 1e-3f ) ) * 3.0f;
			rays.push_back( Ray( O, T - O ) ), kind.push_back( 0 );
		}
		for (uint32_t i = 0; i < 300; i++)
		{
			const BVH_Hair::Piece& p = ref.GetPieceTable()[(uint32_t)(Rand() * pieces) % pieces];
			rays.push_back( Ray( bvhvec3( axisPoint( p, Rand() ) ), Hemisphere( bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) ) ) ), kind.push_back( 1 );
		}
		for (uint32_t i = 0; i < 100; i++)
		{
			const bvhvec4* c = few.data() + ((uint32_t)(Rand() * M) % M) * 4;
			const bvhvec3 root( BVH_Hair::CurvePoint( c, 0 ) ), dir = tinybvh_normalize( bvhvec3( BVH_Hair::CurvePoint( c, 0.01f ) ) - root );
			rays.push_back( Ray( root - dir * 0.05f, dir ) ), kind.push_back( 2 );
		}
		std::vector<Ray> refHits( rays.size() );
		uint32_t hits[3] = {}, insideMiss = 0;
		for (size_t i = 0; i < rays.size(); i++)
		{
			refHits[i] = Brute( ref, rays[i] );
			if (refHits[i].hit.t < 1e30f) hits[kind[i]]++; else insideMiss += kind[i] == 1;
		}
		printf( "  %u pieces; brute force hits: %u of 1500 outside, %u of 300 inside, %u of 100 along a strand\n", pieces, hits[0], hits[1], hits[2] );
		Check( insideMiss == 0 && hits[2] == 100, "brute force: inside origins and strand rays hit" );
		bool own = true, cross = true, occl = true;
		uint32_t ties = 0, shown = 0;
		for (int b = 0; b < 8; b++) for (size_t i = 0; i < rays.size(); i++)
		{
			Ray r = rays[i];
			h[b].Intersect( r );
			const Ray bf = Brute( h[b], rays[i] );
			const bool o = SameHit( h[b], r, h[b], bf ), c = SameHit( h[b], r, ref, refHits[i], &ties );
			if ((!o || !c) && shown++ < 4) printf( "  tree %d, ray %u (kind %d): t %.9g u %.9g curve %u; brute force %.9g %.9g %u; reference %.9g %.9g %u\n",
				b, (uint32_t)i, kind[i], r.hit.t, r.hit.u, r.hit.t < 1e30f ? h[b].GetCurve( r.hit.prim ) : 0, bf.hit.t, bf.hit.u, bf.hit.t < 1e30f ? h[b].GetCurve( bf.hit.prim ) : 0,
				refHits[i].hit.t, refHits[i].hit.u, refHits[i].hit.t < 1e30f ? ref.GetCurve( refHits[i].hit.prim ) : 0 );
			own &= o, cross &= c;
			occl &= h[b].IsOccluded( rays[i] ) == (r.hit.t < 1e30f);
			if (r.hit.t < 1e30f)
			{
				Ray nearer = rays[i], beyond = rays[i];
				nearer.hit.t = r.hit.t * 0.999f, beyond.hit.t = r.hit.t * 1.001f;
				occl &= !h[b].IsOccluded( nearer ) && h[b].IsOccluded( beyond );
				h[b].Intersect( nearer );
				occl &= nearer.hit.t == r.hit.t * 0.999f;
			}
		}
		if (ties) printf( "  %u ties at a joint\n", ties );
		Check( own, "Intersect equals brute force (t, u, piece), 8 trees" );
		Check( cross, "explicit, compact, leaf sizes 1..15: same hits" );
		Check( occl, "IsOccluded and the ray's t limit agree with Intersect" );
		// GetNormal on hits from outside: unit length, facing the ray; a probe from 0.5 r out along it meets
		// the piece at 0.5 r; a secondary ray offset by 1e-2 r (the header's spawn rule) does not hit its own piece
		bool unit = true, probe = true, uRange = true;
		uint32_t selfHits = 0, secondary = 0;
		for (int b = 0; b < 2; b++) for (size_t i = 0; i < 1500; i++)
		{
			Ray r = rays[i];
			h[b + 2].Intersect( r );
			if (r.hit.t >= 1e30f) continue;
			const uint32_t piece = r.hit.prim & PRIM_IDX_MASK;
			const BVH_Hair::Piece& p = h[b + 2].GetPieceTable()[piece];
			uRange &= r.hit.u >= BVH_Hair::PieceT( p.t0 ) && r.hit.u <= BVH_Hair::PieceT( p.t1 );
			const bvhvec3 nrm = h[b + 2].GetNormal( r ), P = r.O + r.hit.t * r.D;
			const float rad = BVH_Hair::CurvePoint( few.data() + p.curve * 4, r.hit.u ).w;
			unit &= fabsf( tinybvh_length( nrm ) - 1 ) < 1e-4f && tinybvh_dot( nrm, r.D ) <= 0;
			Ray q( P + nrm * (0.5f * rad), nrm * -1.0f );
			probe &= h[b + 2].IntersectPiece( q, piece ) && fabsf( q.hit.t - 0.5f * rad ) < 0.05f * rad;
			for (int k = 0; k < 4; k++)
			{
				Ray s( P + nrm * (1e-2f * rad), Hemisphere( nrm ) );
				selfHits += h[b + 2].IntersectPiece( s, piece ), secondary++;
			}
		}
		Check( unit && uRange, "GetNormal unit and facing the ray; u within the piece" );
		Check( probe, "GetNormal: a probe along -N meets the piece at 0.5 r" );
		printf( "  %u self-hits of %u secondary rays offset by 1e-2 r\n", selfHits, secondary );
		Check( selfHits == 0, "secondary rays offset by 1e-2 r: no self-hits" );
		// a TLAS with the compact tree twice, once scaled by 1.5 and moved; against tracing each instance
		// with the inverse transform
		{
			BLASInstance inst[2] = { BLASInstance( 0 ), BLASInstance( 0 ) };
			inst[1].transform[0] = inst[1].transform[5] = inst[1].transform[10] = 1.5f;
			inst[1].transform[3] = 4, inst[1].transform[7] = 1;
			BVHBase* blas[1] = { &h[3] };
			BVH tlas;
			tlas.Build( inst, 2, blas, 1 );
			const bvhvec3 offs( 4, 1, 0 );
			bool same = true, occluded = true;
			uint32_t tlasHits[2] = {}, tlasTies = 0;
			for (size_t i = 0; i < 1500; i++)
			{
				Ray r = rays[i];
				if (i & 1) r = Ray( rays[i].O * 1.5f + offs, rays[i].D * 1.5f ); // aimed at the moved copy
				const Ray start = r;
				Ray best = r;
				tlas.Intersect( r );
				for (uint32_t k = 0; k < 2; k++)
				{
					Ray l = best;
					const float s = k ? 1 / 1.5f : 1.0f;
					l.O = (best.O - (k ? offs : bvhvec3( 0 ))) * s, l.D = best.D * s, l.rD = tinybvh_rcp( l.D );
					l.instIdx = k << impl::bvh_inst_shift<uint32_t>;
					h[3].Intersect( l );
					best.hit = l.hit;
				}
				same &= SameHit( h[3], r, h[3], best, &tlasTies, 1e-5f ) && (r.hit.t >= 1e30f || (r.hit.prim & ~PRIM_IDX_MASK) == (best.hit.prim & ~PRIM_IDX_MASK));
				if constexpr (!impl::bvh_packed_inst<uint32_t>) same &= r.hit.t >= 1e30f || r.hit.inst == best.hit.inst;
				occluded &= tlas.IsOccluded( start ) == (r.hit.t < 1e30f);
				if (r.hit.t < 1e30f) tlasHits[i & 1]++;
			}
			printf( "  tlas: %u and %u hits in the plain and the moved copy, %u ties at a joint\n", tlasHits[0], tlasHits[1], tlasTies );
			Check( same && occluded && tlasHits[0] > 300 && tlasHits[1] > 300, "TLAS with two instances: same hits as per instance" );
		}
	}
	remove( file.c_str() ), remove( bad.c_str() );
	if (failures) printf( "%i tests FAILED\n", failures ); else printf( "all tests passed\n" );
	return failures ? 1 : 0;
}

#endif
