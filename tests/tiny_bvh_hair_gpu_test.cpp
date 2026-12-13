// BVH_Hair on the GPU against BVH_Hair::Intersect / IsOccluded on the CPU, both storage forms: kernels/traverse_hair.cl
// (nearest and any hit), the hair demo's primary rays (kernels/hairviewer.cl Trace, HAIR_LIB 1), and BVH_Hair BLASses
// in a BVH_GPU TLAS (kernels/tlasblas.cl, BLAS_HAIR 1). The GPU and CPU leaf tests are different float code, so a few
// grazing rays differ; the limits below are far above what tom-011 and ruben-007 measured. Synthetic curves; skipped
// when no OpenCL device is found.

#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#define SKIP_MESSAGEBOXA
#define TINY_OCL_IMPLEMENTATION
#include "tiny_ocl.h"
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <vector>
#include <algorithm>

using namespace tinybvh;

#ifndef ENABLE_HAIR_SUPPORT
int main() { printf( "BVH_Hair not in this build - skipped\nall tests passed\n" ); return 0; }
#else

static int failures = 0;
static uint32_t seed = 0x2468ace;
static float Rand() { seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5; return (seed >> 8) * (1.0f / 16777216.0f); }
static void Check( const bool ok, const char* what ) { printf( "%-58s %s\n", what, ok ? "ok" : "FAIL" ); if (!ok) failures++; }
static uint32_t AsUint( const float f ) { uint32_t u; memcpy( &u, &f, 4 ); return u; }
static float AsFloat( const uint32_t u ) { float f; memcpy( &f, &u, 4 ); return f; }

// strands on a unit sphere, as in tiny_bvh_hair_test: a root, then three control points along a bent, tapering path
static std::vector<bvhvec4> Strands( const uint32_t count )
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
			const bvhvec3 p = n + n * (len * s) + bend * (s * s) + bvhvec3( Rand(), Rand(), Rand() ) * 0.01f;
			c.push_back( bvhvec4( p.x, p.y, p.z, r * (1 - 0.6f * s) ) );
		}
	}
	return c;
}

// 64-byte GPU instance record, matching 'struct Instance' in kernels/tlasblas.cl (tom-037): rows 0-2 of
// BLASInstance::invTransform (affine: the fourth row must be 0, 0, 0, w), BLAS index, mask, instance index. One record per TLAS leaf slot, in leaf
// order, so the kernel reads no index array and touches a third of the 192 bytes of a BLASInstance.
struct GPUInstance
{
	bvhvec4 inv[3];
	uint32_t blasIdx, mask, instIdx, dummy;
};
static_assert(sizeof( GPUInstance ) == 64, "GPUInstance must be 64 bytes." );

// PackInstances: writes tlas.bvh.idxCount records to 'out'.
static void PackInstances( const BVH_GPU& tlas, const BLASInstance* inst, GPUInstance* out )
{
	for (uint32_t k = 0; k < (uint32_t)tlas.bvh.idxCount; k++)
	{
		const uint32_t i = tlas.bvh.primIdx[k];
		const BLASInstance& b = inst[i];
		GPUInstance& r = out[k];
		// the CPU divides by the fourth row's w, which BLASInstance::InvertTransform leaves at 1 plus rounding: fold it in
		const float w = b.invTransform[15];
		for (int row = 0; row < 3; row++) r.inv[row] = bvhvec4( b.invTransform[row * 4], b.invTransform[row * 4 + 1],
			b.invTransform[row * 4 + 2], b.invTransform[row * 4 + 3] ) * (1 / w);
		r.blasIdx = (uint32_t)b.blasIdx, r.mask = b.mask, r.instIdx = i, r.dummy = 0;
	}
}

static Buffer* Upload( const void* data, const size_t bytes )
{
	Buffer* b = new Buffer( (uint32_t)bytes, (void*)data );
	b->CopyToDevice();
	return b;
}

// GPU hits (t, u, -, piece as uint; ~0 on a miss) against CPU rays after Intersect
struct Compare
{
	uint32_t rays = 0, hits = 0, missDiff = 0, otherPiece = 0;
	std::vector<float> dt; // same piece: |t_gpu - t_cpu| / r, r the radius at the CPU hit
	float worstU = 0;
	void Add( const BVH_Hair& h, const Ray& cpu, const bvhvec4& gpu, const float scale = 1 )
	{
		rays++;
		const bool a = cpu.hit.t < 1e30f, b = AsUint( gpu.w ) != ~0u;
		hits += a, missDiff += a != b;
		if (!a || !b) return;
		const uint32_t pc = cpu.hit.prim & PRIM_IDX_MASK, pg = AsUint( gpu.w ) & PRIM_IDX_MASK;
		if (pc != pg) { otherPiece++; return; }
		const BVH_Hair::Piece& p = h.GetPieceTable()[pc];
		const float r = BVH_Hair::CurvePoint( h.GetCurves() + p.curve * 4, cpu.hit.u ).w * scale;
		dt.push_back( fabsf( gpu.x - cpu.hit.t ) / r ), worstU = tinybvh_max( worstU, fabsf( gpu.y - cpu.hit.u ) );
	}
	bool Ok( const char* what )
	{
		std::sort( dt.begin(), dt.end() );
		const float p99 = dt.empty() ? 0 : dt[dt.size() * 99 / 100], mx = dt.empty() ? 0 : dt.back();
		printf( "  %s: %u rays, %u hit; hit/miss differ %u, other piece %u; same piece |dt| / r p99 %.2e max %.2e, |du| max %.2e\n",
			what, rays, hits, missDiff, otherPiece, p99, mx, worstU );
		return hits > rays / 10 && missDiff * 200 <= rays && otherPiece * 50 <= hits && p99 < 0.01f && mx < 1.0f;
	}
};

int main()
{
	setvbuf( stdout, 0, _IONBF, 0 ); // in order with tiny_ocl's messages on stderr
	if (!Kernel::InitCL())
	{
		printf( "no OpenCL device - skipped\nall tests passed\n" );
		return 0;
	}
	const uint32_t N = 2000;
	const std::vector<bvhvec4> curves = Strands( N );
	BVH_Hair hair[2]; // explicit, compact; leaf cap 2
	for (int s = 0; s < 2; s++)
	{
		hair[s].hairSettings.storage = s ? BVH_Hair::STORE_COMPACT : BVH_Hair::STORE_EXPLICIT;
		hair[s].Build( curves.data(), N );
	}
	const uint32_t pieces = hair[0].PieceCount();
	printf( "  %u curves, %u pieces, %u nodes\n", N, pieces, hair[0].usedNodes );
	// rays: from a sphere of radius 3 at piece axis points (jittered by up to 2 r), from axis points (inside a
	// capsule) in random directions, and random rays through the hair's box; unit directions, as the kernels expect
	std::vector<Ray> rays;
	for (uint32_t i = 0; i < 24000; i++)
	{
		const BVH_Hair::Piece& p = hair[0].GetPieceTable()[(uint32_t)(Rand() * pieces) % pieces];
		const bvhvec4 a = BVH_Hair::CurvePoint( curves.data() + p.curve * 4, BVH_Hair::PieceT( p.t0 ) + Rand() * (BVH_Hair::PieceT( p.t1 ) - BVH_Hair::PieceT( p.t0 )) );
		const bvhvec3 rnd = tinybvh_normalize( bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) + bvhvec3( 1e-3f ) );
		const uint32_t kind = i % 8;
		if (kind < 5) { const bvhvec3 O = rnd * 3.0f, T = bvhvec3( a ) + bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) * (4 * a.w); rays.push_back( Ray( O, tinybvh_normalize( T - O ) ) ); }
		else if (kind < 7) rays.push_back( Ray( bvhvec3( a ), rnd ) );
		else { const bvhvec3 O = rnd * 3.0f, T = bvhvec3( Rand(), Rand(), Rand() ) * 3.0f - bvhvec3( 1.5f ); rays.push_back( Ray( O, tinybvh_normalize( T - O ) ) ); }
	}
	const uint32_t R = (uint32_t)rays.size();
	std::vector<bvhvec4> packed( R * 2 );
	for (uint32_t i = 0; i < R; i++) packed[i * 2] = bvhvec4( rays[i].O, 1e30f ), packed[i * 2 + 1] = bvhvec4( rays[i].D, 0 );
	Buffer* rayBuf = Upload( packed.data(), packed.size() * 16 );
	std::vector<Ray> cpu = rays;
	for (Ray& r : cpu) hair[0].Intersect( r );
	// traverse_hair.cl, nearest and any hit, both storage forms; the two storage forms give the same GPU hits
	std::vector<bvhvec4> gpuHits[2];
	for (int s = 0; s < 2; s++)
	{
		const BVH_Hair& h = hair[s];
		char defines[64];
		snprintf( defines, sizeof( defines ), "#define HAIR_COMPACT %d\n", s );
		printf( "  building traverse_hair.cl\n" );
		Kernel nearest( "kernels/traverse_hair.cl", "batch_hair_packed", defines ), any( "kernels/traverse_hair.cl", "batch_hair_any_packed", defines );
		Buffer* nodes = Upload( h.GetNodes(), (size_t)h.usedNodes * sizeof( BVH_Hair::Node ) );
		Buffer* piecesBuf = Upload( h.GetPieces(), (size_t)pieces * h.PieceBytes() );
		Buffer* table = Upload( h.GetPieceTable(), (size_t)pieces * sizeof( BVH_Hair::Piece ) );
		Buffer* curveBuf = Upload( h.GetCurves(), (size_t)N * 4 * sizeof( bvhvec4 ) );
		gpuHits[s].resize( R );
		std::vector<uint32_t> occluded( R );
		Buffer* hitBuf = new Buffer( R * 16, gpuHits[s].data() ), * occBuf = new Buffer( R * 4, occluded.data() );
		nearest.SetArguments( nodes, piecesBuf, table, curveBuf, rayBuf, hitBuf );
		nearest.Run( R ), hitBuf->CopyFromDevice();
		any.SetArguments( nodes, piecesBuf, table, curveBuf, rayBuf, occBuf );
		any.Run( R ), occBuf->CopyFromDevice();
		Compare c;
		uint32_t anyDiff = 0;
		for (uint32_t i = 0; i < R; i++) c.Add( h, cpu[i], gpuHits[s][i] ), anyDiff += (occluded[i] != 0) != h.IsOccluded( rays[i] );
		char what[80];
		snprintf( what, sizeof( what ), "traverse_hair.cl %s vs Intersect", s ? "compact" : "explicit" );
		Check( c.Ok( what ), what );
		printf( "  any hit vs IsOccluded: %u of %u differ\n", anyDiff, R );
		snprintf( what, sizeof( what ), "traverse_hair.cl %s any hit vs IsOccluded", s ? "compact" : "explicit" );
		Check( anyDiff * 200 <= R, what );
		delete nodes, delete piecesBuf, delete table, delete curveBuf, delete hitBuf, delete occBuf;
	}
	// explicit capsules come from the host's CurvePoint, compact ones from the kernel's: not bit-equal on the GPU
	uint32_t gHits = 0, gMiss = 0, gPiece = 0, gT = 0;
	for (uint32_t i = 0; i < R; i++)
	{
		const bvhvec4 &a = gpuHits[0][i], &b = gpuHits[1][i];
		const bool ha = AsUint( a.w ) != ~0u, hb = AsUint( b.w ) != ~0u;
		gHits += ha, gMiss += ha != hb;
		if (!ha || !hb) continue;
		if (AsUint( a.w ) != AsUint( b.w )) { gPiece++; continue; }
		const BVH_Hair::Piece& p = hair[0].GetPieceTable()[AsUint( a.w )];
		gT += fabsf( a.x - b.x ) > 0.01f * BVH_Hair::CurvePoint( curves.data() + p.curve * 4, a.y ).w;
	}
	printf( "  explicit vs compact on the GPU: %u hits; differ: hit/miss %u, piece %u, t by more than 0.01 r %u\n", gHits, gMiss, gPiece, gT );
	Check( gMiss * 200 <= R && gPiece * 50 <= gHits && gT * 50 <= gHits, "traverse_hair.cl: explicit and compact agree" );
	// hairviewer.cl Trace (HAIR_LIB 1): the demo's primary rays, 256 x 256, camera as the demo's SetView. Mesa's rusticl
	// (fastcpu, Mesa 26.2) does not compile hairviewer.cl ("nir_shader not fully linked"), and tiny_ocl exits on that.
	char platform[256] = {};
	cl_platform_id pid = 0;
	clGetDeviceInfo( Kernel::GetDevice(), CL_DEVICE_PLATFORM, sizeof( pid ), &pid, 0 );
	if (pid) clGetPlatformInfo( pid, CL_PLATFORM_NAME, sizeof( platform ) - 1, platform, 0 );
	if (strstr( platform, "rusticl" )) printf( "  hairviewer.cl on rusticl: skipped (does not compile there)\n" );
	else
	{
		const int W = 256, H = 256;
		const bvhvec3 eye( 0.4f, 0.6f, 2.6f ), view = tinybvh_normalize( bvhvec3( -0.15f, -0.2f, -1 ) );
		const bvhvec3 right = tinybvh_normalize( tinybvh_cross( bvhvec3( 0, 1, 0 ), view ) ), up = 0.8f * tinybvh_cross( view, right );
		const bvhvec3 C = eye + 1.2f * view, p0 = C - right + up, p1 = C + right + up, p2 = C - right - up;
		for (int s = 0; s < 2; s++)
		{
			const BVH_Hair& h = hair[s];
			char defines[128];
			snprintf( defines, sizeof( defines ), "#define HAIR_LIB 1\n#define HAIR_COMPACT %d\n", s );
			printf( "  building hairviewer.cl\n" );
			Kernel trace( "kernels/hairviewer.cl", "Trace", defines );
			Buffer* nodes = Upload( h.GetNodes(), (size_t)h.usedNodes * sizeof( BVH_Hair::Node ) );
			Buffer* piecesBuf = Upload( h.GetPieces(), (size_t)pieces * h.PieceBytes() );
			Buffer* curveBuf = Upload( h.GetCurves(), (size_t)N * 4 * sizeof( bvhvec4 ) );
			std::vector<bvhvec4> px( W * H );
			Buffer* hitBuf = new Buffer( W * H * 16, px.data() );
			trace.SetArguments( hitBuf, nodes, piecesBuf, curveBuf, bvhvec4( eye, 0 ), bvhvec4( p0, 0 ), bvhvec4( p1, 0 ), bvhvec4( p2, 0 ) );
			trace.Run2D( oclint2( W, H ) ), hitBuf->CopyFromDevice();
			Compare c;
			for (int y = 0; y < H; y++) for (int x = 0; x < W; x++)
			{
				const float u = (float)x / W, v = (float)y / H;
				const bvhvec3 P = p0 + u * (p1 - p0) + v * (p2 - p0);
				Ray r( eye, tinybvh_normalize( P - eye ) );
				h.Intersect( r );
				bvhvec4 g = px[x + y * W];
				if (AsUint( g.w ) != ~0u) // Trace reports u along the piece's axis; to u along the curve
				{
					const BVH_Hair::Piece& p = h.GetPieceTable()[AsUint( g.w )];
					g.y = BVH_Hair::PieceT( p.t0 ) + g.y * (BVH_Hair::PieceT( p.t1 ) - BVH_Hair::PieceT( p.t0 ));
				}
				c.Add( h, r, g );
			}
			char what[80];
			snprintf( what, sizeof( what ), "hairviewer.cl Trace %s vs Intersect", s ? "compact" : "explicit" );
			Check( c.Ok( what ), what );
			delete nodes, delete piecesBuf, delete curveBuf, delete hitBuf;
		}
	}
	// tlasblas.cl: two instances (identity; rotated, scaled by 0.6, moved by 4 along x) in a BVH_GPU TLAS, against a
	// BVH TLAS over the same instances on the CPU
	for (int s = 0; s < 2; s++)
	{
		const BVH_Hair& h = hair[s];
		BLASInstance inst[2] = { BLASInstance( 0 ), BLASInstance( 0 ) };
		const float yaw = 0.7f, cy = cosf( yaw ), sy = sinf( yaw ), sc = 0.6f;
		const float T1[16] = { cy * sc, 0, sy * sc, 4, 0, sc, 0, 0, -sy * sc, 0, cy * sc, 0, 0, 0, 0, 1 };
		memcpy( inst[1].transform.cell, T1, sizeof( T1 ) );
		BVHBase* blas[1] = { (BVHBase*)&h };
		BVH_GPU tlas;
		tlas.Build( inst, 2, blas, 1 );
		BVH cpuTlas;
		cpuTlas.Build( inst, 2, blas, 1 );
		// pools, in 16-byte blocks: hair nodes (7 each), capsules (2 each), piece table (2 pieces per block), curves (4 each)
		struct Desc { uint32_t type, nodeOffset, primOffset, dummy[5]; } desc = { 5, 0, 0, { 0, 0, 0, 0, 0 } };
		std::vector<bvhvec4> table( (pieces + 1) / 2 );
		memcpy( table.data(), h.GetPieceTable(), (size_t)pieces * 8 );
		bvhvec4 zero[8] = {};
		std::vector<GPUInstance> gpuInst( tlas.bvh.idxCount );
		PackInstances( tlas, inst, gpuInst.data() );
		Buffer* tlasNodes = Upload( tlas.bvhNode, (size_t)tlas.usedNodes * 64 );
		Buffer* instBuf = Upload( gpuInst.data(), gpuInst.size() * sizeof( GPUInstance ) ), * descBuf = Upload( &desc, sizeof( desc ) ), * dummy = Upload( zero, sizeof( zero ) );
		Buffer* hrNodes = Upload( h.GetNodes(), (size_t)h.usedNodes * sizeof( BVH_Hair::Node ) );
		Buffer* hrPieces = s ? dummy : Upload( h.GetPieces(), (size_t)pieces * sizeof( BVH_Hair::Capsule ) );
		Buffer* hrTable = Upload( table.data(), table.size() * 16 ), * hrCurves = Upload( h.GetCurves(), (size_t)N * 64 );
		char defines[128];
		snprintf( defines, sizeof( defines ), "#define BLAS_HAIR 1\n#define HAIR_COMPACT %d\n#define INST_IDX_SHFT 27\n", s );
		printf( "  building tlasblas.cl\n" );
		Kernel kernel( "kernels/tlasblas.cl", "batch_nearest_tlas_packed", defines );
		// rays: from a camera that sees both instances, toward random points in their boxes
		const uint32_t M = 16384;
		std::vector<bvhvec4> tr( M * 2 ), th( M );
		std::vector<Ray> ref( M );
		const uint32_t mask = ~0u;
		for (uint32_t i = 0; i < M; i++)
		{
			const bvhvec3 O( 2, 1.5f, 6 ), T = (i & 1) ? bvhvec3( Rand(), Rand(), Rand() ) * 2.6f - bvhvec3( 1.3f ) : bvhvec3( 4, 0, 0 ) + (bvhvec3( Rand(), Rand(), Rand() ) * 2.6f - bvhvec3( 1.3f )) * sc;
			const bvhvec3 D = tinybvh_normalize( T - O );
			tr[i * 2] = bvhvec4( O, 1e30f ), tr[i * 2 + 1] = bvhvec4( D, AsFloat( mask ) );
			ref[i] = Ray( O, D );
			cpuTlas.Intersect( ref[i] );
		}
		Buffer* trBuf = Upload( tr.data(), tr.size() * 16 ), * thBuf = new Buffer( M * 16, th.data() );
		kernel.SetArguments( tlasNodes, instBuf, descBuf, dummy, dummy, dummy, dummy, dummy, dummy, hrNodes, hrPieces, hrTable, hrCurves, trBuf, thBuf, M );
		kernel.Run( M, 64 ), thBuf->CopyFromDevice();
		uint32_t hits = 0, missDiff = 0, instDiff = 0, pieceDiff = 0, tDiff = 0;
		for (uint32_t i = 0; i < M; i++)
		{
			const bool a = ref[i].hit.t < 1e30f, b = th[i].x < 1e30f;
			hits += a, missDiff += a != b;
			if (!a || !b) continue;
			uint32_t refInst = 0;
			if constexpr (impl::bvh_packed_inst<uint32_t>) refInst = ref[i].hit.prim >> INST_IDX_SHFT; else refInst = ref[i].hit.inst;
			const uint32_t w = AsUint( th[i].w );
			instDiff += (w >> 27) != refInst;
			if ((w & ((1u << 27) - 1)) != (ref[i].hit.prim & PRIM_IDX_MASK)) { pieceDiff++; continue; }
			tDiff += fabsf( th[i].x - ref[i].hit.t ) > 1e-4f * ref[i].hit.t;
		}
		printf( "  tlas %s: %u rays, %u hit; differ: hit/miss %u, instance %u, piece %u, t (rel 1e-4) %u\n", s ? "compact" : "explicit", M, hits, missDiff, instDiff, pieceDiff, tDiff );
		char what[80];
		snprintf( what, sizeof( what ), "tlasblas.cl BLAS_HAIR %s vs the CPU TLAS", s ? "compact" : "explicit" );
		Check( hits > M / 8 && missDiff * 200 <= M && instDiff * 200 <= hits && pieceDiff * 50 <= hits && tDiff * 50 <= hits, what );
		delete tlasNodes, delete instBuf, delete descBuf, delete hrNodes, delete hrTable, delete hrCurves, delete trBuf, delete thBuf;
		if (!s) delete hrPieces;
		delete dummy;
	}
	if (failures) printf( "%i tests FAILED\n", failures ); else printf( "all tests passed\n" );
	return failures ? 1 : 0;
}

#endif
