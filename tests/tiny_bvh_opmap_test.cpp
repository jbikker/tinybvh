// Validation of BuildOpacityMicroMaps.
//
// The bits are compared with a copy of the builder tiny_scene.h had before it called BuildOpacityMicroMaps (its own
// micro-triangle formula, RGBA texels, alpha > 2), on a grid of quads with wrapping, sheared uv's over an alpha map with
// round holes: the RGBA texels through stride 4, and the alpha bytes alone with threshold 128. Then traversal: rays at
// points inside micro-triangles (away from their edges) hit exactly where the bit is set, for BVH, BVH4_CPU and BVH8_CPU
// (their IsOccluded take the filter path for a tree with a map: BVH8_CPU since tom-069, BVH4_CPU since tom-070).

#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace tinybvh;

static uint32_t seed = 0x2468ace1;
static float Rand() { seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5; return (seed >> 8) * (1.0f / 16777216.0f); }
static int failures = 0;
static void Check( const bool ok, const char* what ) { printf( "%-72s %s\n", what, ok ? "ok" : "FAILED" ); if (!ok) failures++; }

// tiny_scene.h's CreateOpacityMicroMap before fred-050, for one triangle; minAlpha 3 is its alpha > 2
static void Reference( uint32_t* map, const int N, const bvhvec2* uv, const uint32_t* texels, const int iw, const int ih, const uint32_t minAlpha )
{
	const float fN = (float)N;
	const float rN = 1.0f / fN;
	const int dwordsPerTri = (N * N + 31) >> 5;
	memset( map, 0, dwordsPerTri * 4 );
	const float u0 = uv[0].x, u1 = uv[1].x, u2 = uv[2].x, w = (float)iw;
	const float v0 = uv[0].y, v1 = uv[1].y, v2 = uv[2].y, h = (float)ih;
	for (int y = 0; y < N * 4; y++)
	{
		float v = ((float)y + 0.5f) * 0.25f * rN, u = 0.125f / fN;
		for (int x = 0; x < N * 4; x++, u += 0.25f / fN)
		{
			if (u + v >= 1) break;
			const int row = int( (u + v) * fN ), diag = int( (1 - u) * fN );
			const int idx = (row * row) + int( v * fN ) + (diag - (N - 1 - row));
			const float tu = u * u1 + v * u2 + (1 - u - v) * u0;
			const float tv = u * v1 + v * v2 + (1 - u - v) * v0;
			const int iu = std::min( iw - 1, (int)((tu - floorf( tu )) * w) );
			const int iv = std::min( ih - 1, (int)((tv - floorf( tv )) * h) );
			const uint32_t pixel = texels[iu + iv * iw];
			if ((pixel >> 24) >= minAlpha) map[idx >> 5] |= 1u << (idx & 31);
		}
	}
}

int main()
{
	// an RGBA alpha map with round holes and some soft alpha, 61 x 47 texels
	const int W = 61, H = 47;
	std::vector<uint32_t> rgba( W * H );
	std::vector<uint8_t> alpha( W * H );
	for (int y = 0; y < H; y++) for (int x = 0; x < W; x++)
	{
		const float cx = fmodf( (float)x, 15.0f ) - 7.5f, cy = fmodf( (float)y, 12.0f ) - 6.0f, d = sqrtf( cx * cx + cy * cy );
		const uint32_t a = d < 4.5f ? 0 : d < 5.5f ? (uint32_t)(Rand() * 256) : 255;
		rgba[x + y * W] = (a << 24) | 0x336699, alpha[x + y * W] = (uint8_t)a;
	}
	// a grid of 6 x 6 quads in z = 0, two triangles each, uv's sheared, scaled and offset past [0, 1)
	const int Q = 6;
	std::vector<bvhvec4> tris;
	std::vector<bvhvec2> uvs;
	for (int qy = 0; qy < Q; qy++) for (int qx = 0; qx < Q; qx++)
	{
		const bvhvec3 p00( (float)qx, (float)qy, 0 ), p10( qx + 1.0f, (float)qy, 0 ), p01( (float)qx, qy + 1.0f, 0 ), p11( qx + 1.0f, qy + 1.0f, 0 );
		const float s = 0.4f + 1.5f * Rand(), sh = Rand() - 0.5f, ou = 3 * Rand() - 1.5f, ov = 3 * Rand() - 1.5f;
		auto UV = [&]( const bvhvec3& p ) { const float a = p.x - qx, b = p.y - qy; return bvhvec2( ou + s * (a + sh * b), ov + s * b ); };
		for (const bvhvec3& p : { p00, p10, p11, p00, p11, p01 }) tris.push_back( bvhvec4( p, 0 ) ), uvs.push_back( UV( p ) );
	}
	const uint32_t triCount = (uint32_t)tris.size() / 3;
	for (const uint32_t N : { 1u, 3u, 8u, 13u, 32u })
	{
		const uint32_t words = (N * N + 31) >> 5;
		std::vector<uint32_t> ref( triCount * words ), refA( triCount * words ), got( triCount * words, 0xdeadbeef ), gotA( triCount * words, 0xdeadbeef );
		for (uint32_t i = 0; i < triCount; i++)
			Reference( &ref[i * words], (int)N, &uvs[3 * i], rgba.data(), W, H, 3 ),
			Reference( &refA[i * words], (int)N, &uvs[3 * i], rgba.data(), W, H, 128 );
		BuildOpacityMicroMaps( got.data(), N, uvs.data(), triCount, (const uint8_t*)rgba.data() + 3, W, H, 3, 4 );
		BuildOpacityMicroMaps( gotA.data(), N, uvs.data(), triCount, alpha.data(), W, H );
		uint32_t set = 0, clear = 0;
		for (uint32_t i = 0; i < triCount; i++) for (uint32_t b = 0; b < N * N; b++)
			if ((ref[i * words + (b >> 5)] >> (b & 31)) & 1) set++; else clear++;
		char what[128];
		printf( "N %2u: %u bits set, %u clear (alpha > 2)\n", N, set, clear );
		snprintf( what, sizeof( what ), "N %u: RGBA, stride 4, threshold 3: the bits of tiny_scene's builder", N );
		Check( got == ref && (N < 8 || (set > 0 && clear > 0)), what ); // coarse maps: every micro-triangle has an opaque sample
		snprintf( what, sizeof( what ), "N %u: 8-bit alpha, threshold 128: the bits of tiny_scene's builder", N );
		Check( gotA == refA && (N < 8 || gotA != got), what );
		// traversal: rays straight down at points inside micro-triangles hit where their bit is set
		BVH bvh;
		bvh.Build( tris.data(), triCount );
		bvh.SetOpacityMicroMaps( got.data(), N );
		BVH4_CPU bvh4;
		bvh4.Build( tris.data(), triCount );
		bvh4.SetOpacityMicroMaps( got.data(), N );
		BVH8_CPU bvh8;
		bvh8.Build( tris.data(), triCount );
		bvh8.SetOpacityMicroMaps( got.data(), N );
		uint32_t rays = 0, wrong = 0, wrong4 = 0, occWrong = 0, occWrong4 = 0, wrong8 = 0, occWrong8 = 0;
		const float e = 0.02f / N;
		for (uint32_t i = 0; i < triCount; i++) for (int k = 0; k < 60; k++)
		{
			const float u = Rand(), v = Rand();
			if (u + v > 1 - 4 * e || u < 4 * e || v < 4 * e) continue;
			const uint32_t idx = impl::tinybvh_opmap_index( u, v, N );
			bool edge = false;
			for (const float du : { -e, e }) for (const float dv : { -e, e }) edge |= impl::tinybvh_opmap_index( u + du, v + dv, N ) != idx;
			if (edge) continue;
			const bvhvec3 P = bvhvec3( tris[3 * i] ) * (1 - u - v) + bvhvec3( tris[3 * i + 1] ) * u + bvhvec3( tris[3 * i + 2] ) * v;
			const bool opaque = (got[i * words + (idx >> 5)] >> (idx & 31)) & 1;
			Ray r( P + bvhvec3( 0, 0, 1 ), bvhvec3( 0, 0, -1 ), 2 ), r4 = r, r8 = r;
			bvh.Intersect( r ), bvh4.Intersect( r4 ), bvh8.Intersect( r8 );
			rays++, wrong += (r.hit.t < 2) != opaque || (opaque && r.hit.prim != i), wrong4 += (r4.hit.t < 2) != opaque;
			wrong8 += (r8.hit.t < 2) != opaque;
			occWrong += bvh.IsOccluded( Ray( P + bvhvec3( 0, 0, 1 ), bvhvec3( 0, 0, -1 ), 2 ) ) != opaque;
			occWrong4 += bvh4.IsOccluded( Ray( P + bvhvec3( 0, 0, 1 ), bvhvec3( 0, 0, -1 ), 2 ) ) != opaque;
			occWrong8 += bvh8.IsOccluded( Ray( P + bvhvec3( 0, 0, 1 ), bvhvec3( 0, 0, -1 ), 2 ) ) != opaque;
		}
		printf( "N %2u: %u rays, BVH %u wrong (IsOccluded %u), BVH4_CPU %u wrong (IsOccluded %u), BVH8_CPU %u wrong (IsOccluded %u)\n", N, rays, wrong, occWrong, wrong4, occWrong4, wrong8, occWrong8 );
		snprintf( what, sizeof( what ), "N %u: traversal hits exactly the opaque micro-triangles", N );
		Check( rays > triCount * 10 && wrong == 0 && wrong4 == 0 && occWrong == 0 && occWrong4 == 0 && wrong8 == 0 && occWrong8 == 0, what );
	}
	printf( failures ? "%d tests FAILED\n" : "all tests passed\n", failures );
	return failures ? 1 : 0;
}
