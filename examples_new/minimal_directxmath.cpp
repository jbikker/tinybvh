// TinyBVH with DirectXMath: minimal_glm.cpp, with DirectXMath instead of GLM. DirectXMath's types cannot become
// TinyBVH's vector types (TinyBVH needs constructors and operator[], which only a member can supply), so TinyBVH keeps
// its own types and DirectXMath data goes in at the API: an XMFLOAT4 array has the 16-byte stride Build needs (an
// XMFLOAT3 array does not). Console app. Windows uses the SDK's DirectXMath, elsewhere the copy in external/ (from the
// repository root, use -Iexternal/DirectXMath). Build using:
// Windows: cl /O2 /EHsc /std:c++17 /I. /I.. minimal_directxmath.cpp
// Linux:   g++ -O2 -std=c++17 -pthread -I. -I.. -I../external/DirectXMath minimal_directxmath.cpp -o minimal_directxmath
// Apple:   clang++ -O2 -std=c++17 -I. -I.. -I../external/DirectXMath minimal_directxmath.cpp -o minimal_directxmath

#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"
#include <cstdio> // printf
#include <cstdlib> // rand, RAND_MAX
#include <DirectXMath.h> // After the standard headers: on Linux, its sal.h macros break later libstdc++ headers.

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.
using namespace DirectX; // XMVECTOR and its functions.

// The scene: 3 vertices per triangle, each an XMFLOAT4: x, y, z and a free float. Builds need this 16-byte stride.
#define TRIANGLE_COUNT 8192
static XMFLOAT4 vertices[TRIANGLE_COUNT * 3];

// Helpers: a random float in 0..1; a random vector in the unit cube; a DirectXMath vector as a TinyBVH vector.
static float R() { return rand() / (float)RAND_MAX; }
static XMVECTOR R3() { return XMVectorSet( R(), R(), R(), 0 ); }
static bvhvec3 ToBVH( FXMVECTOR v ) { XMFLOAT3 f; XMStoreFloat3( &f, v ); return bvhvec3( f.x, f.y, f.z ); }

int main()
{
	// Small random triangles: the 3 vertices of each lie in a 0.1 cube at a random position.
	for (uint32_t i = 0; i < TRIANGLE_COUNT; i++)
	{
		XMVECTOR position = R3();
		for (int v = 0; v < 3; v++) // position + 0.1 * R3(); w stays 0
			XMStoreFloat4( &vertices[i * 3 + v], XMVectorMultiplyAdd( XMVectorReplicate( 0.1f ), R3(), position ) );
	}
	// Build a BVH over the triangles. XMFLOAT4 and bvhvec4 have the same layout, so Build reads the array in place.
	// The BVH does not copy the vertices: keep them alive.
	BVH bvh; // Or e.g. BVH4_CPU: Faster rays, but slower builds.
	bvh.Build( (const bvhvec4*)vertices, TRIANGLE_COUNT );
	// A ray from in front of the cube, pointing into it. The direction need not be normalized.
	const XMVECTOR O = XMVectorSet( 0.5f, 0.5f, -1, 0 ), D = XMVectorSet( 0.1f, 0, 2, 0 );
	Ray ray( ToBVH( O ), ToBVH( D ) );
	// Find the nearest hit, and compute the hit point with DirectXMath.
	bvh.Intersect( ray );
	if (ray.hit.t < BVH_FAR)
	{
		XMVECTOR I = XMVectorMultiplyAdd( XMVectorReplicate( ray.hit.t ), D, O ); // O + t * D
		const float distance = XMVectorGetX( XMVector3Length( I ) );
		printf( "hit triangle %u at t = %f, %f from the origin\n", ray.hit.prim, ray.hit.t, distance );
	}
	else printf( "no hit\n" );
	return 0;
}
