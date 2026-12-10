// The reference for the vector math library tests (tests/tiny_bvh_vecmath_<library>_test.cpp): TinyBVH with its own
// vector types, compiled in a second translation unit under another namespace name, so that one program can compare
// TinyBVH built with a library's types against TinyBVH built with its own.

#define tinybvh tinybvh_ref // only the namespace name changes; tinybvh_* functions keep theirs
#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#include <cstdint>

// verts: 4 floats per vertex, 3 vertices per triangle. rays: 8 floats per ray (O.xyz, tmax, D.xyz, unused).
// hq: BuildHQ instead of Build. Out: per ray t, u, v and prim of the nearest hit (t = tmax on a miss).
void VecmathReference( const float* verts, const uint32_t triCount, const float* rays, const uint32_t rayCount, const bool hq,
	float* t, float* u, float* v, uint32_t* prim )
{
	tinybvh_ref::BVH bvh;
	const tinybvh_ref::bvhvec4* v4 = (const tinybvh_ref::bvhvec4*)verts;
	if (hq) bvh.BuildHQ( v4, triCount ); else bvh.Build( v4, triCount );
	for (uint32_t i = 0; i < rayCount; i++)
	{
		const float* r = rays + (size_t)i * 8;
		tinybvh_ref::Ray ray( tinybvh_ref::bvhvec3( r[0], r[1], r[2] ), tinybvh_ref::bvhvec3( r[4], r[5], r[6] ), r[3] );
		bvh.Intersect( ray );
		t[i] = ray.hit.t, u[i] = ray.hit.u, v[i] = ray.hit.v, prim[i] = ray.hit.prim;
	}
}
