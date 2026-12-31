// traverse_filter.cl: the filter hook and the ray flags of the triangle traversals in traverse_bvh2.cl and
// traverse_cwbvh.cl (the hook also in traverse_amd_hw_bvh4.cl and traverse_amd_hw_bvh8.cl), shared with the CPU (tiny_bvh_base.h) by value and meaning.
//
// Ray flags are compile-time defaults for every ray of a program, as in Embree: define TINYBVH_RAY_FLAGS as an
// OR of the RAY_FLAG_* values below. Without it, the kernels are today's code.
//
// The filter hook: define TINYBVH_FILTER and, in front of the traversal source, the function
//   bool tinybvh_filter( const float3 O, const float3 D, const uint ray, const uint prim,
//       const float t, const float u, const float v, global void* userData ); // true: accept the hit
// It is called for each candidate triangle hit closer than the closest accepted hit so far, after the triangle
// test and culling, in no set order, possibly more than once for one triangle. A rejected hit does not shorten
// the ray; the first accepted hit ends an any-hit query. With TINYBVH_FILTER the batch kernels take two more
// arguments: the userData buffer and the index of their first ray (ray = firstRay + global id).
// The single-ray functions (traverse, isoccluded, traverse_cwbvh, isoccluded_cwbvh) take the ray index and
// userData as their last two arguments. In a TLAS the arguments differ: see tlas.cl.
//
// TINYBVH_TRIANGLE_DATA, only for BVH_GPU: each triangle has 64 bytes instead of 48, with a fourth float4 of your own behind
// the three in orderedVerts. The hook gets it as its last two arguments: const uint w, const uint4 data, where w is the w of
// the third float4, also yours. This saves the hook a look-up that rays wait for: 4% of the frame in demo_landscape_gpu.

#ifndef TINYBVH_TRAVERSE_FILTER_CL
#define TINYBVH_TRAVERSE_FILTER_CL

#ifndef RAY_FLAG_CULL_BACK
#define RAY_FLAG_CULL_BACK	0x10000	// skip triangles whose front faces away from the ray origin
#define RAY_FLAG_CULL_FRONT	0x20000	// skip triangles whose front faces the ray origin
#define RAY_FLAG_OPAQUE		0x40000	// do not call the filter hook
#define RAY_FLAG_FIRST_HIT	0x80000	// nearest-hit queries end at the first accepted hit, not the nearest
#endif
#ifndef TINYBVH_RAY_FLAGS
#define TINYBVH_RAY_FLAGS 0
#endif

// Front face: dot( D, N ) < 0 with N = cross( v1 - v0, v2 - v0 ). The Moller-Trumbore determinant
// det = dot( v1 - v0, cross( D, v2 - v0 ) ) is -dot( D, N ), so a front face has det > 0.
// TINYBVH_AND_FACING( det ) extends a triangle test's condition; it is empty without culling.
#if (TINYBVH_RAY_FLAGS & RAY_FLAG_CULL_BACK) && (TINYBVH_RAY_FLAGS & RAY_FLAG_CULL_FRONT)
#define TINYBVH_CULLING
#define TINYBVH_AND_FACING( det ) && false
#elif TINYBVH_RAY_FLAGS & RAY_FLAG_CULL_BACK
#define TINYBVH_CULLING
#define TINYBVH_AND_FACING( det ) && !((det) < 0)
#elif TINYBVH_RAY_FLAGS & RAY_FLAG_CULL_FRONT
#define TINYBVH_CULLING
#define TINYBVH_AND_FACING( det ) && !((det) > 0)
#else
#define TINYBVH_AND_FACING( det )
#endif

#if TINYBVH_RAY_FLAGS & RAY_FLAG_FIRST_HIT
#define TINYBVH_FIRST_HIT
#endif

#ifdef TINYBVH_FILTER
#define TINYBVH_FILTER_PARAMS , const uint filterRay_, global void* filterData_
#define TINYBVH_FILTER_ARGS , filterRay_, filterData_
#define TINYBVH_FILTER_KERNEL_PARAMS , global void* filterData, const uint firstRay
#define TINYBVH_FILTER_KERNEL_ARGS , firstRay + (uint)get_global_id( 0 ), filterData
#if !(TINYBVH_RAY_FLAGS & RAY_FLAG_OPAQUE)
#define TINYBVH_HOOK
#endif
#else
#define TINYBVH_FILTER_PARAMS
#define TINYBVH_FILTER_ARGS
#define TINYBVH_FILTER_KERNEL_PARAMS
#define TINYBVH_FILTER_KERNEL_ARGS
#endif

// TINYBVH_AND_ACCEPT extends a triangle test's condition with the hook; it is empty without one.
#ifdef TINYBVH_HOOK
#ifdef TINYBVH_TRIANGLE_DATA
#define TINYBVH_DATA_PARAMS , const uint w, const uint4 data
#else
#define TINYBVH_DATA_PARAMS
#endif
bool tinybvh_filter( const float3 O, const float3 D, const uint ray, const uint prim,
	const float t, const float u, const float v, global void* userData TINYBVH_DATA_PARAMS );
#define TINYBVH_ACCEPT( O, D, prim, t, u, v ) tinybvh_filter( (O).xyz, (D).xyz, filterRay_, prim, t, u, v, filterData_ )
#define TINYBVH_AND_ACCEPT( O, D, prim, t, u, v ) && TINYBVH_ACCEPT( O, D, prim, t, u, v )
#else
#define TINYBVH_AND_ACCEPT( O, D, prim, t, u, v )
#endif

#endif // TINYBVH_TRAVERSE_FILTER_CL
