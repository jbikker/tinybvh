// The kernels of tiny_bvh_tlas_filter_gpu_test.cpp. userData: one word per triangle of all meshes. 0: opaque; 1: a
// checkerboard in u and v, 8 x 8 cells; 2: never hit. 'first' is the last word of the instance record: the mesh's first
// triangle in that table. With TINYBVH_TRIANGLE_DATA the word is in the BVH's triangle, with the place in the table behind it.
#ifdef TINYBVH_TRIANGLE_DATA
bool tinybvh_filter( const float3 O, const float3 D, const uint first, const uint prim,
	const float t, const float u, const float v, global void* userData, const uint w, const uint4 data )
{
	const uint mode = data.x == first + prim && data.w == ~data.x ? w : 2;
#else
bool tinybvh_filter( const float3 O, const float3 D, const uint first, const uint prim,
	const float t, const float u, const float v, global void* userData )
{
	const uint mode = ((global const uint*)userData)[first + prim];
#endif
	return mode == 0 || (mode == 1 && ((int)(u * 8) + (int)(v * 8)) % 2 == 0);
}

#include "../kernels/tlasblas.cl"

#ifdef TINYBVH_TLAS_RECORD
#if BLAS_HW_STACK
__attribute__(( reqd_work_group_size( HW_BVH_WORKGROUP_SIZE, 1, 1 ) ))
#endif
void kernel test_record( const global struct BVHNode* tlasNodes, const global struct Instance* instances, const global struct BLASDesc* blasDesc,
	BLAS_POOL_PARAMS, const global float4* rays, global float4* hits, global uint* records, const uint rayCount, global void* userData )
{
	const uint i = get_global_id( 0 );
	if (i >= rayCount) return;
#if BLAS_HW_STACK
	__local uint hwStack[HW_BVH_WORKGROUP_SIZE * HW_BVH_STACK_ENTRIES];
#elif defined BVH2_LOCAL_STACK
	BLAS_LOCAL_STACK_DECL
#endif
	const float4 O = rays[i * 2], D = rays[i * 2 + 1];
	uint record = ~0u;
	hits[i] = traverse_tlas( tlasNodes, instances, blasDesc, BLAS_POOL_ARGS, O.xyz, D.xyz, native_recip( D.xyz ),
		as_uint( D.w ), O.w BLAS_STACK_ARG, &record, userData );
	records[i] = record;
}
#endif
