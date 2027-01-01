// For tiny_bvh_tlas_axis_ray_gpu_test.cpp: wavefront.cl and raytracer.cl keep their data in variables of the program; test_set fills them.
#ifdef RAYTRACER
#include "../kernels/raytracer.cl"
void kernel test_set( global struct BVHNode* nodes, global float4* tris, global struct BVHNode* tlas, global uint* idx, global struct Instance* inst, global struct BLASDesc* desc )
{
	if (get_global_id( 0 ) != 0) return;
	blasNodes = nodes, blasTris = tris, tlasNodes = tlas, tlasIdx = idx, instances = inst, blasDesc = desc;
}
void kernel test_trace( global float4* paths, const global float4* shadows, global float4* accumulator, const int any )
{
	const uint i = get_global_id( 0 );
	const float4 O = (float4)( paths[i * 4 + 1].xyz, 1 ), D = shadows[i * 3 + 2];
	const float4 rD = (float4)( 1.0f / D.x, 1.0f / D.y, 1.0f / D.z, 1 ); // as in raytracer.cl
	if (any) accumulator[i] = (float4)( isoccluded_tlas( O, D, rD, D.w ) ? 0 : 1 );
	else paths[i * 4 + 3] = traverse_tlas( O, D, rD, 1e30f, 0 );
}
#else
#include "../kernels/wavefront.cl"
void kernel test_set( global struct BVHNode* nodes, global float4* tris, const int extend, const int connect )
{
	if (get_global_id( 0 ) != 0) return;
	bvhNodes = nodes, bvhTris = tris, extendTasks = extend, connectTasks = connect;
}
#endif
