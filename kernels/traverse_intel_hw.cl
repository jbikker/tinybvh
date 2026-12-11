// Intel ray tracing hardware (experimental): batches of rays against a BVH6_INTEL_HW structure, traced with the
// ray-query functions of Intel's OpenCL compiler (IGC). Used by GPUTracer (tiny_bvh_ocl.h, Settings::intelHW), which
// supplies the ray tracing memory: a dispatch-globals block and the ray stacks, passed to every kernel so that they
// are resident. Rays are 32 bytes (O.xyz, tmax; D.xyz, mask); hits are 16 bytes (t, u, v, prim; t = tmax on a miss),
// or one occlusion value per ray for the any-hit kernel.
// The declarations follow Embree's SYCL ray-query interface (kernels/sycl/rthwif_rttrace.h) and IGC's ray-query
// built-in library (IGC/BiFModule/Languages/OpenCL/Raytracing), in OpenCL C types.

#ifndef OCCLUDED_T
#define OCCLUDED_T uint // the packed any-hit output; tiny_bvh_ocl.h compiles these kernels with uchar
#endif

typedef struct { float x, y, z; } intel_float3;
typedef struct { float x, y; } intel_float2;
typedef __private struct intel_ray_query_opaque_t* intel_ray_query_t;
uint intel_get_raytracing_ext_flag( void );
void intel_ray_query_start_traversal( intel_ray_query_t query );
void intel_ray_query_sync( intel_ray_query_t query );
void intel_ray_query_commit_potential_hit( intel_ray_query_t query );
void intel_ray_query_abandon( intel_ray_query_t query );
bool intel_is_traversal_done( intel_ray_query_t query );
bool intel_has_committed_hit( intel_ray_query_t query );
float intel_get_hit_distance( intel_ray_query_t query, uint hit_type );
intel_float2 intel_get_hit_barycentrics( intel_ray_query_t query, uint hit_type );
uint intel_get_hit_triangle_primitive_id( intel_ray_query_t query, uint hit_type );
// ray-query initialisation with the dispatch globals taken from an argument (intel_ray_query_init reads them from
// the runtime, which leaves them unset under OpenCL)
global void* __builtin_IB_intel_get_rt_stack( global void* globals );
intel_ray_query_t __builtin_IB_intel_init_ray_query( void* fence, global void* globals, global void* stack, uint ctrl, uint level );
void __basic_rtstack_init( global void* stack, global void* accel, intel_float3 org, intel_float3 dir, float tmin, float tmax, uint mask, uint flags );

#define INTEL_RAY_FORCE_OPAQUE 1
#define INTEL_RAY_ACCEPT_FIRST_HIT_AND_END_SEARCH 4
#define INTEL_HIT_COMMITTED 0

// Starts a query for one ray and runs it to the end. The structure's root node is 128 bytes past 'accel'.
#define INTEL_HW_TRACE( q, accel, O, D, flags, globals ) \
	intel_float3 org, dir; \
	org.x = O.x, org.y = O.y, org.z = O.z, dir.x = D.x, dir.y = D.y, dir.z = D.z; \
	global void* stack = __builtin_IB_intel_get_rt_stack( (global void*)globals ); \
	__basic_rtstack_init( stack, (global void*)accel, org, dir, 0.0f, O.w, 0xff, flags ); \
	intel_ray_query_t q = __builtin_IB_intel_init_ray_query( 0, (global void*)globals, stack, 0, 0 ); \
	intel_ray_query_start_traversal( q ); \
	intel_ray_query_sync( q ); \
	for (int pass = 0; pass < 64 && !intel_is_traversal_done( q ); pass++) \
	{ \
		intel_ray_query_commit_potential_hit( q ); \
		intel_ray_query_start_traversal( q ); \
		intel_ray_query_sync( q ); \
	}

void kernel batch_intelHW_packed( global const char* accel, const global float4* rays, global float4* hits, global char* globals, global char* stacks )
{
	const uint threadId = get_global_id( 0 );
	if (threadId == 0xffffffffu) stacks[0] = 0; // never true; the ray stacks are an argument so that they are resident
	const float4 O = rays[threadId * 2], D = rays[threadId * 2 + 1];
	INTEL_HW_TRACE( q, accel, O, D, INTEL_RAY_FORCE_OPAQUE, globals );
	float4 hit = (float4)( O.w, 0, 0, 0 );
	if (intel_has_committed_hit( q ))
	{
		const intel_float2 b = intel_get_hit_barycentrics( q, INTEL_HIT_COMMITTED );
		hit = (float4)( intel_get_hit_distance( q, INTEL_HIT_COMMITTED ), b.x, b.y, as_float( intel_get_hit_triangle_primitive_id( q, INTEL_HIT_COMMITTED ) ) );
	}
	intel_ray_query_abandon( q );
	hits[threadId] = hit;
}

void kernel batch_intelHW_any_packed( global const char* accel, const global float4* rays, global OCCLUDED_T* occluded, global char* globals, global char* stacks )
{
	const uint threadId = get_global_id( 0 );
	if (threadId == 0xffffffffu) stacks[0] = 0;
	const float4 O = rays[threadId * 2], D = rays[threadId * 2 + 1];
	INTEL_HW_TRACE( q, accel, O, D, INTEL_RAY_FORCE_OPAQUE | INTEL_RAY_ACCEPT_FIRST_HIT_AND_END_SEARCH, globals );
	occluded[threadId] = intel_has_committed_hit( q ) ? 1 : 0;
	intel_ray_query_abandon( q );
}

// One work-item: whether the compiler supports ray queries (bit 0 of the extension flag), and the device addresses
// of the ray stacks and the globals block, which GPUTracer writes into the globals.
void kernel intelHW_probe( global ulong* out, global char* stacks, global char* globals )
{
	out[0] = intel_get_raytracing_ext_flag();
	out[1] = (ulong)stacks;
	out[2] = (ulong)globals;
}
