// ============================================================================
//
//        T R A V E R S E _ G P U 4 W A Y
//
// ============================================================================

#ifndef TRAVERSE_AMD_HW_BVH4_CL
#define TRAVERSE_AMD_HW_BVH4_CL

#include "common.cl"
#include "traverse_filter.cl"

// Node pointer encoding follows Mesa RADV (src/amd/vulkan/nir/radv_nir_rt_common.c).

inline uint id_to_offset( uint id ) { return ( id & ( ~7u ) ) << 3; }
inline uint id_to_type( uint id ) { return id & 7u; }

#define TRIANGLE 0u
#define PAIR 1u // a triangle node with two triangles: intersected as type 1, then as type 0
#define BOX16 4u
#define INVALID_NODE 0xffffffffu

// TinyBVH parent ID of a node, for recovery from a hardware stack overflow.
inline uint parent_id( const global uint* words, const uint nodeID, const uint box16Start, const uint parentTable )
{
	const uint type = id_to_type( nodeID ), offset = id_to_offset( nodeID );
	return words[type == BOX16 ? parentTable + ( offset >> 6 ) - box16Start : ( offset >> 2 ) + ( type <= PAIR ? 14u : 31u )];
}

#define BVH_STACK_TERMINAL_NODE 0xfffffffeu
#ifndef HW_BVH_STACK_ENTRIES
#define HW_BVH_STACK_ENTRIES 16
#endif
#if HW_BVH_STACK_ENTRIES != 8 && HW_BVH_STACK_ENTRIES != 16 &&                 \
    HW_BVH_STACK_ENTRIES != 32 && HW_BVH_STACK_ENTRIES != 64
#error "AMD hardware BVH stacks require 8, 16, 32 or 64 entries per ray."
#endif
#ifdef ISRDNA4
// GFX12 stack encoding: the entry count is a 5-bit field, so 32 or 64 would encode an empty stack.
#if HW_BVH_STACK_ENTRIES != 8 && HW_BVH_STACK_ENTRIES != 16
#error "GFX12 hardware BVH stacks support 8 or 16 entries per ray in this kernel."
#endif
#define BVH_STACK_CONTROLS HW_BVH_STACK_ENTRIES
#define HW_BVH_STACK_BASE_SHIFT 15
#else
#if HW_BVH_STACK_ENTRIES == 8
#define BVH_STACK_CONTROLS 0x0000
#elif HW_BVH_STACK_ENTRIES == 16
#define BVH_STACK_CONTROLS 0x1000
#elif HW_BVH_STACK_ENTRIES == 32
#define BVH_STACK_CONTROLS 0x2000
#else
#define BVH_STACK_CONTROLS 0x3000
#endif
#define HW_BVH_STACK_BASE_SHIFT 18
#endif
// Hardware-stack kernels require 64 work-items and reserve one stack per ray.
#define HW_BVH_WORKGROUP_SIZE 64
// BVH descriptor: zero base, distance sorting, 42-bit size, pointer flags enabled.
// Type 8; triangle results are (t numerator, denominator, u numerator, v numerator).
// Reference: AMD RDNA3 ISA, section 10.9, BVH Resource Descriptor.
#define BVH_DESCRIPTOR                        \
	( (uint4)( 0u, ( 1u << 31 ), 0xffffffffu, \
			   ( 1u << 31 ) | ( 1u << 24 ) | ( 1u << 23 ) | 0x3ffu ) )

float4 traverse_gpu4wayHW( const global float4* alt4Node, const float4 O, const float4 D, const float4 rD, const float tmax, __local uint* hwStack TINYBVH_FILTER_PARAMS )
{
	const ulong encoded_base = ( (ulong)alt4Node >> 3 ) & ( ( ( 1UL << 42 ) - 1UL ) << 3 );
	uint prevNode = INVALID_NODE;
	// LDS stack entries have a fixed stride of 32 words, even with wave64.
	uint lane = get_local_id( 1 ) * get_local_size( 0 ) + get_local_id( 0 );
	uint stackAddr = ( ( (uint)(size_t)hwStack >> 2 ) + ( lane & 31u ) +
					  ( lane >> 5 ) * ( 32u * HW_BVH_STACK_ENTRIES ) ) << HW_BVH_STACK_BASE_SHIFT;
	float4 hit = (float4)( tmax, 0.0f, 0.0f, as_float( INVALID_NODE ) );

	const global uint* words = (const global uint*)alt4Node;
	const uint box16Start = words[29], parentTable = words[30]; // for parent_id
	uint currentNodeID = 5; // start at root BOX32 node at byte offset zero.
	uint pairID = INVALID_NODE; // the pair node whose second test (as type 0) is in progress
	while (1)
	{
		uint2 stackResults;
		ulong currentPointer = encoded_base + (ulong)currentNodeID;
		uint4 dst4 = __builtin_amdgcn_image_bvh_intersect_ray_l(
			currentPointer, hit.x, O, D, rD, BVH_DESCRIPTOR );

		uint lastVisited = BVH_STACK_TERMINAL_NODE;
		uint type = id_to_type( currentNodeID );
		if (type <= PAIR)
		{
			float4 triData = as_float4( dst4 );
			float invDet = native_recip( triData[1] );
			float t = triData[0] * invDet;

			const global uint* triWords =
				(const global uint*)( (const global uchar*)alt4Node +
									  id_to_offset( currentNodeID ) );
			uint id = triWords[12 + type]; // primitive of tri0 at byte 48, of tri1 at byte 52

			if (t >= 0.0f && t <= hit.x)
			{
				float u = triData[2] * invDet;
				float v = triData[3] * invDet;
			#ifdef ISRDNA4
				// GFX12 uses the barycentric signs for metadata.
				u = fabs( u ), v = fabs( v );
			#endif
			#ifdef TINYBVH_HOOK
				if (TINYBVH_ACCEPT( O, D, id, t, u, v ))
			#endif
				hit = (float4)( t, u, v, as_float( id ) );
			}
			if (type == PAIR)
			{
				// test tri0 of the same node next, without a stack operation in between.
				pairID = currentNodeID, currentNodeID &= ~7u;
				continue;
			}
			// the parent refers to a pair by its type 1 ID; a stack recovery below must see that.
			if (pairID != INVALID_NODE) currentNodeID = pairID, pairID = INVALID_NODE;
			stackResults = __builtin_amdgcn_ds_bvh_stack_push4_pop1_rtn(
				stackAddr, BVH_STACK_TERMINAL_NODE, (uint4)INVALID_NODE, BVH_STACK_CONTROLS );
		}
		else
		{
			stackResults = __builtin_amdgcn_ds_bvh_stack_push4_pop1_rtn(
				stackAddr, prevNode, dst4, BVH_STACK_CONTROLS );
		}

		uint nextNodeID = stackResults.x;
		stackAddr = stackResults.y;
		prevNode = INVALID_NODE;

		if (nextNodeID != INVALID_NODE && nextNodeID != BVH_STACK_TERMINAL_NODE)
		{
			currentNodeID = nextNodeID;
			continue;
		}
		else if (nextNodeID == BVH_STACK_TERMINAL_NODE)
		{
			break;
		}

		// continue with nearest node or first node on the stack
	#ifndef ISRDNA4
		// Restore the GFX11 stack index after an empty-stack pop.
		stackAddr += 1u;
	#endif
		prevNode = currentNodeID;
		currentNodeID = parent_id( words, currentNodeID, box16Start, parentTable );

		if (currentNodeID == INVALID_NODE)
		{
			break;
		}
	}
	return hit;
}

bool isoccluded_gpu4wayHW( const global float4* alt4Node, const float4 O, const float4 D, const float4 rD, const float tmax, __local uint* hwStack TINYBVH_FILTER_PARAMS )
{
	const ulong encoded_base = ( (ulong)alt4Node >> 3 ) & ( ( ( 1UL << 42 ) - 1UL ) << 3 );
	uint prevNode = INVALID_NODE;
	// LDS stack entries have a fixed stride of 32 words, even with wave64.
	uint lane = get_local_id( 1 ) * get_local_size( 0 ) + get_local_id( 0 );
	uint stackAddr = ( ( (uint)(size_t)hwStack >> 2 ) + ( lane & 31u ) +
					  ( lane >> 5 ) * ( 32u * HW_BVH_STACK_ENTRIES ) ) << HW_BVH_STACK_BASE_SHIFT;

	const global uint* words = (const global uint*)alt4Node;
	const uint box16Start = words[29], parentTable = words[30]; // for parent_id
	uint currentNodeID = 5; // start at root BOX32 node at byte offset zero.
	uint pairID = INVALID_NODE; // the pair node whose second test (as type 0) is in progress
	while (1)
	{
		uint2 stackResults;
		ulong currentPointer = encoded_base + (ulong)currentNodeID;
		uint4 dst4 = __builtin_amdgcn_image_bvh_intersect_ray_l(
			currentPointer, tmax, O, D, rD, BVH_DESCRIPTOR );

		uint type = id_to_type( currentNodeID );
		if (type <= PAIR)
		{
			const float4 triData = as_float4( dst4 );
			// Check the ray interval explicitly, using the closest-hit result format.
			const float t = triData.x * native_recip( triData.y );
		#ifdef TINYBVH_HOOK
			if (isfinite( t ) && t >= 0.0f && t < tmax)
			{
				const global uint* triWords = (const global uint*)((const global uchar*)alt4Node + id_to_offset( currentNodeID ));
				const float2 uv = fabs( triData.zw * native_recip( triData.y ) );
				if (TINYBVH_ACCEPT( O, D, triWords[12 + type], t, uv.x, uv.y )) return true;
			}
		#else
			if (isfinite( t ) && t >= 0.0f && t < tmax) return true;
		#endif
			if (type == PAIR)
			{
				pairID = currentNodeID, currentNodeID &= ~7u; // tri0 of the same node next
				continue;
			}
			if (pairID != INVALID_NODE) currentNodeID = pairID, pairID = INVALID_NODE;
			stackResults = __builtin_amdgcn_ds_bvh_stack_push4_pop1_rtn(
				stackAddr, BVH_STACK_TERMINAL_NODE, (uint4)INVALID_NODE, BVH_STACK_CONTROLS );
		}
		else
		{
			stackResults = __builtin_amdgcn_ds_bvh_stack_push4_pop1_rtn(
				stackAddr, prevNode, dst4, BVH_STACK_CONTROLS );
		}

		uint nextNodeID = stackResults.x;
		stackAddr = stackResults.y;
		prevNode = INVALID_NODE;

		if (nextNodeID != INVALID_NODE && nextNodeID != BVH_STACK_TERMINAL_NODE)
		{
			currentNodeID = nextNodeID;
			continue;
		}
		else if (nextNodeID == BVH_STACK_TERMINAL_NODE)
		{
			break;
		}

		// continue with nearest node or first node on the stack
		#ifndef ISRDNA4
		// Restore the GFX11 stack index after an empty-stack pop.
		stackAddr += 1u;
		#endif
		prevNode = currentNodeID;
		currentNodeID = parent_id( words, currentNodeID, box16Start, parentTable );

		if (currentNodeID == INVALID_NODE)
		{
			break;
		}
	}
	return false;
}

#if !defined TINYBVH_FUNCTIONS_ONLY && !TINYBVH_TLAS

__attribute__(( reqd_work_group_size( HW_BVH_WORKGROUP_SIZE, 1, 1 ) ))
void kernel batch_gpu4wayHW( const global float4* alt4Node, global struct Ray* rayData TINYBVH_FILTER_KERNEL_PARAMS )
{
	// fetch ray
	const unsigned threadId = get_global_id( 0 );
	const float4 O = rayData[threadId].O;
	const float4 D = rayData[threadId].D;
	const float4 rD = rayData[threadId].rD;

	__local uint hwStack[HW_BVH_WORKGROUP_SIZE * HW_BVH_STACK_ENTRIES];
	float4 hit = traverse_gpu4wayHW( alt4Node, O, D, rD, 1e30f, hwStack TINYBVH_FILTER_KERNEL_ARGS );

	rayData[threadId].hit = hit;
}

// Packed variants: rays are 32 bytes (O.xyz, tmax; D.xyz, unused); hits are 16 bytes (t, u, v, prim), or one
// occlusion word (1: occluded) for _any, in a separate array. Much faster than batch_gpu4wayHW on RDNA3.5: a
// 16-byte write into each 64-byte Ray costs more than a coherent trace.
__attribute__(( reqd_work_group_size( HW_BVH_WORKGROUP_SIZE, 1, 1 ) ))
void kernel batch_gpu4wayHW_packed( const global float4* alt4Node, const global float4* rays, global float4* hits TINYBVH_FILTER_KERNEL_PARAMS )
{
	const unsigned threadId = get_global_id( 0 );
	const float4 O = rays[threadId * 2], D = rays[threadId * 2 + 1];
	const float4 rD = (float4)( safe_rcp( D.x ), safe_rcp( D.y ), safe_rcp( D.z ), 0 );

	__local uint hwStack[HW_BVH_WORKGROUP_SIZE * HW_BVH_STACK_ENTRIES];
	hits[threadId] = traverse_gpu4wayHW( alt4Node, O, D, rD, O.w, hwStack TINYBVH_FILTER_KERNEL_ARGS );
}

__attribute__(( reqd_work_group_size( HW_BVH_WORKGROUP_SIZE, 1, 1 ) ))
void kernel batch_gpu4wayHW_any( const global float4* alt4Node, global struct Ray* rayData TINYBVH_FILTER_KERNEL_PARAMS )
{
	// fetch ray
	const unsigned threadId = get_global_id( 0 );
	const float4 O = rayData[threadId].O;
	const float4 D = rayData[threadId].D;
	const float4 rD = rayData[threadId].rD;
	const float tmax = rayData[threadId].hit.x;

	__local uint hwStack[HW_BVH_WORKGROUP_SIZE * HW_BVH_STACK_ENTRIES];
	float4 hit = 0;
	if (isoccluded_gpu4wayHW( alt4Node, O, D, rD, tmax, hwStack TINYBVH_FILTER_KERNEL_ARGS )) hit.w = 1;
	rayData[threadId].hit = hit;
}

__attribute__(( reqd_work_group_size( HW_BVH_WORKGROUP_SIZE, 1, 1 ) ))
void kernel batch_gpu4wayHW_any_packed( const global float4* alt4Node, const global float4* rays, global OCCLUDED_T* occluded TINYBVH_FILTER_KERNEL_PARAMS )
{
	const unsigned threadId = get_global_id( 0 );
	const float4 O = rays[threadId * 2], D = rays[threadId * 2 + 1];
	const float4 rD = (float4)( safe_rcp3( D.xyz ), 0 );

	__local uint hwStack[HW_BVH_WORKGROUP_SIZE * HW_BVH_STACK_ENTRIES];
	occluded[threadId] = isoccluded_gpu4wayHW( alt4Node, O, D, rD, O.w, hwStack TINYBVH_FILTER_KERNEL_ARGS ) ? 1 : 0;
}

#endif // batch kernels

#if TINYBVH_TLAS

// The BVH4_AMD_HW BLAS of a TLAS: pool amd4Nodes.
#define AMD4_BLAS_ARGS( desc, O, D, rD, tmax ) amd4Nodes + desc->nodeOffset, (float4)( O, 1 ), (float4)( D, 0 ), (float4)( rD, 1 ), tmax, hwStack TINYBVH_FILTER_ARGS
#define AMD4_BLAS( desc, O, D, rD, tmax ) traverse_gpu4wayHW( AMD4_BLAS_ARGS( desc, O, D, rD, tmax ) )
#define AMD4_BLAS_ANY( desc, O, D, rD, tmax ) isoccluded_gpu4wayHW( AMD4_BLAS_ARGS( desc, O, D, rD, tmax ) )

#endif // TINYBVH_TLAS

#endif // TRAVERSE_AMD_HW_BVH4_CL
