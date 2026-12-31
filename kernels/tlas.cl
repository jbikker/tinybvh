// ============================================================================
//
//        T L A S . C L
//
// ============================================================================

// Batched TLAS / BLAS ray queries. Not included by hand: tinybvh.cl includes it after the BLAS files, with TINYBVH_TLAS 1.
//
// Kernels: batch_nearest_tlas ('find nearest') and batch_any_tlas ('any hit', for shadow rays), and the same with
// _packed. For your own kernels: traverse_tlas and isoccluded_tlas.
//
// Ray layout (48 bytes, struct Ray in common.cl):
//
//   O.xyz  ray origin,         O.w  ray mask, as uint bits.
//   D.xyz  ray direction,      D.w  unused.
//   hit.x  tmax on input; distance (nearest) or zero (any hit) on output.
//   hit.y  barycentric u,      hit.z  barycentric v.
//   hit.w  on output: primitive index with the instance index in the high
//          bits, as uint bits; for 'any hit', 1 when occluded, 0 otherwise.
//
// The hits of hair, displaced and voxel BLASses: see their files. The reciprocal of the ray direction is computed in
// the kernel, so the host does not have to supply it.
//
// Arguments: TLAS nodes (BVH_GPU), instance records (struct Instance, 64 bytes, one per TLAS leaf slot in leaf order),
// BLAS descriptors, the BLAS pools, rays.

#ifndef TINYBVH_TLAS_CL
#define TINYBVH_TLAS_CL

#include "traverse_filter.cl"

// Options, for the whole program:
//
// TINYBVH_FILTER: the filter hook of traverse_filter.cl, for the triangles of BVH_GPU, CWBVH, BVH4_AMD_HW and
// CWBVH8_AMD_HW BLASses. Its 'ray' argument is the last word of the instance record (Instance::dummy), its O and D are
// in BLAS space. traverse_tlas, isoccluded_tlas and the kernels take the hook's userData as their last argument.
//
// TINYBVH_TLAS_RECORD: for scenes where primitive and instance do not fit in 32 bits together. traverse_tlas takes one
// more argument, uint* hitRecord, in front of the userData. A hit sets it to the index of the instance record, and hit.w
// is the primitive index alone. Needs TINYBVH_FUNCTIONS_ONLY: the kernels have no place for it.
//
// TINYBVH_SHARED_WALK: only for NVIDIA; other GPUs ignore it. In traverse_tlas, the 32 rays that run together walk the TLAS
// together: they visit a node if any of them hits its box, so they are in the same BLAS at the same time. The hits are the
// same, except for ties. For rays that are close together, like those of a camera, in a scene with many instances: 20-25%
// faster with 1000 instances or more, 3% slower to 9% faster with 10 to 30. Rays in all directions can be 15% slower.
#ifdef TINYBVH_FILTER
#define TLAS_FILTER_PARAM , global void* filterData_
#define TLAS_FILTER_ARG , filterData_
#define TLAS_BLAS_FILTER_ARGS , meta.w, filterData_
#else
#define TLAS_FILTER_PARAM
#define TLAS_FILTER_ARG
#define TLAS_BLAS_FILTER_ARGS
#endif
#ifdef TINYBVH_TLAS_RECORD
#ifndef TINYBVH_FUNCTIONS_ONLY
#error "TINYBVH_TLAS_RECORD needs TINYBVH_FUNCTIONS_ONLY"
#endif
#define TLAS_RECORD_PARAM , uint* hitRecord
#else
#define TLAS_RECORD_PARAM
#endif

// TransformPoint - apply an affine 3x4 transform (rows m0, m1, m2) to a 3D position.
float3 TransformPoint( const float3 v, const float4 m0, const float4 m1, const float4 m2 )
{
	return (float3)( m0.x * v.x + m0.y * v.y + m0.z * v.z + m0.w,
		m1.x * v.x + m1.y * v.y + m1.z * v.z + m1.w, m2.x * v.x + m2.y * v.y + m2.z * v.z + m2.w );
}

// TransformVector - apply an affine 3x4 transform (rows m0, m1, m2) to a 3D vector.
float3 TransformVector( const float3 v, const float4 m0, const float4 m1, const float4 m2 )
{
	return (float3)( m0.x * v.x + m0.y * v.y + m0.z * v.z,
		m1.x * v.x + m1.y * v.y + m1.z * v.z, m2.x * v.x + m2.y * v.y + m2.z * v.z );
}
// ============================================================================
//
//        B L A S   D I S P A T C H
//
// ============================================================================

// Adding a BLAS layout takes four steps:
// 1. add a BLAS_<NAME> switch and its file to tinybvh.cl, and a BLASTYPE_ constant to common.cl;
// 2. in its file, under TINYBVH_TLAS: its pool argument(s) and its nearest and any-hit functions for a BLASDesc;
// 3. below: the pool arguments, and a case in IntersectBLAS and IsOccludedBLAS;
// 4. mirror the constant and the pools on the host.

// The first six pools are always there, so the host's arguments do not depend on the layouts in use; the others are at
// the end of the list, each only with its layout.
#ifndef BLAS_VOXEL_PARAMS
#define BLAS_VOXEL_PARAMS
#define BLAS_VOXEL_ARGS
#endif
#ifndef BLAS_HAIR_PARAMS
#define BLAS_HAIR_PARAMS
#define BLAS_HAIR_ARGS
#endif
#ifndef BLAS_DISPLACED_PARAMS
#define BLAS_DISPLACED_PARAMS
#define BLAS_DISPLACED_ARGS
#endif
#define BLAS_POOL_PARAMS \
	const global float4* alNodes, const global float4* alTris, \
	const global float4* cwNodes, const global float4* cwTris, \
	const global float4* amd4Nodes, const global float4* amd8Nodes BLAS_VOXEL_PARAMS BLAS_HAIR_PARAMS BLAS_DISPLACED_PARAMS

#define BLAS_POOL_ARGS alNodes, alTris, cwNodes, cwTris, amd4Nodes, amd8Nodes BLAS_VOXEL_ARGS BLAS_HAIR_ARGS BLAS_DISPLACED_ARGS

// The displaced walk is inlined up to the kernels: calls would cost registers.
#if BLAS_DISPLACED
#define BLAS_INLINE DISP_WALK
#else
#define BLAS_INLINE
#endif

// Local memory for the BLAS stacks. A hardware layout needs an LDS stack and work groups of HW_BVH_WORKGROUP_SIZE.
#if BLAS_AMD_HW_BVH4 || BLAS_AMD_HW_CWBVH8
#define BLAS_HW_STACK 1
#define BLAS_STACK_PARAM , __local uint* hwStack
#define BLAS_STACK_ARG , hwStack
#else
#define BLAS_HW_STACK 0
#ifdef BVH2_LOCAL_STACK
// AMD: the BVH_GPU BLAS stack in local memory, when the workgroup fits it (see traverse_bvh2)
#define BLAS_STACK_PARAM , __local uint* lstack, const bool localStack
#define BLAS_STACK_ARG , lstack, localStack
#define BLAS_LOCAL_STACK_DECL __local uint lstackMem[BVH2_LOCAL_STACK * BVH2_LOCAL_LANES]; \
	__local uint* lstack = lstackMem + get_local_id( 0 ); \
	const bool localStack = get_local_size( 0 ) <= BVH2_LOCAL_LANES && get_local_size( 1 ) * get_local_size( 2 ) == 1;
#else
#define BLAS_STACK_PARAM
#define BLAS_STACK_ARG
#endif
#endif

// A zero in the ray direction has an infinite reciprocal. The slab test of BVH_GPU then calculates inf - inf, and misses
// boxes that the ray is in: TLAS_FINITE limits a reciprocal to 2^100, as safe_rcp does. CWBVH does find all hits with an
// infinite one, but its test then ignores that axis: such a ray visits many times more nodes, and its launch waits
// for it. NVIDIA keeps the infinite one for CWBVH: there the limit makes all other rays about 1% slower.
#define TLAS_FINITE( rD ) clamp( rD, -0x1p100f, 0x1p100f )
#if BLAS_AILALAINE || !defined ISNVIDIA
#define BLAS_RCP( D ) TLAS_FINITE( fast_rcp3( D ) )
#else
#define BLAS_RCP( D ) fast_rcp3( D )
#endif
#if BLAS_AILALAINE
#define BLAS_RCP_ANY( D ) TLAS_FINITE( native_recip( D ) ) // for any hit, fast_rcp slows some scenes with BVH_GPU by up to 5%
#else
#define BLAS_RCP_ANY BLAS_RCP
#endif

// IntersectBLAS: 'find nearest' against a single BLAS, in BLAS space.
// Returns (t, u, v, as_float( primIdx )); t is tmax when nothing was hit.
BLAS_INLINE float4 IntersectBLAS( const global struct BLASDesc* desc, BLAS_POOL_PARAMS,
	const float3 O, const float3 D, const float3 rD, const float tmax BLAS_STACK_PARAM TINYBVH_FILTER_PARAMS )
{
	const uint blasType = desc->blasType;
#if BLAS_AILALAINE
	if (blasType == BLASTYPE_AILALAINE) return BVH2_BLAS( desc, O, D, rD, tmax );
#endif
#if BLAS_CWBVH
	if (blasType == BLASTYPE_CWBVH) return CWBVH_BLAS( desc, O, D, rD, tmax );
#endif
#if BLAS_AMD_HW_BVH4
	if (blasType == BLASTYPE_AMD_HW_BVH4) return AMD4_BLAS( desc, O, D, rD, tmax );
#endif
#if BLAS_AMD_HW_CWBVH8
	if (blasType == BLASTYPE_AMD_HW_CWBVH8) return AMD8_BLAS( desc, O, D, rD, tmax );
#endif
#if BLAS_VOXELSET
	if (blasType == BLASTYPE_VOXELSET) return VOXELSET_BLAS( desc, O, D, tmax );
#endif
#if BLAS_HAIR
	if (blasType == BLASTYPE_HAIR) return hair_blas( desc BLAS_HAIR_ARGS, O, D, tmax, false );
#endif
#if BLAS_DISPLACED
	if (blasType == BLASTYPE_DISPLACED) return displaced_blas( desc BLAS_DISPLACED_ARGS, O, D, tmax, false );
#endif
	return (float4)(tmax, 0, 0, 0); // unsupported layout: report a miss.
}

// IsOccludedBLAS: 'any hit' against a single BLAS, in BLAS space.
BLAS_INLINE bool IsOccludedBLAS( const global struct BLASDesc* desc, BLAS_POOL_PARAMS,
	const float3 O, const float3 D, const float3 rD, const float tmax BLAS_STACK_PARAM TINYBVH_FILTER_PARAMS )
{
	const uint blasType = desc->blasType;
#if BLAS_AILALAINE
	if (blasType == BLASTYPE_AILALAINE) return BVH2_BLAS_ANY( desc, O, D, rD, tmax );
#endif
#if BLAS_CWBVH
	if (blasType == BLASTYPE_CWBVH) return CWBVH_BLAS_ANY( desc, O, D, rD, tmax );
#endif
#if BLAS_AMD_HW_BVH4
	if (blasType == BLASTYPE_AMD_HW_BVH4) return AMD4_BLAS_ANY( desc, O, D, rD, tmax );
#endif
#if BLAS_AMD_HW_CWBVH8
	if (blasType == BLASTYPE_AMD_HW_CWBVH8) return AMD8_BLAS_ANY( desc, O, D, rD, tmax );
#endif
#if BLAS_VOXELSET
	if (blasType == BLASTYPE_VOXELSET) return VOXELSET_BLAS( desc, O, D, tmax ).x < tmax;
#endif
#if BLAS_HAIR
	if (blasType == BLASTYPE_HAIR) return hair_blas( desc BLAS_HAIR_ARGS, O, D, tmax, true ).x < tmax;
#endif
#if BLAS_DISPLACED
	if (blasType == BLASTYPE_DISPLACED) return as_uint( displaced_blas( desc BLAS_DISPLACED_ARGS, O, D, tmax, true ).w ) != ~0u;
#endif
	return false; // unsupported layout: report a miss.
}

// ============================================================================
//
//        T R A V E R S E _ T L A S
//
// ============================================================================

// The TLAS is expected to be in BVH_GPU format: a 2-wide BVH in the layout
// proposed by Aila & Laine, chosen for its balance between efficient
// construction - it is rebuilt whenever an instance moves - and traversal.

// Rays first walk on to their next instance, then all enter their BLASses: on a
// GPU, rays in a group wait for each other, so it pays to start together.
#define TLAS_DONE 0xffffffffu // no node left: ends the walk

#if defined TINYBVH_SHARED_WALK && defined ISNVIDIA
#define TLAS_SHARED
// The rays that run together, one bit for each; and those of them for which x is true.
inline uint RunningRays() { uint m; asm volatile ( "activemask.b32 %0;" : "=r"(m) ); return m; }
inline uint Vote( const bool x, const uint rays )
{
	uint m;
	const uint i = x;
	asm volatile ( "{ .reg .pred p; setp.ne.s32 p, %1, 0; vote.sync.ballot.b32 %0, p, %2; }" : "=r"(m) : "r"(i), "r"(rays) );
	return m;
}
#endif

BLAS_INLINE float4 traverse_tlas(
	const global struct BVHNode* tlasNodes,
	const global struct Instance* instances, const global struct BLASDesc* blasDesc,
	BLAS_POOL_PARAMS, const float3 O, const float3 D, const float3 rayRD,
	const uint rayMask, const float tmax BLAS_STACK_PARAM TLAS_RECORD_PARAM TLAS_FILTER_PARAM )
{
	float4 hit = (float4)(tmax, 0, 0, 0);
	// safety net
	if (isnan( O.x + O.y + O.z + D.x + D.y + D.z )) return hit;
	// traverse the TLAS
	uint nodeIdx = 0, stack[STACK_SIZE], stackPtr = 0;
#ifdef TLAS_SHARED
	const uint rays = RunningRays();
#endif
	while (1)
	{
		if (nodeIdx & 0x80000000)
		{
			// leaf node: intersect the instances it holds
			const uint instCount = (nodeIdx >> 24) & 127;
			uint firstInst = nodeIdx & 0xffffff;
			for (uint i = 0; i < instCount; i++)
			{
				const global struct Instance* inst = instances + firstInst + i;
				const uint4 meta = vload4( 3, (const global uint*)inst ); // blasIdx, mask, instIdx in one load
				if (!(rayMask & meta.y)) continue;
				const uint instIdx = meta.z;
				const global struct BLASDesc* desc = blasDesc + meta.x;
				const float4 m0 = inst->inv0, m1 = inst->inv1, m2 = inst->inv2;
				const float3 Oblas = TransformPoint( O, m0, m1, m2 );
				const float3 Dblas = TransformVector( D, m0, m1, m2 );
				const float3 rDblas = BLAS_RCP( Dblas );
				const float4 blasHit = IntersectBLAS( desc, BLAS_POOL_ARGS,
					Oblas, Dblas, rDblas, hit.x BLAS_STACK_ARG TLAS_BLAS_FILTER_ARGS );
				if (blasHit.x < hit.x)
				{
					hit = blasHit;
				#ifdef TINYBVH_TLAS_RECORD
					*hitRecord = firstInst + i;
				#else
					hit.w = as_float( (as_uint( hit.w ) & PRIM_IDX_MASK) + (instIdx << INST_IDX_SHFT) );
				#endif
				}
			}
			if (stackPtr == 0) break; else nodeIdx = stack[--stackPtr];
		}
		const float3 rD = TLAS_FINITE( rayRD ), rO = O * -rD; // here, not before the loop: the BLASses need the registers
		while (!(nodeIdx & 0x80000000)) // interior nodes, up to the next leaf
		{
		const float4 lmin = tlasNodes[nodeIdx].lmin, lmax = tlasNodes[nodeIdx].lmax;
		const float4 rmin = tlasNodes[nodeIdx].rmin, rmax = tlasNodes[nodeIdx].rmax;
		uint left = as_uint( lmin.w ), right = as_uint( lmax.w );
		// child AABB intersection tests
		const float3 t1a = fma( lmin.xyz, rD, rO ), t2a = fma( lmax.xyz, rD, rO );
		const float3 t1b = fma( rmin.xyz, rD, rO ), t2b = fma( rmax.xyz, rD, rO );
		const float3 minta = fmin( t1a, t2a ), maxta = fmax( t1a, t2a );
		const float3 mintb = fmin( t1b, t2b ), maxtb = fmax( t1b, t2b );
		const float tmina = fmax( fmax( fmax( minta.x, minta.y ), minta.z ), 0 );
		const float tminb = fmax( fmax( fmax( mintb.x, mintb.y ), mintb.z ), 0 );
		const float tmaxa = fmin( fmin( fmin( maxta.x, maxta.y ), maxta.z ), hit.x );
		const float tmaxb = fmin( fmin( fmin( maxtb.x, maxtb.y ), maxtb.z ), hit.x );
		float dist1 = tmina > tmaxa ? 1e30f : tmina;
		float dist2 = tminb > tmaxb ? 1e30f : tminb;
		#ifdef TLAS_SHARED
			// The rays decide together, and then all do the same. A ray that misses a leaf gets it with 0 instances.
			if (dist1 == 1e30f) left &= 0x80ffffff;
			if (dist2 == 1e30f) right &= 0x80ffffff;
			const uint hitL = Vote( dist1 < 1e30f, rays ), hitR = Vote( dist2 < 1e30f, rays ), rightFirst = Vote( dist2 < dist1, rays );
			dist1 = hitL ? 1 : 1e30f, dist2 = !hitR ? 1e30f : 2 * popcount( rightFirst ) > popcount( hitL | hitR ) ? 0 : 2;
		#endif
		// traverse nearest child first
		if (dist1 > dist2)
		{
			float h = dist1; dist1 = dist2; dist2 = h;
			uint t = left; left = right; right = t;
		}
			if (dist1 == 1e30f) { if (stackPtr == 0) { nodeIdx = TLAS_DONE; break; } else nodeIdx = stack[--stackPtr]; }
		else { nodeIdx = left; if (dist2 != 1e30f) stack[stackPtr++] = right; }
	}
		if (nodeIdx == TLAS_DONE) break;
	}
	return hit;
}

BLAS_INLINE bool isoccluded_tlas(
	const global struct BVHNode* tlasNodes,
	const global struct Instance* instances, const global struct BLASDesc* blasDesc,
	BLAS_POOL_PARAMS, const float3 O, const float3 D, const float3 rayRD,
	const uint rayMask, const float tmax BLAS_STACK_PARAM TLAS_FILTER_PARAM )
{
	// safety net
	if (isnan( O.x + O.y + O.z + D.x + D.y + D.z )) return true;
	// traverse the TLAS
	uint nodeIdx = 0, stack[STACK_SIZE], stackPtr = 0;
	while (1)
	{
		if (nodeIdx & 0x80000000)
		{
			// leaf node: test the instances it holds
			const uint instCount = (nodeIdx >> 24) & 127;
			uint firstInst = nodeIdx & 0xffffff;
			for (uint i = 0; i < instCount; i++)
			{
				const global struct Instance* inst = instances + firstInst + i;
				const uint4 meta = vload4( 3, (const global uint*)inst ); // blasIdx, mask, instIdx in one load
				if (!(rayMask & meta.y)) continue;
				const global struct BLASDesc* desc = blasDesc + meta.x;
				const float4 m0 = inst->inv0, m1 = inst->inv1, m2 = inst->inv2;
				const float3 Oblas = TransformPoint( O, m0, m1, m2 );
				const float3 Dblas = TransformVector( D, m0, m1, m2 );
				const float3 rDblas = BLAS_RCP_ANY( Dblas );
				if (IsOccludedBLAS( desc, BLAS_POOL_ARGS,
					Oblas, Dblas, rDblas, tmax BLAS_STACK_ARG TLAS_BLAS_FILTER_ARGS )) return true;
			}
			if (stackPtr == 0) break; else nodeIdx = stack[--stackPtr];
		}
		const float3 rD = TLAS_FINITE( rayRD ), rO = O * -rD; // here, not before the loop: the BLASses need the registers
		while (!(nodeIdx & 0x80000000)) // interior nodes, up to the next leaf
		{
		const float4 lmin = tlasNodes[nodeIdx].lmin, lmax = tlasNodes[nodeIdx].lmax;
		const float4 rmin = tlasNodes[nodeIdx].rmin, rmax = tlasNodes[nodeIdx].rmax;
		uint left = as_uint( lmin.w ), right = as_uint( lmax.w );
		// child AABB intersection tests
		const float3 t1a = fma( lmin.xyz, rD, rO ), t2a = fma( lmax.xyz, rD, rO );
		const float3 t1b = fma( rmin.xyz, rD, rO ), t2b = fma( rmax.xyz, rD, rO );
		const float3 minta = fmin( t1a, t2a ), maxta = fmax( t1a, t2a );
		const float3 mintb = fmin( t1b, t2b ), maxtb = fmax( t1b, t2b );
		const float tmina = fmax( fmax( fmax( minta.x, minta.y ), minta.z ), 0 );
		const float tminb = fmax( fmax( fmax( mintb.x, mintb.y ), mintb.z ), 0 );
		const float tmaxa = fmin( fmin( fmin( maxta.x, maxta.y ), maxta.z ), tmax );
		const float tmaxb = fmin( fmin( fmin( maxtb.x, maxtb.y ), maxtb.z ), tmax );
		const bool hitA = tmina <= tmaxa, hitB = tminb <= tmaxb;
		if (hitA && hitB)
		{
			uint nearChild = left, farChild = right;
			if (tminb < tmina) nearChild = right, farChild = left;
			stack[stackPtr++] = farChild, nodeIdx = nearChild;
		}
		else if (hitA) nodeIdx = left;
		else if (hitB) nodeIdx = right;
			else { if (stackPtr == 0) { nodeIdx = TLAS_DONE; break; } nodeIdx = stack[--stackPtr]; }
		}
		if (nodeIdx == TLAS_DONE) break;
	}
	return false;
}

#ifndef TINYBVH_FUNCTIONS_ONLY

// ============================================================================
//
//        K E R N E L S
//
// ============================================================================

#if BLAS_HW_STACK
__attribute__(( reqd_work_group_size( HW_BVH_WORKGROUP_SIZE, 1, 1 ) ))
#endif
void kernel batch_nearest_tlas(
	const global struct BVHNode* tlasNodes,
	const global struct Instance* instances, const global struct BLASDesc* blasDesc,
	BLAS_POOL_PARAMS, global struct Ray* rayData, const uint rayCount TLAS_FILTER_PARAM )
{
	const uint threadId = get_global_id( 0 );
	if (threadId >= rayCount) return;
#if BLAS_HW_STACK
	__local uint hwStack[HW_BVH_WORKGROUP_SIZE * HW_BVH_STACK_ENTRIES];
#elif defined BVH2_LOCAL_STACK
	BLAS_LOCAL_STACK_DECL
#endif
	const float4 O4 = rayData[threadId].O, D4 = rayData[threadId].D;
	const float3 rD = native_recip( D4.xyz );
	const float4 hit = traverse_tlas( tlasNodes, instances, blasDesc,
		BLAS_POOL_ARGS, O4.xyz, D4.xyz, rD, as_uint( O4.w ),
		rayData[threadId].hit.x BLAS_STACK_ARG TLAS_FILTER_ARG );
	rayData[threadId].hit = hit;
}

#if BLAS_HW_STACK
__attribute__(( reqd_work_group_size( HW_BVH_WORKGROUP_SIZE, 1, 1 ) ))
#endif
void kernel batch_any_tlas(
	const global struct BVHNode* tlasNodes,
	const global struct Instance* instances, const global struct BLASDesc* blasDesc,
	BLAS_POOL_PARAMS, global struct Ray* rayData, const uint rayCount TLAS_FILTER_PARAM )
{
	const uint threadId = get_global_id( 0 );
	if (threadId >= rayCount) return;
#if BLAS_HW_STACK
	__local uint hwStack[HW_BVH_WORKGROUP_SIZE * HW_BVH_STACK_ENTRIES];
#elif defined BVH2_LOCAL_STACK
	BLAS_LOCAL_STACK_DECL
#endif
	const float4 O4 = rayData[threadId].O, D4 = rayData[threadId].D;
	const float3 rD = native_recip( D4.xyz );
	float4 hit = (float4)(0, 0, 0, 0);
	if (isoccluded_tlas( tlasNodes, instances, blasDesc,
		BLAS_POOL_ARGS, O4.xyz, D4.xyz, rD, as_uint( O4.w ),
		rayData[threadId].hit.x BLAS_STACK_ARG TLAS_FILTER_ARG )) hit.w = as_float( 1u );
	rayData[threadId].hit = hit;
}

// Packed variants: 32-byte rays (O.xyz, tmax; D.xyz, ray mask as uint bits) in; 16-byte hits, or one occlusion
// word (1: occluded) for _any, out to a separate array. Faster than writing hits into 64-byte Rays.
#if BLAS_HW_STACK
__attribute__(( reqd_work_group_size( HW_BVH_WORKGROUP_SIZE, 1, 1 ) ))
#endif
void kernel batch_nearest_tlas_packed(
	const global struct BVHNode* tlasNodes,
	const global struct Instance* instances, const global struct BLASDesc* blasDesc,
	BLAS_POOL_PARAMS, const global float4* rays, global float4* hits, const uint rayCount TLAS_FILTER_PARAM )
{
	const uint threadId = get_global_id( 0 );
	if (threadId >= rayCount) return;
#if BLAS_HW_STACK
	__local uint hwStack[HW_BVH_WORKGROUP_SIZE * HW_BVH_STACK_ENTRIES];
#elif defined BVH2_LOCAL_STACK
	BLAS_LOCAL_STACK_DECL
#endif
	const float4 O4 = rays[threadId * 2], D4 = rays[threadId * 2 + 1];
	const float3 rD = native_recip( D4.xyz );
	hits[threadId] = traverse_tlas( tlasNodes, instances, blasDesc,
		BLAS_POOL_ARGS, O4.xyz, D4.xyz, rD, as_uint( D4.w ), O4.w BLAS_STACK_ARG TLAS_FILTER_ARG );
}

#if BLAS_HW_STACK
__attribute__(( reqd_work_group_size( HW_BVH_WORKGROUP_SIZE, 1, 1 ) ))
#endif
void kernel batch_any_tlas_packed(
	const global struct BVHNode* tlasNodes,
	const global struct Instance* instances, const global struct BLASDesc* blasDesc,
	BLAS_POOL_PARAMS, const global float4* rays, global uint* occluded, const uint rayCount TLAS_FILTER_PARAM )
{
	const uint threadId = get_global_id( 0 );
	if (threadId >= rayCount) return;
#if BLAS_HW_STACK
	__local uint hwStack[HW_BVH_WORKGROUP_SIZE * HW_BVH_STACK_ENTRIES];
#elif defined BVH2_LOCAL_STACK
	BLAS_LOCAL_STACK_DECL
#endif
	const float4 O4 = rays[threadId * 2], D4 = rays[threadId * 2 + 1];
	const float3 rD = native_recip( D4.xyz );
	occluded[threadId] = isoccluded_tlas( tlasNodes, instances, blasDesc,
		BLAS_POOL_ARGS, O4.xyz, D4.xyz, rD, as_uint( D4.w ), O4.w BLAS_STACK_ARG TLAS_FILTER_ARG ) ? 1 : 0;
}

#endif // batch kernels

#endif // TINYBVH_TLAS_CL
