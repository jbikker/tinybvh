// ============================================================================
//
//        T R A V E R S E _ V O X E L S E T
//
// ============================================================================

#ifndef TRAVERSE_VOXELSET_CL
#define TRAVERSE_VOXELSET_CL

#include "common.cl"

// Port of tinybvh::VoxelSet::Intersect: a 256^3 object in the unit cube, as an
// 8^3 bit mask over groups of 4^3 bricks, a 32^3 grid of brick indices (0: empty)
// and bricks of 8^3 32-bit voxels (0: empty), traced with a nested 3D DDA.
// Per VoxelSet, the grid pool holds 16 words of top grid bits, then the 32^3
// brick indices; the brick pool holds its bricks, from the unused brick 0 up.
#define VOX_DIM 256
#define VOX_BRICK 8
#define VOX_GRID 32
#define VOX_GROUP 4
#define VOX_TOP 8
#define VOX_TOPWORDS 16
#define VOX_SUPERMASK (28u + 28u * 32u + 28u * 1024u)

// Step, sign, nudge and the per-level tdelta are derived from D and rD where they are used,
// which keeps register use near that of the triangle layouts; tdelta at each level is |rD|
// times a power of two, as on the CPU.
#define VOX_STEPU( d ) (1u | (0u - (as_uint( d ) >> 31))) // 1 or ~0u
#define VOX_LSTEP( X, Y, Z, tm, scale, dim ) \
	if (tm.x < tm.y) { \
		if (tm.x < tm.z) { if ((X += VOX_STEPU( D.x )) >= dim) break; t = tm.x, tm.x += fabs( rD.x ) * (scale); } \
		else { if ((Z += VOX_STEPU( D.z )) >= dim) break; t = tm.z, tm.z += fabs( rD.z ) * (scale); } } \
	else { \
		if (tm.y < tm.z) { if ((Y += VOX_STEPU( D.y )) >= dim) break; t = tm.y, tm.y += fabs( rD.y ) * (scale); } \
		else { if ((Z += VOX_STEPU( D.z )) >= dim) break; t = tm.z, tm.z += fabs( rD.z ) * (scale); } }

// Returns (t, 0, 0, as_float( voxel )) for the first filled voxel before tmax, or
// (tmax, 0, 0, 0). Traversal is front to back, so this is also the any-hit query.
float4 traverse_voxelset( const global uint* grids, const global uint* bricks,
	const float3 O, const float3 D, const float tmax )
{
	const float3 rD = (float3)( safe_rcp( D.x ), safe_rcp( D.y ), safe_rcp( D.z ) ); // exact division instead of native_recip, to step like the CPU
	// VoxelSet::NudgeScale, in voxel units; the nudge is +-eps per axis, along D
	const float eps = 4.0f * VOX_DIM * 1.1920929e-7f * fmax( 1.0f, fmax( fabs( O.x ), fmax( fabs( O.y ), fabs( O.z ) ) ) );
	#define VOX_NUDGE copysign( (float3)(eps), D )
	#define VOX_DSIGN convert_float3( as_uint3( D ) >> 31 )
	float t = 0;
	if (!(O.x >= 0 && O.x <= 1 && O.y >= 0 && O.y <= 1 && O.z >= 0 && O.z <= 1))
	{
		const float3 t1 = -O * rD, t2 = (1 - O) * rD;
		const float3 tlo = fmin( t1, t2 ), thi = fmax( t1, t2 );
		const float tenter = fmax( fmax( tlo.x, tlo.y ), tlo.z );
		const float texit = fmin( fmin( thi.x, thi.y ), thi.z );
		if (texit < tenter || tenter > tmax || texit < 0) return (float4)(tmax, 0, 0, 0);
		t = tenter;
	}
	const float3 pos1 = (O + D * t) * (float)VOX_TOP + VOX_NUDGE * (1.0f / (VOX_BRICK * VOX_GROUP));
	const int3 cell1 = clamp( convert_int3_sat( pos1 ), 0, VOX_TOP - 1 );
	uint X1 = cell1.x, Y1 = cell1.y, Z1 = cell1.z;
	float3 tmax1 = ((ceil( pos1 ) - VOX_DSIGN) * (1.0f / VOX_TOP) - O) * rD;
	while (t < tmax)
	{
		const uint tidx = X1 + Y1 * VOX_TOP + Z1 * VOX_TOP * VOX_TOP;
		if (grids[tidx >> 5] & (1u << (tidx & 31)))
		{
			const float3 pos2 = (O + t * D) * (float)VOX_GRID + VOX_NUDGE * (1.0f / VOX_BRICK);
			const int3 base2 = (int3)((int)X1, (int)Y1, (int)Z1) * VOX_GROUP;
			const int3 cell2 = clamp( convert_int3_sat( pos2 ), base2, base2 + (VOX_GROUP - 1) );
			float3 tmax2 = ((ceil( pos2 ) - VOX_DSIGN) * (1.0f / VOX_GRID) - O) * rD;
			const uint gridBase = VOX_TOPWORDS + ((cell2.x + cell2.y * VOX_GRID + cell2.z * VOX_GRID * VOX_GRID) & VOX_SUPERMASK);
			uint X2 = cell2.x & (VOX_GROUP - 1), Y2 = cell2.y & (VOX_GROUP - 1), Z2 = cell2.z & (VOX_GROUP - 1);
			while (1)
			{
				const uint brickCell = grids[gridBase + X2 + Y2 * VOX_GRID + Z2 * VOX_GRID * VOX_GRID];
				if (brickCell)
				{
					const float3 pos3 = (O + t * D) * (float)VOX_DIM + VOX_NUDGE;
					const int3 base3 = ((int3)((int)(X2 + X1 * VOX_GROUP), (int)(Y2 + Y1 * VOX_GROUP), (int)(Z2 + Z1 * VOX_GROUP))) * VOX_BRICK;
					const int3 cell3 = clamp( convert_int3_sat( pos3 ) - base3, 0, VOX_BRICK - 1 );
					uint X3 = cell3.x, Y3 = cell3.y, Z3 = cell3.z;
					float3 tmax3 = ((ceil( pos3 ) - VOX_DSIGN) * (1.0f / VOX_DIM) - O) * rD;
					const uint brickBase = brickCell * (VOX_BRICK * VOX_BRICK * VOX_BRICK);
					while (1)
					{
						const uint v = bricks[brickBase + X3 + Y3 * VOX_BRICK + Z3 * VOX_BRICK * VOX_BRICK];
						if (v) return t < tmax ? (float4)(t, 0, 0, as_float( v )) : (float4)(tmax, 0, 0, 0);
						VOX_LSTEP( X3, Y3, Z3, tmax3, 1.0f / VOX_DIM, VOX_BRICK );
					}
				}
				VOX_LSTEP( X2, Y2, Z2, tmax2, 1.0f / VOX_GRID, VOX_GROUP );
			}
		}
		VOX_LSTEP( X1, Y1, Z1, tmax1, 1.0f / VOX_TOP, VOX_TOP );
	}
	#undef VOX_NUDGE
	#undef VOX_DSIGN
	return (float4)(tmax, 0, 0, 0);
}

#if !defined TINYBVH_FUNCTIONS_ONLY && !TINYBVH_TLAS

// Packed rays (O.xyz, tmax; D.xyz, unused), in the space of the VoxelSet. grids: 16 words of top grid bits, then the brick
// indices. Hits: (t, 0, 0, voxel); a miss leaves t at tmax and the voxel at 0. Any hit: 1 when occluded, 0 otherwise.
void kernel batch_voxelset_packed( const global uint* grids, const global uint* bricks, const global float4* rays, global float4* hits )
{
	const uint threadId = get_global_id( 0 );
	const float4 O = rays[threadId * 2], D = rays[threadId * 2 + 1];
	hits[threadId] = traverse_voxelset( grids, bricks, O.xyz, D.xyz, O.w );
}

void kernel batch_voxelset_any_packed( const global uint* grids, const global uint* bricks, const global float4* rays, global OCCLUDED_T* occluded )
{
	const uint threadId = get_global_id( 0 );
	const float4 O = rays[threadId * 2], D = rays[threadId * 2 + 1];
	occluded[threadId] = traverse_voxelset( grids, bricks, O.xyz, D.xyz, O.w ).x < O.w ? 1 : 0;
}

#endif // batch kernels

#if TINYBVH_TLAS

// The VoxelSet BLAS of a TLAS: a hit stores the voxel value instead of a primitive index (masked to PRIM_IDX_MASK, like
// tinybvh's CPU TLAS), and hit.y, hit.z are zero; the face follows from the hit point, as in VoxelSet::GetNormal.
#define BLAS_VOXEL_PARAMS , const global uint* vxGrids, const global uint* vxBricks
#define BLAS_VOXEL_ARGS , vxGrids, vxBricks
#define VOXELSET_BLAS( desc, O, D, tmax ) traverse_voxelset( vxGrids + desc->nodeOffset * 4, vxBricks + desc->primOffset * 4, O, D, tmax )

#endif // TINYBVH_TLAS

#endif // TRAVERSE_VOXELSET_CL
