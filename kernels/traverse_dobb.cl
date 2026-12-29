// ============================================================================
//
//        T R A V E R S E _ D O B B 
// 
// ============================================================================

#ifndef TRAVERSE_DOBB_CL
#define TRAVERSE_DOBB_CL

#include "common.cl"
#include "traverse_cwbvh.cl" // the CWBVH node decode

#define DOBB_STACK 24
#define DOBB_TRI_STRIDE 3
#define DOBB_AABB_ROTATION 255

#ifdef SIMD_AABBTEST
float4 traverse_dobb( global const float4* dobbNodes, global const float4* dobbTris, global const float* rotationValues, global const uchar* rotationIndices, const float4 O, const float4 D, const float4 rD, const float t )
#else
float4 traverse_dobb( global const float4* dobbNodes, global const float4* dobbTris, global const float* rotationValues, global const uchar* rotationIndices, const float3 O, const float3 D, const float3 rD, const float t )
#endif
{
	// prepare traversal
	uint stack[DOBB_STACK];
	uint hitAddr = 0, stackPtr = 0;
	float2 uv = (float2)(0);
	float tmax = t;
	uint2 ngroup = (uint2)(0, 0x80000000), tgroup = (uint2)(0);
	uint parentNode = 0;
	do
	{
		const unsigned imask = ngroup.y;
		const unsigned child_bit_index = __bfind( ngroup.y );
		const unsigned child_node_base_index = ngroup.x;
		ngroup.y &= ~(1 << child_bit_index);
		if (ngroup.y > 0x00FFFFFF && stackPtr < DOBB_STACK)
		{
			STACK_PUSH( (parentNode << 8) | (ngroup.y >> 24) );
		}
		{
			const unsigned slot_index = (child_bit_index - 24);
			const unsigned relative_index = __popc( imask & ~(0xFFFFFFFF << slot_index) );
			const unsigned nodeIndex = child_node_base_index + relative_index;
			const unsigned child_node_index = nodeIndex * 5;
#ifdef USE_VLOAD_VSTORE
			const global float* p = (const global float*)&dobbNodes[child_node_index + 0];
			float4 n0 = vload4( 0, p ), n1 = vload4( 1, p ), n2 = vload4( 2, p );
			float4 n3 = vload4( 3, p ), n4 = vload4( 4, p );
#else
			float4 n0 = dobbNodes[child_node_index + 0], n1 = dobbNodes[child_node_index + 1];
			float4 n2 = dobbNodes[child_node_index + 2], n3 = dobbNodes[child_node_index + 3];
			float4 n4 = dobbNodes[child_node_index + 4];
#endif
			// n0.w packs three 127-biased quantization exponents plus imask, so each
			// byte is already an IEEE-754 exponent field: (b << 23) is 2^e directly.
			const uint e4 = as_uint( n0.w );
			parentNode = nodeIndex;
			ngroup.x = as_uint( n1.x ) & 0x00FFFFFF, tgroup = (uint2)(as_uint( n1.y ), 0);
			float3 localO = O.xyz, localD = D.xyz, localRD = rD.xyz;
			const uint rotationIdx = as_uint( n1.x ) >> 24;
			if (rotationIdx != DOBB_AABB_ROTATION) 
			{
				global const uchar* matrixIndex = rotationIndices + rotationIdx * 9;
				const float m00 = rotationValues[matrixIndex[0]];
				const float m01 = rotationValues[matrixIndex[1]];
				const float m02 = rotationValues[matrixIndex[2]];
				const float m10 = rotationValues[matrixIndex[3]];
				const float m11 = rotationValues[matrixIndex[4]];
				const float m12 = rotationValues[matrixIndex[5]];
				const float m20 = rotationValues[matrixIndex[6]];
				const float m21 = rotationValues[matrixIndex[7]];
				const float m22 = rotationValues[matrixIndex[8]];
				localO = (float3)(m00 * O.x + m10 * O.y + m20 * O.z,
					m01 * O.x + m11 * O.y + m21 * O.z,
					m02 * O.x + m12 * O.y + m22 * O.z);
				localD = (float3)(m00 * D.x + m10 * D.y + m20 * D.z,
					m01 * D.x + m11 * D.y + m21 * D.z,
					m02 * D.x + m12 * D.y + m22 * D.z);
				localRD = safe_rcp3( localD );
			}
			const float3 localRDs = localRD * QUNPACK_SCALE;
			unsigned hitmask = 0;
#ifdef SIMD_AABBTEST
			const float4 idir4 = (float4)(as_float( (e4 & 255) << 23 ) * localRDs.x,
				as_float( ((e4 >> 8) & 255) << 23 ) * localRDs.y, as_float( ((e4 >> 16) & 255) << 23 ) * localRDs.z, 1);
			const float4 orig4 = (n0 - (float4)(localO, 1)) * (float4)(localRD, 1) - QUNPACK_BIAS * idir4;
#else
			const float idirx = as_float( (e4 & 255) << 23 ) * localRDs.x;
			const float idiry = as_float( ((e4 >> 8) & 255) << 23 ) * localRDs.y;
			const float idirz = as_float( ((e4 >> 16) & 255) << 23 ) * localRDs.z;
			const float origx = (n0.x - localO.x) * localRD.x - QUNPACK_BIAS * idirx;
			const float origy = (n0.y - localO.y) * localRD.y - QUNPACK_BIAS * idiry;
			const float origz = (n0.z - localO.z) * localRD.z - QUNPACK_BIAS * idirz;
#endif
			{	// first 4
				const unsigned meta4 = as_uint( n1.z );
				const unsigned bit_index4 = meta4 & 0x1F1F1F1F;
				const unsigned child_bits4 = (meta4 >> 5) & 0x07070707;
				const float4 lox4 = unpack_q8x4( as_uint( localRD.x < 0 ? n3.z : n2.x ) ), hix4 = unpack_q8x4( as_uint( localRD.x < 0 ? n2.x : n3.z ) );
				const float4 loy4 = unpack_q8x4( as_uint( localRD.y < 0 ? n4.x : n2.z ) ), hiy4 = unpack_q8x4( as_uint( localRD.y < 0 ? n2.z : n4.x ) );
				const float4 loz4 = unpack_q8x4( as_uint( localRD.z < 0 ? n4.z : n3.x ) ), hiz4 = unpack_q8x4( as_uint( localRD.z < 0 ? n3.x : n4.z ) );
				{
#ifdef SIMD_AABBTEST
					const float4 tminx4 = lox4 * idir4.xxxx + orig4.xxxx, tmaxx4 = hix4 * idir4.xxxx + orig4.xxxx;
					const float4 tminy4 = loy4 * idir4.yyyy + orig4.yyyy, tmaxy4 = hiy4 * idir4.yyyy + orig4.yyyy;
					const float4 tminz4 = loz4 * idir4.zzzz + orig4.zzzz, tmaxz4 = hiz4 * idir4.zzzz + orig4.zzzz;
					const float cmina = fmax( fmax( fmax( tminx4.x, tminy4.x ), tminz4.x ), 0 );
					const float cmaxa = fmin( fmin( fmin( tmaxx4.x, tmaxy4.x ), tmaxz4.x ), tmax );
					const float cminb = fmax( fmax( fmax( tminx4.y, tminy4.y ), tminz4.y ), 0 );
					const float cmaxb = fmin( fmin( fmin( tmaxx4.y, tmaxy4.y ), tmaxz4.y ), tmax );
					if (cmina <= cmaxa) UPDATE_HITMASK;
					if (cminb <= cmaxb) UPDATE_HITMASK1;
					const float cminc = fmax( fmax( fmax( tminx4.z, tminy4.z ), tminz4.z ), 0 );
					const float cmaxc = fmin( fmin( fmin( tmaxx4.z, tmaxy4.z ), tmaxz4.z ), tmax );
					const float cmind = fmax( fmax( fmax( tminx4.w, tminy4.w ), tminz4.w ), 0 );
					const float cmaxd = fmin( fmin( fmin( tmaxx4.w, tmaxy4.w ), tmaxz4.w ), tmax );
					if (cminc <= cmaxc) UPDATE_HITMASK2;
					if (cmind <= cmaxd) UPDATE_HITMASK3;
#else
					float tminx0 = _native_fma( lox4.x, idirx, origx ), tminx1 = _native_fma( lox4.y, idirx, origx );
					float tminy0 = _native_fma( loy4.x, idiry, origy ), tminy1 = _native_fma( loy4.y, idiry, origy );
					float tminz0 = _native_fma( loz4.x, idirz, origz ), tminz1 = _native_fma( loz4.y, idirz, origz );
					float tmaxx0 = _native_fma( hix4.x, idirx, origx ), tmaxx1 = _native_fma( hix4.y, idirx, origx );
					float tmaxy0 = _native_fma( hiy4.x, idiry, origy ), tmaxy1 = _native_fma( hiy4.y, idiry, origy );
					float tmaxz0 = _native_fma( hiz4.x, idirz, origz ), tmaxz1 = _native_fma( hiz4.y, idirz, origz );
					n0.x = fmax( fmax_fmax( tminx0, tminy0, tminz0 ), 0 );
					n0.y = fmin( fmin_fmin( tmaxx0, tmaxy0, tmaxz0 ), tmax );
					n1.x = fmax( fmax_fmax( tminx1, tminy1, tminz1 ), 0 );
					n1.y = fmin( fmin_fmin( tmaxx1, tmaxy1, tmaxz1 ), tmax );
					if (n0.x <= n0.y) UPDATE_HITMASK;
					if (n1.x <= n1.y) UPDATE_HITMASK1;
					tminx0 = _native_fma( lox4.z, idirx, origx ), tminx1 = _native_fma( lox4.w, idirx, origx );
					tminy0 = _native_fma( loy4.z, idiry, origy ), tminy1 = _native_fma( loy4.w, idiry, origy );
					tminz0 = _native_fma( loz4.z, idirz, origz ), tminz1 = _native_fma( loz4.w, idirz, origz );
					tmaxx0 = _native_fma( hix4.z, idirx, origx ), tmaxx1 = _native_fma( hix4.w, idirx, origx );
					tmaxy0 = _native_fma( hiy4.z, idiry, origy ), tmaxy1 = _native_fma( hiy4.w, idiry, origy );
					tmaxz0 = _native_fma( hiz4.z, idirz, origz ), tmaxz1 = _native_fma( hiz4.w, idirz, origz );
					n0.x = fmax( fmax_fmax( tminx0, tminy0, tminz0 ), 0 );
					n0.y = fmin( fmin_fmin( tmaxx0, tmaxy0, tmaxz0 ), tmax );
					n1.x = fmax( fmax_fmax( tminx1, tminy1, tminz1 ), 0 );
					n1.y = fmin( fmin_fmin( tmaxx1, tmaxy1, tmaxz1 ), tmax );
					if (n0.x <= n0.y) UPDATE_HITMASK2;
					if (n1.x <= n1.y) UPDATE_HITMASK3;
#endif
				}
			}
			{	// second 4
				const unsigned meta4 = as_uint( n1.w );
				const unsigned bit_index4 = meta4 & 0x1F1F1F1F;
				const unsigned child_bits4 = (meta4 >> 5) & 0x07070707;
				const float4 lox4 = unpack_q8x4( as_uint( localRD.x < 0 ? n3.w : n2.y ) ), hix4 = unpack_q8x4( as_uint( localRD.x < 0 ? n2.y : n3.w ) );
				const float4 loy4 = unpack_q8x4( as_uint( localRD.y < 0 ? n4.y : n2.w ) ), hiy4 = unpack_q8x4( as_uint( localRD.y < 0 ? n2.w : n4.y ) );
				const float4 loz4 = unpack_q8x4( as_uint( localRD.z < 0 ? n4.w : n3.y ) ), hiz4 = unpack_q8x4( as_uint( localRD.z < 0 ? n3.y : n4.w ) );
				{
#ifdef SIMD_AABBTEST
					const float4 tminx4 = lox4 * idir4.xxxx + orig4.xxxx, tmaxx4 = hix4 * idir4.xxxx + orig4.xxxx;
					const float4 tminy4 = loy4 * idir4.yyyy + orig4.yyyy, tmaxy4 = hiy4 * idir4.yyyy + orig4.yyyy;
					const float4 tminz4 = loz4 * idir4.zzzz + orig4.zzzz, tmaxz4 = hiz4 * idir4.zzzz + orig4.zzzz;
					const float cmina = fmax( fmax( fmax( tminx4.x, tminy4.x ), tminz4.x ), 0 );
					const float cmaxa = fmin( fmin( fmin( tmaxx4.x, tmaxy4.x ), tmaxz4.x ), tmax );
					const float cminb = fmax( fmax( fmax( tminx4.y, tminy4.y ), tminz4.y ), 0 );
					const float cmaxb = fmin( fmin( fmin( tmaxx4.y, tmaxy4.y ), tmaxz4.y ), tmax );
					if (cmina <= cmaxa) UPDATE_HITMASK0;
					if (cminb <= cmaxb) UPDATE_HITMASK1;
					const float cminc = fmax( fmax( fmax( tminx4.z, tminy4.z ), tminz4.z ), 0 );
					const float cmaxc = fmin( fmin( fmin( tmaxx4.z, tmaxy4.z ), tmaxz4.z ), tmax );
					const float cmind = fmax( fmax( fmax( tminx4.w, tminy4.w ), tminz4.w ), 0 );
					const float cmaxd = fmin( fmin( fmin( tmaxx4.w, tmaxy4.w ), tmaxz4.w ), tmax );
					if (cminc <= cmaxc) UPDATE_HITMASK2;
					if (cmind <= cmaxd) UPDATE_HITMASK3;
#else
					float tminx0 = _native_fma( lox4.x, idirx, origx ), tminx1 = _native_fma( lox4.y, idirx, origx );
					float tminy0 = _native_fma( loy4.x, idiry, origy ), tminy1 = _native_fma( loy4.y, idiry, origy );
					float tminz0 = _native_fma( loz4.x, idirz, origz ), tminz1 = _native_fma( loz4.y, idirz, origz );
					float tmaxx0 = _native_fma( hix4.x, idirx, origx ), tmaxx1 = _native_fma( hix4.y, idirx, origx );
					float tmaxy0 = _native_fma( hiy4.x, idiry, origy ), tmaxy1 = _native_fma( hiy4.y, idiry, origy );
					float tmaxz0 = _native_fma( hiz4.x, idirz, origz ), tmaxz1 = _native_fma( hiz4.y, idirz, origz );
					n0.x = fmax( fmax_fmax( tminx0, tminy0, tminz0 ), 0 );
					n0.y = fmin( fmin_fmin( tmaxx0, tmaxy0, tmaxz0 ), tmax );
					n1.x = fmax( fmax_fmax( tminx1, tminy1, tminz1 ), 0 );
					n1.y = fmin( fmin_fmin( tmaxx1, tmaxy1, tmaxz1 ), tmax );
					if (n0.x <= n0.y) UPDATE_HITMASK0;
					if (n1.x <= n1.y) UPDATE_HITMASK1;
					tminx0 = _native_fma( lox4.z, idirx, origx ), tminx1 = _native_fma( lox4.w, idirx, origx );
					tminy0 = _native_fma( loy4.z, idiry, origy ), tminy1 = _native_fma( loy4.w, idiry, origy );
					tminz0 = _native_fma( loz4.z, idirz, origz ), tminz1 = _native_fma( loz4.w, idirz, origz );
					tmaxx0 = _native_fma( hix4.z, idirx, origx ), tmaxx1 = _native_fma( hix4.w, idirx, origx );
					tmaxy0 = _native_fma( hiy4.z, idiry, origy ), tmaxy1 = _native_fma( hiy4.w, idiry, origy );
					tmaxz0 = _native_fma( hiz4.z, idirz, origz ), tmaxz1 = _native_fma( hiz4.w, idirz, origz );
					n0.x = fmax( fmax_fmax( tminx0, tminy0, tminz0 ), 0 );
					n0.y = fmin( fmin_fmin( tmaxx0, tmaxy0, tmaxz0 ), tmax );
					n1.x = fmax( fmax_fmax( tminx1, tminy1, tminz1 ), 0 );
					n1.y = fmin( fmin_fmin( tmaxx1, tmaxy1, tmaxz1 ), tmax );
					if (n0.x <= n0.y) UPDATE_HITMASK2;
					if (n1.x <= n1.y) UPDATE_HITMASK3;
#endif
				}
			}
			ngroup.y = (hitmask & 0xFF000000) | (e4 >> 24), tgroup.y = hitmask & 0x00FFFFFF;
		}
		// process the triangles referenced by the current triangle group
		while (tgroup.y != 0)
		{
			const unsigned triangleIndex = __bfind( tgroup.y );
			const unsigned triAddr = (tgroup.x + triangleIndex) * DOBB_TRI_STRIDE;
			tgroup.y -= 1 << triangleIndex;
			// Moeller-Trumbore, iquilezles.org version. Tris are stored as 3x16 bytes:
			// two edges plus vertex 0, whose w holds the original primitive index.
			const float3 e1 = dobbTris[triAddr].xyz;
			const float3 e2 = dobbTris[triAddr + 1].xyz;
			const float4 v0 = dobbTris[triAddr + 2];
			const float3 r = cross( D.xyz, e1 );
			const float a = dot( e2, r );
			const float f = 1 / a;
			const float3 s = O.xyz - v0.xyz;
			const float u = f * dot( s, r );
			const float3 q = cross( s, e2 );
			const float v = f * dot( D.xyz, q );
			if (!(u >= 0 && v >= 0 && u + v <= 1)) continue;
			const float d = f * dot( e1, q );
			if (!(d > 0 && d < tmax)) continue;
			uv = (float2)(u, v), tmax = d;
			hitAddr = as_uint( v0.w );
		}
		if (ngroup.y <= 0x00FFFFFF)
		{
			if (stackPtr == 0) break;
			// unpack: the node index gives back both missing fields
			uint entry; STACK_POP( entry );
			parentNode = entry >> 8;
			const uint parentAddr = parentNode * 5;
			ngroup.x = as_uint( dobbNodes[parentAddr + 1].x ) & 0x00FFFFFF;
			ngroup.y = ((entry & 255) << 24) | (as_uint( dobbNodes[parentAddr].w ) >> 24);
		}
	} while (true);
	return (float4)(tmax, uv.x, uv.y, as_float( hitAddr ));
}

#ifdef SIMD_AABBTEST
bool isoccluded_dobb( global const float4* dobbNodes, global const float4* dobbTris, global const float* rotationValues, global const uchar* rotationIndices, const float4 O, const float4 D, const float4 rD, const float t )
#else
bool isoccluded_dobb( global const float4* dobbNodes, global const float4* dobbTris, global const float* rotationValues, global const uchar* rotationIndices, const float3 O, const float3 D, const float3 rD, const float t )
#endif
{
	// prepare traversal
	uint stack[DOBB_STACK];
	uint stackPtr = 0;
	const float tmax = t;
	uint2 ngroup = (uint2)(0, 0x80000000), tgroup = (uint2)(0);
	uint parentNode = 0;
	do
	{
		const unsigned imask = ngroup.y;
		const unsigned child_bit_index = __bfind( ngroup.y );
		const unsigned child_node_base_index = ngroup.x;
		ngroup.y &= ~(1 << child_bit_index);
		if (ngroup.y > 0x00FFFFFF && stackPtr < DOBB_STACK)
		{
			STACK_PUSH( (parentNode << 8) | (ngroup.y >> 24) );
		}
		{
			const unsigned slot_index = (child_bit_index - 24);
			const unsigned relative_index = __popc( imask & ~(0xFFFFFFFF << slot_index) );
			const unsigned nodeIndex = child_node_base_index + relative_index;
			const unsigned child_node_index = nodeIndex * 5;
#ifdef USE_VLOAD_VSTORE
			const global float* p = (const global float*)&dobbNodes[child_node_index + 0];
			float4 n0 = vload4( 0, p ), n1 = vload4( 1, p ), n2 = vload4( 2, p );
			float4 n3 = vload4( 3, p ), n4 = vload4( 4, p );
#else
			float4 n0 = dobbNodes[child_node_index + 0], n1 = dobbNodes[child_node_index + 1];
			float4 n2 = dobbNodes[child_node_index + 2], n3 = dobbNodes[child_node_index + 3];
			float4 n4 = dobbNodes[child_node_index + 4];
#endif
			// n0.w packs three 127-biased quantization exponents plus imask, so each
			// byte is already an IEEE-754 exponent field: (b << 23) is 2^e directly.
			const uint e4 = as_uint( n0.w );
			parentNode = nodeIndex;
			ngroup.x = as_uint( n1.x ) & 0x00FFFFFF, tgroup = (uint2)(as_uint( n1.y ), 0);
			float3 localO = O.xyz, localD = D.xyz, localRD = rD.xyz;
			const uint rotationIdx = as_uint( n1.x ) >> 24;
			if (rotationIdx != DOBB_AABB_ROTATION) 
			{
				global const uchar* matrixIndex = rotationIndices + rotationIdx * 9;
				const float m00 = rotationValues[matrixIndex[0]];
				const float m01 = rotationValues[matrixIndex[1]];
				const float m02 = rotationValues[matrixIndex[2]];
				const float m10 = rotationValues[matrixIndex[3]];
				const float m11 = rotationValues[matrixIndex[4]];
				const float m12 = rotationValues[matrixIndex[5]];
				const float m20 = rotationValues[matrixIndex[6]];
				const float m21 = rotationValues[matrixIndex[7]];
				const float m22 = rotationValues[matrixIndex[8]];
				localO = (float3)(m00 * O.x + m10 * O.y + m20 * O.z,
					m01 * O.x + m11 * O.y + m21 * O.z,
					m02 * O.x + m12 * O.y + m22 * O.z);
				localD = (float3)(m00 * D.x + m10 * D.y + m20 * D.z,
					m01 * D.x + m11 * D.y + m21 * D.z,
					m02 * D.x + m12 * D.y + m22 * D.z);
				localRD = safe_rcp3( localD );
			}
			const float3 localRDs = localRD * QUNPACK_SCALE;
			unsigned hitmask = 0;
#ifdef SIMD_AABBTEST
			const float4 idir4 = (float4)(
				as_float( (e4 & 255) << 23 ) * localRDs.x,
				as_float( ((e4 >> 8) & 255) << 23 ) * localRDs.y,
				as_float( ((e4 >> 16) & 255) << 23 ) * localRDs.z, 1
				);
			const float4 orig4 = (n0 - (float4)(localO, 1)) * (float4)(localRD, 1) - QUNPACK_BIAS * idir4;
#else
			const float idirx = as_float( (e4 & 255) << 23 ) * localRDs.x;
			const float idiry = as_float( ((e4 >> 8) & 255) << 23 ) * localRDs.y;
			const float idirz = as_float( ((e4 >> 16) & 255) << 23 ) * localRDs.z;
			const float origx = (n0.x - localO.x) * localRD.x - QUNPACK_BIAS * idirx;
			const float origy = (n0.y - localO.y) * localRD.y - QUNPACK_BIAS * idiry;
			const float origz = (n0.z - localO.z) * localRD.z - QUNPACK_BIAS * idirz;
#endif
			{	// first 4
				const unsigned meta4 = as_uint( n1.z );
				const unsigned bit_index4 = meta4 & 0x1F1F1F1F;
				const unsigned child_bits4 = (meta4 >> 5) & 0x07070707;
				const float4 lox4 = unpack_q8x4( as_uint( localRD.x < 0 ? n3.z : n2.x ) ), hix4 = unpack_q8x4( as_uint( localRD.x < 0 ? n2.x : n3.z ) );
				const float4 loy4 = unpack_q8x4( as_uint( localRD.y < 0 ? n4.x : n2.z ) ), hiy4 = unpack_q8x4( as_uint( localRD.y < 0 ? n2.z : n4.x ) );
				const float4 loz4 = unpack_q8x4( as_uint( localRD.z < 0 ? n4.z : n3.x ) ), hiz4 = unpack_q8x4( as_uint( localRD.z < 0 ? n3.x : n4.z ) );
				{
#ifdef SIMD_AABBTEST
					const float4 tminx4 = lox4 * idir4.xxxx + orig4.xxxx, tmaxx4 = hix4 * idir4.xxxx + orig4.xxxx;
					const float4 tminy4 = loy4 * idir4.yyyy + orig4.yyyy, tmaxy4 = hiy4 * idir4.yyyy + orig4.yyyy;
					const float4 tminz4 = loz4 * idir4.zzzz + orig4.zzzz, tmaxz4 = hiz4 * idir4.zzzz + orig4.zzzz;
					const float cmina = fmax( fmax( fmax( tminx4.x, tminy4.x ), tminz4.x ), 0 );
					const float cmaxa = fmin( fmin( fmin( tmaxx4.x, tmaxy4.x ), tmaxz4.x ), tmax );
					const float cminb = fmax( fmax( fmax( tminx4.y, tminy4.y ), tminz4.y ), 0 );
					const float cmaxb = fmin( fmin( fmin( tmaxx4.y, tmaxy4.y ), tmaxz4.y ), tmax );
					if (cmina <= cmaxa) UPDATE_HITMASK;
					if (cminb <= cmaxb) UPDATE_HITMASK1;
					const float cminc = fmax( fmax( fmax( tminx4.z, tminy4.z ), tminz4.z ), 0 );
					const float cmaxc = fmin( fmin( fmin( tmaxx4.z, tmaxy4.z ), tmaxz4.z ), tmax );
					const float cmind = fmax( fmax( fmax( tminx4.w, tminy4.w ), tminz4.w ), 0 );
					const float cmaxd = fmin( fmin( fmin( tmaxx4.w, tmaxy4.w ), tmaxz4.w ), tmax );
					if (cminc <= cmaxc) UPDATE_HITMASK2;
					if (cmind <= cmaxd) UPDATE_HITMASK3;
#else
					float tminx0 = _native_fma( lox4.x, idirx, origx ), tminx1 = _native_fma( lox4.y, idirx, origx );
					float tminy0 = _native_fma( loy4.x, idiry, origy ), tminy1 = _native_fma( loy4.y, idiry, origy );
					float tminz0 = _native_fma( loz4.x, idirz, origz ), tminz1 = _native_fma( loz4.y, idirz, origz );
					float tmaxx0 = _native_fma( hix4.x, idirx, origx ), tmaxx1 = _native_fma( hix4.y, idirx, origx );
					float tmaxy0 = _native_fma( hiy4.x, idiry, origy ), tmaxy1 = _native_fma( hiy4.y, idiry, origy );
					float tmaxz0 = _native_fma( hiz4.x, idirz, origz ), tmaxz1 = _native_fma( hiz4.y, idirz, origz );
					n0.x = fmax( fmax_fmax( tminx0, tminy0, tminz0 ), 0 );
					n0.y = fmin( fmin_fmin( tmaxx0, tmaxy0, tmaxz0 ), tmax );
					n1.x = fmax( fmax_fmax( tminx1, tminy1, tminz1 ), 0 );
					n1.y = fmin( fmin_fmin( tmaxx1, tmaxy1, tmaxz1 ), tmax );
					if (n0.x <= n0.y) UPDATE_HITMASK;
					if (n1.x <= n1.y) UPDATE_HITMASK1;
					tminx0 = _native_fma( lox4.z, idirx, origx ), tminx1 = _native_fma( lox4.w, idirx, origx );
					tminy0 = _native_fma( loy4.z, idiry, origy ), tminy1 = _native_fma( loy4.w, idiry, origy );
					tminz0 = _native_fma( loz4.z, idirz, origz ), tminz1 = _native_fma( loz4.w, idirz, origz );
					tmaxx0 = _native_fma( hix4.z, idirx, origx ), tmaxx1 = _native_fma( hix4.w, idirx, origx );
					tmaxy0 = _native_fma( hiy4.z, idiry, origy ), tmaxy1 = _native_fma( hiy4.w, idiry, origy );
					tmaxz0 = _native_fma( hiz4.z, idirz, origz ), tmaxz1 = _native_fma( hiz4.w, idirz, origz );
					n0.x = fmax( fmax_fmax( tminx0, tminy0, tminz0 ), 0 );
					n0.y = fmin( fmin_fmin( tmaxx0, tmaxy0, tmaxz0 ), tmax );
					n1.x = fmax( fmax_fmax( tminx1, tminy1, tminz1 ), 0 );
					n1.y = fmin( fmin_fmin( tmaxx1, tmaxy1, tmaxz1 ), tmax );
					if (n0.x <= n0.y) UPDATE_HITMASK2;
					if (n1.x <= n1.y) UPDATE_HITMASK3;
#endif
				}
			}
			{	// second 4
				const unsigned meta4 = as_uint( n1.w );
				const unsigned bit_index4 = meta4 & 0x1F1F1F1F;
				const unsigned child_bits4 = (meta4 >> 5) & 0x07070707;
				const float4 lox4 = unpack_q8x4( as_uint( localRD.x < 0 ? n3.w : n2.y ) ), hix4 = unpack_q8x4( as_uint( localRD.x < 0 ? n2.y : n3.w ) );
				const float4 loy4 = unpack_q8x4( as_uint( localRD.y < 0 ? n4.y : n2.w ) ), hiy4 = unpack_q8x4( as_uint( localRD.y < 0 ? n2.w : n4.y ) );
				const float4 loz4 = unpack_q8x4( as_uint( localRD.z < 0 ? n4.w : n3.y ) ), hiz4 = unpack_q8x4( as_uint( localRD.z < 0 ? n3.y : n4.w ) );
				{
#ifdef SIMD_AABBTEST
					const float4 tminx4 = lox4 * idir4.xxxx + orig4.xxxx, tmaxx4 = hix4 * idir4.xxxx + orig4.xxxx;
					const float4 tminy4 = loy4 * idir4.yyyy + orig4.yyyy, tmaxy4 = hiy4 * idir4.yyyy + orig4.yyyy;
					const float4 tminz4 = loz4 * idir4.zzzz + orig4.zzzz, tmaxz4 = hiz4 * idir4.zzzz + orig4.zzzz;
					const float cmina = fmax( fmax( fmax( tminx4.x, tminy4.x ), tminz4.x ), 0 );
					const float cmaxa = fmin( fmin( fmin( tmaxx4.x, tmaxy4.x ), tmaxz4.x ), tmax );
					const float cminb = fmax( fmax( fmax( tminx4.y, tminy4.y ), tminz4.y ), 0 );
					const float cmaxb = fmin( fmin( fmin( tmaxx4.y, tmaxy4.y ), tmaxz4.y ), tmax );
					if (cmina <= cmaxa) UPDATE_HITMASK0;
					if (cminb <= cmaxb) UPDATE_HITMASK1;
					const float cminc = fmax( fmax( fmax( tminx4.z, tminy4.z ), tminz4.z ), 0 );
					const float cmaxc = fmin( fmin( fmin( tmaxx4.z, tmaxy4.z ), tmaxz4.z ), tmax );
					const float cmind = fmax( fmax( fmax( tminx4.w, tminy4.w ), tminz4.w ), 0 );
					const float cmaxd = fmin( fmin( fmin( tmaxx4.w, tmaxy4.w ), tmaxz4.w ), tmax );
					if (cminc <= cmaxc) UPDATE_HITMASK2;
					if (cmind <= cmaxd) UPDATE_HITMASK3;
#else
					float tminx0 = _native_fma( lox4.x, idirx, origx ), tminx1 = _native_fma( lox4.y, idirx, origx );
					float tminy0 = _native_fma( loy4.x, idiry, origy ), tminy1 = _native_fma( loy4.y, idiry, origy );
					float tminz0 = _native_fma( loz4.x, idirz, origz ), tminz1 = _native_fma( loz4.y, idirz, origz );
					float tmaxx0 = _native_fma( hix4.x, idirx, origx ), tmaxx1 = _native_fma( hix4.y, idirx, origx );
					float tmaxy0 = _native_fma( hiy4.x, idiry, origy ), tmaxy1 = _native_fma( hiy4.y, idiry, origy );
					float tmaxz0 = _native_fma( hiz4.x, idirz, origz ), tmaxz1 = _native_fma( hiz4.y, idirz, origz );
					n0.x = fmax( fmax_fmax( tminx0, tminy0, tminz0 ), 0 );
					n0.y = fmin( fmin_fmin( tmaxx0, tmaxy0, tmaxz0 ), tmax );
					n1.x = fmax( fmax_fmax( tminx1, tminy1, tminz1 ), 0 );
					n1.y = fmin( fmin_fmin( tmaxx1, tmaxy1, tmaxz1 ), tmax );
					if (n0.x <= n0.y) UPDATE_HITMASK0;
					if (n1.x <= n1.y) UPDATE_HITMASK1;
					tminx0 = _native_fma( lox4.z, idirx, origx ), tminx1 = _native_fma( lox4.w, idirx, origx );
					tminy0 = _native_fma( loy4.z, idiry, origy ), tminy1 = _native_fma( loy4.w, idiry, origy );
					tminz0 = _native_fma( loz4.z, idirz, origz ), tminz1 = _native_fma( loz4.w, idirz, origz );
					tmaxx0 = _native_fma( hix4.z, idirx, origx ), tmaxx1 = _native_fma( hix4.w, idirx, origx );
					tmaxy0 = _native_fma( hiy4.z, idiry, origy ), tmaxy1 = _native_fma( hiy4.w, idiry, origy );
					tmaxz0 = _native_fma( hiz4.z, idirz, origz ), tmaxz1 = _native_fma( hiz4.w, idirz, origz );
					n0.x = fmax( fmax_fmax( tminx0, tminy0, tminz0 ), 0 );
					n0.y = fmin( fmin_fmin( tmaxx0, tmaxy0, tmaxz0 ), tmax );
					n1.x = fmax( fmax_fmax( tminx1, tminy1, tminz1 ), 0 );
					n1.y = fmin( fmin_fmin( tmaxx1, tmaxy1, tmaxz1 ), tmax );
					if (n0.x <= n0.y) UPDATE_HITMASK2;
					if (n1.x <= n1.y) UPDATE_HITMASK3;
#endif
				}
			}
			ngroup.y = (hitmask & 0xFF000000) | (e4 >> 24), tgroup.y = hitmask & 0x00FFFFFF;
		}
		while (tgroup.y != 0)
		{
			const unsigned triangleIndex = __bfind( tgroup.y );
			const unsigned triAddr = (tgroup.x + triangleIndex) * DOBB_TRI_STRIDE;
			tgroup.y -= 1 << triangleIndex;
			// Moeller-Trumbore, iquilezles.org version. Tris are stored as 3x16 bytes:
			// two edges plus vertex 0, whose w holds the original primitive index.
			const float3 e1 = dobbTris[triAddr].xyz;
			const float3 e2 = dobbTris[triAddr + 1].xyz;
			const float3 v0 = dobbTris[triAddr + 2].xyz;
			const float3 r = cross( D.xyz, e1 );
			const float a = dot( e2, r );
			const float f = 1 / a;
			const float3 s = O.xyz - v0;
			const float u = f * dot( s, r );
			const float3 q = cross( s, e2 );
			const float v = f * dot( D.xyz, q );
			if (!(u >= 0 && v >= 0 && u + v <= 1)) continue;
			const float d = f * dot( e1, q );
			if (d > 0 && d < tmax) return true;
		}
		if (ngroup.y <= 0x00FFFFFF)
		{
			if (stackPtr == 0) break;
			// unpack: the node index gives back both missing fields
			uint entry; STACK_POP( entry );
			parentNode = entry >> 8;
			const uint parentAddr = parentNode * 5;
			ngroup.x = as_uint( dobbNodes[parentAddr + 1].x ) & 0x00FFFFFF;
			ngroup.y = ((entry & 255) << 24) | (as_uint( dobbNodes[parentAddr].w ) >> 24);
		}
	} while (true);
	return false; // no occlusion found.
}

#if !defined TINYBVH_FUNCTIONS_ONLY && !TINYBVH_TLAS

void kernel batch_dobb_packed( global const float4* dobbNodes, global const float4* dobbTris, global const float* rotationValues, global const uchar* rotationIndices, const global float4* rays, global float4* hits )
{
	const unsigned threadId = get_global_id( 0 );
	const float4 O = rays[threadId * 2], D = rays[threadId * 2 + 1];
	const float3 rD = safe_rcp3( D.xyz );
#ifdef SIMD_AABBTEST
	hits[threadId] = traverse_dobb( dobbNodes, dobbTris, rotationValues, rotationIndices, (float4)(O.xyz, 1), (float4)(D.xyz, 0), (float4)(rD, 1), O.w );
#else
	hits[threadId] = traverse_dobb( dobbNodes, dobbTris, rotationValues, rotationIndices, O.xyz, D.xyz, rD, O.w );
#endif
}

void kernel batch_dobb_any_packed( global const float4* dobbNodes, global const float4* dobbTris, global const float* rotationValues, global const uchar* rotationIndices, const global float4* rays, global uint* occluded )
{
	const unsigned threadId = get_global_id( 0 );
	const float4 O = rays[threadId * 2], D = rays[threadId * 2 + 1];
	const float3 rD = safe_rcp3( D.xyz );
#ifdef SIMD_AABBTEST
	occluded[threadId] = isoccluded_dobb( dobbNodes, dobbTris, rotationValues, rotationIndices, (float4)(O.xyz, 1), (float4)(D.xyz, 0), (float4)(rD, 1), O.w ) ? 1 : 0;
#else
	occluded[threadId] = isoccluded_dobb( dobbNodes, dobbTris, rotationValues, rotationIndices, O.xyz, D.xyz, rD, O.w ) ? 1 : 0;
#endif
}

#endif // batch kernels

#endif // TRAVERSE_DOBB_CL
