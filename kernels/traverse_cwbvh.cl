// ============================================================================
//
//        T R A V E R S E _ C W B V H
//
// ============================================================================

#ifndef TRAVERSE_CWBVH_CL
#define TRAVERSE_CWBVH_CL

#include "common.cl"
#include "traverse_filter.cl"

#define CWBVH_STACK 24

// CWBVH_TEX 1: read the nodes through an image1d_buffer_t view (tinyocl::Buffer::CWBVHNodes); faster on NVIDIA only.
// Programs that keep node pointers at program scope build with 0: an image cannot be one.
#if TINYBVH_TLAS // the BLAS pools are addressed with per-BLAS offsets, which an image view cannot take
#undef CWBVH_TEX
#define CWBVH_TEX 0
#endif
#ifndef CWBVH_TEX
#ifdef ISNVIDIA
#define CWBVH_TEX 1
#else
#define CWBVH_TEX 0
#endif
#endif
#if CWBVH_TEX
#define CWBVH_NODES_T read_only image1d_buffer_t
#define CWBVH_NODE( i ) as_float4( read_imageui( cwbvhNodes, (int)(i) ) )
#else
#define CWBVH_NODES_T global const float4*
#define CWBVH_NODE( i ) cwbvhNodes[i]
#endif

// CWBVH_NV_PRMT: one prmt per box byte into bits 8..15 of 1.0f, minus 1.0. Keeping the 1.0 as a bias loses grazing hits.
#ifndef CWBVH_NV_PRMT
#ifdef ISNVIDIA
#define CWBVH_NV_PRMT 1
#else
#define CWBVH_NV_PRMT 0
#endif
#endif
#if CWBVH_NV_PRMT && !defined( ISNVIDIA )
#error CWBVH_NV_PRMT needs NVIDIA (prmt in inline PTX)
#endif
// CWBVH_IFIF 2 (NVIDIA): triangle postponing (Ylitie et al.): a lane stacks its triangles when few lanes of its warp have
// any, and pops them later as a group without child nodes. 0: test them at once.
#ifndef CWBVH_IFIF
#ifdef ISNVIDIA
#define CWBVH_IFIF 2
#else
#define CWBVH_IFIF 0
#endif
#endif
#if CWBVH_IFIF == 2
inline uint cw_activemask() { uint m; asm volatile ( "activemask.b32 %0;" : "=r"(m) ); return m; }
#endif

// CWBVH_GSTACK 1: the stack holds whole node groups (base index and mask) instead of a parent index and mask, so a pop does
// not read the parent node.
#ifndef CWBVH_GSTACK
#if CWBVH_IFIF == 2 || defined( ISINTEL ) || defined( ISAMD )
#define CWBVH_GSTACK 1
#else
#define CWBVH_GSTACK 0
#endif
#endif
// CWBVH_SG_SIZE: required sub-group size; 0: the compiler's choice.
#ifndef CWBVH_SG_SIZE
#ifdef ISINTEL
#define CWBVH_SG_SIZE 16
#else
#define CWBVH_SG_SIZE 0
#endif
#endif
#if CWBVH_SG_SIZE
#define CWBVH_KERNEL_ATTR __attribute__((intel_reqd_sub_group_size( CWBVH_SG_SIZE )))
#else
#define CWBVH_KERNEL_ATTR
#endif
#if CWBVH_IFIF == 2 && !(CWBVH_GSTACK && defined( ISNVIDIA ))
#error CWBVH_IFIF 2 needs CWBVH_GSTACK 1 and NVIDIA
#endif
#if CWBVH_GSTACK
#define CWBVH_STACK_DECL uint2 stack[CWBVH_STACK];
#else
#define CWBVH_STACK_DECL uint stack[CWBVH_STACK];
#endif

inline uint __bfind( const uint v ) // index of the highest set bit; v must not be 0
{
#ifdef ISNVIDIA
	uint b;
	asm ("bfind.u32 %0, %1; " : "=r"(b) : "r"(v));
	return b;
#else
	return 31 ^ clz( v );
#endif
}

inline uint __popc( const uint v )
{
#ifdef ISNVIDIA
	int p;
	asm ("popc.b32 %0, %1; " : "=r"(p) : "r"(v));
	return p;
#else
	return popcount( v );
#endif
}

inline float _native_fma( const float a, const float b, const float c )
{
#ifdef ISNVIDIA
	float d;
	asm ("fma.rz.f32 %0, %1, %2, %3;" : "=f"(d) : "f"(a), "f"(b), "f"(c));
	return d;
#else
#ifdef FP_FAST_FMAF // https://registry.khronos.org/OpenCL/specs/3.0-unified/html/OpenCL_C.html
	return fma( a, b, c );
#else
	return a * b + c;
#endif
#endif
}

inline float fmin_fmin( const float a, const float b, const float c )
{
	return fmin( fmin( a, b ), c );
}

inline float fmax_fmax( const float a, const float b, const float c )
{
	return fmax( fmax( a, b ), c );
}

// CWBVH_SHARED_VERTS: BVH8_CWBVH::sharedVertices data: 8 bytes per triangle, then the node's unique vertices as float3s.
// The node's n1.y and the triangle address then count 4-byte words.
#if defined( CWBVH_SHARED_VERTS ) && defined( CWBVH_COMPRESSED_TRIS )
#error "CWBVH_SHARED_VERTS and CWBVH_COMPRESSED_TRIS do not combine"
#endif
#ifdef CWBVH_SHARED_VERTS
#define TRI_STRIDE 2
#elif defined( CWBVH_COMPRESSED_TRIS )
#define TRI_STRIDE 4 // must match the tiny_bvh.h build define
#else
#define TRI_STRIDE 3
#endif

#if defined( CWBVH_COMPRESSED_TRIS ) && defined( TINYBVH_CULLING )
#error "RAY_FLAG_CULL_BACK / RAY_FLAG_CULL_FRONT: CWBVH_COMPRESSED_TRIS triangles do not keep their facing"
#endif

#define STACK_POP(X) { X = stack[--stackPtr]; }
#define STACK_PUSH(X) { stack[stackPtr++] = X; }

#ifdef ISNVIDIA
#define UPDATE_HITMASK asm( "vshl.u32.u32.u32.wrap.add %0,%1.b0, %2.b0, %3;" : "=r"(hitmask) : "r"(child_bits4), "r"(bit_index4), "r"(hitmask) );
#define UPDATE_HITMASK0 asm( "vshl.u32.u32.u32.wrap.add %0,%1.b0, %2.b0, %3;" : "=r"(hitmask) : "r"(child_bits4), "r"(bit_index4), "r"(hitmask) );
#define UPDATE_HITMASK1 asm( "vshl.u32.u32.u32.wrap.add %0,%1.b1, %2.b1, %3;" : "=r"(hitmask) : "r"(child_bits4), "r"(bit_index4), "r"(hitmask) );
#define UPDATE_HITMASK2 asm( "vshl.u32.u32.u32.wrap.add %0,%1.b2, %2.b2, %3;" : "=r"(hitmask) : "r"(child_bits4), "r"(bit_index4), "r"(hitmask) );
#define UPDATE_HITMASK3 asm( "vshl.u32.u32.u32.wrap.add %0,%1.b3, %2.b3, %3;" : "=r"(hitmask) : "r"(child_bits4), "r"(bit_index4), "r"(hitmask) );
#else
#define UPDATE_HITMASK hitmask = (child_bits4 & 255) << (bit_index4 & 31)
#define UPDATE_HITMASK0 hitmask |= (child_bits4 & 255) << (bit_index4 & 31)
#define UPDATE_HITMASK1 hitmask |= ((child_bits4 >> 8) & 255) << ((bit_index4 >> 8) & 31);
#define UPDATE_HITMASK2 hitmask |= ((child_bits4 >> 16) & 255) << ((bit_index4 >> 16) & 31);
#define UPDATE_HITMASK3 hitmask |= (child_bits4 >> 24) << (bit_index4 >> 24);
#endif

#ifndef QUNPACK_BITTRICK
#ifdef ISAMD // converts a byte to float in one instruction
#define QUNPACK_BITTRICK 0
#else
#define QUNPACK_BITTRICK 1
#endif
#endif
#if CWBVH_NV_PRMT
#define QUNPACK_SCALE	32768.0f
#define QUNPACK_BIAS	0.0f
#elif QUNPACK_BITTRICK
#define QUNPACK_SCALE	256.0f
#define QUNPACK_BIAS	1.0f
#else
#define QUNPACK_SCALE	1.0f
#define QUNPACK_BIAS	0.0f
#endif

#if CWBVH_NV_PRMT
inline uint nv_prmt( const uint a, const uint b, const uint s )
{
	uint d;
	asm( "prmt.b32 %0, %1, %2, %3;" : "=r"(d) : "r"(a), "r"(b), "r"(s) );
	return d;
}
#endif

inline float4 unpack_q8x4( const uint w )
{
#if CWBVH_NV_PRMT
	// selector nibbles pick bytes of { w, 0x3F800000 } (0-3: w, 4-7: 1.0f): 0x76k4 is 0x3F, 0x80, byte k of w, 0x00
	return as_float4( (uint4)( nv_prmt( w, 0x3F800000u, 0x7604u ), nv_prmt( w, 0x3F800000u, 0x7614u ),
		nv_prmt( w, 0x3F800000u, 0x7624u ), nv_prmt( w, 0x3F800000u, 0x7634u ) ) ) - (float4)( 1.0f );
#elif QUNPACK_BITTRICK
	const uint m = 0x007F8000u, b = 0x3F800000u; // mantissa slot 22..15, exponent 0
	return as_float4( ((uint4)(w << 15, w << 7, w >> 1, w >> 9) & m) | b );
#else
	return convert_float4( (uint4)(w, w >> 8, w >> 16, w >> 24) & 255u );
#endif
}

// CWBVH_DIST: visit children in true distance order and drop stacked groups behind the hit (NVIDIA only).
#ifndef CWBVH_DIST
#if defined( ISNVIDIA ) && CWBVH_GSTACK && !defined( SIMD_AABBTEST )
#define CWBVH_DIST 1
#else
#define CWBVH_DIST 0
#endif
#endif
#if CWBVH_DIST
#if !defined( ISNVIDIA ) || !CWBVH_GSTACK || defined( SIMD_AABBTEST )
#error CWBVH_DIST needs NVIDIA, CWBVH_GSTACK 1 and no SIMD_AABBTEST
#endif
// two floats to half, toward zero; minimum and sum of two 16-bit pairs
inline uint cw_half2( const uint lo, const uint hi ) { uint r; asm( "cvt.rz.f16x2.f32 %0, %1, %2;" : "=r"(r) : "f"(as_float( hi )), "f"(as_float( lo )) ); return r; }
inline uint cw_min2( const uint a, const uint b ) { uint r; asm( "min.u16x2 %0, %1, %2;" : "=r"(r) : "r"(a), "r"(b) ); return r; }
inline uint cw_add2( const uint a, const uint b ) { uint r; asm( "add.u16x2 %0, %1, %2;" : "=r"(r) : "r"(a), "r"(b) ); return r; }
// the hit bits of child k of a half, 0 on a miss; an interior child's bit is one of the top 8
#define CW_HITBITS( n, k ) (n.x <= n.y ? ((child_bits4 >> (8 * k)) & 255) << ((bit_index4 >> (8 * k)) & 31) : 0)
// the keys of two children, a in the lower slot: 0x7C00 and up unless an interior child is hit
#define CW_KEY_T( n, bits ) (bits > 0x00FFFFFF ? as_uint( n.x ) : 0x7F800000u)
#define CW_KEYS( a, bitsa, b, bitsb, slots ) ((cw_half2( CW_KEY_T( a, bitsa ), CW_KEY_T( b, bitsb ) ) & 0x7FF87FF8u) | slots)
#define CW_HITKEY( t ) (cw_half2( as_uint( t ), 0 ) | 7)
#endif

#ifdef SIMD_AABBTEST
#define float3or4 float4
#define CW_VEC( v, w ) (float4)( v, w )
#else
#define float3or4 float3
#define CW_VEC( v, w ) v
#endif

// cwbvh kernel - based on CUDA code by AlanWBFT https://github.com/AlanIWBFT

float4 traverse_cwbvh( CWBVH_NODES_T cwbvhNodes, global const float4* cwbvhTris, const float3or4 O, const float3or4 D, const float3or4 rD, const float t TINYBVH_FILTER_PARAMS )
{
	// prepare traversal
	CWBVH_STACK_DECL
	uint hitAddr = 0, stackPtr = 0;
	float2 uv = (float2)(0);
	float tmax = t;
#if CWBVH_DIST
	uint4 keys = (uint4)(0); // per child: distance as a 16-bit half, slot in the low 3 bits; >= 0x7C00: skip
	uint slot = 0; // the next child; 8: ngroup is a postponed triangle group; 9: done
	const uint octinv4 = 0; // interior hit bits by slot: the keys give the order
	uint4 keyStack[CWBVH_STACK];
	uint hitKey = CW_HITKEY( tmax );
#else
	const uint octinv4 = (7 - ((D.x < 0 ? 4 : 0) | (D.y < 0 ? 2 : 0) | (D.z < 0 ? 1 : 0))) * 0x1010101;
#endif
	const float3or4 rDs = rD * QUNPACK_SCALE; // per-ray, hoisted out of the node loop.
#if CWBVH_DIST
	uint2 ngroup = (uint2)(0), tgroup = (uint2)(0);
#else
	uint2 ngroup = (uint2)(0, 0x80000000), tgroup = (uint2)(0);
#endif
	uint parentNode = 0;
	do
	{
	#if CWBVH_IFIF == 2
	#if CWBVH_DIST
		if (slot == 8) tgroup = ngroup, ngroup = (uint2)(0); // a postponed triangle group
	#else
		if (ngroup.y <= 0x00FFFFFF) tgroup = ngroup, ngroup = (uint2)(0); // a postponed triangle group
	#endif
		else
		{
	#endif
			const unsigned imask = ngroup.y;
		#if CWBVH_DIST
			const unsigned child_node_base_index = ngroup.x; // the child was picked and its group pushed at the end of the loop
		#else
			const unsigned child_bit_index = __bfind( ngroup.y );
			const unsigned child_node_base_index = ngroup.x;
			ngroup.y &= ~(1 << child_bit_index);
			if (ngroup.y > 0x00FFFFFF && stackPtr < CWBVH_STACK)
			{
			#if CWBVH_GSTACK
				STACK_PUSH( ngroup );
			#else
				STACK_PUSH( (parentNode << 8) | (ngroup.y >> 24) );
			#endif
			}
		#endif
			{
			#if CWBVH_DIST
				const unsigned slot_index = slot;
			#else
				const unsigned slot_index = (child_bit_index - 24) ^ (octinv4 & 255);
			#endif
				const unsigned relative_index = __popc( imask & ~(0xFFFFFFFF << slot_index) );
				const unsigned nodeIndex = child_node_base_index + relative_index;
				const unsigned child_node_index = nodeIndex * 5;
			#if defined( USE_VLOAD_VSTORE ) && !CWBVH_TEX
				const global float* p = (const global float*)&cwbvhNodes[child_node_index + 0];
				float4 n0 = vload4( 0, p ), n1 = vload4( 1, p ), n2 = vload4( 2, p );
				float4 n3 = vload4( 3, p ), n4 = vload4( 4, p );
			#else
				float4 n0 = CWBVH_NODE( child_node_index + 0 ), n1 = CWBVH_NODE( child_node_index + 1 );
				float4 n2 = CWBVH_NODE( child_node_index + 2 ), n3 = CWBVH_NODE( child_node_index + 3 );
				float4 n4 = CWBVH_NODE( child_node_index + 4 );
			#endif
				// n0.w: three quantization exponents, biased by 127 so that (byte << 23) is 2^e, and imask.
				const uint e4 = as_uint( n0.w );
				parentNode = nodeIndex;
				ngroup.x = as_uint( n1.x ), tgroup = (uint2)(as_uint( n1.y ), 0);
				unsigned hitmask = 0;
			#ifdef SIMD_AABBTEST
				const float4 idir4 = (float4)( as_float( (e4 & 255) << 23 ) * rDs.x,
					as_float( ((e4 >> 8) & 255) << 23 ) * rDs.y, as_float( ((e4 >> 16) & 255) << 23 ) * rDs.z, 1 );
				const float4 orig4 = (n0 - O) * rD - QUNPACK_BIAS * idir4;
			#else
				const float idirx = as_float( (e4 & 255) << 23 ) * rDs.x;
				const float idiry = as_float( ((e4 >> 8) & 255) << 23 ) * rDs.y;
				const float idirz = as_float( ((e4 >> 16) & 255) << 23 ) * rDs.z;
				const float origx = (n0.x - O.x) * rD.x - QUNPACK_BIAS * idirx;
				const float origy = (n0.y - O.y) * rD.y - QUNPACK_BIAS * idiry;
				const float origz = (n0.z - O.z) * rD.z - QUNPACK_BIAS * idirz;
			#endif
				{	// first 4
					const unsigned meta4 = as_uint( n1.z ), is_inner4 = (meta4 & (meta4 << 1)) & 0x10101010;
					// 0x10 to 0xFF in each marked byte; no carry into the neighbours
					const unsigned inner_mask4 = (is_inner4 << 4) - (is_inner4 >> 4);
					const unsigned bit_index4 = (meta4 ^ (octinv4 & inner_mask4)) & 0x1F1F1F1F;
					const unsigned child_bits4 = (meta4 >> 5) & 0x07070707;
					const float4 lox4 = unpack_q8x4( as_uint( rD.x < 0 ? n3.z : n2.x ) ), hix4 = unpack_q8x4( as_uint( rD.x < 0 ? n2.x : n3.z ) );
					const float4 loy4 = unpack_q8x4( as_uint( rD.y < 0 ? n4.x : n2.z ) ), hiy4 = unpack_q8x4( as_uint( rD.y < 0 ? n2.z : n4.x ) );
					const float4 loz4 = unpack_q8x4( as_uint( rD.z < 0 ? n4.z : n3.x ) ), hiz4 = unpack_q8x4( as_uint( rD.z < 0 ? n3.x : n4.z ) );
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
				#if CWBVH_DIST
					{
						const uint b0 = CW_HITBITS( n0, 0 ), b1 = CW_HITBITS( n1, 1 );
						hitmask |= b0 | b1, keys.x = CW_KEYS( n0, b0, n1, b1, 0x00010000u );
					}
				#else
					if (n0.x <= n0.y) UPDATE_HITMASK;
					if (n1.x <= n1.y) UPDATE_HITMASK1;
				#endif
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
				#if CWBVH_DIST
					{
						const uint b0 = CW_HITBITS( n0, 2 ), b1 = CW_HITBITS( n1, 3 );
						hitmask |= b0 | b1, keys.y = CW_KEYS( n0, b0, n1, b1, 0x00030002u );
					}
				#else
					if (n0.x <= n0.y) UPDATE_HITMASK2;
					if (n1.x <= n1.y) UPDATE_HITMASK3;
				#endif
				#endif
				}
				{	// second 4
					const unsigned meta4 = as_uint( n1.w ), is_inner4 = (meta4 & (meta4 << 1)) & 0x10101010;
					const unsigned inner_mask4 = (is_inner4 << 4) - (is_inner4 >> 4);
					const unsigned bit_index4 = (meta4 ^ (octinv4 & inner_mask4)) & 0x1F1F1F1F;
					const unsigned child_bits4 = (meta4 >> 5) & 0x07070707;
					const float4 lox4 = unpack_q8x4( as_uint( rD.x < 0 ? n3.w : n2.y ) ), hix4 = unpack_q8x4( as_uint( rD.x < 0 ? n2.y : n3.w ) );
					const float4 loy4 = unpack_q8x4( as_uint( rD.y < 0 ? n4.y : n2.w ) ), hiy4 = unpack_q8x4( as_uint( rD.y < 0 ? n2.w : n4.y ) );
					const float4 loz4 = unpack_q8x4( as_uint( rD.z < 0 ? n4.w : n3.y ) ), hiz4 = unpack_q8x4( as_uint( rD.z < 0 ? n3.y : n4.w ) );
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
				#if CWBVH_DIST
					{
						const uint b0 = CW_HITBITS( n0, 0 ), b1 = CW_HITBITS( n1, 1 );
						hitmask |= b0 | b1, keys.z = CW_KEYS( n0, b0, n1, b1, 0x00050004u );
					}
				#else
					if (n0.x <= n0.y) UPDATE_HITMASK0;
					if (n1.x <= n1.y) UPDATE_HITMASK1;
				#endif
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
				#if CWBVH_DIST
					{
						const uint b0 = CW_HITBITS( n0, 2 ), b1 = CW_HITBITS( n1, 3 );
						hitmask |= b0 | b1, keys.w = CW_KEYS( n0, b0, n1, b1, 0x00070006u );
					}
				#else
					if (n0.x <= n0.y) UPDATE_HITMASK2;
					if (n1.x <= n1.y) UPDATE_HITMASK3;
				#endif
				#endif
				}
				ngroup.y = (hitmask & 0xFF000000) | (e4 >> 24), tgroup.y = hitmask & 0x00FFFFFF;
			}
			// process the triangles referenced by the current triangle group
	#if CWBVH_IFIF == 2
		}
		const uint activeLanes = popcount( cw_activemask() );
	#endif
		while (tgroup.y != 0)
		{
		#if CWBVH_IFIF == 2
			const uint m_ = cw_activemask();
			// postpone when fewer than 10% of the lanes have triangles (Ylitie et al.: 20%)
			if (popcount( m_ ) * 10 < activeLanes && stackPtr < CWBVH_STACK) { STACK_PUSH( tgroup ); break; }
		#endif
			const unsigned triangleIndex = __bfind( tgroup.y );
			const unsigned triAddr = tgroup.x + triangleIndex * TRI_STRIDE;
			tgroup.y -= 1 << triangleIndex;
		#ifdef CWBVH_COMPRESSED_TRIS
			// Baldwin & Weber, "Fast Ray-Triangle Intersections by Coordinate Transformation", 2016.
			const float4 T2 = cwbvhTris[triAddr + 2];
			const float transS = T2.x * O.x + T2.y * O.y + T2.z * O.z + T2.w;
			const float transD = T2.x * D.x + T2.y * D.y + T2.z * D.z;
			const float s = -transS;
			if (!(s * transD > 0)) continue; // d <= 0, transD == 0, or NaN
			if (!(fabs( s ) < tmax * fabs( transD ))) continue; // d >= tmax, or NaN
			const float d = s / transD; // only for survivors
			const float4 T0 = cwbvhTris[triAddr + 0];
			const float4 T1 = cwbvhTris[triAddr + 1];
			const float3or4 I = O + d * D;
			const float u = T0.x * I.x + T0.y * I.y + T0.z * I.z + T0.w;
			const float v = T1.x * I.x + T1.y * I.y + T1.z * I.z + T1.w;
			if (!(u >= 0 && v >= 0 && u + v < 1 TINYBVH_AND_ACCEPT( O, D, as_uint( cwbvhTris[triAddr + 3].w ), d, u, v ))) continue;
			uv = (float2)(u, v), tmax = d;
		#if CWBVH_DIST
			hitKey = CW_HITKEY( d );
		#endif
			hitAddr = as_uint( cwbvhTris[triAddr + 3].w );
		#ifdef TINYBVH_FIRST_HIT
			break; // RAY_FLAG_FIRST_HIT: the first accepted hit ends the query
		#endif
		#else
			// Moeller-Trumbore, iquilezles.org version. Triangles: two edges, then vertex 0 with the primitive index in w.
		#ifdef CWBVH_SHARED_VERTS
			const uint2 cw_dsc = vload2( 0, (global const uint*)cwbvhTris + triAddr );
			global const float* cw_vl = (global const float*)cwbvhTris + tgroup.x + ((cw_dsc.y >> 21) & 31) * 2;
			const float3 cw_V0 = vload3( cw_dsc.y & 127, cw_vl );
			const float3 e1 = vload3( (cw_dsc.y >> 14) & 127, cw_vl ) - cw_V0;
			const float3 e2 = vload3( (cw_dsc.y >> 7) & 127, cw_vl ) - cw_V0;
			const float4 v0 = (float4)(cw_V0, as_float( cw_dsc.x ));
		#else
			const float3 e1 = cwbvhTris[triAddr].xyz;
			const float3 e2 = cwbvhTris[triAddr + 1].xyz;
			const float4 v0 = cwbvhTris[triAddr + 2];
		#endif
			const float3 r = cross( D.xyz, e1 );
			const float a = dot( e2, r );
			const float f = 1 / a;
			const float3 s = O.xyz - v0.xyz;
			const float u = f * dot( s, r );
			const float3 q = cross( s, e2 );
			const float v = f * dot( D.xyz, q );
			if (!(u >= 0 && v >= 0 && u + v <= 1 TINYBVH_AND_FACING( a ))) continue;
			const float d = f * dot( e1, q );
			if (!(d > 0 && d < tmax TINYBVH_AND_ACCEPT( O, D, as_uint( v0.w ), d, u, v ))) continue;
			uv = (float2)(u, v), tmax = d;
		#if CWBVH_DIST
			hitKey = CW_HITKEY( d );
		#endif
			hitAddr = as_uint( v0.w );
		#ifdef TINYBVH_FIRST_HIT
			break; // RAY_FLAG_FIRST_HIT: the first accepted hit ends the query
		#endif
		#endif
		}
	#ifdef TINYBVH_FIRST_HIT
		if (tmax < t) break; // an accepted hit shortened the ray
	#endif
	#if CWBVH_DIST
		{
			bool fresh = true; // the keys are this node's; a popped group's are on the stack
			while (true)
			{
				if (ngroup.y <= 0x00FFFFFF)
				{
					if (stackPtr == 0) { slot = 9; break; } // done
					ngroup = stack[--stackPtr], fresh = false;
				#if CWBVH_IFIF == 2
					slot = 8;
					if (ngroup.y <= 0x00FFFFFF) break;
				#endif
				}
				uint key;
				if (fresh)
				{
					const uint m = cw_min2( cw_min2( keys.x, keys.y ), cw_min2( keys.z, keys.w ) );
					key = cw_min2( m, m >> 16 ) & 0xFFFF;
				}
				else key = (ngroup.y >> 8) & 0xFFFF;
				if (key > hitKey) { ngroup.y = 0; continue; } // the nearest child left is behind the hit: so are the others
				slot = key & 7;
				ngroup.y &= 0xFF0000FFu ^ (0x1000000u << slot);
				if (ngroup.y > 0x00FFFFFF && stackPtr < CWBVH_STACK)
				{
					// keep all keys only while two or more children wait: more stack traffic costs more than it saves
					if (!fresh) keys = keyStack[stackPtr];
					else if ((ngroup.y & (ngroup.y - 0x1000000u)) > 0x00FFFFFF) keyStack[stackPtr] = keys;
					// the smallest key above this one: adding its complement wraps the visited keys to the top
					const uint back = (key ^ 0xFFFF) * 0x10001u;
					const uint m = cw_min2( cw_min2( cw_add2( keys.x, back ), cw_add2( keys.y, back ) ), cw_min2( cw_add2( keys.z, back ), cw_add2( keys.w, back ) ) );
					ngroup.y |= ((cw_min2( m, m >> 16 ) - back) & 0xFFFF) << 8; // the next child's key
					stack[stackPtr++] = ngroup;
				}
				break;
			}
		}
		if (slot == 9) break;
	#else
		if (ngroup.y <= 0x00FFFFFF)
		{
			if (stackPtr == 0) break;
			// unpack: the node index gives back both missing fields
		#if CWBVH_GSTACK
			STACK_POP( ngroup );
		#else
			uint entry; STACK_POP( entry );
			parentNode = entry >> 8;
			const uint parentAddr = parentNode * 5;
			ngroup.x = as_uint( CWBVH_NODE( parentAddr + 1 ).x );
			ngroup.y = ((entry & 255) << 24) | (as_uint( CWBVH_NODE( parentAddr ).w ) >> 24);
		#endif
		}
	#endif
	} while (true);
	return (float4)(tmax, uv.x, uv.y, as_float( hitAddr ));
}

bool isoccluded_cwbvh( CWBVH_NODES_T cwbvhNodes, global const float4* cwbvhTris, const float3or4 O, const float3or4 D, const float3or4 rD, const float t TINYBVH_FILTER_PARAMS )
{
	// prepare traversal
	CWBVH_STACK_DECL
	uint stackPtr = 0;
	const float tmax = t;
	const uint octinv4 = (7 - ((D.x < 0 ? 4 : 0) | (D.y < 0 ? 2 : 0) | (D.z < 0 ? 1 : 0))) * 0x1010101;
	const float3or4 rDs = rD * QUNPACK_SCALE; // per-ray, hoisted out of the node loop.
	uint2 ngroup = (uint2)(0, 0x80000000), tgroup = (uint2)(0);
	uint parentNode = 0;
	do
	{
		const unsigned imask = ngroup.y;
		const unsigned child_bit_index = __bfind( ngroup.y );
		const unsigned child_node_base_index = ngroup.x;
		ngroup.y &= ~(1 << child_bit_index);
		if (ngroup.y > 0x00FFFFFF && stackPtr < CWBVH_STACK)
		{
		#if CWBVH_GSTACK
			STACK_PUSH( ngroup );
		#else
			STACK_PUSH( (parentNode << 8) | (ngroup.y >> 24) );
		#endif
		}
		{
			const unsigned slot_index = (child_bit_index - 24) ^ (octinv4 & 255);
			const unsigned relative_index = __popc( imask & ~(0xFFFFFFFF << slot_index) );
			const unsigned nodeIndex = child_node_base_index + relative_index;
			const unsigned child_node_index = nodeIndex * 5;
		#if defined( USE_VLOAD_VSTORE ) && !CWBVH_TEX
			const global float* p = (const global float*)&cwbvhNodes[child_node_index + 0];
			float4 n0 = vload4( 0, p ), n1 = vload4( 1, p ), n2 = vload4( 2, p );
			float4 n3 = vload4( 3, p ), n4 = vload4( 4, p );
		#else
			float4 n0 = CWBVH_NODE( child_node_index + 0 ), n1 = CWBVH_NODE( child_node_index + 1 );
			float4 n2 = CWBVH_NODE( child_node_index + 2 ), n3 = CWBVH_NODE( child_node_index + 3 );
			float4 n4 = CWBVH_NODE( child_node_index + 4 );
		#endif
			// n0.w: three quantization exponents, biased by 127 so that (byte << 23) is 2^e, and imask.
			const uint e4 = as_uint( n0.w );
			parentNode = nodeIndex;
			ngroup.x = as_uint( n1.x ), tgroup = (uint2)(as_uint( n1.y ), 0);
			unsigned hitmask = 0;
		#ifdef SIMD_AABBTEST
			const float4 idir4 = (float4)(
				as_float( (e4 & 255) << 23 ) * rDs.x,
				as_float( ((e4 >> 8) & 255) << 23 ) * rDs.y,
				as_float( ((e4 >> 16) & 255) << 23 ) * rDs.z, 1
			);
			const float4 orig4 = (n0 - O) * rD - QUNPACK_BIAS * idir4;
		#else
			const float idirx = as_float( (e4 & 255) << 23 ) * rDs.x;
			const float idiry = as_float( ((e4 >> 8) & 255) << 23 ) * rDs.y;
			const float idirz = as_float( ((e4 >> 16) & 255) << 23 ) * rDs.z;
			const float origx = (n0.x - O.x) * rD.x - QUNPACK_BIAS * idirx;
			const float origy = (n0.y - O.y) * rD.y - QUNPACK_BIAS * idiry;
			const float origz = (n0.z - O.z) * rD.z - QUNPACK_BIAS * idirz;
		#endif
			{	// first 4
				const unsigned meta4 = as_uint( n1.z ), is_inner4 = (meta4 & (meta4 << 1)) & 0x10101010;
				const unsigned inner_mask4 = (is_inner4 << 4) - (is_inner4 >> 4);
				const unsigned bit_index4 = (meta4 ^ (octinv4 & inner_mask4)) & 0x1F1F1F1F;
				const unsigned child_bits4 = (meta4 >> 5) & 0x07070707;
				const float4 lox4 = unpack_q8x4( as_uint( rD.x < 0 ? n3.z : n2.x ) ), hix4 = unpack_q8x4( as_uint( rD.x < 0 ? n2.x : n3.z ) );
				const float4 loy4 = unpack_q8x4( as_uint( rD.y < 0 ? n4.x : n2.z ) ), hiy4 = unpack_q8x4( as_uint( rD.y < 0 ? n2.z : n4.x ) );
				const float4 loz4 = unpack_q8x4( as_uint( rD.z < 0 ? n4.z : n3.x ) ), hiz4 = unpack_q8x4( as_uint( rD.z < 0 ? n3.x : n4.z ) );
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
			{	// second 4
				const unsigned meta4 = as_uint( n1.w ), is_inner4 = (meta4 & (meta4 << 1)) & 0x10101010;
				const unsigned inner_mask4 = (is_inner4 << 4) - (is_inner4 >> 4);
				const unsigned bit_index4 = (meta4 ^ (octinv4 & inner_mask4)) & 0x1F1F1F1F;
				const unsigned child_bits4 = (meta4 >> 5) & 0x07070707;
				const float4 lox4 = unpack_q8x4( as_uint( rD.x < 0 ? n3.w : n2.y ) ), hix4 = unpack_q8x4( as_uint( rD.x < 0 ? n2.y : n3.w ) );
				const float4 loy4 = unpack_q8x4( as_uint( rD.y < 0 ? n4.y : n2.w ) ), hiy4 = unpack_q8x4( as_uint( rD.y < 0 ? n2.w : n4.y ) );
				const float4 loz4 = unpack_q8x4( as_uint( rD.z < 0 ? n4.w : n3.y ) ), hiz4 = unpack_q8x4( as_uint( rD.z < 0 ? n3.y : n4.w ) );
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
			ngroup.y = (hitmask & 0xFF000000) | (e4 >> 24), tgroup.y = hitmask & 0x00FFFFFF;
		}
		while (tgroup.y != 0)
		{
			const unsigned triangleIndex = __bfind( tgroup.y );
			const unsigned triAddr = tgroup.x + triangleIndex * TRI_STRIDE;
			tgroup.y -= 1 << triangleIndex;
		#ifdef CWBVH_COMPRESSED_TRIS
			// Baldwin & Weber, "Fast Ray-Triangle Intersections by Coordinate Transformation", 2016.
			const float4 T2 = cwbvhTris[triAddr + 2];
			const float transS = T2.x * O.x + T2.y * O.y + T2.z * O.z + T2.w;
			const float transD = T2.x * D.x + T2.y * D.y + T2.z * D.z;
			const float s = -transS;
			if (!(s * transD > 0)) continue; // d <= 0, transD == 0, or NaN
			if (!(fabs( s ) < tmax * fabs( transD ))) continue; // d >= tmax, or NaN
			const float d = s / transD; // only for survivors
			const float4 T0 = cwbvhTris[triAddr + 0];
			const float4 T1 = cwbvhTris[triAddr + 1];
			const float3or4 I = O + d * D;
			const float u = T0.x * I.x + T0.y * I.y + T0.z * I.z + T0.w;
			const float v = T1.x * I.x + T1.y * I.y + T1.z * I.z + T1.w;
			if (u >= 0 && v >= 0 && u + v < 1 TINYBVH_AND_ACCEPT( O, D, as_uint( cwbvhTris[triAddr + 3].w ), d, u, v )) return true;
		#else
			// Moeller-Trumbore, iquilezles.org version. Triangles: two edges, then vertex 0 with the primitive index in w.
		#ifdef CWBVH_SHARED_VERTS
			const uint2 cw_dsc = vload2( 0, (global const uint*)cwbvhTris + triAddr );
			global const float* cw_vl = (global const float*)cwbvhTris + tgroup.x + ((cw_dsc.y >> 21) & 31) * 2;
			const float3 cw_V0 = vload3( cw_dsc.y & 127, cw_vl );
			const float3 e1 = vload3( (cw_dsc.y >> 14) & 127, cw_vl ) - cw_V0;
			const float3 e2 = vload3( (cw_dsc.y >> 7) & 127, cw_vl ) - cw_V0;
			const float3 v0 = cw_V0;
		#else
			const float3 e1 = cwbvhTris[triAddr].xyz;
			const float3 e2 = cwbvhTris[triAddr + 1].xyz;
			const float3 v0 = cwbvhTris[triAddr + 2].xyz;
		#endif
			const float3 r = cross( D.xyz, e1 );
			const float a = dot( e2, r );
			const float f = 1 / a;
			const float3 s = O.xyz - v0;
			const float u = f * dot( s, r );
			const float3 q = cross( s, e2 );
			const float v = f * dot( D.xyz, q );
			if (!(u >= 0 && v >= 0 && u + v <= 1 TINYBVH_AND_FACING( a ))) continue;
			const float d = f * dot( e1, q );
		#ifdef CWBVH_SHARED_VERTS
			if (d > 0 && d < tmax TINYBVH_AND_ACCEPT( O, D, cw_dsc.x, d, u, v )) return true;
		#else
			if (d > 0 && d < tmax TINYBVH_AND_ACCEPT( O, D, as_uint( cwbvhTris[triAddr + 2].w ), d, u, v )) return true;
		#endif
		#endif
		}
		if (ngroup.y <= 0x00FFFFFF)
		{
			if (stackPtr == 0) break;
			// unpack: the node index gives back both missing fields
		#if CWBVH_GSTACK
			STACK_POP( ngroup );
		#else
			uint entry; STACK_POP( entry );
			parentNode = entry >> 8;
			const uint parentAddr = parentNode * 5;
			ngroup.x = as_uint( CWBVH_NODE( parentAddr + 1 ).x );
			ngroup.y = ((entry & 255) << 24) | (as_uint( CWBVH_NODE( parentAddr ).w ) >> 24);
		#endif
		}
	} while (true);
	return false; // no occlusion found.
}

#if !defined TINYBVH_FUNCTIONS_ONLY && !defined CWBVH_FUNCTIONS_ONLY && !TINYBVH_TLAS

void CWBVH_KERNEL_ATTR kernel batch_cwbvh( CWBVH_NODES_T cwbvhNodes, global const float4* cwbvhTris, global struct Ray* rayData TINYBVH_FILTER_KERNEL_PARAMS )
{
	const unsigned threadId = get_global_id( 0 );
	const float4 O4 = rayData[threadId].O;
	const float4 D4 = rayData[threadId].D;
	const float4 rD4 = rayData[threadId].rD;
	float tmax = rayData[threadId].hit.x;
	float4 hit = traverse_cwbvh( cwbvhNodes, cwbvhTris, CW_VEC( O4.xyz, 1 ), CW_VEC( D4.xyz, 0 ), CW_VEC( rD4.xyz, 1 ), tmax TINYBVH_FILTER_KERNEL_ARGS );
	rayData[threadId].hit = hit;
}

void CWBVH_KERNEL_ATTR kernel batch_cwbvh_any( CWBVH_NODES_T cwbvhNodes, global const float4* cwbvhTris, global struct Ray* rayData TINYBVH_FILTER_KERNEL_PARAMS )
{
	const unsigned threadId = get_global_id( 0 );
	const float4 O4 = rayData[threadId].O;
	const float4 D4 = rayData[threadId].D;
	const float4 rD4 = rayData[threadId].rD;
	const float tmax = rayData[threadId].hit.x;
	float4 hit = 0;
	if (isoccluded_cwbvh( cwbvhNodes, cwbvhTris, CW_VEC( O4.xyz, 1 ), CW_VEC( D4.xyz, 0 ), CW_VEC( rD4.xyz, 1 ), tmax TINYBVH_FILTER_KERNEL_ARGS )) hit.w = 1;
	rayData[threadId].hit = hit;
}

void CWBVH_KERNEL_ATTR kernel batch_cwbvh_packed( CWBVH_NODES_T cwbvhNodes, global const float4* cwbvhTris, const global float4* rays, global float4* hits TINYBVH_FILTER_KERNEL_PARAMS )
{
	const unsigned threadId = get_global_id( 0 );
	const float4 O = rays[threadId * 2], D = rays[threadId * 2 + 1];
	const float3 rD = safe_rcp3( D.xyz );
	hits[threadId] = traverse_cwbvh( cwbvhNodes, cwbvhTris, CW_VEC( O.xyz, 1 ), CW_VEC( D.xyz, 0 ), CW_VEC( rD, 1 ), O.w TINYBVH_FILTER_KERNEL_ARGS );
}

void CWBVH_KERNEL_ATTR kernel batch_cwbvh_any_packed( CWBVH_NODES_T cwbvhNodes, global const float4* cwbvhTris, const global float4* rays, global OCCLUDED_T* occluded TINYBVH_FILTER_KERNEL_PARAMS )
{
	const unsigned threadId = get_global_id( 0 );
	const float4 O = rays[threadId * 2], D = rays[threadId * 2 + 1];
	const float3 rD = safe_rcp3( D.xyz );
	occluded[threadId] = isoccluded_cwbvh( cwbvhNodes, cwbvhTris, CW_VEC( O.xyz, 1 ), CW_VEC( D.xyz, 0 ), CW_VEC( rD, 1 ), O.w TINYBVH_FILTER_KERNEL_ARGS ) ? 1 : 0;
}

// BVH8_CWBVH built with settings.autoOrient: r0..r2 are the top three rows of BVH8_CWBVH::orientation.
void CWBVH_KERNEL_ATTR kernel batch_cwbvh_rotated_packed( CWBVH_NODES_T cwbvhNodes, global const float4* cwbvhTris, const global float4* rays, global float4* hits, const float4 r0, const float4 r1, const float4 r2 TINYBVH_FILTER_KERNEL_PARAMS )
{
	const unsigned threadId = get_global_id( 0 );
	const float4 O4 = rays[threadId * 2], D4 = rays[threadId * 2 + 1];
	const float3 O = (float3)( dot( r0.xyz, O4.xyz ), dot( r1.xyz, O4.xyz ), dot( r2.xyz, O4.xyz ) );
	const float3 D = (float3)( dot( r0.xyz, D4.xyz ), dot( r1.xyz, D4.xyz ), dot( r2.xyz, D4.xyz ) );
	const float3 rD = safe_rcp3( D );
	hits[threadId] = traverse_cwbvh( cwbvhNodes, cwbvhTris, CW_VEC( O, 1 ), CW_VEC( D, 0 ), CW_VEC( rD, 1 ), O4.w TINYBVH_FILTER_KERNEL_ARGS );
}

void CWBVH_KERNEL_ATTR kernel batch_cwbvh_any_rotated_packed( CWBVH_NODES_T cwbvhNodes, global const float4* cwbvhTris, const global float4* rays, global OCCLUDED_T* occluded, const float4 r0, const float4 r1, const float4 r2 TINYBVH_FILTER_KERNEL_PARAMS )
{
	const unsigned threadId = get_global_id( 0 );
	const float4 O4 = rays[threadId * 2], D4 = rays[threadId * 2 + 1];
	const float3 O = (float3)( dot( r0.xyz, O4.xyz ), dot( r1.xyz, O4.xyz ), dot( r2.xyz, O4.xyz ) );
	const float3 D = (float3)( dot( r0.xyz, D4.xyz ), dot( r1.xyz, D4.xyz ), dot( r2.xyz, D4.xyz ) );
	const float3 rD = safe_rcp3( D );
	occluded[threadId] = isoccluded_cwbvh( cwbvhNodes, cwbvhTris, CW_VEC( O, 1 ), CW_VEC( D, 0 ), CW_VEC( rD, 1 ), O4.w TINYBVH_FILTER_KERNEL_ARGS ) ? 1 : 0;
}

#endif // batch kernels

#if TINYBVH_TLAS

// The CWBVH BLAS of a TLAS: pools cwNodes and cwTris. Macros: with functions, AMD's compiler schedules the walk differently.
#define CWBVH_BLAS_ARGS( desc, O, D, rD, tmax ) cwNodes + desc->nodeOffset, cwTris + desc->primOffset, CW_VEC( O, 1 ), CW_VEC( D, 0 ), CW_VEC( rD, 1 ), tmax TINYBVH_FILTER_ARGS
#define CWBVH_BLAS( desc, O, D, rD, tmax ) traverse_cwbvh( CWBVH_BLAS_ARGS( desc, O, D, rD, tmax ) )
#define CWBVH_BLAS_ANY( desc, O, D, rD, tmax ) isoccluded_cwbvh( CWBVH_BLAS_ARGS( desc, O, D, rD, tmax ) )

#endif // TINYBVH_TLAS

#endif // TRAVERSE_CWBVH_CL
