// ============================================================================
//
//        T R A V E R S E _ C W 4   (48-byte CWBVH-style 4-wide node)
//
// ============================================================================

// Same traversal as traverse_gpu4way; only the node decode differs. Child word: 0 = empty,
// MSB clear = interior node address (blocks), MSB set = leaf: bits 24..30 count, bits 0..23 tri block address.
// Needs IntersectTri / TriOccluded from traverse_bvh4.cl (uncompressed triangles, 3 blocks each).

#define CW4_DECODE() \
	const float4 data0 = node[offset], data1 = node[offset + 1], data2 = node[offset + 2]; \
	const uint w0 = as_uint( data0.w ); \
	const float3 scale = (float3)( as_float( (w0 & 255) << 23 ), as_float( ((w0 >> 8) & 255) << 23 ), as_float( ((w0 >> 16) & 255) << 23 ) ); \
	const float3 bminO = (O - data0.xyz) * rD, rDe = rD * scale; \
	const float4 cminx4 = convert_float4( as_uchar4( data1.z ) ), cmaxx4 = convert_float4( as_uchar4( data1.w ) ); \
	const float4 cminy4 = convert_float4( as_uchar4( data2.x ) ), cmaxy4 = convert_float4( as_uchar4( data2.y ) ); \
	const float4 cminz4 = convert_float4( as_uchar4( data2.z ) ), cmaxz4 = convert_float4( as_uchar4( data2.w ) ); \
	const float4 t1x4 = cminx4 * rDe.xxxx - bminO.xxxx, t2x4 = cmaxx4 * rDe.xxxx - bminO.xxxx; \
	const float4 t1y4 = cminy4 * rDe.yyyy - bminO.yyyy, t2y4 = cmaxy4 * rDe.yyyy - bminO.yyyy; \
	const float4 t1z4 = cminz4 * rDe.zzzz - bminO.zzzz, t2z4 = cmaxz4 * rDe.zzzz - bminO.zzzz; \
	const uint imask = w0 >> 24, base = as_uint( data1.x ), meta = as_uint( data1.y ); \
	const uint triBase = base + 3 * popcount( imask ), firstTri = meta * 0x01010100u; \
	uint4 data3; \
	data3.x = cw4_word( 0, imask, base, triBase, meta, firstTri ); \
	data3.y = cw4_word( 1, imask, base, triBase, meta, firstTri ); \
	data3.z = cw4_word( 2, imask, base, triBase, meta, firstTri ); \
	data3.w = cw4_word( 3, imask, base, triBase, meta, firstTri ); \
	const float4 mintx4 = fmin( t1x4, t2x4 ), maxtx4 = fmax( t1x4, t2x4 ); \
	const float4 minty4 = fmin( t1y4, t2y4 ), maxty4 = fmax( t1y4, t2y4 ); \
	const float4 mintz4 = fmin( t1z4, t2z4 ), maxtz4 = fmax( t1z4, t2z4 ); \
	const float4 maxxy4 = select( mintx4, minty4, isless( mintx4, minty4 ) ); \
	const float4 maxyz4 = select( maxxy4, mintz4, isless( maxxy4, mintz4 ) ); \
	float4 dst4 = select( maxyz4, zero4, isless( maxyz4, zero4 ) ); \
	const float4 minxy4 = select( maxtx4, maxty4, isgreater( maxtx4, maxty4 ) ); \
	const float4 minyz4 = select( minxy4, maxtz4, isgreater( minxy4, maxtz4 ) );

inline uint cw4_word( const uint i, const uint imask, const uint base, const uint triBase, const uint meta, const uint firstTri )
{
	const uint m = (meta >> (i * 8)) & 255, f = (firstTri >> (i * 8)) & 255;
	if ((imask >> i) & 1) return base + 3 * popcount( imask & ((1u << i) - 1) );
	return m ? (0x80000000u | (m << 24) | (triBase + 3 * f)) : 0u;
}

#define CW4_SORT() \
	if (dst4.x < dst4.z) dst4 = dst4.zyxw, data3 = data3.zyxw; \
	if (dst4.y < dst4.w) dst4 = dst4.xwzy, data3 = data3.xwzy; \
	if (dst4.x < dst4.y) dst4 = dst4.yxzw, data3 = data3.yxzw; \
	if (dst4.z < dst4.w) dst4 = dst4.xywz, data3 = data3.xywz; \
	if (dst4.y < dst4.z) dst4 = dst4.xzyw, data3 = data3.xzyw;

#define CW4_CHILD_NEAREST( c ) \
	if (dst4.c < 1e30f) \
	{ \
		if (data3.c >> 31) \
		{ \
			const uint triCount = (data3.c >> 24) & 127, tri = data3.c & 0xffffff; \
			for (uint i = 0; i < triCount; i++) IntersectTri( tri + i * 3, &O, &D, &hit, node ); \
		} \
		else { if (nextNode) stack[stackPtr++] = nextNode; nextNode = data3.c; } \
	}

#define CW4_CHILD_ANY( c ) \
	if (dst4.c < 1e30f) \
	{ \
		if (data3.c >> 31) \
		{ \
			const uint triCount = (data3.c >> 24) & 127, tri = data3.c & 0xffffff; \
			for (uint i = 0; i < triCount; i++) if (TriOccluded( tri + i * 3, &O, &D, tmax, node )) return true; \
		} \
		else { if (nextNode) stack[stackPtr++] = nextNode; nextNode = data3.c; } \
	}

float4 traverse_cw4( const global float4* node, const float3 O, const float3 D, const float3 rD, const float tmax )
{
	float4 hit;
	hit.x = tmax;
	const float4 zero4 = (float4)(0);
	unsigned offset = 0, stack[STACK_SIZE], stackPtr = 0;
	while (1)
	{
		CW4_DECODE();
		const float4 tmax4 = select( minyz4, hit.xxxx, isgreater( minyz4, hit.xxxx ) );
		dst4 = select( dst4, (float4)(1e30f), isgreater( dst4, tmax4 ) | (data3 == (uint4)(0)) );
		CW4_SORT();
		unsigned nextNode = 0;
		CW4_CHILD_NEAREST( x );
		CW4_CHILD_NEAREST( y );
		CW4_CHILD_NEAREST( z );
		CW4_CHILD_NEAREST( w );
		if (nextNode) offset = nextNode; else
		{
			if (!stackPtr) break;
			offset = stack[--stackPtr];
		}
	}
	return hit;
}

bool isoccluded_cw4( const global float4* node, const float3 O, const float3 D, const float3 rD, const float tmax )
{
	const float4 zero4 = (float4)(0), t4 = (float4)(tmax);
	unsigned offset = 0, stack[STACK_SIZE], stackPtr = 0;
	while (1)
	{
		CW4_DECODE();
		const float4 tmax4 = select( minyz4, t4, isgreater( minyz4, t4 ) );
		dst4 = select( dst4, (float4)(1e30f), isgreater( dst4, tmax4 ) | (data3 == (uint4)(0)) );
		CW4_SORT();
		unsigned nextNode = 0;
		CW4_CHILD_ANY( x );
		CW4_CHILD_ANY( y );
		CW4_CHILD_ANY( z );
		CW4_CHILD_ANY( w );
		if (nextNode) offset = nextNode; else
		{
			if (!stackPtr) break;
			offset = stack[--stackPtr];
		}
	}
	return false;
}

void kernel batch_cw4_packed( const global float4* node, const global float4* rays, global float4* hits )
{
	const unsigned threadId = get_global_id( 0 );
	const float4 O = rays[threadId * 2], D = rays[threadId * 2 + 1];
	hits[threadId] = traverse_cw4( node, O.xyz, D.xyz, safe_rcp3( D.xyz ), O.w );
}

void kernel batch_cw4_any_packed( const global float4* node, const global float4* rays, global uint* occluded )
{
	const unsigned threadId = get_global_id( 0 );
	const float4 O = rays[threadId * 2], D = rays[threadId * 2 + 1];
	occluded[threadId] = isoccluded_cw4( node, O.xyz, D.xyz, safe_rcp3( D.xyz ), O.w ) ? 1 : 0;
}
