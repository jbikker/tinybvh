// gpu-side code for ray traversal (hair demo)

#include "tools.cl"

// Primitive. HAIR_SEGMENTS 1: a capsule (straight segment with linear radius), its two ends in segs[2 i], segs[2 i + 1]
// (xyz, radius in w). HAIR_SEGMENTS 0: piece [t0, t1] of a cubic curve, intersected with roving capsules; pieces[i] holds
// (curve as uint, t0, t1, 0) and curves 4 power-basis coefficients per curve. Both are stored in leaf order.
#ifndef HAIR_SEGMENTS
#define HAIR_SEGMENTS 1
#endif

// Node width: 4 (BVHNode4) or 2 (BVHNode). Child references: msb set for a leaf, bits 27..30 hold its
// primitive count - 1, bits 0..26 its first primitive; otherwise the index of a node. 0: no child.
#ifndef HAIR_WIDE
#define HAIR_WIDE 4
#endif
struct BVHNode4
{
	float4 xmin, xmax, ymin, ymax, zmin, zmax; // four child boxes
	uint4 child;
};
struct BVHNode
{
	float4 lmin, lmax, rmin, rmax; // child references in lmin.w, lmax.w
};
#define STACK_SIZE 64

// strand record of rocap.cl's whole-strand entry point (eval_rocap, not used here)
struct Strand { uint offset, N; };

// Hair specifics
#include "rocap.cl"

// Power-basis cubic and its derivative
float4 curve_pos( const float4 a, const float4 b, const float4 c, const float4 d, const float t ) { return fma( fma( fma( d, t, c ), t, b ), t, a ); }
float4 curve_vel( const float4 b, const float4 c, const float4 d, const float t ) { return fma( fma( 3.0f * d, t, 2.0f * c ), t, b ); }

#if HAIR_SEGMENTS
// capsule i, tested in ray-centric coordinates (X, Y, D orthonormal)
void hit_prim( const uint i, const float3 O, const float3 X, const float3 Y, const float3 D, float4* hit, const global float4* segs )
{
	const float4 A = segs[2 * i], B = segs[2 * i + 1];
	const float3 rA = A.xyz - O, rB = B.xyz - O;
	const float4 pa = (float4)(dot( rA, X ), dot( rA, Y ), dot( rA, D ), A.w);
	const float4 pb = (float4)(dot( rB, X ), dot( rB, Y ), dot( rB, D ), B.w);
	float tc, uc;
	if (rocap_capsule_intersection( pa, pb, hit->x, &tc, &uc )) *hit = (float4)(tc, uc, hit->z, as_float( i ));
}
#else
// roving capsules on curve piece i
void hit_prim( const uint i, const float3 O, const float3 D, float4* hit, const global float4* pieces, const global float4* curves )
{
	const float4 p = pieces[i];
	const uint curve = as_uint( p.x );
	const float t0 = p.y, h = p.z - p.y;
	const float4 a = curves[curve * 4], b = curves[curve * 4 + 1], c = curves[curve * 4 + 2], d = curves[curve * 4 + 3];
	const float4 C0 = curve_pos( a, b, c, d, t0 ), C1 = curve_pos( a, b, c, d, p.z );
	const float4 V0 = h * curve_vel( b, c, d, t0 ), V1 = h * curve_vel( b, c, d, p.z );
	// dc basis of the piece (see rocap.cl): c0 = C(0), c1 = 2 C'(0), c3 = 2 C'(1), c2 = 3 (B2 - B1)
	float4 c0 = C0;
	c0.xyz -= O;
	float t = hit->x, u;
	if (rocap_trace_segment( D, c0, 2.0f * V0, 3.0f * (C1 - C0) - (V0 + V1), 2.0f * V1, &t, &u ))
		*hit = (float4)(t, t0 + u * h, hit->z, as_float( curve ));
}
#endif

// Nearest hit: (t, u, -, primitive index (segments) or curve index (curve pieces)); .w = ~0 on a miss.
// With HAIR_STATS, .z holds node visits << 16 + primitive tests.
float4 traverse_hair( const global float4* nodes, const float3 O, const float3 D, const float3 rD, const float tmax, const global float4* prims, const global float4* curves )
{
	const float3 rO = O * -rD;
	float4 hit = (float4)( tmax, 0, 0, as_float( ~0u ) );
#if HAIR_SEGMENTS
	const float3 X = rocap_ort1( D ), Y = cross( D, X );
#endif
#ifdef HAIR_STATS
	uint nodeSteps = 0, primTests = 0;
#endif
	uint nodeIdx = 0, stack[STACK_SIZE], stackPtr = 0;
	while (1)
	{
		if (nodeIdx & 0x80000000)
		{
			const uint count = ((nodeIdx >> 27) & 15) + 1, first = nodeIdx & 0x7ffffff;
		#ifdef HAIR_STATS
			primTests += count;
		#endif
			for (uint i = 0; i < count; i++)
			#if HAIR_SEGMENTS
				hit_prim( first + i, O, X, Y, D, &hit, prims );
			#else
				hit_prim( first + i, O, D, &hit, prims, curves );
			#endif
			if (stackPtr == 0) break;
			nodeIdx = stack[--stackPtr];
			continue;
		}
	#ifdef HAIR_STATS
		nodeSteps++;
	#endif
	#if HAIR_WIDE == 4
		// four child boxes; the nearest hit child is next, the other hits are pushed far to near
		const global struct BVHNode4* n = (const global struct BVHNode4*)nodes + nodeIdx;
		const float4 tx0 = fma( n->xmin, rD.x, rO.x ), tx1 = fma( n->xmax, rD.x, rO.x );
		const float4 ty0 = fma( n->ymin, rD.y, rO.y ), ty1 = fma( n->ymax, rD.y, rO.y );
		const float4 tz0 = fma( n->zmin, rD.z, rO.z ), tz1 = fma( n->zmax, rD.z, rO.z );
		const float4 tmin4 = fmax( fmax( fmin( tx0, tx1 ), fmin( ty0, ty1 ) ), fmax( fmin( tz0, tz1 ), (float4)0 ) );
		const float4 tmax4 = fmin( fmin( fmax( tx0, tx1 ), fmax( ty0, ty1 ) ), fmin( fmax( tz0, tz1 ), (float4)hit.x ) );
		const uint4 c = n->child;
		float d0 = (tmin4.x <= tmax4.x) ? tmin4.x : 1e34f, d1 = (tmin4.y <= tmax4.y && c.y) ? tmin4.y : 1e34f;
		float d2 = (tmin4.z <= tmax4.z && c.z) ? tmin4.z : 1e34f, d3 = (tmin4.w <= tmax4.w && c.w) ? tmin4.w : 1e34f;
		uint c0 = c.x, c1 = c.y, c2 = c.z, c3 = c.w;
	#define HAIR_CSWAP( a, b ) if (d##b < d##a) { const float td = d##a; d##a = d##b, d##b = td; const uint tc = c##a; c##a = c##b, c##b = tc; }
		HAIR_CSWAP( 0, 1 ) HAIR_CSWAP( 2, 3 ) HAIR_CSWAP( 0, 2 ) HAIR_CSWAP( 1, 3 ) HAIR_CSWAP( 1, 2 )
		if (d0 == 1e34f) { if (stackPtr == 0) break; nodeIdx = stack[--stackPtr]; continue; }
		if (d3 < 1e34f) stack[stackPtr++] = c3;
		if (d2 < 1e34f) stack[stackPtr++] = c2;
		if (d1 < 1e34f) stack[stackPtr++] = c1;
		nodeIdx = c0;
	#else
		const global struct BVHNode* n = (const global struct BVHNode*)nodes + nodeIdx;
		const float4 lmin = n->lmin, lmax = n->lmax, rmin = n->rmin, rmax = n->rmax;
		const uint left = as_uint( lmin.w ), right = as_uint( lmax.w );
		const float3 t1a = fma( lmin.xyz, rD, rO ), t2a = fma( lmax.xyz, rD, rO );
		const float3 t1b = fma( rmin.xyz, rD, rO ), t2b = fma( rmax.xyz, rD, rO );
		const float3 minta = fmin( t1a, t2a ), maxta = fmax( t1a, t2a );
		const float3 mintb = fmin( t1b, t2b ), maxtb = fmax( t1b, t2b );
		const float tmina = fmax( fmax( fmax( minta.x, minta.y ), minta.z ), 0 );
		const float tminb = fmax( fmax( fmax( mintb.x, mintb.y ), mintb.z ), 0 );
		const float tmaxa = fmin( fmin( fmin( maxta.x, maxta.y ), maxta.z ), hit.x );
		const float tmaxb = fmin( fmin( fmin( maxtb.x, maxtb.y ), maxtb.z ), hit.x );
		const bool hitA = tmina <= tmaxa, hitB = tminb <= tmaxb;
		if (hitA && hitB)
		{
			uint first = left, second = right;
			if (tminb < tmina) first = right, second = left;
			stack[stackPtr++] = second, nodeIdx = first;
		}
		else if (hitA) nodeIdx = left;
		else if (hitB) nodeIdx = right;
		else { if (stackPtr == 0) break; nodeIdx = stack[--stackPtr]; }
	#endif
	}
#ifdef HAIR_STATS
	hit.z = as_float( (min( nodeSteps, 65535u ) << 16) + min( primTests, 65535u ) );
#endif
	return hit;
}

// Reciprocal without infinities: a zero component would give inf - inf = NaN in the slab test
float3 hair_rcp3( const float3 d ) { return (float3)( 1.0f ) / select( d, copysign( (float3)( 1e-20f ), d ), fabs( d ) < 1e-20f ); }

// Primary ray through pixel (x, y)
void primary_ray( const uint x, const uint y, const float4 eye, const float4 p0, const float4 p1, const float4 p2, float3* O, float3* D )
{
	const float u = (float)x / get_global_size( 0 ), v = (float)y / get_global_size( 1 );
	const float4 P = p0 + u * (p1 - p0) + v * (p2 - p0);
	*O = eye.xyz, *D = normalize( (P - eye).xyz );
}

// Trace primary rays into hits[pixel]
void kernel Trace( global float4* hits, const global float4* nodes, const global float4* prims, const global float4* curves,
	const float4 eye, const float4 p0, const float4 p1, const float4 p2 )
{
	const uint x = get_global_id( 0 ), y = get_global_id( 1 );
	float3 O, D;
	primary_ray( x, y, eye, p0, p1, p2, &O, &D );
	hits[x + y * get_global_size( 0 )] = traverse_hair( nodes, O, D, hair_rcp3( D ), 1e30f, prims, curves );
}

// Shade the hits with their normals
void kernel Shade( global uint* pixels, const global float4* hits, const global float4* prims, const global float4* curves,
	const float4 eye, const float4 p0, const float4 p1, const float4 p2 )
{
	const uint x = get_global_id( 0 ), y = get_global_id( 1 ), pixelIdx = x + y * get_global_size( 0 );
	float3 O, D;
	primary_ray( x, y, eye, p0, p1, p2, &O, &D );
	const float4 hit = hits[pixelIdx];
	float4 p = (float4)( 0 );
	if (hit.x < 1e30f)
	{
		// normal: from the axis point at the hit's u to the hit point
	#if HAIR_SEGMENTS
		const uint i = as_uint( hit.w );
		const float3 N = normalize( O + hit.x * D - mix( prims[2 * i].xyz, prims[2 * i + 1].xyz, hit.y ) );
	#else
		const uint curve = as_uint( hit.w );
		const float4 a = curves[curve * 4], b = curves[curve * 4 + 1], c = curves[curve * 4 + 2], d = curves[curve * 4 + 3];
		const float3 N = normalize( O + hit.x * D - curve_pos( a, b, c, d, hit.y ).xyz );
	#endif
		p = (float4)( (N + 1) * 0.5f, 1 );
	}
	int3 rgb = convert_int3( min( sqrt( p.xyz ), (float3)(1.0f, 1.0f, 1.0f) ) * 255.0f );
	pixels[pixelIdx] = (rgb.x << 16) + (rgb.y << 8) + rgb.z;
}
