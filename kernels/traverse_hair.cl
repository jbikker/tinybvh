// BVH_Hair traversal (tinybvh::BVH_Hair, LAYOUT_HAIR): 4-wide nodes over capsule pieces of cubic Bezier curves.
// Buffers, as the read-only accessors of BVH_Hair give them:
// - nodes: GetNodes(), 112 bytes per node: child boxes per axis, then four references (0: empty slot; bit 31 set:
//   a leaf with pieces - 1 in bits 27..30 and its first piece in bits 0..26; otherwise a node index).
// - pieces: GetPieces(). HAIR_COMPACT 0 (STORE_EXPLICIT): capsules, two float4 per piece (end points, radius in w).
//   HAIR_COMPACT 1 (STORE_COMPACT): the piece table itself.
// - table: GetPieceTable(), 8 bytes per piece: uint curve, ushort t0, ushort t1 (t = q / 32768), in leaf order.
// - curves: GetCurves(), 4 Bezier control points per curve, radius in w (only read with HAIR_COMPACT 1).
// Hit: (t, u along the curve, 0, piece index in leaf order as uint); a miss leaves t at tmax and the piece at ~0.
// Leaf test: BVH_Hair::PieceHit's (two end spheres and their tangent cone; the nearest root, entry or exit, with
// t > 1e-3 * r, r the radius at the root: the self-hit rule). D must be a unit vector.

#ifndef TRAVERSE_HAIR_CL
#define TRAVERSE_HAIR_CL

#ifndef HAIR_COMPACT
#define HAIR_COMPACT 1
#endif
#define HAIR_STACK_SIZE 64

struct HairNode
{
	float4 xmin, xmax, ymin, ymax, zmin, zmax; // four child boxes
	uint4 child;
};

// Reciprocal without infinities: a zero component would give inf - inf = NaN in the slab test
float3 hair_rcp3( const float3 d ) { return (float3)( 1.0f ) / select( d, copysign( (float3)( 1e-20f ), d ), fabs( d ) < 1e-20f ); }
#define HAIR_HAVE_RCP3

// The curve point at t, written as BVH_Hair::CurvePoint (no contraction), so compact and explicit pieces agree
float4 hair_curve_point( const global float4* b, const float t )
{
#pragma OPENCL FP_CONTRACT OFF
	const float s = 1 - t;
	return (s * s * s) * b[0] + (3 * s * s * t) * b[1] + (3 * s * t * t) * b[2] + (t * t * t) * b[3];
}

// t0 and t1 of a piece record (uint2: curve, t0 | t1 << 16)
float2 hair_piece_range( const uint2 r ) { return (float2)( (float)(r.y & 0xffff), (float)(r.y >> 16) ) * (1.0f / 32768); }

// The end points of piece i (xyz, radius in w)
void hair_piece_ends( const uint i, const global float4* pieces, const global float4* curves, float4* A, float4* B )
{
#if HAIR_COMPACT
	const uint2 r = ((const global uint2*)pieces)[i];
	const float2 range = hair_piece_range( r );
	*A = hair_curve_point( curves + r.x * 4, range.x ), *B = hair_curve_point( curves + r.x * 4, range.y );
#else
	*A = pieces[2 * i], * B = pieces[2 * i + 1];
#endif
}

// The capsule leaf test of BVH_Hair::PieceHit, ported as is. The capsule is the spheres (A, A.w) and
// (B, B.w) and their tangent cone. Every root, entry and exit, of the body and of both spheres is considered; the
// nearest with 1e-3 * r < d < dmax wins (r the radius at the root: the self-hit rule), so a ray that starts inside a
// capsule finds its exit. The origin is first moved along the ray to its closest approach to the axis line, and the
// products are formed as cross products (Lagrange identities), so long thin pieces do not cancel. rd: unit
// direction; d: distance along it; s: parameter along the axis, in [0, 1].
void hair_consider( const float t, const float shift, const float m1, const float m2, const float invM0, const float ra,
	const float rb, float* best, float* bestS, bool* found )
{
	const float dist = shift + t;
	if (!(dist < *best)) return;
	const float s = clamp( (m1 + t * m2) * invM0, 0.0f, 1.0f );
	if (!(dist > 1e-3f * (ra + (rb - ra) * s))) return; // self-hit rule
	*best = dist, * bestS = s, * found = true;
}
// a sphere: mb = dot( o, rd ), perp = |o x rd|^2, o the origin relative to its center. side: -1 at A, 1 at B, 0 any
void hair_sphere( const float mb, const float perp, const float rad, const int side, const float shift, const float m1,
	const float m2, const float invM0, const float ra, const float rb, const float rr, const float d2, float* best, float* bestS, bool* found )
{
	const float h = rad * rad - perp;
	if (h < 0) return;
	const float q = sqrt( h );
	for (int i = 0; i < 2; i++)
	{
		const float t = i ? -mb + q : -mb - q, y = m1 - ra * rr + t * m2;
		if (side == 0 || (side < 0 && y <= 0) || (side > 0 && y >= d2)) hair_consider( t, shift, m1, m2, invM0, ra, rb, best, bestS, found );
	}
}
bool hair_capsule( const float3 O, const float3 rd, const float4 A, const float4 B, const float dmax, float* d, float* u )
{
	const float3 pa = A.xyz, pb = B.xyz;
	const float ra = A.w, rb = B.w;
	const float3 ba = pb - pa, w0 = O - pa;
	const float c0 = dot( rd, ba ), c1 = dot( ba, ba ), denom = c1 - c0 * c0, rmax = fmax( ra, rb );
	// Early out: the distance between the ray's line and the axis line is |w0 . (ba x rd)| / |ba x rd|, and
	// |ba x rd|^2 is denom for a unit rd. If it exceeds rmax, the line misses the capsule. It runs before the division
	// below, only off the near-parallel branch (well conditioned there), with a 5% margin over the rounding of w0. It
	// rejects only pieces that the full test cannot hit, so the hits are unchanged.
	const float3 baXrd = cross( ba, rd );
	const float lw = dot( w0, baXrd );
	if (denom > 1e-4f * c1 && lw * lw > 1.05f * rmax * rmax * denom) return false;
	const float shift = denom > 1e-4f * c1 ? (c0 * dot( ba, w0 ) - c1 * dot( rd, w0 )) / denom : -dot( rd, w0 );
	const float3 ro = O + shift * rd, oa = ro - pa, ob = ro - pb;
	const float rr = ra - rb, m0 = dot( ba, ba ), m1 = dot( ba, oa ), m2 = dot( ba, rd );
	const float m3 = dot( rd, oa ), m6 = dot( ob, rd );
	const float d2 = m0 - rr * rr, invM0 = m0 > 0 ? 1 / m0 : 0;
	const float3 baXoa = cross( ba, oa ), oaXrd = cross( oa, rd ), obXrd = cross( ob, rd );
	float best = dmax, bestS = 0;
	bool found = false;
	if (!(d2 > 0))
	{
		// one sphere holds the other: the capsule is the larger sphere
		if (ra >= rb) hair_sphere( m3, dot( oaXrd, oaXrd ), ra, 0, shift, m1, m2, invM0, ra, rb, rr, d2, &best, &bestS, &found );
		else hair_sphere( m6, dot( obXrd, obXrd ), rb, 0, shift, m1, m2, invM0, ra, rb, rr, d2, &best, &bestS, &found );
	}
	else
	{
		// the body's quadratic k2 t^2 + 2 k1 t + k0 = 0
		const float3 cone = rr * oa - ra * ba;
		const float k2 = dot( baXrd, baXrd ) - rr * rr;
		const float k1 = dot( baXrd, baXoa ) - rr * rr * m3 + rr * ra * m2;
		const float k0 = dot( baXoa, baXoa ) - dot( cone, cone );
		const float h = k1 * k1 - k0 * k2;
		if (h >= 0 && k2 != 0)
		{
			const float q = sqrt( h ), ik2 = 1 / k2;
			for (int i = 0; i < 2; i++)
			{
				const float t = (i ? -k1 + q : -k1 - q) * ik2, y = m1 - ra * rr + t * m2;
				if (y > 0 && y < d2) hair_consider( t, shift, m1, m2, invM0, ra, rb, &best, &bestS, &found );
			}
		}
		hair_sphere( m3, dot( oaXrd, oaXrd ), ra, -1, shift, m1, m2, invM0, ra, rb, rr, d2, &best, &bestS, &found );
		hair_sphere( m6, dot( obXrd, obXrd ), rb, 1, shift, m1, m2, invM0, ra, rb, rr, d2, &best, &bestS, &found );
	}
	if (!found) return false;
	*d = best, * u = bestS;
	return true;
}

// Nearest hit (anyHit false) or the first hit closer than tmax. Returns (t, u along the piece's axis, 0, piece).
float4 hair_trace( const global struct HairNode* nodes, const global float4* pieces, const global float4* curves,
	const float3 O, const float3 D, const float tmax, const bool anyHit )
{
	const float3 rD = hair_rcp3( D ), rO = O * -rD;
	float4 hit = (float4)( tmax, 0, 0, as_float( ~0u ) );
	uint nodeIdx = 0, stack[HAIR_STACK_SIZE], stackPtr = 0;
	while (1)
	{
		if (nodeIdx & 0x80000000)
		{
			const uint count = ((nodeIdx >> 27) & 15) + 1, first = nodeIdx & 0x7ffffff;
			for (uint i = first; i < first + count; i++)
			{
				float4 A, B;
				hair_piece_ends( i, pieces, curves, &A, &B );
				float t, u;
				if (hair_capsule( O, D, A, B, hit.x, &t, &u ))
				{
					hit = (float4)( t, u, 0, as_float( i ) );
					if (anyHit) return hit;
				}
			}
			if (stackPtr == 0) break;
			nodeIdx = stack[--stackPtr];
			continue;
		}
		// four child boxes; the nearest hit child is next, the other hits are pushed far to near
		const global struct HairNode* n = nodes + nodeIdx;
		const float4 tx0 = fma( n->xmin, rD.x, rO.x ), tx1 = fma( n->xmax, rD.x, rO.x );
		const float4 ty0 = fma( n->ymin, rD.y, rO.y ), ty1 = fma( n->ymax, rD.y, rO.y );
		const float4 tz0 = fma( n->zmin, rD.z, rO.z ), tz1 = fma( n->zmax, rD.z, rO.z );
		const float4 tmin4 = fmax( fmax( fmin( tx0, tx1 ), fmin( ty0, ty1 ) ), fmax( fmin( tz0, tz1 ), (float4)0 ) );
		const float4 tmax4 = fmin( fmin( fmax( tx0, tx1 ), fmax( ty0, ty1 ) ), fmin( fmax( tz0, tz1 ), (float4)hit.x ) );
		const uint4 c = n->child;
		float d0 = (tmin4.x <= tmax4.x && c.x) ? tmin4.x : 1e34f, d1 = (tmin4.y <= tmax4.y && c.y) ? tmin4.y : 1e34f;
		float d2 = (tmin4.z <= tmax4.z && c.z) ? tmin4.z : 1e34f, d3 = (tmin4.w <= tmax4.w && c.w) ? tmin4.w : 1e34f;
		uint c0 = c.x, c1 = c.y, c2 = c.z, c3 = c.w;
	#define HAIR_CSWAP( a, b ) if (d##b < d##a) { const float td = d##a; d##a = d##b, d##b = td; const uint tc = c##a; c##a = c##b, c##b = tc; }
		HAIR_CSWAP( 0, 1 ) HAIR_CSWAP( 2, 3 ) HAIR_CSWAP( 0, 2 ) HAIR_CSWAP( 1, 3 ) HAIR_CSWAP( 1, 2 )
		if (d0 == 1e34f) { if (stackPtr == 0) break; nodeIdx = stack[--stackPtr]; continue; }
		if (d3 < 1e34f) stack[stackPtr++] = c3;
		if (d2 < 1e34f) stack[stackPtr++] = c2;
		if (d1 < 1e34f) stack[stackPtr++] = c1;
		nodeIdx = c0;
	}
	return hit;
}

// u along the curve for a hit's axis parameter (the piece table holds the piece's t range)
float hair_curve_u( const global uint2* table, const float4 hit )
{
	const float2 range = hair_piece_range( table[as_uint( hit.w )] );
	return mix( range.x, range.y, hit.y );
}

#ifndef TINYBVH_FUNCTIONS_ONLY

// Batch entry points, packed rays: rays[2 i] = (O, tmax), rays[2 i + 1] = (D, 0).
// Nearest: hits[i] = (t, u along the curve, 0, piece as uint; ~0 on a miss). Any hit: occluded[i] = 1 or 0.
void kernel batch_hair_packed( const global struct HairNode* nodes, const global float4* pieces, const global uint2* table,
	const global float4* curves, const global float4* rays, global float4* hits )
{
	const uint i = get_global_id( 0 );
	const float4 O4 = rays[2 * i], D4 = rays[2 * i + 1];
	float4 hit = hair_trace( nodes, pieces, curves, O4.xyz, D4.xyz, O4.w, false );
	if (as_uint( hit.w ) != ~0u) hit.y = hair_curve_u( table, hit );
	hits[i] = hit;
}

void kernel batch_hair_any_packed( const global struct HairNode* nodes, const global float4* pieces, const global uint2* table,
	const global float4* curves, const global float4* rays, global uint* occluded )
{
	const uint i = get_global_id( 0 );
	const float4 O4 = rays[2 * i], D4 = rays[2 * i + 1];
	occluded[i] = as_uint( hair_trace( nodes, pieces, curves, O4.xyz, D4.xyz, O4.w, true ).w ) != ~0u ? 1 : 0;
}

#endif // batch kernels

#if TINYBVH_TLAS

// The BVH_Hair BLAS of a TLAS. hit.y is u along the curve, hit.z is zero, and the primitive index is the piece index (leaf
// order; BVH_Hair::GetCurve gives the curve). HAIR_COMPACT is the storage form of every hair BLAS. BLASDesc: nodeOffset into
// hrNodes, primOffset into hrPieces (the capsules; explicit storage only), dummy[0] into hrTable, dummy[1] into hrCurves.
#define BLAS_HAIR_PARAMS , const global float4* hrNodes, const global float4* hrPieces, const global float4* hrTable, const global float4* hrCurves
#define BLAS_HAIR_ARGS , hrNodes, hrPieces, hrTable, hrCurves
// In BLAS space: the capsule test needs a unit direction, so t is scaled in and out
float4 hair_blas( const global struct BLASDesc* desc BLAS_HAIR_PARAMS, const float3 O, const float3 D, const float tmax, const bool anyHit )
{
	const float len = length( D ), scale = 1 / len;
	const global uint2* table = (const global uint2*)(hrTable + desc->dummy[0]);
#if HAIR_COMPACT
	const global float4* pieces = hrTable + desc->dummy[0];
#else
	const global float4* pieces = hrPieces + desc->primOffset;
#endif
	float4 hit = hair_trace( (const global struct HairNode*)(hrNodes + desc->nodeOffset), pieces, hrCurves + desc->dummy[1], O, D * scale, tmax * len, anyHit );
	if (as_uint( hit.w ) == ~0u) return (float4)( tmax, 0, 0, 0 );
	return (float4)( hit.x * scale, hair_curve_u( table, hit ), 0, hit.w );
}

#endif // TINYBVH_TLAS

#endif // TRAVERSE_HAIR_CL
