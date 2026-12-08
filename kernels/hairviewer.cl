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

// HAIR_LIB 1: the hair is a tinybvh::BVH_Hair (kernels/traverse_hair.cl): nodes = GetNodes(), prims = GetPieces(),
// curves = GetCurves(); HAIR_COMPACT selects the storage form. HAIR_LIB 0: the example's own segments and curve pieces.
#ifndef HAIR_LIB
#define HAIR_LIB 0
#endif
#if HAIR_LIB
#include "traverse_hair.cl"
#define HAIR_TRACE( O, D, tmax, anyHit ) hair_trace( (const global struct HairNode*)nodes, prims, curves, O, D, tmax, anyHit )
#else
#define HAIR_TRACE( O, D, tmax, anyHit ) trace_bvh( nodes, O, D, tmax, prims, curves, false, anyHit )
#endif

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

// Reciprocal without infinities: a zero component would give inf - inf = NaN in the slab test
#ifndef HAIR_HAVE_RCP3 // traverse_hair.cl defines the same
float3 hair_rcp3( const float3 d ) { return (float3)( 1.0f ) / select( d, copysign( (float3)( 1e-20f ), d ), fabs( d ) < 1e-20f ); }
#endif

// triangle i: vertices in tris[3 i .. 3 i + 2] (Moller-Trumbore)
void hit_tri( const uint i, const float3 O, const float3 D, float4* hit, const global float4* tris )
{
	const float3 v0 = tris[3 * i].xyz, e1 = tris[3 * i + 1].xyz - v0, e2 = tris[3 * i + 2].xyz - v0;
	const float3 h = cross( D, e2 );
	const float a = dot( e1, h );
	if (fabs( a ) < 1e-12f) return;
	const float f = 1 / a;
	const float3 s = O - v0;
	const float u = f * dot( s, h );
	if (u < 0 || u > 1) return;
	const float3 q = cross( s, e1 );
	const float v = f * dot( D, q );
	if (v < 0 || u + v > 1) return;
	const float t = f * dot( e2, q );
	if (t > 0 && t < hit->x) *hit = (float4)(t, u, v, as_float( i ));
}

// a body vertex's albedo, from its w: linear RGB in bits 20-29, 10-19, 0-9; present when bits 30-31 are 01
float3 body_albedo( const uint a ) { return (float3)((a >> 20) & 1023, (a >> 10) & 1023, a & 1023) * (1 / 1023.0f); }

// a textured triangle's albedo (bits 30-31 of its first vertex's w are 10): a bilinear fetch at the hit's UV, which the
// barycentrics u, v interpolate from the triangle's three UVs (uv: 6 floats). Texels are linear, packed as body_albedo
// reads them. U wraps, v clamps; v = 0 is the bottom row. texSize: width in the low 16 bits, height in the high 16.
float3 terrain_texture( const global uint* texels, const global float* uv, const uint texSize, const float u, const float v )
{
	const uint tw = texSize & 0xffff, th = texSize >> 16;
	const float w = 1 - u - v, tu = w * uv[0] + u * uv[2] + v * uv[4], tv = w * uv[1] + u * uv[3] + v * uv[5];
	const float x = (tu - floor( tu )) * tw - 0.5f, y = (1 - (tv - floor( tv ))) * th - 0.5f;
	const int x0 = (int)floor( x ), y0 = (int)floor( y );
	const float fx = x - x0, fy = y - y0;
	const uint xa = (uint)(x0 + (int)tw) % tw, xb = (uint)(x0 + 1 + (int)tw) % tw;
	const uint ya = (uint)clamp( y0, 0, (int)th - 1 ), yb = (uint)clamp( y0 + 1, 0, (int)th - 1 );
	return mix( mix( body_albedo( texels[xa + ya * tw] ), body_albedo( texels[xb + ya * tw] ), fx ),
		mix( body_albedo( texels[xa + yb * tw] ), body_albedo( texels[xb + yb * tw] ), fx ), fy );
}

// Nearest hit (anyHit false) or any hit closer than tmax, over hair primitives or triangles (tris true).
// Result: (t, u, -, primitive index (segments, triangles) or curve index (curve pieces)); .w = ~0 on a miss.
// With HAIR_STATS, .z holds node visits << 16 + primitive tests.
float4 trace_bvh( const global float4* nodes, const float3 O, const float3 D, const float tmax, const global float4* prims,
	const global float4* curves, const bool tris, const bool anyHit )
{
	const float3 rD = hair_rcp3( D ), rO = O * -rD;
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
			{
				if (tris) hit_tri( first + i, O, D, &hit, prims ); else
			#if HAIR_SEGMENTS
				hit_prim( first + i, O, X, Y, D, &hit, prims );
			#else
				hit_prim( first + i, O, D, &hit, prims, curves );
			#endif
			}
			if (anyHit && hit.x < tmax) return hit;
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


// Primary ray through pixel (x + jx, y + jy)
void primary_ray( const float x, const float y, const float4 eye, const float4 p0, const float4 p1, const float4 p2, float3* O, float3* D )
{
	const float u = x / get_global_size( 0 ), v = y / get_global_size( 1 );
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
	hits[x + y * get_global_size( 0 )] = HAIR_TRACE( O, D, 1e30f, false );
}

// Equirectangular sky lookup (RGB floats), oriented as in the foliage example
float3 sky_radiance( const global float* sky, const int w, const int h, const float3 D )
{
	float phi = atan2( D.z, D.x );
	if (phi < 0) phi += 2 * PI;
	const int u = min( (int)(w * phi * (0.5f / PI)), w - 1 ), v = min( (int)(h * acos( clamp( D.y, -1.0f, 1.0f ) ) * (1 / PI)), h - 1 );
	const uint i = (uint)(u + v * w) * 3;
	return (float3)(sky[i], sky[i + 1], sky[i + 2]);
}

// Cosine-weighted direction around N: N plus a uniform point on the unit sphere
float3 cosine_dir( const float3 N, uint* seed )
{
	const float z = 2 * RandomFloat( seed ) - 1, phi = 2 * PI * RandomFloat( seed ), r = sqrt( max( 0.0f, 1 - z * z ) );
	const float3 R = N + (float3)(r * cos( phi ), r * sin( phi ), z);
	const float l2 = dot( R, R );
	return l2 > 1e-12f ? R * rsqrt( l2 ) : N;
}

// Sky irradiance E(N): the sky's radiance times max(0, N.L), integrated over all directions L. The host precomputes it
// for the texel centres of an equirect map (rgb in xyz, oriented as the sky); bilinear lookup.
#ifndef HAIR_IRR_W
#define HAIR_IRR_W 64
#define HAIR_IRR_H 32
#endif
float3 sky_irradiance( const global float4* irr, const float3 N )
{
	float phi = atan2( N.z, N.x );
	if (phi < 0) phi += 2 * PI;
	const float fx = HAIR_IRR_W * phi * (0.5f / PI) - 0.5f, fy = HAIR_IRR_H * acos( clamp( N.y, -1.0f, 1.0f ) ) * (1 / PI) - 0.5f;
	const float x0 = floor( fx ), y0 = floor( fy ), ax = fx - x0, ay = fy - y0;
	const int xa = ((int)x0 + HAIR_IRR_W) % HAIR_IRR_W, xb = (xa + 1) % HAIR_IRR_W;
	const int ya = max( (int)y0, 0 ) * HAIR_IRR_W, yb = min( (int)y0 + 1, HAIR_IRR_H - 1 ) * HAIR_IRR_W;
	const float3 e0 = mix( irr[xa + ya].xyz, irr[xb + ya].xyz, ax ), e1 = mix( irr[xa + yb].xyz, irr[xb + yb].xyz, ax );
	return mix( e0, e1, ay );
}

// Sky light through an open cone around N that holds the share v of the cosine-weighted hemisphere (half angle
// asin( sqrt( v ) )). The host stores 4 maps after the full one, for v = 1, 1/2, 1/4, 1/8, each divided by its v;
// interpolated in log2( v ), then times v.
float3 sky_irradiance_cone( const global float4* irr, const float3 N, const float v )
{
	const float l = clamp( -log2( max( v, 1e-6f ) ), 0.0f, 3.0f ), l0 = floor( l );
	const global float4* m = irr + (1 + (int)l0) * HAIR_IRR_W * HAIR_IRR_H;
	const float3 e0 = sky_irradiance( m, N ), e1 = l0 < 3 ? sky_irradiance( m + HAIR_IRR_W * HAIR_IRR_H, N ) : e0;
	return v * mix( e0, e1, l - l0 );
}

// One path per pixel: jittered primary ray (bunny body, then hair up to the body), then up to HAIR_BOUNCES
// cosine-weighted diffuse bounces off opaque white tubes (hair) and the grey body.
// HAIR_LIGHTING: how a path vertex receives sky light.
//   0: the cosine-weighted bounce ray finds the sky; the last bounce is a shadow ray to the sky.
//   1: hair: the sky through the open cone of the hit's side of the piece (kernel Visibility bakes it), from the cone
//      irradiance maps; bounce rays carry light from other surfaces only. Body: the irradiance map, if the bounce ray
//      escapes. Much less noise in the first frames, but it converges to a slightly different image (tom-014).
// Accumulated while frame > 0.
#ifndef HAIR_BOUNCES
#define HAIR_BOUNCES 3
#endif
#ifndef HAIR_LIGHTING
#define HAIR_LIGHTING 0
#endif
#ifndef HAIR_SKYLIGHT
#define HAIR_SKYLIGHT 1.0f // scale on the sky as a light source; the sky seen directly is not scaled
#endif
#ifndef HAIR_ALBEDO
#define HAIR_ALBEDO 0.85f
#endif
// Shadow ray through body and hair (names as in the kernels below; L is used twice, so pass a variable)
#define HAIR_OCCLUDED( S, L ) ((hasMesh && trace_bvh( meshNodes, S, L, 1e30f, tris, curves, true, true ).x < 1e30f) || HAIR_TRACE( S, L, 1e30f, true ).x < 1e30f)
void kernel Render( global float4* accum, global uint* pixels, const uint frame, const global float4* nodes, const global float4* prims,
	const global float4* curves, const global float4* meshNodes, const global float4* tris, const int hasMesh, const global float* sky,
	const int skyW, const int skyH, const float exposure, const float4 eye, const float4 p0, const float4 p1, const float4 p2,
	const global float4* irr, const global uint* vis, const global uint* texels, const global float* uvs, const uint texSize )
{
	const uint x = get_global_id( 0 ), y = get_global_id( 1 ), pixelIdx = x + y * get_global_size( 0 );
	uint seed = WangHash( pixelIdx * 17 + frame * 1000003 + 1 );
	float3 O, D;
	primary_ray( x + RandomFloat( &seed ), y + RandomFloat( &seed ), eye, p0, p1, p2, &O, &D );
	float3 color = (float3)0, T = (float3)1, E = (float3)0; // E: the last vertex's sky light if its bounce ray escapes (HAIR_LIGHTING 1)
	for (int depth = 0;; depth++)
	{
		const float4 body = hasMesh ? trace_bvh( meshNodes, O, D, 1e30f, tris, curves, true, false ) : (float4)(1e30f, 0, 0, 0);
		const float4 hit = HAIR_TRACE( O, D, body.x, false );
		if (hit.x >= 1e30f)
		{
		#if HAIR_LIGHTING == 0
			color += T * sky_radiance( sky, skyW, skyH, D ) * (depth ? HAIR_SKYLIGHT : 1.0f);
		#else
			color += depth ? E : sky_radiance( sky, skyW, skyH, D );
		#endif
			break;
		}
		float3 N, P = O + hit.x * D, axisDir = (float3)0;
		if (hit.x < body.x)
		{
			// hair: normal from the axis point at the hit's u to the hit point
		#if HAIR_LIB
			float4 A, B;
			hair_piece_ends( as_uint( hit.w ), prims, curves, &A, &B );
			const float4 axis = mix( A, B, hit.y );
			axisDir = B.xyz - A.xyz;
		#elif HAIR_SEGMENTS
			const uint i = as_uint( hit.w );
			const float4 axis = mix( prims[2 * i], prims[2 * i + 1], hit.y );
		#else
			const uint curve = as_uint( hit.w );
			const float4 a = curves[curve * 4], b = curves[curve * 4 + 1], c = curves[curve * 4 + 2], d = curves[curve * 4 + 3];
			const float4 axis = curve_pos( a, b, c, d, hit.y );
		#endif
			N = normalize( P - axis.xyz );
			T *= HAIR_ALBEDO; // white hair, diffuse and opaque
		}
		else
		{
			// bunny body: geometric normal, facing the ray
			const uint i = as_uint( body.w );
			N = normalize( cross( tris[3 * i + 1].xyz - tris[3 * i].xyz, tris[3 * i + 2].xyz - tris[3 * i].xyz ) );
			if (dot( N, D ) > 0) N = -N;
			// albedo per vertex in w (body_albedo), interpolated with the hit's barycentrics; or from the texture (texels,
			// uvs: 6 floats per triangle) for a triangle whose first w has bits 30-31 = 10; grey 0.5 without either
			const uint a0 = as_uint( tris[3 * i].w );
			if ((a0 >> 30) == 2)
			{
			#ifdef HAIR_STATS
				T *= terrain_texture( texels, uvs + 6 * i, texSize, 0, 0 ); // .z holds the counters: the first vertex's UV
			#else
				T *= terrain_texture( texels, uvs + 6 * i, texSize, body.y, body.z );
			#endif
			}
			else if ((a0 >> 30) != 1) T *= 0.5f;
			else
			{
			#ifdef HAIR_STATS
				T *= body_albedo( a0 ); // .z holds the counters in a stats build
			#else
				const float u = body.y, v = body.z;
				T *= (1 - u - v) * body_albedo( a0 ) + u * body_albedo( as_uint( tris[3 * i + 1].w ) ) + v * body_albedo( as_uint( tris[3 * i + 2].w ) );
			#endif
			}
		}
		// cosine-weighted bounce; the cosine pdf cancels the Lambert term. The last one is a shadow ray to the sky.
		const float3 S = P + N * 1e-4f;
	#if HAIR_LIGHTING == 1
		if (hit.x < body.x)
		{
			// hair: the baked open share v of the hit's quarter of the piece (Visibility below), as a cone around the
			// piece's bent normal; then the bounce ray carries light from other surfaces only
			const uint pv = vis[as_uint( hit.w )];
			const float l2 = dot( axisDir, axisDir );
			const float3 Z = l2 > 0 ? axisDir * rsqrt( l2 ) : (float3)(0, 1, 0), X = rocap_ort1( Z ), Y = cross( Z, X ); // as in Visibility
			float phi = atan2( dot( N, Y ), dot( N, X ) );
			if (phi < 0) phi += 2 * PI;
			const float fb = phi * (2 / PI) - 0.5f, b0 = floor( fb );
			const uint i0 = ((int)b0 + 4) & 3, i1 = (i0 + 1) & 3;
			const float v = mix( (float)((pv >> (16 + 4 * i0)) & 15), (float)((pv >> (16 + 4 * i1)) & 15), fb - b0 ) * (1 / 15.0f);
			float3 bent = (float3)((float)(pv & 255), (float)((pv >> 8) & 255), 0) * (2 / 255.0f) - 1; // octahedral
			bent.z = 1 - fabs( bent.x ) - fabs( bent.y );
			const float t = max( -bent.z, 0.0f );
			bent.x += bent.x >= 0 ? -t : t, bent.y += bent.y >= 0 ? -t : t;
			color += T * (HAIR_SKYLIGHT / PI) * sky_irradiance_cone( irr, normalize( bent ), v );
			E = (float3)0;
		}
		else E = T * sky_irradiance( irr, N ) * (HAIR_SKYLIGHT / PI); // body: the bounce ray is its shadow ray
		const float3 L = cosine_dir( N, &seed );
		if (depth == HAIR_BOUNCES - 1)
		{
			if (hit.x >= body.x && !HAIR_OCCLUDED( S, L )) color += E;
			break;
		}
		O = S, D = L;
	#else
		const float3 L = cosine_dir( N, &seed );
		if (depth == HAIR_BOUNCES - 1)
		{
			if (!HAIR_OCCLUDED( S, L )) color += T * HAIR_SKYLIGHT * sky_radiance( sky, skyW, skyH, L );
			break;
		}
		O = S, D = L;
	#endif
	}
	const float4 sum = (frame ? accum[pixelIdx] : (float4)0) + (float4)(color, 1);
	accum[pixelIdx] = sum;
	const float3 c = pow( clamp( aces( exposure * sum.xyz / sum.w ), 0.0f, 1.0f ), (float3)(1 / 2.2f) );
	const int3 rgb = convert_int3( c * 255.0f );
	pixels[pixelIdx] = (rgb.x << 16) + (rgb.y << 8) + rgb.z;
}

// Baked sky visibility per hair piece (HAIR_LIGHTING 1): HAIR_VIS_RAYS shadow rays from points around the middle of
// piece first + id, cosine-weighted around the surface normal there. Packs the mean escaping direction, the bent normal
// (octahedral, bytes 0, 1), and the share that escapes per quarter of the circumference, 4 bits each (bits 16 + 4 b:
// normals at angles 90 b..90 b + 90 from X, in the X, Y frame of rocap_ort1).
#ifndef HAIR_VIS_RAYS
#define HAIR_VIS_RAYS 32 // a multiple of 4
#endif
#if HAIR_LIB
void kernel Visibility( global uint* vis, const uint first, const uint count, const global float4* nodes, const global float4* prims,
	const global float4* curves, const global float4* meshNodes, const global float4* tris, const int hasMesh )
{
	if (get_global_id( 0 ) >= count) return;
	const uint i = first + get_global_id( 0 );
	float4 A, B;
	hair_piece_ends( i, prims, curves, &A, &B );
	const float3 M = 0.5f * (A.xyz + B.xyz), axis = B.xyz - A.xyz;
	const float r = 0.5f * (A.w + B.w), l2 = dot( axis, axis );
	const float3 Z = l2 > 0 ? axis * rsqrt( l2 ) : (float3)(0, 1, 0), X = rocap_ort1( Z ), Y = cross( Z, X );
	uint seed = WangHash( i * 7 + 1 );
	float3 bent = (float3)0;
	uint open = 0, bins[4] = { 0, 0, 0, 0 };
	for (uint k = 0; k < HAIR_VIS_RAYS; k++)
	{
		const float phi = (2 * PI / HAIR_VIS_RAYS) * (k + RandomFloat( &seed )); // stratified around the fibre
		const float3 N = cos( phi ) * X + sin( phi ) * Y, S = M + N * (r + 1e-4f), L = cosine_dir( N, &seed );
		if (!HAIR_OCCLUDED( S, L )) open++, bent += L, bins[min( (uint)(phi * (4 / (2 * PI))), 3u )]++;
	}
	const float s = 15.0f * 4 / HAIR_VIS_RAYS;
	const float3 b = open ? normalize( bent ) : (float3)(0, 1, 0);
	float2 o = b.xy * (1 / (fabs( b.x ) + fabs( b.y ) + fabs( b.z ))); // octahedral
	if (b.z < 0) o = (1 - fabs( o.yx )) * (float2)(o.x >= 0 ? 1 : -1, o.y >= 0 ? 1 : -1);
	const uint2 q = convert_uint2( o * 127.5f + 127.5f );
	vis[i] = q.x | (q.y << 8) | ((uint)(bins[0] * s + 0.5f) << 16) | ((uint)(bins[1] * s + 0.5f) << 20) |
		((uint)(bins[2] * s + 0.5f) << 24) | ((uint)(bins[3] * s + 0.5f) << 28);
}
#endif
