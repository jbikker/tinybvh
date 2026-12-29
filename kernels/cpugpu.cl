// tiny_bvh_cpugpu, GPU_ONLY build: the whole path tracer in one kernel, one thread per pixel.
// The same paths as the CPU's Generate and Shade (same random numbers in the same order), so the
// image matches the CPU_ONLY and HYBRID builds up to floating-point rounding.

#include "traverse.cl" // traverse(): nearest hit in the BVH_GPU layout

#define MAXDEPTH 4

uint WangHash( uint s ) { s = (s ^ 61) ^ (s >> 16), s *= 9, s = s ^ (s >> 4), s *= 0x27d4eb2d; return s ^ (s >> 15); }
float RandomFloat( uint* s ) { *s ^= *s << 13, *s ^= *s >> 17, *s ^= *s << 5; return (*s >> 8) * (1.0f / 16777216.0f); }
float3 CosineDir( const float3 N, uint* seed )
{
	const float z = 2 * RandomFloat( seed ) - 1, phi = 6.2831853f * RandomFloat( seed ), r = sqrt( max( 0.0f, 1 - z * z ) );
	return normalize( N + (float3)( r * cos( phi ), r * sin( phi ), z ) );
}
float3 Linear( const uint c, const global float* lut ) { return (float3)( lut[(c >> 16) & 255], lut[(c >> 8) & 255], lut[c & 255] ); }
float3 Sky( const float3 D, const global float* sky, const int skyW, const int skyH )
{
	float phi = atan2( D.z, D.x );
	if (phi < 0) phi += 6.2831853f;
	const int u = min( (int)(skyW * phi * 0.15915494f), skyW - 1 );
	const int v = min( (int)(skyH * acos( clamp( D.y, -1.0f, 1.0f ) ) * 0.31830989f), skyH - 1 );
	const global float* s = sky + (u + v * skyW) * 3;
	return (float3)( s[0], s[1], s[2] );
}

// mats: colour in xyz, w: texture index (-1: none) as int; balls: centre in xyz, radius in w, negative for a mirror
void kernel Render( global float4* accum, global uint* pixels, const uint spp, const float scale,
	const global struct BVHNode* nodes, const global float4* verts, const global float4* tris, const global float* uvs,
	const global uint* triMat, const global float4* mats, const global int* matBall, const global float4* balls,
	const global uint* texels, const uint texW, const uint texH, const global float* lut,
	const global float* sky, const int skyW, const int skyH, const float4 eye, const float4 p0, const float4 p1, const float4 p2 )
{
	const uint x = get_global_id( 0 ), y = get_global_id( 1 ), W = get_global_size( 0 ), H = get_global_size( 1 ), pixel = x + y * W;
	uint seed = WangHash( pixel * 7919 + spp * 104729 + 1 );
	const float u = (x + RandomFloat( &seed )) / W, v = (y + RandomFloat( &seed )) / H;
	float3 O = eye.xyz, D = normalize( p0.xyz + u * (p1.xyz - p0.xyz) + v * (p2.xyz - p0.xyz) - eye.xyz ), T = (float3)( 1 ), L = (float3)( 0 );
	for (uint depth = 0; depth < MAXDEPTH;)
	{
		const float4 hit = traverse( nodes, verts, 0, O, D, safe_rcp3( D ), 1e30f, 0 );
		if (hit.x >= 1e30f) { L = T * Sky( D, sky, skyW, skyH ); break; }
		const uint prim = as_uint( hit.w ), m = triMat[prim];
		const float3 P = O + hit.x * D;
		const int ball = matBall[m];
		if (ball >= 0)
		{
			const float4 b = balls[ball];
			const float r = fabs( b.w );
			const float3 N = normalize( P - b.xyz );
			if (++depth == MAXDEPTH) break;
			const bool specular = b.w < 0 || RandomFloat( &seed ) < 0.5f;
			T *= specular ? 0.95f : 0.8f;
			O = b.xyz + N * (r * 1.002f), D = specular ? D - 2 * dot( D, N ) * N : CosineDir( N, &seed );
			continue;
		}
		const float3 a = tris[prim * 3].xyz, bb = tris[prim * 3 + 1].xyz, c = tris[prim * 3 + 2].xyz;
		float3 N = normalize( cross( bb - a, c - a ) );
		if (dot( N, D ) > 0) N = -N;
		float3 albedo = mats[m].xyz;
		if (as_int( mats[m].w ) >= 0) // bilinear texture fetch, as Albedo() on the CPU; one texture
		{
			const global float* q = uvs + prim * 6;
			const float w = 1 - hit.y - hit.z, tu = w * q[0] + hit.y * q[2] + hit.z * q[4], tv = w * q[1] + hit.y * q[3] + hit.z * q[5];
			const float fx0 = (tu - floor( tu )) * texW - 0.5f, fy0 = (1 - (tv - floor( tv ))) * texH - 0.5f;
			const int x0 = (int)floor( fx0 ), y0 = (int)floor( fy0 );
			const float fx = fx0 - x0, fy = fy0 - y0;
			const uint xa = (uint)(x0 + (int)texW) % texW, xb = (uint)(x0 + 1 + (int)texW) % texW;
			const uint ya = (uint)clamp( y0, 0, (int)texH - 1 ), yb = (uint)clamp( y0 + 1, 0, (int)texH - 1 );
			albedo *= (Linear( texels[xa + ya * texW], lut ) * (1 - fx) + Linear( texels[xb + ya * texW], lut ) * fx) * (1 - fy) +
				(Linear( texels[xa + yb * texW], lut ) * (1 - fx) + Linear( texels[xb + yb * texW], lut ) * fx) * fy;
		}
		T *= albedo;
		if (++depth == MAXDEPTH) break;
		O = P + N * 0.002f, D = CosineDir( N, &seed );
	}
	const float4 sum = accum[pixel] + (float4)( L, 0 );
	accum[pixel] = sum;
	const float3 c = sum.xyz * scale; // ACES (Narkowicz), then gamma, as on the CPU
	const float3 t = (c * (2.51f * c + 0.03f)) / (c * (2.43f * c + 0.59f) + 0.14f);
	const uint3 o = convert_uint3( pow( clamp( t, 0.0f, 1.0f ), 1 / 2.2f ) * 255.0f + 0.5f );
	pixels[pixel] = (o.x << 16) | (o.y << 8) | o.z;
}
