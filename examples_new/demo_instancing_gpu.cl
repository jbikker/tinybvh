// The OpenCL side of demo_instancing_gpu.cpp: traces and shades four rays per pixel, through the TLAS that the CPU makes.

#include "../kernels/tlasblas.cl" // traverse_tlas, isoccluded_tlas, and the normals of BVH_Displaced

#define PI 3.14159265f
#define FAR 1e30f
#define SHIP_SIZE 0.005f
#define RED (float3)( 1, 0.06f, 0.04f ) // the light of a shot
#define SUN (float3)( 3.6f, 3.5f, 3.3f )
#define TO_SUN (float3)( 0.8537f, 0.2988f, 0.4268f )
#define MOON_COLOR 8 // the textures 0..3 and 4..7 are for the ships: the colours, and roughness and metal
#define EARTH 9
#define SKY 10

struct Texture { uint first, width, height, levels; }; // the host's struct Texture
struct Vertex { float P[3], N[3], u, v; }; // the host's struct Vertex

float3 Texel( const uint t ) // the host's Pack, the other way around
{
	const float scale = as_float( ((t >> 27) + 103) << 23 ); // 2^(e - 24)
	return scale * (float3)( t & 511, (t >> 9) & 511, (t >> 18) & 511 );
}

// Texture k at (u, v), bilinear and wrapping. size: of a pixel, in uv; it selects the smaller versions of the texture.
float3 Sample( const global struct Texture* textures, const global uint* texels, const uint k, float u, float v,
	const float size )
{
	int w = textures[k].width, h = textures[k].height, first = textures[k].first;
	const int level = min( (int)(log2( max( 1.0f, size * w ) ) + 0.5f), (int)textures[k].levels - 1 );
	for (int i = 0; i < level; i++) first += w * h, w /= 2, h /= 2;
	u = u * w - 0.5f, v = v * h - 0.5f;
	const int x = (int)floor( u ), y = (int)floor( v );
	const int x0 = ((x % w) + w) % w, x1 = (x0 + 1) % w;
	const int y0 = first + ((y % h) + h) % h * w, y1 = first + (((y + 1) % h) + h) % h * w;
	return mix( mix( Texel( texels[x0 + y0] ), Texel( texels[x1 + y0] ), u - x ),
		mix( Texel( texels[x0 + y1] ), Texel( texels[x1 + y1] ), u - x ), v - y );
}

float3 ToUV( const float3 D ) // where direction D is on a map of a sphere
{
	return (float3)( 0.5f + atan2( D.z, D.x ) / (2 * PI), 0.5f - asin( clamp( D.y, -1.0f, 1.0f ) ) / PI, 0 );
}

float Noise( const float3 p ) // smooth, 0..1
{
	const float3 f = floor( p ), d = p - f, k = d * d * (3 - 2 * d);
	const int3 c = convert_int3( f );
	float sum = 0;
	for (int i = 0; i < 8; i++)
	{
		const int x = i & 1, y = (i >> 1) & 1, z = i >> 2;
		uint h = (uint)(c.x + x) * 73856093u ^ (uint)(c.y + y) * 19349663u ^ (uint)(c.z + z) * 83492791u;
		h = (h ^ (h >> 13)) * 1274126177u, h ^= h >> 16;
		sum += (x ? k.x : 1 - k.x) * (y ? k.y : 1 - k.y) * (z ? k.z : 1 - k.z) * (h & 0xffff) / 65535.0f;
	}
	return sum;
}

// A shot is two float4s: the position and the seconds that it has left, and its direction.
// The red light of the shots on a surface, without shadows.
float3 ShotLight( const global float4* shots, const float3 P, const float3 N )
{
	float sum = 0;
	for (int i = 0; i < SHOTS; i++) if (shots[i * 2].w > 0)
	{
		const float3 L = shots[i * 2].xyz - P;
		const float d2 = dot( L, L ) + 1e-5f;
		sum += 0.008f * max( 0.0f, dot( N, L ) ) / (d2 * sqrt( d2 ));
	}
	return sum * RED;
}

// The shots themselves: short glowing lines, at least a few pixels wide. t: the distance to the surface behind them.
float3 Glow( const global float4* shots, const float3 O, const float3 D, const float t, const float pixel )
{
	float sum = 0;
	for (int i = 0; i < SHOTS; i++) if (shots[i * 2].w > 0)
	{
		const float3 A = shots[i * 2 + 1].xyz, w = shots[i * 2].xyz - O; // the point on the line that is closest to the ray
		const float b = dot( D, A ), k = (b * dot( w, D ) - dot( w, A )) / (1.0001f - b * b);
		const float3 q = w + clamp( k, -0.03f, 0.0f ) * A;
		const float s = dot( q, D ), r = max( 0.001f, 1.2f * pixel * s );
		if (s < 0 || s > t) continue;
		const float3 d = q - s * D;
		const float f = r * r / (r * r + dot( d, d ));
		sum += 6 * f * f;
	}
	return sum * RED;
}

// The light where a ray hits nothing: the Earth or the stars.
float3 Background( const global struct Texture* textures, const global uint* texels, const float3 O, const float3 D,
	const float pixel )
{
	const float R = 3.67f; // the real size; the real distance is 221
	const float3 o = O - (float3)( -69, -3, -155 ); // far away and round: we don't need a BVH for it
	const float b = dot( o, D ), d = b * b - dot( o, o ) + R * R;
	if (d > 0 && b < 0)
	{
		const float3 N = (o + (-b - sqrt( d )) * D) / R, uv = ToUV( (float3)( N.x, N.y, -N.z ) );
		const float edge = pow( max( 0.0f, 1 + dot( N, D ) ), 3.0f ); // the blue air is at the edge
		const float3 air = edge * (float3)( 0.15f, 0.35f, 0.8f );
		const float3 c = Sample( textures, texels, EARTH, uv.x, uv.y, pixel * 170 / (2 * PI * R) ) + air;
		return c * SUN * (0.4f * max( 0.0f, dot( N, TO_SUN ) + 0.05f ));
	}
	const float3 uv = ToUV( D );
	return Sample( textures, texels, SKY, uv.x, uv.y, 0 );
}

uint Tone( const float q ) { return (uint)(255 * min( 1.0f, pow( q / (1 + 0.25f * q) * 1.15f, 1 / 2.2f ) )); }

// One thread per pixel. SCENE: what traverse_tlas wants first; the zeros are for BLAS types that we don't use.
#define SCENE tlas, instances, blasDesc, shipNodes, shipTris, 0, 0, 0, 0, moonData
kernel void render( const global struct BVHNode* tlas, const global struct Instance* instances,
	const global struct BLASDesc* blasDesc, const global float4* shipNodes, const global float4* shipTris,
	const global float4* moonData, const global struct Vertex* vertices, const global uint4* triangles,
	const global struct Texture* textures, const global uint* texels, const global float4* shots, global uint* pixels,
	const float4 eye, const float4 ahead, const float4 right, const float4 up, const int width, const int height )
{
#ifdef BVH2_LOCAL_STACK
	BLAS_LOCAL_STACK_DECL // AMD: a part of the traversal stack is in local memory
#endif
	// Each 64 threads trace a tile of 8 x 8 pixels: rays that stay together walk mostly the same nodes.
	const int id = get_global_id( 0 ), tile = id / 64, columns = width / 8;
	const int x = tile % columns * 8 + id % 8, y = tile / columns * 8 + id % 64 / 8;
	const float3 O = eye.xyz;
	const float zoom = eye.w, pixel = 2 / (zoom * height); // pixel: the size of a pixel at distance 1
	float3 sum = 0;
	for (int i = 0; i < 4; i++) // 4 rays per pixel
	{
		const float dx = (i & 1) * 0.5f + (i >> 1) * 0.25f + 0.125f, dy = (i >> 1) * 0.5f + (i & 1) * 0.25f + 0.125f;
		const float px = ((x + dx) * 2 - width) / height, py = 1 - (y + dy) / height * 2;
		const float3 D = normalize( zoom * ahead.xyz + px * right.xyz + py * up.xyz );
		const float4 hit = traverse_tlas( SCENE, O, D, 1 / D, ~0u, FAR BLAS_STACK_ARG );
		const float3 glow = Glow( shots, O, D, hit.x, pixel );
		if (hit.x == FAR) { sum += min( Background( textures, texels, O, D, pixel ) + glow, 2.0f ); continue; }
		const uint object = as_uint( hit.w ) >> INST_IDX_SHFT, prim = as_uint( hit.w ) & PRIM_IDX_MASK;
		const float3 P = O + hit.x * D, out = normalize( P );
		const float size = pixel * hit.x; // of the pixel, there
		float3 N, G, diffuse, F0 = 0, light; // G: the normal of the triangle; N: the one for the shading
		float rough = 1;
		if (object == 0) // the Moon; it is not moved or turned, so its space is the world
		{
			const float4 moonHit = (float4)( hit.xyz, as_float( prim ) );
			G = displaced_normal( blasDesc, moonData, moonHit, D ), N = displaced_shading_normal( blasDesc, moonData, moonHit, D );
			const float3 uv = ToUV( (float3)( out.x, out.y, -out.z ) );
			diffuse = Sample( textures, texels, MOON_COLOR, uv.x, uv.y, size / (2 * PI) );
			// Up close the maps are too coarse: add small bumps, but none that are smaller than a pixel.
			for (float f = 300, a = 0.45f; f < 60000 && f * size < 0.5f; f *= 2.3f, a *= 0.85f)
			{
				const float3 q = P * f;
				const float n = Noise( q ), e = 0.1f, k = a * min( 1.0f, 2 - 4 * f * size );
				const float3 ex = (float3)( e, 0, 0 ), ey = (float3)( 0, e, 0 ), ez = (float3)( 0, 0, e );
				const float3 slope = (float3)( Noise( q + ex ), Noise( q + ey ), Noise( q + ez ) ) - n;
				N -= (k / e) * (slope - dot( slope, N ) * N), diffuse *= 1 + 0.35f * k * (n - 0.5f);
			}
			N = normalize( N );
			light = diffuse * (ShotLight( shots, P, N ) + 0.012f);
		}
		else // a ship: interpolate the corners of the triangle, then turn the normals with the ship
		{
			const uint4 t = triangles[prim];
			const global struct Vertex* a = vertices + t.x, * b = vertices + t.y, * c = vertices + t.z;
			const float w = 1 - hit.y - hit.z;
			const float uvu = w * a->u + hit.y * b->u + hit.z * c->u, uvv = w * a->v + hit.y * b->v + hit.z * c->v;
			const float3 A = vload3( 0, a->P ), B = vload3( 0, b->P ), C = vload3( 0, c->P );
			const global struct Instance* ship = instances + instances[object].dummy;
			const float4 X = ship->inv0, Y = ship->inv1, Z = ship->inv2; // normals go back with the transpose of these
			const float3 n = w * vload3( 0, a->N ) + hit.y * vload3( 0, b->N ) + hit.z * vload3( 0, c->N ), g = cross( B - A, C - A );
			N = normalize( n.x * X.xyz + n.y * Y.xyz + n.z * Z.xyz ), G = normalize( g.x * X.xyz + g.y * Y.xyz + g.z * Z.xyz );
			if (dot( G, D ) > 0) G = -G;
			if (dot( N, G ) < 0) N = -N;
			const float3 color = Sample( textures, texels, t.w, uvu, uvv, size / (SHIP_SIZE * 5) );
			const float3 metal = Sample( textures, texels, t.w + 4, uvu, uvv, size / (SHIP_SIZE * 5) );
			diffuse = color * (1 - metal.z), F0 = 0.04f * (1 - metal.z) + metal.z * color, rough = max( 0.25f, metal.y );
			const float3 Q = w * A + hit.y * B + hit.z * C; // in the ship's own space
			const bool glows = Q.x < -1.7f && (Q.y - 0.25f) * (Q.y - 0.25f) + Q.z * Q.z < 0.15f * 0.15f; // the engine
			// Sunlight that comes back from the Moon, and a little from all sides.
			const float moonlight = 0.5f * max( 0.0f, dot( out, TO_SUN ) ) * (0.5f - 0.5f * dot( N, out ));
			light = (diffuse + F0) * (ShotLight( shots, P, N ) + moonlight + 0.03f);
			if (glows) light += (float3)( 0.6f, 1.4f, 3 );
		}
		const float d = dot( N, TO_SUN );
		if (d > 0 && !isoccluded_tlas( SCENE, P + (object ? 0.0001f : 0.0003f) * G, TO_SUN, 1 / TO_SUN, ~0u, FAR BLAS_STACK_ARG ))
		{
			const float3 H = normalize( TO_SUN - D ); // GGX highlights; none on the Moon
			const float h = max( 0.0f, dot( N, H ) ), r4 = rough * rough * rough * rough, q = h * h * (r4 - 1) + 1;
			light += SUN * (diffuse + F0 * (r4 / (4 * q * q))) * d;
		}
		sum += min( light + glow, 2.0f );
	}
	sum *= 0.25f;
	pixels[x + y * width] = (Tone( sum.x ) << 16) + (Tone( sum.y ) << 8) + Tone( sum.z );
}
