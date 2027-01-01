// The OpenCL side of demo_landscape_gpu.cpp: traces and shades one to six samples per pixel, and blends them with the previous picture.
// Per sample: a camera ray, which bounces off water; two maps tell where the sun shines. In a paused picture, rays to the sun do.

#define TINYBVH_TLAS 1
#define TINYBVH_FUNCTIONS_ONLY
#define TINYBVH_FILTER // calls tinybvh_filter below for each triangle that a ray hits
#define TINYBVH_TLAS_RECORD // there are too many triangles and instances for one 32-bit number
#include "../kernels/tinybvh.cl"

#define FAR 1e30f
#define SKY_DISTANCE 1e7f
#define PI 3.14159265f
#define LUMA (float3)( 0.25f, 0.5f, 0.25f ) // the weights of red, green and blue in the brightness
#define MATERIALS 256 // at the start of the data buffer; then the triangles, then the alpha bits
#define ALPHA 0x80000000u // these three are in Triangle::material
#define LEAF 0x40000000u
#define WATER 0x20000000u
#define CARD 0x10000000u
#define TO_SUN (float3)( 0.8780f, 0.4695f, 0.0927f )
#define SUN (float3)( 10.4f, 10.6f, 9.2f )
#define DEEP (float3)( 0.003f, 0.003f, 0.002f ) // the colour of the pond

struct Material { uint firstTexel, size, firstAlpha; float coat; }; // the host's struct Material
struct Triangle { uint uv[3], normal[3], material; float density; }; // the host's struct Triangle

const global struct Triangle* GetTriangle( const global uint* data, const uint i )
{
	return (const global struct Triangle*)(data + 4 * MATERIALS) + i;
}

float2 InPicture( const uint3 corners, const float u, const float v ) // 0..1, wrapping
{
	const half* h = (const half*)&corners;
	const float2 uv = (1 - u - v) * vload_half2( 0, h ) + u * vload_half2( 1, h ) + v * vload_half2( 2, h );
	return uv - floor( uv );
}
uint TexelIndex( const uint size, const uint3 corners, const float u, const float v ) // the nearest
{
	const int2 wh = (int2)( size & 0xffff, size >> 16 ), i = min( convert_int2( InPicture( corners, u, v ) * convert_float2( wh ) ), wh - 1 );
	return i.x + i.y * wh.x;
}
// The colour between the four texels around a point. Holes are 0 and don't count. A card's layers are squares, one above the other: stay in one.
float3 Between( const global uint* picture, const int2 wh, const float2 uv, const bool holes, const bool card )
{
	const float2 at = uv * convert_float2( wh ) - 0.5f, low = floor( at ), f = at - low;
	const int2 first = card ? (int2)( 0, min( (int)(uv.y * wh.y), wh.y - 1 ) / wh.x * wh.x ) : 0;
	float4 sum = 0;
	for (int k = 0; k < 4; k++)
	{
		int2 i = convert_int2( low ) + (int2)( k & 1, k >> 1 );
		i = card ? clamp( i, first, first + wh.x - 1 ) : (i + wh) % wh;
		const uint texel = picture[i.x + i.y * wh.x];
		const float3 c = convert_float3( as_uchar4( texel ).xyz ) / 255;
		if (!holes || texel) sum += (k & 1 ? f.x : 1 - f.x) * (k >> 1 ? f.y : 1 - f.y) * (float4)( c * c, 1 ); // squares: about linear
	}
	return pow( sum.xyz / max( sum.w, 1e-6f ), 1.1f );
}

// The alpha test: is the triangle solid at this point?
#ifdef TINYBVH_TRIANGLE_DATA // what it needs is in the triangle of the BVH: rays spend most of their time waiting for memory
bool tinybvh_filter( const float3 O, const float3 D, const uint first, const uint prim,
	const float t, const float u, const float v, global void* userData, const uint size, const uint4 leaf )
{
	if (leaf.w == 0) return true; // no holes
	const uint i = TexelIndex( size, leaf.xyz, u, v );
	return (((const global uint*)userData)[leaf.w + (i >> 5)] >> (i & 31)) & 1;
}
#else // 'first' is the first triangle of the mesh
bool tinybvh_filter( const float3 O, const float3 D, const uint first, const uint prim,
	const float t, const float u, const float v, global void* userData )
{
	const global uint* data = (const global uint*)userData;
	const global struct Triangle* tri = GetTriangle( data, first + prim );
	const uint material = tri->material;
	if (!(material & ALPHA)) return true;
	const global struct Material* m = (const global struct Material*)data + (material & 255);
	const uint i = TexelIndex( m->size, vload3( 0, tri->uv ), u, v );
	return (data[m->firstAlpha + (i >> 5)] >> (i & 31)) & 1;
}
#endif

float Random( uint* seed ) // 0..1
{
	*seed ^= *seed << 13, *seed ^= *seed >> 17, *seed ^= *seed << 5;
	return (*seed >> 8) * 5.9604645e-8f;
}

float3 Normal( const uint n ) // the host's PackNormal, the other way around
{
	const float2 f = (float2)( n & 0xffff, n >> 16 ) / 32767.5f - 1;
	const float z = 1 - fabs( f.x ) - fabs( f.y ), t = max( -z, 0.0f );
	return normalize( (float3)( f.x + (f.x >= 0 ? -t : t), f.y + (f.y >= 0 ? -t : t), z ) );
}

float3 Smooth( const global struct Triangle* tri, const float4 hit ) // the normal between those of the corners
{
	return (1 - hit.y - hit.z) * Normal( tri->normal[0] ) + hit.y * Normal( tri->normal[1] ) + hit.z * Normal( tri->normal[2] );
}
float3 ToWorld( const global struct Instance* instance, const float3 N )
{
	return normalize( N.x * instance->inv0.xyz + N.y * instance->inv1.xyz + N.z * instance->inv2.xyz );
}

struct Surface { float3 N, color; float coat; bool leaf, water, back; }; // back: hit from behind
// pixel: its size at the hit, in cm. The colour comes from the copy of the picture with texels of about that size; 0: from the picture itself.
struct Surface GetSurface( const global uint* data, const global uint* texels, const global struct Instance* instance, const float4 hit, const float3 D, const float pixel )
{
	struct Surface s;
	const global struct Triangle* tri = GetTriangle( data, instance->dummy + as_uint( hit.w ) ); // dummy: the mesh's first
	const uint material = tri->material;
	const global struct Material* m = (const global struct Material*)data + (material & 255);
	const bool card = (material & CARD) != 0;
	uint first = m->firstTexel, w = m->size & 0xffff, h = m->size >> 16;
	for (float level = pixel > 0 ? tri->density + log2( pixel * length( instance->inv0.xyz ) ) : 0; level > 0.5f && w > 1 && h > 1; level--)
		first += w * h * (card ? 2 : 1), w /= 2, h /= 2;
	const uint t = first + TexelIndex( w + (h << 16), vload3( 0, tri->uv ), hit.y, hit.z ), texel = texels[t];
	const float3 N = card ? Normal( texels[t + w * h] ) : Smooth( tri, hit );
	s.N = ToWorld( instance, N );
	s.back = dot( s.N, D ) > 0;
	if (s.back) s.N = -s.N;
	s.color = Between( texels + first, (int2)( w, h ), InPicture( vload3( 0, tri->uv ), hit.y, hit.z ), (material & ALPHA) != 0, card );
	s.leaf = card ? texel >> 24 & 1 : (material & LEAF) != 0;
	s.coat = card ? (texel >> 25) / 127.0f : m->coat;
	s.water = (material & WATER) != 0;
	return s;
}

float3 Sky( const global float4* sky, const float3 D )
{
	const int x = (int)((0.5f + atan2( D.z, D.x ) / (2 * PI)) * SKY_WIDTH), y = (int)(acos( clamp( D.y, -1.0f, 1.0f ) ) / PI * SKY_HEIGHT);
	return sky[clamp( x, 0, SKY_WIDTH - 1 ) + min( y, SKY_HEIGHT - 1 ) * SKY_WIDTH].xyz;
}

float3 Glint( const float3 N, const float3 D, const float roughness ) // of the sun on a clear coat: GGX and Schlick
{
	const float3 H = normalize( TO_SUN - D );
	const float a = roughness * roughness, a2 = a * a, nl = dot( N, TO_SUN ), nv = max( 0.02f, -dot( N, D ) ), nh = dot( N, H );
	const float d = nh * nh * (a2 - 1) + 1, F = 0.04f + 0.96f * pow( 1 - clamp( -dot( H, D ), 0.0f, 1.0f ), 5.0f );
	const float V = 0.5f / (nl * sqrt( nv * nv * (1 - a2) + a2 ) + nv * sqrt( nl * nl * (1 - a2) + a2 ));
	return a2 / (PI * d * d) * F * V * nl * SUN;
}

// All geometry is in one buffer of nodes and one of triangles; the layout in use finds them here.
#define SCENE tlas, instances, blasses, nodes, tris, nodes, tris, nodes, nodes
#if BLAS_HW_STACK
#define GROUP __attribute__(( reqd_work_group_size( HW_BVH_WORKGROUP_SIZE, 1, 1 ) ))
#define STACK __local uint hwStack[HW_BVH_WORKGROUP_SIZE * HW_BVH_STACK_ENTRIES];
#else
#define GROUP
#ifdef BVH2_LOCAL_STACK
#define STACK BLAS_LOCAL_STACK_DECL
#else
#define STACK
#endif
#endif
#define SCENE_PARAMS const global struct BVHNode* tlas, const global struct Instance* instances, const global struct BLASDesc* blasses, \
	const global float4* nodes, const global float4* tris, global uint* data

// Light that does not change, computed at the start: first how much of the sky each cell of a grid sees, 0..255.
#define GRID (int3)( 220, 92, 220 )
#define CELL (float3)( 50, 25, 50 )
#define GRID_CORNER (float3)( -5500, -250, -5500 )
void kernel GROUP fill_sky( SCENE_PARAMS, global uchar* grid, const int part ) // part: 0..84
{
	STACK
	const int id = get_global_id( 0 ), n = GRID.x * GRID.y * GRID.z;
	if (id >= n) return;
	uint seed = (id + part * n + 1) * 0x9e3779b1u;
	for (int i = 0; i < 4; i++) Random( &seed );
	const float3 cell = (float3)( id % GRID.x, id / GRID.x % GRID.y, id / (GRID.x * GRID.y) );
	const float x = Random( &seed ), y = Random( &seed ), z = Random( &seed ), a = 2 * PI * Random( &seed ), r2 = Random( &seed ), r = sqrt( r2 );
	const float3 O = GRID_CORNER + (cell + (float3)( x, y, z )) * CELL, D = (float3)( r * cos( a ), sqrt( 1 - r2 ), r * sin( a ) );
	if (!isoccluded_tlas( SCENE, O, D, native_recip( D ), ~0u, FAR BLAS_STACK_ARG, data )) grid[id] += 3;
}
float SkySeen( const global uchar* grid, const float3 P ) // between the centres of eight cells
{
	const float3 p = clamp( (P - GRID_CORNER) / CELL - 0.5f, (float3)( 0 ), convert_float3( GRID ) - 1.01f ), f = p - floor( p );
	const int x = (int)p.x, y = (int)p.y, z = (int)p.z;
	float sum = 0;
	for (int i = 0; i < 8; i++)
	{
		const int dx = i & 1, dy = i >> 1 & 1, dz = i >> 2;
		sum += grid[x + dx + (y + dy + (z + dz) * GRID.y) * GRID.x] * (dx ? f.x : 1 - f.x) * (dy ? f.y : 1 - f.y) * (dz ? f.z : 1 - f.z);
	}
	return sum / 255;
}
float3 SkyLight( const global float4* sky, const float3 N ) // the light on a surface that sees all of the sky
{
	const global float4* c = sky + SKY_WIDTH * SKY_HEIGHT; // the host put the light from +x, -x, +y, -y, +z and -z here
	return N.x * N.x * c[N.x < 0].xyz + N.y * N.y * c[2 + (N.y < 0)].xyz + N.z * N.z * c[4 + (N.z < 0)].xyz;
}
float3 FromSky( const global float4* sky, const global uchar* grid, const float3 P, const float3 N, const bool leaf )
{
	const float seen = SkySeen( grid, P + 12 * N ); // a leaf gets light on both sides, and its neighbours are closer than a cell
	return leaf ? 0.38f * seen * (SkyLight( sky, N ) + SkyLight( sky, -N )) : seen * SkyLight( sky, N );
}

// The light of the sun that a surface sends to the eye. What comes through a leaf is yellower, and brighter towards the sun.
float3 FromSun( const struct Surface s, const float3 D )
{
	const float c = dot( s.N, TO_SUN ), towards = max( dot( D, TO_SUN ), 0.0f );
	if (!s.leaf || c > 0) return (s.leaf ? 0.5f : 1) * max( c, 0.0f ) / PI * SUN * s.color;
	return (0.5f + 0.5f * towards * towards) * -c / PI * SUN * s.color * (float3)( 1.35f, 1.1f, 0.5f );
}

// Then the distance that the sun's rays travel, for surfaces that are far away.
#define SUN_SIZE 8192
#define SUN_CM 1.45f // per texel
#define SUN_RIGHT normalize( (float3)( TO_SUN.z, 0, -TO_SUN.x ) )
#define SUN_UP cross( TO_SUN, SUN_RIGHT )
// Close to the camera, shadows need finer texels. A second map, stored behind the first one, has them for a strip along
// the part of the path that is near the ground. The strip is turned 8 degrees, to follow the path.
#define SUN_NEAR 1200 // closer than this, the fine map is used
#define FINE_WIDTH 16384
#define FINE_HEIGHT 4096
#define FINE_CM 0.5f
#define FINE_RIGHT (0.99027f * SUN_RIGHT - 0.13917f * SUN_UP)
#define FINE_UP (0.13917f * SUN_RIGHT + 0.99027f * SUN_UP)
#define FINE_CENTER (float2)( 304, -164 )
void kernel GROUP fill_sun( SCENE_PARAMS, global float* sunMap, const int first )
{
	STACK
	const int id = first + get_global_id( 0 );
	const int fine = id - SUN_SIZE * SUN_SIZE; // below 0: a texel of the first map
	const float2 at = FINE_CENTER + FINE_CM * (float2)( fine % FINE_WIDTH - FINE_WIDTH / 2 + 0.5f, fine / FINE_WIDTH - FINE_HEIGHT / 2 + 0.5f );
	const float3 O = 20000 * TO_SUN + (fine >= 0 ? at.x * FINE_RIGHT + at.y * FINE_UP :
		SUN_CM * ((id % SUN_SIZE - SUN_SIZE / 2 + 0.5f) * SUN_RIGHT + (id / SUN_SIZE - SUN_SIZE / 2 + 0.5f) * SUN_UP));
	uint record;
	sunMap[id] = traverse_tlas( SCENE, O, -TO_SUN, native_recip( -TO_SUN ), ~0u, FAR BLAS_STACK_ARG, &record, data ).x;
}
#define SUN_RADIUS 0.0047f // seen from here
float2 OnSun( uint* seed ) // a random point on its disc
{
	const float r = SUN_RADIUS * sqrt( Random( seed ) ), a = 2 * PI * Random( seed );
	return (float2)( r * cos( a ), r * sin( a ) );
}
// How far from P, in cm, is what blocks the sun's ray that passes this many texels from it? 0: nothing does.
float Blocker( const global float* sunMap, const float3 P, const float2 offset )
{
	const int2 i = convert_int2_rtn( (float2)( dot( P, SUN_RIGHT ), dot( P, SUN_UP ) ) / SUN_CM + offset ) + SUN_SIZE / 2;
	if (i.x < 0 || i.y < 0 || i.x >= SUN_SIZE || i.y >= SUN_SIZE) return 0;
	const float distance = 20000 - dot( P, TO_SUN ) - sunMap[i.x + i.y * SUN_SIZE];
	return distance < 6 ? 0 : distance;
}
#ifndef SUNS
#define SUNS (STILL ? 1 : 4) // points on the sun per hit: far cheaper than more rays
#endif
bool OnMap( const float3 P ) { return max( fabs( dot( P, SUN_RIGHT ) ), fabs( dot( P, SUN_UP ) ) ) < SUN_SIZE / 2 * SUN_CM; }
bool InSun( const global float* sunMap, const float3 P, uint* seed )
{
	// The first look guesses the size of the shadow's soft edge, the second one uses it.
	const float2 s = OnSun( seed ), smooth = (float2)( Random( seed ), Random( seed ) ) * 2 - 1;
	const float distance = Blocker( sunMap, P, s * 1000 / SUN_CM );
	return Blocker( sunMap, P, s * (distance > 0 ? distance : 1000) / SUN_CM + smooth ) == 0;
}

// The same with the fine map, where there is one. c: how much the surface faces the sun.
float FineBlocker( const global float* sunMap, const float2 at, const float height )
{
	return max( height - sunMap[SUN_SIZE * SUN_SIZE + (int)at.x + (int)at.y * FINE_WIDTH], 0.0f );
}
bool InSunNear( const global float* sunMap, const float3 P, const float c, uint* seed )
{
	const float2 at = ((float2)( dot( P, FINE_RIGHT ), dot( P, FINE_UP ) ) - FINE_CENTER) / FINE_CM + (float2)( FINE_WIDTH / 2, FINE_HEIGHT / 2 );
	if (at.x < 20 || at.y < 20 || at.x > FINE_WIDTH - 20 || at.y > FINE_HEIGHT - 20) return InSun( sunMap, P, seed );
	// Within a texel, a surface that the sun's light only grazes has large differences in height: that must not become a shadow.
	const float slope = min( sqrt( max( 1 - c * c, 0.0f ) ) / max( fabs( c ), 0.01f ), 8.0f );
	const float height = 20000 - dot( P, TO_SUN ) - FINE_CM * (0.3f + 0.5f * slope);
	const float2 s = OnSun( seed ) / FINE_CM, smooth = (float2)( Random( seed ), Random( seed ) ) - 0.5f;
	float distance = FineBlocker( sunMap, at, height );
	if (distance == 0) distance = FineBlocker( sunMap, at + s * 1000, height );
	return FineBlocker( sunMap, at + clamp( s * (distance > 0 ? distance : 1000), -19.0f, 19.0f ) + smooth, height ) == 0;
}

// And last, the light from everything around: for each cell of another grid, from below and from above. w: the number of rays.
#define CELLS (int3)( 110, 46, 110 ) // of twice the size
float3 FromBelowAndAbove( const global float4* bounce, const float3 P, const float up ) // up: -1..1
{
	const float3 p = clamp( (P - GRID_CORNER) / (2 * CELL) - 0.5f, (float3)( 0 ), convert_float3( CELLS ) - 1.01f ), f = p - floor( p );
	const int x = (int)p.x, y = (int)p.y, z = (int)p.z;
	float4 sum = (float4)( 0, 0, 0, 1e-6f );
	for (int i = 0; i < 8; i++)
	{
		const int dx = i & 1, dy = i >> 1 & 1, dz = i >> 2;
		const global float4* b = bounce + 2 * (x + dx + (y + dy + (z + dz) * CELLS.y) * CELLS.x);
		sum += mix( b[0], b[1], 0.5f + 0.5f * up ) * (dx ? f.x : 1 - f.x) * (dy ? f.y : 1 - f.y) * (dz ? f.z : 1 - f.z);
	}
	return sum.xyz / sum.w;
}
void kernel GROUP fill_bounce( SCENE_PARAMS, const global uint* texels, const global float4* sky, const global uchar* grid, const global float* sunMap,
	const global float4* before, global float4* bounce, const int part ) // before: with one bounce less
{
	STACK
	const int id = get_global_id( 0 ), n = CELLS.x * CELLS.y * CELLS.z * 2, i = id >> 1;
	if (id >= n) return;
	uint seed = (id + part * n + 1) * 0x9e3779b1u, record = 0;
	for (int i = 0; i < 4; i++) Random( &seed );
	const float3 cell = (float3)( i % CELLS.x, i / CELLS.x % CELLS.y, i / (CELLS.x * CELLS.y) );
	const float x = Random( &seed ), y = Random( &seed ), z = Random( &seed ), a = 2 * PI * Random( &seed ), r2 = Random( &seed ), r = sqrt( r2 );
	const float3 O = GRID_CORNER + (cell + (float3)( x, y, z )) * 2 * CELL, D = (float3)( r * cos( a ), (id & 1 ? 1 : -1) * sqrt( 1 - r2 ), r * sin( a ) );
	const float4 hit = traverse_tlas( SCENE, O, D, native_recip( D ), ~0u, FAR BLAS_STACK_ARG, &record, data );
	float3 light = 0;
	if (hit.x < FAR)
	{
		const struct Surface s = GetSurface( data, texels, instances + record, hit, D, 0 );
		if (s.back && !s.leaf) return; // below the ground
		const float3 P = O + (hit.x * 0.99999f - 0.02f) * D;
		light = s.water ? DEEP : s.color * (FromSky( sky, grid, P, s.N, s.leaf ) + FromBelowAndAbove( before, P, s.leaf ? 0 : s.N.y ));
		if (!s.water && InSun( sunMap, P, &seed )) light += FromSun( s, D );
	}
	bounce[id] += (float4)( light, 1 );
}

// A thin haze, densest near the ground. w: the part of the light that gets through; xyz: the light that the haze adds, warmer towards the sun.
#define HAZE 0.000005f // the part that it takes per cm, at height 0
#define HAZE_HEIGHT 1500.0f // where it is e times thinner
#define SHAFTS 0.35f // how bright the sun makes the haze
#define SHAFT_POINTS 16 // per ray
float Shafts( const global float* sunMap, const float3 O, const float3 D, const float distance, const float first ) // the sun in the haze along a ray, from the sun map
{
	int lit = 0;
	for (int i = 0; i < SHAFT_POINTS; i++) lit += Blocker( sunMap, O + (i + first) * (distance / SHAFT_POINTS) * D, (float2)( 0, 0 ) ) == 0;
	const float part = (float)lit / SHAFT_POINTS, square = part * part;
	return SHAFTS * square * square * part; // not physics: the fifth power makes the shafts stand out
}
float4 Haze( const global float4* sky, const float3 O, const float3 D, const float distance, const float sun )
{
	const float k = D.y * distance / HAZE_HEIGHT, thickness = fabs( k ) < 0.001f ? 1 : (1 - exp( -k )) / k;
	const float haze = HAZE * distance * exp( -O.y / HAZE_HEIGHT ) * thickness, through = exp( -haze ), c = 1.36f - 1.2f * dot( D, TO_SUN );
	const float phase = 0.02f / (c * sqrt( c )); // Henyey and Greenstein, 0.6
	const float inSun = (1 - exp( -60 * haze )) * phase * sun; // far denser for the sun, or its shafts would not show close by
	return (float4)( inSun * SUN + (1 - through) * (float3)( 0.35f, 0.65f, 0.9f ) * SkyLight( sky, (float3)( 0, 1, 0 ) ), through );
}

// A camera is the host's struct Camera: s0..2 position, s3 zoom; s4..6 to the right, s7 exposure; s8..a up, sb focus; sc..e backward, sf the time on its path.
float3 Direction( const float16 camera, const float x, const float y ) // of the ray through a point on the screen
{
	return normalize( camera.s3 * ((2 * x - WIDTH) * camera.s456 + (HEIGHT - 2 * y) * camera.s89a) / HEIGHT - camera.scde );
}

// The koi touches the still water once in a round. From there a ring grows, gets lower and fades. This bends the water's normal N at P.
#define TOUCH_TIME 33.9f // these two: as in the host's AddKoi
#define TOUCH (float2)( 707, 3500 )
float3 Ring( const float3 N, const float3 P, const float time )
{
	const float t = time - TOUCH_TIME;
	if (t <= 0 || t >= 4) return N;
	const float2 v = P.xz - TOUCH;
	const float r = length( v ), wide = 3 + t, s = (r - 38 * t) / wide; // 38 cm per second
	if (fabs( s ) > 2.5f) return N;
	const float slope = 0.25f * (1 - t / 4) / (1 + 0.5f * t) * 2.3f * s * exp( -s * s ); // of a single crest
	return normalize( N + slope / max( r, 1.0f ) * (float3)( v.x, 0, v.y ) );
}

// Plants in the distance are drawn as three cards, and nearer by as layers of cards. Each frame makes the choice for four sets of
// instances, with other distances; a pixel uses another set each frame, so that the blending of frames makes one fade into the other.
struct Plant { float4 lo, hi; uint blas[4], first[4]; float4 rows[3], lean; }; // the host's struct Plant; lo.w: the size of a texel on the cards; hi.w: how much closer the layers start

// The wind: how far a plant leans in x and z, per cm of height. Gusts travel over the meadow, the way the leaves fall, and each plant sways
// in them at its own pace. All of it goes around a whole number of times in 64 seconds. It fades with the distance.
// A top moves up to 10% of the height, and up to 12 cm. The boxes have room for that: see Room on the host.
#define WIND (float2)( -0.942f, 0.336f )
float2 Lean( const global struct Plant* p, const float16 camera )
{
	const float3 at = 0.5f * (p->lo.xyz + p->hi.xyz);
	const float t = 2 * PI / 64 * camera.sf, along = dot( at.xz, WIND ), aside = at.x * WIND.y - at.z * WIND.x;
	const float gust = 0.5f + 0.25f * sin( along * (2 * PI / 900) - 18 * t ) + 0.25f * sin( (along + 0.6f * aside) * (2 * PI / 1700) - 11 * t ); // 0..1
	uint seed = (as_uint( at.x ) ^ as_uint( at.z ) * 0x9e3779b1u) | 1;
	for (int i = 0; i < 4; i++) Random( &seed );
	const float pace = 24 + floor( 16 * Random( &seed ) ), a = 2 * PI * Random( &seed ), b = 2 * PI * Random( &seed );
	const float2 lean = gust * (0.75f + 0.25f * sin( pace * t + a )) * WIND + 0.15f * (0.4f + 0.6f * gust) * sin( (pace - 7) * t + b ) * (float2)( WIND.y, -WIND.x );
	return min( 0.1f, 12 / (p->hi.y - p->lo.y) ) * (1 - smoothstep( 1500, 4000, length( at - camera.s012 ) )) * lean;
}

void kernel pick( global struct Plant* plants, global struct Instance* instances, const float16 camera, const float16 last, const float breeze, const float cardTexel, const float lightTexel )
{
	const int id = get_global_id( 0 );
	global struct Plant* p = plants + id % INSTANCES;
	const float distance = length( clamp( camera.s012, p->lo.xyz, p->hi.xyz ) - camera.s012 ), pixel = 2 * camera.s3 / HEIGHT * distance;
	const float size = p->lo.w / (pixel * (0.85f + 0.1f * (id / INSTANCES % 4)));
	const int version = size < cardTexel ? 2 : size < lightTexel * p->hi.w ? 1 : 0;
	instances[id].blasIdx = p->blas[version], instances[id].dummy = p->first[version];
	if (p->lo.w >= FAR || id >= 4 * INSTANCES) return; // a tree, for example. And the last four sets are the same plants without wind, for the shadows
	const float2 lean = breeze * Lean( p, camera );
	if (id < INSTANCES) p->lean = (float4)( lean, breeze * Lean( p, last ) );
	float4 rows[3] = { p->rows[0], p->rows[1], p->rows[2] };
	for (int i = 0; i < 3; i++) // the higher, the further it moves; the foot stays in its place
	{
		const float move = dot( rows[i].xz, lean );
		rows[i].y -= move, rows[i].w += move * p->lo.y;
	}
	instances[id].inv0 = rows[0], instances[id].inv1 = rows[1], instances[id].inv2 = rows[2];
}

#ifndef STILL
#define STILL 0 // 1: for a paused picture. That is a build of its own: its extra code would cost a moving picture time, also when it doesn't run
#endif
#define RAYS 2 // per pixel, in a paused picture and in one pass of a moving one. A noisy block of 8 x 4 pixels takes part in more passes
#define PASSES 3 // at most
// The camera's ray for sample n of a pixel, and which set of instances it meets: a sequence that covers all combinations evenly, from a
// random start. The second sample of a pass is half a pixel to the side and half a pixel down; the next passes go in between.
float3 CameraRay( const float16 camera, const int id, const int x, const int y, const int frame, const int n, uint* set )
{
	uint start = (x + y * WIDTH + 1) * 0x9e3779b1u;
	for (int i = 0; i < 4; i++) Random( &start );
	const uint sx = start, sy = (Random( &start ), start);
	const uint sz = (id / 32 + 1) * 0x9e3779b1u; // the same for 8 x 4 pixels: they run together on the GPU, and then meet the same plants
	const uint3 r = (uint)frame * (uint3)( 2541332149u, 3611208502u, 2360945575u ) + (uint3)( sx, sy, sz ) + n * 0x80000000u +
		(n < 2 ? (uint3)( 0, 0, 0 ) : n < 4 ? (uint3)( 0x40000000u, 0xc0000000u, 0x40000000u ) : (uint3)( 0x20000000u, 0x60000000u, 0xa0000000u ));
	*set = (r.z >> 30) * INSTANCES;
	return Direction( camera, x + r.x * 2.3283064e-10f, y + r.y * 2.3283064e-10f );
}
float3 InFront( const float3 O, const float3 D, const float t ) { return O + (t * 0.99999f - 0.02f) * D; } // of the surface; the unit is 1 cm

// Finds what the camera's rays hit, and where water reflects them, what is there. 'trace' does the shading. A kernel with only the rays needs
// far fewer registers, so that more of them run at the same time. hits and records: for each sample first the one, then the other.
#define PLACE( pixel, n, i ) ((pixel) + ((n) * 2 + (i)) * (int)get_global_size( 0 ))
void kernel GROUP find( SCENE_PARAMS, global float4* hits, global uint* records, const global uchar* rays,
	const float16 camera, const int frame, const int still )
{
	STACK
	const int id = get_global_id( 0 ), tile = id / 64, tiles = (WIDTH + 7) / 8, count = still ? RAYS : rays[id / 32];
	for (int j = 0; j < count; j++)
	{
		// 32 rays run together on the GPU, and wait for the slowest one. So they must be alike: they are all rays of one pixel, then
		// those of the next one, in the order of a Z. With four rays per pixel that makes 4 x 2 pixels.
		const int ray = id % 32 + j * 32, p = ray / count, n = ray % count;
		const int pixel = id / 32 * 32 + (p & 1) + (p >> 1 & 2) + (p >> 2 & 4) + (p << 2 & 8) + (p << 1 & 16);
		const int x = tile % tiles * 8 + pixel % 8, y = tile / tiles * 8 + pixel / 8 % 8;
		if (x >= WIDTH || y >= HEIGHT) continue;
		uint set, record = 0;
		float3 O = camera.s012, D = CameraRay( camera, id, x, y, frame, n, &set );
		for (int i = 0; i < 2; i++)
		{
			const float4 hit = traverse_tlas( tlas, instances + set, blasses, nodes, tris, nodes, tris, nodes, nodes, O, D, native_recip( D ), ~0u, FAR BLAS_STACK_ARG, &record, data );
			hits[PLACE( pixel, n, i )] = hit, records[PLACE( pixel, n, i )] = record;
			if (i || hit.x >= FAR) break;
			const global struct Instance* instance = instances + set + record;
			const global struct Triangle* tri = GetTriangle( data, instance->dummy + as_uint( hit.w ) );
			if (!(tri->material & WATER)) break;
			O = InFront( O, D, hit.x );
			const float3 N = Ring( ToWorld( instance, Smooth( tri, hit ) ), O, camera.sf );
			D -= 2 * dot( D, N ) * N;
		}
	}
}

// The light that arrives at O from direction D, and in w the distance that it travels. moved: how far the wind moved what it comes from, in x
// and z, back to the previous picture. In still water, a mirror image moves the same way.
float4 Sample( SCENE_PARAMS, const global uint* texels, const global float4* sky, const global uchar* grid, const global float* sunMap,
	const global float4* bounce, const float time, float3 O, float3 D, uint* seed, const float offset,
	const global float4* hits, const global uint* records, const int id, const int n, const float pixel, // pixel: its size at 1 cm
	const global struct Plant* plants, const global struct Instance* rest, float2* moved BLAS_STACK_PARAM )
{
	float3 light = 0, weight = 1;
	float distance = 0;
	for (int i = 0; i < 2; i++)
	{
		const float4 hit = hits[PLACE( id, n, i )];
		if (hit.x >= FAR) { light += weight * Sky( sky, D ), distance = SKY_DISTANCE; break; }
		const float4 haze = Haze( sky, O, D, hit.x, i ? 0 : Shafts( sunMap, O, D, hit.x, offset ) ); // no sun in the haze of a reflection
		light += weight * haze.xyz, weight *= haze.w;
		distance += hit.x; // in a reflection: to the mirror image, which moves with the camera like the real thing
		const struct Surface s = GetSurface( data, texels, instances + records[PLACE( id, n, i )], hit, D, STILL ? 0 : distance * pixel );
		const float3 N = s.N, P = InFront( O, D, hit.x );
		const global struct Plant* plant = plants + records[PLACE( id, n, i )];
		const float4 lean = (P.y - plant->lo.y) * plant->lean;
		const float3 Q = P - (float3)( lean.x, 0, lean.y ); // its place without wind: the light was computed there
		*moved = lean.zw - lean.xy;
		if (s.water)
		{
			if (i) { light += weight * DEEP; break; }
			const float3 W = Ring( N, P, time );
			const float c = -dot( D, W ), F = 0.017f + 0.983f * pow( 1 - clamp( c, 0.0f, 1.0f ), 5.0f );
			light += weight * (1 - F) * DEEP, weight *= F, O = P, D -= 2 * dot( D, W ) * W; // as in 'find'
			continue;
		}
		const float c = dot( N, TO_SUN );
		float lit = 0; // the part of the sun that shows
		if (c > 0 || s.leaf)
		{
			// While the camera moves, the maps are good enough: the fine one nearby, the other far away and in a reflection.
			// Outside the map all is sunny, also when the camera stands still: the trees in the back must not turn dark.
			const bool near = distance < SUN_NEAR * (1 + 0.4f * Random( seed )); // near and far mix over some metres
			if (!STILL || !OnMap( P )) for (int k = 0; k < SUNS; k++)
				lit += (near && !i ? InSunNear( sunMap, Q, c, seed ) : InSun( sunMap, Q, seed )) / (float)SUNS;
			else
			{
				const float2 sun = OnSun( seed );
				const float3 L = normalize( TO_SUN + sun.x * SUN_RIGHT + sun.y * SUN_UP );
				// Like on the map, the shadows are those of plants without wind: else they would jump when the camera stops.
				const float3 S = s.leaf ? Q - P + O + hit.x * D + 0.05f * TO_SUN : Q; // for a leaf: on its sunny side
				lit = !isoccluded_tlas( tlas, rest, blasses, nodes, tris, nodes, tris, nodes, nodes, S, L, native_recip( L ), ~0u, FAR BLAS_STACK_ARG, data );
			}
		}
		if (lit > 0)
		{
			light += lit * weight * FromSun( s, D );
			if (s.coat > 0 && c > 0) light += lit * weight * Glint( N, D, s.coat );
		}
		if (s.coat > 0) // the coat also mirrors a little of the sky
			light += weight * (0.04f + 0.3f * pow( 1 - clamp( -dot( D, N ), 0.0f, 1.0f ), 5.0f )) * FromSky( sky, grid, Q, D - 2 * dot( D, N ) * N, false );
		light += weight * s.color * (FromSky( sky, grid, Q, N, s.leaf ) + FromBelowAndAbove( bounce, Q, s.leaf ? 0 : N.y ));
		break;
	}
	return (float4)( light, distance );
}

float Shade( const float16 camera, const float3 color ) // its brightness, about as on the screen
{
	const float light = camera.s7 * 1.5f * dot( color, LUMA );
	return pow( light / (1 + light), 1 / 2.2f );
}

// noise: how much the samples of a pixel differ, the variance of one of them. Below 0: unknown, there is only one.
void kernel GROUP trace( SCENE_PARAMS, const global uint* texels, const global float4* sky, const global uchar* grid, const global float* sunMap,
	const global float4* bounce, global float4* samples, const global float4* hits, const global uint* records, const global uchar* rays, const float16 camera, const int frame, const int pass, global float* noise,
	const global struct Plant* plants, global half* motion ) // motion: 'moved' of the nearest sample
{
	STACK
	// in tiles of 8 x 8 pixels; those at the edge can stick out
	const int id = get_global_id( 0 ), tile = id / 64, tiles = (WIDTH + 7) / 8, x = tile % tiles * 8 + id % 8, y = tile / tiles * 8 + id / 8 % 8;
	if (x >= WIDTH || y >= HEIGHT) return;
	const int pixel = x + y * WIDTH, count = STILL ? RAYS : min( rays[id / 32] - pass * RAYS, RAYS );
	if (count <= 0) return;
	uint seed = (pixel + 1) * 0x9e3779b1u ^ (frame + 1) * 0x85ebca6bu ^ pass * 0xc2b2ae35u, set;
	for (int i = 0; i < 4; i++) Random( &seed );
	float3 sum = 0;
	float nearest = FAR, shade = 0, difference = 0; // between the two samples
	float2 move = 0;
	for (int n = 0; n < count; n++)
	{
		const float3 D = CameraRay( camera, id, x, y, frame, pass * RAYS + n, &set );
		// Where the points for the shafts start: spread evenly over neighbouring pixels, and over the samples of a pixel.
		float whole;
		const float offset = fract( 52.9829189f * fract( 0.06711056f * x + 0.00583715f * y, &whole ) + (uint)(frame * RAYS + n + pass * 5) * 2654435769u * 2.3283064e-10f, &whole );
		float2 moved = 0;
		const float4 s = Sample( tlas, instances + set, blasses, nodes, tris, data, texels, sky, grid, sunMap, bounce, camera.sf, camera.s012, D, &seed, offset, hits, records, id, pass * RAYS + n, 2 * camera.s3 / HEIGHT, plants, instances + set + 4 * INSTANCES, &moved BLAS_STACK_ARG );
		sum += s.xyz;
		if (s.w < nearest) nearest = s.w, move = moved;
		const float now = Shade( camera, s.xyz );
		difference = shade - now, shade = now;
	}
	const float variance = count > 1 ? 0.5f * difference * difference : pass ? noise[pixel] : -1;
	const float4 before = pass ? samples[pixel] : (float4)( 0, 0, 0, FAR ); // the average of the passes before this one
	samples[pixel] = (float4)( mix( before.xyz, sum / count, count / (float)(pass * RAYS + count) ), min( before.w, nearest ) );
	noise[pixel] = pass ? mix( noise[pixel], variance, 1.0f / (pass + 1) ) : variance;
	if (!pass || nearest < before.w) vstore_half2( move, pixel, motion );
}

#define SIMILAR 0.02f // how much the distances may differ
#define PARALLAX 0.5f // or how many pixels the motion of the camera moves two points apart
#define LONGEST 4 // frames in the average: more is smoother, but blurs
#define NOISY 0.01f // the variance of a sample from which a pixel is noisy
// Does the previous picture still show the same thing at this pixel? In grass, each sample hits another blade: old and new
// distances differ a lot, but if the camera hardly moves sideways, all of it is still in its place. parallax: how far a point
// at 1 cm moves on the screen.
bool Same( const float before, const float now, const float parallax )
{
	return fabs( before - now ) < SIMILAR * now || parallax * fabs( 1 / before - 1 / now ) < PARALLAX;
}
// The previous picture between its pixels, with a Catmull-Rom filter: blurs far less than a bilinear one. w: 0 if it shows something else,
// unless 'any' says that this does not matter.
float4 Sharp( const global float4* old, const float2 at, const float distance, const float parallax, const bool any )
{
	const float2 f = floor( at - 0.5f ), t = at - 0.5f - f;
	const float wx[4] = { t.x * (-0.5f + t.x * (1 - 0.5f * t.x)), 1 + t.x * t.x * (1.5f * t.x - 2.5f), t.x * (0.5f + t.x * (2 - 1.5f * t.x)), t.x * t.x * 0.5f * (t.x - 1) };
	const float wy[4] = { t.y * (-0.5f + t.y * (1 - 0.5f * t.y)), 1 + t.y * t.y * (1.5f * t.y - 2.5f), t.y * (0.5f + t.y * (2 - 1.5f * t.y)), t.y * t.y * 0.5f * (t.y - 1) };
	float4 sum = 0;
	float3 lo = 1e30f, hi = 0;
	for (int j = 0; j < 4; j++) for (int i = 0; i < 4; i++)
	{
		const float4 c = old[clamp( (int)f.x + i - 1, 0, WIDTH - 1 ) + clamp( (int)f.y + j - 1, 0, HEIGHT - 1 ) * WIDTH];
		if (!any && !Same( c.w, distance, parallax )) continue;
		sum += wx[i] * wy[j] * (float4)( c.xyz, 1 );
		if ((i == 1 || i == 2) && (j == 1 || j == 2)) lo = min( lo, c.xyz ), hi = max( hi, c.xyz ); // the four nearest pixels
	}
	return sum.w < 0.3f || lo.x > hi.x ? (float4)( 0 ) : (float4)( clamp( sum.xyz / sum.w, lo, hi ), 1 ); // no rings around bright pixels
}
// The average of a pixel and its neighbours. The more rays the pixel got (own), the more it counts itself: that keeps the picture sharp.
float3 Around( const global float4* samples, const int x, const int y, const int own )
{
	float4 sum = (own - 1) * (float4)( samples[x + y * WIDTH].xyz, 1 );
	for (int i = 0; i < 9; i++)
	{
		const int nx = clamp( x + i % 3 - 1, 0, WIDTH - 1 ), ny = clamp( y + i / 3 - 1, 0, HEIGHT - 1 );
		sum += (float4)( samples[nx + ny * WIDTH].xyz, 1 ) / (1.0f + abs( i % 3 - 1 ) + abs( i / 3 - 1 ));
	}
	return sum.xyz / sum.w;
}

// Against ghosts: keeps an old colour close to the samples around the pixel, within 1.5 standard deviations of their mean. After
// Marco Salvi, "An excursion in temporal supersampling". In YCoCg, brightness and two colour differences, after a simple tone curve.
float3 ToYCoCg( const float3 color )
{
	const float3 c = color / (1 + dot( color, LUMA ));
	return (float3)( dot( c, LUMA ), 0.5f * (c.x - c.z), 0.5f * c.y - 0.25f * (c.x + c.z) );
}
float3 Clamp( const global float4* samples, const float3 color, const int x, const int y, const float exposure )
{
	float3 sum = 0, squares = 0;
	for (int i = 0; i < 25; i++)
	{
		const int nx = clamp( x + i % 5 - 2, 0, WIDTH - 1 ), ny = clamp( y + i / 5 - 2, 0, HEIGHT - 1 );
		const float3 c = ToYCoCg( exposure * samples[nx + ny * WIDTH].xyz );
		sum += c, squares += c * c;
	}
	const float3 mean = sum / 25, range = 1.5f * sqrt( max( squares / 25 - mean * mean, (float3)( 0 ) ) );
	const float3 c = clamp( ToYCoCg( exposure * color ), mean - range, mean + range );
	return max( (float3)( c.x + c.y - c.z, c.x + c.z, c.x - c.y - c.z ), (float3)( 0 ) ) / (exposure * max( 1 - c.x, 0.01f ));
}

float3 Project( const float16 camera, const float3 v ) // v: seen from the camera; returns the place on the screen, and the depth
{
	const float z = -dot( v, camera.scde );
	return (float3)( 0.5f * ((float2)( dot( v, camera.s456 ), -dot( v, camera.s89a ) ) * HEIGHT / (z * camera.s3) + (float2)( WIDTH, HEIGHT )), z );
}

// Blends this frame's samples with the previous picture, moved along with the camera. 'old' and 'new'
// have the colour and the distance of each pixel; the counts say how many samples are in it.
void kernel resolve( const global float4* samples, const global float4* old, const global float* oldCount, global float4* new, global float* newCount,
	global float4* total, const global uchar* rays, global float* noise, const float16 camera, const float16 last, const int still, const global half* motion )
{
	const int pixel = get_global_id( 0 ), x = pixel % WIDTH, y = pixel / WIDTH;
	if (still) // the camera stands still for this many frames: the average of all their samples
	{
		const float4 s = samples[pixel], t = still == 1 ? s : (float4)( total[pixel].xyz + s.xyz, min( total[pixel].w, s.w ) );
		total[pixel] = t, newCount[pixel] = LONGEST;
		new[pixel] = (float4)( mix( old[pixel].xyz, t.xyz / still, 1 / max( 9.0f - still, 1.0f ) ), t.w ); // step by step in the first 8, to hide their noise
		return;
	}
	const float3 D = Direction( camera, x + 0.5f, y + 0.5f ), step = camera.s012 - last.s012;
	const float parallax = length( step - dot( step, D ) * D ) * HEIGHT / (2 * last.s3);
	// Where the point that this sample hit was in the previous picture.
	const float2 move = vload_half2( pixel, motion );
	const float3 v = camera.s012 + samples[pixel].w * D - last.s012 + (float3)( move.x, 0, move.y ), at = Project( last, v );
	const bool inside = at.z > 0 && at.x >= 0 && at.y >= 0 && at.x < WIDTH && at.y < HEIGHT;
	// If the samples in a pixel differ a lot, that is mostly grass, thinner than the pixel. Each frame hits other blades, so any old distance will do.
	const bool noisy = noise[pixel] > NOISY;
	const float4 history = inside ? Sharp( old, at.xy, length( v ), parallax, noisy ) : (float4)( 0 );
	const float count = history.w > 0 ? min( oldCount[(int)at.x + (int)at.y * WIDTH] + 1, (float)LONGEST ) : 1;
	const float3 before = history.w > 0 && (noisy || parallax > 100) ? Clamp( samples, history.xyz, x, y, camera.s7 ) : history.xyz; // turning makes no ghosts
	const int block = (x / 8 + y / 8 * ((WIDTH + 7) / 8)) * 2 + y / 4 % 2;
	const float3 now = count > 1 && !noisy ? samples[pixel].xyz : Around( samples, x, y, rays[block] ); // if noisy or without a history, the samples around the pixel help
	new[pixel] = (float4)( mix( before, now, 1 / count ), samples[pixel].w ), newCount[pixel] = count;
	if (noise[pixel] >= 0) return;
	// A pixel with one sample: if that differs from the history, or else from the pixels around it, more samples may be needed.
	const float difference = Shade( camera, samples[pixel].xyz ) - Shade( camera, history.w > 0 ? history.xyz : now );
	noise[pixel] = difference * difference;
}

// Depth of field, in one pass over the finished picture. After Dennis Gustafsson, "Bokeh depth of field in a single pass",
// https://blog.voxagon.se/2018/05/04/bokeh-depth-of-field-in-single-pass.html
// Then the exposure and the colours of the screen.
#define LENS 1.2f // the radius in cm
#define LARGEST 7 // disc, in pixels
#define DENSE 3 // samples per step of the spiral: with fewer, small discs show dots
float Disc( const float16 camera, const float distance ) // the size of a point's blur on the screen; sb: the focus distance
{
	return min( LENS * HEIGHT / (2 * camera.s3) * fabs( 1 / camera.sb - 1 / distance ), (float)LARGEST );
}
#define TILE 8 // more than LARGEST
#define TILES ((WIDTH + TILE - 1) / TILE)
// The largest disc in each tile, and how many rays per pixel the tile's upper and lower half get in the next frame. Half a tile is what
// runs together on the GPU. The noise that is left is about equal everywhere if the number of rays goes with the standard deviation of a
// sample; 'effort' says how many that are. The lens blurs, which hides noise. The noise of so few pixels is a rough guess, so those around count too.
#ifndef BORDER
#define BORDER 4
#endif
#define ACROSS (TILE + 2 * BORDER)
#define AREA (ACROSS * (TILE / 2 + 2 * BORDER))
void kernel discs( const global float4* picture, const global float* noise, global float* largest, global uchar* rays, const float16 camera, const float effort )
{
	const int id = get_global_id( 0 ), x = id % TILES * TILE, y = id / TILES * TILE;
	float disc = 0;
	for (int i = 0; i < TILE * TILE; i++)
		disc = max( disc, Disc( camera, picture[min( x + i % TILE, WIDTH - 1 ) + min( y + i / TILE, HEIGHT - 1 ) * WIDTH].w ) );
	for (int part = 0; part < 2; part++)
	{
		float variance = 0;
		for (int i = 0; i < AREA; i++)
		{
			const int2 at = (int2)( x + i % ACROSS, y + part * TILE / 2 + i / ACROSS ) - BORDER;
			const int pixel = clamp( at.x, 0, WIDTH - 1 ) + clamp( at.y, 0, HEIGHT - 1 ) * WIDTH;
			const float own = Disc( camera, picture[pixel].w );
			variance += noise[pixel] / (AREA * (1 + own * own));
		}
		rays[id * 2 + part] = clamp( (int)(effort * sqrt( variance ) + 0.5f), 1, RAYS * PASSES );
	}
	largest[id] = disc;
}
#if TO_TEXTURE
void kernel show( const global float4* picture, const global float* largest, write_only image2d_t image, const float16 camera )
#else
void kernel show( const global float4* picture, const global float* largest, global uint* image, const float16 camera )
#endif
{
	const int pixel = get_global_id( 0 ), x = pixel % WIDTH, y = pixel / WIDTH;
	const float4 center = picture[pixel];
	const float own = Disc( camera, center.w );
	float3 color = center.xyz;
	// How far to look: as far as the discs around this pixel reach.
	float reach = 0;
	for (int i = 0; i < 9; i++)
		reach = max( reach, largest[clamp( x / TILE + i % 3 - 1, 0, TILES - 1 ) + clamp( y / TILE + i / 3 - 1, 0, (HEIGHT - 1) / TILE ) * TILES] );
	const int count = min( (int)(DENSE * (reach + 0.5f) * (reach + 0.5f)) + 1, DENSE * LARGEST * LARGEST );
	// Samples on a spiral, one per pixel. A sample counts if its own disc reaches this pixel; if not, the average so far does.
	float2 a = (float2)( 1, 0 );
	for (int i = 1; i < count; i++)
	{
		a = (float2)( -0.73736888f * a.x - 0.67549029f * a.y, 0.67549029f * a.x - 0.73736888f * a.y ); // turns by the golden angle
		const float r = native_sqrt( (float)i / DENSE );
		const int sx = clamp( x + (int)round( r * a.x ), 0, WIDTH - 1 ), sy = clamp( y + (int)round( r * a.y ), 0, HEIGHT - 1 );
		const float4 s = picture[sx + sy * WIDTH];
		float disc = Disc( camera, s.w );
		if (s.w > center.w) disc = min( disc, 2 * own ); // what is behind a sharp edge stays behind it
		color += mix( color / i, s.xyz, smoothstep( r - 0.5f, r + 0.5f, disc ) );
	}
	color /= count;
	const float3 e = color * 1.5f * camera.s7 * (float3)( 1.16f, 1, 0.7f ); // the exposure and the white balance
	const float3 d = e * e / (e + 0.015f), c = select( d, 1 - 0.3f * exp( (0.7f - d) / 0.3f ), d > 0.7f ); // deeper shade, and bright colors fade to white
	const float3 screen = pow( c, 1 / 2.2f );
#if TO_TEXTURE
	write_imagef( image, (int2)( x, y ), (float4)( screen, 1 ) );
#else
	const uint3 rgb = convert_uint3( 255 * screen );
	image[pixel] = (rgb.x << 16) + (rgb.y << 8) + rgb.z;
#endif
}

// What moves: birds, butterflies, falling leaves and a koi. Between 'resolve' and 'discs', these two kernels draw it over the finished picture.
// This one runs only for the busy tiles. tlas and instances: of what moves. The points in a pixel are the same in each frame.
#define POINTS 8
#define POND -80.7f // the height of the water
#define MURKY (float3)( 0.03f, 0.029f, 0.043f ) // the part of the light that the water takes per cm
float3 Ripple( const float3 P, const float time ) // the normal of the water: three small waves, that go around a whole number of times in 64 seconds
{
	const float t = 2 * PI / 64 * time, a = 0.11f * P.x + 0.06f * P.z + 71 * t, b = 0.17f * P.z - 0.07f * P.x + 97 * t, c = 0.31f * P.x - 0.2f * P.z + 139 * t;
	return normalize( (float3)( 0.02f * cos( a ) + 0.012f * cos( c ), 1, 0.022f * cos( b ) - 0.01f * cos( c ) ) );
}
void kernel GROUP life( SCENE_PARAMS, const global uint* texels, const global float4* sky, const global uchar* grid, const global float* sunMap,
	const global float4* bounce, const global uint* busy, const global float4* picture, global float4* shown, const float16 camera )
{
	STACK
	const int id = get_global_id( 0 ), tile = busy[id / 64], tiles = (WIDTH + 7) / 8, x = tile % tiles * 8 + id % 8, y = tile / tiles * 8 + id / 8 % 8;
	if (x >= WIDTH || y >= HEIGHT) return;
	const float4 behind = picture[x + y * WIDTH];
	float3 sum = 0;
	float nearest = FAR, seen = 0; // seen: the part of the points where something moves in front of the rest
	bool sharp = false;
	for (int i = 0; i < POINTS; i++)
	{
		const float3 O = camera.s012, D = Direction( camera, x + (i + 0.5f) / POINTS, y + (i * 5 % POINTS + 0.5f) / POINTS );
		uint record = 0;
		float4 hit = traverse_tlas( SCENE, O, D, native_recip( D ), 1, FAR BLAS_STACK_ARG, &record, data );
		// Under water swims a koi. A ray that gets to the surface first bends there, and small waves bend it a little more.
		const float surface = D.y < 0 ? (POND - O.y) / D.y : FAR, distance = min( hit.x, surface );
		const bool under = surface < hit.x;
		const float3 W = O + distance * D;
		float3 R = D;
		float through = 1;
		if (under)
		{
			const float3 N = Ring( Ripple( W, camera.sf ), W, camera.sf );
			const float c = -dot( D, N ), k = 1 / 1.33f;
			R = k * D + (k * c - sqrt( 1 - k * k * (1 - c * c) )) * N, through = 0.983f - 0.983f * pow( 1 - clamp( c, 0.0f, 1.0f ), 5.0f );
			hit = traverse_tlas( SCENE, W, R, native_recip( R ), 2, FAR BLAS_STACK_ARG, &record, data );
		}
		if (hit.x >= FAR) continue;
		// Thin grass is in one frame's distances and not in the next: the pixels around this one tell how much of it is in front.
		float open = 0;
		for (int j = 0; j < 9; j++) open += picture[clamp( x + j % 3 - 1, 0, WIDTH - 1 ) + clamp( y + j / 3 - 1, 0, HEIGHT - 1 ) * WIDTH].w > distance ? 1 / 9.0f : 0;
		if (open == 0) continue;
		const struct Surface s = GetSurface( data, texels, instances + record, hit, R, 0 );
		const float3 P = under ? W + (float3)( 0, 2, 0 ) : W; // for the fish: the light that arrives at the water
		float3 light = s.color * (FromSky( sky, grid, P, s.N, s.leaf ) + FromBelowAndAbove( bounce, P, s.leaf ? 0 : s.N.y ));
		const float r = under ? 7 * sqrt( (i + 0.5f) / POINTS ) : 0; // the water makes the sunlight softer, and takes a part
		if (Blocker( sunMap, P + r * (float3)( cos( 2.4f * i ), 0, sin( 2.4f * i ) ), (float2)( 0, 0 ) ) == 0) light += (under ? 0.4f : 1) * FromSun( s, R );
		const float4 haze = Haze( sky, O, D, distance, Shafts( sunMap, O, D, distance, (i + 0.5f) / POINTS ) );
		// The water keeps its mirror image and its haze; the fish takes the place of the dark below, as far as the water lets its light through.
		light = under ? behind.xyz + haze.w * through * exp( -MURKY * (hit.x + 20) ) * (light - DEEP) : haze.xyz + haze.w * light;
		sharp |= !under && (instances[record].mask & 4);
		sum += open * light, nearest = min( nearest, distance + (under ? hit.x : 0) ), seen += open;
	}
	if (sharp) nearest = 1 / mix( 1 / camera.sb, 1 / nearest, 0.25f ); // the lens would hide the pattern on a butterfly's wings: a quarter of the blur
	if (seen > 0) shown[x + y * WIDTH] = (float4)( (sum + (POINTS - seen) * behind.xyz) / POINTS, seen * 2 > POINTS ? nearest : behind.w );
}

// Dust and tiny insects in the light of the sun. They fill a box that repeats in all directions; each one shows near the camera.
#define BOX 700.0f // cm
#define ROUND 64 // seconds; a speck then has moved a whole number of boxes, or is back
void kernel specks( const global float* sunMap, const global float4* picture, global float4* shown, const float16 camera )
{
	uint seed = (get_global_id( 0 ) + 1) * 0x9e3779b1u;
	for (int i = 0; i < 4; i++) Random( &seed );
	const float time = camera.sf / ROUND, a = Random( &seed ), b = Random( &seed ), c = Random( &seed ), d = Random( &seed ), e = Random( &seed ), f = Random( &seed ), size = Random( &seed );
	const bool insect = size > 0.8f; // these fly around; dust only drifts
	const float3 whole = round( (float3)( -1.4f + 1.5f * d, 1.2f * e - 0.7f, 1.6f * f - 0.8f ) ); // boxes per round
	const float3 often = round( insect ? 14 + 26 * (float3)( e, f, d ) : 3 + 5 * (float3)( e, f, d ) );
	const float3 P = BOX * ((float3)( a, b, c ) + time * whole) + (insect ? 22 : 12) * sin( 2 * PI * (time * often + (float3)( f, d, e )) );
	float3 v = P - camera.s012;
	v -= BOX * round( v / BOX );
	const float3 at = Project( camera, v );
	const float distance = length( v ), fade = smoothstep( 0.5f * BOX, 0.35f * BOX, distance ) * smoothstep( 20, 50, distance ) * smoothstep( 500, 300, camera.s1 + v.y );
	if (at.z < 10 || fade <= 0 || Blocker( sunMap, camera.s012 + v, (float2)( 0, 0 ) ) != 0) return;
	// A soft disc, as large as the lens makes it (half of that: large ones look like snow), and as bright as its size and its blur say.
	const float own = (insect ? 0.16f : 0.05f + 0.06f * size) * HEIGHT / (2 * camera.s3 * at.z), radius = max( 1.0f, own + 0.5f * Disc( camera, at.z ) );
	const float3 D = v / distance;
	const float towards = max( dot( D, TO_SUN ), 0.0f );
	const float cover = min( own * own / (radius * radius), 1.0f ) * fade;
	const float3 light = (0.4f + 1.6f * towards * towards * towards) * (insect ? 0.5f : 1) * SUN;
	const int r = (int)radius + 1;
	for (int j = -r; j <= r; j++) for (int i = -r; i <= r; i++)
	{
		const int x = (int)at.x + i, y = (int)at.y + j;
		if (x < 0 || y < 0 || x >= WIDTH || y >= HEIGHT || picture[x + y * WIDTH].w < distance) continue;
		const float part = cover * smoothstep( radius + 0.5f, 0, length( (float2)( x + 0.5f, y + 0.5f ) - at.xy ) );
		shown[x + y * WIDTH].xyz = mix( shown[x + y * WIDTH].xyz, light, part );
	}
}
