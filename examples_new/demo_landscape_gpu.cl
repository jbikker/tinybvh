// The OpenCL side of demo_landscape_gpu.cpp: traces and shades half of the pixels, and blends them with the previous picture.
// Per traced pixel: a camera ray and, near the camera, a ray to the sun; on water, the camera ray first bounces off.

#define TINYBVH_TLAS 1
#define TINYBVH_FUNCTIONS_ONLY
#define TINYBVH_FILTER // calls tinybvh_filter below for each triangle that a ray hits
#define TINYBVH_TLAS_RECORD // there are too many triangles and instances for one 32-bit number
#include "../kernels/tinybvh.cl"

#define FAR 1e30f
#define SKY_DISTANCE 1e7f
#define PI 3.14159265f
#define MATERIALS 256 // at the start of the data buffer; then the triangles, then the alpha bits
#define ALPHA 0x80000000u // these three are in Triangle::material
#define LEAF 0x40000000u
#define WATER 0x20000000u
#define CARD 0x10000000u
#define TO_SUN (float3)( 0.8780f, 0.4695f, 0.0927f )
#define SUN (float3)( 10.4f, 10.6f, 9.2f )
#define BOUNCE (float3)( 0.12f, 0.15f, 0.06f ) // the light from whatever a sky ray hits
#define DEEP (float3)( 0.010f, 0.009f, 0.004f ) // the colour of the pond

struct Material { uint firstTexel, size, firstAlpha; float coat; }; // the host's struct Material
struct Triangle { uint uv[3], normal[3], material, unused; }; // the host's struct Triangle

const global struct Triangle* GetTriangle( const global uint* data, const uint i )
{
	return (const global struct Triangle*)(data + 4 * MATERIALS) + i;
}

uint TexelIndex( const uint size, const global struct Triangle* tri, const float u, const float v ) // nearest, wrapping
{
	const global half* h = (const global half*)tri->uv;
	const float2 uv = (1 - u - v) * vload_half2( 0, h ) + u * vload_half2( 1, h ) + v * vload_half2( 2, h );
	const int2 wh = (int2)( size & 0xffff, size >> 16 ), i = min( convert_int2( (uv - floor( uv )) * convert_float2( wh ) ), wh - 1 );
	return i.x + i.y * wh.x;
}

// The alpha test: is the triangle solid at this point? 'first' is the first triangle of the mesh.
bool tinybvh_filter( const float3 O, const float3 D, const uint first, const uint prim,
	const float t, const float u, const float v, global void* userData )
{
	const global uint* data = (const global uint*)userData;
	const global struct Triangle* tri = GetTriangle( data, first + prim );
	const uint material = tri->material;
	if (!(material & ALPHA)) return true;
	const global struct Material* m = (const global struct Material*)data + (material & 255);
	const uint i = TexelIndex( m->size, tri, u, v );
	return (data[m->firstAlpha + (i >> 5)] >> (i & 31)) & 1;
}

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

// Then the distance that the sun's rays travel, for surfaces that are far away.
#define SUN_NEAR 1200 // closer than this, a ray looks for the sun
#define SUN_SIZE 8192
#define SUN_CM 1.45f // per texel
#define SUN_RIGHT normalize( (float3)( TO_SUN.z, 0, -TO_SUN.x ) )
#define SUN_UP cross( TO_SUN, SUN_RIGHT )
void kernel GROUP fill_sun( SCENE_PARAMS, global float* sunMap, const int first )
{
	STACK
	const int id = first + get_global_id( 0 );
	const float3 O = 20000 * TO_SUN + SUN_CM * ((id % SUN_SIZE - SUN_SIZE / 2 + 0.5f) * SUN_RIGHT + (id / SUN_SIZE - SUN_SIZE / 2 + 0.5f) * SUN_UP);
	uint record;
	sunMap[id] = traverse_tlas( SCENE, O, -TO_SUN, native_recip( -TO_SUN ), ~0u, FAR BLAS_STACK_ARG, &record, data ).x;
}
bool InSun( const global float* sunMap, const float3 P, uint* seed )
{
	const int x = (int)floor( dot( P, SUN_RIGHT ) / SUN_CM + 2 * Random( seed ) - 1 ) + SUN_SIZE / 2, y = (int)floor( dot( P, SUN_UP ) / SUN_CM + 2 * Random( seed ) - 1 ) + SUN_SIZE / 2;
	return x < 0 || y < 0 || x >= SUN_SIZE || y >= SUN_SIZE || sunMap[x + y * SUN_SIZE] > 20000 - dot( P, TO_SUN ) - 6;
}

// Each frame traces half of the pixels, as on a checkerboard; the next frame traces the other half.
#define COLUMNS (WIDTH / 2)
bool IsTraced( const int x, const int y, const int frame ) { return ((x + y + frame) & 1) == 0; }

// A camera is the host's struct Camera: s0..2 position, s3 zoom; s4..6 to the right, s7 exposure; s8..a up; sc..e backward.
float3 Direction( const float16 camera, const float x, const float y ) // of the ray through a point on the screen
{
	return normalize( camera.s3 * ((2 * x - WIDTH) * camera.s456 + (HEIGHT - 2 * y) * camera.s89a) / HEIGHT - camera.scde );
}

// Plants in the distance are drawn as three cards. Each frame makes the choice for four sets of instances, with other distances;
// a pixel uses another set each frame, so that the blending of frames makes one fade into the other.
struct Plant { float4 lo, hi; uint blas[2], first[2]; }; // the host's struct Plant; lo.w: the size of a texel on the cards
void kernel pick( const global struct Plant* plants, global struct Instance* instances, const float16 camera, const float cardTexel )
{
	const int id = get_global_id( 0 );
	const global struct Plant* p = plants + id % INSTANCES;
	const float distance = length( clamp( camera.s012, p->lo.xyz, p->hi.xyz ) - camera.s012 ), pixel = 2 * camera.s3 / HEIGHT * distance;
	const int card = p->lo.w < cardTexel * pixel * (0.85f + 0.1f * (id / INSTANCES));
	instances[id].blasIdx = p->blas[card], instances[id].dummy = p->first[card];
}

void kernel GROUP trace( SCENE_PARAMS, const global uint* texels, const global float4* sky, const global uchar* grid, const global float* sunMap,
	global float4* samples, const float16 camera, const int frame )
{
	STACK
	// in tiles of 8 x 8 pixels; those at the edge can stick out
	const int id = get_global_id( 0 ), tile = id / 64, tiles = (COLUMNS + 7) / 8;
	const int column = tile % tiles * 8 + id % 8, y = tile / tiles * 8 + id / 8 % 8, x = 2 * column + ((y + frame) & 1);
	if (column >= COLUMNS || y >= HEIGHT) return;
	const int pixel = x + y * WIDTH;
	uint seed = (pixel + 1) * 0x9e3779b1u ^ (frame + 1) * 0x85ebca6bu;
	for (int i = 0; i < 4; i++) Random( &seed );
	const float jitterX = Random( &seed ), jitterY = Random( &seed );
	instances += (int)(4 * Random( &seed )) * INSTANCES;
	float3 O = camera.s012, D = Direction( camera, x + jitterX, y + jitterY ), light = 0, weight = 1;
	float distance = 0;
	for (int bounce = 0; bounce < 2; bounce++)
	{
		uint record = 0;
		const float4 hit = traverse_tlas( SCENE, O, D, native_recip( D ), ~0u, FAR BLAS_STACK_ARG, &record, data );
		if (hit.x >= FAR) { light += weight * Sky( sky, D ), distance = SKY_DISTANCE; break; }
		distance += hit.x; // in a reflection: to the mirror image, which moves with the camera like the real thing
		const global struct Instance* instance = instances + record;
		const global struct Triangle* tri = GetTriangle( data, instance->dummy + as_uint( hit.w ) ); // dummy: the mesh's first
		const uint material = tri->material;
		const global struct Material* m = (const global struct Material*)data + (material & 255);
		const uint t = m->firstTexel + TexelIndex( m->size, tri, hit.y, hit.z ), texel = texels[t];
		const bool card = (material & CARD) != 0;
		float3 N = card ? Normal( texels[t + (m->size & 0xffff) * (m->size >> 16)] ) :
			(1 - hit.y - hit.z) * Normal( tri->normal[0] ) + hit.y * Normal( tri->normal[1] ) + hit.z * Normal( tri->normal[2] );
		N = normalize( N.x * instance->inv0.xyz + N.y * instance->inv1.xyz + N.z * instance->inv2.xyz ); // to the world
		if (dot( N, D ) > 0) N = -N;
		const float3 P = O + (hit.x * 0.99999f - 0.02f) * D; // just in front of the surface; the unit is 1 cm
		if (material & WATER)
		{
			if (bounce) { light += weight * 0.2f * BOUNCE; break; }
			const float c = -dot( D, N ), F = 0.017f + 0.983f * pow( 1 - clamp( c, 0.0f, 1.0f ), 5.0f );
			light = (1 - F) * DEEP, weight = F, O = P, D += 2 * c * N;
			continue;
		}
		const float3 color = pow( convert_float3( as_uchar4( texel ).xyz ) / 255, 2.2f );
		// The sun. A leaf passes half of the light on to its other side.
		const bool leaf = card ? texel >> 24 : (material & LEAF) != 0;
		const float c = dot( N, TO_SUN ), lit = leaf ? 0.5f * fabs( c ) : max( c, 0.0f );
		const float3 behind = P + 0.06f * D; // on the other side of a leaf
		const bool far = distance > SUN_NEAR * (1 + 0.4f * Random( &seed )); // the two mix over some metres
		if (lit > 0 && (far ? InSun( sunMap, P, &seed ) : !isoccluded_tlas( SCENE, c < 0 ? behind : P, TO_SUN, native_recip( TO_SUN ), ~0u, FAR BLAS_STACK_ARG, data )))
		{
			light += weight * lit / PI * SUN * color;
			if (m->coat > 0 && c > 0) light += weight * Glint( N, D, m->coat );
		}
		// The sky.
		const float3 fromSky = leaf ? 0.5f * (SkyLight( sky, N ) + SkyLight( sky, -N )) : SkyLight( sky, N );
		light += weight * color * mix( BOUNCE, fromSky, SkySeen( grid, P + 12 * N ) );
		break;
	}
	samples[pixel] = (float4)( light, distance );
}

#define SIMILAR 0.02f // how much the distances may differ
#define STILL 1.0f // where the picture moves less than this many pixels, any distance between those of the neighbours will do
#define LONGEST 16 // samples in the average
// The previous picture between its pixels, with a Catmull-Rom filter: blurs far less than a bilinear one.
float3 Sharp( const global float4* old, const float2 at, const float range, const float nearest, const float farthest )
{
	const float2 f = floor( at - 0.5f ), t = at - 0.5f - f;
	const float wx[4] = { t.x * (-0.5f + t.x * (1 - 0.5f * t.x)), 1 + t.x * t.x * (1.5f * t.x - 2.5f), t.x * (0.5f + t.x * (2 - 1.5f * t.x)), t.x * t.x * 0.5f * (t.x - 1) };
	const float wy[4] = { t.y * (-0.5f + t.y * (1 - 0.5f * t.y)), 1 + t.y * t.y * (1.5f * t.y - 2.5f), t.y * (0.5f + t.y * (2 - 1.5f * t.y)), t.y * t.y * 0.5f * (t.y - 1) };
	float3 sum = 0, lo = 1e30f, hi = 0, closest = 0;
	float total = 0, error = 1e30f;
	for (int j = 0; j < 4; j++) for (int i = 0; i < 4; i++)
	{
		const float4 c = old[clamp( (int)f.x + i - 1, 0, WIDTH - 1 ) + clamp( (int)f.y + j - 1, 0, HEIGHT - 1 ) * WIDTH];
		const float w = wx[i] * wy[j], e = fabs( c.w - range ) / range;
		if (e < error) error = e, closest = c.xyz;
		if (farthest == 0 ? e > SIMILAR : c.w < nearest * (1 - SIMILAR) || c.w > farthest * (1 + SIMILAR)) continue; // something else
		sum += w * c.xyz, total += w;
		if ((i == 1 || i == 2) && (j == 1 || j == 2)) lo = min( lo, c.xyz ), hi = max( hi, c.xyz ); // the four nearest pixels
	}
	return total < 0.3f || lo.x > hi.x ? closest : clamp( sum / total, lo, hi ); // no rings around bright pixels
}

float3 Project( const float16 camera, const float3 v ) // v: seen from the camera; returns the place on the screen, and the depth
{
	const float z = -dot( v, camera.scde );
	return (float3)( 0.5f * ((float2)( dot( v, camera.s456 ), -dot( v, camera.s89a ) ) * HEIGHT / (z * camera.s3) + (float2)( WIDTH, HEIGHT )), z );
}

// Blends this frame's samples with the previous picture, moved along with the camera. 'old' and 'new'
// have the colour and the distance of each pixel; the counts say how many samples are in it.
void kernel resolve( const global float4* samples, const global float4* old, const global float* oldCount, global float4* new, global float* newCount,
	const float16 camera, const float16 last, const int frame )
{
	const int pixel = get_global_id( 0 ), x = pixel % WIDTH, y = pixel / WIDTH;
	const bool traced = IsTraced( x, y, frame );
	const float3 D = Direction( camera, x + 0.5f, y + 0.5f );
	// This pixel shows something at about the distance of a traced neighbour. The best guess is the one that finds a point at
	// the same distance in the previous picture.
	float4 near = 0; // the average of the traced neighbours
	float error = 1e30f, distance = SKY_DISTANCE, expected = 0;
	float2 from = 0;
	for (int i = 0; i < 9; i++)
	{
		const int nx = x + i % 3 - 1, ny = y + i / 3 - 1;
		if (traced ? i != 4 : (nx < 0 || ny < 0 || nx >= WIDTH || ny >= HEIGHT || !IsTraced( nx, ny, frame ))) continue;
		const float4 s = samples[nx + ny * WIDTH];
		near += (float4)( s.xyz, 1 );
		if (near.w == 1) distance = s.w;
		const float3 v = camera.s012 + s.w * D - last.s012;
		const float range = length( v );
		const float3 at = Project( last, v );
		if (at.z <= 0) continue; // behind the previous camera
		const int ox = (int)floor( at.x ), oy = (int)floor( at.y );
		if (ox < 0 || oy < 0 || ox >= WIDTH || oy >= HEIGHT) continue;
		for (int j = 0; j < 9; j++)
		{
			const int qx = clamp( ox + j % 3 - 1, 0, WIDTH - 1 ), qy = clamp( oy + j / 3 - 1, 0, HEIGHT - 1 );
			const float d = old[qx + qy * WIDTH].w, e = fabs( d - range ) / range;
			if (e < error) error = e, from = at.xy, distance = s.w * d / range, expected = range;
		}
	}
	float nearest = 1e30f, farthest = 0;
	float lo = 1e30f, hi = 0;
	for (int i = 0; i < 9; i++)
	{
		const int nx = clamp( x + i % 3 - 1, 0, WIDTH - 1 ), ny = clamp( y + i / 3 - 1, 0, HEIGHT - 1 );
		if (IsTraced( nx, ny, frame )) lo = min( lo, samples[nx + ny * WIDTH].w ), hi = max( hi, samples[nx + ny * WIDTH].w );
	}
	const float3 at = Project( last, camera.s012 + lo * D - last.s012 );
	const int ox = (int)floor( at.x ), oy = (int)floor( at.y );
	if (at.z > 0 && ox >= 0 && oy >= 0 && ox < WIDTH && oy < HEIGHT && fast_distance( at.xy, (float2)( x + 0.5f, y + 0.5f ) ) < STILL)
	{
		error = 1e30f, nearest = lo, farthest = hi, from = at.xy, distance = old[ox + oy * WIDTH].w;
		for (int j = 0; j < 9; j++)
		{
			const float d = old[clamp( ox + j % 3 - 1, 0, WIDTH - 1 ) + clamp( oy + j / 3 - 1, 0, HEIGHT - 1 ) * WIDTH].w;
			if (d > lo * (1 - SIMILAR) && d < hi * (1 + SIMILAR)) error = 0;
		}
	}
	float3 color = near.xyz / near.w;
	float count = traced ? 1 : 0;
	if (error < SIMILAR)
	{
		const float3 history = Sharp( old, from, expected, nearest, farthest );
		count = min( oldCount[(int)from.x + (int)from.y * WIDTH] + count, (float)LONGEST );
		color = !traced ? history : mix( history, color, 1 / max( count, 1.0f ) );
	}
	else // new in view: less noise with the samples around it
	{
		float4 sum = 0;
		for (int i = 0; i < 25; i++)
		{
			const int nx = clamp( x + i % 5 - 2, 0, WIDTH - 1 ), ny = clamp( y + i / 5 - 2, 0, HEIGHT - 1 );
			if (IsTraced( nx, ny, frame )) sum += (float4)( samples[nx + ny * WIDTH].xyz, 1 ) * (i == 12 ? 4.0f : 1.0f / (abs( i % 5 - 2 ) + abs( i / 5 - 2 )));
		}
		color = sum.xyz / sum.w;
	}
	if (traced) distance = samples[pixel].w;
	new[pixel] = (float4)( color, distance ), newCount[pixel] = count;
}

// Depth of field, in one pass over the finished picture. After Dennis Gustafsson, "Bokeh depth of field in a single pass",
// https://blog.voxagon.se/2018/05/04/bokeh-depth-of-field-in-single-pass.html
// Then the exposure and the colours of the screen.
#define LENS 1.2f // the radius in cm
#define LARGEST 8 // disc, in pixels
float Disc( const float16 camera, const float distance ) // the size of a point's blur on the screen; sb: the focus distance
{
	return min( LENS * HEIGHT / (2 * camera.s3) * fabs( 1 / camera.sb - 1 / distance ), (float)LARGEST );
}
void kernel show( const global float4* picture, global uint* image, const float16 camera )
{
	const int pixel = get_global_id( 0 ), x = pixel % WIDTH, y = pixel / WIDTH;
	const float4 center = picture[pixel];
	const float own = Disc( camera, center.w );
	float3 color = center.xyz;
	// Samples on a spiral, one per pixel. A sample counts if its own disc reaches this pixel; if not, the average so far does.
	for (int i = 1; i < LARGEST * LARGEST; i++)
	{
		const float r = sqrt( (float)i ), a = i * 2.3999632f; // the golden angle
		const int sx = clamp( x + (int)round( r * cos( a ) ), 0, WIDTH - 1 ), sy = clamp( y + (int)round( r * sin( a ) ), 0, HEIGHT - 1 );
		const float4 s = picture[sx + sy * WIDTH];
		float disc = Disc( camera, s.w );
		if (s.w > center.w) disc = min( disc, 2 * own ); // what is behind a sharp edge stays behind it
		color += mix( color / i, s.xyz, smoothstep( r - 0.5f, r + 0.5f, disc ) );
	}
	color /= LARGEST * LARGEST;
	const float3 e = color * 1.2f * camera.s7 * (float3)( 1.12f, 1, 0.8f ); // the exposure and the white balance
	const float3 c = clamp( e * (2.51f * e + 0.03f) / (e * (2.43f * e + 0.59f) + 0.14f), 0.0f, 1.0f ); // a curve like that of film
	const uint3 rgb = convert_uint3( 255 * pow( c, 1 / 2.2f ) );
	image[pixel] = (rgb.x << 16) + (rgb.y << 8) + rgb.z;
}
