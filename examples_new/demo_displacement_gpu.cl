// The OpenCL side of demo_displacement_gpu.cpp: one thread per pixel traces one or four primary rays, each with mirror
// rays on the gold and a shadow ray for each of the two lights, and adds the light of the lamps along the walls (no shadow rays),
// the indirect light of the lightmaps, and the haze in the spotlight's beam, with shadows from a map. The host compiles this file after
// kernels/tlasblas.cl (traverse_tlas, isoccluded_tlas and the normals of BVH_Displaced) and the lamps' profile, as one program.

struct Material // the host's struct GPUMaterial
{
	float4 color, glow; // color.w: 1 for the gold
	uint texels, width, height; // the texture: its first texel and its size; width 0: no texture
	uint normals; // the first texel of its normal map, or 0
};

struct Triangle // the host's struct GPUTriangle; floats only, so there are no gaps between them
{
	float corners[21]; // three times the normal, uv, and uv in the lightmap
	float tangent[3], side; // the way u grows; side: -1 if the texture is mirrored
	uint material;
};
struct Light // a point light if position.w < 0, else a spotlight; its colours are the texture of material position.w
{
	float4 position, color, direction; // color.w: where the light starts; direction.w: the cosine at the edge of the cone
};

// The plate's normal, as PlateNormal in demo_displacement_gpu.cpp.
float3 PlateNormal( const float2 uv )
{
	const float PLATE = 2.2f, PITCH = PLATE / 12.4f, RADIUS = 0.39f * PITCH;
	const float x = (uv.x - 0.5f) * PLATE / PITCH, y = (uv.y - 0.5f) * PLATE / PITCH;
	const float row = round( y / 0.93f ), shift = ((int)row & 1) ? 0.0f : 0.5f, column = round( x - shift ) + shift;
	const float dx = (x - column) * PITCH / RADIUS, dy = (y - row * 0.93f) * PITCH / RADIUS, d2 = dx * dx + dy * dy;
	const bool sphere = fabs( column ) < 5.6f && fabs( row ) < 6.5f && d2 < 0.96f;
	return sphere ? (float3)( dx, dy, sqrt( 1 - d2 ) ) : (float3)( 0, 0, 1 );
}

// The texture at uv: bilinear, wrapping. w: the height, for the bark.
float4 Texel( const uint t ) { return convert_float4( (uint4)( (t >> 16) & 255, (t >> 8) & 255, t & 255, t >> 24 ) ) * (1 / 255.0f); }
float4 Lookup( const global struct Material* m, const global uint* t, float2 uv )
{
	const int w = m->width, h = m->height;
	uv = (uv - floor( uv )) * (float2)( w, h ) - 0.5f;
	const int2 i = convert_int2( floor( uv ) );
	const float2 f = uv - floor( uv );
	const int x0 = (i.x + w) % w, x1 = (i.x + 1) % w, y0 = (i.y + h) % h * w, y1 = (i.y + 1) % h * w;
	const float4 c0 = mix( Texel( t[x0 + y0] ), Texel( t[x1 + y0] ), f.x ), c1 = mix( Texel( t[x0 + y1] ), Texel( t[x1 + y1] ), f.x );
	return mix( c0, c1, f.y );
}

// The lightmap at uv, bilinear. Per texel: the indirect light, and the direction it comes from.
float3 Lightmap( const global half* texels, const uint2 size, const float2 uv, float3* from )
{
	const float2 p = clamp( uv * convert_float2( size ) - 0.5f, (float2)( 0 ), convert_float2( size - 1 ) ), f = p - floor( p );
	const uint i = (uint)p.x + (uint)p.y * size.x, right = f.x > 0 ? 1 : 0, up = f.y > 0 ? size.x : 0;
	const uint corner[4] = { i, i + right, i + up, i + right + up };
	const float weight[4] = { (1 - f.x) * (1 - f.y), f.x * (1 - f.y), (1 - f.x) * f.y, f.x * f.y };
	float4 light = 0, direction = 0;
	for (int k = 0; k < 4; k++) light += weight[k] * vload_half4( corner[k] * 2, texels ),
		direction += weight[k] * vload_half4( corner[k] * 2 + 1, texels );
	*from = direction.xyz;
	return light.xyz;
}

// Where direction L, away from the lamp, is in a square around the cone of a spotlight: x and y from 0 to 1.
float2 ConeUV( const global struct Light* l, const float3 L )
{
	const float3 A = l->direction.xyz, X = normalize( (float3)( -A.z, 0, A.x ) ), Y = cross( X, A );
	const float edge = l->direction.w;
	return (float2)( dot( L, X ), dot( L, Y ) ) * (0.5f * edge / (dot( L, A ) * sqrt( 1 - edge * edge ))) + 0.5f;
}

// The colour of a light in direction L, away from the lamp.
float3 LightColor( const global struct Light* l, const global struct Material* materials, const global uint* texels, const float3 L )
{
	if (l->position.w < 0) return l->color.xyz;
	if (dot( L, l->direction.xyz ) <= l->direction.w) return 0;
	const global struct Material* m = materials + (uint)l->position.w;
	const float3 t = Lookup( m, texels + m->texels, ConeUV( l, L ) ).xyz;
	return l->color.xyz * t * t;
}

// The lamps along the side walls, on the floor: they shine straight up, with 'profile' (see the .cpp file) for the intensity per
// 3 degrees. No shadow rays: the light stays in the aisles, under their vaults. A pixel only looks at the two lamps next to it.
float3 WallLamps( const global struct Light* row, const float3 P, const float3 N, const float3 Ns )
{
	const float first = floor( (P.x - row->position.x) / row->position.w ), side = P.z < 0 ? -1 : 1;
	float sum = 0;
	for (int i = 0; i < 2; i++)
	{
		const float k = first + i, x = row->position.x + k * row->position.w;
		if (k < 0 || k >= row->color.w || (side < 0 && fabs( x - row->direction.x ) < 1)) continue; // no lamp under the plate
		const float3 L = (float3)( x, row->position.y, side * row->position.z ) - P;
		const float dist = length( L ), angle = acos( min( -L.y / dist, 1.0f ) ) * (60 / 3.14159265f);
		if (angle >= 15 || dot( N, L ) <= 0) continue;
		const int a = (int)angle;
		sum += mix( profile[a], profile[a + 1], angle - a ) * max( 0.0f, dot( Ns, L ) ) / (dist * dist * dist);
	}
	return row->color.xyz * (sum * smoothstep( 3.6f, 4.6f, fabs( P.z ) ) * (1 - smoothstep( -8.4f, -7.9f, P.y )));
}

// Value noise in space, 0..1.
float Hash( const int3 p )
{
	uint n = p.x * 374761393u + p.y * 668265263u + p.z * 1440662683u;
	n = (n ^ (n >> 13)) * 1274126177u;
	return ((n ^ (n >> 16)) & 0xffffff) / 16777216.0f;
}
float Noise( const float3 p )
{
	const int3 i = convert_int3( floor( p ) );
	const float3 f = p - floor( p ), s = f * f * (3 - 2 * f);
	float4 c; // the four edges along x
	for (int k = 0; k < 4; k++) ((float*)&c)[k] = mix( Hash( i + (int3)( 0, k & 1, k >> 1 ) ), Hash( i + (int3)( 1, k & 1, k >> 1 ) ), s.x );
	return mix( mix( c.x, c.y, s.y ), mix( c.z, c.w, s.y ), s.z );
}

// Moss and water on the bark. Returns how wet it is; changes its colour (linear light) and the normal for shading.
float Weather( const float3 P, const float2 uv, const float height, const float3 base, float3* color, float3* Ns )
{
	// Water runs down in streaks: narrow around the limb and long along it. On a circle, so there is no seam.
	const float a = uv.x * 6.2831853f, limb = floor( uv.x ) * 7;
	const float3 around = (float3)( 6 * cos( a ), 6 * sin( a ), 1.6f * uv.y + limb );
	const float streak = 0.7f * Noise( around ) + 0.3f * Noise( around * (float3)( 2.7f, 2.7f, 3 ) ) - 0.12f * height;
	const float wet = smoothstep( 0.42f, 0.5f, streak );
	*color *= 1 - 0.78f * wet;
	// Moss: on what faces up, near the floor and in the hollows of the bark; dry and yellow at some of its edges.
	const float low = clamp( (-13.2f - P.y) / 2, 0.0f, 1.0f );
	// The place is bent by other noise, for ragged shapes, and the share of the fine noise varies: some edges are frayed.
	const float3 Q = P + 0.35f * ((float3)( Noise( 3.1f * P + 5 ), Noise( 3.1f * P + 23 ), Noise( 3.1f * P + 57 ) ) - 0.5f);
	const float frayed = 0.1f + 0.35f * Noise( 1.9f * P + 29 );
	const float patch = mix( 0.38f * Noise( 1.7f * Q ) + 0.62f * Noise( 4.9f * Q ), Noise( 14 * Q ), frayed );
	const float grow = patch + 0.16f * base.y + 0.08f * low + 0.3f * (0.5f - height) - 0.01f;
	const float moss = smoothstep( 0.59f, 0.63f, grow ), dry = (1 - smoothstep( 0.62f, 0.68f, grow )) * smoothstep( 0.42f, 0.6f, Noise( 2.6f * P + 9 ) );
	const float tuft = Noise( 90 * P ), fine = Noise( 210 * P );
	const float3 green = (float3)( 0.030f, 0.052f, 0.012f ) * (0.35f + 0.9f * tuft + 0.5f * fine), yellow = (float3)( 0.23f, 0.17f, 0.035f ) * (0.5f + 0.7f * fine);
	*color = mix( *color, mix( green, yellow, dry ), moss );
	const float3 rough = (float3)( tuft, Noise( 90 * P + 31 ), Noise( 90 * P + 67 ) ) - 0.5f;
	*Ns = normalize( mix( *Ns, base + 0.9f * rough, 0.75f * moss ) );
	return wet * (1 - moss);
}

#define VIGNETTE 0.35f // the part of the light that is lost in the corners of the picture
#define HAZE 0.004f // the part of the light that the haze takes away per meter
#define BEAM 0.017f // and the part of the spotlight's light that it scatters to the eye per meter
#define HAZE_SAMPLES 8 // per ray; with fewer, the pattern of the places shows

// The stretch of a ray inside the cone of a spotlight, up to distance 'end': from x to y, empty if x >= y.
float2 InCone( const global struct Light* l, const float3 O, const float3 D, const float end )
{
	// inside: dot( X, axis ) >= cosine * |X|, for X = O + t * D - tip; squared, that is a quadratic in t
	const float3 X = O - l->position.xyz, axis = l->direction.xyz;
	const float c2 = l->direction.w * l->direction.w, d = dot( D, axis ), x = dot( X, axis );
	const float a = d * d - c2, b = d * x - c2 * dot( D, X ), c = x * x - c2 * dot( X, X ), q = b * b - a * c;
	if (q <= 0) return a > 0 && d > 0 ? (float2)( 0, end ) : 0;
	const float r = sqrt( q ), t0 = (-b - r) / a, t1 = (-b + r) / a, near = min( t0, t1 ), far = max( t0, t1 );
	if (a > 0) return d > 0 ? (float2)( max( far, 0.0f ), end ) : (float2)( 0, min( near, end ) ); // one end is at infinity
	return x + 0.5f * (near + far) * d > 0 ? (float2)( max( near, 0.0f ), min( far, end ) ) : 0; // the other cone, behind the lamp
}

// tlasblas.cl's arguments: the pools of the BLAS types that this scene does not use are 0.
#define SCENE tlas, instances, blasDesc, alNodes, alTris, 0, 0, 0, 0, dispPool

// Runs once, at the start: the shadow map of the spotlight. Per texel of the square of ConeUV: how far the light gets.
kernel void shadows( const global struct BVHNode* tlas, const global struct Instance* instances,
	const global struct BLASDesc* blasDesc, const global float4* alNodes, const global float4* alTris,
	const global float4* dispPool, const global struct Light* lights, global float* shadowMap )
{
#ifdef BVH2_LOCAL_STACK
	BLAS_LOCAL_STACK_DECL // AMD: a part of the traversal stack is in local memory
#endif
	const uint id = get_global_id( 0 );
	const float3 A = lights[1].direction.xyz, X = normalize( (float3)( -A.z, 0, A.x ) ), Y = cross( X, A );
	const float edge = lights[1].direction.w, start = lights[1].color.w; // at the window
	const float2 p = ((float2)( id % SHADOWMAP + 0.5f, id / SHADOWMAP + 0.5f ) * (2.0f / SHADOWMAP) - 1) * (sqrt( 1 - edge * edge ) / edge);
	const float3 L = normalize( A + p.x * X + p.y * Y ); // the inverse of ConeUV
	shadowMap[id] = start + traverse_tlas( SCENE, lights[1].position.xyz + start * L, L, native_recip( L ), ~0u, 1e30f BLAS_STACK_ARG ).x;
}

kernel void render( const global struct BVHNode* tlas, const global struct Instance* instances,
	const global struct BLASDesc* blasDesc, const global float4* alNodes, const global float4* alTris,
	const global float4* dispPool, const global struct Material* materials, const global struct Triangle* triangles,
	const global uint* texels, const global struct Light* lights,
	const global half* lightTexels, const global float* shadowMap, global float4* sums, global uint* pixels,
	const float4 eye, const float4 ahead, const float4 right, const float4 up, const uint2 size, const uint2 lightSize, const uint frame,
	const uint samples )
{
#ifdef BVH2_LOCAL_STACK
	BLAS_LOCAL_STACK_DECL // AMD: a part of the traversal stack is in local memory
#endif
	// Each 32 threads trace a tile of 8 x 4 pixels: rays that stay together walk mostly the same nodes.
	const uint id = get_global_id( 0 ), tile = id / 32, columns = size.x / 8;
	const uint x = tile % columns * 8 + id % 8, y = tile / columns * 4 + id % 32 / 8;
	float4 total = frame == 0 ? 0 : sums[x + y * size.x]; // w: the number of samples
	for (uint k = 0; k < samples; k++)
	{
		// A spot in the pixel's 4 x 4 grid: another one each frame, or for four at once, one in each row and column.
		const uint spot = samples == 1 ? frame : (0xe871 >> (k * 4)) & 15;
		const float dx = ((spot & 3) + 0.5f) / 4, dy = ((spot >> 2) + 0.5f) / 4;
		const float px = (x + dx) / size.x * 2 - 1, py = (1 - (y + dy) / size.y * 2) * size.y / size.x;
		// Panini projection: 106 degrees wide, without stretched sides, and what is upright stays straight.
		float3 O = eye.xyz, D = normalize( (1 - 0.25f * px * px) * ahead.xyz + px * right.xyz + py * up.xyz ), first = D, through = 1, light = 0, P;
		// Follow the ray, over the gold mirrors, to the first other surface.
		float4 hit;
		float2 uv;
		uint object, prim; // prim: the base triangle
		const global struct Material* m;
		const global struct Triangle* tri;
		const global float* v; // its corners
		bool shade = false;
		float end = 0; // where the ray from the eye ends
		for (int bounce = 0; bounce < 5; bounce++)
		{
			hit = traverse_tlas( SCENE, O, D, native_recip( D ), ~0u, 1e30f BLAS_STACK_ARG );
			if (bounce == 0) end = hit.x;
			if (hit.x == 1e30f) break;
			object = as_uint( hit.w ) >> INST_IDX_SHFT, prim = as_uint( hit.w ) & PRIM_IDX_MASK;
			tri = triangles + blasDesc[object].dummy[4] + prim, m = materials + tri->material, v = tri->corners;
			uv = (1 - hit.y - hit.z) * vload2( 0, v + 3 ) + hit.y * vload2( 0, v + 10 ) + hit.z * vload2( 0, v + 17 );
			P = O + hit.x * D;
			shade = m->color.w == 0;
			if (shade) break;
			const float3 N = PlateNormal( uv ); // the exact normal of the spheres, not that of the micro-triangle
			const float d = min( 0.0f, dot( N, D ) );
			through *= m->color.xyz + (1 - m->color.xyz) * pown( 1 + d, 5 ); // Schlick: whiter at an angle
			O = P + 0.002f * N, D = normalize( D - 2 * d * N );
		}
		if (shade)
		{
			// Base: smooth over the base triangles; N: the surface, to start rays from; Ns: for shading, with the relief
			const float a = 1 - hit.y - hit.z, b = hit.y, c = hit.z;
			const float3 base = normalize( a * vload3( 0, v ) + b * vload3( 0, v + 7 ) + c * vload3( 0, v + 14 ) );
			float3 N = base, Ns = base, from;
			const float3 indirect = Lightmap( lightTexels, lightSize, a * vload2( 0, v + 5 ) + b * vload2( 0, v + 12 ) + c * vload2( 0, v + 19 ), &from );
			if (blasDesc[object].blasType == BLASTYPE_DISPLACED)
			{
				hit.w = as_float( prim );
				N = displaced_normal( blasDesc + object, dispPool, hit, D );
				Ns = displaced_shading_normal( blasDesc + object, dispPool, hit, D );
			}
			if (m->normals)
			{
				const float3 n = Lookup( m, texels + m->normals, uv ).xyz * 2 - 1, T = vload3( 0, tri->tangent );
				const float3 X = normalize( T - dot( N, T ) * N );
				Ns = normalize( n.x * X + n.y * tri->side * cross( N, X ) + n.z * N );
			}
			const float4 texel = m->width ? Lookup( m, texels + m->texels, uv ) : 0;
			float3 color = m->width ? texel.xyz * texel.xyz : m->color.xyz, gloss = 0; // squared: about linear light
			const bool leaf = m->glow.w > 0;
			const float wet = blasDesc[object].blasType == BLASTYPE_DISPLACED ? Weather( P, uv, texel.w, base, &color, &Ns ) : 0;
			// The indirect light, brighter or darker where the relief leans to or from where it comes from.
			float3 sum = indirect * max( 0.0f, dot( Ns, from ) / max( 0.3f, dot( base, from ) ) );
			if (leaf && dot( N, D ) > 0) N = -N, Ns = -Ns; // not at the edge of a column, where the smooth normal can also lean away
			// A leaf scatters light inside: soft on the lit side, and yellow-green on the other side, the thinner the brighter.
			// uv: along the leaf, and across it with the fold at 0. The veins are thick and pale, the edges thin.
			const float across = fabs( uv.y ), s = 6 * uv.x - 2.2f * across, rib = fabs( s - floor( s ) - 0.5f );
			const float vein = leaf ? max( 1 - smoothstep( 0.03f, 0.1f, across ), 0.6f * (1 - smoothstep( 0.02f, 0.1f, rib )) ) : 0;
			const float thick = 0.35f + 0.6f * (1 - across * across) + 0.9f * vein;
			const float3 through1 = exp( -thick * (float3)( 1.1f, 0.35f, 2.6f ) ) * (float3)( 2.4f, 1.6f, 1.2f );
			if (leaf) color = mix( color * (0.8f + 0.4f * Noise( 45 * P )), (float3)( 0.2f, 0.3f, 0.09f ), 0.6f * vein ), sum = indirect * (0.5f + 0.5f * through1);
			for (int i = 0; i < 2; i++) // the direct light of the point light and the spotlight
			{
				const global struct Light* l = lights + i;
				float3 L = l->position.xyz - P;
				L -= 0.002f * (dot( N, L ) < 0 ? -N : N); // to the side of the surface where the light is
				const float dist = length( L );
				L *= 1 / dist;
				float3 d = dot( N, L ) > 0 ? max( 0.0f, dot( Ns, L ) ) : 0;
				if (leaf)
				{
					const float c = dot( Ns, L ), ahead = max( 0.0f, dot( D, L ) ); // ahead: more light towards the lamp
					d = max( 0.0f, (c + 0.4f) / 1.4f ) * (c > 0 ? 1 : through1) + through1 * max( 0.0f, (0.3f - c) / 1.3f ) * (0.7f + 1.5f * ahead * ahead * ahead);
				}
				const float3 lamp = LightColor( l, materials, texels, -L ) / (dist * dist);
				if (d.x + d.y <= 0 || dist < l->color.w || lamp.x + lamp.y + lamp.z == 0) continue;
				// from the light to the surface: these rays all start in one place
				if (!isoccluded_tlas( SCENE, l->position.xyz - l->color.w * L, -L, native_recip( -L ), ~0u, dist - l->color.w BLAS_STACK_ARG ))
				{
					sum += d * lamp;
					if (wet > 0) gloss += lamp * (0.8f * wet * d.x * pow( max( 0.0f, dot( Ns, normalize( L - D ) ) ), 40 ));
				}
			}
			sum += WallLamps( lights + 2, P, N, Ns );
			light = through * (m->glow.xyz + color * sum + gloss);
		}
		// Haze: it dims what is behind it, and in the beam of the spotlight it scatters light to the eye. A few samples per
		// ray, at places in the beam that differ per ray and over 4 x 4 pixels.
		light *= exp( -HAZE * min( end, 50.0f ) );
		const float2 beam = InCone( lights + 1, eye.xyz, first, end );
		const uint px4 = x ^ y, order = (px4 & 1) * 8 + (y & 1) * 4 + (px4 & 2) + ((y & 2) >> 1); // a 4 x 4 Bayer pattern
		const float offset = (samples == 1 ? frame / 16.0f : k / 4.0f) + (order + 0.5f) / (samples == 1 ? 256 : 64);
		for (int i = 0; i < HAZE_SAMPLES && beam.x < beam.y; i++)
		{
			const float3 X = eye.xyz + mix( beam.x, beam.y, (i + offset) / HAZE_SAMPLES ) * first - lights[1].position.xyz;
			const float dist = length( X );
			const float3 L = X / dist;
			const int2 t = clamp( convert_int2( ConeUV( lights + 1, L ) * SHADOWMAP ), 0, SHADOWMAP - 1 );
			if (dist > lights[1].color.w && dist < shadowMap[t.x + t.y * SHADOWMAP])
				light += LightColor( lights + 1, materials, texels, L ) * (BEAM * (beam.y - beam.x) / (HAZE_SAMPLES * dist * dist));
		}
		total += (float4)( min( light, 1.5f ), 1 ); // 1.5 is white already: smoother edges around the windows
	}
	// the mean of all samples so far, a bit darker towards the corners, tone-mapped
	const float2 off = (float2)( x + 0.5f, y + 0.5f ) / convert_float2( size ) - 0.5f;
	const float3 c = total.xyz * (1.5f / total.w * (1 - VIGNETTE * 2 * dot( off, off ))), t = min( pow( c / (1 + 0.55f * c), 1 / 2.2f ), 1.0f ) * 255;
	sums[x + y * size.x] = total;
	pixels[x + y * size.x] = ((uint)t.x << 16) + ((uint)t.y << 8) + (uint)t.z;
}
