// The OpenCL side of minimal_displaced_gpu.cpp: one thread per pixel traces a primary ray and a shadow ray through a
// BVH_Displaced and shades the pixel as minimal_displaced.cpp does. The traversal is kernels/traverse_displaced.cl
// (disp_trace, disp_trace_shadow, disp_normal, disp_shading_normal and the DispMesh with the class's GPU data); the
// host compiles that file first and this one after it, as one program, with BVH_Displaced::GPUOptions().

// The ball spins around the y axis: the rays turn the other way, into the ball's space (c, s: of minus the angle).
float3 Turn( float3 p, float c, float s ) { return (float3)( c * p.x + s * p.z, p.y, c * p.z - s * p.x ); }

// One thread per pixel of a quarter of the window (quarter: its corner, width and height): a primary ray, a shadow ray,
// Blinn-Phong with the colour texture (white when textured is 0); as minimal_displaced.cpp.
kernel void render( global const float4* nodes, global const uint* faceList, global const float4* corners, global const float4* faces,
	global const uint* boxes, global const float* map, global const uint* meta, global const uint* texels,
	global uint* pixels, uint2 texSize, uint4 quarter, uint textured, float4 eye, float4 topLeft, float4 topRight,
	float4 bottomLeft, float4 toLight, float2 cs )
{
	const uint qx = get_global_id( 0 ), qy = get_global_id( 1 );
	if (qx >= quarter.z || qy >= quarter.w) return; // the work-groups may reach past the quarter
	const DispMesh mesh = disp_mesh( nodes, faceList, corners, faces, boxes, map, meta );
	const DispMesh* m = &mesh;
	const uint x = quarter.x + qx, y = quarter.y + qy, width = 2 * quarter.z; // the window is two quarters wide
	const float u = (qx + 0.5f) / quarter.z, v = (qy + 0.5f) / quarter.w;
	const float3 pixel = topLeft.xyz + u * (topRight.xyz - topLeft.xyz) + v * (bottomLeft.xyz - topLeft.xyz);
	const float3 O = Turn( eye.xyz, cs.x, cs.y ), D = Turn( disp_normalize( pixel - eye.xyz ), cs.x, cs.y );
	const float4 hit = disp_trace( m, O, D, 1e30f, false ); // (t, u, v, base triangle)
	if (hit.x == 1e30f) { pixels[x + y * width] = 0; return; } // the black background
	const float3 Nm = disp_normal( m, hit, D ), P = O + hit.x * D, L = toLight.xyz;
	// smooth light: the micro-triangle normal with the base triangle's normal swapped for the interpolated vertex normal
	const float3 Ns = disp_shading_normal( m, hit, D );
	const uint c = as_uint( hit.w ) * 3;
	const float b0 = 1 - hit.y - hit.z;
	float light = fmax( 0.0f, disp_dot( Ns, L ) ), highlight = 0;
	if (light > 0 && as_uint( disp_trace_shadow( m, hit, P + 0.0001f * Nm, L, 1e30f ).w ) != ~0u) light = 0; // from the primary hit
	if (light > 0) highlight = pow( fmax( 0.0f, disp_dot( Ns, disp_normalize( L - D ) ) ), 60.0f );
	// the colour texture at the hit
	float2 uv = b0 * disp_UV( m, c ) + hit.y * disp_UV( m, c + 1 ) + hit.z * disp_UV( m, c + 2 );
	uv -= floor( uv );
	const uint tx = min( (uint)(uv.x * texSize.x), texSize.x - 1 ), ty = min( (uint)((1 - uv.y) * texSize.y), texSize.y - 1 );
	const uint t = texels[tx + ty * texSize.x];
	const float3 albedo = textured ? (float3)( (t >> 16) & 255, (t >> 8) & 255, t & 255 ) * (1 / 255.0f) : (float3)( 1 );
	const float3 color = (albedo * (0.3f + light) + (float3)( 0.8f * highlight )) * 255;
	pixels[x + y * width] = ((uint)fmin( color.x, 255.0f ) << 16) + ((uint)fmin( color.y, 255.0f ) << 8) + (uint)fmin( color.z, 255.0f );
}
