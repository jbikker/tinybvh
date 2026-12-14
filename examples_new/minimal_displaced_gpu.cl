// The OpenCL side of minimal_displaced_gpu.cpp: one thread per pixel traces a primary ray and a shadow ray through a
// BVH_Displaced and shades the pixel as minimal_displaced.cpp does. The traversal is kernels/traverse_displaced.cl
// (disp_trace, disp_normal and the DispMesh with the class's GPU data); the host compiles that file first and this one
// after it, as one program, with BVH_Displaced::GPUOptions().
#pragma OPENCL FP_CONTRACT OFF // the shading in the CPU's floats too (traverse_displaced.cl turns it back on at its end)

// The ball spins around the y axis: the rays turn the other way, into the ball's space (c, s: of minus the angle).
float3 Turn( float3 p, float c, float s ) { return (float3)( c * p.x + s * p.z, p.y, c * p.z - s * p.x ); }

// One thread per pixel: a primary ray, a shadow ray, Blinn-Phong with the colour texture; as minimal_displaced.cpp.
kernel void render( global const float4* nodes, global const uint* faceList, global const float4* corners, global const float4* faces,
	global const uint* subs, global const uchar* ranges, global const float* map, global const uint* meta, global const uint* texels,
	global uint* pixels, uint2 texSize, float4 eye, float4 topLeft, float4 topRight, float4 bottomLeft, float4 toLight, float2 cs )
{
	const DispMesh mesh = disp_mesh( nodes, faceList, corners, faces, subs, ranges, map, meta );
	const DispMesh* m = &mesh;
	const uint x = get_global_id( 0 ), y = get_global_id( 1 ), width = get_global_size( 0 );
	const float u = (x + 0.5f) / width, v = (y + 0.5f) / get_global_size( 1 );
	const float3 pixel = topLeft.xyz + u * (topRight.xyz - topLeft.xyz) + v * (bottomLeft.xyz - topLeft.xyz);
	const float3 O = Turn( eye.xyz, cs.x, cs.y ), D = Turn( disp_normalize( pixel - eye.xyz ), cs.x, cs.y );
	const float4 hit = disp_trace( m, O, D, 1e30f, false ); // (t, u, v, base triangle)
	if (hit.x == 1e30f) { pixels[x + y * width] = 0; return; } // the black background
	const float3 Nm = disp_normal( m, hit, D ), P = O + hit.x * D, L = toLight.xyz;
	// smooth light: tilt the micro-triangle normal by the interpolated vertex normal minus the base triangle's normal
	const uint c = as_uint( hit.w ) * 3;
	const float b0 = 1 - hit.y - hit.z;
	const float3 N0 = disp_normalize( disp_dir( m, c ) ), N1 = disp_normalize( disp_dir( m, c + 1 ) ), N2 = disp_normalize( disp_dir( m, c + 2 ) );
	const float3 smooth = disp_normalize( b0 * N0 + hit.y * N1 + hit.z * N2 ); // the corner normals: their directions
	const float3 flat = disp_normalize( disp_cross( disp_P( m, c + 1 ) - disp_P( m, c ), disp_P( m, c + 2 ) - disp_P( m, c ) ) );
	const float3 Ns = disp_normalize( Nm + smooth - flat );
	float light = fmax( 0.0f, disp_dot( Ns, L ) ), highlight = 0;
	if (light > 0 && as_uint( disp_trace( m, P + 0.0001f * Nm, L, 1e30f, true ).w ) != ~0u) light = 0;
	if (light > 0) highlight = pow( fmax( 0.0f, disp_dot( Ns, disp_normalize( L - D ) ) ), 60.0f );
	// the colour texture at the hit
	float2 uv = b0 * disp_UV( m, c ) + hit.y * disp_UV( m, c + 1 ) + hit.z * disp_UV( m, c + 2 );
	uv -= floor( uv );
	const uint tx = min( (uint)(uv.x * texSize.x), texSize.x - 1 ), ty = min( (uint)((1 - uv.y) * texSize.y), texSize.y - 1 );
	const uint t = texels[tx + ty * texSize.x];
	const float3 albedo = (float3)( (t >> 16) & 255, (t >> 8) & 255, t & 255 ) * (1 / 255.0f);
	const float3 color = (albedo * (0.3f + light) + (float3)( 0.8f * highlight )) * 255;
	pixels[x + y * width] = ((uint)fmin( color.x, 255.0f ) << 16) + ((uint)fmin( color.y, 255.0f ) << 8) + (uint)fmin( color.z, 255.0f );
}
