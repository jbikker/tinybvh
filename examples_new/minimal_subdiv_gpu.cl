// The OpenCL side of minimal_subdiv_gpu.cpp: one thread per pixel traces a primary ray and a shadow ray through a
// BVH_Displaced built from a subdivision cage, and shades the pixel as minimal_subdiv.cpp does. The traversal is
// kernels/traverse_displaced.cl, the same as for displacement mapping; the host compiles that file first and this one
// after it, as one program, with BVH_Displaced::GPUOptions().

// The cube spins around the y axis: the rays turn the other way, into the cube's space (c, s: of minus the angle).
float3 Turn( float3 p, float c, float s ) { return (float3)( c * p.x + s * p.z, p.y, c * p.z - s * p.x ); }

// One thread per pixel of one half of the window (part: its corner, width and height).
kernel void render( global const float4* nodes, global const uint* faceList, global const float4* corners, global const float4* faces,
	global const uint* boxes, global const float* map, global const uint* meta, global uint* pixels, uint4 part,
	float4 eye, float4 topLeft, float4 topRight, float4 bottomLeft, float4 toLight, float2 cs )
{
	const uint hx = get_global_id( 0 ), hy = get_global_id( 1 );
	if (hx >= part.z || hy >= part.w) return; // the work-groups may reach past the half
	const DispMesh mesh = disp_mesh( nodes, faceList, corners, faces, boxes, map, meta );
	const DispMesh* m = &mesh;
	const uint x = part.x + hx, y = part.y + hy, width = 2 * part.z; // the window is two halves wide
	const float u = (hx + 0.5f) / part.z, v = (hy + 0.5f) / part.w;
	const float3 pixel = topLeft.xyz + u * (topRight.xyz - topLeft.xyz) + v * (bottomLeft.xyz - topLeft.xyz);
	const float3 O = Turn( eye.xyz, cs.x, cs.y ), D = Turn( disp_normalize( pixel - eye.xyz ), cs.x, cs.y );
	const float4 hit = disp_trace( m, O, D, 1e30f, false ); // (t, u, v, base triangle)
	if (hit.x == 1e30f) // the background: dark blue, lighter towards the top
	{
		pixels[x + y * width] = ((uint)(40 - 25 * v) << 16) + ((uint)(50 - 30 * v) << 8) + (uint)(80 - 40 * v);
		return;
	}
	// The micro-triangle's normal, a shadow ray, Blinn-Phong; as minimal_subdiv.cpp.
	const float3 N = disp_normal( m, hit, D ), P = O + hit.x * D, L = toLight.xyz;
	float light = fmax( 0.0f, disp_dot( N, L ) ), highlight = 0;
	if (light > 0 && as_uint( disp_trace_shadow( m, hit, P + 0.0001f * N, L, 1e30f ).w ) != ~0u) light = 0; // from the primary hit
	if (light > 0) highlight = pow( fmax( 0.0f, disp_dot( N, disp_normalize( L - D ) ) ), 60.0f );
	const float3 color = ((float3)( 1, 0.75f, 0.45f ) * (0.25f + 0.8f * light) + (float3)( 0.6f * highlight )) * 255;
	pixels[x + y * width] = ((uint)fmin( color.x, 255.0f ) << 16) + ((uint)fmin( color.y, 255.0f ) << 8) + (uint)fmin( color.z, 255.0f );
}
