// The OpenCL side of minimal_displaced_gpu.cpp: one thread per pixel traces a primary ray and a shadow ray through a
// BVH_Displaced and shades the pixel as minimal_displaced.cpp does. The traversal is kernels/traverse_displaced.cl
// (disp_trace, disp_normal and the DispMesh with the class's GPU data); the host compiles that file first and this one
// after it, as one program, with BVH_Displaced::GPUOptions().

// The ball spins around the y axis: the rays turn the other way, into the ball's space (c, s: of minus the angle).
float3 Turn( float3 p, float c, float s ) { return (float3)( c * p.x + s * p.z, p.y, c * p.z - s * p.x ); }

// BVH_Displaced::GetShadingNormal on the GPU: the micro-triangle's normal n_m with the base face's normal n_0 (the same
// micro-triangle with zero heights) swapped for the blend N_i of the corner normals, normalize( N_i + |N_i| (n_m - n_0) ).
// With all heights zero it is normalize( N_i ); negated on a hit from behind. Uses traverse_displaced.cl's helpers.
float3 disp_shading_normal( const DispMesh* m, const float4 hit, const float3 D )
{
	const int n = (int)DISP_N;
	const float x = hit.y * n, y = hit.z * n; // the micro-triangle, as disp_normal finds it
	int i = max( min( (int)floor( x ), n - 1 ), 0 ), j = max( min( (int)floor( y ), n - 1 ), 0 );
	while (i + j > n - 1) { if (i > j) i--; else j--; }
	const bool down = (x - i) + (y - j) > 1 && i + j + 1 < n;
	const uint f = as_uint( hit.w ), c = f * 3, id = 2 * (uint)(i * n + j) + (down ? 1 : 0);
	uint g[6];
	disp_micro_grid( m, id, g );
	float3 v0, v1, v2, p0, p1, p2, d;
	float2 uv;
	disp_micro_triangle( m, f, id, &v0, &v1, &v2 );
#ifdef DISP_CURVED // the curved base (BVH_Displaced::BasePoint): the base points lifted by h_s
	disp_frame( m, f, g[0], g[1], &p0, &d, &uv ), p0 += disp_curve( m, f, g[0], g[1] ) * d;
	disp_frame( m, f, g[2], g[3], &p1, &d, &uv ), p1 += disp_curve( m, f, g[2], g[3] ) * d;
	disp_frame( m, f, g[4], g[5], &p2, &d, &uv ), p2 += disp_curve( m, f, g[4], g[5] ) * d;
#else
	disp_frame( m, f, g[0], g[1], &p0, &d, &uv ), disp_frame( m, f, g[2], g[3], &p1, &d, &uv ), disp_frame( m, f, g[4], g[5], &p2, &d, &uv );
#endif
	float3 Nm = disp_normalize( disp_cross( v1 - v0, v2 - v0 ) ), N0 = disp_normalize( disp_cross( p1 - p0, p2 - p0 ) );
	const float b0 = 1 - hit.y - hit.z;
	const float3 Ni = disp_normalize( disp_dir( m, c ) ) * b0 + disp_normalize( disp_dir( m, c + 1 ) ) * hit.y + disp_normalize( disp_dir( m, c + 2 ) ) * hit.z;
	const float li = sqrt( disp_dot( Ni, Ni ) );
	if (li == 0) return disp_dot( Nm, D ) > 0 ? Nm * -1.0f : Nm; // opposing corner normals: the micro-triangle's
	if (disp_dot( Ni, N0 ) < 0) Nm = Nm * -1.0f, N0 = N0 * -1.0f; // the corner normals' side of the face
	const float3 Ns = disp_normalize( Ni + (Nm - N0) * li );
	return disp_dot( Nm, D ) > 0 ? Ns * -1.0f : Ns;
}

// One thread per pixel of a quarter of the window (quarter: its corner, width and height): a primary ray, a shadow ray,
// Blinn-Phong with the colour texture (white when textured is 0); as minimal_displaced.cpp.
kernel void render( global const float4* nodes, global const uint* faceList, global const float4* corners, global const float4* faces,
	global const ushort* ranges, global const float* map, global const uint* meta, global const uint* texels,
	global uint* pixels, uint2 texSize, uint4 quarter, uint textured, float4 eye, float4 topLeft, float4 topRight,
	float4 bottomLeft, float4 toLight, float2 cs )
{
	const uint qx = get_global_id( 0 ), qy = get_global_id( 1 );
	if (qx >= quarter.z || qy >= quarter.w) return; // the work-groups may reach past the quarter
	const DispMesh mesh = disp_mesh( nodes, faceList, corners, faces, ranges, map, meta );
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
	if (light > 0 && as_uint( disp_trace( m, P + 0.0001f * Nm, L, 1e30f, true ).w ) != ~0u) light = 0;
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
