// The filter hook of tiny_bvh_ocl_test (GPUTracer::Settings::filterSource). userData holds one word per triangle:
// 0: opaque; 1: a checkerboard alpha mask in u and v (8 x 8 cells), which rejects about half of the hits;
// 2: visible only to rays with an even index, which checks the ray index the hook receives.
bool tinybvh_filter( const float3 O, const float3 D, const uint ray, const uint prim,
	const float t, const float u, const float v, global void* userData )
{
	const uint mode = ((global const uint*)userData)[prim];
	if (mode == 1) return ((int)(u * 8) + (int)(v * 8)) % 2 == 0;
	if (mode == 2) return ray % 2 == 0;
	return true;
}
