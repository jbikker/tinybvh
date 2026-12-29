// Hardware ray tracing for a TinyBVH scene, through Vulkan (tiny_bvh_vk.h): the GPU driver builds the acceleration
// structure for Crytek Sponza, the GPU traces primary rays, TinyBVH checks them on the CPU, and the image is written
// to tiny_bvh_vk_minimal.ppm (or the file given as the first argument). Run it from the repository root.

#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#define TINYBVH_VK_IMPLEMENTATION
#include "tiny_bvh_vk.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <vector>

using namespace tinybvh;

int main( int argc, char** argv )
{
	// the scene: a triangle count, then 3 vertices of 4 floats per triangle
	std::ifstream file( "./testdata/cryteksponza.bin", std::ios::binary );
	uint32_t triCount = 0;
	file.read( (char*)&triCount, 4 );
	std::vector<bvhvec4> verts( triCount * 3 );
	file.read( (char*)verts.data(), verts.size() * sizeof( bvhvec4 ) );
	if (!file || !triCount) { printf( "Could not read ./testdata/cryteksponza.bin.\n" ); return 1; }
	// a GPU with ray tracing, and an acceleration structure built by its driver
	if (!VulkanInit()) { printf( "No GPU with Vulkan ray queries found.\n" ); return 77; } // 77: skipped
	printf( "%s, %u triangles\n", VulkanDeviceName(), triCount );
	VulkanBVH gpuBVH;
	if (!gpuBVH.Build( verts.data(), triCount )) { printf( "Build failed.\n" ); return 1; }
	// primary rays for a pinhole camera
	const int W = 800, H = 480;
	const bvhvec3 eye( -15.24f, 21.5f, 2.54f ), view = tinybvh_normalize( bvhvec3( 0.826f, -0.438f, -0.356f ) );
	const bvhvec3 right = tinybvh_normalize( tinybvh_cross( view, bvhvec3( 0, 1, 0 ) ) ), up = 0.6f * tinybvh_cross( right, view );
	std::vector<Ray> rays( W * H );
	for (int y = 0; y < H; y++) for (int x = 0; x < W; x++)
		rays[x + y * W] = Ray( eye, tinybvh_normalize( view + right * (2.0f * x / W - 1) - up * (2.0f * y / H - 1) ) );
	// trace them on the GPU; the first call also prepares the GPU pipelines, so it is not timed
	std::vector<Ray> warmup( rays.begin(), rays.begin() + W );
	gpuBVH.IntersectBatch( warmup.data(), W );
	const auto start = std::chrono::steady_clock::now();
	if (!gpuBVH.IntersectBatch( rays.data(), W * H )) { printf( "Tracing failed.\n" ); return 1; }
	const float ms = std::chrono::duration<float, std::milli>( std::chrono::steady_clock::now() - start ).count();
	printf( "GPU: %d rays in %.2f ms, copies to and from the GPU included\n", W * H, ms );
	// the same rays with TinyBVH on the CPU; shade the GPU's hits
	BVH cpuBVH;
	cpuBVH.Build( verts.data(), triCount );
	int differ = 0;
	std::vector<unsigned char> image( W * H * 3 );
	for (int i = 0; i < W * H; i++)
	{
		Ray ray( rays[i].O, rays[i].D );
		cpuBVH.Intersect( ray );
		const bool hit = rays[i].hit.t < BVH_FAR;
		if (hit != (ray.hit.t < BVH_FAR) || (hit && fabsf( ray.hit.t - rays[i].hit.t ) > 1e-4f * ray.hit.t)) differ++;
		if (!hit) continue;
		const bvhvec3 v0 = verts[rays[i].hit.prim * 3], v1 = verts[rays[i].hit.prim * 3 + 1], v2 = verts[rays[i].hit.prim * 3 + 2];
		const float shade = fabsf( tinybvh_dot( tinybvh_normalize( tinybvh_cross( v1 - v0, v2 - v0 ) ), view ) );
		image[i * 3] = image[i * 3 + 1] = image[i * 3 + 2] = (unsigned char)(shade * 255);
	}
	printf( "CPU check: %d of %d rays differ\n", differ, W * H );
	std::ofstream ppm( argc > 1 ? argv[1] : "tiny_bvh_vk_minimal.ppm", std::ios::binary );
	ppm << "P6\n" << W << " " << H << "\n255\n";
	ppm.write( (const char*)image.data(), image.size() );
	VulkanShutdown();
	return differ > W * H / 1000 ? 1 : 0; // more than 0.1% of the rays: an error
}
