// tiny_bvh_vk.h against TinyBVH on the CPU: BLASes from every input form, a TLAS over transformed and masked
// instances, any-hit queries, input Vulkan cannot express, empty structures, and an application-owned device.
// Exit code 77 (skipped) without a GPU with Vulkan ray queries. Run from the repository root (reads testdata/).

#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#define TINYBVH_VK_IMPLEMENTATION
#include "tiny_bvh_vk.h"
#ifndef _WIN32
#include <dlfcn.h>
#endif
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

using namespace tinybvh;

static int failures = 0;
#define CHECK( c ) do { if (!(c)) { printf( "FAILED (line %d): %s\n", __LINE__, #c ); failures++; } } while (0)

static uint32_t seed = 0x12345678;
static float Rand() { seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5; return (seed & 0xffffff) / 16777216.0f; }

// rays through the box from random points in it, with random masks from 'masks' (0: the default mask)
static std::vector<Ray> MakeRays( const bvhvec3 bmin, const bvhvec3 bmax, const int n, const std::vector<uint32_t>& masks = { 0 } )
{
	std::vector<Ray> rays( n );
	for (Ray& r : rays)
	{
		const bvhvec3 O = bmin + (bmax - bmin) * bvhvec3( Rand(), Rand(), Rand() );
		const bvhvec3 D = tinybvh_normalize( bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) );
		const uint32_t mask = masks[(size_t)(Rand() * masks.size()) % masks.size()];
		r = mask ? Ray( O, D, BVH_FAR, mask ) : Ray( O, D );
	}
	return rays;
}

// the instance index of a hit: separate, or in the top bits of prim (INST_IDX_BITS below 32)
static uint32_t InstOf( const Ray& r )
{
#if INST_IDX_BITS == 32
	return r.hit.inst;
#else
	return r.hit.prim >> INST_IDX_SHFT;
#endif
}

// GPU hits (in 'gpu') against the CPU's for the same rays: t within 1e-4 * (t + 1), and prim, inst, u, v when t is
// not a tie. Returns the rays that differ; 'checkInst' compares instance indices (a TLAS).
template <class T> static int Compare( const T& cpu, const std::vector<Ray>& gpu, const bool checkInst, const char* what )
{
	int differ = 0, uvDiffer = 0, hits = 0;
	for (const Ray& g : gpu)
	{
		Ray r( g.O, g.D, BVH_FAR, g.mask );
		cpu.Intersect( r );
		const bool hit = r.hit.t < BVH_FAR, gpuHit = g.hit.t < BVH_FAR;
		hits += hit;
		const bool tDiffers = hit && gpuHit && fabsf( r.hit.t - g.hit.t ) > 1e-4f * (r.hit.t + 1);
		if ((hit != gpuHit || tDiffers) && differ++ < 3) printf( "  CPU t %g prim %u inst %u, GPU t %g prim %u inst %u\n",
			r.hit.t, r.hit.prim, checkInst ? InstOf( r ) : 0, g.hit.t, g.hit.prim, checkInst ? InstOf( g ) : 0 );
		if (hit != gpuHit || !hit || tDiffers) continue;
		if (r.hit.prim != g.hit.prim || (checkInst && InstOf( r ) != InstOf( g ))) continue; // a tie between two triangles
		if (fabsf( r.hit.u - g.hit.u ) > 1e-3f || fabsf( r.hit.v - g.hit.v ) > 1e-3f) uvDiffer++;
	}
	printf( "%-44s %6d rays, %6d hits, %d differ, %d with other u, v\n", what, (int)gpu.size(), hits, differ, uvDiffer );
	CHECK( hits > (int)gpu.size() / 10 );
	return differ + uvDiffer;
}

template <class T> static int CompareOccluded( const T& cpu, const VulkanBVH& bvh, std::vector<Ray> rays, const char* what )
{
	for (Ray& r : rays) r.hit.t = 1 + Rand() * 20; // short rays: some reach a surface, some do not
	std::vector<uint8_t> occluded( rays.size() );
	CHECK( bvh.IsOccludedBatch( rays.data(), (uint32_t)rays.size(), (bool*)occluded.data() ) );
	int differ = 0, blocked = 0;
	for (size_t i = 0; i < rays.size(); i++) blocked += occluded[i], differ += cpu.IsOccluded( rays[i] ) != (occluded[i] != 0);
	printf( "%-44s %6d rays, %6d occluded, %d differ\n", what, (int)rays.size(), blocked, differ );
	CHECK( blocked > 0 && blocked < (int)rays.size() );
	return differ;
}

// VulkanTracer: the rays in batches of the tracer's capacity, over its slots (a slot is reused after Wait); hits go
// back into the Ray records (t, u, v, prim), or into 'occluded'. Counts misses whose t is not the ray's tmax.
static bool TracerBatches( VulkanTracer& tr, const VulkanTracer::Settings& ts, std::vector<Ray>& rays, std::vector<uint8_t>* occluded, int& badMisses )
{
	const uint32_t n = (uint32_t)rays.size(), batches = (n + ts.capacity - 1) / ts.capacity;
	bool ok = true;
	auto Collect = [&]( const uint32_t b ) {
		const uint32_t slot = b % ts.slots, first = b * ts.capacity, count = tinybvh_min( ts.capacity, n - first );
		ok = tr.Wait( slot ) && ok;
		for (uint32_t i = 0; i < count; i++)
		{
			Ray& r = rays[first + i];
			if (occluded) { (*occluded)[first + i] = tr.Occluded( slot )[i]; continue; }
			const VulkanHit h = tr.Hits( slot )[i];
			if (h.prim == ~0u) { badMisses += h.t != r.hit.t; continue; }
			r.hit.t = h.t, r.hit.u = h.u, r.hit.v = h.v, r.hit.prim = h.prim;
#if INST_IDX_BITS == 32
			r.hit.inst = tr.Inst( slot ) ? tr.Inst( slot )[i] : 0;
#endif
		}
	};
	for (uint32_t b = 0; b < batches; b++)
	{
		const uint32_t slot = b % ts.slots, first = b * ts.capacity, count = tinybvh_min( ts.capacity, n - first );
		if (b >= ts.slots) Collect( b - ts.slots );
		VulkanRay* out = tr.Rays( slot );
		for (uint32_t i = 0; i < count; i++)
		{
			const Ray& r = rays[first + i];
			const VulkanRay vr = { r.O, r.hit.t, r.D, r.mask };
			out[i] = vr;
		}
		ok = tr.Submit( slot, count, occluded != nullptr ) && ok;
	}
	for (uint32_t b = batches > ts.slots ? batches - ts.slots : 0; b < batches; b++) Collect( b );
	return ok;
}

// a torus with shared vertices: position and an unused second vec4 per vertex (a 32-byte stride), plus indices
struct Vertex { bvhvec4 pos, extra; };
static void Torus( std::vector<Vertex>& verts, std::vector<uint32_t>& indices, const int nu, const int nv )
{
	for (int i = 0; i < nu; i++) for (int j = 0; j < nv; j++)
	{
		const float u = i * 6.2831853f / nu, v = j * 6.2831853f / nv;
		verts.push_back( { bvhvec4( (2 + 0.6f * cosf( v )) * cosf( u ), 0.6f * sinf( v ), (2 + 0.6f * cosf( v )) * sinf( u ), 0 ), bvhvec4( 0 ) } );
		const uint32_t a = i * nv + j, b = ((i + 1) % nu) * nv + j, c = ((i + 1) % nu) * nv + (j + 1) % nv, d = i * nv + (j + 1) % nv;
		indices.insert( indices.end(), { a, b, c, a, c, d } );
	}
}

static BLASInstance Instance( const uint32_t blas, const bvhvec3 axis, const float angle, const float scale, const bvhvec3 pos, const uint32_t mask )
{
	BLASInstance inst( blas );
	const bvhvec3 a = tinybvh_normalize( axis );
	const float c = cosf( angle ), s = sinf( angle ), t = 1 - c;
	const float R[9] = { t * a.x * a.x + c, t * a.x * a.y - s * a.z, t * a.x * a.z + s * a.y, t * a.x * a.y + s * a.z, t * a.y * a.y + c,
		t * a.y * a.z - s * a.x, t * a.x * a.z - s * a.y, t * a.y * a.z + s * a.x, t * a.z * a.z + c };
	for (int row = 0; row < 3; row++) for (int col = 0; col < 3; col++) inst.transform[row * 4 + col] = R[row * 3 + col] * scale;
	inst.transform[3] = pos.x, inst.transform[7] = pos.y, inst.transform[11] = pos.z, inst.mask = mask;
	return inst;
}

// tier 2: a Vulkan device made by the application, shared with tiny_bvh_vk.h
struct AppDevice { VulkanDevice d; PFN_vkDestroyDevice destroyDevice = 0; PFN_vkDestroyInstance destroyInstance = 0; };
static bool MakeAppDevice( AppDevice& app, const std::string& name, const bool validation )
{
#ifdef _WIN32
	void* lib = (void*)LoadLibraryA( "vulkan-1.dll" );
	app.d.getInstanceProcAddr = lib ? (PFN_vkGetInstanceProcAddr)(void*)GetProcAddress( (HMODULE)lib, "vkGetInstanceProcAddr" ) : 0;
#else
	void* lib = dlopen( "libvulkan.so.1", RTLD_NOW | RTLD_LOCAL );
	app.d.getInstanceProcAddr = lib ? (PFN_vkGetInstanceProcAddr)dlsym( lib, "vkGetInstanceProcAddr" ) : 0;
#endif
	if (!app.d.getInstanceProcAddr) return false;
	PFN_vkGetInstanceProcAddr gipa = app.d.getInstanceProcAddr;
	VkApplicationInfo ai = {}; ai.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO, ai.apiVersion = VK_API_VERSION_1_2;
	VkInstanceCreateInfo ici = {}; ici.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO, ici.pApplicationInfo = &ai;
	const char* layer = "VK_LAYER_KHRONOS_validation";
	ici.enabledLayerCount = validation ? 1 : 0, ici.ppEnabledLayerNames = &layer;
	PFN_vkCreateInstance createInstance = (PFN_vkCreateInstance)gipa( 0, "vkCreateInstance" );
	if (createInstance( &ici, 0, &app.d.instance ) != VK_SUCCESS && (ici.enabledLayerCount = 0, createInstance( &ici, 0, &app.d.instance ) != VK_SUCCESS)) return false;
	VkInstance inst = app.d.instance;
	app.destroyInstance = (PFN_vkDestroyInstance)gipa( inst, "vkDestroyInstance" );
	uint32_t n = 0;
	PFN_vkEnumeratePhysicalDevices enumDevs = (PFN_vkEnumeratePhysicalDevices)gipa( inst, "vkEnumeratePhysicalDevices" );
	enumDevs( inst, &n, 0 );
	std::vector<VkPhysicalDevice> devs( n );
	enumDevs( inst, &n, devs.data() );
	PFN_vkGetPhysicalDeviceProperties props = (PFN_vkGetPhysicalDeviceProperties)gipa( inst, "vkGetPhysicalDeviceProperties" );
	for (VkPhysicalDevice pd : devs) { VkPhysicalDeviceProperties p; props( pd, &p ); if (name == p.deviceName) app.d.physicalDevice = pd; }
	if (!app.d.physicalDevice) return false;
	PFN_vkGetPhysicalDeviceQueueFamilyProperties families = (PFN_vkGetPhysicalDeviceQueueFamilyProperties)gipa( inst, "vkGetPhysicalDeviceQueueFamilyProperties" );
	families( app.d.physicalDevice, &n, 0 );
	std::vector<VkQueueFamilyProperties> fp( n );
	families( app.d.physicalDevice, &n, fp.data() );
	while (!(fp[app.d.queueFamily].queueFlags & VK_QUEUE_COMPUTE_BIT)) app.d.queueFamily++;
	VkPhysicalDeviceRayQueryFeaturesKHR rq = {}; rq.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_QUERY_FEATURES_KHR, rq.rayQuery = VK_TRUE;
	VkPhysicalDeviceAccelerationStructureFeaturesKHR as = {}; as.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR;
	as.accelerationStructure = VK_TRUE, as.pNext = &rq;
	VkPhysicalDeviceVulkan12Features v12 = {}; v12.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES, v12.bufferDeviceAddress = VK_TRUE, v12.pNext = &as;
	VkPhysicalDeviceFeatures2 f2 = {}; f2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2, f2.features.shaderInt64 = VK_TRUE, f2.pNext = &v12;
	const float priority = 1;
	VkDeviceQueueCreateInfo qci = {}; qci.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
	qci.queueFamilyIndex = app.d.queueFamily, qci.queueCount = 1, qci.pQueuePriorities = &priority;
	VkDeviceCreateInfo dci = {}; dci.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO, dci.pNext = &f2, dci.queueCreateInfoCount = 1, dci.pQueueCreateInfos = &qci;
	dci.ppEnabledExtensionNames = VulkanRequiredExtensions( dci.enabledExtensionCount );
	if (((PFN_vkCreateDevice)gipa( inst, "vkCreateDevice" ))( app.d.physicalDevice, &dci, 0, &app.d.device ) != VK_SUCCESS) return false;
	PFN_vkGetDeviceProcAddr gdpa = (PFN_vkGetDeviceProcAddr)gipa( inst, "vkGetDeviceProcAddr" );
	app.destroyDevice = (PFN_vkDestroyDevice)gdpa( app.d.device, "vkDestroyDevice" );
	((PFN_vkGetDeviceQueue)gdpa( app.d.device, "vkGetDeviceQueue" ))( app.d.device, app.d.queueFamily, 0, &app.d.queue );
	return true;
}

// a host-visible buffer of the application, holding 'bytes' of 'data', usable as build input at a device address
struct AppBuffer { VkBuffer buf = 0; VkDeviceMemory mem = 0; VkDeviceAddress addr = 0; };
static bool MakeAppBuffer( const AppDevice& app, AppBuffer& b, const void* data, const VkDeviceSize bytes )
{
	PFN_vkGetDeviceProcAddr gdpa = (PFN_vkGetDeviceProcAddr)app.d.getInstanceProcAddr( app.d.instance, "vkGetDeviceProcAddr" );
	const VkDevice dev = app.d.device;
	VkBufferCreateInfo bci = {}; bci.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO, bci.size = bytes;
	bci.usage = VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT | VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR;
	if (((PFN_vkCreateBuffer)gdpa( dev, "vkCreateBuffer" ))( dev, &bci, 0, &b.buf ) != VK_SUCCESS) return false;
	VkMemoryRequirements req;
	((PFN_vkGetBufferMemoryRequirements)gdpa( dev, "vkGetBufferMemoryRequirements" ))( dev, b.buf, &req );
	VkPhysicalDeviceMemoryProperties mp;
	((PFN_vkGetPhysicalDeviceMemoryProperties)app.d.getInstanceProcAddr( app.d.instance, "vkGetPhysicalDeviceMemoryProperties" ))( app.d.physicalDevice, &mp );
	const VkMemoryPropertyFlags want = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
	uint32_t type = 0;
	while (type < mp.memoryTypeCount && (!(req.memoryTypeBits & (1u << type)) || (mp.memoryTypes[type].propertyFlags & want) != want)) type++;
	VkMemoryAllocateFlagsInfo fi = {}; fi.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_FLAGS_INFO, fi.flags = VK_MEMORY_ALLOCATE_DEVICE_ADDRESS_BIT;
	VkMemoryAllocateInfo mai = {}; mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO, mai.pNext = &fi, mai.allocationSize = req.size, mai.memoryTypeIndex = type;
	void* map = 0;
	if (type == mp.memoryTypeCount || ((PFN_vkAllocateMemory)gdpa( dev, "vkAllocateMemory" ))( dev, &mai, 0, &b.mem ) != VK_SUCCESS ||
		((PFN_vkBindBufferMemory)gdpa( dev, "vkBindBufferMemory" ))( dev, b.buf, b.mem, 0 ) != VK_SUCCESS ||
		((PFN_vkMapMemory)gdpa( dev, "vkMapMemory" ))( dev, b.mem, 0, bytes, 0, &map ) != VK_SUCCESS) return false;
	memcpy( map, data, (size_t)bytes );
	VkBufferDeviceAddressInfo ai = {}; ai.sType = VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO, ai.buffer = b.buf;
	b.addr = ((PFN_vkGetBufferDeviceAddress)gdpa( dev, "vkGetBufferDeviceAddress" ))( dev, &ai );
	return true;
}

static void FreeAppBuffer( const AppDevice& app, AppBuffer& b )
{
	if (!b.buf) return;
	PFN_vkGetDeviceProcAddr gdpa = (PFN_vkGetDeviceProcAddr)app.d.getInstanceProcAddr( app.d.instance, "vkGetDeviceProcAddr" );
	((PFN_vkDestroyBuffer)gdpa( app.d.device, "vkDestroyBuffer" ))( app.d.device, b.buf, 0 );
	((PFN_vkFreeMemory)gdpa( app.d.device, "vkFreeMemory" ))( app.d.device, b.mem, 0 );
}

int main( int argc, char** argv )
{
	// options: --validation (the Khronos validation layer, if installed), --vendor <name> (e.g. AMD)
	VulkanSettings settings;
	for (int i = 1; i < argc; i++)
	{
		if (std::string( argv[i] ) == "--validation") settings.validation = true;
		if (std::string( argv[i] ) == "--vendor" && i + 1 < argc) settings.vendor = argv[++i];
	}
	if (!VulkanInit( settings )) { printf( "No GPU with Vulkan ray queries found: skipped.\n" ); return 77; }
	const std::string deviceName = VulkanDeviceName();
	printf( "%s%s\n", deviceName.c_str(), settings.validation ? " (validation layer requested)" : "" );
	// scenes: Sponza (3 vertices per triangle) and an indexed torus
	std::ifstream file( "./testdata/cryteksponza.bin", std::ios::binary );
	uint32_t triCount = 0;
	file.read( (char*)&triCount, 4 );
	std::vector<bvhvec4> sponza( triCount * 3 );
	file.read( (char*)sponza.data(), sponza.size() * sizeof( bvhvec4 ) );
	if (!file || !triCount) { printf( "Could not read ./testdata/cryteksponza.bin.\n" ); return 1; }
	std::vector<Vertex> torusVerts;
	std::vector<uint32_t> torusIdx;
	Torus( torusVerts, torusIdx, 48, 24 );
	const uint32_t torusTris = (uint32_t)torusIdx.size() / 3;
	std::vector<bvhvec4> torusPos;
	for (const Vertex& v : torusVerts) torusPos.push_back( v.pos );
	BVH cpuSponza, cpuTorus;
	cpuSponza.Build( sponza.data(), triCount );
	cpuTorus.Build( torusPos.data(), torusIdx.data(), torusTris );
	const std::vector<Ray> sponzaRays = MakeRays( cpuSponza.aabbMin, cpuSponza.aabbMax, 1 << 16 );
	const std::vector<Ray> torusRays = MakeRays( bvhvec3( -3.5f ), bvhvec3( 3.5f ), 1 << 14 );
	// BLASes from every input form
	VulkanBVH gpuSponza, gpuTorus;
	std::vector<Ray> rays;
	CHECK( gpuSponza.Build( sponza.data(), triCount ) );
	rays = sponzaRays;
	CHECK( gpuSponza.IntersectBatch( rays.data(), (uint32_t)rays.size() ) );
	failures += Compare( cpuSponza, rays, false, "BLAS, Build( vertices, n )" ) > (int)rays.size() / 5000;
	failures += CompareOccluded( cpuSponza, gpuSponza, sponzaRays, "BLAS, IsOccludedBatch" ) > (int)rays.size() / 5000;
	CHECK( gpuSponza.BuildQuick( bvhvec4slice( sponza.data(), triCount * 3 ) ) );
	rays = sponzaRays;
	CHECK( gpuSponza.IntersectBatch( rays.data(), (uint32_t)rays.size() ) );
	failures += Compare( cpuSponza, rays, false, "BLAS, BuildQuick( slice )" ) > (int)rays.size() / 5000;
	CHECK( gpuTorus.Build( torusPos.data(), torusIdx.data(), torusTris ) );
	rays = torusRays;
	CHECK( gpuTorus.IntersectBatch( rays.data(), (uint32_t)rays.size() ) );
	failures += Compare( cpuTorus, rays, false, "BLAS, Build( vertices, indices, n )" ) > (int)rays.size() / 5000;
	const bvhvec4slice strided( &torusVerts[0].pos, (uint32_t)torusVerts.size(), sizeof( Vertex ) );
	CHECK( gpuTorus.Build( strided, torusIdx.data(), torusTris ) );
	rays = torusRays;
	CHECK( gpuTorus.IntersectBatch( rays.data(), (uint32_t)rays.size() ) );
	failures += Compare( cpuTorus, rays, false, "BLAS, Build( 32-byte stride slice, indices )" ) > (int)rays.size() / 5000;
	// TLAS: Sponza, 24 rotated, scaled tori with masks 1, 2 and the default, rays with masks 1, 2 and the default
	std::vector<BLASInstance> inst = { BLASInstance( 0 ) };
	for (int i = 0; i < 24; i++)
		inst.push_back( Instance( 1, bvhvec3( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ), Rand() * 6.28f, 0.5f + Rand() * 2,
			bvhvec3( -20 + Rand() * 40, 2 + Rand() * 15, -8 + Rand() * 16 ), i % 3 == 0 ? 1 : i % 3 == 1 ? 2 : 0xffff ) );
	BVH* cpuBlasses[2] = { &cpuSponza, &cpuTorus };
	VulkanBVH* gpuBlasses[2] = { &gpuSponza, &gpuTorus };
	CHECK( gpuSponza.Build( sponza.data(), triCount ) );
	BVH cpuTlas;
	cpuTlas.Build( inst.data(), (uint32_t)inst.size(), cpuBlasses, 2 );
	VulkanBVH gpuTlas;
	CHECK( gpuTlas.Build( inst.data(), (uint32_t)inst.size(), gpuBlasses, 2 ) );
	const std::vector<Ray> tlasRays = MakeRays( cpuSponza.aabbMin, cpuSponza.aabbMax, 1 << 16, { 1, 2, 0 } );
	rays = tlasRays;
	CHECK( gpuTlas.IntersectBatch( rays.data(), (uint32_t)rays.size() ) );
	failures += Compare( cpuTlas, rays, true, "TLAS, 25 instances, masks" ) > (int)rays.size() / 5000;
	failures += CompareOccluded( cpuTlas, gpuTlas, tlasRays, "TLAS, IsOccludedBatch" ) > (int)rays.size() / 5000;
	// what Vulkan cannot express: false, and nothing happens
	std::vector<BLASInstance> bad = inst;
	bad[3].mask = 0x100;
	CHECK( !gpuTlas.Build( bad.data(), (uint32_t)bad.size(), gpuBlasses, 2 ) );
	bad[3].mask = 0x1ff; // fits: the low 8 bits are all set
	CHECK( gpuTlas.Build( bad.data(), (uint32_t)bad.size(), gpuBlasses, 2 ) );
	bad = inst, bad[5].transform[12] = 0.5f;
	CHECK( !gpuTlas.Build( bad.data(), (uint32_t)bad.size(), gpuBlasses, 2 ) );
	bad = inst, bad[7].transform1 = &inst[8].transform;
	CHECK( !gpuTlas.Build( bad.data(), (uint32_t)bad.size(), gpuBlasses, 2 ) );
	CHECK( gpuTlas.Build( inst.data(), (uint32_t)inst.size(), gpuBlasses, 2 ) );
	rays = tlasRays, rays[10].mask = 0x300;
	CHECK( !gpuTlas.IntersectBatch( rays.data(), (uint32_t)rays.size() ) );
	CHECK( rays[0].hit.t == BVH_FAR );
	CHECK( !gpuTorus.Build( bvhvec4slice( &torusVerts[0].pos, (uint32_t)torusVerts.size(), 18 ), torusIdx.data(), torusTris ) );
	// empty structures: everything misses
	VulkanBVH empty, emptyTlas;
	CHECK( empty.Build( sponza.data(), 0 ) );
	rays = sponzaRays;
	CHECK( empty.IntersectBatch( rays.data(), 256 ) && rays[0].hit.t == BVH_FAR );
	VulkanBVH* emptyBlas[1] = { &empty };
	BLASInstance one( 0 );
	CHECK( emptyTlas.Build( &one, 1, emptyBlas, 1 ) );
	rays = sponzaRays;
	CHECK( emptyTlas.IntersectBatch( rays.data(), 256 ) && rays[0].hit.t == BVH_FAR );
	// VulkanTracer on a BLAS: 7 batches over 3 slots, the last one partial; nearest and any hit
	VulkanTracer tracer;
	VulkanTracer::Settings ts;
	ts.capacity = 10000, ts.slots = 3;
	CHECK( tracer.Init( gpuSponza, ts ) );
	int badMisses = 0;
	rays = sponzaRays;
	CHECK( TracerBatches( tracer, ts, rays, nullptr, badMisses ) );
	failures += Compare( cpuSponza, rays, false, "VulkanTracer, BLAS, 3 slots" ) > (int)rays.size() / 5000;
	{
		rays = sponzaRays;
		for (Ray& r : rays) r.hit.t = 1 + Rand() * 20;
		std::vector<uint8_t> occluded( rays.size() );
		CHECK( TracerBatches( tracer, ts, rays, &occluded, badMisses ) );
		int differ = 0, blocked = 0;
		for (size_t i = 0; i < rays.size(); i++) blocked += occluded[i], differ += cpuSponza.IsOccluded( rays[i] ) != (occluded[i] != 0);
		printf( "%-44s %6d rays, %6d occluded, %d differ\n", "VulkanTracer, BLAS, any hit", (int)rays.size(), blocked, differ );
		CHECK( blocked > 0 && blocked < (int)rays.size() );
		failures += differ > (int)rays.size() / 5000;
	}
	{
		VulkanTracer tlasTracer; // a TLAS with masks: the instance index as in Ray::hit
		CHECK( tlasTracer.Init( gpuTlas, ts ) );
		rays = tlasRays;
		CHECK( TracerBatches( tlasTracer, ts, rays, nullptr, badMisses ) );
		CHECK( (tlasTracer.Inst( 0 ) != nullptr) == (INST_IDX_BITS == 32) );
		failures += Compare( cpuTlas, rays, true, "VulkanTracer, TLAS, masks" ) > (int)rays.size() / 5000;
		CHECK( tracer.Inst( 0 ) == nullptr ); // a BLAS
	}
	CHECK( badMisses == 0 ); // a miss has t = tmax
	CHECK( tracer.Submit( 0, 0 ) && tracer.Wait( 0 ) && tracer.Ready( 0 ) ); // no rays
	{
		VulkanTracer emptyTracer; // nothing to hit: misses with t = tmax
		CHECK( emptyTracer.Init( empty ) );
		VulkanRay* out = emptyTracer.Rays( 1 );
		for (uint32_t i = 0; i < 100; i++) { const VulkanRay vr = { bvhvec3( 0 ), 5.0f + i, bvhvec3( 0, 0, 1 ), 0xffff }; out[i] = vr; }
		CHECK( emptyTracer.Submit( 1, 100 ) && emptyTracer.Wait( 1 ) );
		CHECK( emptyTracer.Hits( 1 )[99].prim == ~0u && emptyTracer.Hits( 1 )[99].t == 104.0f );
	}
	// shutdown while structures and a tracer exist: they become empty, and can be rebuilt after a new VulkanInit
	VulkanShutdown();
	rays = sponzaRays;
	CHECK( !gpuSponza.IntersectBatch( rays.data(), 16 ) && gpuSponza.Bytes() == 0 );
	CHECK( !tracer.Submit( 0, 16 ) );
	// tier 2: the application's own device
	AppDevice app;
	if (!MakeAppDevice( app, deviceName, settings.validation ) || !VulkanInit( app.d ))
	{
		printf( "FAILED: no application device\n" );
		return 1;
	}
	CHECK( deviceName == VulkanDeviceName() );
	CHECK( gpuSponza.Build( sponza.data(), triCount ) && gpuSponza.Handle() && gpuSponza.Address() );
	rays = sponzaRays;
	CHECK( gpuSponza.IntersectBatch( rays.data(), (uint32_t)rays.size() ) );
	failures += Compare( cpuSponza, rays, false, "BLAS on the application's device" ) > (int)rays.size() / 5000;
	AppBuffer vb, ib;
	if (MakeAppBuffer( app, vb, torusVerts.data(), torusVerts.size() * sizeof( Vertex ) ) && MakeAppBuffer( app, ib, torusIdx.data(), torusIdx.size() * 4 ))
	{
		CHECK( gpuTorus.Build( vb.addr, sizeof( Vertex ), (uint32_t)torusVerts.size(), ib.addr, torusTris ) );
		rays = torusRays;
		CHECK( gpuTorus.IntersectBatch( rays.data(), (uint32_t)rays.size() ) );
		failures += Compare( cpuTorus, rays, false, "BLAS from the application's GPU buffers" ) > (int)rays.size() / 5000;
	}
	else printf( "FAILED: no application buffers\n" ), failures++;
	CHECK( gpuTlas.Build( inst.data(), (uint32_t)inst.size(), gpuBlasses, 2 ) );
	rays = tlasRays;
	CHECK( gpuTlas.IntersectBatch( rays.data(), (uint32_t)rays.size() ) );
	failures += Compare( cpuTlas, rays, true, "TLAS on the application's device" ) > (int)rays.size() / 5000;
	VulkanShutdown();
	FreeAppBuffer( app, vb ), FreeAppBuffer( app, ib );
	app.destroyDevice( app.d.device, 0 );
	app.destroyInstance( app.d.instance, 0 );
	printf( failures ? "%d FAILED\n" : "all passed\n", failures );
	return failures ? 1 : 0;
}
