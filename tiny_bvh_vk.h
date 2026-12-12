/*
The MIT License (MIT)

Copyright (c) 2024-2026, Jacco Bikker / Breda University of Applied Sciences.

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
THE SOFTWARE.
*/

// tiny_bvh_vk.h: hardware ray tracing for TinyBVH scenes, through Vulkan. The GPU driver builds the acceleration
// structures (a BLAS over triangles, a TLAS over BLASInstances), and batches of Rays are traced with ray queries.
//
// How to use: include it after tiny_bvh.h; in *one* .cpp, define TINYBVH_VK_IMPLEMENTATION before the include.
//   if (!tinybvh::VulkanInit()) ...        // false: no Vulkan loader, or no GPU with ray queries
//   tinybvh::VulkanBVH bvh;
//   bvh.Build( vertices, triCount );       // the arguments of BVH::Build
//   bvh.IntersectBatch( rays, rayCount );  // rays[i].hit as after BVH::Intersect( rays[i] )
// VulkanTracer is the faster path for many rays: the application writes them straight into mapped memory, and the CPU
// is free while a batch is traced (see its declaration).
// No Vulkan SDK is needed: the Vulkan loader comes with the GPU driver and is opened at run time, and the Vulkan
// declarations come from tiny_bvh_vk_min.h. An application that uses Vulkan itself includes its own Vulkan header
// (vulkan.h or volk.h) before this file: VulkanInit( VulkanDevice ) then shares its device and queue, and Handle()
// and Address() hand the structures to its own shaders. A complete example: examples/tiny_bvh_vk_minimal.cpp.
// Needs a 64-bit platform; tested on Windows and Linux.

#if defined TINYBVH_VK_IMPLEMENTATION && !defined VULKAN_CORE_H_ && !defined TINY_BVH_VK_MIN_H_
#include "tiny_bvh_vk_min.h" // the Vulkan declarations this file uses, when the application did not include its own
#endif

#ifndef TINY_BVH_VK_H_
#define TINY_BVH_VK_H_

#ifndef TINY_BVH_H_
#error "Include tiny_bvh.h before tiny_bvh_vk.h."
#endif
static_assert(sizeof( void* ) == 8, "tiny_bvh_vk.h needs a 64-bit platform.");

struct VkAccelerationStructureKHR_T; // VkAccelerationStructureKHR is a pointer to this on 64-bit platforms

namespace tinybvh
{

struct VulkanSettings
{
	const char* vendor = nullptr;	// "NVIDIA", "AMD", "Intel" or part of the device name; nullptr: a discrete GPU first
	bool validation = false;		// enable the Khronos validation layer, if it is installed
};

// VulkanInit: create a Vulkan instance, device and queue. False when there is no Vulkan loader or no GPU with
// ray queries. Returns true right away when already initialized.
bool VulkanInit( const VulkanSettings& settings = {} );
const char* VulkanDeviceName(); // "" before VulkanInit
// VulkanShutdown: release everything, including the structures of VulkanBVH objects that still exist (they become
// empty). Optional: the process releases it all when it ends.
void VulkanShutdown();

// VulkanBVH: an acceleration structure built by the GPU driver, over triangles (a BLAS) or over instances of
// BLASes (a TLAS). Calls that can fail at run time return false: no device, out of memory, or input that Vulkan
// cannot express. Misuse (null pointers, indices out of range, an unbuilt BLAS) is a fatal error, as in TinyBVH.
class VulkanBVH
{
public:
	VulkanBVH() = default;
	VulkanBVH( const VulkanBVH& ) = delete;
	VulkanBVH& operator=( const VulkanBVH& ) = delete;
	~VulkanBVH();
	// BLAS, from the arguments of BVH::Build. Build: for fast tracing, compacted. BuildQuick: a fast build, not
	// compacted, for geometry that changes. Vertex strides must be multiples of 4 bytes.
	bool Build( const bvhvec4* vertices, const uint32_t primCount );
	bool Build( const bvhvec4slice& vertices );
	bool Build( const bvhvec4* vertices, const uint32_t* indices, const uint32_t primCount );
	bool Build( const bvhvec4slice& vertices, const uint32_t* indices, const uint32_t primCount );
	bool BuildQuick( const bvhvec4* vertices, const uint32_t primCount );
	bool BuildQuick( const bvhvec4slice& vertices );
	bool BuildQuick( const bvhvec4* vertices, const uint32_t* indices, const uint32_t primCount );
	bool BuildQuick( const bvhvec4slice& vertices, const uint32_t* indices, const uint32_t primCount );
	// TLAS over instances of BLASes, as BVH::Build( instances, instCount, blasses, blasCount ). The BLASes must
	// outlive it; rebuild it after rebuilding one of them. False for what Vulkan cannot express: a projective
	// transform (the last row must be 0 0 0 1), a moving instance (transform1, srt), or a ray or instance mask that
	// does not fit in 8 bits: a mask must be below 256, or have its low 8 bits all set (as the default 0xFFFF has).
	bool Build( const BLASInstance* instances, const uint32_t instCount, VulkanBVH** blasses, const uint32_t blasCount );
	// Batches of rays; a call returns when the results are in. A BLAS is traced as its only instance, without masks.
	// IntersectBatch: on a hit, rays[i].hit gets t, u, v and prim (and inst for a TLAS), as BVH::Intersect writes them.
	bool IntersectBatch( Ray* rays, const uint32_t count ) const;
	// IsOccludedBatch: occluded[i] tells whether rays[i] hits anything closer than rays[i].hit.t.
	bool IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded ) const;
	uint64_t Bytes() const;	// device memory of the structure
	// For applications that use Vulkan themselves (see VulkanDevice):
	VkAccelerationStructureKHR_T* Handle() const;	// the VkAccelerationStructureKHR, for descriptor sets
	uint64_t Address() const;						// its VkDeviceAddress, for accelerationStructureEXT( uint64_t ) in GLSL
	// A BLAS over geometry that is already on the GPU, at device addresses: 3 floats per vertex at 'vertices' +
	// i * vertexStride, and 3 uint32_t indices per triangle at 'indices' (0: none, 3 vertices per triangle). The
	// buffers need SHADER_DEVICE_ADDRESS and ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY usage; writes to them must
	// be finished, or submitted earlier to the queue this file uses.
	bool Build( const uint64_t vertices, const uint32_t vertexStride, const uint32_t vertexCount, const uint64_t indices, const uint32_t primCount );
	bool BuildQuick( const uint64_t vertices, const uint32_t vertexStride, const uint32_t vertexCount, const uint64_t indices, const uint32_t primCount );
	struct Impl;
private:
	friend class VulkanTracer;
	Impl* impl = nullptr;
};

// A ray and a hit as the batch shader reads and writes them. On a miss, t is the ray's tmax and prim is ~0u. A TLAS
// hit reports its instance as Ray::hit does: packed into prim when INST_IDX_BITS is below 32, else VulkanTracer::Inst.
struct VulkanRay { bvhvec3 O; float tmax; bvhvec3 D; uint32_t mask; };	// 32 bytes; mask as Ray::mask
struct VulkanHit { float t, u, v; uint32_t prim; };				// 16 bytes
static_assert(sizeof( VulkanRay ) == 32 && sizeof( VulkanHit ) == 16, "VulkanRay and VulkanHit are 32 and 16 bytes.");

// VulkanTracer: batches in flight against one VulkanBVH (a BLAS or a TLAS), without the Ray arrays of the batch
// calls: the application writes rays straight into mapped memory and reads the hits from mapped memory, and the CPU
// is free while a slot is in flight. Per slot: fill Rays( s ), Submit( s ), work on another slot, Wait( s ), then
// read Hits( s ) or Occluded( s ). A slot belongs to the GPU from Submit until Wait. The VulkanBVH must outlive the
// tracer; a rebuilt VulkanBVH is traced from the next Submit on. Calls that can fail at run time return false;
// misuse (no such slot, more rays than the capacity, Submit on a slot in flight) is a fatal error.
class VulkanTracer
{
public:
	struct Settings
	{
		uint32_t capacity = 1 << 18;	// rays per slot; the buffers (about 105 bytes per ray) are allocated by Init
		uint32_t slots = 2;			// batches in flight
	};
	VulkanTracer() = default;
	VulkanTracer( const VulkanTracer& ) = delete;
	VulkanTracer& operator=( const VulkanTracer& ) = delete;
	~VulkanTracer();
	bool Init( const VulkanBVH& bvh, const Settings& settings );
	bool Init( const VulkanBVH& bvh );	// the default Settings
	// The rays of a slot, capacity of them. Write-combined memory: write the rays, do not read them back.
	VulkanRay* Rays( const uint32_t slot );
	// Results, from Wait until the next Submit of the slot: nearest hits, or one bool per ray for any hit.
	const VulkanHit* Hits( const uint32_t slot ) const;
	const bool* Occluded( const uint32_t slot ) const;
	// The instance index of each nearest hit of a TLAS, where Ray::hit has a separate inst field (INST_IDX_BITS 32,
	// the default); nullptr for a BLAS, and where prim holds the instance index. Undefined for misses.
	const uint32_t* Inst( const uint32_t slot ) const;
	bool Submit( const uint32_t slot, const uint32_t count, const bool anyHit = false );
	bool Ready( const uint32_t slot ) const;	// Wait would not block
	bool Wait( const uint32_t slot );
	struct Impl;
private:
	Impl* impl = nullptr;
};

} // namespace tinybvh

#endif // TINY_BVH_VK_H_

#if (defined VULKAN_CORE_H_ || defined TINY_BVH_VK_MIN_H_) && !defined TINY_BVH_VK_DEVICE_
#define TINY_BVH_VK_DEVICE_

namespace tinybvh
{

// VulkanDevice: the application's own Vulkan device, for VulkanInit. The device needs the extensions of
// VulkanRequiredExtensions and the features bufferDeviceAddress and accelerationStructure, plus rayQuery and
// shaderInt64 for the batch calls. The queue needs compute.
struct VulkanDevice
{
	VkInstance instance = nullptr;
	VkPhysicalDevice physicalDevice = nullptr;
	VkDevice device = nullptr;
	VkQueue queue = nullptr;
	uint32_t queueFamily = 0;
	PFN_vkGetInstanceProcAddr getInstanceProcAddr = nullptr; // from the loader, volk or the application
};

// VulkanInit: share the application's device and queue. The application keeps them: call VulkanShutdown before
// destroying them. This file submits to the queue inside its calls and waits for its own work; do not submit to
// the queue from another thread during such a call (Vulkan requires that queue access is externally synchronized).
bool VulkanInit( const VulkanDevice& device );
// The device extensions this file needs: 3 with ray queries (the batch calls), 2 without (structures only).
const char* const* VulkanRequiredExtensions( uint32_t& count, const bool rayQuery = true );

} // namespace tinybvh

#endif // TINY_BVH_VK_DEVICE_

#if defined TINYBVH_VK_IMPLEMENTATION && !defined TINY_BVH_VK_IMPLEMENTED_
#define TINY_BVH_VK_IMPLEMENTED_

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <dlfcn.h>
#endif
#include <atomic>
#include <mutex>
#include <vector>
#include <cstring>

namespace tinybvh
{

// the implementation lives in a named namespace: 'using namespace tinybvh' then does not put the vk* entry points
// below next to an application's own Vulkan declarations
namespace vkimpl
{

// VulkanBVH::Impl holds these, so they are outside the unnamed namespace
struct VkBuf { VkBuffer buf = 0; VkDeviceMemory mem = 0; VkDeviceAddress addr = 0; void* map = 0; VkDeviceSize size = 0; };
// a chunk of rays in flight: its buffers (reused, grown when needed), commands and fence. busy: submitted and not
// yet waited for; empty: nothing to trace (no structure, or no rays), so the results are filled in on the host.
struct VkSlot
{
	VkBuf upload, readback, rays, hits, words;
	VkCommandBuffer cb = 0;
	VkFence fence = 0;
	uint32_t first = 0, n = 0;
	bool anyHit = false, busy = false, empty = false, tlas = false;
};
enum VkMemKind { VKMEM_DEVICE, VKMEM_UPLOAD, VKMEM_READBACK };
struct VkStructure { VkBuf mem, inst; VkAccelerationStructureKHR as = 0; VkDeviceAddress address = 0; uint64_t bytes = 0; };

namespace
{

// SPIR-V of kernels/tiny_bvh_vk.comp (kernels/compile_vk.sh)
const uint32_t traceSpirv[] = {
// SPIR-V begin
	0x07230203, 0x00010500, 0x000d000b, 0x000000d1, 0x00000000, 0x00020011, 0x00000001, 0x00020011,
	0x0000000b, 0x00020011, 0x00001178, 0x00020011, 0x000014e3, 0x0006000a, 0x5f565053, 0x5f52484b,
	0x5f796172, 0x72657571, 0x00000079, 0x0006000b, 0x00000001, 0x4c534c47, 0x6474732e, 0x3035342e,
	0x00000000, 0x0003000e, 0x000014e4, 0x00000001, 0x0008000f, 0x00000005, 0x00000004, 0x6e69616d,
	0x00000000, 0x0000000b, 0x0000001f, 0x00000054, 0x00060010, 0x00000004, 0x00000011, 0x00000040,
	0x00000001, 0x00000001, 0x00040047, 0x0000000b, 0x0000000b, 0x0000001c, 0x00030047, 0x00000015,
	0x00000002, 0x00050048, 0x00000015, 0x00000000, 0x00000023, 0x00000000, 0x00050048, 0x00000015,
	0x00000001, 0x00000023, 0x00000008, 0x00050048, 0x00000015, 0x00000002, 0x00000023, 0x00000010,
	0x00050048, 0x00000015, 0x00000003, 0x00000023, 0x00000018, 0x00050048, 0x00000015, 0x00000004,
	0x00000023, 0x00000020, 0x00050048, 0x00000015, 0x00000005, 0x00000023, 0x00000024, 0x00040047,
	0x00000018, 0x00000006, 0x00000010, 0x00030047, 0x00000019, 0x00000002, 0x00040048, 0x00000019,
	0x00000000, 0x00000018, 0x00050048, 0x00000019, 0x00000000, 0x00000023, 0x00000000, 0x00040047,
	0x0000001a, 0x00000006, 0x00000010, 0x00030047, 0x0000001b, 0x00000002, 0x00040048, 0x0000001b,
	0x00000000, 0x00000019, 0x00050048, 0x0000001b, 0x00000000, 0x00000023, 0x00000000, 0x00040047,
	0x0000001c, 0x00000006, 0x00000004, 0x00030047, 0x0000001d, 0x00000002, 0x00040048, 0x0000001d,
	0x00000000, 0x00000019, 0x00050048, 0x0000001d, 0x00000000, 0x00000023, 0x00000000, 0x00040047,
	0x0000005a, 0x00000001, 0x00000000, 0x00040047, 0x000000c2, 0x0000000b, 0x00000019, 0x00020013,
	0x00000002, 0x00030021, 0x00000003, 0x00000002, 0x00040015, 0x00000006, 0x00000020, 0x00000000,
	0x00040017, 0x00000009, 0x00000006, 0x00000003, 0x00040020, 0x0000000a, 0x00000001, 0x00000009,
	0x0004003b, 0x0000000a, 0x0000000b, 0x00000001, 0x0004002b, 0x00000006, 0x0000000c, 0x00000000,
	0x00040020, 0x0000000d, 0x00000001, 0x00000006, 0x00040015, 0x00000011, 0x00000040, 0x00000000,
	0x00030027, 0x00000012, 0x000014e5, 0x00030027, 0x00000013, 0x000014e5, 0x00030027, 0x00000014,
	0x000014e5, 0x0008001e, 0x00000015, 0x00000011, 0x00000012, 0x00000013, 0x00000014, 0x00000006,
	0x00000006, 0x00030016, 0x00000016, 0x00000020, 0x00040017, 0x00000017, 0x00000016, 0x00000004,
	0x0003001d, 0x00000018, 0x00000017, 0x0003001e, 0x00000019, 0x00000018, 0x00040020, 0x00000012,
	0x000014e5, 0x00000019, 0x0003001d, 0x0000001a, 0x00000017, 0x0003001e, 0x0000001b, 0x0000001a,
	0x00040020, 0x00000013, 0x000014e5, 0x0000001b, 0x0003001d, 0x0000001c, 0x00000006, 0x0003001e,
	0x0000001d, 0x0000001c, 0x00040020, 0x00000014, 0x000014e5, 0x0000001d, 0x00040020, 0x0000001e,
	0x00000009, 0x00000015, 0x0004003b, 0x0000001e, 0x0000001f, 0x00000009, 0x00040015, 0x00000020,
	0x00000020, 0x00000001, 0x0004002b, 0x00000020, 0x00000021, 0x00000004, 0x00040020, 0x00000022,
	0x00000009, 0x00000006, 0x00020014, 0x00000025, 0x0004002b, 0x00000020, 0x0000002c, 0x00000001,
	0x00040020, 0x0000002d, 0x00000009, 0x00000012, 0x0004002b, 0x00000020, 0x00000030, 0x00000000,
	0x0004002b, 0x00000006, 0x00000032, 0x00000002, 0x00040020, 0x00000034, 0x000014e5, 0x00000017,
	0x0004002b, 0x00000006, 0x0000003c, 0x00000001, 0x0004002b, 0x00000020, 0x00000041, 0x00000005,
	0x0004002b, 0x00000006, 0x00000049, 0x000000ff, 0x00021178, 0x00000052, 0x00040020, 0x00000053,
	0x00000006, 0x00000052, 0x0004003b, 0x00000053, 0x00000054, 0x00000006, 0x00040020, 0x00000055,
	0x00000009, 0x00000011, 0x000214dd, 0x00000058, 0x00030031, 0x00000025, 0x0000005a, 0x0004002b,
	0x00000006, 0x0000005b, 0x00000005, 0x00070034, 0x00000006, 0x0000005c, 0x000000a9, 0x0000005a,
	0x0000005b, 0x0000003c, 0x00040017, 0x0000005e, 0x00000016, 0x00000003, 0x0004002b, 0x00000016,
	0x00000061, 0x00000000, 0x0004002b, 0x00000020, 0x00000073, 0x00000003, 0x00040020, 0x00000074,
	0x00000009, 0x00000014, 0x00040020, 0x0000007a, 0x000014e5, 0x00000006, 0x00040017, 0x00000086,
	0x00000016, 0x00000002, 0x0004002b, 0x00000006, 0x00000092, 0x00000004, 0x0004002b, 0x00000020,
	0x0000009a, 0x00000008, 0x0004002b, 0x00000006, 0x0000009c, 0x0000001f, 0x0004002b, 0x00000020,
	0x000000ba, 0x00000002, 0x00040020, 0x000000bb, 0x00000009, 0x00000013, 0x0004002b, 0x00000006,
	0x000000c1, 0x00000040, 0x0006002c, 0x00000009, 0x000000c2, 0x000000c1, 0x0000003c, 0x0000003c,
	0x0004002b, 0x00000016, 0x000000d0, 0xffffffff, 0x00050036, 0x00000002, 0x00000004, 0x00000000,
	0x00000003, 0x000200f8, 0x00000005, 0x000300f7, 0x000000c3, 0x00000000, 0x000300fb, 0x0000000c,
	0x000000c4, 0x000200f8, 0x000000c4, 0x00050041, 0x0000000d, 0x0000000e, 0x0000000b, 0x0000000c,
	0x0004003d, 0x00000006, 0x0000000f, 0x0000000e, 0x00050041, 0x00000022, 0x00000023, 0x0000001f,
	0x00000021, 0x0004003d, 0x00000006, 0x00000024, 0x00000023, 0x000500ae, 0x00000025, 0x00000026,
	0x0000000f, 0x00000024, 0x000300f7, 0x00000028, 0x00000000, 0x000400fa, 0x00000026, 0x00000027,
	0x00000028, 0x000200f8, 0x00000027, 0x000200f9, 0x000000c3, 0x000200f8, 0x00000028, 0x00050041,
	0x0000002d, 0x0000002e, 0x0000001f, 0x0000002c, 0x0004003d, 0x00000012, 0x0000002f, 0x0000002e,
	0x00050084, 0x00000006, 0x00000033, 0x0000000f, 0x00000032, 0x00060041, 0x00000034, 0x00000035,
	0x0000002f, 0x00000030, 0x00000033, 0x0006003d, 0x00000017, 0x00000036, 0x00000035, 0x00000002,
	0x00000010, 0x00050080, 0x00000006, 0x0000003d, 0x00000033, 0x0000003c, 0x00060041, 0x00000034,
	0x0000003e, 0x0000002f, 0x00000030, 0x0000003d, 0x0006003d, 0x00000017, 0x0000003f, 0x0000003e,
	0x00000002, 0x00000010, 0x00050041, 0x00000022, 0x00000042, 0x0000001f, 0x00000041, 0x0004003d,
	0x00000006, 0x00000043, 0x00000042, 0x000500c7, 0x00000006, 0x00000044, 0x00000043, 0x00000032,
	0x000500ab, 0x00000025, 0x00000045, 0x00000044, 0x0000000c, 0x000300f7, 0x00000048, 0x00000000,
	0x000400fa, 0x00000045, 0x00000047, 0x0000004a, 0x000200f8, 0x00000047, 0x000200f9, 0x00000048,
	0x000200f8, 0x0000004a, 0x00050051, 0x00000016, 0x0000004e, 0x0000003f, 0x00000003, 0x0004007c,
	0x00000006, 0x0000004f, 0x0000004e, 0x000500c7, 0x00000006, 0x00000050, 0x0000004f, 0x00000049,
	0x000200f9, 0x00000048, 0x000200f8, 0x00000048, 0x000700f5, 0x00000006, 0x000000cc, 0x00000049,
	0x00000047, 0x00000050, 0x0000004a, 0x00050041, 0x00000055, 0x00000056, 0x0000001f, 0x00000030,
	0x0004003d, 0x00000011, 0x00000057, 0x00000056, 0x0004115f, 0x00000058, 0x00000059, 0x00000057,
	0x0008004f, 0x0000005e, 0x00000060, 0x00000036, 0x00000036, 0x00000000, 0x00000001, 0x00000002,
	0x0008004f, 0x0000005e, 0x00000063, 0x0000003f, 0x0000003f, 0x00000000, 0x00000001, 0x00000002,
	0x00050051, 0x00000016, 0x00000065, 0x00000036, 0x00000003, 0x00091179, 0x00000054, 0x00000059,
	0x0000005c, 0x000000cc, 0x00000060, 0x00000061, 0x00000063, 0x00000065, 0x000200f9, 0x00000066,
	0x000200f8, 0x00000066, 0x0004117d, 0x00000025, 0x0000006b, 0x00000054, 0x000400f6, 0x00000068,
	0x00000067, 0x00000000, 0x000400fa, 0x0000006b, 0x00000067, 0x00000068, 0x000200f8, 0x00000067,
	0x000200f9, 0x00000066, 0x000200f8, 0x00000068, 0x0005117f, 0x00000006, 0x0000006f, 0x00000054,
	0x0000002c, 0x000500aa, 0x00000025, 0x00000070, 0x0000006f, 0x0000003c, 0x000300f7, 0x00000072,
	0x00000000, 0x000400fa, 0x0000005a, 0x00000071, 0x00000072, 0x000200f8, 0x00000071, 0x00050041,
	0x00000074, 0x00000075, 0x0000001f, 0x00000073, 0x0004003d, 0x00000014, 0x00000076, 0x00000075,
	0x000600a9, 0x00000006, 0x00000079, 0x00000070, 0x0000003c, 0x0000000c, 0x00060041, 0x0000007a,
	0x0000007b, 0x00000076, 0x00000030, 0x0000000f, 0x0005003e, 0x0000007b, 0x00000079, 0x00000002,
	0x00000004, 0x000200f9, 0x000000c3, 0x000200f8, 0x00000072, 0x00070050, 0x00000017, 0x00000082,
	0x00000065, 0x00000061, 0x00000061, 0x000000d0, 0x000300f7, 0x00000085, 0x00000000, 0x000400fa,
	0x00000070, 0x00000084, 0x00000085, 0x000200f8, 0x00000084, 0x00051788, 0x00000086, 0x00000089,
	0x00000054, 0x0000002c, 0x00051787, 0x00000020, 0x0000008b, 0x00000054, 0x0000002c, 0x0004007c,
	0x00000006, 0x0000008c, 0x0000008b, 0x00051784, 0x00000020, 0x0000008e, 0x00000054, 0x0000002c,
	0x0004007c, 0x00000006, 0x0000008f, 0x0000008e, 0x000500c7, 0x00000006, 0x00000093, 0x00000043,
	0x00000092, 0x000500ab, 0x00000025, 0x00000094, 0x00000093, 0x0000000c, 0x000300f7, 0x00000096,
	0x00000000, 0x000400fa, 0x00000094, 0x00000095, 0x00000096, 0x000200f8, 0x00000095, 0x000500c2,
	0x00000006, 0x0000009b, 0x00000043, 0x0000009a, 0x000500c7, 0x00000006, 0x0000009d, 0x0000009b,
	0x0000009c, 0x000500c4, 0x00000006, 0x000000a0, 0x0000003c, 0x0000009d, 0x00050082, 0x00000006,
	0x000000a1, 0x000000a0, 0x0000003c, 0x000500c7, 0x00000006, 0x000000a2, 0x0000008c, 0x000000a1,
	0x000500c4, 0x00000006, 0x000000a5, 0x0000008f, 0x0000009d, 0x00050080, 0x00000006, 0x000000a6,
	0x000000a2, 0x000000a5, 0x000200f9, 0x00000096, 0x000200f8, 0x00000096, 0x000700f5, 0x00000006,
	0x000000cd, 0x0000008c, 0x00000084, 0x000000a6, 0x00000095, 0x00051782, 0x00000016, 0x000000a7,
	0x00000054, 0x0000002c, 0x00050051, 0x00000016, 0x000000a9, 0x00000089, 0x00000000, 0x00050051,
	0x00000016, 0x000000ab, 0x00000089, 0x00000001, 0x0004007c, 0x00000016, 0x000000ad, 0x000000cd,
	0x00070050, 0x00000017, 0x000000ae, 0x000000a7, 0x000000a9, 0x000000ab, 0x000000ad, 0x000500c7,
	0x00000006, 0x000000b1, 0x00000043, 0x0000003c, 0x000500ab, 0x00000025, 0x000000b2, 0x000000b1,
	0x0000000c, 0x000300f7, 0x000000b4, 0x00000000, 0x000400fa, 0x000000b2, 0x000000b3, 0x000000b4,
	0x000200f8, 0x000000b3, 0x00050041, 0x00000074, 0x000000b5, 0x0000001f, 0x00000073, 0x0004003d,
	0x00000014, 0x000000b6, 0x000000b5, 0x00060041, 0x0000007a, 0x000000b9, 0x000000b6, 0x00000030,
	0x0000000f, 0x0005003e, 0x000000b9, 0x0000008f, 0x00000002, 0x00000004, 0x000200f9, 0x000000b4,
	0x000200f8, 0x000000b4, 0x000200f9, 0x00000085, 0x000200f8, 0x00000085, 0x000700f5, 0x00000017,
	0x000000ce, 0x00000082, 0x00000072, 0x000000ae, 0x000000b4, 0x00050041, 0x000000bb, 0x000000bc,
	0x0000001f, 0x000000ba, 0x0004003d, 0x00000013, 0x000000bd, 0x000000bc, 0x00060041, 0x00000034,
	0x000000c0, 0x000000bd, 0x00000030, 0x0000000f, 0x0005003e, 0x000000c0, 0x000000ce, 0x00000002,
	0x00000010, 0x000200f9, 0x000000c3, 0x000200f8, 0x000000c3, 0x000100fd, 0x00010038,
// SPIR-V end
};

#define TINYBVH_VK_INSTANCE_FUNCS( F ) F( vkDestroyInstance ) F( vkEnumeratePhysicalDevices ) F( vkGetPhysicalDeviceProperties ) \
	F( vkGetPhysicalDeviceProperties2 ) F( vkGetPhysicalDeviceFeatures2 ) F( vkGetPhysicalDeviceMemoryProperties ) \
	F( vkGetPhysicalDeviceQueueFamilyProperties ) F( vkEnumerateDeviceExtensionProperties ) F( vkCreateDevice ) F( vkGetDeviceProcAddr )
#define TINYBVH_VK_DEVICE_FUNCS( F ) F( vkDestroyDevice ) F( vkGetDeviceQueue ) F( vkCreateCommandPool ) F( vkDestroyCommandPool ) \
	F( vkAllocateCommandBuffers ) F( vkFreeCommandBuffers ) F( vkBeginCommandBuffer ) F( vkEndCommandBuffer ) F( vkQueueSubmit ) \
	F( vkCreateFence ) F( vkDestroyFence ) F( vkResetFences ) F( vkWaitForFences ) F( vkGetFenceStatus ) F( vkCreateBuffer ) F( vkDestroyBuffer ) \
	F( vkGetBufferMemoryRequirements ) F( vkAllocateMemory ) F( vkFreeMemory ) F( vkBindBufferMemory ) F( vkMapMemory ) \
	F( vkGetBufferDeviceAddress ) F( vkCmdCopyBuffer ) F( vkCmdPipelineBarrier ) F( vkCreateQueryPool ) F( vkDestroyQueryPool ) \
	F( vkCmdResetQueryPool ) F( vkGetQueryPoolResults ) F( vkCreateShaderModule ) F( vkDestroyShaderModule ) F( vkCreatePipelineLayout ) \
	F( vkDestroyPipelineLayout ) F( vkCreateComputePipelines ) F( vkDestroyPipeline ) F( vkCmdBindPipeline ) F( vkCmdPushConstants ) \
	F( vkCmdDispatch ) F( vkCreateAccelerationStructureKHR ) F( vkDestroyAccelerationStructureKHR ) \
	F( vkGetAccelerationStructureBuildSizesKHR ) F( vkCmdBuildAccelerationStructuresKHR ) \
	F( vkGetAccelerationStructureDeviceAddressKHR ) F( vkCmdWriteAccelerationStructuresPropertiesKHR ) \
	F( vkCmdCopyAccelerationStructureKHR )

// the entry points, fetched at run time
PFN_vkGetInstanceProcAddr vkGetInstanceProcAddr = 0;
#define TINYBVH_VK_PFN( f ) PFN_##f f = 0;
TINYBVH_VK_INSTANCE_FUNCS( TINYBVH_VK_PFN ) TINYBVH_VK_DEVICE_FUNCS( TINYBVH_VK_PFN )
#undef TINYBVH_VK_PFN


struct VkState
{
	void* library = 0;					// the loader, when opened here
	VkInstance instance = 0;
	VkPhysicalDevice physicalDevice = 0;
	VkDevice device = 0;
	VkQueue queue = 0;
	uint32_t queueFamily = 0;
	bool ready = false, ownsDevice = false;
	VkCommandPool pool = 0;
	VkFence fence = 0;
	VkQueryPool sizeQuery = 0;			// compacted size of a BLAS
	VkPhysicalDeviceMemoryProperties memProps = {};
	VkDeviceSize scratchAlign = 256;
	uint64_t maxPrims = 0, maxInstances = 0;
	char deviceName[256] = {};
	VkPipelineLayout pipeLayout = 0;
	VkPipeline pipe[2] = {};			// nearest, any hit; made at the first batch call
	VkBuf scratch, upload;				// for builds; reused between calls, grown when needed
	VkSlot slot[2];						// the batch calls: one chunk is gathered or scattered while the GPU traces the other
	BVHContext threads;					// the gather and scatter of the batch calls run on its parallel_for
	VulkanBVH::Impl* live = 0;			// the structures that exist, for VulkanShutdown
	VulkanTracer::Impl* tracers = 0;	// the tracers that hold buffers, for VulkanShutdown
};
std::mutex apiLock; // every public call holds it
VkState vkc;

} // namespace
} // namespace vkimpl

struct VulkanBVH::Impl
{
	vkimpl::VkStructure s, own; // the structure; for a BLAS that is traced directly, its one-instance TLAS
	bool built = false, tlas = false, linked = false;
	Impl* prev = 0, * next = 0; // in vkc.live
};

struct VulkanTracer::Impl
{
	const VulkanBVH* bvh = nullptr;
	VulkanTracer::Settings settings;
	std::vector<vkimpl::VkSlot> slots;
	bool* occluded = nullptr; // capacity per slot
	bool ready = false;
	Impl* prev = 0, * next = 0; // in vkc.tracers, while ready
};

namespace vkimpl
{
namespace
{

void FreeBuf( VkBuf& b )
{
	if (b.buf) vkDestroyBuffer( vkc.device, b.buf, 0 );
	if (b.mem) vkFreeMemory( vkc.device, b.mem, 0 ); // also unmaps
	b = VkBuf();
}

bool MakeBuf( VkBuf& b, const VkDeviceSize size, const VkBufferUsageFlags usage, const VkMemKind kind )
{
	b.size = size;
	VkBufferCreateInfo bci = {}; bci.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
	bci.size = size, bci.usage = usage | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT;
	if (vkCreateBuffer( vkc.device, &bci, 0, &b.buf ) != VK_SUCCESS) return b.buf = 0, false;
	VkMemoryRequirements req;
	vkGetBufferMemoryRequirements( vkc.device, b.buf, &req );
	// read-back memory: host cached if there is such memory, for fast reads
	const VkMemoryPropertyFlags host = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
	const VkMemoryPropertyFlags want[2] = { kind == VKMEM_DEVICE ? (VkMemoryPropertyFlags)VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT :
		kind == VKMEM_READBACK ? host | VK_MEMORY_PROPERTY_HOST_CACHED_BIT : host, kind == VKMEM_DEVICE ? 0u : host };
	uint32_t type = ~0u;
	for (int w = 0; w < 2 && type == ~0u && want[w]; w++) for (uint32_t i = 0; i < vkc.memProps.memoryTypeCount && type == ~0u; i++)
		if ((req.memoryTypeBits & (1u << i)) && (vkc.memProps.memoryTypes[i].propertyFlags & want[w]) == want[w]) type = i;
	VkMemoryAllocateFlagsInfo fi = {}; fi.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_FLAGS_INFO;
	fi.flags = VK_MEMORY_ALLOCATE_DEVICE_ADDRESS_BIT;
	VkMemoryAllocateInfo mai = {}; mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
	mai.pNext = &fi, mai.allocationSize = req.size, mai.memoryTypeIndex = type;
	if (type == ~0u || vkAllocateMemory( vkc.device, &mai, 0, &b.mem ) != VK_SUCCESS) return b.mem = 0, FreeBuf( b ), false;
	if (vkBindBufferMemory( vkc.device, b.buf, b.mem, 0 ) != VK_SUCCESS) return FreeBuf( b ), false;
	VkBufferDeviceAddressInfo ai = {}; ai.sType = VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO;
	ai.buffer = b.buf;
	b.addr = vkGetBufferDeviceAddress( vkc.device, &ai );
	if (kind != VKMEM_DEVICE && vkMapMemory( vkc.device, b.mem, 0, size, 0, &b.map ) != VK_SUCCESS) return FreeBuf( b ), false;
	return true;
}

bool Reserve( VkBuf& b, const VkDeviceSize size, const VkBufferUsageFlags usage, const VkMemKind kind )
{
	if (b.buf && b.size >= size) return true;
	FreeBuf( b );
	return MakeBuf( b, size, usage, kind );
}

void Barrier( VkCommandBuffer cb ) // everything before, before everything after
{
	VkMemoryBarrier mb = {}; mb.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
	mb.srcAccessMask = VK_ACCESS_MEMORY_WRITE_BIT, mb.dstAccessMask = VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT;
	vkCmdPipelineBarrier( cb, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, 0, 1, &mb, 0, 0, 0, 0 );
}

void HostBarrier( VkCommandBuffer cb ) // copies before, host reads after
{
	VkMemoryBarrier mb = {}; mb.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
	mb.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT, mb.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
	vkCmdPipelineBarrier( cb, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT, 0, 1, &mb, 0, 0, 0, 0 );
}

VkCommandBuffer Begin() // starts with a full barrier: earlier work on the queue is visible to this
{
	VkCommandBufferAllocateInfo cai = {}; cai.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
	cai.commandPool = vkc.pool, cai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY, cai.commandBufferCount = 1;
	VkCommandBuffer cb = 0;
	if (vkAllocateCommandBuffers( vkc.device, &cai, &cb ) != VK_SUCCESS) return 0;
	VkCommandBufferBeginInfo bi = {}; bi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
	bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
	if (vkBeginCommandBuffer( cb, &bi ) != VK_SUCCESS) return vkFreeCommandBuffers( vkc.device, vkc.pool, 1, &cb ), (VkCommandBuffer)0;
	Barrier( cb );
	return cb;
}

bool Submit( VkCommandBuffer cb ) // and wait for it, on the fence: in a shared queue, other work may be pending
{
	bool ok = vkEndCommandBuffer( cb ) == VK_SUCCESS && vkResetFences( vkc.device, 1, &vkc.fence ) == VK_SUCCESS;
	if (ok)
	{
		VkSubmitInfo si = {}; si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
		si.commandBufferCount = 1, si.pCommandBuffers = &cb;
		ok = vkQueueSubmit( vkc.queue, 1, &si, vkc.fence ) == VK_SUCCESS;
		ok = ok && vkWaitForFences( vkc.device, 1, &vkc.fence, VK_TRUE, ~0ull ) == VK_SUCCESS;
	}
	vkFreeCommandBuffers( vkc.device, vkc.pool, 1, &cb );
	return ok;
}

bool SubmitAsync( VkSlot& s ) // the slot's commands, without waiting; Finish waits
{
	bool ok = vkEndCommandBuffer( s.cb ) == VK_SUCCESS && vkResetFences( vkc.device, 1, &s.fence ) == VK_SUCCESS;
	if (ok)
	{
		VkSubmitInfo si = {}; si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
		si.commandBufferCount = 1, si.pCommandBuffers = &s.cb;
		ok = vkQueueSubmit( vkc.queue, 1, &si, s.fence ) == VK_SUCCESS;
	}
	if (!ok) vkFreeCommandBuffers( vkc.device, vkc.pool, 1, &s.cb ), s.cb = 0;
	return ok;
}

bool Finish( VkSlot& s ) // wait for the slot's commands, if any are in flight
{
	if (!s.cb) return true;
	const bool ok = vkWaitForFences( vkc.device, 1, &s.fence, VK_TRUE, ~0ull ) == VK_SUCCESS;
	vkFreeCommandBuffers( vkc.device, vkc.pool, 1, &s.cb ), s.cb = 0;
	return ok;
}

void FreeStructure( VkStructure& s )
{
	if (s.as) vkDestroyAccelerationStructureKHR( vkc.device, s.as, 0 );
	FreeBuf( s.mem ), FreeBuf( s.inst );
	s = VkStructure();
}

bool MakeAS( VkStructure& s, const VkDeviceSize size, const VkAccelerationStructureTypeKHR type )
{
	if (!MakeBuf( s.mem, size, VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR, VKMEM_DEVICE )) return false;
	VkAccelerationStructureCreateInfoKHR ci = {}; ci.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_CREATE_INFO_KHR;
	ci.buffer = s.mem.buf, ci.size = size, ci.type = type;
	if (vkCreateAccelerationStructureKHR( vkc.device, &ci, 0, &s.as ) != VK_SUCCESS) return s.as = 0, FreeStructure( s ), false;
	VkAccelerationStructureDeviceAddressInfoKHR ai = {}; ai.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_DEVICE_ADDRESS_INFO_KHR;
	ai.accelerationStructure = s.as;
	s.address = vkGetAccelerationStructureDeviceAddressKHR( vkc.device, &ai );
	s.bytes = size;
	return true;
}

VkDeviceAddress Scratch( const VkDeviceSize size ) // kept between builds; 0: out of memory
{
	if (!Reserve( vkc.scratch, size + vkc.scratchAlign, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, VKMEM_DEVICE )) return 0;
	return (vkc.scratch.addr + vkc.scratchAlign - 1) & ~(VkDeviceAddress)(vkc.scratchAlign - 1);
}

void Link( VulkanBVH::Impl* m )
{
	if (m->linked) return;
	m->prev = 0, m->next = vkc.live, m->linked = true;
	if (vkc.live) vkc.live->prev = m;
	vkc.live = m;
}

void Unlink( VulkanBVH::Impl* m )
{
	if (!m->linked) return;
	if (m->prev) m->prev->next = m->next; else vkc.live = m->next;
	if (m->next) m->next->prev = m->prev;
	m->prev = m->next = 0, m->linked = false;
}

// a BLAS over triangles: from host memory (vertices != 0) through the upload buffer, or at device addresses
bool BuildBlas( VulkanBVH::Impl*& m, const void* vertices, const uint32_t stride, const uint32_t vertexCount, const uint32_t* indices,
	const uint32_t primCount, VkDeviceAddress vertexAddr, VkDeviceAddress indexAddr, const bool quick )
{
	if (!vkc.ready || stride % 4 || primCount > vkc.maxPrims) return false;
	if (!m) m = new VulkanBVH::Impl();
	Link( m );
	FreeStructure( m->s ), FreeStructure( m->own ), m->built = m->tlas = false;
	if (primCount == 0) return m->built = true; // empty: nothing to hit
	VkBuf vin, iin; // device copies of host geometry
	const VkDeviceSize vb = (VkDeviceSize)(vertexCount - 1) * stride + 12, ib = indices ? (VkDeviceSize)primCount * 12 : 0;
	const VkBufferUsageFlags input = VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR | VK_BUFFER_USAGE_TRANSFER_DST_BIT;
	auto Fail = [&]() { FreeBuf( vin ), FreeBuf( iin ), FreeStructure( m->s ); return false; };
	if (vertices)
	{
		const VkDeviceSize ioffs = (vb + 15) & ~(VkDeviceSize)15;
		if (!Reserve( vkc.upload, ioffs + ib, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, VKMEM_UPLOAD ) || !MakeBuf( vin, vb, input, VKMEM_DEVICE ) ||
			(indices && !MakeBuf( iin, ib, input, VKMEM_DEVICE ))) return Fail();
		memcpy( vkc.upload.map, vertices, (size_t)vb );
		if (indices) memcpy( (char*)vkc.upload.map + ioffs, indices, (size_t)ib );
		vertexAddr = vin.addr, indexAddr = indices ? iin.addr : 0;
	}
	VkAccelerationStructureGeometryKHR g = {}; g.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR;
	g.geometryType = VK_GEOMETRY_TYPE_TRIANGLES_KHR, g.flags = VK_GEOMETRY_OPAQUE_BIT_KHR;
	VkAccelerationStructureGeometryTrianglesDataKHR& t = g.geometry.triangles;
	t.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_TRIANGLES_DATA_KHR;
	t.vertexFormat = VK_FORMAT_R32G32B32_SFLOAT, t.vertexData.deviceAddress = vertexAddr, t.vertexStride = stride;
	t.maxVertex = vertexCount - 1, t.indexType = indexAddr ? VK_INDEX_TYPE_UINT32 : VK_INDEX_TYPE_NONE_KHR;
	t.indexData.deviceAddress = indexAddr;
	VkAccelerationStructureBuildGeometryInfoKHR bi = {}; bi.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR;
	bi.type = VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR, bi.mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR;
	bi.flags = quick ? VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_BUILD_BIT_KHR :
		VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR | VK_BUILD_ACCELERATION_STRUCTURE_ALLOW_COMPACTION_BIT_KHR;
	bi.geometryCount = 1, bi.pGeometries = &g;
	VkAccelerationStructureBuildSizesInfoKHR sz = {}; sz.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR;
	vkGetAccelerationStructureBuildSizesKHR( vkc.device, VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR, &bi, &primCount, &sz );
	VkStructure full; // the structure as built; Build copies it into a compacted one
	VkStructure& dst = quick ? m->s : full;
	if (!MakeAS( dst, sz.accelerationStructureSize, VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR )) return Fail();
	bi.dstAccelerationStructure = dst.as, bi.scratchData.deviceAddress = Scratch( sz.buildScratchSize );
	VkCommandBuffer cb = bi.scratchData.deviceAddress ? Begin() : 0;
	if (!cb) return FreeStructure( full ), Fail();
	if (vertices)
	{
		VkBufferCopy cv = { 0, 0, vb }, ci = { (vb + 15) & ~(VkDeviceSize)15, 0, ib };
		vkCmdCopyBuffer( cb, vkc.upload.buf, vin.buf, 1, &cv );
		if (indices) vkCmdCopyBuffer( cb, vkc.upload.buf, iin.buf, 1, &ci );
		Barrier( cb );
	}
	VkAccelerationStructureBuildRangeInfoKHR range = { primCount, 0, 0, 0 };
	const VkAccelerationStructureBuildRangeInfoKHR* ranges = &range;
	vkCmdBuildAccelerationStructuresKHR( cb, 1, &bi, &ranges );
	if (!quick)
	{
		Barrier( cb );
		vkCmdResetQueryPool( cb, vkc.sizeQuery, 0, 1 );
		vkCmdWriteAccelerationStructuresPropertiesKHR( cb, 1, &full.as, VK_QUERY_TYPE_ACCELERATION_STRUCTURE_COMPACTED_SIZE_KHR, vkc.sizeQuery, 0 );
	}
	bool ok = Submit( cb );
	FreeBuf( vin ), FreeBuf( iin );
	if (ok && !quick)
	{
		VkDeviceSize compact = 0;
		ok = vkGetQueryPoolResults( vkc.device, vkc.sizeQuery, 0, 1, sizeof( compact ), &compact, sizeof( compact ),
			VK_QUERY_RESULT_64_BIT | VK_QUERY_RESULT_WAIT_BIT ) == VK_SUCCESS && compact > 0;
		ok = ok && MakeAS( m->s, compact, VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR ) && (cb = Begin()) != 0;
		if (ok)
		{
			VkCopyAccelerationStructureInfoKHR copy = {}; copy.sType = VK_STRUCTURE_TYPE_COPY_ACCELERATION_STRUCTURE_INFO_KHR;
			copy.src = full.as, copy.dst = m->s.as, copy.mode = VK_COPY_ACCELERATION_STRUCTURE_MODE_COMPACT_KHR;
			vkCmdCopyAccelerationStructureKHR( cb, &copy );
			ok = Submit( cb );
		}
	}
	FreeStructure( full );
	// staging and scratch for a large mesh are not kept
	if (vkc.upload.size > (64u << 20)) FreeBuf( vkc.upload );
	if (vkc.scratch.size > (64u << 20)) FreeBuf( vkc.scratch );
	if (!ok) return Fail();
	return m->built = true;
}

// a TLAS over Vulkan instance descriptions; an empty one has no structure
bool BuildTlas( VkStructure& s, const VkAccelerationStructureInstanceKHR* list, const uint32_t count )
{
	const VkBuf keep = s.inst; // the instance buffer is reused
	s.inst = VkBuf(), FreeStructure( s ), s.inst = keep;
	if (count == 0) return true;
	const VkDeviceSize bytes = (VkDeviceSize)count * sizeof( VkAccelerationStructureInstanceKHR );
	if (!Reserve( s.inst, bytes, VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR, VKMEM_UPLOAD )) return false;
	memcpy( s.inst.map, list, (size_t)bytes );
	VkAccelerationStructureGeometryKHR g = {}; g.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR;
	g.geometryType = VK_GEOMETRY_TYPE_INSTANCES_KHR, g.flags = VK_GEOMETRY_OPAQUE_BIT_KHR;
	g.geometry.instances.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_INSTANCES_DATA_KHR;
	g.geometry.instances.data.deviceAddress = s.inst.addr;
	VkAccelerationStructureBuildGeometryInfoKHR bi = {}; bi.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR;
	bi.type = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR, bi.flags = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR;
	bi.mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR, bi.geometryCount = 1, bi.pGeometries = &g;
	VkAccelerationStructureBuildSizesInfoKHR sz = {}; sz.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR;
	vkGetAccelerationStructureBuildSizesKHR( vkc.device, VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR, &bi, &count, &sz );
	if (!MakeAS( s, sz.accelerationStructureSize, VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR )) return false;
	bi.dstAccelerationStructure = s.as, bi.scratchData.deviceAddress = Scratch( sz.buildScratchSize );
	VkCommandBuffer cb = bi.scratchData.deviceAddress ? Begin() : 0;
	if (!cb) return FreeStructure( s ), false;
	VkAccelerationStructureBuildRangeInfoKHR range = { count, 0, 0, 0 };
	const VkAccelerationStructureBuildRangeInfoKHR* ranges = &range;
	vkCmdBuildAccelerationStructuresKHR( cb, 1, &bi, &ranges );
	if (!Submit( cb )) return FreeStructure( s ), false;
	return true;
}

bool MakePipelines()
{
	if (vkc.pipe[0] && vkc.pipe[1]) return true;
	VkPushConstantRange pcr = { VK_SHADER_STAGE_COMPUTE_BIT, 0, 40 }; // TLAS, rays, hits, words (addresses); count, flags
	VkPipelineLayoutCreateInfo pli = {}; pli.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
	pli.pushConstantRangeCount = 1, pli.pPushConstantRanges = &pcr;
	if (!vkc.pipeLayout && vkCreatePipelineLayout( vkc.device, &pli, 0, &vkc.pipeLayout ) != VK_SUCCESS) return vkc.pipeLayout = 0, false;
	VkShaderModuleCreateInfo smi = {}; smi.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
	smi.codeSize = sizeof( traceSpirv ), smi.pCode = traceSpirv;
	VkShaderModule sm = 0;
	if (vkCreateShaderModule( vkc.device, &smi, 0, &sm ) != VK_SUCCESS) return false;
	bool ok = true;
	for (uint32_t i = 0; i < 2 && ok; i++) if (!vkc.pipe[i])
	{
		const VkBool32 anyHit = i; // specialization constant 0
		VkSpecializationMapEntry entry = { 0, 0, sizeof( VkBool32 ) };
		VkSpecializationInfo spec = { 1, &entry, sizeof( VkBool32 ), &anyHit };
		VkComputePipelineCreateInfo cpi = {}; cpi.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
		cpi.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
		cpi.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT, cpi.stage.module = sm, cpi.stage.pName = "main", cpi.stage.pSpecializationInfo = &spec;
		cpi.layout = vkc.pipeLayout;
		ok = vkCreateComputePipelines( vkc.device, 0, 1, &cpi, 0, &vkc.pipe[i] ) == VK_SUCCESS;
		if (!ok) vkc.pipe[i] = 0;
	}
	vkDestroyShaderModule( vkc.device, sm, 0 );
	return ok;
}

// Vulkan masks have 8 bits; this mask gives the same results as the low 8 bits, against any other such mask
bool MaskFits( const uint32_t mask ) { return mask < 256 || (mask & 255) == 255; }

// rays as the shader reads them, 32 bytes each: O, tmax; D, mask
void Gather( const Ray* rays, float* r, const uint32_t first, const uint32_t last, const bool tlas )
{
	for (uint32_t i = first; i < last; i++)
	{
		const Ray& ray = rays[i];
		float* f = r + (size_t)i * 8;
		const uint32_t mask = tlas ? ray.mask & 255 : 255;
		memcpy( f, &ray.O, 12 ), f[3] = ray.hit.t > 0 ? ray.hit.t : 0; // Vulkan wants tmax >= tmin
		memcpy( f + 4, &ray.D, 12 ), memcpy( f + 7, &mask, 4 );
	}
}

// the results of a slot's chunk: hits (nearest), then a word per ray (instance index of a TLAS hit, or occlusion)
void Scatter( const VkSlot& s, Ray* out, bool* occluded, const bool tlas, const uint32_t first, const uint32_t last )
{
	const float* hit = (const float*)s.readback.map;
	const uint32_t* word = (const uint32_t*)((const char*)s.readback.map + (size_t)s.n * 16);
	if (occluded) for (uint32_t i = first; i < last; i++) occluded[s.first + i] = word[i] != 0;
	else for (uint32_t i = first; i < last; i++)
	{
		const float* h = hit + (size_t)i * 4;
		uint32_t prim;
		memcpy( &prim, h + 3, 4 );
		if (prim == ~0u) continue; // a miss
		Ray& ray = out[s.first + i];
		ray.hit.t = h[0], ray.hit.u = h[1], ray.hit.v = h[2];
		if (!tlas) { ray.SetHitPrim( prim ); continue; }
		const uint32_t instIdx = ray.instIdx; // SetHitPrim takes the instance index from the ray, as in TLAS traversal
		ray.instIdx = word[i] << impl::bvh_inst_shift<uint32_t>, ray.SetHitPrim( prim ), ray.instIdx = instIdx;
	}
}

// the TLAS that the batch shader traces: the structure itself, or for a BLAS a TLAS with one instance of it (made at
// the first trace); 0 for an empty structure
bool TraceRoot( VulkanBVH::Impl& m, VkDeviceAddress& tlas )
{
	if (!m.tlas && m.s.as && !m.own.as)
	{
		VkAccelerationStructureInstanceKHR inst = {};
		inst.transform.matrix[0][0] = inst.transform.matrix[1][1] = inst.transform.matrix[2][2] = 1;
		inst.mask = 0xff, inst.flags = VK_GEOMETRY_INSTANCE_TRIANGLE_FACING_CULL_DISABLE_BIT_KHR;
		inst.accelerationStructureReference = m.s.address;
		if (!BuildTlas( m.own, &inst, 1 )) return false;
	}
	tlas = m.tlas ? m.s.address : m.own.address;
	return true;
}

bool ReserveSlot( VkSlot& s, const uint32_t n ) // buffers for n rays
{
	const VkBufferUsageFlags storage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
	return Reserve( s.upload, (VkDeviceSize)n * 32, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, VKMEM_UPLOAD ) &&
		Reserve( s.readback, (VkDeviceSize)n * 20, VK_BUFFER_USAGE_TRANSFER_DST_BIT, VKMEM_READBACK ) &&
		Reserve( s.rays, (VkDeviceSize)n * 32, storage | VK_BUFFER_USAGE_TRANSFER_DST_BIT, VKMEM_DEVICE ) &&
		Reserve( s.hits, (VkDeviceSize)n * 16, storage | VK_BUFFER_USAGE_TRANSFER_SRC_BIT, VKMEM_DEVICE ) &&
		Reserve( s.words, (VkDeviceSize)n * 4, storage | VK_BUFFER_USAGE_TRANSFER_SRC_BIT, VKMEM_DEVICE );
}

// upload, trace and read back the slot's chunk; through a TLAS (masks apply, instance index read back) or a BLAS
bool Record( VkSlot& s, const VkDeviceAddress tlas, const bool anyHit, const bool isTlas )
{
	VkCommandBuffer cb = s.cb = Begin();
	if (!cb) return false;
	const VkBufferCopy up = { 0, 0, (VkDeviceSize)s.n * 32 };
	vkCmdCopyBuffer( cb, s.upload.buf, s.rays.buf, 1, &up );
	Barrier( cb );
	const bool writeInst = isTlas && !anyHit;
	// see kernels/tiny_bvh_vk.comp; with INST_IDX_BITS below 32, prim of a TLAS hit carries the instance index, as in Ray::hit
	const bool pack = writeInst && impl::bvh_packed_inst<uint32_t>;
	const uint32_t flags = (writeInst ? 1u : 0u) + (isTlas ? 0u : 2u) + (pack ? 4u + ((uint32_t)impl::bvh_inst_shift<uint32_t> << 8) : 0u);
	struct { uint64_t tlas, rays, hits, words; uint32_t count, flags; } pc = { tlas, s.rays.addr, s.hits.addr, s.words.addr, s.n, flags };
	vkCmdBindPipeline( cb, VK_PIPELINE_BIND_POINT_COMPUTE, vkc.pipe[anyHit ? 1 : 0] );
	vkCmdPushConstants( cb, vkc.pipeLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof( pc ), &pc );
	vkCmdDispatch( cb, (s.n + 63) / 64, 1, 1 );
	Barrier( cb );
	const VkBufferCopy h = { 0, 0, (VkDeviceSize)s.n * 16 }, w = { 0, (VkDeviceSize)s.n * 16, (VkDeviceSize)s.n * 4 };
	if (!anyHit) vkCmdCopyBuffer( cb, s.hits.buf, s.readback.buf, 1, &h );
	if (anyHit || writeInst) vkCmdCopyBuffer( cb, s.words.buf, s.readback.buf, 1, &w );
	s.anyHit = anyHit;
	HostBarrier( cb );
	return true;
}

// Rays per chunk: two chunks are in flight, so the gather of one and the scatter of the other overlap the GPU's work.
// A batch is split in at least 4 chunks of at least batchMinChunk rays; host passes over fewer than batchSerial rays
// stay on the calling thread (waking the pool costs more). The passes copy rays, so the pool takes them in steps of 512
// (32, for rays to trace, cost 3-17% on 64-byte copies, fred-028).
constexpr uint32_t batchChunk = 1u << 18, batchMinChunk = 1u << 16, batchSerial = 1u << 13, hostStep = 512;

template <typename F> void HostPass( const uint32_t n, const F& body ) // body( first, last ) over [0, n)
{
	if (n < batchSerial) body( 0u, n ); else tinybvh_batch( vkc.threads, n, 0, body, hostStep );
}

bool Trace( VulkanBVH::Impl& m, const Ray* rays, Ray* out, const uint32_t count, bool* occluded )
{
	const bool anyHit = occluded != 0;
	VkDeviceAddress tlas = 0;
	if (!TraceRoot( m, tlas )) return false;
	if (!tlas) // empty: nothing to hit
	{
		if (anyHit) memset( occluded, 0, count );
		return true;
	}
	if (m.tlas) // masks first: a false return leaves the results untouched
	{
		std::atomic<bool> fits{ true };
		HostPass( count, [&]( const uint32_t first, const uint32_t last ) {
			for (uint32_t i = first; i < last; i++) if (!MaskFits( rays[i].mask )) { fits.store( false, std::memory_order_relaxed ); return; }
		} );
		if (!fits.load()) return false;
	}
	if (!MakePipelines()) return false;
	const uint32_t chunk = tinybvh_min( count, tinybvh_min( batchChunk, tinybvh_max( batchMinChunk, (count + 3) / 4 ) ) );
	for (VkSlot& s : vkc.slot) if (!ReserveSlot( s, chunk )) return false;
	// chunk c: gather it while the GPU traces chunk c - 1, submit it, then scatter chunk c - 1 while the GPU traces c
	bool ok = true;
	uint32_t c = 0;
	for (uint32_t first = 0; ok && first < count; first += chunk, c++)
	{
		VkSlot& s = vkc.slot[c & 1], & prev = vkc.slot[(c + 1) & 1];
		s.first = first, s.n = tinybvh_min( chunk, count - first );
		HostPass( s.n, [&]( const uint32_t a, const uint32_t b ) { Gather( rays + first, (float*)s.upload.map, a, b, m.tlas ); } );
		ok = Record( s, tlas, anyHit, m.tlas ) && SubmitAsync( s );
		if (!ok || !prev.cb) continue;
		ok = Finish( prev );
		if (ok) HostPass( prev.n, [&]( const uint32_t a, const uint32_t b ) { Scatter( prev, out, occluded, m.tlas, a, b ); } );
	}
	// the last chunk; after a failure, only wait for what is in flight
	for (VkSlot& s : vkc.slot) if (s.cb)
	{
		const bool done = Finish( s );
		if (ok && done) HostPass( s.n, [&]( const uint32_t a, const uint32_t b ) { Scatter( s, out, occluded, m.tlas, a, b ); } );
		ok = ok && done;
	}
	return ok;
}

// a tracer's buffers, fences and commands, after waiting for its slots in flight; it is then no longer ready
void ReleaseTracer( VulkanTracer::Impl& t )
{
	for (VkSlot& s : t.slots)
	{
		if (s.cb) vkWaitForFences( vkc.device, 1, &s.fence, VK_TRUE, ~0ull ), vkFreeCommandBuffers( vkc.device, vkc.pool, 1, &s.cb );
		FreeBuf( s.upload ), FreeBuf( s.readback ), FreeBuf( s.rays ), FreeBuf( s.hits ), FreeBuf( s.words );
		if (s.fence) vkDestroyFence( vkc.device, s.fence, 0 );
	}
	t.slots.clear();
	delete[] t.occluded;
	t.occluded = nullptr;
	if (t.ready)
	{
		if (t.prev) t.prev->next = t.next; else vkc.tracers = t.next;
		if (t.next) t.next->prev = t.prev;
		t.prev = t.next = 0, t.ready = false;
	}
}

void ReleaseAll()
{
	if (vkc.device && vkDestroyDevice)
	{
		while (vkc.tracers) ReleaseTracer( *vkc.tracers );
		for (VulkanBVH::Impl* m = vkc.live; m; )
		{
			VulkanBVH::Impl* next = m->next;
			FreeStructure( m->s ), FreeStructure( m->own ), m->built = false;
			m->prev = m->next = 0, m->linked = false;
			m = next;
		}
		for (int i = 0; i < 2; i++) if (vkc.pipe[i]) vkDestroyPipeline( vkc.device, vkc.pipe[i], 0 );
		if (vkc.pipeLayout) vkDestroyPipelineLayout( vkc.device, vkc.pipeLayout, 0 );
		FreeBuf( vkc.scratch ), FreeBuf( vkc.upload );
		for (VkSlot& s : vkc.slot)
		{
			FreeBuf( s.upload ), FreeBuf( s.readback ), FreeBuf( s.rays ), FreeBuf( s.hits ), FreeBuf( s.words );
			if (s.fence) vkDestroyFence( vkc.device, s.fence, 0 );
		}
		if (vkc.sizeQuery) vkDestroyQueryPool( vkc.device, vkc.sizeQuery, 0 );
		if (vkc.fence) vkDestroyFence( vkc.device, vkc.fence, 0 );
		if (vkc.pool) vkDestroyCommandPool( vkc.device, vkc.pool, 0 );
		if (vkc.ownsDevice) vkDestroyDevice( vkc.device, 0 );
	}
	if (vkc.ownsDevice && vkc.instance && vkDestroyInstance) vkDestroyInstance( vkc.instance, 0 );
#ifdef _WIN32
	if (vkc.library) FreeLibrary( (HMODULE)vkc.library );
#else
	if (vkc.library) dlclose( vkc.library );
#endif
	vkc = VkState();
	vkGetInstanceProcAddr = 0;
#define TINYBVH_VK_RESET( f ) f = 0;
	TINYBVH_VK_INSTANCE_FUNCS( TINYBVH_VK_RESET ) TINYBVH_VK_DEVICE_FUNCS( TINYBVH_VK_RESET )
#undef TINYBVH_VK_RESET
}

#define TINYBVH_VK_INSTANCE_LOAD( f ) f = (PFN_##f)vkGetInstanceProcAddr( vkc.instance, #f ); if (!f) return false;
#define TINYBVH_VK_DEVICE_LOAD( f ) f = (PFN_##f)vkGetDeviceProcAddr( vkc.device, #f ); if (!f) return false;

// the rest of VulkanInit, once instance, device and queue exist
bool FinishInit()
{
	TINYBVH_VK_INSTANCE_FUNCS( TINYBVH_VK_INSTANCE_LOAD )
	TINYBVH_VK_DEVICE_FUNCS( TINYBVH_VK_DEVICE_LOAD )
	VkPhysicalDeviceAccelerationStructurePropertiesKHR asProps = {}; asProps.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_PROPERTIES_KHR;
	VkPhysicalDeviceProperties2 p2 = {}; p2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2;
	p2.pNext = &asProps;
	vkGetPhysicalDeviceProperties2( vkc.physicalDevice, &p2 );
	vkc.scratchAlign = tinybvh_max( asProps.minAccelerationStructureScratchOffsetAlignment, 1u );
	vkc.maxPrims = asProps.maxPrimitiveCount, vkc.maxInstances = asProps.maxInstanceCount;
	memcpy( vkc.deviceName, p2.properties.deviceName, sizeof( vkc.deviceName ) );
	vkc.deviceName[sizeof( vkc.deviceName ) - 1] = 0;
	vkGetPhysicalDeviceMemoryProperties( vkc.physicalDevice, &vkc.memProps );
	VkCommandPoolCreateInfo cpci = {}; cpci.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
	cpci.queueFamilyIndex = vkc.queueFamily;
	if (vkCreateCommandPool( vkc.device, &cpci, 0, &vkc.pool ) != VK_SUCCESS) return vkc.pool = 0, false;
	VkFenceCreateInfo fci = {}; fci.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
	if (vkCreateFence( vkc.device, &fci, 0, &vkc.fence ) != VK_SUCCESS) return vkc.fence = 0, false;
	for (VkSlot& s : vkc.slot) if (vkCreateFence( vkc.device, &fci, 0, &s.fence ) != VK_SUCCESS) return s.fence = 0, false;
	VkQueryPoolCreateInfo qpi = {}; qpi.sType = VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO;
	qpi.queryType = VK_QUERY_TYPE_ACCELERATION_STRUCTURE_COMPACTED_SIZE_KHR, qpi.queryCount = 1;
	if (vkCreateQueryPool( vkc.device, &qpi, 0, &vkc.sizeQuery ) != VK_SUCCESS) return vkc.sizeQuery = 0, false;
	return vkc.ready = true;
}

bool HasExtension( const std::vector<VkExtensionProperties>& list, const char* name )
{
	for (const VkExtensionProperties& e : list) if (!strcmp( e.extensionName, name )) return true;
	return false;
}

const char* const deviceExtensions[3] = { VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME, VK_KHR_DEFERRED_HOST_OPERATIONS_EXTENSION_NAME, VK_KHR_RAY_QUERY_EXTENSION_NAME };

bool InitOwnDevice( const VulkanSettings& settings )
{
	// the loader comes with the GPU driver
#ifdef _WIN32
	HMODULE lib = LoadLibraryA( "vulkan-1.dll" );
	vkc.library = (void*)lib;
	if (lib) vkGetInstanceProcAddr = (PFN_vkGetInstanceProcAddr)(void*)GetProcAddress( lib, "vkGetInstanceProcAddr" );
#else
	void* lib = dlopen( "libvulkan.so.1", RTLD_NOW | RTLD_LOCAL );
	if (!lib) lib = dlopen( "libvulkan.so", RTLD_NOW | RTLD_LOCAL );
	vkc.library = lib;
	if (lib) vkGetInstanceProcAddr = (PFN_vkGetInstanceProcAddr)dlsym( lib, "vkGetInstanceProcAddr" );
#endif
	if (!vkGetInstanceProcAddr) return false;
	PFN_vkCreateInstance createInstance = (PFN_vkCreateInstance)vkGetInstanceProcAddr( 0, "vkCreateInstance" );
	PFN_vkEnumerateInstanceLayerProperties enumLayers = (PFN_vkEnumerateInstanceLayerProperties)vkGetInstanceProcAddr( 0, "vkEnumerateInstanceLayerProperties" );
	if (!createInstance || !enumLayers) return false;
	const char* layer = "VK_LAYER_KHRONOS_validation";
	bool validate = false;
	if (settings.validation)
	{
		uint32_t n = 0;
		enumLayers( &n, 0 );
		std::vector<VkLayerProperties> layers( n );
		enumLayers( &n, layers.data() );
		for (const VkLayerProperties& l : layers) validate |= !strcmp( l.layerName, layer );
	}
	VkApplicationInfo app = {}; app.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
	app.pApplicationName = "tinybvh", app.apiVersion = VK_API_VERSION_1_2;
	VkInstanceCreateInfo ici = {}; ici.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
	ici.pApplicationInfo = &app, ici.enabledLayerCount = validate ? 1 : 0, ici.ppEnabledLayerNames = &layer;
	if (createInstance( &ici, 0, &vkc.instance ) != VK_SUCCESS) return vkc.instance = 0, false;
	vkc.ownsDevice = true;
	TINYBVH_VK_INSTANCE_FUNCS( TINYBVH_VK_INSTANCE_LOAD )
	// a GPU with ray queries: the requested vendor, else a discrete GPU, else the first
	uint32_t n = 0;
	vkEnumeratePhysicalDevices( vkc.instance, &n, 0 );
	std::vector<VkPhysicalDevice> devs( n );
	vkEnumeratePhysicalDevices( vkc.instance, &n, devs.data() );
	int best = -1, bestScore = -1;
	for (uint32_t i = 0; i < n; i++)
	{
		VkPhysicalDeviceProperties p;
		vkGetPhysicalDeviceProperties( devs[i], &p );
		uint32_t e = 0;
		vkEnumerateDeviceExtensionProperties( devs[i], 0, &e, 0 );
		std::vector<VkExtensionProperties> ext( e );
		vkEnumerateDeviceExtensionProperties( devs[i], 0, &e, ext.data() );
		if (p.apiVersion < VK_API_VERSION_1_2) continue;
		bool hasAll = true;
		for (const char* x : deviceExtensions) hasAll &= HasExtension( ext, x );
		if (!hasAll) continue;
		VkPhysicalDeviceRayQueryFeaturesKHR rq = {}; rq.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_QUERY_FEATURES_KHR;
		VkPhysicalDeviceAccelerationStructureFeaturesKHR asf = {}; asf.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR;
		VkPhysicalDeviceVulkan12Features v12 = {}; v12.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES;
		VkPhysicalDeviceFeatures2 f2 = {}; f2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
		f2.pNext = &v12, v12.pNext = &asf, asf.pNext = &rq;
		vkGetPhysicalDeviceFeatures2( devs[i], &f2 );
		if (!v12.bufferDeviceAddress || !asf.accelerationStructure || !rq.rayQuery || !f2.features.shaderInt64) continue;
		int score = p.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU ? 1 : 0;
		const char* v = settings.vendor;
		if (v) score += ((!strcmp( v, "NVIDIA" ) && p.vendorID == 0x10de) || (!strcmp( v, "AMD" ) && p.vendorID == 0x1002) ||
			(!strcmp( v, "Intel" ) && p.vendorID == 0x8086) || strstr( p.deviceName, v )) ? 2 : 0;
		if (score > bestScore) best = (int)i, bestScore = score;
	}
	if (best < 0) return false;
	vkc.physicalDevice = devs[best];
	// a queue family with compute
	vkGetPhysicalDeviceQueueFamilyProperties( vkc.physicalDevice, &n, 0 );
	std::vector<VkQueueFamilyProperties> families( n );
	vkGetPhysicalDeviceQueueFamilyProperties( vkc.physicalDevice, &n, families.data() );
	vkc.queueFamily = ~0u;
	for (uint32_t i = 0; i < n && vkc.queueFamily == ~0u; i++) if (families[i].queueFlags & VK_QUEUE_COMPUTE_BIT) vkc.queueFamily = i;
	if (vkc.queueFamily == ~0u) return false;
	VkPhysicalDeviceRayQueryFeaturesKHR rq = {}; rq.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_QUERY_FEATURES_KHR;
	VkPhysicalDeviceAccelerationStructureFeaturesKHR asf = {}; asf.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR;
	VkPhysicalDeviceVulkan12Features v12 = {}; v12.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES;
	VkPhysicalDeviceFeatures2 f2 = {}; f2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
	f2.pNext = &v12, v12.pNext = &asf, asf.pNext = &rq;
	v12.bufferDeviceAddress = rq.rayQuery = asf.accelerationStructure = f2.features.shaderInt64 = VK_TRUE;
	const float priority = 1;
	VkDeviceQueueCreateInfo qci = {}; qci.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
	qci.queueFamilyIndex = vkc.queueFamily, qci.queueCount = 1, qci.pQueuePriorities = &priority;
	VkDeviceCreateInfo dci = {}; dci.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
	dci.pNext = &f2, dci.queueCreateInfoCount = 1, dci.pQueueCreateInfos = &qci, dci.enabledExtensionCount = 3, dci.ppEnabledExtensionNames = deviceExtensions;
	if (vkCreateDevice( vkc.physicalDevice, &dci, 0, &vkc.device ) != VK_SUCCESS) return vkc.device = 0, false;
	vkDestroyDevice = (PFN_vkDestroyDevice)vkGetDeviceProcAddr( vkc.device, "vkDestroyDevice" );
	PFN_vkGetDeviceQueue getQueue = (PFN_vkGetDeviceQueue)vkGetDeviceProcAddr( vkc.device, "vkGetDeviceQueue" );
	if (!getQueue) return false;
	getQueue( vkc.device, vkc.queueFamily, 0, &vkc.queue );
	return FinishInit();
}

} // namespace
} // namespace vkimpl

bool VulkanInit( const VulkanSettings& settings )
{
	using namespace vkimpl;
	std::lock_guard<std::mutex> guard( apiLock );
	if (vkc.ready) return true;
	if (InitOwnDevice( settings )) return true;
	ReleaseAll();
	return false;
}

bool VulkanInit( const VulkanDevice& device )
{
	using namespace vkimpl;
	std::lock_guard<std::mutex> guard( apiLock );
	if (vkc.ready) return true;
	if (!device.instance || !device.physicalDevice || !device.device || !device.queue || !device.getInstanceProcAddr) return false;
	vkGetInstanceProcAddr = device.getInstanceProcAddr;
	vkc.instance = device.instance, vkc.physicalDevice = device.physicalDevice, vkc.device = device.device;
	vkc.queue = device.queue, vkc.queueFamily = device.queueFamily, vkc.ownsDevice = false;
	if (FinishInit()) return true;
	ReleaseAll();
	return false;
}

const char* const* VulkanRequiredExtensions( uint32_t& count, const bool rayQuery )
{
	count = rayQuery ? 3 : 2;
	return vkimpl::deviceExtensions;
}

const char* VulkanDeviceName() { return vkimpl::vkc.deviceName; }

void VulkanShutdown()
{
	using namespace vkimpl;
	std::lock_guard<std::mutex> guard( apiLock );
	ReleaseAll();
}

VulkanBVH::~VulkanBVH()
{
	if (!impl) return;
	using namespace vkimpl;
	std::lock_guard<std::mutex> guard( apiLock );
	if (impl->linked) FreeStructure( impl->s ), FreeStructure( impl->own ), Unlink( impl );
	delete impl;
}

bool VulkanBVH::Build( const bvhvec4* vertices, const uint32_t primCount ) { return Build( bvhvec4slice( vertices, primCount * 3 ) ); }
bool VulkanBVH::Build( const bvhvec4* vertices, const uint32_t* indices, const uint32_t primCount )
{
	BVH_FATAL_ERROR_IF( primCount && !indices, "VulkanBVH::Build( .. ), no indices." );
	uint32_t vertexCount = 0;
	for (uint32_t i = 0; i < primCount * 3; i++) vertexCount = tinybvh_max( vertexCount, indices[i] + 1 );
	return Build( bvhvec4slice( vertices, vertexCount ), indices, primCount );
}
bool VulkanBVH::BuildQuick( const bvhvec4* vertices, const uint32_t primCount ) { return BuildQuick( bvhvec4slice( vertices, primCount * 3 ) ); }
bool VulkanBVH::BuildQuick( const bvhvec4* vertices, const uint32_t* indices, const uint32_t primCount )
{
	BVH_FATAL_ERROR_IF( primCount && !indices, "VulkanBVH::BuildQuick( .. ), no indices." );
	uint32_t vertexCount = 0;
	for (uint32_t i = 0; i < primCount * 3; i++) vertexCount = tinybvh_max( vertexCount, indices[i] + 1 );
	return BuildQuick( bvhvec4slice( vertices, vertexCount ), indices, primCount );
}
bool VulkanBVH::Build( const bvhvec4slice& vertices ) { return Build( vertices, 0, vertices.count / 3 ); }
bool VulkanBVH::BuildQuick( const bvhvec4slice& vertices ) { return BuildQuick( vertices, 0, vertices.count / 3 ); }
bool VulkanBVH::Build( const bvhvec4slice& vertices, const uint32_t* indices, const uint32_t primCount )
{
	BVH_FATAL_ERROR_IF( primCount && !vertices.data, "VulkanBVH::Build( .. ), no vertices." );
	for (uint32_t i = 0; indices && i < primCount * 3; i++) BVH_FATAL_ERROR_IF( indices[i] >= vertices.count, "VulkanBVH::Build( .. ), index out of range." );
	using namespace vkimpl;
	std::lock_guard<std::mutex> guard( apiLock );
	return BuildBlas( impl, vertices.data, vertices.stride, indices ? vertices.count : primCount * 3, indices, primCount, 0, 0, false );
}
bool VulkanBVH::BuildQuick( const bvhvec4slice& vertices, const uint32_t* indices, const uint32_t primCount )
{
	BVH_FATAL_ERROR_IF( primCount && !vertices.data, "VulkanBVH::BuildQuick( .. ), no vertices." );
	for (uint32_t i = 0; indices && i < primCount * 3; i++) BVH_FATAL_ERROR_IF( indices[i] >= vertices.count, "VulkanBVH::BuildQuick( .. ), index out of range." );
	using namespace vkimpl;
	std::lock_guard<std::mutex> guard( apiLock );
	return BuildBlas( impl, vertices.data, vertices.stride, indices ? vertices.count : primCount * 3, indices, primCount, 0, 0, true );
}
bool VulkanBVH::Build( const uint64_t vertices, const uint32_t vertexStride, const uint32_t vertexCount, const uint64_t indices, const uint32_t primCount )
{
	BVH_FATAL_ERROR_IF( primCount && (!vertices || !vertexCount), "VulkanBVH::Build( .. ), no vertices." );
	using namespace vkimpl;
	std::lock_guard<std::mutex> guard( apiLock );
	return BuildBlas( impl, 0, vertexStride, vertexCount, 0, primCount, vertices, indices, false );
}
bool VulkanBVH::BuildQuick( const uint64_t vertices, const uint32_t vertexStride, const uint32_t vertexCount, const uint64_t indices, const uint32_t primCount )
{
	BVH_FATAL_ERROR_IF( primCount && (!vertices || !vertexCount), "VulkanBVH::BuildQuick( .. ), no vertices." );
	using namespace vkimpl;
	std::lock_guard<std::mutex> guard( apiLock );
	return BuildBlas( impl, 0, vertexStride, vertexCount, 0, primCount, vertices, indices, true );
}

bool VulkanBVH::Build( const BLASInstance* instances, const uint32_t instCount, VulkanBVH** blasses, const uint32_t blasCount )
{
	BVH_FATAL_ERROR_IF( instCount && (!instances || !blasses), "VulkanBVH::Build( instances, .. ), no instances or BLASes." );
	using namespace vkimpl;
	std::lock_guard<std::mutex> guard( apiLock );
	if (!vkc.ready || instCount > vkc.maxInstances) return false;
	std::vector<VkAccelerationStructureInstanceKHR> list( instCount );
	for (uint32_t i = 0; i < instCount; i++)
	{
		const BLASInstance& b = instances[i];
		BVH_FATAL_ERROR_IF( b.blasIdx >= blasCount || !blasses[b.blasIdx] || blasses[b.blasIdx] == this, "VulkanBVH::Build( instances, .. ), bad blasIdx." );
		const Impl* blas = blasses[b.blasIdx]->impl;
		BVH_FATAL_ERROR_IF( !blas || !blas->built || blas->tlas, "VulkanBVH::Build( instances, .. ), a BLAS is not built." );
		const float* T = (const float*)&b.transform;
		if (b.Moves() || T[12] != 0 || T[13] != 0 || T[14] != 0 || T[15] != 1 || !MaskFits( b.mask ) || b.blasIdx >= (1u << 24)) return false;
		VkAccelerationStructureInstanceKHR& v = list[i];
		memcpy( v.transform.matrix, T, 48 ); // rows 0-2 of the row-major 4x4
		v.instanceCustomIndex = b.blasIdx, v.mask = b.mask & 255, v.instanceShaderBindingTableRecordOffset = 0;
		v.flags = VK_GEOMETRY_INSTANCE_TRIANGLE_FACING_CULL_DISABLE_BIT_KHR;
		v.accelerationStructureReference = blas->s.address; // 0 for an empty BLAS: an inactive instance
	}
	if (!impl) impl = new Impl();
	Link( impl );
	FreeStructure( impl->own );
	impl->tlas = true, impl->built = BuildTlas( impl->s, list.data(), instCount );
	return impl->built;
}

bool VulkanBVH::IntersectBatch( Ray* rays, const uint32_t count ) const
{
	BVH_FATAL_ERROR_IF( count && !rays, "VulkanBVH::IntersectBatch( .. ), no rays." );
	using namespace vkimpl;
	std::lock_guard<std::mutex> guard( apiLock );
	if (!vkc.ready) return false;
	BVH_FATAL_ERROR_IF( !impl || !impl->built, "VulkanBVH::IntersectBatch( .. ), not built." );
	return count == 0 || Trace( *impl, rays, rays, count, 0 );
}

bool VulkanBVH::IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded ) const
{
	BVH_FATAL_ERROR_IF( count && (!rays || !occluded), "VulkanBVH::IsOccludedBatch( .. ), no rays or results." );
	using namespace vkimpl;
	std::lock_guard<std::mutex> guard( apiLock );
	if (!vkc.ready) return false;
	BVH_FATAL_ERROR_IF( !impl || !impl->built, "VulkanBVH::IsOccludedBatch( .. ), not built." );
	return count == 0 || Trace( *impl, rays, 0, count, occluded );
}

VulkanTracer::~VulkanTracer()
{
	if (!impl) return;
	using namespace vkimpl;
	std::lock_guard<std::mutex> guard( apiLock );
	ReleaseTracer( *impl );
	delete impl;
}

bool VulkanTracer::Init( const VulkanBVH& bvh ) { return Init( bvh, Settings() ); }
bool VulkanTracer::Init( const VulkanBVH& bvh, const Settings& settings )
{
	BVH_FATAL_ERROR_IF( settings.capacity == 0 || settings.slots == 0, "VulkanTracer::Init( .. ), capacity and slots must be above 0." );
	using namespace vkimpl;
	std::lock_guard<std::mutex> guard( apiLock );
	if (!impl) impl = new Impl(); else ReleaseTracer( *impl );
	impl->bvh = &bvh, impl->settings = settings;
	if (!vkc.ready || !MakePipelines()) return false;
	impl->slots.resize( settings.slots );
	VkFenceCreateInfo fci = {}; fci.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
	for (VkSlot& s : impl->slots) if (!ReserveSlot( s, settings.capacity ) || vkCreateFence( vkc.device, &fci, 0, &s.fence ) != VK_SUCCESS)
		return s.fence = 0, ReleaseTracer( *impl ), false;
	impl->occluded = new bool[(size_t)settings.slots * settings.capacity];
	impl->prev = 0, impl->next = vkc.tracers, impl->ready = true;
	if (vkc.tracers) vkc.tracers->prev = impl;
	vkc.tracers = impl;
	return true;
}

VulkanRay* VulkanTracer::Rays( const uint32_t slot )
{
	BVH_FATAL_ERROR_IF( !impl || !impl->ready, "VulkanTracer::Rays( .. ), not initialized." );
	BVH_FATAL_ERROR_IF( slot >= impl->slots.size(), "VulkanTracer::Rays( .. ), no such slot." );
	return (VulkanRay*)impl->slots[slot].upload.map;
}

const VulkanHit* VulkanTracer::Hits( const uint32_t slot ) const
{
	BVH_FATAL_ERROR_IF( !impl || !impl->ready, "VulkanTracer::Hits( .. ), not initialized." );
	BVH_FATAL_ERROR_IF( slot >= impl->slots.size(), "VulkanTracer::Hits( .. ), no such slot." );
	return (const VulkanHit*)impl->slots[slot].readback.map;
}

const bool* VulkanTracer::Occluded( const uint32_t slot ) const
{
	BVH_FATAL_ERROR_IF( !impl || !impl->ready, "VulkanTracer::Occluded( .. ), not initialized." );
	BVH_FATAL_ERROR_IF( slot >= impl->slots.size(), "VulkanTracer::Occluded( .. ), no such slot." );
	return impl->occluded + (size_t)slot * impl->settings.capacity;
}

const uint32_t* VulkanTracer::Inst( const uint32_t slot ) const
{
	BVH_FATAL_ERROR_IF( !impl || !impl->ready, "VulkanTracer::Inst( .. ), not initialized." );
	BVH_FATAL_ERROR_IF( slot >= impl->slots.size(), "VulkanTracer::Inst( .. ), no such slot." );
	const vkimpl::VkSlot& s = impl->slots[slot];
	if (!s.tlas || impl::bvh_packed_inst<uint32_t>) return nullptr;
	return (const uint32_t*)((const char*)s.readback.map + (size_t)s.n * 16); // after the hits, as Record copies them
}

bool VulkanTracer::Submit( const uint32_t slot, const uint32_t count, const bool anyHit )
{
	using namespace vkimpl;
	std::lock_guard<std::mutex> guard( apiLock );
	if (!vkc.ready || !impl || !impl->ready) return false; // after VulkanShutdown
	BVH_FATAL_ERROR_IF( slot >= impl->slots.size(), "VulkanTracer::Submit( .. ), no such slot." );
	BVH_FATAL_ERROR_IF( count > impl->settings.capacity, "VulkanTracer::Submit( .. ), more rays than Settings::capacity." );
	VkSlot& s = impl->slots[slot];
	BVH_FATAL_ERROR_IF( s.busy, "VulkanTracer::Submit( .. ), the slot is in flight; Wait for it first." );
	VulkanBVH::Impl* m = impl->bvh->impl;
	BVH_FATAL_ERROR_IF( !m || !m->built, "VulkanTracer::Submit( .. ), the VulkanBVH is not built." );
	VkDeviceAddress tlas = 0;
	if (!TraceRoot( *m, tlas )) return false;
	s.first = 0, s.n = count, s.anyHit = anyHit, s.empty = count == 0 || tlas == 0, s.tlas = m->tlas;
	if (!s.empty && !(Record( s, tlas, anyHit, m->tlas ) && SubmitAsync( s ))) return false;
	return s.busy = true;
}

bool VulkanTracer::Ready( const uint32_t slot ) const
{
	using namespace vkimpl;
	BVH_FATAL_ERROR_IF( !impl, "VulkanTracer::Ready( .. ), not initialized." );
	BVH_FATAL_ERROR_IF( slot >= impl->slots.size() && impl->ready, "VulkanTracer::Ready( .. ), no such slot." );
	if (!impl->ready) return true;
	const VkSlot& s = impl->slots[slot];
	return !s.cb || vkGetFenceStatus( vkc.device, s.fence ) == VK_SUCCESS;
}

bool VulkanTracer::Wait( const uint32_t slot )
{
	using namespace vkimpl;
	BVH_FATAL_ERROR_IF( !impl, "VulkanTracer::Wait( .. ), not initialized." );
	if (!impl->ready) return false; // after VulkanShutdown
	BVH_FATAL_ERROR_IF( slot >= impl->slots.size(), "VulkanTracer::Wait( .. ), no such slot." );
	VkSlot& s = impl->slots[slot];
	if (!s.busy) return true;
	// the wait itself without the lock: other threads may submit other slots meanwhile
	bool ok = !s.cb || vkWaitForFences( vkc.device, 1, &s.fence, VK_TRUE, ~0ull ) == VK_SUCCESS;
	if (s.cb)
	{
		std::lock_guard<std::mutex> guard( apiLock ); // the command pool
		vkFreeCommandBuffers( vkc.device, vkc.pool, 1, &s.cb ), s.cb = 0;
	}
	s.busy = false;
	if (!ok) return false;
	bool* occ = impl->occluded + (size_t)slot * impl->settings.capacity;
	if (s.empty) // nothing to hit: misses, with t = tmax
	{
		if (s.anyHit) memset( occ, 0, s.n );
		else for (uint32_t i = 0; i < s.n; i++)
		{
			const float tmax = ((const VulkanRay*)s.upload.map)[i].tmax;
			const VulkanHit miss = { tmax, 0, 0, ~0u };
			((VulkanHit*)s.readback.map)[i] = miss;
		}
	}
	else if (s.anyHit)
	{
		const uint32_t* word = (const uint32_t*)((const char*)s.readback.map + (size_t)s.n * 16);
		HostPass( s.n, [&]( const uint32_t a, const uint32_t b ) { for (uint32_t i = a; i < b; i++) occ[i] = word[i] != 0; } );
	}
	return true;
}

uint64_t VulkanBVH::Bytes() const { return impl ? impl->s.bytes : 0; }
VkAccelerationStructureKHR_T* VulkanBVH::Handle() const { return impl ? (VkAccelerationStructureKHR_T*)impl->s.as : nullptr; }
uint64_t VulkanBVH::Address() const { return impl ? impl->s.address : 0; }

} // namespace tinybvh

#undef TINYBVH_VK_INSTANCE_FUNCS
#undef TINYBVH_VK_DEVICE_FUNCS
#undef TINYBVH_VK_INSTANCE_LOAD
#undef TINYBVH_VK_DEVICE_LOAD

#endif // TINYBVH_VK_IMPLEMENTATION
