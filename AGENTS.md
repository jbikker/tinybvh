# AGENTS.md: using TinyBVH in a project

This file is for coding agents that add ray tracing or spatial queries to an application with TinyBVH. It says what to pick, what to avoid and what to check. `README.md` is the full overview, and the headers are the reference: look up a signature before you use it.

TinyBVH builds a bounding volume hierarchy (BVH) over triangles, boxes or custom primitives, and finds ray hits, occlusion, overlaps and nearest points with it. It is C++17, header-only and without dependencies, for x64 (AVX2), ARM (NEON) and WebAssembly. It also produces BVHs for GPU tracing. License: MIT.

## Running start

1. Copy `tiny_bvh.h` and the seven headers it includes into one folder: `tiny_bvh_base.h`, `tiny_bvh_x86_float.h`, `tiny_bvh_x86_double.h`, `tiny_bvh_arm_float.h`, `tiny_bvh_arm_double.h`, `tiny_bvh_gpu.h` and `tiny_bvh_experimental.h`. Include only `tiny_bvh.h`.
2. Define `TINYBVH_IMPLEMENTATION` before the include in **exactly one** source file. A small file of its own is best: it takes seconds to compile.
3. On x64, compile with AVX2 and FMA: `-O3 -mavx2 -mfma`, or `/O2 /arch:AVX2` with MSVC. **Use the same flags and TinyBVH defines in every file that includes the header.** On Linux, add `-pthread`.

```cpp
#define TINYBVH_IMPLEMENTATION // in one source file only
#include "tiny_bvh.h"
#include <cstdio>
#include <vector>

int main()
{
	// Three vertices per triangle, 16 bytes each: x, y, z and a free float.
	std::vector<tinybvh::bvhvec4> tris = { { -1, -1, 5, 0 }, { 1, -1, 5, 0 }, { 0, 1, 5, 0 } };
	tinybvh::BVH4_CPU bvh;
	bvh.Build( tris.data(), (uint32_t)tris.size() / 3 ); // the last argument counts triangles, not vertices
	tinybvh::Ray ray( tinybvh::bvhvec3( 0, 0, 0 ), tinybvh::bvhvec3( 0, 0, 1 ) );
	bvh.Intersect( ray );
	if (ray.hit.t < BVH_FAR) printf( "triangle %u at t = %f\n", ray.hit.prim, ray.hit.t );
}
```

`tris` must stay alive and in place as long as the BVH is used: TinyBVH refers to your geometry and does not copy it.

## Which layout?

All layouts have the same basic interface, so changing one is changing one type name.

| situation | use |
| --- | --- |
| CPU ray tracing with many rays per build: renderers, bakers, visibility | **`BVH4_CPU`** |
| The same, with mostly incoherent rays (bounces, ambient occlusion) in a large scene | measure `BVH8_CPU` too (AVX2 only) |
| Geometry that changes every frame, few rays per build, or picking | `BVH` |
| Overlap, nearest point or sphere sweep queries; custom primitives; the top level of a scene | `BVH` (the wide layouts don't have these) |
| Coordinates too large or too precise for floats | `BVH4_Double`, or `BVH_Double` where you'd use `BVH`; rays are `RayEx` |
| GPU tracing with a simple kernel of your own | `BVH_GPU` |
| GPU tracing in compute, compact and fast | `BVH8_CWBVH`; measure `BVH_GPU` too, which can win on nearest hits |
| AMD ray tracing hardware from OpenCL | `BVH4_AMD_HW` (RDNA3), `CWBVH8_AMD_HW` (RDNA4) |
| Voxels | `VoxelSet` |

`BVH` is the reference layout and the input for all others. It has the most features and the fastest build, but it is **not** the fastest to trace. Don't judge TinyBVH's ray tracing speed by it.

`BVH_Motion`, `BVH_Hair`, `BVH_Displaced` and `BVH_DOBB` are experimental: their interfaces may change.

## Balancing build time and ray tracing speed

A better tree costs more to build and pays that back per ray. So first estimate the **number of rays per build**.

Measured on a Ryzen AI 9 HX 370 laptop with clang `-O3 -mavx2 -mfma`. Builds use all cores, tracing uses one core, and rays are traced one at a time. Read the ratios, not the absolute numbers.

| Crytek Sponza, 262k triangles | build | primary | bounce | shadow |
| --- | --- | --- | --- | --- |
| `BVH`, `Build` | 7 ms | 3.9 Mrays/s | 1.3 | 6.0 |
| `BVH`, `BuildHQ` | 12 ms | 4.9 | 1.6 | 6.9 |
| `BVH4_CPU`, `Build` | 18 ms | 7.3 | 2.8 | 15.8 |
| `BVH4_CPU`, `BuildHQ` | 26 ms | 9.2 | 3.6 | 17.5 |
| `BVH4_CPU`, `Build` + `Optimize` | 103 ms | 9.9 | 3.5 | 17.0 |
| `BVH8_CPU`, `BuildHQ` | 27 ms | 8.2 | 4.2 | 12.1 |

| Part of Bistro, 1.4M triangles | build | primary | bounce | shadow |
| --- | --- | --- | --- | --- |
| `BVH`, `Build` | 33 ms | 3.1 Mrays/s | 0.6 | 5.1 |
| `BVH4_CPU`, `Build` | 75 ms | 6.5 | 2.1 | 13.1 |
| `BVH4_CPU`, `BuildHQ` | 111 ms | 8.0 | 2.4 | 12.2 |
| `BVH8_CPU`, `BuildHQ` | 115 ms | 6.4 | 2.8 | 11.3 |

What follows from this:

- **`BVH4_CPU` instead of `BVH`** earns back its longer build after roughly 50,000 incoherent rays per core that traces. A renderer passes that in its first frame. A few thousand picking or line-of-sight rays per rebuild don't.
- **`BuildHQ` instead of `Build`** splits large triangles. It helps most where triangle sizes vary a lot, as in architecture, and little on evenly tessellated scans. Use it for static geometry. A tree made with it can't be refitted.
- **`Optimize`** takes several times the build time and doesn't always beat `BuildHQ`. Try it on static scenes that you trace for seconds or longer, and keep it only if your own timing improves.
- **`settings.autoOrient = true`** can help static scenes that are not aligned with the axes. It does nothing when no rotation helps. On the CPU nothing else changes; on the GPU you must use the kernels for rotated trees.
- **Built once, shipped with the application:** build offline, optimize with `tools/bvhopt.cpp`, `Save` the result and `Load` it at run time.

## Geometry that moves

Take the first line that fits:

1. **Rigid objects:** one BVH per object (a BLAS) and a top-level BVH (a TLAS) over the instances. Change the transforms and rebuild only the TLAS. With 1,000 instances that took 0.15 ms.
2. **The same triangles, slightly deformed:** `BVH::Refit()`. It took 1 ms on Sponza, where a rebuild took 5 ms. Rays get slower as the shape moves away from the one the tree was built for, so rebuild now and then.
3. **Large deformation, or triangles added and removed:** call `Build` on the same object again. It reuses its memory, so that is faster than making a new object.

`BVH4_CPU::Refit()` also converts the whole tree again, so it only takes about half the time of a rebuild. When every frame changes the mesh, compare it with a plain `BVH`.

```cpp
using namespace tinybvh;
BVH4_CPU chair, table;
chair.Build( chairTris, chairTriCount );
table.BuildHQ( tableTris, tableTriCount );
BVHBase* blasses[] = { &chair, &table };        // any mix of the CPU layouts
BLASInstance instances[3];
instances[0].blasIdx = 0, instances[1].blasIdx = 0, instances[2].blasIdx = 1;
instances[1].transform[3] = 2.5f;               // row by row; translation in elements 3, 7 and 11
BVH tlas;                                       // the top level is always a BVH
tlas.Build( instances, 3, blasses, 2 );         // also computes the inverse transforms
Ray ray( bvhvec3( 0, 1, -5 ), bvhvec3( 0, 0, 1 ) );
tlas.Intersect( ray );                          // ray.hit.inst: instance; ray.hit.prim: triangle in its BLAS
```

After you change a transform or rebuild or refit a BLAS, build the TLAS again; a TLAS can't be refitted. The arrays of instances and BLASses must stay alive, like the triangles. Normals from a BLAS are in object space: transform them. `tlas.c_inst` (default 4) is the price of an instance in the TLAS build; `c_int` only counts for triangles.

## Tracing rays well

- **Shadow and visibility rays: use `IsOccluded`, not `Intersect`.** It stops at the first hit. Pass the distance to the light as the ray's maximum: `Ray( origin, direction, distance )`.
- **A ray holds its result.** `Intersect` only looks for hits nearer than `ray.hit.t`. To use a ray again, make a new one, or set `ray.hit.t` back to `BVH_FAR`.
- **Let the constructor make rays:** it also computes the reciprocal direction `rD`. If you change `ray.D` yourself, update `ray.rD = tinybvh_rcp( ray.D )`.
- **Directions need not be normalized,** and TinyBVH doesn't do it for you. `hit.t` is in units of the direction's length.
- **Move the origin of secondary rays off the surface,** for example along the normal by a small fraction of the scene size, and end shadow rays just before the light. TinyBVH adds no offset.
- **Shading data comes from your own arrays:** `hit.prim` is the triangle's index in your input. A vertex attribute is `(1 - u - v) * a0 + u * a1 + v * a2`.
- **Use all cores.** `Intersect` and `IsOccluded` are const and safe to call from many threads on one BVH, but not while it's being built or refitted. If you have no threads of your own: `IntersectBatch( rays, count )` and `IsOccludedBatch( rays, count, occluded )`.
- **Coherent rays:** `IntersectBundle` on `BVH4_CPU` and `BVH` traces `TINYBVH_BUNDLE_RAYS` (64) rays together, such as an 8 x 8 pixel tile. Don't use it for bounce rays.
- **Backface culling, alpha testing, instance masks:** see ray flags, the filter hook, opacity micro maps and ray masks in `README.md`.

## Your own data and queries

```cpp
using namespace tinybvh;
// Indexed triangles over an interleaved vertex buffer.
struct Vertex { bvhvec4 position; bvhvec3 normal; float u, v; float pad[3]; }; // 48 bytes
std::vector<Vertex> vertices( 3 );
std::vector<uint32_t> indices = { 0, 1, 2 };
vertices[1].position = bvhvec4( 1, 0, 0, 0 ), vertices[2].position = bvhvec4( 0, 1, 0, 0 );
bvhvec4slice positions( &vertices[0].position, vertices.size(), sizeof( Vertex ) );
BVH bvh;
bvh.Build( positions, indices.data(), (uint32_t)indices.size() / 3 );
// Queries on BVH, without rays.
bool touches = bvh.OverlapSphere( bvhvec3( 0.2f, 0.2f, 0.1f ), 0.5f );
Intersection nearest;
bool found = bvh.ClosestPoint( bvhvec3( 0.2f, 0.2f, 1 ), nearest ); // nearest.t: distance; nearest.prim, u, v
```

**The vertex stride must be a multiple of 16 bytes.** Tightly packed 12-byte positions, as many mesh loaders give them, end in a fatal error: copy them to `bvhvec4` first.

Custom primitives (spheres, curves, boxes of your own) need a bounds function and an intersection function, on `BVH`:

```cpp
using namespace tinybvh;
static bvhvec4 spheres[2] = { { 0, 0, 5, 1 }, { 3, 0, 5, 1 } }; // position, radius
auto bounds = []( const uint32_t i, bvhvec3& bmin, bvhvec3& bmax, void* )
{
	bmin = bvhvec3( spheres[i] ) - bvhvec3( spheres[i].w ), bmax = bvhvec3( spheres[i] ) + bvhvec3( spheres[i].w );
};
auto intersect = []( Ray& ray, const uint32_t i, void* ) -> bool
{
	const bvhvec3 oc = ray.O - bvhvec3( spheres[i] );
	const float a = tinybvh_dot( ray.D, ray.D ), b = tinybvh_dot( oc, ray.D );
	const float d = b * b - a * (tinybvh_dot( oc, oc ) - spheres[i].w * spheres[i].w);
	if (d < 0) return false;
	const float t = (-b - sqrtf( d )) / a;
	if (t <= 0 || t >= ray.hit.t) return false; // only accept nearer hits
	ray.hit.t = t, ray.SetHitPrim( i );          // SetHitPrim also records the instance
	return true;
};
BVH bvh;
bvh.Build( bounds, 2 );
bvh.customIntersect = intersect; // set customIsOccluded as well if you call IsOccluded
Ray ray( bvhvec3( 0, 0, 0 ), bvhvec3( 0, 0, 1 ) );
bvh.Intersect( ray );
```

Save and load, with a rebuild when the file is missing, or was written by another version:

```cpp
using namespace tinybvh;
BVH4_CPU bvh;
if (!bvh.Load( "scene.bvh4", triCount )) bvh.BuildHQ( tris, triCount ), bvh.Save( "scene.bvh4" );
```

The file doesn't know whether your geometry changed: use a new file name, or delete the file, when it does.

## GPU

The CPU builds the tree; you upload it and trace in a kernel or shader.

- **OpenCL, ready to use:** `GPUTracer` in `tiny_bvh_ocl.h` converts a `BVH` to a layout that suits the device, uploads it and traces batches of rays.
- **OpenCL, your own kernels:** include `kernels/tinybvh.cl` and switch on the layouts you need, for example `BLAS_CWBVH`. The top of the file explains the switches.
- **Other APIs:** start from the examples for OpenGL compute, DirectX 12 and Vulkan, or from `kernels/traverse_cwbvh.slang`.
- **Upload the right buffers:** for `BVH8_CWBVH`, `bvh8Data` (`usedBlocks` x 16 bytes) and `bvh8Tris` (`usedTriBlocks` x 16 bytes). Match the layout to its own kernel.
- **Ray order matters:** give each group of threads an 8 x 4 pixel tile, not a row of pixels.
- **Copying rays costs time.** For a few thousand rays, the CPU is usually faster.

## Pitfalls

- **Slow for no clear reason:** AVX2 and FMA are probably missing from the file with `TINYBVH_IMPLEMENTATION`. `BVH4_CPU` then runs scalar code and `Build` uses the slow reference builder. The only sign is a compiler warning: "AVX2 and FMA not enabled in compilation".
- **Debug builds** are many times slower. Never judge performance by them; consider optimizing the implementation file in debug builds too.
- **Dangling geometry:** a `std::vector` that grows, or goes out of scope, after `Build`.
- **Empty meshes:** building over zero triangles is a fatal error. Skip them.
- **Fatal errors don't return.** To report them your own way, use `tinybvh_set_fatal_error_handler`.
- **BVHs can't be copied,** only moved. Keep them in a `std::vector` that you size once, or in `std::unique_ptr`: a TLAS holds pointers to its BLASses.
- **Many small builds at once:** build each object on its own thread with `settings.enableThreading = false`. Below 50,000 triangles a build uses one thread anyway.
- **Settings come before `Build`:** `bvh.settings` has no effect on a tree that exists.
- **Old code samples:** don't call the `BuildAVX` or `BuildNEON` of early versions. `Build` picks the fast builder itself.

## Compile time and other languages

The implementation file compiles faster if you leave out what you don't use. Common choices: `NO_DOUBLE_PRECISION_SUPPORT`, `TINYBVH_NO_GPU`, `NO_VOXEL_SUPPORT` and `NO_HAIR_SUPPORT`. Define them for the whole project. For one header with only the parts you need, use the [online customizer](https://jbikker.github.io/tinybvh/).

To use your own vector types, define `TINYBVH_USE_CUSTOM_VECTOR_TYPES`; `examples_new/minimal_glm.cpp` shows how. C and languages that call C use `tiny_bvh_c.h`. `README.md` lists bindings for Rust, Python and .NET.

## Examples to start from

Each is one source file in `examples_new/`, with build commands at the top.

| task | example |
| --- | --- |
| Smallest program | `minimal_tinybvh.cpp` |
| Render a textured mesh on all cores | `minimal_render.cpp`; through the C API: `minimal_render_capi.cpp` |
| Indexed mesh, interleaved vertices | `minimal_mesh.cpp` |
| Deforming mesh; rebuild every frame | `minimal_refit.cpp`; `minimal_rebuild.cpp` |
| Custom primitives; in double precision | `minimal_custom.cpp`; `minimal_double.cpp` |
| Collision queries | `minimal_physics.cpp` |
| Alpha-tested geometry | `minimal_opacity.cpp` |
| OpenCL; OpenGL compute | `minimal_gpu.cpp`; `minimal_compute.cpp` |
| GLM, Eigen or DirectXMath types | `minimal_glm.cpp`, `minimal_eigen.cpp`, `minimal_directxmath.cpp` |

## Before you call it done

1. Compare a few thousand hits with those of a plain `BVH`, or with a loop over all triangles. Distances should agree to about 1e-4 relative. Where triangles touch or overlap, `prim` may differ.
2. Check that the build log has no "AVX2 and FMA not enabled" warning.
3. Time a release build with the application's own rays: the build and the tracing separately. Then try `BVH4_CPU` against `BVH8_CPU`, and `Build` against `BuildHQ`, and keep the best total.

## Working on TinyBVH itself

Send pull requests to the [dev branch](https://github.com/jbikker/tinybvh/tree/dev), not to main. Follow the style of the surrounding code, keep the library free of dependencies, and run the programs in `tests/` before and after your change.
