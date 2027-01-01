# Dev

This is the **development branch** of TinyBVH. Please submit your PRs here.

# TinyBVH

High-performance header-only BVH construction and traversal library, written in C++14 / "Sane C++" (or "C with classes"), with C++17 for threading. A C API is also provided. **This library has no dependencies.**

Current version: **2.0.0**.

<p align="center">
<img src="images/landscape.png" alt="Landscape" width="100%"></img>
<sub><i>"Landscape", by Laubwerk (CC BY 4.0), converted to glTF by Erfan Momeni. Rendered in real-time on a laptop RTX 5080 using TinyBVH.</i></sub>
<br><br></p>

TinyBVH is _fast_. Here is, in a nutshell, how its build time and traversal speed compare to [Intel's Embree](https://www.embree.org) and [Madmann91's BVH library](https://github.com/madmann91/bvh):

![Performance](images/perfgraphs.svg)

TinyBVH builds a SAH BVH faster than Embree and Madmann91, and in Crytek's Sponza it traces individual primary and occlusion rays faster than those libraries. You can verify these results using `tiny_bvh_benchmark.cpp`; for the build times, TinyBVH and Madmann91 were compiled with clang. If you suspect an imperfection in the experiment setup, please [let me know](mailto:bikker.j@protonmail.com).

<p align="center"><img src="images/cpu_vs_gpu.svg" alt="Performance" width="410"></img></p>

On the GPU, (multicore) CPU performance is dwarfed: TinyBVH traces _2 to 4 billion primary rays_ per second on an RTX 5080 laptop GPU in Crytek's Sponza using the basic binary BVH format, in OpenCL and without relying on ray tracing hardware. That is 2 to 4 rays per pixel at 4K@120Hz. Even higher throughput is achieved on AMD devices, where low-level ray tracing hardware can be leveraged directly from TinyBVH.

---

**Contents:** [Getting started](#getting-started) &middot; [Builders](#builders) &middot; [Layouts](#layouts) &middot; [Geometry and traversal](#geometry-and-traversal) &middot; [TLAS, instancing and custom geometry](#tlas-instancing-and-custom-geometry) &middot; [Maintaining a BVH](#maintaining-a-bvh) &middot; [bvhopt](#offline-optimization-bvhopt) &middot; [Tools](#tools) &middot; [C API](#c-api) &middot; [Memory and threading](#memory-and-threading) &middot; [Configuration](#configuration) &middot; [Examples](#examples) &middot; [GPU and platforms](#gpu-and-platforms) &middot; [TinyBVH in the Wild](#tinybvh-in-the-wild)

---

# Getting started

The library is `tiny_bvh.h` plus seven headers next to it. Keep them together, include only `tiny_bvh.h`, and define `TINYBVH_IMPLEMENTATION` in exactly one translation unit.

For a single header with only the parts you use, see the [online customizer](https://jbikker.github.io/tinybvh/).

Basic use of the library:

```cpp
#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"

tinybvh::BVH bvh;
bvh.Build( (tinybvh::bvhvec4*)myTriData, triangleCount );
tinybvh::Ray ray( tinybvh::bvhvec3( 0, 0, 0 ), tinybvh::bvhvec3( 0, 0, 1 ) );
bvh.Intersect( ray );   // hit if ray.hit.t < BVH_FAR; see ray.hit.prim, ray.hit.u, ray.hit.v
```

Here, `myTriData` holds three vertices per triangle, each consisting of four floats: x, y, z and a dummy value that exists purely for a more efficient memory layout. `bvh.Intersect(ray)` finds the nearest intersection along the ray. Shadow rays use `bvh.IsOccluded(ray)`.

See [`minimal_tinybvh.cpp`](https://github.com/jbikker/tinybvh/blob/main/examples_new/minimal_tinybvh.cpp) for a (really) small example, and the [Basic Use](https://jacco.ompf2.com/2025/01/24/tinybvh-manual-basic-use) and [Advanced Topics](https://jacco.ompf2.com/2025/01/25/tinybvh-manual-advanced) manuals for more. New to BVHs? Start with [this series of articles](https://jacco.ompf2.com/2022/04/13/how-to-build-a-bvh-part-1-basics).

# Builders

Inside TinyBVH, `Build` forwards to a specialized builder, selected via `bvh.settings`:

| setting                      | builder                                                                                                                                                                                                                                                               |
|:---------------------------- |:--------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| _(default)_                  | **Bonsai** ([Ganestam et al., 2015](https://jcgt.org/published/0004/03/02/)) for fast builds and good BVH quality.                                                                                                                                                    |
| `useSpatialSplits`           | **Bonsai HQ** ([Ganestam & Doggett, 2016](https://doi.org/10.1111/cgf.12831)): Bonsai, with SAH-guided spatial splits. Takes about twice as long, but yields a better BVH.                                                                                            |
| `binnedBVH`                  | **Binned SAH** builder leveraging AVX (x86) or NEON (ARM). When combined with `useSpatialSplits`: **SBVH** ([Stich et al., 2009](https://www.nvidia.com/docs/IO/77714/sbvh.pdf)).                                                                                     |
| `useSIMDifavailable = false` | Scalar reference binned SAH builder; SBVH with `useSpatialSplits`.                                                                                                                                                                                                    |
| `usePresplitting`            | Pre-splits triangles before building ([Karras & Aila, 2013](https://research.nvidia.com/sites/default/files/pubs/2013-07_Fast-Parallel-Construction/karras2013hpg_paper.pdf); also see the [explanation](https://github.com/BoyBaykiller/IDKEngine) by BoyBaykiller). |
| `useFullSweep`               | Full-sweep SAH builder, for experiments (with support from [BoyBaykiller](https://github.com/BoyBaykiller)).                                                                                                                                                          |
| `useHPLOC`                   | **H-PLOC** ([Benthin et al., 2024](https://gpuopen.com/download/HPLOC.pdf)); builds trees identical to the [NexusBVH](https://github.com/pattimont/NexusBVH) CUDA code, for comparisons.                                                                               |

Additional settings can be found in struct `BVHBuildSettings`. All settings are per-BVH and are passed on to the layouts a BVH is built from:

```cpp
tinybvh::BVH4_CPU bvh;
bvh.settings.useSpatialSplits = true;   // Bonsai HQ
bvh.Build( (tinybvh::bvhvec4*)myTriData, triangleCount );
```

For backwards compatibility with older versions of the library, `BuildHQ` builds with spatial splits for that one build, and `BuildSIMD` invokes the SIMD builder directly.

# Layouts

TinyBVH offers a broad range of BVH layouts, specialized for various use cases.

| layout                      | description                                                                                                                                                                                                                                                                                                           |
|:--------------------------- |:--------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `BVH`                       | 32-byte nodes, two per cache line. Every other layout is produced from this one.                                                                                                                                                                                                                                      |
| `BVH_Verbose`               | 64-byte nodes with child and parent indices, for tree surgery and the optimizer.                                                                                                                                                                                                                                      |
| `MBVH<M>`                   | M-wide intermediate format ([Wald et al., 2008](https://graphics.stanford.edu/~boulos/papers/multi_rt08.pdf)), used to produce the wide layouts.                                                                                                                                                                      |
| `BVH4_CPU`                  | AVX2 / NEON 4-wide traversal ("WiVe", [Fuetterling et al., 2017](https://web.cs.ucdavis.edu/~hamann/FuetterlingLojewskiPfreundtHamannEbertHPG2017PaperFinal06222017.pdf)), with octant-specialized kernels and four triangles per leaf. **The fastest option on CPU.**                                                |
| `BVH8_CPU`                  | AVX2 8-wide WiVe traversal, left in for reference.                                                                                                                                                                                                                                                                    |
| `BVH_GPU`                   | 64-byte nodes storing both child AABBs ([Aila & Laine, 2009](https://research.nvidia.com/sites/default/files/pubs/2009-08_Understanding-the-Efficiency/aila2009hpg_paper.pdf)), for a simple GPU kernel.                                                                                                              |
| `BVH4_GPU`                  | Compact quantized 4-wide format for GPU ray tracing.                                                                                                                                                                                                                                                                  |
| `BVH8_CWBVH`                | 80-byte compressed 8-wide nodes for state-of-the-art GPU traversal ([Ylitie et al., 2017](https://research.nvidia.com/publication/2017-07_efficient-incoherent-ray-traversal-gpus-through-compressed-wide-bvhs); [code by AlanIWBFT](https://github.com/AlanIWBFT/CWBVH)). `CWBVH_COMPRESSED_TRIS` is off by default. |
| `BVH4_AMD_HW`               | AMD hardware BVH4 format (BOX32 and BOX16 nodes, triangle nodes holding one triangle or an edge-sharing pair), RDNA3 and up. By Alessandro Salo.                                                                                                                                                                      |
| `CWBVH8_AMD_HW`             | AMD RDNA4 hardware BVH8 format: BOX32 nodes, and primitive nodes holding up to eight triangle pairs. By Alessandro Salo.                                                                                                                                                                                              |
| `BVH_DOBB`                  | _Experimental._ 8-wide compressed nodes whose child boxes are stored in one of 104 discrete rotated frames ([Kern et al., 2025](https://arxiv.org/abs/2506.22849)). By [mmmuscus](https://github.com/mmmuscus).                                                                                                       |
| `VoxelSet`                  | 256³ brick-based voxel object with DDA traversal, usable as a BLAS.                                                                                                                                                                                                                                                   |
| `BVH_Double`, `BVH4_Double` | Double-precision `BVH` and `BVH4_CPU` (AVX2 and NEON kernels), with 64-bit indices.                                                                                                                                                                                                                                   |

Every BVH layout is a template on scalar and index type: `<float, uint32_t>`, or `<double, uint64_t>` for the double precision ones. The wide CPU layouts fall back to portable scalar traversal where AVX2 or NEON is unavailable.

# Geometry and traversal

A BVH can be constructed over triangles or AABBs:

```cpp
bvh.Build( vertices, indices, triangleCount );          // indexed geometry
bvh.Build( bvhvec4slice( vertices, count, stride ) );   // interleaved vertex buffer (by David Peicho)
bvh.BuildAABB( aabbs, primCount );                      // BVH over AABBs
```

A *slice* lets you use interleaved vertex buffers. Building a BVH over AABBs is useful when using geometry other than triangles.

Basic BVH traversal:

```cpp
bvh.Intersect( ray );                       // closest hit; result in ray.hit
bool occluded = bvh.IsOccluded( ray );      // any hit, for shadow rays
```

The `Intersect` method finds the *nearest* intersection along a ray, while `IsOccluded` finds any hit along a ray.

For `Intersect` the result is stored in `ray.hit`: `t`, barycentrics `u` and `v`, and `prim`.

For advanced use there are OptiX-style **ray masks**, **filter hooks** for alpha testing and **ray flags** for front- or backface culling. Triangles can have **opacity micromaps** ([Gruen et al., 2020](https://dl.acm.org/doi/10.1145/3406180)). The triangle test can be the default test by [Möller & Trumbore (1997)](https://doi.org/10.1080/10867651.1997.10487468), or, using the `WATERTIGHT_TRITEST` define, the watertight test by [Woop et al. (2013)](https://jcgt.org/published/0002/01/05/paper.pdf).

The `BVH` layout can also be used for physics-related queries:

```cpp
bool hit = bvh.OverlapSphere( pos, r );                 // does any triangle touch the sphere
bool hit = bvh.OverlapCapsule( p0, p1, r );             // ... the capsule (segment p0-p1, radius r)
uint32_t n = bvh.OverlapAABB( bmin, bmax, prims, cap ); // all triangles touching the box; first 'cap' in prims
bool found = bvh.ClosestPoint( p, hit, maxDist );       // nearest point on any triangle: hit.t, u, v, prim
bool contact = bvh.SweepSphere( ray, r );               // first contact of a sphere moving along the ray: ray.hit
```

Note that TinyBVH is not a full physics library, but these queries can be used to build one.

# TLAS, instancing and custom geometry

A _Top-Level Acceleration Structure_ is a BVH over instances, each referencing a BLAS with a 4x4 matrix transform. BLASes of different layouts can be mixed, and a single BLAS can be instanced many times:

```cpp
tinybvh::BVH blas;
blas.Build( (tinybvh::bvhvec4*)myTriData, triangleCount );
tinybvh::BLASInstance inst[2];
inst[0].blasIdx = inst[1].blasIdx = 0;
inst[1].transform = myMatrix;   // instance transform; inverted by the TLAS build
tinybvh::BVHBase* blasList[] = { &blas };
tinybvh::BVH tlas;
tlas.Build( inst, 2, blasList, 1 );
tlas.Intersect( ray );
```

Changing transforms and rebuilding a TLAS gives cheap rigid animation.

Custom primitives work through callbacks: an AABB function, plus `customIntersect` and `customIsOccluded`. A BLAS with custom primitives, or hair, or voxels, can be referenced by the TLAS. This way, triangles, custom geometry, hair and voxel objects can be combined in a single scene.

# Maintaining a BVH

A constructed BVH can be altered in several useful ways.

* **Refit.** `Refit` updates bounds for changed triangles. This is much faster than a rebuild, and good for subtle animation. However, it does not work when the triangle count changes, nor for trees with spatial splits; when in doubt, consult `isRefittable()`.
* **Optimize.** `Optimize()` improves BVH quality. It attempts to lower SAH cost by parallel reinsertion ([Meister & Bittner, 2018](https://meistdan.github.io/publications/prbvh/paper.pdf)). For static scenes, you can use the offline [bvhopt](#offline-optimization-bvhopt) tool, which goes even further.
* **Tree surgery.** `Compact`, `MergeLeafs( maxLeafPrims )`, `SplitLeafs` and `Depth` (which returns the depth of the tree).
* **Quality metrics.** `SAHCost`, and `EPOCost`: "End-Point Overlap" ([Aila et al., 2013](https://users.aalto.fi/~ailat1/publications/aila2013hpg_paper.pdf)), weighted by `W_EPO`.
* **Serialization.** `Save` and `Load` for `BVH`, `BVH4_CPU`, `BVH8_CPU`, `BVH4_GPU`, `BVH8_CWBVH`, `BVH4_AMD_HW` and `CWBVH8_AMD_HW`. These layouts, `BVH_GPU` and `MBVH` also have a static `Load( fileName, context )` that returns a ready-to-use BVH.

# Offline optimization: bvhopt

Where quality matters more than build time (static geometry, a tree you build once and ship), `tools/bvhopt.cpp` spends as long as it takes.

```
bvhopt <file.bvh> [options]                    optimize a binary BVH saved with its geometry
bvhopt <mesh.bin> --target <list> [options]    build optimized BVHs from a mesh
```

The first form writes `<file>_opt.bvh`. The second takes a mesh (a `uint32` triangle count, then three `float4` per triangle) and writes one BVH per target: `bvh`, `bvhgpu`, `bvh4cpu`, `bvh8cpu`, `bvh4gpu`, `bvh8cwbvh`, `bvh4amdhw`, `cwbvh8amdhw`, or `all`; each loads with its layout's static `Load`. It builds a BVH and then optimizes it iteratively. Optimization rounds combine reinsertion, exact treelet restructuring, subtree rebuilds and reference unsplitting, followed by exact leaf formation for small subtrees.

`-profile fast|hq|extreme` sets how hard to look; `-metric sah|epo|raycost` sets what to minimize.

# Tools

Stand-alone utilities in `tools/`, each a single source file with build instructions at the top. Some of them:

| tool                 | purpose                                                                                                                                                                 |
|:-------------------- |:----------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `bvhopt.cpp`         | Offline BVH optimizer, see above.                                                                                                                                       |
| `tinybvh_custom.cpp` | Generates a single header with only the layouts, features and ISAs you need, optionally without templates. Also available [online](https://jbikker.github.io/tinybvh/). |
| `obj2bin.cpp`        | Converts a Wavefront `.obj` object to `.bin`, with a colour estimated from the materials in `w`.                                                                        |

# C API

`tiny_bvh_c.h` is a plain C99 interface implemented by `tiny_bvh_c.cpp`, which contains TinyBVH and builds as a static or shared library. Each BVH is an opaque handle created for one layout. Functions return a `tbvh_result`, fatal errors inside TinyBVH come back as error codes rather than ending the process, and rays, hits and instances are binary-compatible with the C++ types.

```c
tbvh_bvh* bvh;
tbvh_create( TBVH_LAYOUT_BVH4_CPU, NULL, &bvh );
tbvh_geometry geo = { vertices, vertexCount, 0 /* stride: 16 */, NULL, 0 /* all triangles */ };
tbvh_build( bvh, &geo, TBVH_QUALITY_DEFAULT );
tbvh_ray ray;
tbvh_ray_init( &ray, 0, 0, 0, 0, 0, 1, 1e30f );
if (tbvh_intersect( bvh, &ray ) >= 0 && ray.hit.t < 1e30f) { /* ray.hit.prim, ray.hit.u, ray.hit.v */ }
tbvh_destroy( bvh );
```

Opacity micromaps are not exposed in the C API yet.

# Memory and threading

Each layout owns its buffers, so the classes are move-only; `ReferenceFrom`, `ReleaseOwnership` and `DropReference` share buffers explicitly. Allocation and build parallelism go through `BVHContext`: `malloc`, `free`, `spawn`, `barrier` and `parallel_for` hooks, plus `userdata`. By default they use a built-in `std::thread` pool, created on the first threaded build and released at exit or by `tinybvh_shutdown_builtin_pool`. Define `TINYBVH_NO_BUILTIN_POOL` to bring your own pool (thanks [Wenzel Jakob](https://github.com/wjakob)), or `NO_THREADED_BUILDS` to drop threading; TinyBVH then compiles as C++14.

Fatal errors, including failed allocations, go through `tinybvh_fatal_error`, which never returns; install your own handler with `tinybvh_set_fatal_error_handler`.

# Configuration

Define any of these before including `tiny_bvh.h` to configure the library:

| define                            | effect                                                                                             |
|:--------------------------------- |:-------------------------------------------------------------------------------------------------- |
| `TINYBVH_IMPLEMENTATION`          | emit the implementation in this translation unit                                                   |
| `BVHBINS`, `HQBVHBINS`            | bins for regular / SBVH construction (default 8; SBVH at most `MAXHQBINS`)                         |
| `C_INT`, `C_TRAV`                 | default SAH cost of a primitive intersection / traversal step                                      |
| `INST_IDX_BITS`                   | bits for the instance index; 32 stores it in a separate field                                      |
| `TINYBVH_STACK_SIZE`              | CPU traversal stack size (default 128)                                                             |
| `WATERTIGHT_TRITEST`              | watertight ray/triangle intersection                                                               |
| `NORMALIZE_RAY_DIR`               | normalize ray direction in the `Ray` constructor                                                   |
| `TINYBVH_USE_CUSTOM_VECTOR_TYPES` | 'Bring Your Own Vector Types' (thanks [Tijmen Verhoef](https://github.com/nemjit001))              |
| `TINYBVH_ALIGNED_ALLOC` / `_FREE` | user-defined aligned allocation; define both (by [Thierry Cantenot](https://github.com/tcantenot)) |

Additional `#define`s are available; see the top of `tiny_bvh.h`.

The switches below leave features out, which mostly shortens the compile of the translation unit with `TINYBVH_IMPLEMENTATION`. Define them the same way in every translation unit. With all features on, compiling TinyBVH takes 8.5 s with MSVC on a Ryzen AI 9 HX 370 (clang: 14.6 s, GCC: 25.8 s). The table shows how much of that can be saved.

| define                        | leaves out                                                                                    | MSVC | clang | GCC |
|:----------------------------- |:--------------------------------------------------------------------------------------------- | ---- | ----- | --- |
| `NO_DOUBLE_PRECISION_SUPPORT` | `BVH_Double`, `BVH4_Double` and the other `<double, uint64_t>` layouts                        | 43%  | 32%   | 32% |
| `NO_THREADED_BUILDS`          | threaded builds and the built-in pool; TinyBVH then compiles as C++14                         | 21%  | 9%    | 8%  |
| `TINYBVH_NO_SIMD`             | the SSE, AVX and NEON kernels; the wide layouts use their scalar fallback                     | 17%  | 18%   | 13% |
| `TINYBVH_NO_BUILTIN_POOL`     | the built-in `std::thread` pool; builds are threaded only through your own `BVHContext` hooks | 13%  | 4%    | 4%  |
| `TINYBVH_NO_GPU`              | the GPU layouts and the layouts for ray tracing hardware (`tiny_bvh_gpu.h`)                   | 8%   | 7%    | 8%  |
| `NO_HAIR_SUPPORT`             | `BVH_Hair` (`tiny_bvh_experimental.h`)                                                        | 5%   | 2%    | 2%  |
| `NO_VOXEL_SUPPORT`            | `VoxelSet`                                                                                    | 2%   | 1%    | 1%  |
| `NO_INDEXED_GEOMETRY`         | builds from indexed vertices                                                                  | 1%   | 1%    | 1%  |
| `NO_CUSTOM_GEOMETRY`          | custom primitives (the callback interface)                                                    | <1%  | 1%    | <1% |
| all of the above              |                                                                                               | 79%  | 64%   | 62% |

# Examples

A Visual Studio solution and a CMake file are included, but most examples are a single source file:

```
g++ -std=c++17 -I. examples_new/minimal_tinybvh.cpp -o minimal_tinybvh
g++ -mwindows -O3 -std=c++17 examples_new/minimal_render.cpp -I. -o minimal_render       # CPU ray tracing renderer
g++ -mwindows -O3 -mavx2 -mfma -std=c++17 examples_new/demo_crown.cpp -I. -o demo_crown   # path tracer: a crown on a cloth with 500,000 hairs
g++ -mwindows -O3 -mavx2 -mfma -std=c++17 examples_new/demo_instancing_cpu.cpp -I. -o demo_instancing_cpu   # instancing: two flocks of spaceships near the Moon; needs 1.7 GB of memory, 2.7 GB while it starts
g++ -mwindows -O3 -mavx2 -mfma -std=c++17 examples_new/demo_instancing_gpu.cpp -I. -Iexternal/OpenCL/inc -o demo_instancing_gpu external/OpenCL/lib/OpenCL.lib   # the same on the GPU, with OpenCL
g++ -mwindows -O3 -mavx2 -mfma -std=c++17 examples_new/demo_landscape_gpu.cpp -I. -Iexternal/OpenCL/inc -o demo_landscape_gpu external/OpenCL/lib/OpenCL.lib -lopengl32 -lz   # a meadow with 30,000 plants, on the GPU; needs 5 GB on the GPU, zlib, and a download
```

The top of each demo lists the makers and licenses of its models, and where to download them if they are not included.

On macOS, use `c++ --std=c++17 -framework Cocoa` for the windowed examples and `-framework OpenCL` for the OpenCL examples. The benchmark tool, which times and validates all builders and traversal kernels, builds with [build.bat](https://github.com/jbikker/tinybvh/tree/main/build.bat) / [build.sh](https://github.com/jbikker/tinybvh/tree/main/build.sh).

The [examples_old folder](https://github.com/jbikker/tinybvh/tree/main/examples_old) has older demos, among them OpenCL path tracers (`tiny_bvh_gpu.cpp`, and `tiny_bvh_gpu2.cpp` with TLAS/BLAS traversal; not for Mesa's rusticl) and a DOBB-BVH viewer (`tiny_bvh_dobb_test.cpp`). The `external` folder holds DXR and Vulkan benchmarks against TinyBVH; the Vulkan one also has OpenCL backends for the AMD hardware layouts.

# GPU and platforms

GPU traversal examples are provided for OpenCL, OpenGL compute, DirectX12 and Vulkan. `kernels/traverse_cwbvh.slang` is a [Slang](https://shader-slang.org) port of CWBVH traversal (by [Daniel Johansson](https://github.com/djohansson)), which compiles to SPIR-V, Metal, HLSL and the other Slang targets.

For OpenCL, `tiny_ocl.h` is a single-header helper that selects a device, loads and compiles kernels (with include expansion, user defines and vendor/architecture `#define`s) and manages host/device buffers, including device-only ones. It does not link the OpenCL library itself, so your project must: on Windows, add `OpenCL.lib` from `external/OpenCL/lib` to the linker input, as the Visual Studio projects in this repository do; on Linux, link with `-lOpenCL`. `tiny_bvh.h` itself stays dependency-free.

<p align="center">
<img src="images/crown.png" alt="Imperial Crown of Austria" width="100%"></img>
<i><sub>Imperial Crown of Austria, modelled by Martin Lubich. Hair, spheres and triangles, rendered on the CPU.</sub></i>
</p><br>

TinyBVH builds with any C++17 compiler (C++14 without threading), including g++, clang, Visual Studio and Emscripten / WASM. Without AVX2 or NEON, every layout still builds and traverses on scalar code. Specifically supported:

* **x86-64 Windows/Linux:** optimized SSE / AVX / AVX2 build and traversal kernels.
* **WebAssembly (Emscripten):** WebAssembly SIMD is 128-bit, but Emscripten accepts AVX and AVX2 intrinsics and splits each 256-bit operation into two 128-bit ones. Compile with `-msimd128 -mavx` for the SIMD builder (`BuildSIMD`), or `-msimd128 -mavx2 -mfma` for the AVX2 kernels as well. Without `-mavx`, `Build` uses the scalar binned builder.
* **ARM NEON**, including Android and Apple: NEON builder (by [wuyakuma](https://github.com/wuyakuma)) and traversal kernels, aligned allocation on Android, and dedicated Apple paths.
* **AMD RDNA3 / RDNA4:** `BVH4_AMD_HW` and `CWBVH8_AMD_HW` are traversed from OpenCL using AMD's BVH intersection intrinsics.

# TinyBVH in the Wild

A list of projects using TinyBVH:

* Remedy's [Northlight](https://www.remedygames.com/northlight) engine uses TinyBVH in their editor and for baking per-micro-vertex displacements.
* Valve's [Source 2](https://raw.githubusercontent.com/SteamDatabase/GameTracking-CS2/master/game/thirdpartylegalnotices.txt) engine uses TinyBVH, for Counter-Strike 2, Dota 2 and Deadlock.
* [EA SEED's Gigi](https://github.com/electronicarts/gigi/releases/tag/v1.0.0): uses TinyBVH for WebGPU ray tracing, "..as fast as when using the DXR api in DX12". Try the [demo](https://electronicarts.github.io/gigi/Demos/tinybvh/index.html).
* SideFX [Houdini](https://www.sidefx.com/docs/houdini/licenses) uses TinyBVH.
* [MuTracer](https://github.com/pissang/mutracer) by Yi Shen uses TinyBVH for real-time WebGPU path tracing in the browser.
* [wave_tracer](https://github.com/ssteinberg/wave_tracer) by Shlomi Steinberg uses TinyBVH to trace path segments.
* [TrenchBroomBFG](https://github.com/RobertBeckebans/TrenchBroomBFG), by Robert Beckebans. "TinyBVH allows to load bigger glTF 2 maps almost instantly instead of minutes".
* Jon Baker's [Icarus](https://jbaker.graphics/writings/icarusPLY.html) Point Cloud visualizer uses TinyBVH to represent geometry.
* The [Wonderland Engine](https://wonderlandengine.com/) for web-based 3D uses TinyBVH for WebGL ray tracing.
* [unity-tinybvh](https://github.com/andr3wmac/unity-tinybvh): an example implementation of TinyBVH in Unity and a foundation for compute-based ray tracing, by Andrew MacIntyre.

Created or know about other projects? [Let me know](mailto:bikker.j@protonmail.com)!

**Bindings and wrappers:**

* **C**: [`tiny_bvh_c.h`](#c-api), in this repository.
* **Rust**: [tinybvh-rs](https://docs.rs/tinybvh-rs/latest/tinybvh_rs), by David Peicho.
* **Python**: [pytinybvh](https://github.com/FlorentLM/pytinybvh), by Florent Le Moël.
* **.NET**: [TinyBVHNet](https://github.com/andersforsgren/TinyBVHNet), by Anders Forsgren, targeting `net48` and `net10.0`. Get it via [NuGet](https://www.nuget.org/packages/TinyBVHNet).

# Contribute

TinyBVH received features and bug fixes from [40 contributors](https://github.com/jbikker/tinybvh/graphs/contributors?all=1) so far. Thanks! Feel free to submit PRs; **please do so in the [development branch](https://github.com/jbikker/tinybvh/tree/dev)** for a good workflow.

# Contact

Questions, remarks? Contact me at bikker.j@protonmail.com or bikker.j@gmail.com or Bluesky: [@jbikker.bsky.social](https://bsky.app/profile/jbikker.bsky.social).

# License

This library is made available under the MIT license, which starts as follows: "Permission is hereby granted, free of charge, .. , to deal in the Software **without restriction**". Enjoy. If you are using this work in your research, please cite TinyBVH: details are available in BibTeX and APA format, see the 'About' section for this repo on GitHub.

# Acknowledgement

The development of this library is supported by an AMD hardware grant.

# AI-use Statement

Since version 1.9.0, the development of TinyBVH involves the use of AI tools. Feel free to contact me for more information on this topic.

<br><br>

![Student work: Tamara Heeffer](images/tamara.jpg)

<p align="center"><i>Image credit: Tamara Heeffer, IGAD / Breda University</i> </p>

<br><br>

![Student work: Hesam Ghadimi](images/hesam.jpg)

<p align="center"><i>Image credit: Hesam Ghadimi, IGAD / Breda University</i> </p>
