// tinybvh.cl: the access point to the OpenCL traversal code of TinyBVH. Load this file, or include it in your own, and
// pick the BVH layouts with the BLAS_* switches below: with -D<NAME>=1, or a #define before the #include.
//
// Without a TLAS, each layout brings its batch kernels (batch_*, at the end of its file) and its functions for
// one ray, for your own kernels:
//   #define BLAS_CWBVH 1
//   #include "tinybvh.cl"
// With TINYBVH_TLAS 1 the layouts are the BLASses of a TLAS: tlas.cl has the kernels, and the layouts' own are left out.
// TINYBVH_FUNCTIONS_ONLY leaves out all batch kernels.
//
// The files need each other: keep them in one folder, and pass that with -I unless you use tiny_ocl.h.
// NVIDIA: without a TLAS, the CWBVH kernels take an image view of the node buffer (CWBVH_TEX in traverse_cwbvh.cl). They
// are faster with -cl-nv-maxrregcount=56; with tiny_ocl.h: "#define TINYOCL_NV_MAXRREGCOUNT 56" in your defines. That holds
// for the whole program, so it is not set here: other layouts need more registers.

#ifndef TINYBVH_CL
#define TINYBVH_CL

#ifndef BLAS_AILALAINE
#define BLAS_AILALAINE 0 // BVH_GPU
#endif
#ifndef BLAS_BVH4
#define BLAS_BVH4 0 // BVH4_GPU
#endif
#ifndef BLAS_CWBVH
#define BLAS_CWBVH 0 // BVH8_CWBVH
#endif
#ifndef BLAS_DOBB
#define BLAS_DOBB 0 // BVH_DOBB
#endif
#ifndef BLAS_AMD_HW_BVH4
#define BLAS_AMD_HW_BVH4 0 // BVH4_AMD_HW; needs RDNA3 or RDNA4
#endif
#ifndef BLAS_AMD_HW_CWBVH8
#define BLAS_AMD_HW_CWBVH8 0 // CWBVH8_AMD_HW; needs RDNA4
#endif
#ifndef BLAS_VOXELSET
#define BLAS_VOXELSET 0 // VoxelSet
#endif
#ifndef BLAS_HAIR
#define BLAS_HAIR 0 // BVH_Hair
#endif
#ifndef BLAS_DISPLACED
#define BLAS_DISPLACED 0 // BVH_Displaced; also needs its GPUOptions()
#endif
#ifndef TINYBVH_TLAS
#define TINYBVH_TLAS 0 // 1: the layouts are the BLASses of a TLAS
#endif

#if !(BLAS_AILALAINE || BLAS_BVH4 || BLAS_CWBVH || BLAS_DOBB || \
	BLAS_AMD_HW_BVH4 || BLAS_AMD_HW_CWBVH8 || BLAS_VOXELSET || BLAS_HAIR || BLAS_DISPLACED)
#error "tinybvh.cl: pick at least one BVH layout, e.g. with -DBLAS_CWBVH=1"
#endif
#if TINYBVH_TLAS && (BLAS_BVH4 || BLAS_DOBB)
#error "tinybvh.cl: BLAS_BVH4 and BLAS_DOBB do not work in a TLAS"
#endif

#include "common.cl"
#if BLAS_AILALAINE
#include "traverse_bvh2.cl"
#endif
#if BLAS_BVH4
#include "traverse_bvh4.cl"
#endif
#if BLAS_CWBVH
#include "traverse_cwbvh.cl"
#endif
#if BLAS_DOBB
#include "traverse_dobb.cl"
#endif
#if BLAS_AMD_HW_BVH4
#include "traverse_amd_hw_bvh4.cl"
#endif
#if BLAS_AMD_HW_CWBVH8
#include "traverse_amd_hw_bvh8.cl"
#endif
#if BLAS_VOXELSET
#include "traverse_voxelset.cl"
#endif
#if BLAS_HAIR
#include "traverse_hair.cl"
#endif
#if BLAS_DISPLACED
#include "traverse_displaced.cl"
#endif
#if TINYBVH_TLAS
#include "tlas.cl"
#endif

#endif // TINYBVH_CL
