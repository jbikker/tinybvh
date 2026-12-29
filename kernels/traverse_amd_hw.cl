// traverse_amd_hw.cl: the batch kernels of the BVH layouts for AMD's ray tracing hardware, without a TLAS; see tinybvh.cl.
// Does not check for compiler compatibility.

#if defined( ISAMD ) && ( defined( ISRDNA3 ) || defined( ISRDNA35 ) || defined( ISRDNA4 ) )
#ifndef BLAS_AMD_HW_BVH4
#define BLAS_AMD_HW_BVH4 1
#endif
#if defined( ISRDNA4 )
#ifndef BLAS_AMD_HW_CWBVH8
#define BLAS_AMD_HW_CWBVH8 1
#endif
#endif
#include "tinybvh.cl"
#else
#error "TinyBVH AMD hardware ray tracing requires RDNA3/RDNA4 and compiler support for AMD BVH intrinsics."
#endif
