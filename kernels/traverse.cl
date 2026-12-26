// traverse.cl: the batch kernels of the BVH layouts for any GPU, without a TLAS; see tinybvh.cl.
//
// The _packed kernels take 32-byte rays (O.xyz, tmax; D.xyz, unused) and write 16-byte hits (t, u, v, prim), or
// one occlusion word (1: occluded) for _packed_any, to a separate array. Faster than the Ray variants: a 16-byte
// write into each 64-byte Ray can cost more than a coherent trace.

// #define CWBVH_COMPRESSED_TRIS // sync with tiny_bvh.h

// Register cap on NVIDIA (applied by tiny_ocl): the CWBVH box decode is faster at 56.
#define TINYOCL_NV_MAXRREGCOUNT 56

#ifndef BLAS_AILALAINE
#define BLAS_AILALAINE 1
#endif
#ifndef BLAS_BVH4
#define BLAS_BVH4 1
#endif
#ifndef BLAS_CWBVH
#define BLAS_CWBVH 1
#endif
#ifndef BLAS_DOBB
#define BLAS_DOBB 1
#endif
#include "tinybvh.cl"
