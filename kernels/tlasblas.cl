// tlasblas.cl: batched ray queries for a TLAS over BVH_GPU and CWBVH BLASses; see tlas.cl for the kernels and their
// arguments. Other layouts: set their switch to 1 (tinybvh.cl lists them), and switch off what the scene does not use:
// each one costs code size and, with more than one, a branch per TLAS leaf.

#define TINYBVH_TLAS 1
#ifndef BLAS_AILALAINE
#define BLAS_AILALAINE 1
#endif
#ifndef BLAS_CWBVH
#define BLAS_CWBVH 1
#endif
#include "tinybvh.cl"
