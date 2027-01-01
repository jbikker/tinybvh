// common.cl: what the traversal files share: vendor settings, the ray and node structs, safe_rcp, the stack size.
// Each traversal file includes it. A program with its own Ray and BVHNode structs defines TINYBVH_COMMON_CL first.

#ifndef TINYBVH_COMMON_CL
#define TINYBVH_COMMON_CL

// BVH traversal stack size, for the TLAS and for the 2-wide and 4-wide BVHs. On AMD, a value above 16 also enables the
// local-memory stack of traverse_bvh2.cl.
#ifndef STACK_SIZE
#define STACK_SIZE 32
#endif

// Low-level optimizations for specific platforms.
#ifdef ISINTEL // Iris Xe, Arc, ..
// #define USE_VLOAD_VSTORE
#define SIMD_AABBTEST
#elif defined ISNVIDIA // 2080, 3080, 4080, ..
#define USE_VLOAD_VSTORE
// #define SIMD_AABBTEST
#elif defined ISAMD
#define USE_VLOAD_VSTORE
// #define SIMD_AABBTEST
#else // unknown GPU
// #define USE_VLOAD_VSTORE
#define SIMD_AABBTEST
#endif

#ifndef TINYBVH_SAFE_RCP
#define TINYBVH_SAFE_RCP
// 1 / x, or +/-2^100 for a (near) zero x, as tinybvh_safercp on the host.
inline float safe_rcp( const float x ) { return fabs( x ) >= 0x1p-100f ? 1.0f / x : copysign( 0x1p100f, x ); }
inline float3 safe_rcp3( const float3 d ) { return (float3)( safe_rcp( d.x ), safe_rcp( d.y ), safe_rcp( d.z ) ); }
#endif

#ifndef OCCLUDED_T
#define OCCLUDED_T uint // the packed any-hit output; tiny_bvh_ocl.h compiles these kernels with uchar
#endif

struct BVHNode
{
	// 2-wide node in the layout of Aila and Laine: BVH_GPU, and the TLAS.
	float4 lmin; // unsigned left in w
	float4 lmax; // unsigned right in w
	float4 rmin; // unsigned triCount in w
	float4 rmax; // unsigned firstTri in w
};

// Rays are 16-byte values to encourage the compilers to fetch 16 bytes at a time: 12 (so, 8 + 4) will be slower.
#if TINYBVH_TLAS
struct Ray // 48 bytes
{
	float4 O; // w: ray mask, as uint bits.
	float4 D; // w: unused.
	float4 hit; // x: tmax in, t out. y, z: barycentrics. w: prim + inst.
};
#else
struct Ray // 64 bytes
{
	float4 O, D, rD;
	float4 hit;
};
#endif

#if TINYBVH_TLAS

// The records of a TLAS. These must match the host structs byte for byte; the host asserts this.
// BLAS layout identifiers, stored in BLASDesc::blasType; keep in sync with the host. 7 and up are free.
#define BLASTYPE_AILALAINE		0
#define BLASTYPE_CWBVH			1
#define BLASTYPE_AMD_HW_BVH4	2
#define BLASTYPE_AMD_HW_CWBVH8	3
#define BLASTYPE_VOXELSET		4
#define BLASTYPE_HAIR			5
#define BLASTYPE_DISPLACED		6

// hit.w in a TLAS: the primitive index in the low bits, the instance index in the high bits. Pass the INST_IDX_BITS the
// host was built with: INST_IDX_SHFT == 32 - INST_IDX_BITS.
#ifndef INST_IDX_SHFT
#define INST_IDX_SHFT 24
#endif
#define PRIM_IDX_MASK ((1u << INST_IDX_SHFT) - 1u)

struct Instance
{
	// GPU instance record, 64 bytes. The host writes one per TLAS leaf slot, in
	// leaf order (record k is instance tlas.bvh.primIdx[k]), from
	// tinybvh::BLASInstance: rows 0-2 of its invTransform divided by element 15
	// (the fourth row must be 0, 0, 0, w), the BLAS index, the mask and the
	// instance index reported in hit.w. The last word is free for the host; with
	// TINYBVH_FILTER it is the hook's 'ray' argument.
	float4 inv0, inv1, inv2; // rows 0-2 of BLASInstance::invTransform
	uint blasIdx, mask, instIdx, dummy;
};

struct BLASDesc
{
	// One BLAS inside the pools for its layout. Offsets are in 16-byte blocks from the start of the pool.
	uint blasType; // one of BLASTYPE_*
	uint nodeOffset; // first node block in the node pool for this layout
	uint primOffset; // first primitive block in the primitive pool, if any
	uint dummy[5]; // more offsets, per layout (see its file)
};

#endif // TINYBVH_TLAS

#endif // TINYBVH_COMMON_CL

#ifndef TINYBVH_FAST_RCP
#define TINYBVH_FAST_RCP
// 1 / x for a triangle test or a direction. On NVIDIA the approximate instruction (error at most 1 ulp); it takes
// denormals for zero. native_recip compiles to a slower division there.
#ifdef ISNVIDIA
inline float fast_rcp( const float x ) { float r; asm( "rcp.approx.ftz.f32 %0, %1;" : "=f"(r) : "f"(x) ); return r; }
inline float3 fast_rcp3( const float3 d ) { return (float3)( fast_rcp( d.x ), fast_rcp( d.y ), fast_rcp( d.z ) ); }
#else
#define fast_rcp native_recip
#define fast_rcp3 native_recip
#endif
#endif
