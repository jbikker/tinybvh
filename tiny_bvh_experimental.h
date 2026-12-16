// tiny_bvh_experimental.h: the experimental layouts of TinyBVH, BVH_Motion (motion blur), BVH_Hair (curves)
// and BVH_Displaced (displaced triangle meshes). Their interfaces, internal layouts and file formats may change
// between versions. Do not include this file directly: tiny_bvh.h includes it. NO_HAIR_SUPPORT and
// NO_DISPLACEMENT_SUPPORT leave hair and displacement out.
// It also holds the H-PLOC builder, BVH::BuildHPLOC.
// It also holds BVH_DOBB, the 8-wide BVH with oriented child boxes.

#ifndef TINY_BVH_H_
#error "Include tiny_bvh.h instead of tiny_bvh_experimental.h."
#endif

#ifndef TINY_BVH_EXPERIMENTAL_H_
#define TINY_BVH_EXPERIMENTAL_H_

#ifdef _MSC_VER
#pragma warning ( push )
#pragma warning ( disable: 4201 /* nameless struct / union */ )
#pragma warning ( disable: 4324 /* structure padding */ )
#pragma warning ( disable: 4459 /* a name here hides a global of the including file */ )
#pragma warning ( disable: 4723 /* potential divide by 0: tinybvh_safercp tests first */ )
#endif

namespace tinybvh {

namespace impl {

// BVH_Motion: the basic BVH layout with motion blur.
TEMPLATED class BVH_Motion : public BVHBase<Float, Index>
{
public:
	using Base = BVHBase<Float, Index>;
	using typename Base::Vec3;
	using typename Base::Vertex;
	using typename Base::Slice;
	using typename Base::Ray;
	using typename Base::BinBox;
	using Base::settings;
	using Base::c_trav;
	using Base::c_int;
	using Base::context;
	using Base::layout;
	using Base::allocatedNodes;
	using Base::usedNodes;
	using Base::triCount;
	using Base::idxCount;
	using Base::aabbMin;
	using Base::aabbMax;
	using Base::opmap;
	using Base::opmapN;
protected:
	using Base::refittable;
	using Base::hasHoles;
	using Base::orderedNodes;
	using Base::bvhOverIndices;
	using Base::AlignedAlloc;
	using Base::AlignedFree;
	using Base::IntersectTri;
	using Base::TriOccludes;
	using Base::SA;
	using Base::UseThreads;
	using Base::PoolAvailable;
	using Base::ParallelFor;
	using Base::TaskCount;
	using Base::SliceStart;
public:
	struct BVHNode
	{
		// 64-byte node (128 in double precision): the bounds at t = 0 and at t = 1. With node 1
		// unused, as in BVH, the two children of a node occupy two adjacent cache lines.
		Vec3 aabbMin0; Index leftFirst;	// bounds at t = 0
		Vec3 aabbMax0; Index triCount;
		Vec3 aabbMin1; Float tStart;	// bounds at t = 1. tStart and tEnd: the time range of the
		Vec3 aabbMax1; Float tEnd;		// node, reserved for temporal splits; [0, 1] for now.
		bool isLeaf() const { return triCount > 0; }
	};
	BVH_Motion( BVHContext ctx = {} ) { layout = LAYOUT_BVH_MOTION; context = ctx; }
	BVH_Motion( const BVH_Motion& ) = delete; // owns its allocations, so it cannot be copied
	BVH_Motion( BVH_Motion&& ) noexcept;
	BVH_Motion& operator=( BVH_Motion&& other ) noexcept { return tinybvh_move_assign( *this, other ); }
	~BVH_Motion();
	// Build over triangles at t = 0 (vertices0) and t = 1 (vertices1): three vertices per triangle,
	// or indexed, in which case both keys share the indices. The vertex data is not copied.
	void Build( const Vertex* vertices0, const Vertex* vertices1, const Index primCount );
	void Build( const Slice& vertices0, const Slice& vertices1 );
	void Build( const Vertex* vertices0, const Vertex* vertices1, const Index* indices, const Index primCount );
	void Build( const Slice& vertices0, const Slice& vertices1, const Index* indices, const Index primCount );
	// Refit to new vertex positions in the same buffers: both boxes of every node are recomputed.
	void Refit();
	int32_t Intersect( Ray& ray ) const;
	bool IsOccluded( const Ray& ray ) const;
	// Intersect / IsOccluded for every ray of an array, over the BVHContext's parallel_for; maxThreads 0: all threads.
	void IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads = 0 ) const;
	void IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads = 0 ) const;
	// SAH cost for rays whose times are spread uniformly over the shutter interval.
	Float SAHCost( const Index nodeIdx = 0 ) const;
	// BVH data
	BVHNode* bvhNode = 0;			// motion nodes; root in node 0, node 1 unused.
	Index* primIdx = 0;				// primitive indices, contiguous per leaf.
	Slice verts0 = {}, verts1 = {};	// the vertices at t = 0 and at t = 1.
	Index* vertIdx = 0;				// vertex indices, shared by both keys; 0 if not indexed.
private:
	// Construction: the boxes at t = 0 and t = 1 as BinBoxes, so merging is a max on every lane. Trivially
	// constructible, so a set of bins costs nothing to declare.
	struct MotionBox
	{
		BinBox b0, b1;
		static MotionBox Empty()
		{
			MotionBox b;
			b.b0.negMin = b.b0.bmax = b.b1.negMin = b.b1.bmax = Vec3( -bvh_far<Float> );
			b.b0.pad0 = b.b0.pad1 = b.b1.pad0 = b.b1.pad1 = 0;
			return b;
		}
		void Grow( const MotionBox& o ) { Merge( *this, o ); }
		// a primitive's bmin0 + bmax0 + bmin1 + bmax1, kept in the padding so that binning and partitioning see
		// the same value, also under -ffast-math; meaningless in merged boxes.
		Vec3 Centroid4() const { return Vec3( b0.pad0, b0.pad1, b1.pad0 ); }
	};
	static void Merge( MotionBox& b, const MotionBox& o );
	static void SetBox( BVHNode& n, const MotionBox& b ) { n.aabbMin0 = -b.b0.negMin, n.aabbMax0 = b.b0.bmax, n.aabbMin1 = -b.b1.negMin, n.aabbMax1 = b.b1.bmax; }
	PER_OCTANT int32_t IntersectOctant( Ray& ray ) const;
	PER_OCTANT bool IsOccludedOctant( const Ray& ray ) const;
	static void BinPrims( const MotionBox* prims, const Index count, const Vec3& binMin, const Vec3& scale, MotionBox* bin, Index* binCount );
	static Index PartitionPrims( MotionBox* prims, Index* idx, const Index count, const uint32_t axis, const Float binMin, const Float scale,
		const int32_t pos, MotionBox& left, MotionBox& right );
	static Float MotionSA( const Vec3& bmin0, const Vec3& bmax0, const Vec3& bmin1, const Vec3& bmax1 );
	static Float MotionSA( const MotionBox& b );
	void FinishBounds();
	static Float MotionSA( const BVHNode& n ) { return MotionSA( n.aabbMin0, n.aabbMax0, n.aabbMin1, n.aabbMax1 ); }
	TINYBVH_FORCEINLINE void TriVerts( const Index prim, const Float t0, const Float t1, Vec3& v0, Vec3& v1, Vec3& v2 ) const;
	// construction of a subtree, on the calling thread or as a task in the pool.
	struct SubtreeArgs { BVH_Motion* bvh; Index node; uint32_t depth; };
	void BuildSubtree( Index nodeIdx, uint32_t depth );
	static void BuildSubtreeTask( void* payload ) { const SubtreeArgs* a = (const SubtreeArgs*)payload; a->bvh->BuildSubtree( a->node, a->depth ); }
	Index AllocNodePair();
	MotionBox* buildPrims = 0;		// the primitives during Build, partitioned along with primIdx; kept for the next Build.
	Index buildNodePtr = 0;			// during Build: the first unused node.
	bool threadedBuild = false;
#ifdef ENABLE_THREADED_BUILDS
	std::atomic<Index>* atomicNodePtr = 0; // during a threaded Build: the first unused node.
#endif
	Index allocatedPrims = 0;		// capacity of primIdx.
	Index allocatedBuildPrims = 0;	// capacity of buildPrims.
	BVH_Motion& operator=( const BVH_Motion& ) = default;
};

// DOBB-BVH: an 8-wide compressed BVH whose nodes store their child boxes in one of 104
// discrete rotated frames. Based on "DOBB-BVH", Kern et al., HPG 2025,
// https://arxiv.org/abs/2506.22849.
#define TINYBVH_DOBB_BUILTIN
#define DOBB_AXIS_COUNT 13			// proxy k-DOP axes; only |K| = 13 is implemented.
#define DOBB_SMALL_M 4				// rotation steps per axis and direction ('m' in the paper).
#define DOBB_ROTATION_COUNT (DOBB_AXIS_COUNT * DOBB_SMALL_M * 2) // 104 discrete rotations.
#define DOBB_MAX_ROTATION_VALUES 44	// distinct values over all rotation matrix entries.
#define DOBB_AABB_ROTATION 255		// rotation index of a node that is not rotated.
#define DOBB_STACK_SIZE 512			// stack size for conversion and traversal.
#define DOBB_PI 3.14159265358979f	// PI for DOBB, TODO: move to more generic place once multiple BVH require it.
#ifndef DOBB_ALPHA
#define DOBB_ALPHA 0.9f				// rotate a node if its oriented SA < alpha * AABB SA.
#endif
#ifndef DOBB_PAD
#define DOBB_PAD 4e-6f				// child boxes grow by this times the node's largest coordinate.
#endif

static_assert( DOBB_ROTATION_COUNT < DOBB_AABB_ROTATION, "rotation indices are uint8_t and 255 means 'no rotation'" );

// Per-node data that only exists during BVH_DOBB::ConvertFrom.
struct DOBBSidebandData
{
	float kDopNegExtents[DOBB_AXIS_COUNT];	// per proxy axis: min extent
	float kDopPosExtents[DOBB_AXIS_COUNT];	// per proxy axis: max extent
	uint8_t rotation;						// candidate rotation, propagated upwards.
	float AABBSASum;						// summed child AABB surface area; interior nodes only.
};

// Lookup tables for the discrete rotations: the rotations themselves, the reprojection
// of a k-DOP onto a rotated frame, and the best rotation per (axis, angle) cell.
class DOBB_LUT
{
public:
	// Proxy k-DOP axes: 3 coordinate axes, 6 edge diagonals, 4 cube-corner diagonals.
	static const bvhvec3 proxyKDopAxes[DOBB_AXIS_COUNT];

	static constexpr uint32_t AZIMUTH_BINS = 32, POLAR_BINS = 16, ANGLE_BINS = 16;
	struct Mat3f
	{
		float m[3][3];
		bvhvec3 Column( const uint32_t columnIdx ) const { return bvhvec3( m[0][columnIdx], m[1][columnIdx], m[2][columnIdx] ); }
	};
	struct Mat3i { uint8_t m[3][3]; };	// indices into rotationValueLUT.
	struct ReprojectionEntry
	{
		// the three proxy planes whose apex point bounds a k-DOP in one direction.
		uint8_t axisIdx[3];
		int8_t sign[3];
	};
	DOBB_LUT()
	{
		BuildRotationLUT();
		BuildReprojectionLUT();
		BuildAxisAzimuthLUT();
	}
	Mat3f GetRawEntry( const uint32_t rotIdx ) const;
	uint8_t GetRotationForBasis( const bvhvec3( &basis )[3] ) const;
	// LUT data
	float rotationValueLUT[DOBB_MAX_ROTATION_VALUES];
	Mat3i rotationLUT[DOBB_ROTATION_COUNT];
	ReprojectionEntry reprojectionLUT[DOBB_ROTATION_COUNT][6];
	uint8_t axisAzimuthLUT[AZIMUTH_BINS * POLAR_BINS * ANGLE_BINS];
private:
	static Mat3f RodriguesRotMat( const bvhvec3& axis, const float angle );
	static void BasisToAxisAngle( const bvhvec3( &basis )[3], bvhvec3& axis, float& angle );
	static uint32_t ToBin( const float fraction, const uint32_t binCount );
	static uint32_t AxisAngleToCell( const bvhvec3& axis, const float angle );
	static void FindQuadSphereTriangle( const bvhvec3& direction, ReprojectionEntry& entry );
	static void QuadSpherePointToProxyAxis( const bvhvec3& quadSpherePoint, uint8_t& axisIdx, int8_t& sign );
	float Similarity( const bvhvec3( &basis )[3], const uint32_t rotIdx ) const;
	uint8_t BruteForceBestRotation( const bvhvec3( &basis )[3] ) const;
	void BuildRotationLUT();
	void BuildReprojectionLUT();
	void BuildAxisAzimuthLUT();
};

TEMPLATED class BVH_DOBB : public BVHBase<Float, Index>
{
public:
	using Base = BVHBase<Float, Index>;
	using typename Base::Vec3;
	using typename Base::Vertex;
	using typename Base::Slice;
	using typename Base::Ray;
	using typename Base::BVH;
	using MBVH8 = MBVH<8, Float, Index>;
	using Base::settings;
	using Base::c_trav;
	using Base::c_int;
	using Base::context;
	using Base::layout;
	using Base::allocatedNodes;
	using Base::usedNodes;
	using Base::triCount;
	using Base::idxCount;
	using Base::aabbMin;
	using Base::aabbMax;
	using Base::refittable;
	using Base::hasHoles;
	using Base::opmap;
	using Base::opmapN;
protected:
	using Base::AlignedAlloc;
	using Base::AlignedFree;
	using Base::CopyBasePropertiesFrom;
	using Base::PassSettingsTo;
	using Base::IntersectTri;
	using Base::TriOccludes;
public:
	// the compressed nodes, the LUT and the k-DOP projections are single precision.
	static_assert( sizeof( Float ) == 4, "BVH_DOBB supports single precision only." );
	struct ALIGNED( 16 ) BVHNode
	{
		// 80-byte compressed 8-wide node in the CWBVH layout (Ylitie et al., 2017). The top
		// byte of childBaseIndexRotation holds the rotation of the frame the child boxes
		// are stored in; DOBB_AABB_ROTATION means world space.
		bvhvec3 nodeMinPoint;				// block 0: origin of the quantization grid,
		uint8_t exponent[3];				//          per axis: step size is 2^(exponent - 127),
		uint8_t iMask;						//          bit set: slot holds an interior child.
		uint32_t childBaseIndexRotation;	// block 1: bits 0..23: first child node, 24..31: rotation,
		uint32_t triBaseIndex;				//          first entry of this node in dobbTris,
		uint8_t meta[8];					//          per slot: child type and offset.
		uint8_t qLo[3][8];					// block 2..4: quantized child bounds, per axis and slot.
		uint8_t qHi[3][8];
		static constexpr uint8_t EXPONENT_BIAS = 127;
		static constexpr uint32_t CHILD_INDEX_BITS = 24;
		static constexpr uint32_t CHILD_INDEX_MASK = (1u << CHILD_INDEX_BITS) - 1u;
		float StepSize( const uint32_t axisIdx ) const { return ldexpf( 1.0f, (int32_t)exponent[axisIdx] - EXPONENT_BIAS ); }
		uint32_t ChildBaseIndex() const { return childBaseIndexRotation & CHILD_INDEX_MASK; }
		uint8_t Rotation() const { return (uint8_t)(childBaseIndexRotation >> CHILD_INDEX_BITS); }
		void SetChildBaseIndexRotation( const uint32_t childBaseIndex, const uint8_t rotationIndex )
		{
			childBaseIndexRotation = (childBaseIndex & CHILD_INDEX_MASK) | ((uint32_t)rotationIndex << CHILD_INDEX_BITS);
		}
		uint8_t OccupiedMask() const
		{
			uint8_t occupied = 0;
			for (uint8_t slot = 0; slot < 8; slot++) occupied |= (uint8_t)((meta[slot] != 0) << slot);
			return occupied;
		}
		uint8_t LeafMask() const { return OccupiedMask() & ~iMask; }
	};
	static_assert( sizeof( BVHNode ) == 80, "BVH_DOBB::BVHNode must be 80 bytes." );
	struct StackEntry { uint32_t nodeIdx; float entryDistance; }; // for ordered traversal.
	// Build follows settings - spatial splits and presplitting are not supported for now.
	BVH_DOBB( BVHContext ctx = {} ) { layout = LAYOUT_DOBB; context = ctx; }
	BVH_DOBB( const BVH_DOBB& ) = delete; // owns its allocations, so it cannot be copied
	BVH_DOBB( BVH_DOBB&& ) noexcept;
	BVH_DOBB& operator=( BVH_DOBB&& other ) noexcept { return tinybvh_move_assign( *this, other ); }
	~BVH_DOBB();
	TINYBVH_BUILD_FORWARDERS
	void Build( const Slice& vertices, const Index* indices, const Index primCount );
	void Refit();
	bool Save( const char* fileName );
	bool Load( const char* fileName, const Index expectedTris );
	void ConvertFrom( const MBVH8& original ); // leaves may hold at most 3 triangles.
	int32_t Intersect( Ray& ray ) const;
	bool IsOccluded( const Ray& ray ) const;
	// Intersect / IsOccluded for every ray of an array, over the BVHContext's parallel_for; maxThreads 0: all threads.
	void IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads = 0 ) const;
	void IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads = 0 ) const;
	TINYBVH_FORCEINLINE void IntersectDOBBTri( Ray& ray, const uint32_t dobbTriIdx ) const;
	TINYBVH_FORCEINLINE bool IsOccludedDOBBTri( const Ray& ray, const uint32_t dobbTriIdx ) const;
	// the rotation tables, built on first use.
	static const DOBB_LUT& GetLUT() { static const DOBB_LUT lut; return lut; }
	static DOBB_LUT::Mat3f GetLUTEntry( const uint32_t idx ) { return GetLUT().GetRawEntry( idx ); }
	// BVH data
	BVHNode* dobbNode = 0;				// compressed nodes. Root is always in node 0.
	bvhvec4* dobbTris = 0;				// triangle data in leaf order (in CWBVH format): e2, e1, v0 (primIdx in v0.w)
	uint32_t usedTriBlocks = 0;			// 16-byte blocks actually used in dobbTris.
	uint32_t allocatedTriBlocks = 0;	// 16-byte blocks allocated for dobbTris.
	MBVH8 bvh8;							// BVH_DOBB is created from MBVH<8> and uses its data.
	bool ownBVH8 = true;				// false when ConvertFrom receives an external bvh8.
	// BVH_DOBB specific build settings
	bool forceInternalAABB = false;		// force nodes without leaf children to be unoriented AABBs
private:
	BVH_DOBB& operator=( const BVH_DOBB& ) = default;
	void Quadify();
	void CalcKDop( const Index nodeIdx, DOBBSidebandData* sideband ) const;
	void ChildBoxes( const typename MBVH8::MBVHNode& node, const DOBBSidebandData* sideband, const uint8_t rotationIdx, bvhvec3* childMinPoint, bvhvec3* childMaxPoint ) const;
	void QuantizeNode( BVHNode& node, const bvhvec3* childMinPoint, const bvhvec3* childMaxPoint, const uint32_t childCount ) const;
	void UpdateTriangleData( const Index* totalTriIndices, const uint32_t totalTriCount );
	static void CalcBasisVectorsFromTri( const bvhvec3* triVerts, bvhvec3& a0, bvhvec3& a1, bvhvec3& a2 );
	void LeafBasis( const typename MBVH8::MBVHNode& leaf, bvhvec3& a0, bvhvec3& a1, bvhvec3& a2 ) const;
};

} // namespace impl

using BVH_Motion = impl::BVH_Motion<float, uint32_t>;
using BVH_DOBB = impl::BVH_DOBB<float, uint32_t>;
using DOBB_LUT = impl::DOBB_LUT;
#ifdef DOUBLE_PRECISION_SUPPORT
using BVH_Motion_Double = impl::BVH_Motion<double, uint64_t>;
#endif
#ifdef BVH_USEAVX
template <> void impl::BVH_Motion<float, uint32_t>::BinPrims( const MotionBox* prims, const uint32_t count, const bvhvec3& binMin, const bvhvec3& scale,
	MotionBox* bin, uint32_t* binCount );
template <> uint32_t impl::BVH_Motion<float, uint32_t>::PartitionPrims( MotionBox* prims, uint32_t* idx, const uint32_t count, const uint32_t axis,
	const float binMin, const float scale, const int32_t pos, MotionBox& left, MotionBox& right );
template <> float impl::BVH_Motion<float, uint32_t>::MotionSA( const MotionBox& b );
template <> void impl::BVH_Motion<float, uint32_t>::Merge( MotionBox& b, const MotionBox& o );
#endif

#ifdef ENABLE_HAIR_SUPPORT

// Hair: cubic Bezier curves with a radius per control point, cut into pieces whose chord error stays below
// a fraction of the local radius, under 4-wide nodes. The interface speaks of curves and pieces; the leaf
// primitive (capsules now) and the buffer layouts may change between versions. Float only, like VoxelSet;
// usable as a BLAS in a single precision TLAS. triCount is the curve count, usedNodes the node count.
class BVH_Hair : public BVHBase
{
public:
	enum Storage : uint32_t { STORE_EXPLICIT = 0, STORE_COMPACT = 1 };
	enum Primitive : uint32_t { PRIM_CAPSULES = 0 }; // PRIM_CURVES later, same interface
	struct HairSettings
	{
		float chordTolerance = 0.25f;		// maximum chord error of a piece, relative to the local radius
		uint32_t maxLeafPieces = 2;			// 1..15: larger leaves are split; below it, SAH (c_int, c_trav) decides
		Storage storage = STORE_EXPLICIT;	// explicit: capsules plus the piece table; compact: the table (and the curves); tom-011: explicit
		Primitive primitive = PRIM_CAPSULES;
	} hairSettings;
	// GPU upload layouts (may change between versions). Node: 4-wide, 112 bytes, child boxes SoA, then the
	// references: 0 for an empty slot (box at 1e30), a node index, or a leaf: bit 31 set, pieces - 1 in
	// bits 27..30, the first piece in leaf order in bits 0..26.
	// Piece, 8 bytes: uint32 curve index, uint16 t0, uint16 t1, with t = q / 32768 (bisection cuts are
	// exact); the piece table, kept for both storage forms, and the whole of compact storage (8 B per piece,
	// plus the curves). Capsule, 32 bytes: explicit storage (40 B per piece with its record), end points
	// with the radius in w; a capsule and the piece record at the same index describe the same piece.
	// Leaf test (traversal): the nearest root with t > 1e-3 * r, r the radius at the root (self-hit rule).
	struct Node { float xmin[4], xmax[4], ymin[4], ymax[4], zmin[4], zmax[4]; uint32_t child[4]; };
	struct Piece { uint32_t curve; uint16_t t0, t1; };
	struct Capsule { bvhvec4 p0, p1; };
	static_assert( sizeof( Piece ) == 8 && sizeof( Capsule ) == 32 && sizeof( Node ) == 112, "BVH_Hair: buffer layout" );
	static float PieceT( const uint16_t q ) { return (float)q * (1.0f / 32768); }
	static constexpr uint32_t LEAF_BIT = 1u << 31, MAX_PIECES = 1u << 27; // MAX_PIECES: the leaf reference's 27 bits
	static constexpr uint32_t FORMAT = 1; // first word of a saved file's data; Load refuses other values
	BVH_Hair( BVHContext ctx = {} ) { layout = LAYOUT_HAIR; context = ctx; }
	~BVH_Hair();
	BVH_Hair( const BVH_Hair& ) = delete; // owns its allocations
	BVH_Hair& operator=( const BVH_Hair& ) = delete;
	BVH_Hair( BVH_Hair&& ) noexcept;
	BVH_Hair& operator=( BVH_Hair&& other ) noexcept { return tinybvh_move_assign( *this, other ); }
	// 4 Bezier control points per curve, radius in .w (the TBHR / pbrt layout). The curves are copied. A
	// curve with a non-finite value or a radius <= 0 at a control point gets no pieces. Pieces are limited
	// to MAX_PIECES, and to PRIM_IDX_MASK + 1 (hit.prim holds the piece).
	void Build( const bvhvec4* curves, const uint32_t curveCount );
	// After Load, hairSettings are the file's. Load copies the curves again; only their count is checked.
	bool Save( const char* fileName ) const;
	bool Load( const char* fileName, const bvhvec4* curves, const uint32_t curveCount );
	// The curve evaluation that every piece end point comes from (build, and compact traversal).
	static bvhvec4 CurvePoint( const bvhvec4* bezier, const float t );
	// curve index of a piece; mask the instance bits off hit.prim first (PRIM_IDX_MASK)
	uint32_t GetCurve( const uint32_t piece ) const { return pieceTable[piece].curve; }
	uint32_t PieceCount() const { return pieceCount; }
	uint32_t PieceBytes() const { return hairSettings.storage == STORE_EXPLICIT ? (uint32_t)sizeof( Capsule ) : (uint32_t)sizeof( Piece ); }
	// read-only access for a GPU upload
	const Node* GetNodes() const { return hairNode; }
	const void* GetPieces() const { return hairSettings.storage == STORE_EXPLICIT ? (const void*)capsule : (const void*)pieceTable; }
	const Piece* GetPieceTable() const { return pieceTable; } // in leaf order; both storage forms
	const bvhvec4* GetCurves() const { return curveData; }
	// Traversal. A hit sets hit.t, hit.u (the curve parameter), hit.v = 0 and hit.prim = the piece, through
	// Ray::SetHitPrim, so a TLAS adds the instance. A piece is hit at the nearest root of its capsule (the two
	// end spheres and their tangent cone) at a distance d > 1e-3 * r along the ray, r the radius at the root;
	// exit roots count, so a ray that starts inside a piece hits it where it leaves. The 1e-3 r rule does not
	// absorb the float error of a hit point: at a distance of about 20 that error exceeds 1e-3 r, so a ray
	// spawned exactly at a hit point is often inside its own capsule and finds its exit (3-7% of pixels in
	// tom-011, on the CPU and in both GPU kernels; 16% of random secondary rays in ruben-007). Callers must offset
	// secondary origins: the hit point plus GetNormal times 1e-2 r (r: CurvePoint( curve, hit.u ).w) removed every
	// self-hit in ruben-007's test, where 1e-3 r still left 2.4%. Both storage forms give bit-identical hits.
	// Returns the number of nodes visited.
	int32_t Intersect( Ray& ray ) const;
	bool IsOccluded( const Ray& ray ) const;
	// Intersect / IsOccluded for every ray of an array, over the BVHContext's parallel_for; maxThreads 0: all threads.
	void IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads = 0 ) const;
	void IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads = 0 ) const;
	TEMPLATED int32_t Intersect( impl::Ray<Float, Index>& ) const; // TLAS dispatch: single precision rays only
	TEMPLATED bool IsOccluded( const impl::Ray<Float, Index>& ) const;
	// The leaf test of traversal on one piece (for a brute-force reference); 1 if it found a nearer hit.
	int32_t IntersectPiece( Ray& ray, const uint32_t piece ) const;
	// Unit surface normal at the hit of 'ray' (after Intersect), turned to face the ray.
	bvhvec3 GetNormal( const Ray& ray ) const;
private:
	struct HairRay; // per-ray data of the leaf test
	void PieceEnds( const uint32_t piece, bvhvec4& a, bvhvec4& b ) const;
	bool PieceHit( const HairRay& r, const uint32_t piece, const float dmax, float& d, float& u ) const;
	template <bool ANY> int32_t Traverse( Ray& ray ) const;
	static float ChordError( const bvhvec4* bezier, const float ta, const float tb );
	template <class F> static uint32_t CutCurve( const bvhvec4* bezier, const float tolerance, const F& emit );
	void MakeCapsules();
	void Release();
	Node* hairNode = 0;
	Piece* pieceTable = 0;
	Capsule* capsule = 0;
	bvhvec4* curveData = 0;
	uint32_t pieceCount = 0;
};

#endif

#ifdef ENABLE_DISPLACEMENT_SUPPORT

// Subdivision surfaces (ruben-060; plan board/plans/subdivision.md): a polygon cage with creases, as a Catmull-Clark
// surface (quads, triangles, n-gons) or a Loop surface (triangles). Sharpness as DeRose, Kass and Truong (1998): an edge
// or corner of sharpness s follows the sharp rule for s refinement steps and the smooth rule after that, a fraction
// blends the two; SHARP is infinitely sharp. Boundary edges are infinitely sharp creases (smooth boundary curves, as
// Embree's default SMOOTH_BOUNDARY); an edge shared by more than two faces is treated as one too.
struct SubdivMesh
{
	enum Scheme { CATMULL_CLARK = 0, LOOP = 1 };
	static constexpr float SHARP = 1e30f;	// infinitely sharp: any sharpness >= SHARP counts as infinite
	const bvhvec4* positions = 0;			// xyz of each
	uint32_t vertexCount = 0;
	const uint32_t* faceSizes = 0;			// vertices per face (3, 4, ...); 0: every face is a triangle
	uint32_t faceCount = 0;
	const uint32_t* indices = 0;			// the faces' vertices, counter-clockwise, faceSizes summed
	const uint32_t* creaseEdges = 0;		// creaseCount pairs of vertex indices, each an edge of the cage
	const float* creaseSharpness = 0;
	uint32_t creaseCount = 0;
	const uint32_t* corners = 0;			// cornerCount vertex indices
	const float* cornerSharpness = 0;
	uint32_t cornerCount = 0;
	const bvhvec2* uvs = 0;					// optional, one per entry of indices; interpolated over each face
	Scheme scheme = CATMULL_CLARK;
};

// The reference surface: the cage refined uniformly levels times, every vertex at its limit position, with its unit
// limit normal (exact at smooth vertices; at creases, corners and boundaries the mean of the adjacent face normals).
// Catmull-Clark quads are split into (v0, v1, v3) and (v2, v3, v1). Limit positions are exact at the dyadic parameters,
// extraordinary vertices included, once every finite sharpness has run out (levels >= the largest finite sharpness).
// Catmull-Clark needs levels >= 1 unless every face is a quad; Loop needs triangles (else a fatal error).
class SubdivSurface
{
public:
	SubdivSurface( BVHContext ctx = {} ) : context( ctx ) {}
	~SubdivSurface();
	SubdivSurface( const SubdivSurface& ) = delete; // owns its arrays
	SubdivSurface& operator=( const SubdivSurface& ) = delete;
	SubdivSurface( SubdivSurface&& other ) noexcept;
	SubdivSurface& operator=( SubdivSurface&& other ) noexcept;
	// The result arrays come from context.malloc; the refinement's scratch is std::vector on the C++ heap, which
	// throws std::bad_alloc when memory runs out (other errors: BVH_FATAL_ERROR).
	void Tessellate( const SubdivMesh& mesh, const uint32_t levels );
	bvhvec4* positions = 0;		// vertexCount limit positions (w = 0)
	bvhvec3* normals = 0;		// vertexCount unit limit normals
	uint32_t vertexCount = 0;
	uint32_t* indices = 0;		// 3 per triangle
	uint32_t triCount = 0;
	BVHContext context;			// the allocator
private:
	void Release();
};

// Displaced triangle meshes: every triangle of an indexed base mesh carries a height map. Each base triangle is
// split r times 1-to-4; a micro-vertex is P + h D, with P and the texture coordinates interpolated over the base
// triangle, h a bilinear sample of the height map (wrapping), and D the interpolated vertex direction N_i / c_i
// (c_i: the mean of N_i . N_g over the faces that share the vertex position and normal, clamped at creaseCos), so
// neighbouring base triangles meet without cracks. Traversal finds the exact micro-triangle hits of that surface
// without storing it: per base triangle an implicit 4-ary tree over its micro-grid (the zero tree), whose boxes are
// computed during traversal from a per-face frame and a 4-byte height range per node; a 4-wide BVH over the base
// triangles leads to them. The CPU and the GPU (kernels/traverse_displaced.cl) walk the same data.
// The height map's width and height must be powers of two (not necessarily equal); Build stops with a fatal error
// otherwise. The interface speaks of the base mesh and the height map; the internal layout may change between versions.
// Float only; usable as a BLAS in a single precision TLAS. triCount is the base triangle count.
class BVH_Displaced : public BVHBase
{
public:
	struct DisplacementSettings
	{
		uint32_t level = 0;				// r, 1..12: 4^r micro-triangles per base triangle; 0: about one texel each (mean)
		float heightScale = 1;			// height = heightOffset + heightScale * map value, along N_i / c_i
		float heightOffset = 0;
		float creaseCos = 0.08715574f;	// cos 85 degrees: N_i . N_g is clamped to at least this (0.01 .. 1)
		float bakeLimit = 2;			// Build stores every micro-vertex's height (GetMicroHeights) when that table holds at most
										// bakeLimit x the map's texel count floats; 0: never. Same hits, faster vertices.
		bool bake16 = true;				// albert-054 (default on, lead): baked heights as 16-bit codes on one power-of-two step
										// for the whole mesh (GetMicroHeights16); the CPU walk and the kernel read the codes.
										// Half the baked table, heights within 1e-5 of their range; false: float heights.
		uint32_t gpuItemLevel = 1;		// k: the GPU kernel's base tree is over each face's level-k tree nodes (GetGPUItems),
										// so a ray skips the levels above k; 0: over whole faces (GetGPUNodes). At most
										// Level() - 1 (larger values are clamped). The CPU walks the tree over whole faces.
										// Default 1 (ruben-054, R9700): sphere-1k 1.05-1.17x, filled frames 1.02-1.10x; zoom-1
										// views can lose (grid 0.94-0.96), and a level-4 head mesh lost at every zoom
										// (0.51-0.95): use 0 for such meshes.
		bool curvedBase = false;		// a smooth base surface (ruben-059): every micro-vertex height gets a cubic over the base
										// triangle added (GetCurve), so a coarse mesh is displaced from a round surface, not
										// from its flat triangles. Crack-free; false: the flat base triangles, as before.
		uint32_t subdivLevels = 1;		// Build( SubdivMesh ): k, the uniform refinements of the cage that give the base mesh
	} displacementSettings;
	static constexpr uint32_t MAX_LEVEL = 12;
	BVH_Displaced( BVHContext ctx = {} ) { layout = LAYOUT_DISPLACED; context = ctx; }
	~BVH_Displaced();
	BVH_Displaced( const BVH_Displaced& ) = delete; // owns its allocations
	BVH_Displaced& operator=( const BVH_Displaced& ) = delete;
	BVH_Displaced( BVH_Displaced&& ) noexcept;
	BVH_Displaced& operator=( BVH_Displaced&& ) noexcept;
	// The base mesh: vertexCount positions (xyz of each bvhvec4), normals and texture coordinates, three indices
	// per triangle. The height map: width x height floats, both powers of two (else a fatal error), row 0 at v = 0,
	// texel centres at (x + 0.5) / width; texture coordinates wrap. Everything is copied. Normals are normalized; a zero normal becomes the face normal.
	void Build( const bvhvec4* positions, const bvhvec3* normals, const bvhvec2* uvs, const uint32_t vertexCount,
		const uint32_t* indices, const uint32_t triangleCount, const float* heights, const uint32_t width, const uint32_t height );
	// A subdivision surface (ruben-060, V1 of board/plans/subdivision.md): the cage refined subdivLevels = k times is
	// the base mesh (Catmull-Clark quads split as SubdivSurface), its corners at their limit positions and limit normals.
	// Each micro-vertex at level r = displacementSettings.level (1..12, required) gets the height that brings it nearest
	// its limit point S along D: h = (S - P) . D / |D|^2; the rest of S - P, across D, is the lateral error, and its part
	// along the limit normal the surface error (Report()).
	// Heights are always baked (bakeLimit is ignored). An optional height map (with the mesh's uvs) adds displacement on
	// top: heightOffset + heightScale x map, as with the triangle Build. curvedBase must be off. Crack-free: neighbouring
	// faces get the same S, P and D on a shared edge. Memory: Build refines the whole cage to level k + r once, in
	// std::vector scratch on the C++ heap, not through BVHContext::malloc (that throws std::bad_alloc when memory runs
	// out; other errors are BVH_FATAL_ERROR); the class's own data goes through the context as usual.
	void Build( const SubdivMesh& mesh, const float* heights = 0, const uint32_t width = 0, const uint32_t height = 0 );
	// Traversal. A hit sets hit.t, hit.u and hit.v (barycentric coordinates b1, b2 of the hit on the base triangle,
	// at its place in the micro-triangle) and hit.prim = the base triangle, through Ray::SetHitPrim, so a TLAS adds
	// the instance. The micro-triangles are tested with the same triangle test as a BVH over them, so a tessellated
	// reference (MicroTriangle) gives the same t, up to ties at shared edges. Returns the number of nodes visited.
	int32_t Intersect( Ray& ray ) const;
	bool IsOccluded( const Ray& ray ) const;
	// Intersect / IsOccluded for every ray of an array, over the BVHContext's parallel_for; maxThreads 0: all threads.
	void IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads = 0 ) const;
	void IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads = 0 ) const;
	TEMPLATED int32_t Intersect( impl::Ray<Float, Index>& ) const; // TLAS dispatch: single precision rays only
	TEMPLATED bool IsOccluded( const impl::Ray<Float, Index>& ) const;
	// The surface as traversal sees it, for a tessellated reference or for export. With n = 2^r, micro-triangle
	// local = 2 (i n + j) is (i, j), (i + 1, j), (i, j + 1) for i + j < n, and local = 2 (i n + j) + 1 is
	// (i + 1, j), (i + 1, j + 1), (i, j + 1) for i + j < n - 1, where (i, j) is the micro-vertex at b1 = i / n,
	// b2 = j / n. Other local values are not used (MicroValid).
	void MicroTriangle( const uint32_t tri, const uint32_t local, bvhvec4& v0, bvhvec4& v1, bvhvec4& v2 ) const;
	bool MicroValid( const uint32_t local ) const;
	uint32_t Level() const { return gridLevel; }
	uint32_t MicroSlots() const { return 2 * gridN * gridN; } // local ids 0 .. MicroSlots() - 1, half of them used
	// What makes this mesh slow, after Build. fineFaces: faces whose micro-triangles cover less than a quarter texel each
	// (in texture space): there the level adds little to the map's detail. autoLevel: the level Build picks with level 0.
	// hint: one line on the main issue (a static string), or "" when there is none.
	// Level: pick the level for silhouettes and shadows. For fine shading detail, shade with the height
	// map's normal instead of a higher level; on the CPU a lower level saves little time.
	// After Build( SubdivMesh ), in micro-edge lengths (the base triangle's mean edge / 2^r); 0 after the triangle Build:
	// lateralMax, lateralRms: the distance from each micro-vertex to its limit point (mostly a slide along the surface);
	// surfaceMax, surfaceRms: its part along the limit normal, the distance off the limit surface to first order.
	struct BuildReport { uint32_t fineFaces, autoLevel; bool heightsBaked; const char* hint; float lateralMax = 0, lateralRms = 0, surfaceMax = 0, surfaceRms = 0; };
	BuildReport Report() const;
	// Unit geometric normal of the micro-triangle at the hit (after Intersect), turned to face the ray.
	bvhvec3 GetNormal( const Ray& ray ) const;
	// Optional smoothed shading normal at the hit (after Intersect), as Projective Displacement Mapping (Hoetzlein 2025,
	// section 5.1): normalize( N_i + |N_i| (n_m - n_0) ), with n_m GetNormal's micro-triangle normal before it is turned,
	// n_0 the normal of the same micro-triangle with zero heights (the base face's, in the same floats) and N_i the
	// barycentric blend of the corners' unit normals (the directions of GetGPUCorners()' D_k) at hit.u, hit.v. It keeps the
	// map's detail and replaces the flat base face by the interpolated normal, so a coarse base mesh shades smoothly. With
	// all heights zero it is normalize( N_i ) bit for bit. n_m and n_0 are taken on the corner normals' side of the face;
	// the result is negated when n_m then faces along the ray (a hit from behind). Shading only: GetNormal and traversal
	// are unchanged. On the GPU: disp_shading_normal in examples_new/minimal_displaced_gpu.cl.
	bvhvec3 GetShadingNormal( const Ray& ray ) const;
	uint64_t Bytes() const; // memory held: base mesh copy, height map and mipmap, baked heights, the trees
	// Node, 4-wide, 112 bytes, child boxes SoA, then the references: 0 for an empty slot (box at 1e30), a node index,
	// or a leaf: bit 31 set, faces - 1 in bits 27..30, the first face in leaf order (GetGPUFaceList()) in bits 0..26. Node 0
	// is the root (for a single leaf, a node with that leaf in slot 0).
	struct Node { float xmin[4], xmax[4], ymin[4], ymax[4], zmin[4], zmax[4]; uint32_t child[4]; };
	// Read-only access for GPU traversal; the layout may change between versions. GetGPUCorners(): 2 float4 per corner
	// of the base triangles in index order (corner c = 3 f + k): (P_k, u_k), (D_k, v_k), with D_k = N_k / c_k the
	// micro-vertex direction (N_k the unit normal) and (u_k, v_k) the texture coordinates. GetHeightMap(): the MapWidth() x
	// MapHeight() texels as given to Build (row 0 at v = 0, before heightScale and heightOffset), MapFloats() floats.
	// GetGPUMeta(): 8 uints for the kernel: MapWidth(), MapHeight(), 0, 2^Level(), then heightScale and heightOffset as
	// bits, 0, 0.
	const bvhvec4* GetGPUCorners() const { return corner; }
	const float* GetHeightMap() const { return mapData; }
	uint32_t MapWidth() const { return mapW; }
	uint32_t MapHeight() const { return mapH; }
	uint32_t MapFloats() const { return mapW * mapH; }
	const uint32_t* GetGPUMeta() const { return gpuMeta; }
	// The kernel's height buffer (albert-054): with baked heights, the baked table (GetMicroHeights(), it starts at 0:
	// the kernel does not read the map then), else the map; then the curved base (GetCurve()) if on. GPUHeightFloats()
	// floats; GetGPUHeights( dst ) writes them. GPUOptions()'s DISP_BAKED and DISP_CURVED offsets index this buffer.
	// With bake16 the baked part is the 16-bit codes, two per float slot (rounded up).
	uint64_t GPUHeightFloats() const
	{
		const uint64_t b = (uint64_t)triCount * MicroHeightsPerFace();
		return (microH16 ? (b + 1) / 2 : microH ? b : (uint64_t)MapFloats()) + CurveFloats();
	}
	void GetGPUHeights( float* dst ) const
	{
		const uint64_t b = (uint64_t)triCount * MicroHeightsPerFace(), h = microH16 ? (b + 1) / 2 : microH ? b : (uint64_t)MapFloats();
		if (microH16) dst[h - 1] = 0, memcpy( dst, microH16, (size_t)b * 2 );
		else memcpy( dst, microH ? microH : mapData, (size_t)h * 4 );
		if (curve) memcpy( dst + h, curve, (size_t)CurveFloats() * 4 );
	}
	// Baked heights (displacementSettings.bakeLimit), 0 when Build did not store them: per base triangle f,
	// MicroHeightsPerFace() = (n + 1)(n + 2) / 2 floats (n = 2^Level()), micro-vertex (i, j), i + j <= n, at
	// f * MicroHeightsPerFace() + i (2n + 3 - i) / 2 + j (64-bit index). Each holds the height h (after heightScale and
	// heightOffset) of that micro-vertex, the vertex is P + h D with P and D as MicroTriangle computes them (on a base
	// edge in the edge's canonical corner order: the corner with the smaller position first). Faces that share an
	// edge hold equal values for it.
	const float* GetMicroHeights() const { return microH; }
	// bake16 (albert-054): the same heights as 16-bit codes, h = H16Lo() + code x H16Step() (a power of two, so the product
	// is exact and the CPU and the kernel get the same float); GetMicroHeights() then holds the decoded values.
	const uint16_t* GetMicroHeights16() const { return microH16; }
	float H16Lo() const { return h16Lo; }
	float H16Step() const { return h16Step; }
	uint32_t MicroHeightsPerFace() const { return microH ? (gridN + 1) * (gridN + 2) / 2 : 0; }
	// The curved base (displacementSettings.curvedBase), 0 when off: per base triangle f, 8 floats at 8 f, the end slopes
	// (g0, g1) of its edges 0 -> 1, 1 -> 2 and 2 -> 0, each walked in its canonical corner order a -> b (the smaller
	// position first), a centre value c, and the orientation bits as a float (bit e: edge e runs from corner e + 1 to
	// corner e in canonical order). Every micro-vertex height gets h_s added (baked heights already hold it): 0 at the
	// corners; on a base edge, at s = k / n from its canonical first corner, g0 s (1 - s)^2 - g1 s^2 (1 - s), from the
	// same two stored floats in both triangles at the edge (no sign flips: the same floats, crack-free under FMA
	// contraction); inside, at barycentrics (b0, b1, b2), b0^2 b1 g0 - b0 b1^2 g1 + b1^2 b2 g0' - b1 b2^2 g1' + b2^2 b0 g0''
	// - b2 b0^2 g1'' + 6 b0 b1 b2 c with each edge's slopes in the triangle's own direction (the primes: edges 1 -> 2 and
	// 2 -> 0; a reversed edge's are (-g1, -g0)). The edge curves are Smits, Shirley and Stark's (2000):
	// g0 = c_a (P_a - P_b) . N_a, g1 = c_b (P_a - P_b) . N_b with N_k = D_k / |D_k|, c_k = 1 / |D_k|, so the surface has
	// normal N_k at corner k. The guard: an edge's slopes are clamped to +-0.5 x its length, and an edge whose end normals
	// oppose (N_a . N_b < 0) stays flat. c makes h_s at the centroid equal Smits' blended lofts there (same guard).
	// On the GPU: after the baked heights, or after the map without them (GetGPUHeights()), at DISP_CURVED in GPUOptions().
	const float* GetCurve() const { return curve; }
	uint32_t CurveFloats() const { return curve ? 8 * triCount : 0; }
	// The zero tree, which Intersect walks and kernels/traverse_displaced.cl walks on the GPU (don-033: squares).
	// Per base triangle the tree's nodes are cells of the micro-grid: level l has m = 2^l cells per axis, cell (l, a, b)
	// of side S = n >> l covers the lattice [a S, a S + S] x [b S, b S + S] (i, j as MicroTriangle). A cell with
	// a + b >= m is empty (none), one with a + b = m - 1 is a diagonal cell: the lower triangle (a S, b S), (a S + S, b S),
	// (a S, b S + S); every other cell is a full square. The root (0, 0, 0) is the face. A cell's children are
	// (l + 1, 2a + x, 2b + y), x, y in { 0, 1 }, those that are not empty (4 for a square, 3 for a diagonal cell). The
	// cells of level Level() are the leaf squares: leaf (i, j) holds micro-triangle local = 2 (i n + j) and, unless it is
	// a diagonal cell, local = 2 (i n + j) + 1. A node reference (the GPU kernel's, GetGPUItems()' node) packs a cell as
	// 1 << 2l | a << l | b.
	// GetGPUFaces(): a GPUFace (GPU_FACE_FLOAT4 = 9 float4) per base triangle. The root box (bmin, bmax) is in world
	// space. The rest is the face's frame: a point p is G (p - origin) there, a vector v is G v, a ray (G (O_ray - origin),
	// G D) with the same t; G is 3 x 3, row-major. G is the inverse of the columns PEi, PEj, z with PEi = (P1 - P0) / n,
	// PEj = (P2 - P0) / n and z along the face normal, so lattice point (i, j) of the base triangle is (i, j, 0) in the
	// frame (a sheared frame: cells are squares there). DA, DEi, DEj are G D0, G (D1 - D0) / n, G (D2 - D0) / n, so the
	// micro-vertex (i, j) at height h is (i, j, 0) + h (DA + i DEi + j DEj). A face that has no area or nearly
	// parallel edges gets a nearby invertible G (PEi and PEj moved by up to eps / n); G maps its lattice points to (i, j, 0)
	// within the eps below. [hlo, hhi]: the face's micro-vertex height range. eps (world) = 4e-6 x the largest
	// |coordinate| of the six points P_k + hlo D_k, P_k + hhi D_k; epsU, epsV, epsW: eps per frame axis, eps x the sum of
	// |G| over that row, plus G's own error at the lattice points. The root box holds the face's micro-vertices, padded by
	// the larger of eps and 1e-5 x its largest extent + 1e-6 x its largest |coordinate| + 1e-30. A face node visit reads
	// float4 0..3, face entry float4 6..8.
	// A cell's box, in the face's frame: the min and max of (i, j, 0) + h (DA + i DEi + j DEj) over its four corners
	// (also on a diagonal cell: the fourth is outside the face but keeps the box a square's) and h = hl, hh, minus and
	// plus (epsU, epsV, epsW); [hl, hh] its height range.
	// GetGPURanges(): per face f and cell (l, a, b) of level l >= 1, two uint16_t (Pl, Ph) at 2 (f GPURangesPerFace() +
	// RangeIndex(l, a, b)), grouped by parent (don-034): the 4 children of a cell c of level < Level() are together at
	// 4 Group(c) + 2x + y (child (x, y) = (2a + x, 2b + y)), Group = 0 for the root, Q(l, a, b) + 1 otherwise, with
	// Q(l, a, b) = Qoff(l) + a (2m + 1 - a) / 2 + b, Qoff(l) = ((4^l - 4) / 3 + 2^l - 2) / 2 (the non-empty cells of
	// each level in rows of a, levels one after another); a diagonal cell's empty child's slot is 0, 0.
	// GPURangesPerFace() = 4 (Qoff(Level()) + 1). A range: an integer interval on a 16-bit grid of [hlo, hhi] (the root's
	// is [0, 65535]), absolute (tom-045). Pl is
	// the largest position whose height is at most the cell's lowest micro-vertex height, Ph the smallest whose height is
	// at least its highest. A grid position's height: h(P) = P == 65535 ? hhi : hlo + (float)P * s, s = (hhi - hlo) *
	// (1.0f / 65535.0f); [h(Pl), h(Ph)] holds the heights of the cell's micro-vertices. The intervals are exact on every
	// device; h may differ by an ulp (contraction), which eps covers. The CPU walk reads the same intervals.
	// GetGPUNodes(): a tree over whole faces in Node's format, each slot's box the union of its faces' root boxes; a leaf's
	// faces are GetGPUFaceList()[first .. first + count - 1], base triangle indices.
	// GetGPUItems() (displacementSettings.gpuItemLevel = k > 0, else 0): per face its cells of level k (2^k (2^k + 1) / 2)
	// as GPUItem records, in the leaf order of GetGPUItemNodes(), a tree in Node's format whose leaves reference items
	// (first, count) as GetGPUNodes()' leaves reference faces. An item: the cell's world box (bmin, bmax) around its
	// micro-vertices, padded as a root box, its face, its cell as a node reference, and its range interval [Pl, Ph] (as
	// exact floats; the kernel reads the range from GetGPURanges()). The kernel then walks GetGPUItemNodes() and pushes
	// items instead of face roots.
	// GPUOptions(): the kernel's build options for this data.
	struct GPUFace
	{
		bvhvec3 DA; float epsU; bvhvec3 DEi; float epsV; bvhvec3 DEj; float epsW;
		float hlo, hhi, unused0, unused1; bvhvec3 bmin; float unused2; bvhvec3 bmax; float unused3; bvhvec3 origin; float G[9];
	};
	static constexpr uint32_t GPU_FACE_FLOAT4 = 9;
	const Node* GetGPUNodes() const { return gpuNode; }
	uint32_t GPUNodeCount() const { return gpuNodes; }
	const uint32_t* GetGPUFaceList() const { return gpuFaceList; } // triCount entries
	const GPUFace* GetGPUFaces() const { return gpuFace; }
	const uint16_t* GetGPURanges() const { return gpuRange; }
	uint64_t GPURangesPerFace() const { return gpuRange ? 4 * (QOff( gridLevel ) + 1) : 0; }
	uint64_t GPURangeBytes() const { return 4ull * triCount * GPURangesPerFace(); }
	static uint64_t QOff( const uint32_t l ) { return l ? (((1ull << (2 * l)) - 4) / 3 + (1ull << l) - 2) / 2 : 0; }
	static uint64_t QIndex( const uint32_t l, const uint32_t a, const uint32_t b ) { const uint64_t m = 1ull << l; return QOff( l ) + a * (2 * m + 1 - a) / 2 + b; }
	static uint64_t Group( const uint32_t l, const uint32_t a, const uint32_t b ) { return l ? QIndex( l, a, b ) + 1 : 0; }
	static uint64_t RangeIndex( const uint32_t l, const uint32_t a, const uint32_t b ) { return 4 * Group( l - 1, a >> 1, b >> 1 ) + 2 * (a & 1) + (b & 1); } // l >= 1
	struct GPUItem { bvhvec3 bmin; uint32_t face; bvhvec3 bmax; uint32_t node; float Pl, Ph, unused[2]; };
	uint32_t GPUItemLevel() const { return itemLevel; }
	const GPUItem* GetGPUItems() const { return gpuItem; }
	uint32_t GPUItemCount() const { return gpuItems; }
	const Node* GetGPUItemNodes() const { return gpuItemNode; }
	uint32_t GPUItemNodeCount() const { return gpuItemNodes; }
	const char* GPUOptions() const { return gpuOptions; }
	uint32_t GPUStackSize() const { return gpuStack; } // the kernel's stack entries needed (DISP_TREE_STACK)
private:
	float Height( const bvhvec2& uv ) const;
	bvhvec3 Pos( const uint32_t c ) const { return tinybvh_xyz( corner[2 * c] ); }
	bvhvec3 Dir( const uint32_t c ) const { return tinybvh_xyz( corner[2 * c + 1] ); }
	bvhvec2 UV( const uint32_t c ) const { return bvhvec2( corner[2 * c].w, corner[2 * c + 1].w ); }
	bvhvec4 MicroVertex( const uint32_t f, const uint32_t i, const uint32_t j, float* hOut = 0 ) const;
	void MicroFrame( const uint32_t f, const uint32_t i, const uint32_t j, bvhvec3& p, bvhvec3& d, bvhvec2* uv ) const; // P, D, uv
	bvhvec3 BasePoint( const uint32_t f, const uint32_t i, const uint32_t j ) const; // MicroVertex's p (height 0)
	uint32_t HitMicro( const Ray& ray ) const; // the micro-triangle (local id) GetNormal takes for a hit
	void BakeHeights();
	void BakeHeights16();
	void BuildCurve(); // displacementSettings.curvedBase: the 8 floats per face (GetCurve)
	float CurveHeight( const uint32_t f, const uint32_t i, const uint32_t j ) const; // h_s of micro-vertex (i, j)
	uint32_t AutoLevel() const;
	void MicroGrid( const uint32_t local, uint32_t g[6] ) const;
	void SetHitBary( const uint32_t f, const uint32_t local, Ray& ray ) const;
	void EmitNodes( BVH& tree, Node*& outNode, uint32_t& outCount );
	void BuildTree();
	void BuildTreeFace( const uint32_t f, float* hUp, float* bUp );
	void BuildFrame( const uint32_t f, const float hmin, const float hmax, const float eps );
	// traversal: a face node visit tests its 16 grandchildren's boxes at once; a node of side 2 or 4 tests micro-triangles
	struct WalkEntry { uint32_t a, m, cell; float t; }; // a base node: m = ~0u; a face node: a = face, m = level, cell = ca | cb << 16
	static constexpr uint32_t WALK_STACK = 512;
	template <bool ANY> bool Walk( Ray& ray, uint32_t& face, uint32_t& local, int32_t& visits ) const;
	bool TestBlock( Ray& ray, const bool anyHit, const uint32_t f, const uint32_t i0, const uint32_t j0, const uint32_t S, uint32_t mask, uint32_t& local ) const;
	void Release();
	static constexpr uint32_t LEAF_BIT = 1u << 31, MAX_FACES = 1u << 27;
	bvhvec4* corner = 0;				// per corner of the base triangles: (P, u), (D, v)
	float* mapData = 0;					// the texels
	uint32_t mapW = 0, mapH = 0, mapLogW = 0;	// mapLogW: log2( mapW )
	uint32_t gridLevel = 0, gridN = 1;
	float* microH = 0;						// baked micro-vertex heights, or 0
	uint16_t* microH16 = 0;					// bake16: the codes (h = h16Lo + code x h16Step), or 0
	float h16Lo = 0, h16Step = 0;
	float* curve = 0;						// curvedBase: 8 floats per base triangle (GetCurve), or 0
	const bvhvec3* subdivS = 0;				// during Build( SubdivMesh ): each micro-vertex's limit point (baked table layout)
	const bvhvec3* subdivN = 0;				// and its unit limit normal
	float lateralMax = 0, lateralRms = 0, surfaceMax = 0, surfaceRms = 0; // Build( SubdivMesh ): Report()'s errors
	// the zero tree
	Node* gpuNode = 0;
	uint32_t* gpuFaceList = 0;
	GPUFace* gpuFace = 0;
	uint16_t* gpuRange = 0;
	uint32_t gpuNodes = 0, gpuStack = 0, gpuMeta[8] = {};
	GPUItem* gpuItem = 0;				// gpuItemLevel > 0: the level-k nodes and the tree over them
	Node* gpuItemNode = 0;
	uint32_t gpuItems = 0, gpuItemNodes = 0, itemLevel = 0;
	char gpuOptions[256] = {}; // albert-054: room for bake16's two hex floats
};

#endif

} // namespace tinybvh

#ifdef _MSC_VER
#pragma warning ( pop )
#endif

#endif // TINY_BVH_EXPERIMENTAL_H_

// ============================================================================
//
//        I M P L E M E N T A T I O N
//
// ============================================================================

#ifdef TINYBVH_IMPLEMENTATION
#ifndef TINY_BVH_EXPERIMENTAL_H_IMPL
#define TINY_BVH_EXPERIMENTAL_H_IMPL

#ifdef _MSC_VER
#pragma warning ( push )
#pragma warning ( disable: 4324 /* structure padding */ )
#pragma warning ( disable: 4701 /* using possibly uninitialized variable */ )
#pragma warning ( disable: 4459 /* a name here hides a global of the including file */ )
#endif
#ifdef ENABLE_DISPLACEMENT_SUPPORT
#include <vector> // the subdivision refiner (ruben-060), during Build only
#endif

namespace tinybvh {

namespace impl {

// BVH_Motion implementation
// ----------------------------------------------------------------------------

TEMPLATED BVH_Motion<Float, Index>::BVH_Motion( BVH_Motion&& other ) noexcept
{
	*this = other;
	// exactly one of the two may free the buffers from here on.
	other.bvhNode = 0, other.primIdx = 0, other.allocatedNodes = other.usedNodes = other.allocatedPrims = 0;
	other.buildPrims = 0, other.allocatedBuildPrims = 0;
	other.verts0 = other.verts1 = Slice( nullptr, 0, 0 ), other.vertIdx = 0, other.triCount = other.idxCount = 0;
}

TEMPLATED BVH_Motion<Float, Index>::~BVH_Motion()
{
	AlignedFree( bvhNode );
	bvhNode = 0;
	AlignedFree( primIdx );
	primIdx = 0;
	AlignedFree( buildPrims );
	buildPrims = 0;
}

// forwarders
TEMPLATED void BVH_Motion<Float, Index>::Build( const Vertex* v0, const Vertex* v1, const Index p )
{
	Build( Slice( v0, p * 3, sizeof( Vertex ) ), Slice( v1, p * 3, sizeof( Vertex ) ) );
}
TEMPLATED void BVH_Motion<Float, Index>::Build( const Slice& v0, const Slice& v1 ) { Build( v0, v1, 0, 0 ); }
TEMPLATED void BVH_Motion<Float, Index>::Build( const Vertex* v0, const Vertex* v1, const Index* i, const Index p )
{
	Build( Slice( v0, p * 3, sizeof( Vertex ) ), Slice( v1, p * 3, sizeof( Vertex ) ), i, p );
}

TEMPLATED void BVH_Motion<Float, Index>::Build( const Slice& vertices0, const Slice& vertices1, const Index* indices, const Index prims )
{
	const Index primCount = indices ? prims : (Index)(vertices0.count / 3);
	BVH_FATAL_ERROR_IF( primCount == 0, "BVH_Motion::Build( .. ), primCount == 0." );
	BVH_FATAL_ERROR_IF( vertices0.count != vertices1.count, "BVH_Motion::Build( .. ), the keys differ in vertex count." );
	verts0 = vertices0, verts1 = vertices1, vertIdx = (Index*)indices; // not copied; don't delete.
	triCount = idxCount = primCount;
	// at most primCount leaves and primCount - 1 interior nodes, plus node 1, which stays unused.
	const Index nodes = primCount * 2;
	if (allocatedNodes < nodes)
	{
		AlignedFree( bvhNode );
		bvhNode = (BVHNode*)AlignedAlloc( (size_t)nodes * sizeof( BVHNode ) );
		allocatedNodes = nodes;
	}
	if (allocatedPrims < primCount)
	{
		AlignedFree( primIdx );
		primIdx = (Index*)AlignedAlloc( (size_t)primCount * sizeof( Index ) );
		allocatedPrims = primCount;
	}
	if (allocatedBuildPrims < primCount)
	{
		AlignedFree( buildPrims );
		buildPrims = (MotionBox*)AlignedAlloc( (size_t)primCount * sizeof( MotionBox ) );
		allocatedBuildPrims = primCount;
	}
	// the boxes of the primitives at both ends of the shutter interval, and the root bounds, in slices.
	const uint32_t slices = TaskCount( PoolAvailable() && primCount >= MT_BUILD_THRESHOLD, primCount, 8192, 64 );
	MotionBox sliceBox[64];
	ParallelFor( slices > 1, slices, [&]( const uint32_t s )
	{
		MotionBox sbox = MotionBox::Empty();
		for (Index i = SliceStart( primCount, s, slices ), last = SliceStart( primCount, s + 1, slices ); i < last; i++)
		{
			Index i0, i1, i2;
			tinybvh_tri_indices( vertIdx, i, i0, i1, i2 );
			const Vec3 a0 = tinybvh_xyz( verts0[i0] ), b0 = tinybvh_xyz( verts0[i1] ), c0 = tinybvh_xyz( verts0[i2] );
			const Vec3 a1 = tinybvh_xyz( verts1[i0] ), b1 = tinybvh_xyz( verts1[i1] ), c1 = tinybvh_xyz( verts1[i2] );
			MotionBox& box = buildPrims[i];
			box.b0.negMin = -tinybvh_min( a0, tinybvh_min( b0, c0 ) ), box.b0.bmax = tinybvh_max( a0, tinybvh_max( b0, c0 ) );
			box.b1.negMin = -tinybvh_min( a1, tinybvh_min( b1, c1 ) ), box.b1.bmax = tinybvh_max( a1, tinybvh_max( b1, c1 ) );
			const Vec3 c4 = box.b0.bmax - box.b0.negMin - box.b1.negMin + box.b1.bmax;
			box.b0.pad0 = c4.x, box.b0.pad1 = c4.y, box.b1.pad0 = c4.z, box.b1.pad1 = 0;
			primIdx[i] = i;
			sbox.Grow( box );
		}
		sliceBox[s] = sbox;
	} );
	MotionBox rootBox = sliceBox[0];
	for (uint32_t s = 1; s < slices; s++) rootBox.Grow( sliceBox[s] );
	memset( &bvhNode[1], 0, sizeof( BVHNode ) ); // node 1 remains unused, for cache line alignment.
	bvhNode[0].leftFirst = 0, bvhNode[0].triCount = primCount, SetBox( bvhNode[0], rootBox );
	// subdivide; a large build shares a node counter with the subtree tasks it hands to the pool.
	buildNodePtr = 2, threadedBuild = UseThreads( primCount );
#ifdef ENABLE_THREADED_BUILDS
	if (threadedBuild) atomicNodePtr = this->template ContextNew<std::atomic<Index>>( buildNodePtr );
#endif
	BuildSubtree( 0, 0 );
#ifdef ENABLE_THREADED_BUILDS
	if (threadedBuild) tinybvh_barrier( context ), buildNodePtr = atomicNodePtr->load(), this->ContextDelete( atomicNodePtr );
#endif
	threadedBuild = false;
	usedNodes = buildNodePtr;
	refittable = true, hasHoles = false, orderedNodes = true, bvhOverIndices = false;
	FinishBounds(); // the leaf boxes are exact already; as Refit, without revisiting the vertices.
}

TEMPLATED Index BVH_Motion<Float, Index>::AllocNodePair()
{
#ifdef ENABLE_THREADED_BUILDS
	if (threadedBuild) return atomicNodePtr->fetch_add( 2, std::memory_order_relaxed );
#endif
	const Index n = buildNodePtr;
	buildNodePtr += 2;
	return n;
}

// Binned SAH subdivision of node 'nodeIdx' and its descendants.
TEMPLATED void BVH_Motion<Float, Index>::BuildSubtree( Index nodeIdx, uint32_t depth )
{
	Index stack[TINYBVH_STACK_SIZE];
	uint32_t stackPtr = 0;
	while (1)
	{
		BVHNode& node = bvhNode[nodeIdx];
		node.tStart = 0, node.tEnd = 1;
		const Index first = node.leftFirst, count = node.triCount;
		MotionBox* p = buildPrims + first;
		Index leftCount = 0; // 0: the node is a leaf.
		MotionBox lbox = MotionBox::Empty(), rbox = MotionBox::Empty();
		if (count > 1 && stackPtr < TINYBVH_STACK_SIZE)
		{
			// bin the primitives by Centroid4 on each axis, over the node's box at mid-shutter in the same
			// units, as BVH::Build bins over the node box. In tests, this gave better trees than binning
			// over the bounds of the centroids, except under extreme motion.
			const Vec3 binMin = (node.aabbMin0 + node.aabbMin1) * Float( 2 );
			const Vec3 extent = (node.aabbMax0 + node.aabbMax1) * Float( 2 ) - binMin;
			Vec3 scale;
			for (int32_t a = 0; a < 3; a++) scale[a] = extent[a] > Float( 1e-30 ) ? Float( MOTIONBVHBINS ) / extent[a] : Float( 0 );
			MotionBox bin[3][MOTIONBVHBINS]; // a bin's box is valid once its count is nonzero.
			Index binCount[3][MOTIONBVHBINS] = {};
			BinPrims( p, count, binMin, scale, &bin[0][0], &binCount[0][0] );
			// the cheapest split: count times expected area, summed over both sides. Only the nonempty bins
			// are visited: a split next to an empty bin repeats one between two nonempty bins. Empty sides are
			// skipped by count: an empty box has no meaningful area, and must not get one under -ffast-math.
			Float bestCost = 0;
			int32_t bestAxis = -1, bestPos = 0;
			for (int32_t a = 0; a < 3; a++) if (scale[a] > 0)
			{
				int32_t used[MOTIONBVHBINS], k = 0; // branch-free: these tests are unpredictable in small nodes.
				for (int32_t i = 0; i < MOTIONBVHBINS; i++) used[k] = i, k += binCount[a][i] != 0;
				if (k < 2) continue;
				Float leftArea[MOTIONBVHBINS];
				Index leftN[MOTIONBVHBINS];
				MotionBox l = bin[a][used[0]];
				leftN[0] = binCount[a][used[0]], leftArea[0] = MotionSA( l );
				for (int32_t j = 1; j < k - 1; j++)
					l.Grow( bin[a][used[j]] ), leftN[j] = leftN[j - 1] + binCount[a][used[j]], leftArea[j] = MotionSA( l );
				MotionBox r = bin[a][used[k - 1]];
				Index n = binCount[a][used[k - 1]];
				for (int32_t j = k - 1; j > 0; j--)
				{
					if (j < k - 1) r.Grow( bin[a][used[j]] ), n += binCount[a][used[j]];
					const Float cost = (Float)leftN[j - 1] * leftArea[j - 1] + (Float)n * MotionSA( r );
					const bool better = (bestAxis < 0) | (cost < bestCost);
					bestCost = better ? cost : bestCost, bestAxis = better ? a : bestAxis, bestPos = better ? used[j] - 1 : bestPos;
				}
			}
			const Float nodeArea = MotionSA( node );
			const bool worthIt = bestAxis >= 0 && nodeArea > 0 && c_trav + c_int * bestCost / nodeArea < c_int * (Float)count;
			if (worthIt || settings.keepSplitting)
			{
				if (bestAxis >= 0) // in-place partition by the best split plane, with the bounds of both sides.
					leftCount = PartitionPrims( p, primIdx + first, count, bestAxis, binMin[bestAxis], scale[bestAxis], bestPos, lbox, rbox );
				if (leftCount == 0 || leftCount == count)
				{
					leftCount = 0;
					if (settings.keepSplitting)
					{
						// no usable SAH split: split at the middle of the node box, or halve the range.
						const uint32_t a = tinybvh_maxdim( extent );
						const Float mid = binMin[a] + extent[a] * Float( 0.5 );
						Index j = count, * idx = primIdx + first;
						for (Index i = 0; i < j; )
							if (p[i].Centroid4()[a] < mid) i++; else j--, tinybvh_swap( p[i], p[j] ), tinybvh_swap( idx[i], idx[j] );
						leftCount = (j == 0 || j == count) ? count / 2 : j;
						lbox = rbox = MotionBox::Empty();
						for (Index i = 0; i < leftCount; i++) lbox.Grow( p[i] );
						for (Index i = leftCount; i < count; i++) rbox.Grow( p[i] );
					}
				}
			}
		}
		if (leftCount > 0)
		{
			const Index n = AllocNodePair(), rightCount = count - leftCount;
			bvhNode[n].leftFirst = first, bvhNode[n].triCount = leftCount, SetBox( bvhNode[n], lbox );
			bvhNode[n + 1].leftFirst = first + leftCount, bvhNode[n + 1].triCount = rightCount, SetBox( bvhNode[n + 1], rbox );
			node.leftFirst = n, node.triCount = 0;
		#ifdef ENABLE_THREADED_BUILDS
			// the larger subtree goes to the pool, as in BVH::Build; Build waits for all of them.
			if (tinybvh_spawn_larger<SubtreeArgs>( this, context, &BuildSubtreeTask, threadedBuild, depth, n, leftCount, rightCount, nodeIdx )) continue;
		#else
			(void)depth;
		#endif
			stack[stackPtr++] = n + 1, nodeIdx = n;
			continue;
		}
		// a leaf: leftFirst and triCount already describe its primitives.
		if (stackPtr == 0) break;
		nodeIdx = stack[--stackPtr];
	}
}

TEMPLATED void BVH_Motion<Float, Index>::Merge( MotionBox& b, const MotionBox& o )
{
	b.b0.negMin = tinybvh_max( b.b0.negMin, o.b0.negMin ), b.b0.bmax = tinybvh_max( b.b0.bmax, o.b0.bmax );
	b.b1.negMin = tinybvh_max( b.b1.negMin, o.b1.negMin ), b.b1.bmax = tinybvh_max( b.b1.bmax, o.b1.bmax );
}

// Bin the primitives of a node by Centroid4 on all three axes. The platform headers provide SIMD versions.
TEMPLATED void BVH_Motion<Float, Index>::BinPrims( const MotionBox* p, const Index count, const Vec3& binMin, const Vec3& scale, MotionBox* bin, Index* binCount )
{
	for (Index i = 0; i < count; i++)
	{
		const Vec3 c = p[i].Centroid4() - binMin;
		for (int32_t a = 0; a < 3; a++)
		{
			const int32_t b = a * MOTIONBVHBINS + tinybvh_clamp( (int32_t)(c[a] * scale[a]), 0, MOTIONBVHBINS - 1 );
			if (binCount[b]++) bin[b].Grow( p[i] ); else bin[b] = p[i];
		}
	}
}

// Partition the primitives of a node, and their indices, at bin 'pos' on 'axis'; returns the left count.
TEMPLATED Index BVH_Motion<Float, Index>::PartitionPrims( MotionBox* p, Index* idx, const Index count, const uint32_t axis, const Float binMin,
	const Float scale, const int32_t pos, MotionBox& left, MotionBox& right )
{
	Index j = count;
	for (Index i = 0; i < j; )
		if (tinybvh_clamp( (int32_t)((p[i].Centroid4()[axis] - binMin) * scale), 0, MOTIONBVHBINS - 1 ) <= pos) left.Grow( p[i] ), i++;
		else right.Grow( p[i] ), j--, tinybvh_swap( p[i], p[j] ), tinybvh_swap( idx[i], idx[j] );
	return j;
}

// Refit: both boxes of every node, bottom-up. The leaves are padded by four ulps, as in Embree.
TEMPLATED void BVH_Motion<Float, Index>::Refit()
{
	BVH_FATAL_ERROR_IF( bvhNode == 0, "BVH_Motion::Refit(), bvhNode == 0." );
	BVH_FATAL_ERROR_IF( !verts0 || !verts1, "BVH_Motion::Refit(), no vertex data." );
	for (Index i = 0; i < usedNodes; i++) if (i != 1 && bvhNode[i].isLeaf())
	{
		BVHNode& node = bvhNode[i];
		Vec3 bmin0( bvh_far<Float> ), bmax0( -bvh_far<Float> ), bmin1( bvh_far<Float> ), bmax1( -bvh_far<Float> );
		for (Index j = 0; j < node.triCount; j++)
		{
			Index i0, i1, i2;
			tinybvh_tri_indices( vertIdx, primIdx[node.leftFirst + j], i0, i1, i2 );
			const Vec3 a0 = tinybvh_xyz( verts0[i0] ), b0 = tinybvh_xyz( verts0[i1] ), c0 = tinybvh_xyz( verts0[i2] );
			const Vec3 a1 = tinybvh_xyz( verts1[i0] ), b1 = tinybvh_xyz( verts1[i1] ), c1 = tinybvh_xyz( verts1[i2] );
			bmin0 = tinybvh_min( bmin0, tinybvh_min( a0, tinybvh_min( b0, c0 ) ) );
			bmax0 = tinybvh_max( bmax0, tinybvh_max( a0, tinybvh_max( b0, c0 ) ) );
			bmin1 = tinybvh_min( bmin1, tinybvh_min( a1, tinybvh_min( b1, c1 ) ) );
			bmax1 = tinybvh_max( bmax1, tinybvh_max( a1, tinybvh_max( b1, c1 ) ) );
		}
		node.aabbMin0 = bmin0, node.aabbMax0 = bmax0, node.aabbMin1 = bmin1, node.aabbMax1 = bmax1;
	}
	FinishBounds();
}

// Pad the exact leaf boxes, then set the interior boxes bottom-up, and the bounds over the shutter interval.
TEMPLATED void BVH_Motion<Float, Index>::FinishBounds()
{
	const Float pad = Float( 4 ) * (sizeof( Float ) == 4 ? Float( 1.1920928955078125e-7 ) : Float( 2.220446049250313e-16 ));
	auto grow = [pad]( Vec3& bmin, Vec3& bmax )
	{
		for (int32_t a = 0; a < 3; a++) bmin[a] -= pad * fabs( bmin[a] ), bmax[a] += pad * fabs( bmax[a] );
	};
	for (Index i = usedNodes; i-- > 0; ) if (i != 1)
	{
		BVHNode& node = bvhNode[i];
		if (node.isLeaf())
		{
			grow( node.aabbMin0, node.aabbMax0 ), grow( node.aabbMin1, node.aabbMax1 );
			continue;
		}
		const BVHNode& left = bvhNode[node.leftFirst], & right = bvhNode[node.leftFirst + 1];
		node.aabbMin0 = tinybvh_min( left.aabbMin0, right.aabbMin0 ), node.aabbMax0 = tinybvh_max( left.aabbMax0, right.aabbMax0 );
		node.aabbMin1 = tinybvh_min( left.aabbMin1, right.aabbMin1 ), node.aabbMax1 = tinybvh_max( left.aabbMax1, right.aabbMax1 );
	}
	// the bounds over the whole shutter interval, which BLASInstance::Update uses.
	aabbMin = tinybvh_min( bvhNode[0].aabbMin0, bvhNode[0].aabbMin1 );
	aabbMax = tinybvh_max( bvhNode[0].aabbMax0, bvhNode[0].aabbMax1 );
}

// The expected half area over the shutter interval of a box that goes from (bmin0, bmax0) at t = 0 to
// (bmin1, bmax1) at t = 1.
TEMPLATED Float BVH_Motion<Float, Index>::MotionSA( const Vec3& bmin0, const Vec3& bmax0, const Vec3& bmin1, const Vec3& bmax1 )
{
	const Vec3 midMin = (bmin0 + bmin1) * Float( 0.5 ), midMax = (bmax0 + bmax1) * Float( 0.5 );
	// extent is linear in time and area quadratic, so Simpson's rule is exact: (A(0) + 4 A(1/2) + A(1)) / 6.
	return (SA( bmin0, bmax0 ) + 4 * SA( midMin, midMax ) + SA( bmin1, bmax1 )) * Float( 1.0 / 6.0 );
}
TEMPLATED Float BVH_Motion<Float, Index>::MotionSA( const MotionBox& b ) { return MotionSA( -b.b0.negMin, b.b0.bmax, -b.b1.negMin, b.b1.bmax ); }

// SAH cost with the expected node areas; equal to BVH::SAHCost for geometry that does not move.
TEMPLATED Float BVH_Motion<Float, Index>::SAHCost( const Index nodeIdx ) const
{
	BVH_FATAL_ERROR_IF( bvhNode == 0, "BVH_Motion::SAHCost( .. ), bvhNode == 0." );
	return tinybvh_sah_cost<Float>( bvhNode, nodeIdx, c_int, c_trav, []( const BVHNode& n ) { return MotionSA( n ); }, "BVH_Motion::SAHCost( .. ), tree too deep." );
}

// The vertices of a triangle at time t1 = 1 - t0, interpolated like the node boxes.
TEMPLATED void BVH_Motion<Float, Index>::TriVerts( const Index prim, const Float t0, const Float t1, Vec3& v0, Vec3& v1, Vec3& v2 ) const
{
	Index i0, i1, i2;
	tinybvh_tri_indices( vertIdx, prim, i0, i1, i2 );
	v0 = tinybvh_motion_lerp( tinybvh_xyz( verts0[i0] ), tinybvh_xyz( verts1[i0] ), t0, t1 );
	v1 = tinybvh_motion_lerp( tinybvh_xyz( verts0[i1] ), tinybvh_xyz( verts1[i1] ), t0, t1 );
	v2 = tinybvh_motion_lerp( tinybvh_xyz( verts0[i2] ), tinybvh_xyz( verts1[i2] ), t0, t1 );
}

TEMPLATED int32_t BVH_Motion<Float, Index>::Intersect( Ray& ray ) const
{
	VALIDATE_RAY( ray );
	OCTANT_DISPATCH( IntersectOctant, ray )
}

// BVH traversal on the child boxes interpolated at the ray's time; the leaves interpolate their
// vertices with the same weights. Barycentrics refer to the triangle at that time.
TEMPLATED PER_OCTANT int32_t BVH_Motion<Float, Index>::IntersectOctant( Ray& ray ) const
{
	const BVHNode* node = &bvhNode[0], * stack[TINYBVH_STACK_SIZE];
	Index stackPtr = 0;
	Float cost = 0;
	const Float rox = ray.O.x * ray.rD.x;
	const Float roy = ray.O.y * ray.rD.y;
	const Float roz = ray.O.z * ray.rD.z;
	const Float t1 = tinybvh_clamp( (Float)ray.time, Float( 0 ), Float( 1 ) ), t0 = 1 - t1;
	while (1)
	{
		cost += c_trav;
		if (node->isLeaf()) ISUNLIKELY
		{
			for (Index i = 0; i < node->triCount; i++, cost += c_int)
			{
				const Index pi = primIdx[node->leftFirst + i];
				Vec3 v0, v1, v2;
				TriVerts( pi, t0, t1, v0, v1, v2 );
				IntersectTri( ray, pi, v0, v1, v2 );
			}
			if (stackPtr == 0) break; else node = stack[--stackPtr];
			continue;
		}
		const BVHNode* child1 = &bvhNode[node->leftFirst], * child2 = &bvhNode[node->leftFirst + 1];
		const Vec3 min1 = tinybvh_motion_lerp( child1->aabbMin0, child1->aabbMin1, t0, t1 );
		const Vec3 max1 = tinybvh_motion_lerp( child1->aabbMax0, child1->aabbMax1, t0, t1 );
		const Vec3 min2 = tinybvh_motion_lerp( child2->aabbMin0, child2->aabbMin1, t0, t1 );
		const Vec3 max2 = tinybvh_motion_lerp( child2->aabbMax0, child2->aabbMax1, t0, t1 );
		Float dist1 = bvh_far<Float>, dist2 = bvh_far<Float>;
		SLAB_TEST_TWO_BOXES( min1, max1, min2, max2 );
		if (dist1 > dist2) { tinybvh_swap( dist1, dist2 ); tinybvh_swap( child1, child2 ); }
		if (dist1 == bvh_far<Float> /* missed both child nodes */)
		{
			if (stackPtr == 0) break; else node = stack[--stackPtr];
		}
		else /* hit at least one node */
		{
			node = child1; /* continue with the nearest */
			if (dist2 != bvh_far<Float>) stack[stackPtr++] = child2; /* push far child */
		}
	}
	return (int32_t)cost;
}

TEMPLATED void BVH_Motion<Float, Index>::IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads ) const { tinybvh_intersect_batch( *this, rays, count, maxThreads ); }
TEMPLATED void BVH_Motion<Float, Index>::IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads ) const { tinybvh_occluded_batch( *this, rays, count, occluded, maxThreads ); }

TEMPLATED bool BVH_Motion<Float, Index>::IsOccluded( const Ray& ray ) const
{
	VALIDATE_RAY( ray );
	OCTANT_DISPATCH( IsOccludedOctant, ray )
}

TEMPLATED PER_OCTANT bool BVH_Motion<Float, Index>::IsOccludedOctant( const Ray& ray ) const
{
	const BVHNode* node = &bvhNode[0], * stack[TINYBVH_STACK_SIZE];
	Index stackPtr = 0;
	const Float rox = ray.O.x * ray.rD.x;
	const Float roy = ray.O.y * ray.rD.y;
	const Float roz = ray.O.z * ray.rD.z;
	const Float t1 = tinybvh_clamp( (Float)ray.time, Float( 0 ), Float( 1 ) ), t0 = 1 - t1;
	while (1)
	{
		if (node->isLeaf()) ISUNLIKELY
		{
			for (Index i = 0; i < node->triCount; i++)
			{
				const Index pi = primIdx[node->leftFirst + i];
				Vec3 v0, v1, v2;
				TriVerts( pi, t0, t1, v0, v1, v2 );
				if (TriOccludes( ray, pi, v0, v1, v2 )) return true;
			}
			if (stackPtr == 0) break; else node = stack[--stackPtr];
			continue;
		}
		const BVHNode* child1 = &bvhNode[node->leftFirst], * child2 = &bvhNode[node->leftFirst + 1];
		const Vec3 min1 = tinybvh_motion_lerp( child1->aabbMin0, child1->aabbMin1, t0, t1 );
		const Vec3 max1 = tinybvh_motion_lerp( child1->aabbMax0, child1->aabbMax1, t0, t1 );
		const Vec3 min2 = tinybvh_motion_lerp( child2->aabbMin0, child2->aabbMin1, t0, t1 );
		const Vec3 max2 = tinybvh_motion_lerp( child2->aabbMax0, child2->aabbMax1, t0, t1 );
		Float dist1 = bvh_far<Float>, dist2 = bvh_far<Float>;
		SLAB_TEST_TWO_BOXES( min1, max1, min2, max2 );
		if (dist1 > dist2) { tinybvh_swap( dist1, dist2 ); tinybvh_swap( child1, child2 ); }
		if (dist1 == bvh_far<Float> /* missed both child nodes */)
		{
			if (stackPtr == 0) break; else node = stack[--stackPtr];
		}
		else /* hit at least one node */
		{
			node = child1; /* continue with the nearest */
			if (dist2 != bvh_far<Float>) stack[stackPtr++] = child2; /* push far child */
		}
	}
	return false;
}

// H-PLOC builder: "H-PLOC: Hierarchical Parallel Locally-Ordered Clustering for Bounding Volume
// Hierarchy Construction", Benthin et al., HPG 2024. Scalar version, for BVH quality comparisons.
TEMPLATED void BVH<Float, Index>::BuildHPLOC()
{
	constexpr uint32_t RADIUS = 8, THRESHOLD = 16; // search radius; merging threshold (half wave size)
	constexpr Index NONE = ~(Index)0;
	const Index N = triCount;
	BVH_FATAL_ERROR_IF( N == 0, "BVH::BuildHPLOC( .. ), primCount == 0." );
	BVHNode* tree = (BVHNode*)AlignedAlloc( 2 * (size_t)N * sizeof( BVHNode ) ); // leaves, then inner nodes
	uint32_t* key = (uint32_t*)AlignedAlloc( 2 * (size_t)N * sizeof( uint32_t ) ); // low, high code words
	uint64_t* delta = (uint64_t*)AlignedAlloc( (size_t)N * sizeof( uint64_t ) );
	Index* cluster = (Index*)AlignedAlloc( 4 * (size_t)N * sizeof( Index ) );
	Index* parent = cluster + 2 * N, * listSize = cluster + 3 * N;
	// 1. 63-bit Morton codes of the fragment centroids, sorted by two stable 32-bit radix sorts.
	const Vec3 rootMin = bvhNode[0].aabbMin, ext = bvhNode[0].aabbMax - rootMin;
	for (Index i = 0; i < N; i++)
	{
		const Fragment& f = fragment[i];
		const Vec3 c = (f.bmin + f.bmax) * Float( 0.5 ) - rootMin;
		uint32_t q[3]; // 21 bits per axis
		for (int a = 0; a < 3; a++) q[a] = ext[a] > 0 ? (uint32_t)tinybvh_clamp( c[a] / ext[a] * Float( 0x1fffff ), Float( 0 ), Float( 0x1fffff ) ) : 0;
		uint64_t code = 0;
		for (uint32_t b = 0; b < 21; b++) code |= (uint64_t)((q[0] >> b & 1) | (q[1] >> b & 1) << 1 | (q[2] >> b & 1) << 2) << (3 * b);
		key[i] = (uint32_t)code, key[N + i] = (uint32_t)(code >> 32), cluster[N + i] = i;
		tree[i].aabbMin = f.bmin, tree[i].aabbMax = f.bmax;
	}
	RadixSort( cluster + N, cluster + 2 * N, key, N ); // low word first; the sort is stable, so
	RadixSort( cluster + 2 * N, cluster, key + N, N ); // sorting by the high word completes it.
	for (Index i = 0; i + 1 < N; i++)
	{
		// LBVH split metric between Morton order neighbors; equal codes fall back to the positions.
		const Index a = cluster[i], b = cluster[i + 1];
		const uint64_t d = (key[a] ^ key[b]) | (uint64_t)(key[N + a] ^ key[N + b]) << 32;
		delta[i] = d ? d : (uint64_t)(i ^ (i + 1));
	}
	// 2. Bottom-up LBVH traversal (Apetrei 2014), one leaf at a time.
	for (Index i = 0; i < N; i++) parent[i] = NONE, listSize[i] = 1;
	Index nodeCount = N;
	for (Index i = 0; i < N; i++)
	{
		Index L = i, R = i, split;
		while (L > 0 || R < N - 1)
		{
			if (L == 0 || (R < N - 1 && delta[R] < delta[L - 1]))
			{
				const Index other = parent[R]; // left child of the node split at R | R + 1
				parent[R] = L, split = R + 1;
				if (other == NONE) break; else R = other;
			}
			else
			{
				const Index other = parent[L - 1]; // right child of the node split at L - 1 | L
				parent[L - 1] = R, split = L;
				if (other == NONE) break; else L = other;
			}
			const Index leftSize = listSize[L], rightSize = listSize[split];
			Index* list = cluster + L;
			memmove( list + leftSize, cluster + split, rightSize * sizeof( Index ) );
			uint32_t n = (uint32_t)(leftSize + rightSize), threshold = (L == 0 && R == N - 1) ? 1 : THRESHOLD;
			while (n > threshold)
			{
				// nearest neighbors within RADIUS, by merged surface area.
				uint32_t nn[2 * THRESHOLD], m = 0;
				Float best[2 * THRESHOLD];
				for (uint32_t j = 0; j < n; j++) nn[j] = j + 1 < n ? j + 1 : j - 1, best[j] = bvh_far<Float>;
				for (uint32_t r = 1; r <= RADIUS && r < n; r++) for (uint32_t j = n - r; j-- > 0; )
				{
					const BVHNode& a = tree[list[j]], & b = tree[list[j + r]];
					const Float A = tinybvh_halfarea( tinybvh_max( a.aabbMax, b.aabbMax ) - tinybvh_min( a.aabbMin, b.aabbMin ) );
					if (A < best[j]) best[j] = A, nn[j] = j + r;
					if (A < best[j + r]) best[j + r] = A, nn[j + r] = j;
				}
				// mutual nearest neighbors merge; the new cluster takes the place of the first one.
				for (uint32_t j = 0; j < n; j++)
				{
					const uint32_t k = nn[j];
					if (nn[k] != j) list[m++] = list[j]; else if (j < k)
					{
						BVHNode& node = tree[nodeCount];
						node.aabbMin = tinybvh_min( tree[list[j]].aabbMin, tree[list[k]].aabbMin );
						node.aabbMax = tinybvh_max( tree[list[j]].aabbMax, tree[list[k]].aabbMax );
						node.leftFirst = list[j], node.triCount = list[k], list[m++] = nodeCount++;
					}
				}
				BVH_FATAL_ERROR_IF( m == n, "BVH::BuildHPLOC( .. ), no mutual nearest neighbors; NaN bounds?" );
				n = m;
			}
			listSize[L] = n;
		}
	}
	// 3. TinyBVH layout: root at 0, sibling pairs adjacent, children after their parent.
	Index* stack = cluster + N, stackPtr = 2, primPtr = 0; // (node, cluster) pairs
	stack[0] = 0, stack[1] = cluster[0], newNodePtr = 2;
	while (stackPtr > 0)
	{
		stackPtr -= 2;
		const Index dst = stack[stackPtr], src = stack[stackPtr + 1];
		BVHNode& node = bvhNode[dst];
		node.aabbMin = tree[src].aabbMin, node.aabbMax = tree[src].aabbMax;
		if (src < N) { node.leftFirst = primPtr, node.triCount = 1, primIdx[primPtr++] = fragment[src].primIdx; continue; }
		node.leftFirst = newNodePtr, node.triCount = 0;
		stack[stackPtr] = newNodePtr + 1, stack[stackPtr + 1] = tree[src].triCount; // right child
		stack[stackPtr + 2] = newNodePtr, stack[stackPtr + 3] = tree[src].leftFirst; // left child, first
		stackPtr += 4, newNodePtr += 2;
	}
	FinishBuild( newNodePtr, !settings.usePresplitting );
	bvhOverAabbs = false, threadedBuild = false;
	AlignedFree( tree ), AlignedFree( key ), AlignedFree( delta ), AlignedFree( cluster );
}

// DOBB_LUT implementation
// ----------------------------------------------------------------------------

// Proxy k-DOP axes: 3 coordinate axes, 6 edge diagonals, 4 cube-corner diagonals.
const bvhvec3 DOBB_LUT::proxyKDopAxes[DOBB_AXIS_COUNT] = {
	// coordinate axes
	bvhvec3( 1.0f, 0.0f, 0.0f ),
	bvhvec3( 0.0f, 1.0f, 0.0f ),
	bvhvec3( 0.0f, 0.0f, 1.0f ),
	// edge diagonals
	tinybvh_normalize( bvhvec3( 1.0f, 1.0f, 0.0f ) ),
	tinybvh_normalize( bvhvec3( 1.0f, -1.0f, 0.0f ) ),
	tinybvh_normalize( bvhvec3( 1.0f, 0.0f, 1.0f ) ),
	tinybvh_normalize( bvhvec3( 1.0f, 0.0f, -1.0f ) ),
	tinybvh_normalize( bvhvec3( 0.0f, 1.0f, 1.0f ) ),
	tinybvh_normalize( bvhvec3( 0.0f, 1.0f, -1.0f ) ),
	// cube-corner diagonals, pointing towards the vertices of the unit cube
	tinybvh_normalize( bvhvec3( 1.0f, 1.0f, 1.0f ) ),
	tinybvh_normalize( bvhvec3( 1.0f, 1.0f, -1.0f ) ),
	tinybvh_normalize( bvhvec3( 1.0f, -1.0f, 1.0f ) ),
	tinybvh_normalize( bvhvec3( 1.0f, -1.0f, -1.0f ) ),
};

DOBB_LUT::Mat3f DOBB_LUT::GetRawEntry( const uint32_t rotIdx ) const
{
	// expand an indexed rotation into a float matrix.
	Mat3f ret;
	const Mat3i& rotMat = rotationLUT[rotIdx];
	for (uint32_t rowIdx = 0; rowIdx < 3; rowIdx++) for (uint32_t colIdx = 0; colIdx < 3; colIdx++)
		ret.m[rowIdx][colIdx] = rotationValueLUT[rotMat.m[rowIdx][colIdx]];
	return ret;
}

uint8_t DOBB_LUT::GetRotationForBasis( const bvhvec3( &basis )[3] ) const
{
	bvhvec3 axis;
	float angle;
	BasisToAxisAngle( basis, axis, angle );
	return axisAzimuthLUT[AxisAngleToCell( axis, angle )];
}

// Rodrigues' rotation formula, https://en.wikipedia.org/wiki/Rodrigues%27_rotation_formula.
// Axis must be normalized.
DOBB_LUT::Mat3f DOBB_LUT::RodriguesRotMat( const bvhvec3& axis, const float angle )
{
	const float cs = cosf( angle ), sn = sinf( angle ), oneMinusCos = 1 - cs;
	Mat3f ret;
	ret.m[0][0] = cs + oneMinusCos * axis.x * axis.x;
	ret.m[0][1] = oneMinusCos * axis.x * axis.y - sn * axis.z;
	ret.m[0][2] = oneMinusCos * axis.x * axis.z + sn * axis.y;
	ret.m[1][0] = oneMinusCos * axis.x * axis.y + sn * axis.z;
	ret.m[1][1] = cs + oneMinusCos * axis.y * axis.y;
	ret.m[1][2] = oneMinusCos * axis.y * axis.z - sn * axis.x;
	ret.m[2][0] = oneMinusCos * axis.x * axis.z - sn * axis.y;
	ret.m[2][1] = oneMinusCos * axis.y * axis.z + sn * axis.x;
	ret.m[2][2] = cs + oneMinusCos * axis.z * axis.z;
	return ret;
}

void DOBB_LUT::BuildRotationLUT()
{
	// rotations by i * delta, i = 1..m, in both directions, about each proxy axis.
	const float delta = DOBB_PI / (2.0f * DOBB_SMALL_M);
	Mat3f rawRotations[DOBB_ROTATION_COUNT];
	uint32_t rotationsIdx = 0;
	for (uint32_t axisIdx = 0; axisIdx < DOBB_AXIS_COUNT; axisIdx++) for (uint32_t i = 1; i <= DOBB_SMALL_M; i++)
	{
		rawRotations[rotationsIdx++] = RodriguesRotMat( proxyKDopAxes[axisIdx], i * delta );
		rawRotations[rotationsIdx++] = RodriguesRotMat( proxyKDopAxes[axisIdx], i * -delta );
	}
	// store each matrix entry as an index into a table of distinct values.
	uint8_t rotValUsed = 0;
	for (uint32_t rotIdx = 0; rotIdx < DOBB_ROTATION_COUNT; rotIdx++)
		for (uint32_t rowIdx = 0; rowIdx < 3; rowIdx++) for (uint32_t colIdx = 0; colIdx < 3; colIdx++)
		{
			const float currRawValue = rawRotations[rotIdx].m[rowIdx][colIdx];
			bool found = false;
			for (uint8_t rotValIdx = 0; rotValIdx < rotValUsed; rotValIdx++)
				if (fabsf( rotationValueLUT[rotValIdx] - currRawValue ) < 0.000001f)
				{
					found = true;
					rotationLUT[rotIdx].m[rowIdx][colIdx] = rotValIdx;
					break;
				}
			if (found) continue;
			BVH_FATAL_ERROR_IF( rotValUsed >= DOBB_MAX_ROTATION_VALUES, "DOBB_LUT::BuildRotationLUT(), more distinct rotation values than DOBB_MAX_ROTATION_VALUES." );
			rotationValueLUT[rotValUsed] = currRawValue;
			rotationLUT[rotIdx].m[rowIdx][colIdx] = rotValUsed++;
		}
}

void DOBB_LUT::BuildReprojectionLUT()
{
	// for each rotation and each signed local axis: the proxy planes to reproject with.
	for (uint32_t rotationIdx = 0; rotationIdx < DOBB_ROTATION_COUNT; rotationIdx++)
	{
		const Mat3f rotation = GetRawEntry( rotationIdx );
		for (uint32_t candidateRotAxisIdx = 0; candidateRotAxisIdx < 3; candidateRotAxisIdx++)
		{
			const bvhvec3 candidateAxis = rotation.Column( candidateRotAxisIdx );
			FindQuadSphereTriangle( candidateAxis, reprojectionLUT[rotationIdx][candidateRotAxisIdx * 2] );
			FindQuadSphereTriangle( -candidateAxis, reprojectionLUT[rotationIdx][candidateRotAxisIdx * 2 + 1] );
		}
	}
}

void DOBB_LUT::BasisToAxisAngle( const bvhvec3( &basis )[3], bvhvec3& axis, float& angle )
{
	// angle from the trace ("reverse Rodrigues").
	const float trace = basis[0].x + basis[1].y + basis[2].z;
	angle = acosf( tinybvh_clamp( (trace - 1.0f) * 0.5f, -1.0f, 1.0f ) );
	const float sinAngle = sinf( angle );
	if (sinAngle > 0.0001f)
	{
		// general case: axis from the antisymmetric part.
		axis = tinybvh_normalize( bvhvec3( basis[1].z - basis[2].y, basis[2].x - basis[0].z, basis[0].y - basis[1].x ) );
	}
	else if (angle < 1.0f)
	{
		// angle is roughly 0: the axis is arbitrary.
		axis = bvhvec3( 0.0f, 0.0f, 1.0f );
	}
	else
	{
		// angle is roughly PI: axis from the symmetric part.
		const float diagonal[3] = { basis[0].x, basis[1].y, basis[2].z };
		uint32_t largestIdx = 0;
		if (diagonal[1] > diagonal[largestIdx]) largestIdx = 1;
		if (diagonal[2] > diagonal[largestIdx]) largestIdx = 2;
		bvhvec3 components;
		components[largestIdx] = sqrtf( tinybvh_max( (diagonal[largestIdx] + 1.0f) * 0.5f, 0.0f ) );
		for (uint32_t componentIdx = 0; componentIdx < 3; componentIdx++)
		{
			if (componentIdx == largestIdx) continue;
			// m[largest][k] + m[k][largest]
			const float symmetricSum = basis[componentIdx][largestIdx] + basis[largestIdx][componentIdx];
			components[componentIdx] = symmetricSum / (4.0f * components[largestIdx]);
		}
		axis = tinybvh_normalize( components );
	}
}

uint32_t DOBB_LUT::ToBin( const float fraction, const uint32_t binCount )
{
	return (uint32_t)tinybvh_clamp( fraction * binCount, 0.0f, (float)(binCount - 1) );
}

uint32_t DOBB_LUT::AxisAngleToCell( const bvhvec3& axis, const float angle )
{
	// slot an (axis, angle) combination into the quantized cells.
	const float azimuth = atan2f( axis.y, axis.x );
	const float polar = acosf( tinybvh_clamp( axis.z, -1.0f, 1.0f ) );
	const uint32_t azimuthBin = ToBin( (azimuth + DOBB_PI) / (2.0f * DOBB_PI), AZIMUTH_BINS );
	const uint32_t polarBin = ToBin( polar / DOBB_PI, POLAR_BINS );
	const uint32_t angleBin = ToBin( angle / DOBB_PI, ANGLE_BINS );
	return (angleBin * POLAR_BINS + polarBin) * AZIMUTH_BINS + azimuthBin;
}

float DOBB_LUT::Similarity( const bvhvec3( &basis )[3], const uint32_t rotIdx ) const
{
	// absolute dot products of all axis pairs; the best permutation gives the similarity.
	const Mat3f rotMat = GetRawEntry( rotIdx );
	Mat3f dotMat;
	for (uint32_t i = 0; i < 3; i++)
	{
		const bvhvec3 r = rotMat.Column( i );
		for (uint32_t j = 0; j < 3; j++) dotMat.m[i][j] = fabsf( tinybvh_dot( r, basis[j] ) );
	}
	static const int perms[6][3] = { { 0, 1, 2 }, { 0, 2, 1 }, { 1, 0, 2 }, { 1, 2, 0 }, { 2, 0, 1 }, { 2, 1, 0 } };
	float maxSim = 0.0f;
	for (uint32_t i = 0; i < 6; i++)
		maxSim = tinybvh_max( maxSim, dotMat.m[0][perms[i][0]] + dotMat.m[1][perms[i][1]] + dotMat.m[2][perms[i][2]] );
	return maxSim;
}

uint8_t DOBB_LUT::BruteForceBestRotation( const bvhvec3( &basis )[3] ) const
{
	float bestSim = -1.0f;
	uint8_t bestRot = 0;
	for (uint8_t rotationIdx = 0; rotationIdx < DOBB_ROTATION_COUNT; rotationIdx++)
	{
		const float sim = Similarity( basis, rotationIdx );
		if (sim > bestSim) bestSim = sim, bestRot = rotationIdx;
	}
	return bestRot;
}

void DOBB_LUT::BuildAxisAzimuthLUT()
{
	// best rotation for the center of each (angle, polar, azimuth) cell.
	for (uint32_t angleBin = 0; angleBin < ANGLE_BINS; angleBin++)
		for (uint32_t polarBin = 0; polarBin < POLAR_BINS; polarBin++)
			for (uint32_t azimuthBin = 0; azimuthBin < AZIMUTH_BINS; azimuthBin++)
			{
				const float angle = (angleBin + 0.5f) / ANGLE_BINS * DOBB_PI;
				const float polar = (polarBin + 0.5f) / POLAR_BINS * DOBB_PI;
				const float azimuth = (azimuthBin + 0.5f) / AZIMUTH_BINS * 2.0f * DOBB_PI - DOBB_PI;
				const bvhvec3 axis( sinf( polar ) * cosf( azimuth ), sinf( polar ) * sinf( azimuth ), cosf( polar ) );
				const Mat3f cellRotation = RodriguesRotMat( axis, angle );
				const bvhvec3 basis[3] = { cellRotation.Column( 0 ), cellRotation.Column( 1 ), cellRotation.Column( 2 ) };
				const uint32_t cellIdx = (angleBin * POLAR_BINS + polarBin) * AZIMUTH_BINS + azimuthBin;
				axisAzimuthLUT[cellIdx] = BruteForceBestRotation( basis );
			}
}

// Each triangle of the quad sphere corresponds to a face center, an edge midpoint and
// a corner of the unit cube.
void DOBB_LUT::FindQuadSphereTriangle( const bvhvec3& direction, ReprojectionEntry& entry )
{
	// face center
	bvhvec3 faceCenter( 0.0f );
	uint8_t majorAxis = 0;
	if (fabsf( direction[1] ) > fabsf( direction[majorAxis] )) majorAxis = 1;
	if (fabsf( direction[2] ) > fabsf( direction[majorAxis] )) majorAxis = 2;
	faceCenter[majorAxis] = direction[majorAxis] >= 0.0f ? 1.0f : -1.0f;
	QuadSpherePointToProxyAxis( faceCenter, entry.axisIdx[0], entry.sign[0] );
	// cube corner
	bvhvec3 cubeCorner = faceCenter;
	const uint32_t minorAxisFirst = (majorAxis + 1) % 3, minorAxisSecond = (majorAxis + 2) % 3;
	const float minorAxisFirstSign = direction[minorAxisFirst] >= 0.0f ? 1.0f : -1.0f;
	const float minorAxisSecondSign = direction[minorAxisSecond] >= 0.0f ? 1.0f : -1.0f;
	cubeCorner[minorAxisFirst] = minorAxisFirstSign;
	cubeCorner[minorAxisSecond] = minorAxisSecondSign;
	QuadSpherePointToProxyAxis( cubeCorner, entry.axisIdx[1], entry.sign[1] );
	// edge midpoint
	bvhvec3 edgeMidPoint = faceCenter;
	if (fabsf( direction[minorAxisFirst] ) >= fabsf( direction[minorAxisSecond] ))
		edgeMidPoint[minorAxisFirst] = minorAxisFirstSign;
	else
		edgeMidPoint[minorAxisSecond] = minorAxisSecondSign;
	QuadSpherePointToProxyAxis( edgeMidPoint, entry.axisIdx[2], entry.sign[2] );
}

void DOBB_LUT::QuadSpherePointToProxyAxis( const bvhvec3& quadSpherePoint, uint8_t& axisIdx, int8_t& sign )
{
	const bvhvec3 pointDirection = tinybvh_normalize( quadSpherePoint );
	for (uint8_t proxyAxisIdx = 0; proxyAxisIdx < DOBB_AXIS_COUNT; proxyAxisIdx++)
	{
		const float alignment = tinybvh_dot( proxyKDopAxes[proxyAxisIdx], pointDirection );
		if (alignment > 0.999f) { axisIdx = proxyAxisIdx, sign = 1; return; }
		if (alignment < -0.999f) { axisIdx = proxyAxisIdx, sign = -1; return; }
	}
	BVH_FATAL_ERROR( "DOBB_LUT::QuadSpherePointToProxyAxis(), the point is not on a proxy axis." );
}

// BVH_DOBB implementation
// ----------------------------------------------------------------------------

TEMPLATED BVH_DOBB<Float, Index>::~BVH_DOBB()
{
	if (!ownBVH8) bvh8.ReleaseOwnership(); // clear out pointers we don't own.
	AlignedFree( dobbNode );
	AlignedFree( dobbTris );
}

TEMPLATED BVH_DOBB<Float, Index>::BVH_DOBB( BVH_DOBB&& other ) noexcept
{
	*this = other;
	// both objects now refer to the same buffers; only this one may release them.
	other.bvh8.ReleaseOwnership();
	other.dobbNode = 0;
	other.dobbTris = 0;
}

// forwarders

TEMPLATED void BVH_DOBB<Float, Index>::Build( const Slice& vertices, const Index* indices, const Index primCount )
{
	// a tree received through ConvertFrom is not ours to rebuild: drop the reference, start afresh.
	if (!ownBVH8) bvh8.DropReference( context ), ownBVH8 = true;
	BVH_FATAL_ERROR_IF( settings.useSpatialSplits, "BVH_DOBB::Build( .. ), spatial splits are not supported." );
	BVH_FATAL_ERROR_IF( settings.usePresplitting, "BVH_DOBB::Build( .. ), presplitting is not supported." );
	// propagate settings for this layout to the underlying layout
	this->PassSettingsTo( bvh8 ), this->PassSettingsTo( bvh8.bvh );
	// build the binary BVH: using settings
	bvh8.bvh.Build( vertices, indices, primCount );
	bvh8.bvh.Compact();
	// leaves with at most 2 triangles (a no-op if that is already true)
	Quadify();
	// build 8-wide BVH using SAH-optimal widening
	bvh8.leafPrimLimit = 2;
	bvh8.ConvertFrom( bvh8.bvh );
	// create the oriented tree
	ConvertFrom( bvh8 );
}

// Quadify: split leaves until they hold at most 2 triangles. The first triangle of a leaf
// is paired with the triangle that minimizes the surface area of the pair's AABB.
TEMPLATED void BVH_DOBB<Float, Index>::Quadify()
{
	BVH& bvh2 = bvh8.bvh;
	// room for the new nodes: a leaf of n > 2 triangles becomes ceil( n / 2 ) leaves. Builds without
	// spatial splits allocate 2 nodes per triangle, which always suffices.
	Index extra = 0;
	for (Index i = 0; i < bvh2.usedNodes; i++)
		if (i != 1 && bvh2.bvhNode[i].isLeaf() && bvh2.bvhNode[i].triCount > 2) extra += 2 * ((bvh2.bvhNode[i].triCount + 1) / 2 - 1);
	BVH_FATAL_ERROR_IF( bvh2.usedNodes + extra > bvh2.allocatedNodes, "BVH_DOBB::Quadify(), the node pool has no room for the split leaves." );
	Index stack[DOBB_STACK_SIZE], stackIdx = 0;
	stack[stackIdx++] = 0;
	while (stackIdx > 0)
	{
		typename BVH::BVHNode& currNode = bvh2.bvhNode[stack[--stackIdx]];
		if (currNode.triCount <= 2)
		{
			// interior node, or leaf with at most 2 triangles: nothing to split.
			if (currNode.isLeaf()) continue;
			BVH_FATAL_ERROR_IF( stackIdx + 2 > DOBB_STACK_SIZE, "BVH_DOBB::Quadify(), stack overflow; the tree is too deep." );
			stack[stackIdx++] = currNode.leftFirst, stack[stackIdx++] = currNode.leftFirst + 1;
			continue;
		}
		// leaf with more than 2 triangles: bounds of the first triangle
		const Index firstTri = currNode.leftFirst;
		Index i0, i1, i2;
		GET_PRIM_INDICES_I0_I1_I2( bvh2, bvh2.primIdx[firstTri] );
		const bvhvec3 vert0 = tinybvh_xyz( bvh2.verts[i0] ), vert1 = tinybvh_xyz( bvh2.verts[i1] ), vert2 = tinybvh_xyz( bvh2.verts[i2] );
		const bvhvec3 firstTriMin = tinybvh_min( vert0, tinybvh_min( vert1, vert2 ) );
		const bvhvec3 firstTriMax = tinybvh_max( vert0, tinybvh_max( vert1, vert2 ) );
		// find the best partner
		float minSA = BVH_FAR;
		Index minPairIdx = firstTri + 1;
		for (Index candidateIdx = firstTri + 1; candidateIdx < firstTri + currNode.triCount; candidateIdx++)
		{
			GET_PRIM_INDICES_I0_I1_I2( bvh2, bvh2.primIdx[candidateIdx] );
			const bvhvec3 candidateVert0 = tinybvh_xyz( bvh2.verts[i0] ), candidateVert1 = tinybvh_xyz( bvh2.verts[i1] ), candidateVert2 = tinybvh_xyz( bvh2.verts[i2] );
			const bvhvec3 extent =
				tinybvh_max( firstTriMax, tinybvh_max( candidateVert0, tinybvh_max( candidateVert1, candidateVert2 ) ) ) -
				tinybvh_min( firstTriMin, tinybvh_min( candidateVert0, tinybvh_min( candidateVert1, candidateVert2 ) ) );
			const float candidateSA = tinybvh_halfarea( extent );
			if (candidateSA < minSA) minSA = candidateSA, minPairIdx = candidateIdx;
		}
		// move the partner next to the first triangle
		tinybvh_swap( bvh2.primIdx[firstTri + 1], bvh2.primIdx[minPairIdx] );
		// split: left = the pair, right = the remainder; same scheme as BVH::SplitLeafs
		const Index leftIdx = bvh2.newNodePtr;
		typename BVH::BVHNode& left = bvh2.bvhNode[leftIdx], & right = bvh2.bvhNode[leftIdx + 1];
		left = currNode, right = currNode;
		left.triCount = 2, right.triCount = currNode.triCount - 2;
		right.leftFirst = currNode.leftFirst + 2;
		currNode.leftFirst = leftIdx, currNode.triCount = 0;
		bvh2.newNodePtr += 2;
		// the remainder may need further splitting
		stack[stackIdx++] = leftIdx + 1;
	}
	bvh2.usedNodes = bvh2.newNodePtr, bvh2.leafsSplit = 2;
	bvh2.Refit(); // the split nodes copied the bounds of their parent.
}

// Refit: extents only. Topology, slot layout and the per-node rotations stay as they are; the
// k-DOPs are recomputed from the current vertices and the child boxes requantized in each
// node's stored frame. Unlike BVH8_CPU::Refit, this does not convert again from the source.
TEMPLATED void BVH_DOBB<Float, Index>::Refit()
{
	BVH_FATAL_ERROR_IF( !refittable, "BVH_DOBB::Refit( .. ), refittable == false." );
	BVH_FATAL_ERROR_IF( dobbNode == 0, "BVH_DOBB::Refit( .. ), dobbNode == 0." );
	BVH_FATAL_ERROR_IF( hasHoles, "BVH_DOBB::Refit( .. ), bvh may have holes." );
	BVH_FATAL_ERROR_IF( bvh8.usedNodes == 0, "BVH_DOBB::Refit( .. ), the source MBVH is gone." );
	BVH_FATAL_ERROR_IF( !bvh8.bvh.verts, "BVH_DOBB::Refit( .. ), no vertex data." );
	BVH_FATAL_ERROR_IF( dobbTris == 0, "BVH_DOBB::Refit(), no triangle data; call Build or ConvertFrom first." );
	// pass 1: proxy k-DOPs, per MBVH node
	DOBBSidebandData* sideband = (DOBBSidebandData*)AlignedAlloc( bvh8.usedNodes * sizeof( DOBBSidebandData ) );
	for (int64_t nodeIdx = (int64_t)bvh8.usedNodes - 1; nodeIdx >= 0; nodeIdx--) CalcKDop( (Index)nodeIdx, sideband );
	// pass 2: top-down. Reproject the k-DOPs into each node's stored frame and requantize.
	Index stackBvhNodes[DOBB_STACK_SIZE], stackDobbNodes[DOBB_STACK_SIZE];
	stackBvhNodes[0] = 0, stackDobbNodes[0] = 0;
	Index stackIdx = 1;
	while (stackIdx > 0)
	{
		// pop the next (MBVH node, DOBB node) pair
		stackIdx--;
		const typename MBVH8::MBVHNode& currBvhNode = bvh8.mbvhNode[stackBvhNodes[stackIdx]];
		BVHNode& currDobbNode = dobbNode[stackDobbNodes[stackIdx]];
		bvhvec3 childMinPoint[8], childMaxPoint[8];
		ChildBoxes( currBvhNode, sideband, currDobbNode.Rotation(), childMinPoint, childMaxPoint );
		// quantization grid and quantized child bounds; slots, child base and rotation stay as they are
		QuantizeNode( currDobbNode, childMinPoint, childMaxPoint, currBvhNode.childCount );
		// interior children: their DOBB nodes follow the child base in slot order
		for (uint32_t childIdx = 0; childIdx < currBvhNode.childCount; childIdx++)
		{
			if (!(currDobbNode.iMask & (1u << childIdx))) continue;
			BVH_FATAL_ERROR_IF( stackIdx >= DOBB_STACK_SIZE, "BVH_DOBB::Refit( .. ), stack overflow; the tree is too deep." );
			stackBvhNodes[stackIdx] = currBvhNode.child[childIdx];
			stackDobbNodes[stackIdx++] = currDobbNode.ChildBaseIndex() + tinybvh_popc( currDobbNode.iMask & ((1u << childIdx) - 1) );
		}
	}
	// root bounds, for a TLAS over this BLAS
	aabbMin = bvhvec3( sideband[0].kDopNegExtents[0], sideband[0].kDopNegExtents[1], sideband[0].kDopNegExtents[2] );
	aabbMax = bvhvec3( sideband[0].kDopPosExtents[0], sideband[0].kDopPosExtents[1], sideband[0].kDopPosExtents[2] );
	// the triangle copies in dobbTris follow the moved vertices; order and count are unchanged,
	// so each triangle's index comes from its own v0.w.
	UpdateTriangleData( nullptr, usedTriBlocks / 3 );
	// cleanup
	AlignedFree( sideband );
}

TEMPLATED bool BVH_DOBB<Float, Index>::Save( const char* fileName )
{
	return this->SaveCache( fileName, *this, dobbNode, (size_t)usedNodes * sizeof( BVHNode ), dobbTris, (size_t)usedTriBlocks * 16 );
}

TEMPLATED bool BVH_DOBB<Float, Index>::Load( const char* fileName, const Index expectedTris )
{
	std::fstream s{ fileName, s.binary | s.in };
	if (!this->LoadCache( s, *this, expectedTris )) return false;
	this->ReadCacheBlock( s, dobbNode, (size_t)usedNodes * sizeof( BVHNode ) ), allocatedNodes = usedNodes;
	this->ReadCacheBlock( s, dobbTris, (size_t)usedTriBlocks * 16 ), allocatedTriBlocks = usedTriBlocks;
	bvh8.DropReference( context ); // holds raw file data: reset, don't free.
	ownBVH8 = true, refittable = false;
	return true;
}

// Convert an MBVH<8> with at most 3 triangles per leaf to the DOBB layout. Pass 1 builds
// proxy k-DOPs and candidate rotations bottom-up; pass 2 emits compressed nodes top-down.
// The frame B = (a0, a1, a2) of a leaf: that of its first triangle, unless its first two share an edge
// (a third, from an external MBVH, does not count).
TEMPLATED void BVH_DOBB<Float, Index>::LeafBasis( const typename MBVH8::MBVHNode& leaf, bvhvec3& a0, bvhvec3& a1, bvhvec3& a2 ) const
{
	bvhvec3 leafVerts[6];
	const uint32_t tris = leaf.triCount == 1 ? 1 : 2;
	for (uint32_t t = 0; t < tris; t++)
	{
		const Index prim = bvh8.bvh.primIdx[leaf.firstTri + t];
		Index i0, i1, i2; // for GET_PRIM_INDICES_I0_I1_I2
		GET_PRIM_INDICES_I0_I1_I2( bvh8.bvh, prim );
		leafVerts[3 * t] = tinybvh_xyz( bvh8.bvh.verts[i0] ), leafVerts[3 * t + 1] = tinybvh_xyz( bvh8.bvh.verts[i1] ), leafVerts[3 * t + 2] = tinybvh_xyz( bvh8.bvh.verts[i2] );
	}
	// find shared vertices; 6 = none
	uint32_t sharedVert1[2] = { 6, 6 }, sharedVert2[2] = { 6, 6 };
	if (tris == 2) for (uint32_t tri1VertIdx = 0; tri1VertIdx < 3; tri1VertIdx++)
		for (uint32_t tri2VertIdx = 3; tri2VertIdx < 6; tri2VertIdx++)
		{
			if (leafVerts[tri1VertIdx].x != leafVerts[tri2VertIdx].x ||
				leafVerts[tri1VertIdx].y != leafVerts[tri2VertIdx].y ||
				leafVerts[tri1VertIdx].z != leafVerts[tri2VertIdx].z) continue;
			if (sharedVert1[0] == 6) sharedVert1[0] = tri1VertIdx, sharedVert1[1] = tri2VertIdx;
			else if (tri1VertIdx != sharedVert1[0] && tri2VertIdx != sharedVert1[1]) sharedVert2[0] = tri1VertIdx, sharedVert2[1] = tri2VertIdx;
		}
	if (sharedVert2[0] == 6) { CalcBasisVectorsFromTri( leafVerts, a0, a1, a2 ); return; } // no shared edge
	// shared edge: order the 4 vertices so the shared edge is in slots 1 and 2
	bvhvec3 tmpLeafVerts[6];
	memcpy( tmpLeafVerts, leafVerts, sizeof( leafVerts ) );
	for (uint32_t i = 0; i < 3; i++)
	{
		if (i != sharedVert1[0] && i != sharedVert2[0]) leafVerts[0] = tmpLeafVerts[i];
		if (i == sharedVert1[0]) leafVerts[1] = tmpLeafVerts[i];
		if (i == sharedVert2[0]) leafVerts[2] = tmpLeafVerts[i];
	}
	for (uint32_t i = 3; i < 6; i++)
		if (i != sharedVert1[1] && i != sharedVert2[1]) leafVerts[3] = tmpLeafVerts[i];
	// a0 and a1 from the unshared vertices to a vertex on the shared edge; their lengths don't matter.
	a0 = tinybvh_normalize( leafVerts[0] - leafVerts[1] );
	a1 = leafVerts[3] - leafVerts[1];
	a2 = tinybvh_normalize( tinybvh_cross( a0, a1 ) );
	a1 = tinybvh_normalize( tinybvh_cross( a2, a0 ) ); // normalized for safety
}

TEMPLATED void BVH_DOBB<Float, Index>::ConvertFrom( const MBVH8& original )
{
	// an external tree is referenced, not copied: bvh8 then isn't ours to delete.
	if (&original != &bvh8)
	{
		if (ownBVH8) bvh8 = MBVH8( context ); else bvh8.DropReference( context );
		bvh8.ReferenceFrom( original );
		ownBVH8 = false;
	}
	BVH_FATAL_ERROR_IF( bvh8.usedNodes == 0, "BVH_DOBB::ConvertFrom( .. ), source MBVH is empty." );
	BVH_FATAL_ERROR_IF( bvh8.mbvhNode[0].isLeaf(), "BVH_DOBB::ConvertFrom( .. ), root is a leaf (scene has 2 triangles or fewer)." );
	BVH_FATAL_ERROR_IF( bvh8.mayHaveHoles(), "BVH_DOBB::ConvertFrom( .. ), source MBVH may have holes." );
	BVH_FATAL_ERROR_IF( bvh8.bvh.isOverAABBs(), "BVH_DOBB::ConvertFrom( .. ), source is a BVH over AABBs; triangles required." );
	BVH_FATAL_ERROR_IF( bvh8.bvh.isOriented(), "BVH_DOBB::ConvertFrom( .. ), source BVH was built with autoOrient; not supported." );
	// what the encoding and the passes below require of the source
	for (Index nodeIdx = 0; nodeIdx < bvh8.usedNodes; nodeIdx++)
	{
		const typename MBVH8::MBVHNode& node = bvh8.mbvhNode[nodeIdx];
		// a node slot holds up to 3 triangles ('meta' counts them in unary)
		BVH_FATAL_ERROR_IF( node.isLeaf() && node.triCount > 3, "BVH_DOBB::ConvertFrom( .. ), a leaf holds more than 3 triangles." );
		if (!node.isLeaf()) for (uint32_t childIdx = 0; childIdx < node.childCount; childIdx++)
			BVH_FATAL_ERROR_IF( node.child[childIdx] <= nodeIdx, "BVH_DOBB::ConvertFrom( .. ), a child precedes its parent in the node list." );
	}
	CopyBasePropertiesFrom( bvh8 );
	const DOBB_LUT& lut = GetLUT();
	// proxy k-DOPs and rotations, per MBVH node
	DOBBSidebandData* sideband = (DOBBSidebandData*)AlignedAlloc( bvh8.usedNodes * sizeof( DOBBSidebandData ) );
	// every interior MBVH node becomes one DOBB node
	Index nodesNeeded = 0;
	// pass 1: bottom-up; a child always has a higher index than its parent.
	for (int64_t nodeIdx = (int64_t)bvh8.usedNodes - 1; nodeIdx >= 0; nodeIdx--)
	{
		CalcKDop( (Index)nodeIdx, sideband );
		const typename MBVH8::MBVHNode& currNode = bvh8.mbvhNode[nodeIdx];
		if (currNode.isLeaf())
		{
			// leaf: the best rotation candidate for its frame B = (a0, a1, a2)
			bvhvec3 a0, a1, a2;
			LeafBasis( currNode, a0, a1, a2 );
			sideband[nodeIdx].rotation = lut.GetRotationForBasis( { a0, a1, a2 } );
			continue;
		}
		// internal node
		nodesNeeded++;
		// candidate rotation: that of the child with the largest AABB surface area
		float AABBSAMax = 0.0f;
		uint8_t candidateRotationIdx = 0;
		sideband[nodeIdx].AABBSASum = 0.0f;
		for (uint32_t childIdx = 0; childIdx < currNode.childCount; childIdx++)
		{
			const Index currChildIdx = currNode.child[childIdx];
			// child AABB from the coordinate axes of its k-DOP
			const float a = fabsf( sideband[currChildIdx].kDopPosExtents[0] - sideband[currChildIdx].kDopNegExtents[0] );
			const float b = fabsf( sideband[currChildIdx].kDopPosExtents[1] - sideband[currChildIdx].kDopNegExtents[1] );
			const float c = fabsf( sideband[currChildIdx].kDopPosExtents[2] - sideband[currChildIdx].kDopNegExtents[2] );
			const float childAABBSA = 2.0f * tinybvh_halfarea( bvhvec3( a, b, c ) );
			sideband[nodeIdx].AABBSASum += childAABBSA;
			if (childAABBSA > AABBSAMax) AABBSAMax = childAABBSA, candidateRotationIdx = sideband[currChildIdx].rotation;
		}
		sideband[nodeIdx].rotation = candidateRotationIdx;
	}
	// the encoding addresses BVHNode::CHILD_INDEX_BITS worth of nodes
	BVH_FATAL_ERROR_IF( nodesNeeded > BVHNode::CHILD_INDEX_MASK, "BVH_DOBB::ConvertFrom( .. ), too many nodes for the child index field." );
	// allocate nodes
	this->Reserve( dobbNode, allocatedNodes, nodesNeeded );
	// allocate temporary triangle index array
	Index* triPrim = (Index*)AlignedAlloc( idxCount * sizeof( Index ) );
	// pass 2: top-down. Interior children get consecutive output indices when their
	// parent is emitted; a node is written at its reserved index when popped.
	Index stackBvhNodes[DOBB_STACK_SIZE], stackDobbNodes[DOBB_STACK_SIZE];
	stackBvhNodes[0] = 0, stackDobbNodes[0] = 0;
	Index stackIdx = 1, dobbNodeIdx = 1, dobbTriIdx = 0;
	while (stackIdx > 0)
	{
		// pop the next (MBVH node, reserved DOBB node) pair
		stackIdx--;
		const Index currBvhIdx = stackBvhNodes[stackIdx], currDobbIdx = stackDobbNodes[stackIdx];
		const typename MBVH8::MBVHNode& currBvhNode = bvh8.mbvhNode[currBvhIdx];
		BVHNode& currDobbNode = dobbNode[currDobbIdx];
		memset( &currDobbNode, 0, sizeof( BVHNode ) );
		// child boxes in the candidate frame, and their summed surface area
		const uint8_t candidateRotationIdx = sideband[currBvhIdx].rotation;
		bvhvec3 childMinPoint[8], childMaxPoint[8];
		ChildBoxes( currBvhNode, sideband, candidateRotationIdx, childMinPoint, childMaxPoint );
		bool hasLeafSlot = false;
		float DOBBSASum = 0.0f;
		for (uint32_t childIdx = 0; childIdx < currBvhNode.childCount; childIdx++)
		{
			const float a = childMaxPoint[childIdx].x - childMinPoint[childIdx].x;
			const float b = childMaxPoint[childIdx].y - childMinPoint[childIdx].y;
			const float c = childMaxPoint[childIdx].z - childMinPoint[childIdx].z;
			DOBBSASum += 2 * (a * b + a * c + b * c);
			if (bvh8.mbvhNode[currBvhNode.child[childIdx]].isLeaf()) hasLeafSlot = true;
		}
		// rotation decision; without rotation, the child boxes are their exact AABBs
		const bool shouldBeAABB = forceInternalAABB && !hasLeafSlot;
		const bool rotate = !shouldBeAABB && DOBBSASum < DOBB_ALPHA * sideband[currBvhIdx].AABBSASum;
		const uint8_t chosenRotation = rotate ? candidateRotationIdx : (uint8_t)DOBB_AABB_ROTATION;
		if (!rotate) ChildBoxes( currBvhNode, sideband, DOBB_AABB_ROTATION, childMinPoint, childMaxPoint );
		// quantization grid and quantized child bounds
		QuantizeNode( currDobbNode, childMinPoint, childMaxPoint, currBvhNode.childCount );
		// fill the slots: interior children or leaf triangles
		Index currDobbNodeChildBaseIdx = 0, currDobbNodeInternalChildCount = 0, currDobbNodeTriCount = 0;
		for (uint32_t childIdx = 0; childIdx < currBvhNode.childCount; childIdx++)
		{
			const Index currChildIdx = currBvhNode.child[childIdx];
			const typename MBVH8::MBVHNode& currChild = bvh8.mbvhNode[currChildIdx];
			if (!currChild.isLeaf())
			{
				// interior child: reserve the next output node; the first one is the child base.
				BVH_FATAL_ERROR_IF( stackIdx >= DOBB_STACK_SIZE, "BVH_DOBB::ConvertFrom( .. ), stack overflow; the tree is too deep." );
				if (currDobbNodeInternalChildCount++ == 0) currDobbNodeChildBaseIdx = dobbNodeIdx;
				stackBvhNodes[stackIdx] = currChildIdx;
				stackDobbNodes[stackIdx++] = dobbNodeIdx++;
				currDobbNode.iMask |= (uint8_t)(1 << childIdx);
				currDobbNode.meta[childIdx] = (uint8_t)(0b00100000 | (24 + childIdx));
				continue;
			}
			// leaf child: append its triangles to this node's run in triPrim
			if (currDobbNodeTriCount == 0) currDobbNode.triBaseIndex = (uint32_t)dobbTriIdx;
			const uint8_t unaryTriCount = (uint8_t)((1u << currChild.triCount) - 1); // 1, 2 or 3 triangles
			currDobbNode.meta[childIdx] = (uint8_t)((unaryTriCount << 5) | currDobbNodeTriCount);
			currDobbNodeTriCount += currChild.triCount;
			for (Index triIdx = 0; triIdx < currChild.triCount; triIdx++)
				triPrim[dobbTriIdx++] = bvh8.bvh.primIdx[currChild.firstTri + triIdx];
		}
		currDobbNode.SetChildBaseIndexRotation( (uint32_t)currDobbNodeChildBaseIdx, chosenRotation );
	}
	usedNodes = dobbNodeIdx;
	UpdateTriangleData( triPrim, (uint32_t)dobbTriIdx );
	// cleanup
	AlignedFree( triPrim );
	AlignedFree( sideband );
}

// proxy k-DOP of one MBVH node: a leaf's over its vertices, an interior node's over its children (done first).
TEMPLATED void BVH_DOBB<Float, Index>::CalcKDop( const Index nodeIdx, DOBBSidebandData* sideband ) const
{
	DOBBSidebandData& entry = sideband[nodeIdx];
	for (uint32_t axisIdx = 0; axisIdx < DOBB_AXIS_COUNT; axisIdx++) entry.kDopPosExtents[axisIdx] = -BVH_FAR, entry.kDopNegExtents[axisIdx] = BVH_FAR;
	const typename MBVH8::MBVHNode& node = bvh8.mbvhNode[nodeIdx];
	if (node.isLeaf()) for (Index triIdx = 0; triIdx < node.triCount; triIdx++)
	{
		Index i0, i1, i2; // for GET_PRIM_INDICES_I0_I1_I2
		GET_PRIM_INDICES_I0_I1_I2( bvh8.bvh, bvh8.bvh.primIdx[node.firstTri + triIdx] );
		const bvhvec3 triVerts[3] = { tinybvh_xyz( bvh8.bvh.verts[i0] ), tinybvh_xyz( bvh8.bvh.verts[i1] ), tinybvh_xyz( bvh8.bvh.verts[i2] ) };
		for (uint32_t vertIdx = 0; vertIdx < 3; vertIdx++) for (uint32_t axisIdx = 0; axisIdx < DOBB_AXIS_COUNT; axisIdx++)
		{
			const float projection = tinybvh_dot( DOBB_LUT::proxyKDopAxes[axisIdx], triVerts[vertIdx] );
			entry.kDopNegExtents[axisIdx] = tinybvh_min( projection, entry.kDopNegExtents[axisIdx] );
			entry.kDopPosExtents[axisIdx] = tinybvh_max( projection, entry.kDopPosExtents[axisIdx] );
		}
	}
	else for (uint32_t childIdx = 0; childIdx < node.childCount; childIdx++)
	{
		const DOBBSidebandData& child = sideband[node.child[childIdx]];
		for (uint32_t axisIdx = 0; axisIdx < DOBB_AXIS_COUNT; axisIdx++)
		{
			entry.kDopNegExtents[axisIdx] = tinybvh_min( child.kDopNegExtents[axisIdx], entry.kDopNegExtents[axisIdx] );
			entry.kDopPosExtents[axisIdx] = tinybvh_max( child.kDopPosExtents[axisIdx], entry.kDopPosExtents[axisIdx] );
		}
	}
}

TEMPLATED void BVH_DOBB<Float, Index>::CalcBasisVectorsFromTri( const bvhvec3* triVerts, bvhvec3& a0, bvhvec3& a1, bvhvec3& a2 )
{
	// a0 and a1 are the two shorter edges, from the vertex they share.
	const bvhvec3 edges[3] = {
		triVerts[1] - triVerts[0], // (v0, v1) = e0
		triVerts[2] - triVerts[1], // (v1, v2) = e1
		triVerts[0] - triVerts[2]  // (v2, v0) = e2
	};
	const float lengthsSqd[3] = { tinybvh_dot( edges[0], edges[0] ), tinybvh_dot( edges[1], edges[1] ), tinybvh_dot( edges[2], edges[2] ) };
	uint32_t longestIdx = lengthsSqd[0] > lengthsSqd[1] ? 0 : 1;
	if (lengthsSqd[2] > lengthsSqd[longestIdx]) longestIdx = 2;
	const uint32_t midPointIdx = (longestIdx + 2) % 3;
	if (lengthsSqd[midPointIdx] < lengthsSqd[(midPointIdx + 2) % 3])
		a0 = edges[midPointIdx], a1 = -edges[(midPointIdx + 2) % 3];
	else
		a0 = -edges[(midPointIdx + 2) % 3], a1 = edges[midPointIdx];
	// orthonormal basis B
	a0 = tinybvh_normalize( a0 );
	a2 = tinybvh_normalize( tinybvh_cross( a0, a1 ) );
	a1 = tinybvh_normalize( tinybvh_cross( a2, a0 ) ); // normalized for safety
}

// child boxes of an MBVH node in the frame of rotationIdx, from the children's k-DOPs; for
// DOBB_AABB_ROTATION, the AABB part of the k-DOPs.
TEMPLATED void BVH_DOBB<Float, Index>::ChildBoxes( const typename MBVH8::MBVHNode& node, const DOBBSidebandData* sideband, const uint8_t rotationIdx, bvhvec3* childMinPoint, bvhvec3* childMaxPoint ) const
{
	if (rotationIdx == DOBB_AABB_ROTATION)
	{
		for (uint32_t childIdx = 0; childIdx < node.childCount; childIdx++)
		{
			const DOBBSidebandData& child = sideband[node.child[childIdx]];
			childMinPoint[childIdx] = bvhvec3( child.kDopNegExtents[0], child.kDopNegExtents[1], child.kDopNegExtents[2] );
			childMaxPoint[childIdx] = bvhvec3( child.kDopPosExtents[0], child.kDopPosExtents[1], child.kDopPosExtents[2] );
		}
		return;
	}
	const DOBB_LUT& lut = GetLUT();
	const DOBB_LUT::Mat3f rotation = lut.GetRawEntry( rotationIdx );
	const bvhvec3 rotatedAxes[6] = {
		rotation.Column( 0 ), -rotation.Column( 0 ),
		rotation.Column( 1 ), -rotation.Column( 1 ),
		rotation.Column( 2 ), -rotation.Column( 2 )
	};
	for (uint32_t childIdx = 0; childIdx < node.childCount; childIdx++)
	{
		const float* childNegExtents = sideband[node.child[childIdx]].kDopNegExtents;
		const float* childPosExtents = sideband[node.child[childIdx]].kDopPosExtents;
		// reproject the child's k-DOP onto each signed axis of the frame
		float rotatedAxesExtents[6];
		for (uint32_t rotatedAxesIdx = 0; rotatedAxesIdx < 6; rotatedAxesIdx++)
		{
			const DOBB_LUT::ReprojectionEntry& reprojection = lut.reprojectionLUT[rotationIdx][rotatedAxesIdx];
			// normals of the selected planes
			const bvhvec3 v0 = DOBB_LUT::proxyKDopAxes[reprojection.axisIdx[0]] * (float)reprojection.sign[0];
			const bvhvec3 v1 = DOBB_LUT::proxyKDopAxes[reprojection.axisIdx[1]] * (float)reprojection.sign[1];
			const bvhvec3 v2 = DOBB_LUT::proxyKDopAxes[reprojection.axisIdx[2]] * (float)reprojection.sign[2];
			// distances of the selected planes
			const float h0 = reprojection.sign[0] == 1 ? childPosExtents[reprojection.axisIdx[0]] : -childNegExtents[reprojection.axisIdx[0]];
			const float h1 = reprojection.sign[1] == 1 ? childPosExtents[reprojection.axisIdx[1]] : -childNegExtents[reprojection.axisIdx[1]];
			const float h2 = reprojection.sign[2] == 1 ? childPosExtents[reprojection.axisIdx[2]] : -childNegExtents[reprojection.axisIdx[2]];
			// apex point: intersection of the three planes
			const bvhvec3 c0 = tinybvh_cross( v1, v2 );
			const bvhvec3 apexPoint = (c0 * h0 + tinybvh_cross( v2, v0 ) * h1 + tinybvh_cross( v0, v1 ) * h2) / tinybvh_dot( v0, c0 );
			// axis extent: projection of the apex point onto the axis
			rotatedAxesExtents[rotatedAxesIdx] = tinybvh_dot( rotatedAxes[rotatedAxesIdx], apexPoint );
		}
		// even: extent along +axis (max), odd: extent along -axis (-min)
		childMinPoint[childIdx] = bvhvec3( -rotatedAxesExtents[1], -rotatedAxesExtents[3], -rotatedAxesExtents[5] );
		childMaxPoint[childIdx] = bvhvec3( rotatedAxesExtents[0], rotatedAxesExtents[2], rotatedAxesExtents[4] );
	}
}

TEMPLATED void BVH_DOBB<Float, Index>::QuantizeNode( BVHNode& node, const bvhvec3* childMinPoint, const bvhvec3* childMaxPoint, const uint32_t childCount ) const
{
	// quantization frame: union of the child boxes
	bvhvec3 minPoint( BVH_FAR ), maxPoint( -BVH_FAR );
	for (uint32_t childIdx = 0; childIdx < childCount; childIdx++)
	{
		minPoint = tinybvh_min( minPoint, childMinPoint[childIdx] );
		maxPoint = tinybvh_max( maxPoint, childMaxPoint[childIdx] );
	}
	// pad: the reprojection, the ray transform and the slab test round, which loses hits at faces and corners
	const bvhvec3 m = tinybvh_max( tinybvh_max( minPoint, -minPoint ), tinybvh_max( maxPoint, -maxPoint ) );
	const float pad = tinybvh_max( tinybvh_max( m.x, m.y ), m.z ) * DOBB_PAD;
	minPoint = minPoint - bvhvec3( pad ), maxPoint = maxPoint + bvhvec3( pad );
	node.nodeMinPoint = minPoint;
	float inverseScale[3]; // 2^-exponent, exact
	for (uint32_t axisIdx = 0; axisIdx < 3; axisIdx++)
	{
		const float extent = maxPoint[axisIdx] - minPoint[axisIdx];
		// guard against flat boxes
		int32_t exponent = extent > 0.0f ? (int32_t)ceilf( log2f( extent / 255.0f ) ) : -126;
		// clamp into float exponent range
		exponent = tinybvh_clamp( exponent, -126, 127 );
		// guard against ceil( log2f( .. ) ) rounding to an exponent that is too small
		if (exponent < 127 && ldexpf( 255.0f, exponent ) < extent) exponent++;
		node.exponent[axisIdx] = (uint8_t)(exponent + BVHNode::EXPONENT_BIAS);
		inverseScale[axisIdx] = ldexpf( 1.0f, -exponent );
	}
	// calculate the quantized bounds
	for (uint32_t childIdx = 0; childIdx < childCount; childIdx++)
	{
		// quantize, rounding outwards
		node.qLo[0][childIdx] = (uint8_t)tinybvh_clamp( floorf( (childMinPoint[childIdx][0] - pad - minPoint[0]) * inverseScale[0] ), 0.0f, 255.0f );
		node.qLo[1][childIdx] = (uint8_t)tinybvh_clamp( floorf( (childMinPoint[childIdx][1] - pad - minPoint[1]) * inverseScale[1] ), 0.0f, 255.0f );
		node.qLo[2][childIdx] = (uint8_t)tinybvh_clamp( floorf( (childMinPoint[childIdx][2] - pad - minPoint[2]) * inverseScale[2] ), 0.0f, 255.0f );
		node.qHi[0][childIdx] = (uint8_t)tinybvh_clamp( ceilf( (childMaxPoint[childIdx][0] + pad - minPoint[0]) * inverseScale[0] ), 0.0f, 255.0f );
		node.qHi[1][childIdx] = (uint8_t)tinybvh_clamp( ceilf( (childMaxPoint[childIdx][1] + pad - minPoint[1]) * inverseScale[1] ), 0.0f, 255.0f );
		node.qHi[2][childIdx] = (uint8_t)tinybvh_clamp( ceilf( (childMaxPoint[childIdx][2] + pad - minPoint[2]) * inverseScale[2] ), 0.0f, 255.0f );
	}
}

TEMPLATED void BVH_DOBB<Float, Index>::UpdateTriangleData( const Index* totalTriIndices, const uint32_t totalTriCount )
{
	const uint32_t requiredTriBlocks = totalTriCount * 3;
	if (dobbTris == 0 || requiredTriBlocks > allocatedTriBlocks)
	{
		BVH_FATAL_ERROR_IF( totalTriIndices == 0, "BVH_DOBB::UpdateTriangleData( .. ), no triangle data to update." );
		AlignedFree( dobbTris );
		dobbTris = (bvhvec4*)AlignedAlloc( requiredTriBlocks * sizeof( bvhvec4 ) );
		allocatedTriBlocks = requiredTriBlocks;
	}
	for (uint32_t leafTriIdx = 0; leafTriIdx < totalTriCount; leafTriIdx++)
	{
		bvhvec4* const triBlocks = dobbTris + (size_t)leafTriIdx * 3;
		// null when refitting: each triangle keeps its index in v0.w
		const Index primIdx = totalTriIndices ? totalTriIndices[leafTriIdx] : (Index)tinybvh_as_uint( triBlocks[2].w );
		Index i0, i1, i2;	// for GET_PRIM_INDICES_I0_I1_I2
		GET_PRIM_INDICES_I0_I1_I2( bvh8.bvh, primIdx );
		bvhvec4 vert0 = bvh8.bvh.verts[i0];
		const bvhvec4 vert1 = bvh8.bvh.verts[i1], vert2 = bvh8.bvh.verts[i2];
		triBlocks[0] = vert2 - vert0, triBlocks[1] = vert1 - vert0;
		vert0.w = tinybvh_as_float( (uint32_t)primIdx );
		triBlocks[2] = vert0;
	}
	usedTriBlocks = requiredTriBlocks;
}

TEMPLATED int32_t BVH_DOBB<Float, Index>::Intersect( Ray& ray ) const
{
	VALIDATE_RAY( ray );
	int32_t traversalSteps = 0;
	StackEntry nodeStack[DOBB_STACK_SIZE];
	uint32_t stackIdx = 0;
	nodeStack[stackIdx++] = { 0, -BVH_FAR };
	while (stackIdx > 0)
	{
		// skip entries behind the current hit
		const StackEntry entry = nodeStack[--stackIdx];
		if (entry.entryDistance >= ray.hit.t) continue;
		traversalSteps += (int32_t)c_trav;
		const BVHNode& currNode = dobbNode[entry.nodeIdx];
		// transform the ray to the node's frame
		Ray localRay;
		localRay.hit.t = ray.hit.t;
		const uint32_t rotationIdx = currNode.Rotation();
		if (rotationIdx != DOBB_AABB_ROTATION)
		{
			const DOBB_LUT::Mat3f rotation = GetLUT().GetRawEntry( rotationIdx );
			const Vec3 rotationX = rotation.Column( 0 );
			const Vec3 rotationY = rotation.Column( 1 );
			const Vec3 rotationZ = rotation.Column( 2 );
			localRay.O = Vec3( tinybvh_dot( rotationX, ray.O ), tinybvh_dot( rotationY, ray.O ), tinybvh_dot( rotationZ, ray.O ) );
			localRay.D = Vec3( tinybvh_dot( rotationX, ray.D ), tinybvh_dot( rotationY, ray.D ), tinybvh_dot( rotationZ, ray.D ) );
		}
		else localRay.O = ray.O, localRay.D = ray.D;
		localRay.rD = tinybvh_rcp( localRay.D );
		const float stepSize[3] = { currNode.StepSize( 0 ), currNode.StepSize( 1 ), currNode.StepSize( 2 ) };
		// intersect the child boxes; hit slots are insertion-sorted by entry distance
		float slotDistance[8];
		uint32_t sortedSlots[8], sortedCount = 0;
		uint32_t remainingSlots = currNode.OccupiedMask();
		while (remainingSlots)
		{
			const uint32_t slot = tinybvh_ctz( remainingSlots );
			remainingSlots &= remainingSlots - 1;
			const bvhvec3 slotMinPoint = currNode.nodeMinPoint + bvhvec3( currNode.qLo[0][slot] * stepSize[0], currNode.qLo[1][slot] * stepSize[1], currNode.qLo[2][slot] * stepSize[2] );
			const bvhvec3 slotMaxPoint = currNode.nodeMinPoint + bvhvec3( currNode.qHi[0][slot] * stepSize[0], currNode.qHi[1][slot] * stepSize[1], currNode.qHi[2][slot] * stepSize[2] );
			const float entryDistance = tinybvh_intersect_aabb( localRay, slotMinPoint, slotMaxPoint );
			if (!(entryDistance < BVH_FAR)) continue;
			slotDistance[slot] = entryDistance;
			uint32_t insertPos = sortedCount++;
			while (insertPos > 0 && slotDistance[sortedSlots[insertPos - 1]] > entryDistance)
				sortedSlots[insertPos] = sortedSlots[insertPos - 1], insertPos--;
			sortedSlots[insertPos] = slot;
		}
		// leaf hits, nearest first
		for (uint32_t sortedIdx = 0; sortedIdx < sortedCount; sortedIdx++)
		{
			const uint32_t slot = sortedSlots[sortedIdx];
			if (currNode.iMask & (1u << slot)) continue;
			if (slotDistance[slot] >= ray.hit.t) break; // sorted: all remaining are farther.
			const uint32_t firstTri = currNode.triBaseIndex + (currNode.meta[slot] & 31);
			const uint32_t slotTriCount = tinybvh_popc( currNode.meta[slot] >> 5 );
			for (uint32_t triIdx = 0; triIdx < slotTriCount; triIdx++)
				IntersectDOBBTri( ray, firstTri + triIdx );
		}
		// interior hits, farthest first, so the nearest ends on top of the stack
		for (uint32_t sortedIdx = sortedCount; sortedIdx-- > 0; )
		{
			const uint32_t slot = sortedSlots[sortedIdx];
			if (!(currNode.iMask & (1u << slot))) continue;
			if (slotDistance[slot] >= ray.hit.t) continue; // behind a leaf hit from this node.
			nodeStack[stackIdx++] = { currNode.ChildBaseIndex() + tinybvh_popc( currNode.iMask & ((1u << slot) - 1) ), slotDistance[slot] };
		}
	}
	return traversalSteps;
}

TEMPLATED void BVH_DOBB<Float, Index>::IntersectDOBBTri( Ray& ray, const uint32_t dobbTriIdx ) const
{
	const bvhvec4* const triBlocks = dobbTris + (size_t)dobbTriIdx * 3;
	// e2, e1, v0 are the names MOLLER_TRUMBORE_TEST uses.
	const bvhvec3 e2 = tinybvh_xyz( triBlocks[0] ), e1 = tinybvh_xyz( triBlocks[1] ), v0 = tinybvh_xyz( triBlocks[2] );
	MOLLER_TRUMBORE_TEST( ray.hit.t, return );
	const Index primIdx = (Index)tinybvh_as_uint( triBlocks[2].w );
	if (opmap && !tinybvh_opmap_opaque( opmap, opmapN, primIdx, tinybvh_opmap_index( u, v, opmapN ) )) return;
	ray.hit.t = t, ray.hit.u = u, ray.hit.v = v;
	ray.SetHitPrim( primIdx );
}

TEMPLATED void BVH_DOBB<Float, Index>::IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads ) const { tinybvh_intersect_batch( *this, rays, count, maxThreads ); }
TEMPLATED void BVH_DOBB<Float, Index>::IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads ) const { tinybvh_occluded_batch( *this, rays, count, occluded, maxThreads ); }

TEMPLATED bool BVH_DOBB<Float, Index>::IsOccluded( const Ray& ray ) const
{
	VALIDATE_RAY( ray );
	uint32_t nodeStack[DOBB_STACK_SIZE], stackIdx = 0;
	nodeStack[stackIdx++] = 0;
	while (stackIdx > 0)
	{
		const BVHNode& currNode = dobbNode[nodeStack[--stackIdx]];
		// transform the ray to the node's frame
		Ray localRay;
		localRay.hit.t = ray.hit.t;
		const uint32_t rotationIdx = currNode.Rotation();
		if (rotationIdx != DOBB_AABB_ROTATION)
		{
			const DOBB_LUT::Mat3f rotation = GetLUT().GetRawEntry( rotationIdx );
			const Vec3 rotationX = rotation.Column( 0 );
			const Vec3 rotationY = rotation.Column( 1 );
			const Vec3 rotationZ = rotation.Column( 2 );
			localRay.O = Vec3( tinybvh_dot( rotationX, ray.O ), tinybvh_dot( rotationY, ray.O ), tinybvh_dot( rotationZ, ray.O ) );
			localRay.D = Vec3( tinybvh_dot( rotationX, ray.D ), tinybvh_dot( rotationY, ray.D ), tinybvh_dot( rotationZ, ray.D ) );
		}
		else localRay.O = ray.O, localRay.D = ray.D;
		localRay.rD = tinybvh_rcp( localRay.D );
		const float stepSize[3] = { currNode.StepSize( 0 ), currNode.StepSize( 1 ), currNode.StepSize( 2 ) };
		// intersect the child boxes; the children can be visited in any order
		uint32_t hitMask = 0;
		uint32_t remainingSlots = currNode.OccupiedMask();
		while (remainingSlots)
		{
			const uint32_t slot = tinybvh_ctz( remainingSlots );
			remainingSlots &= remainingSlots - 1;
			const bvhvec3 slotMinPoint = currNode.nodeMinPoint + bvhvec3( currNode.qLo[0][slot] * stepSize[0], currNode.qLo[1][slot] * stepSize[1], currNode.qLo[2][slot] * stepSize[2] );
			const bvhvec3 slotMaxPoint = currNode.nodeMinPoint + bvhvec3( currNode.qHi[0][slot] * stepSize[0], currNode.qHi[1][slot] * stepSize[1], currNode.qHi[2][slot] * stepSize[2] );
			if (tinybvh_intersect_aabb( localRay, slotMinPoint, slotMaxPoint ) < BVH_FAR) hitMask |= 1 << slot;
		}
		uint32_t leafHitMask = hitMask & ~(uint32_t)currNode.iMask;
		uint32_t internalHitMask = hitMask & currNode.iMask;
		// leaf hits
		while (leafHitMask)
		{
			const uint32_t slot = tinybvh_ctz( leafHitMask );
			leafHitMask &= leafHitMask - 1;
			const uint32_t firstTri = currNode.triBaseIndex + (currNode.meta[slot] & 31);
			const uint32_t slotTriCount = tinybvh_popc( currNode.meta[slot] >> 5 );
			for (uint32_t triIdx = 0; triIdx < slotTriCount; triIdx++)
				if (IsOccludedDOBBTri( ray, firstTri + triIdx )) return true;
		}
		// interior hits
		while (internalHitMask)
		{
			const uint32_t slot = tinybvh_ctz( internalHitMask );
			internalHitMask &= internalHitMask - 1;
			nodeStack[stackIdx++] = currNode.ChildBaseIndex() + tinybvh_popc( currNode.iMask & ((1u << slot) - 1) );
		}
	}
	return false;
}

TEMPLATED bool BVH_DOBB<Float, Index>::IsOccludedDOBBTri( const Ray& ray, const uint32_t dobbTriIdx ) const
{
	const bvhvec4* const triBlocks = dobbTris + (size_t)dobbTriIdx * 3;
	// e2, e1, v0 are the names MOLLER_TRUMBORE_TEST uses.
	const bvhvec3 e2 = tinybvh_xyz( triBlocks[0] ), e1 = tinybvh_xyz( triBlocks[1] ), v0 = tinybvh_xyz( triBlocks[2] );
	MOLLER_TRUMBORE_TEST( ray.hit.t, return false );
	if (!opmap) return true;
	const Index primIdx = (Index)tinybvh_as_uint( triBlocks[2].w );
	return tinybvh_opmap_opaque( opmap, opmapN, primIdx, tinybvh_opmap_index( u, v, opmapN ) );
}

} // namespace impl

#ifdef BVH_USEAVX
// BVH_Motion construction, AVX.
static TINYBVH_FORCEINLINE __m128 tinybvh_motion_centroid4( const __m256 k0, const __m256 k1 )
{
	const __m128 c = _mm_unpackhi_ps( _mm256_castps256_ps128( k0 ), _mm256_extractf128_ps( k0, 1 ) ); // .., .., cx, cy
	return _mm_shuffle_ps( c, _mm256_castps256_ps128( k1 ), _MM_SHUFFLE( 3, 3, 3, 2 ) ); // cx, cy, cz, cz
}
template <> void impl::BVH_Motion<float, uint32_t>::BinPrims( const MotionBox* p, const uint32_t count, const bvhvec3& binMin,
	const bvhvec3& scale, MotionBox* bin, uint32_t* binCount )
{
	const __m128 bmin4 = _mm_setr_ps( binMin.x, binMin.y, binMin.z, 0 ), scale4 = _mm_setr_ps( scale.x, scale.y, scale.z, 0 );
	const __m128i lastBin = _mm_set1_epi32( MOTIONBVHBINS - 1 ), axisBase = _mm_setr_epi32( 0, MOTIONBVHBINS, 2 * MOTIONBVHBINS, 0 );
	int32_t b[4];
	for (uint32_t i = 0; i < count; i++)
	{
		const __m256 k0 = tinybvh_load8( &p[i].b0 ), k1 = tinybvh_load8( &p[i].b1 );
		const __m128i bi = _mm_cvttps_epi32( _mm_mul_ps( _mm_sub_ps( tinybvh_motion_centroid4( k0, k1 ), bmin4 ), scale4 ) );
		tinybvh_store4i( b, _mm_add_epi32( _mm_min_epi32( _mm_max_epi32( bi, _mm_setzero_si128() ), lastBin ), axisBase ) );
		for (int32_t a = 0; a < 3; a++)
		{
			MotionBox& d = bin[b[a]];
			if (binCount[b[a]]++)
				_mm256_store_ps( &d.b0.negMin.x, _mm256_max_ps( _mm256_load_ps( &d.b0.negMin.x ), k0 ) ),
				_mm256_store_ps( &d.b1.negMin.x, _mm256_max_ps( _mm256_load_ps( &d.b1.negMin.x ), k1 ) );
			else
				_mm256_store_ps( &d.b0.negMin.x, k0 ), _mm256_store_ps( &d.b1.negMin.x, k1 );
		}
	}
}
template <> uint32_t impl::BVH_Motion<float, uint32_t>::PartitionPrims( MotionBox* p, uint32_t* idx, const uint32_t count, const uint32_t axis,
	const float binMin, const float scale, const int32_t pos, MotionBox& left, MotionBox& right )
{
	// branch-free, as the side of a primitive is hard to predict: each primitive swaps with the first one not on
	// the left (Lomuto). The two sides hold the same primitives as with the generic code, in another order.
	__m256 l0 = _mm256_load_ps( &left.b0.negMin.x ), l1 = _mm256_load_ps( &left.b1.negMin.x );
	__m256 r0 = _mm256_load_ps( &right.b0.negMin.x ), r1 = _mm256_load_ps( &right.b1.negMin.x );
	const __m128i lane = _mm_set1_epi32( (int32_t)axis );
	const __m256 none = _mm256_set1_ps( -bvh_far<float> );
	uint32_t first = 0;
	for (uint32_t i = 0; i < count; i++)
	{
		const __m256 k0 = tinybvh_load8( &p[i].b0 ), k1 = tinybvh_load8( &p[i].b1 );
		const float c = _mm_cvtss_f32( _mm_permutevar_ps( tinybvh_motion_centroid4( k0, k1 ), lane ) );
		const uint32_t toLeft = tinybvh_clamp( (int32_t)((c - binMin) * scale), 0, MOTIONBVHBINS - 1 ) <= pos;
		const __m256 mask = _mm256_castsi256_ps( _mm256_set1_epi32( -(int32_t)toLeft ) );
		l0 = _mm256_max_ps( l0, _mm256_blendv_ps( none, k0, mask ) ), l1 = _mm256_max_ps( l1, _mm256_blendv_ps( none, k1, mask ) );
		r0 = _mm256_max_ps( r0, _mm256_blendv_ps( k0, none, mask ) ), r1 = _mm256_max_ps( r1, _mm256_blendv_ps( k1, none, mask ) );
		tinybvh_store8( &p[i].b0, tinybvh_load8( &p[first].b0 ) ), tinybvh_store8( &p[i].b1, tinybvh_load8( &p[first].b1 ) );
		tinybvh_store8( &p[first].b0, k0 ), tinybvh_store8( &p[first].b1, k1 );
		const uint32_t t = idx[i];
		idx[i] = idx[first], idx[first] = t, first += toLeft;
	}
	_mm256_store_ps( &left.b0.negMin.x, l0 ), _mm256_store_ps( &left.b1.negMin.x, l1 );
	_mm256_store_ps( &right.b0.negMin.x, r0 ), _mm256_store_ps( &right.b1.negMin.x, r1 );
	return first;
}
template <> float impl::BVH_Motion<float, uint32_t>::MotionSA( const MotionBox& b )
{
	// in the order of the generic code: half areas (x * y + y * z) + z * x of the extents at t = 0, 1/2
	// (as midMax - midMin) and 1, then (A0 + 4 Am) + A1.
	const __m128 n0 = _mm_load_ps( &b.b0.negMin.x ), x0 = _mm_load_ps( &b.b0.bmax.x );
	const __m128 n1 = _mm_load_ps( &b.b1.negMin.x ), x1 = _mm_load_ps( &b.b1.bmax.x ), half = _mm_set1_ps( 0.5f );
	auto area = []( const __m128 e )
	{
		const __m128 p = _mm_mul_ps( e, _mm_shuffle_ps( e, e, _MM_SHUFFLE( 3, 0, 2, 1 ) ) );
		return _mm_cvtss_f32( _mm_add_ss( _mm_add_ss( p, _mm_shuffle_ps( p, p, 1 ) ), _mm_movehl_ps( p, p ) ) );
	};
	const float a0 = area( _mm_add_ps( x0, n0 ) ), a1 = area( _mm_add_ps( x1, n1 ) );
	const float am = area( _mm_add_ps( _mm_mul_ps( _mm_add_ps( x0, x1 ), half ), _mm_mul_ps( _mm_add_ps( n0, n1 ), half ) ) );
	return (a0 + 4 * am + a1) * (1.0f / 6.0f);
}
template <> void impl::BVH_Motion<float, uint32_t>::Merge( MotionBox& b, const MotionBox& o )
{
	// 'o' may be a primitive in memory from context.malloc, which promises no alignment.
	_mm256_store_ps( &b.b0.negMin.x, _mm256_max_ps( _mm256_load_ps( &b.b0.negMin.x ), tinybvh_load8( &o.b0 ) ) );
	_mm256_store_ps( &b.b1.negMin.x, _mm256_max_ps( _mm256_load_ps( &b.b1.negMin.x ), tinybvh_load8( &o.b1 ) ) );
}
#endif

#ifdef ENABLE_HAIR_SUPPORT

// BVH_Hair implementation
// ----------------------------------------------------------------------------

BVH_Hair::~BVH_Hair() { Release(); }

void BVH_Hair::Release()
{
	AlignedFree( hairNode ), AlignedFree( pieceTable ), AlignedFree( capsule ), AlignedFree( curveData );
	hairNode = 0, pieceTable = 0, capsule = 0, curveData = 0, pieceCount = 0, usedNodes = allocatedNodes = 0;
}

BVH_Hair::BVH_Hair( BVH_Hair&& other ) noexcept
{
	(BVHBase&)*this = (const BVHBase&)other;
	hairSettings = other.hairSettings, pieceCount = other.pieceCount;
	hairNode = other.hairNode, pieceTable = other.pieceTable, capsule = other.capsule, curveData = other.curveData;
	other.hairNode = 0, other.pieceTable = 0, other.capsule = 0, other.curveData = 0, other.pieceCount = 0;
}

// Out of line on purpose: one compiled copy serves the build (explicit capsules) and compact traversal, so the
// two storage forms stay bit-identical also under -ffast-math, where inlined copies may contract differently.
#if defined _MSC_VER
__declspec(noinline)
#elif defined __GNUC__ || defined __clang__
__attribute__( (noinline) )
#endif
bvhvec4 BVH_Hair::CurvePoint( const bvhvec4* b, const float t )
{
	const float s = 1 - t;
	return (s * s * s) * b[0] + (3 * s * s * t) * b[1] + (3 * s * t * t) * b[2] + (t * t * t) * b[3];
}

// Largest distance between the curve and the chord over [ta, tb], in 15 samples, relative to the radius there.
float BVH_Hair::ChordError( const bvhvec4* b, const float ta, const float tb )
{
	const bvhvec4 A = CurvePoint( b, ta ), B = CurvePoint( b, tb );
	const bvhvec3 d = tinybvh_xyz( B ) - tinybvh_xyz( A );
	const float L2 = tinybvh_dot( d, d );
	float worst = 0;
	for (int s = 1; s < 16; s++)
	{
		const bvhvec4 P = CurvePoint( b, ta + (tb - ta) * s / 16.0f );
		const bvhvec3 v = tinybvh_xyz( P ) - tinybvh_xyz( A );
		const float u = L2 > 0 ? tinybvh_min( 1.0f, tinybvh_max( 0.0f, tinybvh_dot( v, d ) / L2 ) ) : 0;
		worst = tinybvh_max( worst, tinybvh_length( v - u * d ) / P.w );
	}
	return worst;
}

// Bisection until the chord error is below the tolerance, at most 8 levels deep (256 pieces); emit( ta, tb )
// receives the pieces in order of t. Returns the piece count; 0 for an invalid curve (see Build).
template <class F> uint32_t BVH_Hair::CutCurve( const bvhvec4* b, const float tolerance, const F& emit )
{
	for (int k = 0; k < 4; k++)
	{
		uint32_t bits[4];
		memcpy( bits, &b[k], 16 ); // a bit test: isfinite may be optimized out under -ffast-math
		for (int c = 0; c < 4; c++) if ((bits[c] & 0x7f800000u) == 0x7f800000u) return 0;
		if (!(b[k].w > 0)) return 0;
	}
	float stackA[8], stackB[8], ta = 0, tb = 1;
	uint32_t stackD[8], sp = 0, depth = 0, count = 0;
	while (1)
	{
		if (depth < 8 && ChordError( b, ta, tb ) > tolerance)
		{
			const float tm = 0.5f * (ta + tb);
			stackA[sp] = tm, stackB[sp] = tb, stackD[sp++] = depth + 1, tb = tm, depth++;
			continue;
		}
		emit( ta, tb ), count++;
		if (sp == 0) break;
		sp--, ta = stackA[sp], tb = stackB[sp], depth = stackD[sp];
	}
	return count;
}

// Explicit storage: capsule end points from the piece table, with CurvePoint, as compact traversal evaluates them.
void BVH_Hair::MakeCapsules()
{
	AlignedFree( capsule ), capsule = 0;
	if (hairSettings.storage != STORE_EXPLICIT || pieceCount == 0) return;
	capsule = (Capsule*)AlignedAlloc( (size_t)pieceCount * sizeof( Capsule ) );
	const uint32_t slices = TaskCount( PoolAvailable(), pieceCount, MT_PREP_TASK_PRIMS, MT_PREP_MAX_TASKS );
	ParallelFor( PoolAvailable(), slices, [&]( uint32_t s )
	{
		for (uint32_t i = SliceStart( pieceCount, s, slices ); i < SliceStart( pieceCount, s + 1, slices ); i++)
		{
			const Piece& p = pieceTable[i];
			capsule[i].p0 = CurvePoint( curveData + p.curve * 4, PieceT( p.t0 ) ), capsule[i].p1 = CurvePoint( curveData + p.curve * 4, PieceT( p.t1 ) );
		}
	} );
}

void BVH_Hair::Build( const bvhvec4* curves, const uint32_t curveCount )
{
	BVH_FATAL_ERROR_IF( !curves && curveCount > 0, "BVH_Hair::Build( .. ), curves == 0." );
	BVH_FATAL_ERROR_IF( hairSettings.maxLeafPieces < 1 || hairSettings.maxLeafPieces > 15, "BVH_Hair::Build( .. ), maxLeafPieces must be 1..15." );
	{
		// a bit test, as for the curves: under -ffast-math a compare may assume that NaN does not occur
		uint32_t bits;
		memcpy( &bits, &hairSettings.chordTolerance, 4 );
		BVH_FATAL_ERROR_IF( (bits >> 31) || (bits & 0x7f800000u) == 0x7f800000u || bits == 0, "BVH_Hair::Build( .. ), chordTolerance must be positive and finite." );
	}
	BVH_FATAL_ERROR_IF( hairSettings.primitive != PRIM_CAPSULES, "BVH_Hair::Build( .. ), unsupported primitive." );
	BVH_FATAL_ERROR_IF( hairSettings.storage != STORE_EXPLICIT && hairSettings.storage != STORE_COMPACT, "BVH_Hair::Build( .. ), unknown storage." );
	Release();
	triCount = idxCount = curveCount;
	curveData = (bvhvec4*)AlignedAlloc( (size_t)curveCount * 4 * sizeof( bvhvec4 ) );
	if (curveCount) memcpy( curveData, curves, (size_t)curveCount * 4 * sizeof( bvhvec4 ) );
	// 1. cuts: piece counts per curve in slices, a scan, then the pieces at their offsets (cut again).
	const bool threads = PoolAvailable();
	const float tol = hairSettings.chordTolerance;
	uint32_t* first = (uint32_t*)AlignedAlloc( ((size_t)curveCount + 1) * 4 );
	const uint32_t cslices = TaskCount( threads, curveCount, 4096, MT_PREP_MAX_TASKS );
	ParallelFor( threads, cslices, [&]( uint32_t s )
	{
		for (uint32_t c = SliceStart( curveCount, s, cslices ); c < SliceStart( curveCount, s + 1, cslices ); c++)
			first[c + 1] = CutCurve( curveData + c * 4, tol, []( float, float ) {} );
	} );
	uint64_t total = 0;
	first[0] = 0;
	for (uint32_t c = 0; c < curveCount; c++) total += first[c + 1], first[c + 1] = (uint32_t)tinybvh_min( total, (uint64_t)0xffffffffu );
	BVH_FATAL_ERROR_IF( total > MAX_PIECES || total > (uint64_t)PRIM_IDX_MASK + 1, "BVH_Hair::Build( .. ), too many pieces." );
	pieceCount = (uint32_t)total;
	Piece* table = (Piece*)AlignedAlloc( (size_t)pieceCount * sizeof( Piece ) );
	ParallelFor( threads, cslices, [&]( uint32_t s )
	{
		for (uint32_t c = SliceStart( curveCount, s, cslices ); c < SliceStart( curveCount, s + 1, cslices ); c++)
		{
			Piece* out = table + first[c];
			CutCurve( curveData + c * 4, tol, [&]( float ta, float tb ) { *out++ = { c, (uint16_t)(ta * 32768), (uint16_t)(tb * 32768) }; } );
		}
	} );
	AlignedFree( first );
	// 2. no pieces: one node with four empty slots.
	if (pieceCount == 0)
	{
		AlignedFree( table );
		hairNode = (Node*)AlignedAlloc( sizeof( Node ) );
		for (int k = 0; k < 4; k++)
			hairNode->xmin[k] = hairNode->ymin[k] = hairNode->zmin[k] = hairNode->xmax[k] = hairNode->ymax[k] = hairNode->zmax[k] = 1e30f, hairNode->child[k] = 0;
		usedNodes = allocatedNodes = 1, aabbMin = aabbMax = bvhvec3( 0.0f );
		return;
	}
	// 3. piece boxes (the union of the end spheres), from capsules in curve order; BVH over the boxes,
	// splitting leaves larger than maxLeafPieces; 4-wide collapse.
	Capsule* cap = (Capsule*)AlignedAlloc( (size_t)pieceCount * sizeof( Capsule ) );
	const uint32_t pslices = TaskCount( threads, pieceCount, MT_PREP_TASK_PRIMS, MT_PREP_MAX_TASKS );
	ParallelFor( threads, pslices, [&]( uint32_t s )
	{
		for (uint32_t i = SliceStart( pieceCount, s, pslices ); i < SliceStart( pieceCount, s + 1, pslices ); i++)
		{
			const Piece& p = table[i];
			cap[i].p0 = CurvePoint( curveData + p.curve * 4, PieceT( p.t0 ) ), cap[i].p1 = CurvePoint( curveData + p.curve * 4, PieceT( p.t1 ) );
		}
	} );
	BVH bvh( context );
	bvh.settings = settings, bvh.settings.keepSplitting = true, bvh.hqLeafPrims = hairSettings.maxLeafPieces;
	bvh.c_int = c_int, bvh.c_trav = c_trav, bvh.customUserdata = cap;
	bvh.Build( []( const uint32_t i, bvhvec3& bmin, bvhvec3& bmax, void* userdata )
	{
		const Capsule& c = ((const Capsule*)userdata)[i];
		bmin = tinybvh_min( tinybvh_xyz( c.p0 ) - bvhvec3( c.p0.w ), tinybvh_xyz( c.p1 ) - bvhvec3( c.p1.w ) );
		bmax = tinybvh_max( tinybvh_xyz( c.p0 ) + bvhvec3( c.p0.w ), tinybvh_xyz( c.p1 ) + bvhvec3( c.p1.w ) );
	}, pieceCount );
	AlignedFree( cap );
	aabbMin = bvh.aabbMin, aabbMax = bvh.aabbMax;
	MBVH<4> m( context );
	m.ConvertFrom( bvh );
	// 4. pieces in leaf order.
	pieceTable = (Piece*)AlignedAlloc( (size_t)pieceCount * sizeof( Piece ) );
	ParallelFor( threads, pslices, [&]( uint32_t s )
	{
		for (uint32_t i = SliceStart( pieceCount, s, pslices ); i < SliceStart( pieceCount, s + 1, pslices ); i++) pieceTable[i] = table[bvh.primIdx[i]];
	} );
	AlignedFree( table );
	MakeCapsules();
	// 5. nodes, depth-first with parents before children: one per interior MBVH node (or one for a leaf root).
	uint32_t interior = 0;
	for (uint32_t i = 0; i < m.usedNodes; i++) if (!m.mbvhNode[i].isLeaf()) interior++;
	usedNodes = allocatedNodes = tinybvh_max( 1u, interior );
	hairNode = (Node*)AlignedAlloc( (size_t)usedNodes * sizeof( Node ) );
	auto setBox = [&]( Node& n, const int k, const bvhvec3& bmin, const bvhvec3& bmax )
	{
		n.xmin[k] = bmin.x, n.ymin[k] = bmin.y, n.zmin[k] = bmin.z, n.xmax[k] = bmax.x, n.ymax[k] = bmax.y, n.zmax[k] = bmax.z;
	};
	auto leafRef = [&]( const MBVH<4>::MBVHNode& l )
	{
		BVH_FATAL_ERROR_IF( l.triCount < 1 || l.triCount > 16, "BVH_Hair::Build( .. ), leaf size out of range." );
		return LEAF_BIT | ((l.triCount - 1) << 27) | l.firstTri;
	};
	struct Task { uint32_t src, parent, lane; };
	constexpr uint32_t stackSize = 3 * TINYBVH_STACK_SIZE + 4; // MBVH_WALK_STACK for M = 4
	Task stack[stackSize];
	uint32_t sp = 0, next = 0;
	stack[sp++] = { 0, 0, 0 };
	while (sp)
	{
		const Task t = stack[--sp];
		const MBVH<4>::MBVHNode& src = m.mbvhNode[t.src];
		Node& n = hairNode[next];
		if (next > 0) hairNode[t.parent].child[t.lane] = next;
		const uint32_t self = next++;
		const uint32_t children = src.isLeaf() ? 1 : src.childCount;
		for (int k = 0; k < 4; k++) setBox( n, k, bvhvec3( 1e30f ), bvhvec3( 1e30f ) ), n.child[k] = 0;
		if (src.isLeaf()) { setBox( n, 0, src.aabbMin, src.aabbMax ), n.child[0] = leafRef( src ); continue; } // a leaf root
		BVH_FATAL_ERROR_IF( sp + children > stackSize, "BVH_Hair::Build( .. ), tree too deep." );
		for (uint32_t k = children; k-- > 0; )
		{
			const MBVH<4>::MBVHNode& c = m.mbvhNode[src.child[k]];
			setBox( n, (int)k, c.aabbMin, c.aabbMax );
			if (c.isLeaf()) n.child[k] = leafRef( c ); else stack[sp++] = { src.child[k], self, k };
		}
	}
	BVH_FATAL_ERROR_IF( next != usedNodes, "BVH_Hair::Build( .. ), node count mismatch." );
}

bool BVH_Hair::Save( const char* fileName ) const
{
	const uint32_t format = FORMAT;
	return SaveCache( fileName, *this, &format, 4, hairNode, (size_t)usedNodes * sizeof( Node ), pieceTable, (size_t)pieceCount * sizeof( Piece ) );
}

bool BVH_Hair::Load( const char* fileName, const bvhvec4* curves, const uint32_t curveCount )
{
	BVH_FATAL_ERROR_IF( !curves && curveCount > 0, "BVH_Hair::Load( .. ), curves == 0." );
	std::fstream s{ fileName, s.binary | s.in };
	if (!s) return false;
	// the format word follows the header, the curve count and the object image: check it before LoadCache
	// overwrites this object.
	uint32_t format = 0;
	s.seekg( (std::streamoff)(sizeof( uint32_t ) + sizeof( uint32_t ) + sizeof( BVH_Hair )) );
	s.read( (char*)&format, 4 );
	if (!s || format != FORMAT) return false;
	s.seekg( 0 );
	if (!LoadCache( s, *this, curveCount )) return false;
	hairNode = 0, pieceTable = 0, capsule = 0, curveData = 0; // the image's pointers are from the saving process
	s.read( (char*)&format, 4 );
	ReadCacheBlock( s, hairNode, (size_t)usedNodes * sizeof( Node ) );
	ReadCacheBlock( s, pieceTable, (size_t)pieceCount * sizeof( Piece ) );
	if (!s) { Release(); return false; }
	allocatedNodes = usedNodes;
	curveData = (bvhvec4*)AlignedAlloc( (size_t)curveCount * 4 * sizeof( bvhvec4 ) );
	if (curveCount) memcpy( curveData, curves, (size_t)curveCount * 4 * sizeof( bvhvec4 ) );
	MakeCapsules();
	return true;
}

// BVH_Hair traversal (ruben-007)
// ----------------------------------------------------------------------------

#ifndef BVH_HAIR_SORT_CHILDREN
// nearest hit: 1 visits a node's children nearest first, by sorted entry distances; 0 in slot order (about 10x
// slower on the bunny, ruben-007); 2 by the child box's corner along the ray, the order BVH4_CPU's perm stores
#define BVH_HAIR_SORT_CHILDREN 1
#endif

// Per ray, once: the slab test uses O and rD (t in units of D); the leaf test works in distances along the
// unit direction, which keeps the capsule test's precision independent of the length of D.
struct BVH_Hair::HairRay
{
	bvhvec3 O, rD, dir;
	float len, invLen;
	HairRay( const Ray& ray ) : O( ray.O ), rD( ray.rD )
	{
		len = tinybvh_length( ray.D ), invLen = len > 0 ? 1 / len : 0;
		dir = ray.D * invLen;
	}
};

void BVH_Hair::PieceEnds( const uint32_t piece, bvhvec4& a, bvhvec4& b ) const
{
	if (capsule) { a = capsule[piece].p0, b = capsule[piece].p1; return; }
	const Piece& p = pieceTable[piece];
	a = CurvePoint( curveData + p.curve * 4, PieceT( p.t0 ) ), b = CurvePoint( curveData + p.curve * 4, PieceT( p.t1 ) );
}

// The capsule of a piece: spheres (a, a.w) and (b, b.w) and their tangent cone. Every root, entry and exit,
// of the body and of both spheres is considered; the nearest with 1e-3 * r < d < dmax wins. The origin is
// first moved along the ray to its closest approach to the capsule's axis line, so that the quadratics are
// solved near the capsule; distances are then measured from there and the shift is added back.
#ifndef BVH_HAIR_EARLY_OUT
#define BVH_HAIR_EARLY_OUT 1 // reject pieces whose axis line the ray's line passes farther than the larger radius (tom-012)
#endif
bool BVH_Hair::PieceHit( const HairRay& r, const uint32_t piece, const float dmax, float& d, float& u ) const
{
	bvhvec4 a4, b4;
	PieceEnds( piece, a4, b4 );
	const bvhvec3 pa = tinybvh_xyz( a4 ), pb = tinybvh_xyz( b4 ), rd = r.dir;
	const float ra = a4.w, rb = b4.w;
	const bvhvec3 ba = pb - pa, w0 = r.O - pa;
#if BVH_HAIR_EARLY_OUT
	// The capsule lies within max( ra, rb ) of its axis line: a ray whose line passes farther cannot hit it.
	// The distance |w0 . n| / |n| (n = rd x ba) carries an error of a few ulps of w0, hence the margin, which
	// keeps the test from rejecting anything the full test below would hit.
	{
		const bvhvec3 n = tinybvh_cross( rd, ba );
		const float wn = tinybvh_dot( w0, n );
		const float margin = 1.02f * tinybvh_max( ra, rb ) + 1e-6f * tinybvh_max( fabsf( w0.x ), tinybvh_max( fabsf( w0.y ), fabsf( w0.z ) ) );
		if (wn * wn > margin * margin * tinybvh_dot( n, n )) return false;
	}
#endif
	// the shift: to the ray's closest approach to the capsule's axis line, or, for a ray along the axis,
	// to the point nearest the first end.
	const float c0 = tinybvh_dot( rd, ba ), c1 = tinybvh_dot( ba, ba ), denom = c1 - c0 * c0;
	const float shift = denom > 1e-4f * c1 ? (c0 * tinybvh_dot( ba, w0 ) - c1 * tinybvh_dot( rd, w0 )) / denom : -tinybvh_dot( rd, w0 );
	const bvhvec3 ro = r.O + shift * rd;
	const bvhvec3 oa = ro - pa, ob = ro - pb;
	const float rr = ra - rb, m0 = tinybvh_dot( ba, ba ), m1 = tinybvh_dot( ba, oa ), m2 = tinybvh_dot( ba, rd );
	const float m3 = tinybvh_dot( rd, oa ), m6 = tinybvh_dot( ob, rd );
	const float d2 = m0 - rr * rr, invM0 = m0 > 0 ? 1 / m0 : 0;
	// Pieces can be 1000 radii long: differences of products such as m0 m5 - m1 m1 would cancel to about
	// (L / r)^2 float epsilons. They are formed as cross products instead (Lagrange identities), which keeps
	// every term of the order of the result.
	const bvhvec3 baXrd = tinybvh_cross( ba, rd ), baXoa = tinybvh_cross( ba, oa ), oaXrd = tinybvh_cross( oa, rd ), obXrd = tinybvh_cross( ob, rd );
	float best = dmax, bestS = 0;
	bool found = false;
	auto consider = [&]( const float t )
	{
		const float dist = shift + t;
		if (!(dist < best)) return;
		const float s = tinybvh_min( 1.0f, tinybvh_max( 0.0f, (m1 + t * m2) * invM0 ) );
		if (!(dist > 1e-3f * (ra + (rb - ra) * s))) return; // self-hit rule
		best = dist, bestS = s, found = true;
	};
	// a sphere: mb = dot( o, rd ), perp = |o x rd|^2, o the origin relative to its center. side: -1 a, 1 b, 0 any
	auto sphere = [&]( const float mb, const float perp, const float rad, const int side )
	{
		const float h = rad * rad - perp;
		if (h < 0) return;
		const float q = sqrtf( h ), roots[2] = { -mb - q, -mb + q };
		for (const float t : roots)
		{
			const float y = m1 - ra * rr + t * m2;
			if (side == 0 || (side < 0 && y <= 0) || (side > 0 && y >= d2)) consider( t );
		}
	};
	if (!(d2 > 0))
	{
		// one sphere holds the other: the capsule is the larger sphere
		if (ra >= rb) sphere( m3, tinybvh_dot( oaXrd, oaXrd ), ra, 0 ); else sphere( m6, tinybvh_dot( obXrd, obXrd ), rb, 0 );
	}
	else
	{
		// the body's quadratic k2 t^2 + 2 k1 t + k0 = 0, with
		// k2 = m0 - m2^2 - rr^2, k1 = m0 m3 - m1 m2 - rr^2 m3 + rr ra m2, k0 = m0 m5 - m1^2 - |rr oa - ra ba|^2
		const bvhvec3 cone = rr * oa - ra * ba;
		const float k2 = tinybvh_dot( baXrd, baXrd ) - rr * rr;
		const float k1 = tinybvh_dot( baXrd, baXoa ) - rr * rr * m3 + rr * ra * m2;
		const float k0 = tinybvh_dot( baXoa, baXoa ) - tinybvh_dot( cone, cone );
		const float h = k1 * k1 - k0 * k2;
		if (h >= 0 && k2 != 0)
		{
			const float q = sqrtf( h ), ik2 = 1 / k2, roots[2] = { (-k1 - q) * ik2, (-k1 + q) * ik2 };
			for (const float t : roots)
			{
				const float y = m1 - ra * rr + t * m2;
				if (y > 0 && y < d2) consider( t );
			}
		}
		sphere( m3, tinybvh_dot( oaXrd, oaXrd ), ra, -1 ), sphere( m6, tinybvh_dot( obXrd, obXrd ), rb, 1 );
	}
	if (!found) return false;
	const Piece& p = pieceTable[piece];
	const float t0 = PieceT( p.t0 ), t1 = PieceT( p.t1 );
	d = best, u = t0 + bestS * (t1 - t0);
	return true;
}

int32_t BVH_Hair::IntersectPiece( Ray& ray, const uint32_t piece ) const
{
	const HairRay r( ray );
	float d, u;
	if (!PieceHit( r, piece, ray.hit.t * r.len, d, u )) return 0;
	ray.hit.t = d * r.invLen, ray.hit.u = u, ray.hit.v = 0, ray.SetHitPrim( piece );
	return 1;
}

// Nearest hit (ANY false) or any hit (ANY true, returns 1 if occluded). The four child boxes are tested
// at once; leaves among the children are tested on the spot, interior children go on a stack with their
// entry distance, which culls them when they come off it behind the current hit.
template <bool ANY> int32_t BVH_Hair::Traverse( Ray& ray ) const
{
	if (!hairNode || pieceCount == 0) return 0;
	const HairRay r( ray );
	float dmax = ray.hit.t * r.len, tmax = ray.hit.t; // the current hit as a distance, and in units of D
	uint32_t bestPiece = ~0u, node = 0, sp = 0;
	float bestU = 0;
	int32_t visits = 0;
	struct Entry { uint32_t node; float t; };
	Entry stack[3 * TINYBVH_STACK_SIZE];
#ifdef BVH_USESSE
	const __m128 ox = _mm_set1_ps( r.O.x ), oy = _mm_set1_ps( r.O.y ), oz = _mm_set1_ps( r.O.z );
	const __m128 rx = _mm_set1_ps( r.rD.x ), ry = _mm_set1_ps( r.rD.y ), rz = _mm_set1_ps( r.rD.z ), zero = _mm_setzero_ps();
#endif
	while (1)
	{
		visits++;
		const Node& n = hairNode[node];
		ALIGNED( 16 ) float tn[4];
		uint32_t mask;
	#ifdef BVH_USESSE
		const __m128 x0 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( n.xmin ), ox ), rx ), x1 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( n.xmax ), ox ), rx );
		const __m128 y0 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( n.ymin ), oy ), ry ), y1 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( n.ymax ), oy ), ry );
		const __m128 z0 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( n.zmin ), oz ), rz ), z1 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( n.zmax ), oz ), rz );
		const __m128 tmin = _mm_max_ps( _mm_max_ps( _mm_min_ps( x0, x1 ), _mm_min_ps( y0, y1 ) ), _mm_max_ps( _mm_min_ps( z0, z1 ), zero ) );
		const __m128 tfar = _mm_min_ps( _mm_min_ps( _mm_max_ps( x0, x1 ), _mm_max_ps( y0, y1 ) ), _mm_max_ps( z0, z1 ) );
		_mm_store_ps( tn, tmin );
		mask = (uint32_t)_mm_movemask_ps( _mm_and_ps( _mm_cmple_ps( tmin, tfar ), _mm_cmplt_ps( tmin, _mm_set1_ps( tmax ) ) ) );
	#else
		mask = 0;
		for (int k = 0; k < 4; k++)
		{
			const float x0 = (n.xmin[k] - r.O.x) * r.rD.x, x1 = (n.xmax[k] - r.O.x) * r.rD.x;
			const float y0 = (n.ymin[k] - r.O.y) * r.rD.y, y1 = (n.ymax[k] - r.O.y) * r.rD.y;
			const float z0 = (n.zmin[k] - r.O.z) * r.rD.z, z1 = (n.zmax[k] - r.O.z) * r.rD.z;
			const float tmin = tinybvh_max( tinybvh_max( tinybvh_min( x0, x1 ), tinybvh_min( y0, y1 ) ), tinybvh_max( tinybvh_min( z0, z1 ), 0.0f ) );
			const float tfar = tinybvh_min( tinybvh_min( tinybvh_max( x0, x1 ), tinybvh_max( y0, y1 ) ), tinybvh_max( z0, z1 ) );
			tn[k] = tmin;
			if (tmin <= tfar && tmin < tmax) mask |= 1u << k;
		}
	#endif
		// the children hit, nearest first for a nearest-hit query
		uint32_t order[4], count = 0;
		for (uint32_t k = 0; k < 4; k++) if ((mask >> k) & 1 && n.child[k]) order[count++] = k;
	#if BVH_HAIR_SORT_CHILDREN == 2
		float key[4]; // the box corner nearest the ray's origin side, projected on the direction
		for (uint32_t k = 0; k < 4; k++) key[k] = (r.rD.x > 0 ? n.xmin[k] : n.xmax[k]) * r.dir.x + (r.rD.y > 0 ? n.ymin[k] : n.ymax[k]) * r.dir.y + (r.rD.z > 0 ? n.zmin[k] : n.zmax[k]) * r.dir.z;
	#else
		const float* key = tn;
	#endif
		if (!ANY && BVH_HAIR_SORT_CHILDREN) for (uint32_t i = 1; i < count; i++)
			for (uint32_t j = i; j > 0 && key[order[j]] < key[order[j - 1]]; j--) { const uint32_t h = order[j]; order[j] = order[j - 1], order[j - 1] = h; }
		uint32_t inner[4], innerCount = 0;
		for (uint32_t i = 0; i < count; i++)
		{
			const uint32_t k = order[i], c = n.child[k];
			if (!(c & LEAF_BIT)) { inner[innerCount++] = k; continue; }
			if (!ANY && !(tn[k] < tmax)) continue; // behind a hit found in this node
			const uint32_t first = c & (MAX_PIECES - 1), last = first + ((c >> 27) & 15) + 1;
			for (uint32_t p = first; p < last; p++)
			{
				float d, u;
				if (!PieceHit( r, p, dmax, d, u )) continue;
				if (ANY) return 1;
				dmax = d, tmax = d * r.invLen, bestPiece = p, bestU = u;
			}
		}
		// interior children: the nearest is visited next, the others wait on the stack, farthest deepest
		for (uint32_t i = innerCount; i-- > 0; )
		{
			const uint32_t k = inner[i];
			if (!ANY && !(tn[k] < tmax)) continue;
			BVH_FATAL_ERROR_IF( sp == 3 * TINYBVH_STACK_SIZE, "BVH_Hair::Intersect( .. ), stack overflow." );
			stack[sp++] = { n.child[k], tn[k] };
		}
		bool more = false;
		while (sp && !more)
		{
			const Entry& e = stack[--sp];
			if (ANY || e.t < tmax) node = e.node, more = true;
		}
		if (!more) break;
	}
	if (!ANY && bestPiece != ~0u) ray.hit.t = tmax, ray.hit.u = bestU, ray.hit.v = 0, ray.SetHitPrim( bestPiece );
	return ANY ? 0 : visits;
}

int32_t BVH_Hair::Intersect( Ray& ray ) const { return Traverse<false>( ray ); }
bool BVH_Hair::IsOccluded( const Ray& ray ) const { Ray r = ray; return Traverse<true>( r ) != 0; }
void BVH_Hair::IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads ) const { tinybvh_intersect_batch( *this, rays, count, maxThreads ); }
void BVH_Hair::IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads ) const { tinybvh_occluded_batch( *this, rays, count, occluded, maxThreads ); }

TEMPLATED int32_t BVH_Hair::Intersect( impl::Ray<Float, Index>& ) const
{
	BVH_FATAL_ERROR( "BVH_Hair::Intersect, a BVH_Hair can only be traversed with a single precision ray." );
}
TEMPLATED bool BVH_Hair::IsOccluded( const impl::Ray<Float, Index>& ) const
{
	BVH_FATAL_ERROR( "BVH_Hair::IsOccluded, a BVH_Hair can only be traversed with a single precision ray." );
}

bvhvec3 BVH_Hair::GetNormal( const Ray& ray ) const
{
	const uint32_t piece = ray.hit.prim & PRIM_IDX_MASK;
	bvhvec4 a4, b4;
	PieceEnds( piece, a4, b4 );
	const bvhvec3 pa = tinybvh_xyz( a4 ), pb = tinybvh_xyz( b4 ), P = ray.O + ray.hit.t * ray.D, ba = pb - pa, w = P - pa;
	const float ra = a4.w, rb = b4.w, rr = ra - rb, m0 = tinybvh_dot( ba, ba ), d2 = m0 - rr * rr;
	const float y = tinybvh_dot( w, ba ) - ra * rr; // the leaf test's region measure: <= 0 sphere a, >= d2 sphere b
	bvhvec3 N;
	if (!(d2 > 0)) N = ra >= rb ? w : P - pb;
	else if (y <= 0) N = w;
	else if (y >= d2) N = P - pb;
	else
	{
		// on the cone: the radial direction, tilted towards the thin end by the taper
		const float L = sqrtf( m0 );
		const bvhvec3 axis = ba * (1 / L), radial = tinybvh_normalize( w - tinybvh_dot( w, axis ) * axis );
		N = radial * (sqrtf( d2 ) / L) + axis * (rr / L);
	}
	N = tinybvh_normalize( N );
	return tinybvh_dot( N, ray.D ) > 0 ? -N : N;
}

#endif

#ifdef ENABLE_DISPLACEMENT_SUPPORT

// Subdivision surfaces (ruben-060): uniform Catmull-Clark and Loop refinement with creases, limit positions and normals
// ----------------------------------------------------------------------------
// A level holds a polygon mesh with its edges and vertex neighbourhoods. Refinement numbers the child vertices as
// vertex points (the parent vertex ids), then face points (Catmull-Clark), then edge points, so a vertex keeps its id
// on every finer level. Rules: Catmull-Clark (1978), Loop (1987), creases after DeRose, Kass and Truong (1998) with
// the rule blend of a vertex whose classification changes between parent and child; limit masks after Halstead, Kass
// and DeRose (1993) and Loop (1987); tangent masks as in Loop and Schaefer (2008).
namespace subdiv {

struct Level
{
	std::vector<bvhvec3> P;
	std::vector<uint32_t> fStart, fv, fe;	// faces: corners and edges (edge k joins corners k and k + 1)
	std::vector<bvhvec2> fuv;				// per face corner (optional)
	std::vector<uint32_t> ev, ef;			// edges: 2 vertices (smaller first), the first 2 faces (~0u: none)
	std::vector<uint8_t> many;				// an edge of more than two faces
	std::vector<float> es, vs;				// sharpness of the edges, of the vertices (corners)
	std::vector<uint32_t> vStart, vEdge, vfStart, vFace;	// per vertex: its edges, its faces (one entry per corner)
	uint32_t V() const { return (uint32_t)P.size(); }
	uint32_t F() const { return (uint32_t)fStart.size() - 1; }
	uint32_t E() const { return (uint32_t)es.size(); }
	uint32_t Size( const uint32_t f ) const { return fStart[f + 1] - fStart[f]; }
	float Sharpness( const uint32_t e ) const { return ef[2 * e + 1] == ~0u || many[e] ? SubdivMesh::SHARP : es[e]; }
	uint32_t Other( const uint32_t e, const uint32_t v ) const { return ev[2 * e] == v ? ev[2 * e + 1] : ev[2 * e]; }
	uint32_t FindEdge( const uint32_t a, const uint32_t b ) const
	{
		for (uint32_t k = vStart[a]; k < vStart[a + 1]; k++) if (Other( vEdge[k], a ) == b) return vEdge[k];
		return ~0u;
	}
	// edges and vertex neighbourhoods from P, fStart and fv; es and vs start at 0
	void Connect()
	{
		const uint32_t C = (uint32_t)fv.size(), nV = V(), nF = F();
		std::vector<uint64_t> key( C );
		for (uint32_t f = 0; f < nF; f++) for (uint32_t k = fStart[f], m = Size( f ); k < fStart[f + 1]; k++)
		{
			const uint32_t a = fv[k], b = fv[fStart[f] + (k - fStart[f] + 1) % m], lo = a < b ? a : b, hi = a < b ? b : a;
			key[k] = (uint64_t)lo << 32 | hi;
		}
		std::vector<uint32_t> order( C );
		for (uint32_t k = 0; k < C; k++) order[k] = k;
		std::sort( order.begin(), order.end(), [&]( uint32_t x, uint32_t y ) { return key[x] < key[y] || (key[x] == key[y] && x < y); } );
		std::vector<uint32_t> cornerFace( C );
		for (uint32_t f = 0; f < nF; f++) for (uint32_t k = fStart[f]; k < fStart[f + 1]; k++) cornerFace[k] = f;
		fe.assign( C, 0 ), ev.clear(), ef.clear(), many.clear();
		for (uint32_t s = 0; s < C; )
		{
			uint32_t t = s + 1;
			while (t < C && key[order[t]] == key[order[s]]) t++;
			const uint32_t e = (uint32_t)many.size();
			ev.push_back( (uint32_t)(key[order[s]] >> 32) ), ev.push_back( (uint32_t)key[order[s]] );
			ef.push_back( cornerFace[order[s]] ), ef.push_back( t - s > 1 ? cornerFace[order[s + 1]] : ~0u );
			many.push_back( t - s > 2 ? 1 : 0 );
			for (uint32_t k = s; k < t; k++) fe[order[k]] = e;
			s = t;
		}
		es.assign( many.size(), 0.0f ), vs.assign( nV, 0.0f );
		vStart.assign( nV + 1, 0 ), vfStart.assign( nV + 1, 0 );
		for (uint32_t e = 0; e < E(); e++) vStart[ev[2 * e] + 1]++, vStart[ev[2 * e + 1] + 1]++;
		for (uint32_t k = 0; k < C; k++) vfStart[fv[k] + 1]++;
		for (uint32_t v = 0; v < nV; v++) vStart[v + 1] += vStart[v], vfStart[v + 1] += vfStart[v];
		vEdge.resize( vStart[nV] ), vFace.resize( vfStart[nV] );
		std::vector<uint32_t> fill( vStart.begin(), vStart.end() - 1 ), fillF( vfStart.begin(), vfStart.end() - 1 );
		for (uint32_t e = 0; e < E(); e++) vEdge[fill[ev[2 * e]]++] = e, vEdge[fill[ev[2 * e + 1]]++] = e;
		for (uint32_t k = 0; k < C; k++) vFace[fillF[fv[k]]++] = cornerFace[k];
	}
};

inline float Decrement( const float s ) { return s >= SubdivMesh::SHARP ? s : (s > 1 ? s - 1 : 0.0f); }

// A vertex's classification: 0 smooth (fewer than two sharp edges), 1 crease (two), 2 corner (more, or a sharp corner)
struct VertexClass
{
	uint32_t rule[2] = {}, ends[2][2] = {};	// [0] the parent (current sharpness), [1] the child (decremented)
	float w = 1;							// the parent rule's weight when the two differ
};
inline VertexClass Classify( const Level& L, const uint32_t v )
{
	VertexClass c;
	uint32_t count[2] = {};
	float sum = 0;
	for (uint32_t k = L.vStart[v]; k < L.vStart[v + 1]; k++)
	{
		const uint32_t e = L.vEdge[k];
		const float s = L.Sharpness( e );
		if (s <= 0) continue;
		if (count[0] < 2) c.ends[0][count[0]] = L.Other( e, v );
		count[0]++, sum += s < 1 ? s : 1;
		if (Decrement( s ) > 0) { if (count[1] < 2) c.ends[1][count[1]] = L.Other( e, v ); count[1]++; }
	}
	const float vs = L.vs[v], vc = Decrement( vs );
	c.rule[0] = vs > 0 || count[0] > 2 ? 2 : (count[0] == 2 ? 1 : 0);
	c.rule[1] = vc > 0 || count[1] > 2 ? 2 : (count[1] == 2 ? 1 : 0);
	if (c.rule[0] != c.rule[1]) c.w = c.rule[0] == 2 && count[0] <= 2 ? (vs < 1 ? vs : 1) : (count[0] ? sum / count[0] : 1);
	return c;
}

// One uniform refinement step.
inline void Refine( const Level& L, Level& C, const bool loop )
{
	const uint32_t nV = L.V(), nF = L.F(), nE = L.E(), facePts = loop ? 0 : nF, base = nV + facePts;
	C.P.assign( base + nE, bvhvec3( 0 ) );
	// face points
	if (!loop) for (uint32_t f = 0; f < nF; f++)
	{
		bvhvec3 s( 0 );
		for (uint32_t k = L.fStart[f]; k < L.fStart[f + 1]; k++) s += L.P[L.fv[k]];
		C.P[nV + f] = s * (1.0f / (float)L.Size( f ));
	}
	// edge points
	for (uint32_t e = 0; e < nE; e++)
	{
		const uint32_t a = L.ev[2 * e], b = L.ev[2 * e + 1];
		const bvhvec3 sharp = (L.P[a] + L.P[b]) * 0.5f;
		const float s = L.Sharpness( e );
		bvhvec3 p = sharp;
		if (s < 1)
		{
			bvhvec3 smooth;
			if (!loop) smooth = (L.P[a] + L.P[b] + C.P[nV + L.ef[2 * e]] + C.P[nV + L.ef[2 * e + 1]]) * 0.25f;
			else
			{
				bvhvec3 opp( 0 );
				for (uint32_t i = 0; i < 2; i++)
				{
					const uint32_t f = L.ef[2 * e + i];
					for (uint32_t k = L.fStart[f]; k < L.fStart[f + 1]; k++) if (L.fv[k] != a && L.fv[k] != b) opp += L.P[L.fv[k]];
				}
				smooth = (L.P[a] + L.P[b]) * 0.375f + opp * 0.125f;
			}
			p = s <= 0 ? smooth : smooth + (sharp - smooth) * s;
		}
		C.P[base + e] = p;
	}
	// vertex points
	for (uint32_t v = 0; v < nV; v++)
	{
		const VertexClass c = Classify( L, v );
		const bvhvec3 S = L.P[v];
		auto rule = [&]( const uint32_t r, const uint32_t* ends ) -> bvhvec3 {
			if (r == 2) return S;
			if (r == 1) return (L.P[ends[0]] + S * 6.0f + L.P[ends[1]]) * 0.125f;
			const uint32_t n = L.vStart[v + 1] - L.vStart[v];
			if (n == 0) return S;
			bvhvec3 ring( 0 );
			for (uint32_t k = L.vStart[v]; k < L.vStart[v + 1]; k++) ring += L.P[L.Other( L.vEdge[k], v )];
			if (loop)
			{
				const double cs = 0.375 + 0.25 * cos( 6.283185307179586 / n ), beta = (0.625 - cs * cs) / n;
				return S * (float)(1 - n * beta) + ring * (float)beta;
			}
			bvhvec3 Q( 0 );
			const uint32_t m = L.vfStart[v + 1] - L.vfStart[v];
			for (uint32_t k = L.vfStart[v]; k < L.vfStart[v + 1]; k++) Q += C.P[nV + L.vFace[k]];
			Q = Q * (1.0f / (float)m);
			const bvhvec3 R = (S * (float)n + ring) * (0.5f / (float)n); // the mean of the edge midpoints
			return (Q + R * 2.0f + S * (float)(n - 3)) * (1.0f / (float)n);
		};
		const bvhvec3 p0 = rule( c.rule[0], c.ends[0] );
		C.P[v] = c.rule[0] == c.rule[1] ? p0 : rule( c.rule[1], c.ends[1] ) * (1 - c.w) + p0 * c.w;
	}
	// child faces, in the parent's orientation
	C.fStart.assign( 1, 0 ), C.fv.clear(), C.fuv.clear();
	const bool uv = !L.fuv.empty();
	for (uint32_t f = 0; f < nF; f++)
	{
		const uint32_t s = L.fStart[f], m = L.Size( f );
		bvhvec2 centre( 0 );
		if (uv) { for (uint32_t k = 0; k < m; k++) centre += L.fuv[s + k]; centre = centre * (1.0f / (float)m); }
		if (!loop) for (uint32_t k = 0; k < m; k++)
		{
			const uint32_t kp = (k + m - 1) % m;
			const uint32_t q[4] = { L.fv[s + k], base + L.fe[s + k], nV + f, base + L.fe[s + kp] };
			for (uint32_t i = 0; i < 4; i++) C.fv.push_back( q[i] );
			C.fStart.push_back( (uint32_t)C.fv.size() );
			if (uv)
			{
				const bvhvec2 a = L.fuv[s + k], b = L.fuv[s + (k + 1) % m], z = L.fuv[s + kp];
				C.fuv.push_back( a ), C.fuv.push_back( (a + b) * 0.5f ), C.fuv.push_back( centre ), C.fuv.push_back( (a + z) * 0.5f );
			}
		}
		else
		{
			const uint32_t v0 = L.fv[s], v1 = L.fv[s + 1], v2 = L.fv[s + 2], m0 = base + L.fe[s], m1 = base + L.fe[s + 1], m2 = base + L.fe[s + 2];
			const uint32_t t[12] = { v0, m0, m2, v1, m1, m0, v2, m2, m1, m0, m1, m2 };
			for (uint32_t i = 0; i < 12; i++) { C.fv.push_back( t[i] ); if (i % 3 == 2) C.fStart.push_back( (uint32_t)C.fv.size() ); }
			if (uv)
			{
				const bvhvec2 u0 = L.fuv[s], u1 = L.fuv[s + 1], u2 = L.fuv[s + 2], w0 = (u0 + u1) * 0.5f, w1 = (u1 + u2) * 0.5f, w2 = (u2 + u0) * 0.5f;
				const bvhvec2 tu[12] = { u0, w0, w2, u1, w1, w0, u2, w2, w1, w0, w1, w2 };
				for (uint32_t i = 0; i < 12; i++) C.fuv.push_back( tu[i] );
			}
		}
	}
	C.Connect();
	// sharpness: the halves of a parent edge, and the vertex points, one step less sharp
	for (uint32_t e = 0; e < C.E(); e++)
	{
		const uint32_t a = C.ev[2 * e], b = C.ev[2 * e + 1]; // a < b: a vertex point and an edge point
		if (a < nV && b >= base) C.es[e] = Decrement( L.es[b - base] );
	}
	for (uint32_t v = 0; v < nV; v++) C.vs[v] = Decrement( L.vs[v] );
}

// The limit positions and unit normals of a level's vertices.
inline void Limit( const Level& L, const bool loop, std::vector<bvhvec3>& pos, std::vector<bvhvec3>& nrm )
{
	const uint32_t nV = L.V();
	pos.resize( nV ), nrm.assign( nV, bvhvec3( 0 ) );
	std::vector<uint8_t> smooth( nV, 0 );
	for (uint32_t v = 0; v < nV; v++)
	{
		const VertexClass c = Classify( L, v );
		const bvhvec3 S = L.P[v];
		const uint32_t n = L.vStart[v + 1] - L.vStart[v];
		auto rule = [&]( const uint32_t r, const uint32_t* ends ) -> bvhvec3 {
			if (r == 2 || n == 0) return S;
			if (r == 1) return (L.P[ends[0]] + S * 4.0f + L.P[ends[1]]) * (1.0f / 6.0f);
			bvhvec3 ring( 0 );
			for (uint32_t k = L.vStart[v]; k < L.vStart[v + 1]; k++) ring += L.P[L.Other( L.vEdge[k], v )];
			if (loop)
			{
				const double cs = 0.375 + 0.25 * cos( 6.283185307179586 / n ), beta = (0.625 - cs * cs) / n, g = 1 / (n + 0.375 / beta);
				return S * (float)(1 - n * g) + ring * (float)g;
			}
			bvhvec3 diag( 0 );
			for (uint32_t k = L.vfStart[v]; k < L.vfStart[v + 1]; k++)
			{
				const uint32_t f = L.vFace[k], s = L.fStart[f];
				for (uint32_t i = 0; i < 4; i++) if (L.fv[s + i] == v) { diag += L.P[L.fv[s + (i + 2) % 4]]; break; }
			}
			return (S * (float)(n * n) + ring * 4.0f + diag) * (1.0f / (float)(n * (n + 5)));
		};
		const bvhvec3 p0 = rule( c.rule[0], c.ends[0] );
		pos[v] = c.rule[0] == c.rule[1] ? p0 : rule( c.rule[1], c.ends[1] ) * (1 - c.w) + p0 * c.w;
		smooth[v] = c.rule[0] == 0 && c.rule[1] == 0;
	}
	// every vertex: the area-weighted normals of its faces at the limit positions (the fallback, and the orientation)
	for (uint32_t f = 0; f < L.F(); f++)
	{
		const uint32_t s = L.fStart[f], m = L.Size( f );
		bvhvec3 nf( 0 );
		for (uint32_t k = 0; k < m; k++) nf += tinybvh_cross( pos[L.fv[s + k]], pos[L.fv[s + (k + 1) % m]] ); // Newell
		for (uint32_t k = 0; k < m; k++) nrm[L.fv[s + k]] += nf;
	}
	// smooth vertices with a closed, consistently oriented fan: the tangent masks on the control points
	std::vector<uint32_t> ring;
	for (uint32_t v = 0; v < nV; v++) if (smooth[v])
	{
		const uint32_t n = L.vStart[v + 1] - L.vStart[v], m = L.vfStart[v + 1] - L.vfStart[v];
		if (n < 3 || m != n) continue;
		ring.clear();
		auto corner = [&]( const uint32_t f, uint32_t& next, uint32_t& prev, uint32_t& diag ) {
			const uint32_t s = L.fStart[f], sz = L.Size( f );
			for (uint32_t i = 0; i < sz; i++) if (L.fv[s + i] == v) { next = L.fv[s + (i + 1) % sz], prev = L.fv[s + (i + sz - 1) % sz], diag = L.fv[s + (i + 2) % sz]; return; }
		};
		uint32_t f = L.vFace[L.vfStart[v]], ok = 1;
		for (uint32_t i = 0; i < n && ok; i++)
		{
			uint32_t next = 0, prev = 0, diag = 0;
			corner( f, next, prev, diag );
			ring.push_back( next ), ring.push_back( diag );
			if (i + 1 == n) { ok = ring[0] == prev; break; }
			ok = 0;
			for (uint32_t k = L.vfStart[v]; k < L.vfStart[v + 1]; k++)
			{
				uint32_t nx = 0, pv = 0, dg = 0;
				corner( L.vFace[k], nx, pv, dg );
				if (nx == prev) { f = L.vFace[k], ok = 1; break; }
			}
		}
		if (!ok) continue;
		bvhvec3 t1( 0 ), t2( 0 );
		const double a = 6.283185307179586 / n;
		const double A = 1 + cos( a ) + cos( a * 0.5 ) * sqrt( 2 * (9 + cos( a )) );
		for (uint32_t i = 0; i < n; i++)
		{
			const float ci = (float)cos( a * i ), si = (float)sin( a * i ), cn = (float)cos( a * (i + 1) ), sn = (float)sin( a * (i + 1) );
			const bvhvec3 e = L.P[ring[2 * i]], d = L.P[ring[2 * i + 1]];
			if (loop) t1 += e * ci, t2 += e * si;
			else t1 += e * ((float)A * ci) + d * (ci + cn), t2 += e * ((float)A * si) + d * (si + sn);
		}
		bvhvec3 nn = tinybvh_cross( t1, t2 );
		if (tinybvh_dot( nn, nrm[v] ) < 0) nn = nn * -1.0f;
		if (tinybvh_length( nn ) > 0) nrm[v] = nn;
	}
	for (uint32_t v = 0; v < nV; v++) { const float l = tinybvh_length( nrm[v] ); nrm[v] = l > 0 ? nrm[v] * (1.0f / l) : bvhvec3( 0, 0, 1 ); }
}

// Level 0 from a SubdivMesh: faces, edges, creases and corners.
inline void FromMesh( const SubdivMesh& m, Level& L )
{
	BVH_FATAL_ERROR_IF( m.faceCount > 0 && (!m.positions || !m.indices), "SubdivMesh: missing positions or indices." );
	L.P.resize( m.vertexCount );
	for (uint32_t v = 0; v < m.vertexCount; v++) L.P[v] = tinybvh_xyz( m.positions[v] );
	L.fStart.assign( 1, 0 ), L.fv.clear(), L.fuv.clear();
	for (uint32_t f = 0; f < m.faceCount; f++)
	{
		const uint32_t sz = m.faceSizes ? m.faceSizes[f] : 3, s = L.fStart[f];
		BVH_FATAL_ERROR_IF( sz < 3, "SubdivMesh: a face needs three vertices or more." );
		BVH_FATAL_ERROR_IF( m.scheme == SubdivMesh::LOOP && sz != 3, "SubdivMesh: Loop subdivision needs triangles." );
		for (uint32_t k = 0; k < sz; k++)
		{
			BVH_FATAL_ERROR_IF( m.indices[s + k] >= m.vertexCount, "SubdivMesh: index out of range." );
			L.fv.push_back( m.indices[s + k] );
			if (m.uvs) L.fuv.push_back( m.uvs[s + k] );
		}
		L.fStart.push_back( s + sz );
	}
	L.Connect();
	for (uint32_t i = 0; i < m.creaseCount; i++)
	{
		const uint32_t e = L.FindEdge( m.creaseEdges[2 * i], m.creaseEdges[2 * i + 1] );
		BVH_FATAL_ERROR_IF( e == ~0u, "SubdivMesh: a crease edge is not an edge of the cage." );
		L.es[e] = m.creaseSharpness[i] > 0 ? m.creaseSharpness[i] : 0.0f;
	}
	for (uint32_t i = 0; i < m.cornerCount; i++)
	{
		BVH_FATAL_ERROR_IF( m.corners[i] >= m.vertexCount, "SubdivMesh: a corner index is out of range." );
		L.vs[m.corners[i]] = m.cornerSharpness[i] > 0 ? m.cornerSharpness[i] : 0.0f;
	}
}

inline bool AllQuads( const Level& L ) { for (uint32_t f = 0; f < L.F(); f++) if (L.Size( f ) != 4) return false; return true; }

} // namespace subdiv

SubdivSurface::~SubdivSurface() { Release(); }

SubdivSurface::SubdivSurface( SubdivSurface&& other ) noexcept
{
	positions = other.positions, normals = other.normals, indices = other.indices;
	vertexCount = other.vertexCount, triCount = other.triCount, context = other.context;
	other.positions = 0, other.normals = 0, other.indices = 0, other.vertexCount = other.triCount = 0;
}

SubdivSurface& SubdivSurface::operator=( SubdivSurface&& other ) noexcept
{
	if (this != &other) this->~SubdivSurface(), new (this) SubdivSurface( tinybvh_move( other ) );
	return *this;
}

void SubdivSurface::Release()
{
	context.free( positions, context.userdata ), context.free( normals, context.userdata ), context.free( indices, context.userdata );
	positions = 0, normals = 0, indices = 0, vertexCount = triCount = 0;
}

void SubdivSurface::Tessellate( const SubdivMesh& mesh, const uint32_t levels )
{
	Release();
	const bool loop = mesh.scheme == SubdivMesh::LOOP;
	subdiv::Level L, C;
	subdiv::FromMesh( mesh, L );
	BVH_FATAL_ERROR_IF( !loop && levels == 0 && !subdiv::AllQuads( L ), "SubdivSurface::Tessellate( .. ), Catmull-Clark needs levels >= 1 for faces other than quads." );
	L.fuv.clear();
	for (uint32_t l = 0; l < levels; l++) subdiv::Refine( L, C, loop ), std::swap( L, C );
	std::vector<bvhvec3> pos, nrm;
	subdiv::Limit( L, loop, pos, nrm );
	vertexCount = L.V();
	positions = (bvhvec4*)context.malloc( (size_t)vertexCount * sizeof( bvhvec4 ), context.userdata );
	normals = (bvhvec3*)context.malloc( (size_t)vertexCount * sizeof( bvhvec3 ) + 4, context.userdata );
	for (uint32_t v = 0; v < vertexCount; v++) positions[v] = bvhvec4( pos[v], 0 ), normals[v] = nrm[v];
	triCount = loop ? L.F() : 2 * L.F();
	indices = (uint32_t*)context.malloc( (size_t)triCount * 3 * 4 + 4, context.userdata );
	uint32_t* t = indices;
	for (uint32_t f = 0; f < L.F(); f++)
	{
		const uint32_t* q = &L.fv[L.fStart[f]];
		if (loop) t[0] = q[0], t[1] = q[1], t[2] = q[2], t += 3;
		else t[0] = q[0], t[1] = q[1], t[2] = q[3], t[3] = q[2], t[4] = q[3], t[5] = q[1], t += 6;
	}
}

// BVH_Displaced implementation
// ----------------------------------------------------------------------------
// The surface, the zero tree and the GPU data are described with the class. Every function that rounds a hit or a
// vertex (MicroVertex, TestBlock, SetHitBary) is out of line, so all its callers get the same floats also when the
// compiler fuses multiply-adds.

BVH_Displaced::~BVH_Displaced() { Release(); }

void BVH_Displaced::Release()
{
	AlignedFree( corner ), AlignedFree( mapData ), AlignedFree( microH ), AlignedFree( microH16 ), AlignedFree( curve );
	AlignedFree( gpuNode ), AlignedFree( gpuFaceList ), AlignedFree( gpuFace ), AlignedFree( gpuRange );
	AlignedFree( gpuItem ), AlignedFree( gpuItemNode );
	corner = 0, mapData = 0, microH = 0, microH16 = 0, curve = 0, h16Lo = h16Step = 0, lateralMax = lateralRms = surfaceMax = surfaceRms = 0;
	gpuNode = 0, gpuFaceList = 0, gpuFace = 0, gpuRange = 0, gpuNodes = gpuStack = 0, gpuOptions[0] = 0;
	gpuItem = 0, gpuItemNode = 0, gpuItems = gpuItemNodes = itemLevel = 0;
	memset( gpuMeta, 0, sizeof( gpuMeta ) );
	mapW = mapH = 0, gridLevel = 0, gridN = 1, mapLogW = 0;
	triCount = idxCount = usedNodes = allocatedNodes = 0;
}

BVH_Displaced::BVH_Displaced( BVH_Displaced&& other ) noexcept
{
	(BVHBase&)*this = (const BVHBase&)other;
	displacementSettings = other.displacementSettings;
	corner = other.corner, mapData = other.mapData, mapW = other.mapW, mapH = other.mapH, mapLogW = other.mapLogW;
	gridLevel = other.gridLevel, gridN = other.gridN, microH = other.microH, curve = other.curve;
	microH16 = other.microH16, h16Lo = other.h16Lo, h16Step = other.h16Step;
	lateralMax = other.lateralMax, lateralRms = other.lateralRms, surfaceMax = other.surfaceMax, surfaceRms = other.surfaceRms;
	gpuNode = other.gpuNode, gpuFaceList = other.gpuFaceList, gpuFace = other.gpuFace, gpuRange = other.gpuRange;
	gpuNodes = other.gpuNodes, gpuStack = other.gpuStack, memcpy( gpuMeta, other.gpuMeta, sizeof( gpuMeta ) );
	gpuItem = other.gpuItem, gpuItemNode = other.gpuItemNode, gpuItems = other.gpuItems, gpuItemNodes = other.gpuItemNodes, itemLevel = other.itemLevel;
	memcpy( gpuOptions, other.gpuOptions, sizeof( gpuOptions ) );
	other.corner = 0, other.mapData = 0, other.microH = 0, other.microH16 = 0, other.curve = 0;
	other.gpuNode = 0, other.gpuFaceList = 0, other.gpuFace = 0, other.gpuRange = 0, other.gpuItem = 0, other.gpuItemNode = 0;
	other.Release();
}

BVH_Displaced& BVH_Displaced::operator=( BVH_Displaced&& other ) noexcept
{
	if (this != &other) this->~BVH_Displaced(), new (this) BVH_Displaced( tinybvh_move( other ) );
	return *this;
}

// The bilinear height sample the surface is defined with (wrapping).
float BVH_Displaced::Height( const bvhvec2& uv ) const
{
	const float x = uv.x * mapW - 0.5f, y = uv.y * mapH - 0.5f, fx = floorf( x ), fy = floorf( y );
	const float ax = x - fx, ay = y - fy;
	// the texels ix .. ix + 1, iy .. iy + 1, wrapped by masks (the sides are powers of two)
	const int32_t W = (int32_t)mapW, H = (int32_t)mapH, x0 = (int32_t)fx & (W - 1), y0 = (int32_t)fy & (H - 1);
	const int32_t x1 = (x0 + 1) & (W - 1), r0 = y0 << mapLogW, r1 = ((y0 + 1) & (H - 1)) << mapLogW;
	const float t00 = mapData[x0 + r0], t10 = mapData[x1 + r0], t01 = mapData[x0 + r1], t11 = mapData[x1 + r1];
	const float top = t00 + (t10 - t00) * ax, bottom = t01 + (t11 - t01) * ax;
	return displacementSettings.heightOffset + displacementSettings.heightScale * (top + (bottom - top) * ay);
}

// P and D of micro-vertex (i, j) of face f, and its uv when uv != 0: corners as stored, base edges walked in canonical
// corner order (the smaller position first), so neighbouring faces compute the same floats.
inline void BVH_Displaced::MicroFrame( const uint32_t f, const uint32_t i, const uint32_t j, bvhvec3& p, bvhvec3& d, bvhvec2* uv ) const
{
	const uint32_t c = f * 3, n = gridN;
	if (i + j == 0 || i == n || j == n) // a corner
	{
		const uint32_t k = c + (i == n ? 1 : (j == n ? 2 : 0));
		p = Pos( k ), d = Dir( k );
		if (uv) *uv = UV( k );
	}
	else if (j == 0 || i == 0 || i + j == n) // a base edge
	{
		uint32_t ca = j == 0 ? c : (i == 0 ? c : c + 1), cb = j == 0 ? c + 1 : c + 2, k = j == 0 ? i : j;
		bvhvec3 pa = Pos( ca ), pb = Pos( cb );
		if (pb.x < pa.x || (pb.x == pa.x && (pb.y < pa.y || (pb.y == pa.y && pb.z < pa.z)))) { const uint32_t t = ca; ca = cb, cb = t, k = n - k, pa = Pos( ca ), pb = Pos( cb ); }
		const float w = (float)k / (float)n;
		p = pa + (pb - pa) * w;
		const bvhvec3 da = Dir( ca ), db = Dir( cb );
		d = da + (db - da) * w;
		if (uv) { const bvhvec2 ua = UV( ca ), ub = UV( cb ); *uv = ua + (ub - ua) * w; }
	}
	else
	{
		const float invn = 1.0f / (float)n, b1 = (float)i * invn, b2 = (float)j * invn, b0 = (float)(n - i - j) * invn;
		p = Pos( c ) * b0 + Pos( c + 1 ) * b1 + Pos( c + 2 ) * b2;
		d = Dir( c ) * b0 + Dir( c + 1 ) * b1 + Dir( c + 2 ) * b2;
		if (uv) *uv = UV( c ) * b0 + UV( c + 1 ) * b1 + UV( c + 2 ) * b2;
	}
}

// The surface. Out of line on purpose: one compiled copy serves Build (baked heights: hOut), traversal and
// MicroTriangle, so a tessellated reference gets the very same floats, also under -ffast-math, with or without baked
// heights. The micro-vertex k / n of the way along a base edge is evaluated in one canonical corner order (the corner
// with the smaller position first), so both triangles that share the edge compute the same point.
TINYBVH_NOINLINE bvhvec4 BVH_Displaced::MicroVertex( const uint32_t f, const uint32_t i, const uint32_t j, float* hOut ) const
{
	const uint32_t n = gridN;
	const size_t hi = (size_t)f * ((n + 1) * (n + 2) / 2) + i * (2 * n + 3 - i) / 2 + j;
	const float* hb = microH ? microH + hi : 0;
	bvhvec3 p, d;
	bvhvec2 uv;
	MicroFrame( f, i, j, p, d, hb ? 0 : &uv );
	float h = hb ? (microH16 ? h16Lo + (float)microH16[hi] * h16Step : *hb) : Height( uv ); // bake16: the code, decoded exactly
	if (curve && !hb) h += CurveHeight( f, i, j ); // the curved base (baked heights hold it)
	if (hOut) *hOut = h;
	return bvhvec4( p + h * d, 0 );
}

// displacementSettings.bakeLimit: every micro-vertex's height, by MicroVertex itself (before the table is attached),
// when the table is small enough.
void BVH_Displaced::BakeHeights()
{
	const uint32_t n = gridN, perFace = (n + 1) * (n + 2) / 2;
	const double floats = (double)triCount * perFace;
	if (!triCount || (!subdivS && !(floats <= (double)displacementSettings.bakeLimit * mapW * mapH))) return;
	float* table = (float*)AlignedAlloc( (size_t)triCount * perFace * sizeof( float ) + 4 );
	const uint32_t slices = TaskCount( PoolAvailable(), triCount, 256, MT_PREP_MAX_TASKS );
	double latSum[MT_PREP_MAX_TASKS] = {}, surfSum[MT_PREP_MAX_TASKS] = {};
	float latMax[MT_PREP_MAX_TASKS] = {}, surfMax[MT_PREP_MAX_TASKS] = {};
	ParallelFor( PoolAvailable(), slices, [&]( uint32_t sl )
	{
		for (uint32_t f = SliceStart( triCount, sl, slices ); f < SliceStart( triCount, sl + 1, slices ); f++)
		{
			float* row = table + (size_t)f * perFace;
			if (!subdivS) { for (uint32_t i = 0; i <= n; i++) for (uint32_t j = 0; i + j <= n; j++) MicroVertex( f, i, j, row++ ); continue; }
			// Build( SubdivMesh ): the height that brings the micro-vertex nearest its limit point along D, plus the map
			const bvhvec3* S = subdivS + (size_t)f * perFace, * N = subdivN + (size_t)f * perFace;
			const bvhvec3 p0 = Pos( f * 3 ), p1 = Pos( f * 3 + 1 ), p2 = Pos( f * 3 + 2 );
			const float edge = (tinybvh_length( p1 - p0 ) + tinybvh_length( p2 - p1 ) + tinybvh_length( p0 - p2 )) / (3.0f * n);
			for (uint32_t i = 0; i <= n; i++) for (uint32_t j = 0; i + j <= n; j++)
			{
				bvhvec3 p, d;
				bvhvec2 uv;
				MicroFrame( f, i, j, p, d, &uv );
				const bvhvec3 s = *S++;
				const float dd = tinybvh_dot( d, d ), hs = dd > 0 ? tinybvh_dot( s - p, d ) / dd : 0.0f;
				*row++ = Height( uv ) + hs;
				const bvhvec3 off = s - (p + d * hs);
				const float lat = edge > 0 ? tinybvh_length( off ) / edge : 0.0f, surf = edge > 0 ? fabsf( tinybvh_dot( off, *N++ ) ) / edge : 0.0f;
				latSum[sl] += (double)lat * lat, latMax[sl] = tinybvh_max( latMax[sl], lat );
				surfSum[sl] += (double)surf * surf, surfMax[sl] = tinybvh_max( surfMax[sl], surf );
			}
		}
	} );
	microH = table;
	if (!subdivS) return;
	double sum = 0, sumS = 0;
	for (uint32_t sl = 0; sl < slices; sl++)
		sum += latSum[sl], sumS += surfSum[sl], lateralMax = tinybvh_max( lateralMax, latMax[sl] ), surfaceMax = tinybvh_max( surfaceMax, surfMax[sl] );
	lateralRms = (float)sqrt( sum / floats ), surfaceRms = (float)sqrt( sumS / floats );
}

// displacementSettings.bake16 (albert-054): the baked heights as 16-bit codes on one step for the whole mesh, so a
// micro-vertex that faces share gets one code. The step is the smallest power of two that spans the heights in 65535
// steps: code x step is then exact and lo + code x step rounds once, with or without a fused multiply-add, so the CPU
// and the kernel decode the same float. The float table keeps the decoded heights; the tree (BuildTree) is built from
// them, so its ranges bound the surface the codes describe.
void BVH_Displaced::BakeHeights16()
{
	if (!microH || !displacementSettings.bake16) return;
	const size_t count = (size_t)triCount * MicroHeightsPerFace();
	float lo = 1e30f, hi = -1e30f;
	for (size_t k = 0; k < count; k++) lo = microH[k] < lo ? microH[k] : lo, hi = microH[k] > hi ? microH[k] : hi;
	float step = 1.0f;
	const float need = (hi - lo) / 65535.0f;
	if (need > 0) { while (step < need) step *= 2; while (step * 0.5f >= need) step *= 0.5f; }
	microH16 = (uint16_t*)AlignedAlloc( count * 2 + 4 );
	h16Lo = lo, h16Step = step;
	for (size_t k = 0; k < count; k++)
	{
		const float c = need > 0 ? floorf( (microH[k] - lo) / step + 0.5f ) : 0;
		microH16[k] = (uint16_t)(c < 0 ? 0 : (c > 65535 ? 65535 : c));
		microH[k] = lo + (float)microH16[k] * step;
	}
}

// displacementSettings.curvedBase: per face the edge slopes and the centre value (GetCurve). Smits, Shirley and Stark,
// "Direct ray tracing of smoothed and displacement mapped triangles" (2000), section 4, with D_k = N_k / c_k: the edge
// curve a -> b is (1 - s) P_a + s P_b + g(s) ((1 - s) D_a + s D_b) with g(0) = g(1) = 0 and tangents normal to N_a and N_b
// at the ends, the lofts carry the edge curves across the face with the edge surface normals, and the blend weighs them
// by 3 b^2 - 2 b^3. Here only the centroid's blended height is used, to fit c (ruben-055: the cubic is within 2% of the
// full blend in traversal steps). The edge slopes are computed from the two corners alone, in canonical corner order,
// so both faces that share an edge store the same two floats.
void BVH_Displaced::BuildCurve()
{
	struct Cor { bvhvec3 P, D, N; float c; };
	auto slopes = []( const Cor& a, const Cor& b, float& g0, float& g1 )
	{
		const bvhvec3 ab = a.P - b.P;
		const float lim = 0.5f * tinybvh_length( ab ); // the guard
		g0 = a.c * tinybvh_dot( ab, a.N ), g1 = b.c * tinybvh_dot( ab, b.N );
		if (tinybvh_dot( a.N, b.N ) < 0 || !(fabsf( g0 ) < 1e30f) || !(fabsf( g1 ) < 1e30f)) g0 = g1 = 0;
		g0 = tinybvh_min( tinybvh_max( g0, -lim ), lim ), g1 = tinybvh_min( tinybvh_max( g1, -lim ), lim );
	};
	auto edge = [&]( const Cor& a, const Cor& b, const float s, float& g, float& gd )
	{
		float g0, g1;
		slopes( a, b, g0, g1 );
		const float r = 1 - s;
		g = g0 * s * r * r - g1 * s * s * r, gd = g0 * (r * r - 2 * s * r) - g1 * (2 * s * r - s * s);
	};
	auto edgeNormal = [&]( const Cor& a, const Cor& b, const float s ) // the edge surface normal (Smits eq. 10), unnormalized
	{
		float g, gd;
		edge( a, b, s, g, gd );
		const bvhvec3 T = (b.P - a.P) + (b.D - a.D) * g + (a.D * (1 - s) + b.D * s) * gd, nn = a.N * (1 - s) + b.N * s;
		return tinybvh_cross( tinybvh_cross( T, nn ), T );
	};
	auto loft = [&]( const Cor& ci, const Cor& cj, const Cor& ck, const float bi, const float bj, const float bk ) // Smits 4.4
	{
		const float ra = 1 - bi, den = bj + bk;
		if (!(den > 0)) return 0.0f;
		const float t = bk / den;
		float gA, gB, unused;
		edge( ci, cj, ra, gA, unused ), edge( ci, ck, ra, gB, unused );
		const bvhvec3 Pt = (ck.P - cj.P) * ra, Dt = (ck.D - cj.D) * ra, nA = edgeNormal( ci, cj, ra ), nB = edgeNormal( ci, ck, ra );
		const bvhvec3 DA = ci.D * bi + cj.D * ra, DB = ci.D * bi + ck.D * ra;
		const float dA = tinybvh_dot( DA, nA ), dB = tinybvh_dot( DB, nB ), lim = 0.5f * tinybvh_length( Pt );
		float sA = dA != 0 ? -tinybvh_dot( Pt + Dt * gA, nA ) / dA : 0, sB = dB != 0 ? -tinybvh_dot( Pt + Dt * gB, nB ) / dB : 0;
		if (fabsf( dA ) < 0.2f * tinybvh_length( DA ) * tinybvh_length( nA ) || !(fabsf( sA ) < 1e30f)) sA = 0; // the guard
		if (fabsf( dB ) < 0.2f * tinybvh_length( DB ) * tinybvh_length( nB ) || !(fabsf( sB ) < 1e30f)) sB = 0;
		sA = tinybvh_min( tinybvh_max( sA, -lim ), lim ), sB = tinybvh_min( tinybvh_max( sB, -lim ), lim );
		const float t2 = t * t, t3 = t2 * t;
		return (2 * t3 - 3 * t2 + 1) * gA + (t3 - 2 * t2 + t) * sA + (-2 * t3 + 3 * t2) * gB + (t3 - t2) * sB;
	};
	curve = (float*)AlignedAlloc( (size_t)triCount * 8 * sizeof( float ) );
	const uint32_t slices = TaskCount( PoolAvailable(), triCount, 1024, MT_PREP_MAX_TASKS );
	ParallelFor( PoolAvailable(), slices, [&]( uint32_t sl )
	{
		for (uint32_t f = SliceStart( triCount, sl, slices ); f < SliceStart( triCount, sl + 1, slices ); f++)
		{
			Cor C[3];
			for (uint32_t k = 0; k < 3; k++)
			{
				const bvhvec3 D = Dir( 3 * f + k );
				const float len = tinybvh_length( D );
				C[k] = Cor{ Pos( 3 * f + k ), D, len > 0 ? D * (1.0f / len) : bvhvec3( 0 ), len > 0 ? 1.0f / len : 0.0f };
			}
			float* G = curve + 8 * (size_t)f, sum = 0;
			uint32_t orient = 0;
			for (uint32_t k = 0; k < 3; k++)
			{
				const Cor &a = C[k], &b = C[(k + 1) % 3];
				const bool rev = b.P.x < a.P.x || (b.P.x == a.P.x && (b.P.y < a.P.y || (b.P.y == a.P.y && b.P.z < a.P.z)));
				slopes( rev ? b : a, rev ? a : b, G[2 * k], G[2 * k + 1] ); // canonical order
				orient |= (uint32_t)rev << k, sum += G[2 * k] - G[2 * k + 1]; // g0 - g1 in either direction: (-g1) - (-g0)
			}
			const float third = 1.0f / 3; // the centroid: equal blend weights
			const float target = (loft( C[0], C[1], C[2], third, third, third ) + loft( C[1], C[2], C[0], third, third, third ) + loft( C[2], C[0], C[1], third, third, third )) * third;
			const float cc = (27 * target - sum) * (1.0f / 6); // the cubic at the centroid: (sum + 6 c) / 27
			G[6] = fabsf( cc ) < 1e30f ? cc : 0.0f, G[7] = (float)orient;
		}
	} );
}

// h_s of micro-vertex (i, j) of face f (GetCurve): 0 at a corner, the edge curve in the edge's canonical corner order on a
// base edge (so both faces at the edge get the same floats), the cubic inside.
float BVH_Displaced::CurveHeight( const uint32_t f, const uint32_t i, const uint32_t j ) const
{
	const uint32_t c = f * 3, n = gridN;
	const float* G = curve + 8 * (size_t)f;
	if (i + j == 0 || i == n || j == n) return 0;
	if (j == 0 || i == 0 || i + j == n)
	{
		uint32_t a = j == 0 ? 0 : (i == 0 ? 0 : 1), b = j == 0 ? 1 : 2, k = j == 0 ? i : j;
		const bvhvec3 pa = Pos( c + a ), pb = Pos( c + b );
		if (pb.x < pa.x || (pb.x == pa.x && (pb.y < pa.y || (pb.y == pa.y && pb.z < pa.z)))) { const uint32_t t = a; a = b, b = t, k = n - k; }
		const uint32_t e = b == (a + 1) % 3 ? a : b; // edge a -> b is face edge a, else face edge b; stored a -> b either way
		const float s = (float)k / (float)n, r = 1 - s;
		return G[2 * e] * s * r * r - G[2 * e + 1] * s * s * r;
	}
	const uint32_t o = (uint32_t)G[7];
	float F[6]; // the slopes in the face's own edge directions
	for (uint32_t e = 0; e < 3; e++) F[2 * e] = (o >> e) & 1 ? -G[2 * e + 1] : G[2 * e], F[2 * e + 1] = (o >> e) & 1 ? -G[2 * e] : G[2 * e + 1];
	const float invn = 1.0f / (float)n, b1 = (float)i * invn, b2 = (float)j * invn, b0 = (float)(n - i - j) * invn;
	return b0 * b0 * b1 * F[0] - b0 * b1 * b1 * F[1] + b1 * b1 * b2 * F[2] - b1 * b2 * b2 * F[3] + b2 * b2 * b0 * F[4] - b2 * b0 * b0 * F[5] + 6 * b0 * b1 * b2 * G[6];
}

void BVH_Displaced::MicroGrid( const uint32_t local, uint32_t g[6] ) const
{
	const uint32_t cell = local >> 1, i = cell >> gridLevel, j = cell & (gridN - 1);
	if (!(local & 1)) g[0] = i, g[1] = j, g[2] = i + 1, g[3] = j, g[4] = i, g[5] = j + 1;
	else g[0] = i + 1, g[1] = j, g[2] = i + 1, g[3] = j + 1, g[4] = i, g[5] = j + 1;
}

bool BVH_Displaced::MicroValid( const uint32_t local ) const
{
	const uint32_t cell = local >> 1, i = cell / gridN, j = cell % gridN;
	return local < MicroSlots() && i + j + (local & 1) < gridN;
}

void BVH_Displaced::MicroTriangle( const uint32_t tri, const uint32_t local, bvhvec4& v0, bvhvec4& v1, bvhvec4& v2 ) const
{
	uint32_t g[6];
	MicroGrid( local, g );
	v0 = MicroVertex( tri, g[0], g[1] ), v1 = MicroVertex( tri, g[2], g[3] ), v2 = MicroVertex( tri, g[4], g[5] );
}


// The nearest hit's micro-barycentrics to base barycentrics; hit.prim = f. Out of line, as TestBlock: every Intersect
// call site reports the same u, v also when the compiler fuses multiply-adds.
TINYBVH_NOINLINE void BVH_Displaced::SetHitBary( const uint32_t f, const uint32_t local, Ray& ray ) const
{
	uint32_t g[6];
	MicroGrid( local, g );
	const float w = 1 - ray.hit.u - ray.hit.v, invn = 1.0f / (float)gridN;
	const float b1 = ((float)g[0] * w + (float)g[2] * ray.hit.u + (float)g[4] * ray.hit.v) * invn;
	const float b2 = ((float)g[1] * w + (float)g[3] * ray.hit.u + (float)g[5] * ray.hit.v) * invn;
	ray.hit.u = b1, ray.hit.v = b2, ray.hit.prim = f;
}


// The faces' root boxes (GetGPUFaces()), for the BVH the 4-wide tree is made from.
static void DispRootAABB( const uint32_t i, bvhvec3& bmin, bvhvec3& bmax, void* faces )
{
	const BVH_Displaced::GPUFace& g = ((const BVH_Displaced::GPUFace*)faces)[i];
	bmin = g.bmin, bmax = g.bmax;
}

// The items' boxes (GetGPUItems() before they are sorted), for the GPU's tree over them.
static void DispItemAABB( const uint32_t i, bvhvec3& bmin, bvhvec3& bmax, void* items )
{
	const BVH_Displaced::GPUItem& it = ((const BVH_Displaced::GPUItem*)items)[i];
	bmin = it.bmin, bmax = it.bmax;
}

// Node, 4-wide, from a binary tree whose leaves hold at most 16 faces: leaves reference the tree's primIdx order
// (first, count).
void BVH_Displaced::EmitNodes( BVH& tree, Node*& outNode, uint32_t& outCount )
{
	MBVH<4> m( context );
	m.ConvertFrom( tree );
	uint32_t capacity = 1;
	for (uint32_t i = 0; i < m.usedNodes; i++) capacity += m.mbvhNode[i].isLeaf() ? 0 : 1;
	outNode = (Node*)AlignedAlloc( (size_t)capacity * sizeof( Node ) );
	auto leafRef = []( const uint32_t first, const uint32_t count ) { return LEAF_BIT | ((count - 1) << 27) | first; };
	auto setBox = [&]( Node& n, const uint32_t k, const bvhvec3& bmin, const bvhvec3& bmax )
	{
		n.xmin[k] = bmin.x, n.ymin[k] = bmin.y, n.zmin[k] = bmin.z, n.xmax[k] = bmax.x, n.ymax[k] = bmax.y, n.zmax[k] = bmax.z;
	};
	struct Task { uint32_t src, parent, lane; };
	constexpr uint32_t stackSize = 3 * TINYBVH_STACK_SIZE + 4;
	Task stack[stackSize];
	uint32_t sp = 0, next = 0;
	stack[sp++] = { 0, 0, 0 };
	while (sp)
	{
		const Task t = stack[--sp];
		const MBVH<4>::MBVHNode& src = m.mbvhNode[t.src];
		const uint32_t self = next++;
		if (self > 0) outNode[t.parent].child[t.lane] = self;
		for (uint32_t k = 0; k < 4; k++) setBox( outNode[self], k, bvhvec3( 1e30f ), bvhvec3( 1e30f ) ), outNode[self].child[k] = 0;
		if (src.isLeaf()) // a leaf root
		{
			setBox( outNode[self], 0, src.aabbMin, src.aabbMax );
			outNode[self].child[0] = leafRef( src.firstTri, src.triCount );
			continue;
		}
		BVH_FATAL_ERROR_IF( sp + src.childCount > stackSize, "BVH_Displaced::Build( .. ), tree too deep." );
		for (uint32_t k = src.childCount; k-- > 0; )
		{
			const MBVH<4>::MBVHNode& c = m.mbvhNode[src.child[k]];
			setBox( outNode[self], k, c.aabbMin, c.aabbMax );
			if (!c.isLeaf()) { stack[sp++] = { src.child[k], self, k }; continue; }
			outNode[self].child[k] = leafRef( c.firstTri, c.triCount );
		}
	}
	BVH_FATAL_ERROR_IF( next > capacity, "BVH_Displaced::Build( .. ), node count mismatch." );
	outCount = next;
}

// Per grandchild lane g of a cell, in range order (GetGPURanges: child k = g >> 2 = 2x + y, its child g & 3 = 2u + v): its
// row r = 2x + u and column c = 2y + v in the 4 x 4 block of cells of side S / 4, as floats, and its TestBlock bit 4r + c.
ALIGNED( 32 ) static const float dispGR[16] = { 0, 0, 1, 1, 0, 0, 1, 1, 2, 2, 3, 3, 2, 2, 3, 3 };
ALIGNED( 32 ) static const float dispGC[16] = { 0, 1, 0, 1, 2, 3, 2, 3, 0, 1, 0, 1, 2, 3, 2, 3 };
static const uint8_t dispGB[16] = { 0, 1, 4, 5, 2, 3, 6, 7, 8, 9, 12, 13, 10, 11, 14, 15 };

// The micro-triangles of the leaf squares (i0 + r, j0 + c) whose bit 4r + c is set in mask, under a cell of side S (2 or
// 4) at (i0, j0): per leaf the lower one, then the upper one unless the leaf is on the diagonal, by MicroVertex and the
// triangle test a BVH over them uses (TriHit), so the hits are a tessellated reference's. The lattice points
// (i0 + x, j0 + y), x, y in 0 .. S, on the face (i + j <= n) are computed once per call.
TINYBVH_NOINLINE bool BVH_Displaced::TestBlock( Ray& ray, const bool anyHit, const uint32_t f, const uint32_t i0, const uint32_t j0, const uint32_t S,
	uint32_t mask, uint32_t& local ) const
{
	float t, u, v;
	const uint32_t n = gridN, W = S + 1, points = W * W;
	bool hit = false;
#ifdef BVH_USESSE
	// With baked heights the points 8 (AVX) or 4 at a time, with MicroVertex's operations per lane; points on the face's
	// edges, and every point without baked heights, by MicroVertex.
	ALIGNED( 32 ) float X[32], Y[32], Z[32];
	if (microH)
	{
		const uint32_t c = f * 3, padded = (points + 7) & ~7u;
		const float* hb = microH + (size_t)f * ((n + 1) * (n + 2) / 2);
		ALIGNED( 32 ) float fi[32], fj[32], fk[32], hv[32];
		bool edge = false;
		for (uint32_t k = 0; k < padded; k++)
		{
			const uint32_t i = i0 + k / W, j = j0 + k % W;
			if (k >= points || i + j > n) { fi[k] = fj[k] = fk[k] = hv[k] = 0; continue; }
			fi[k] = (float)i, fj[k] = (float)j, fk[k] = (float)(n - i - j), hv[k] = hb[i * (2 * n + 3 - i) / 2 + j];
			edge |= i == 0 || j == 0 || i + j == n;
		}
		const float invn = 1.0f / (float)n;
		const bvhvec3 P0 = Pos( c ), P1 = Pos( c + 1 ), P2 = Pos( c + 2 ), D0 = Dir( c ), D1 = Dir( c + 1 ), D2 = Dir( c + 2 );
#ifdef BVH_USEAVX
		const __m256 vn = _mm256_set1_ps( invn );
		for (uint32_t k = 0; k < points; k += 8)
		{
			const __m256 b1 = _mm256_mul_ps( _mm256_load_ps( fi + k ), vn ), b2 = _mm256_mul_ps( _mm256_load_ps( fj + k ), vn );
			const __m256 b0 = _mm256_mul_ps( _mm256_load_ps( fk + k ), vn ), h = _mm256_load_ps( hv + k );
#define DISP_AXIS( a, OUT ) { \
				const __m256 pp = _mm256_add_ps( _mm256_add_ps( _mm256_mul_ps( _mm256_set1_ps( P0.a ), b0 ), _mm256_mul_ps( _mm256_set1_ps( P1.a ), b1 ) ), _mm256_mul_ps( _mm256_set1_ps( P2.a ), b2 ) ); \
				const __m256 dd = _mm256_add_ps( _mm256_add_ps( _mm256_mul_ps( _mm256_set1_ps( D0.a ), b0 ), _mm256_mul_ps( _mm256_set1_ps( D1.a ), b1 ) ), _mm256_mul_ps( _mm256_set1_ps( D2.a ), b2 ) ); \
				_mm256_store_ps( OUT + k, _mm256_add_ps( pp, _mm256_mul_ps( h, dd ) ) ); }
			DISP_AXIS( x, X ) DISP_AXIS( y, Y ) DISP_AXIS( z, Z )
#undef DISP_AXIS
		}
#else
		const __m128 vn = _mm_set1_ps( invn );
		for (uint32_t k = 0; k < points; k += 4)
		{
			const __m128 b1 = _mm_mul_ps( _mm_load_ps( fi + k ), vn ), b2 = _mm_mul_ps( _mm_load_ps( fj + k ), vn );
			const __m128 b0 = _mm_mul_ps( _mm_load_ps( fk + k ), vn ), h = _mm_load_ps( hv + k );
#define DISP_AXIS( a, OUT ) { \
				const __m128 pp = _mm_add_ps( _mm_add_ps( _mm_mul_ps( _mm_set1_ps( P0.a ), b0 ), _mm_mul_ps( _mm_set1_ps( P1.a ), b1 ) ), _mm_mul_ps( _mm_set1_ps( P2.a ), b2 ) ); \
				const __m128 dd = _mm_add_ps( _mm_add_ps( _mm_mul_ps( _mm_set1_ps( D0.a ), b0 ), _mm_mul_ps( _mm_set1_ps( D1.a ), b1 ) ), _mm_mul_ps( _mm_set1_ps( D2.a ), b2 ) ); \
				_mm_store_ps( OUT + k, _mm_add_ps( pp, _mm_mul_ps( h, dd ) ) ); }
			DISP_AXIS( x, X ) DISP_AXIS( y, Y ) DISP_AXIS( z, Z )
#undef DISP_AXIS
		}
#endif
		if (edge) for (uint32_t k = 0; k < points; k++)
		{
			const uint32_t i = i0 + k / W, j = j0 + k % W;
			if (i + j <= n && (i == 0 || j == 0 || i + j == n)) { const bvhvec4 w = MicroVertex( f, i, j ); X[k] = w.x, Y[k] = w.y, Z[k] = w.z; }
		}
	}
	else for (uint32_t k = 0; k < points; k++)
	{
		const uint32_t i = i0 + k / W, j = j0 + k % W;
		if (i + j <= n) { const bvhvec4 w = MicroVertex( f, i, j ); X[k] = w.x, Y[k] = w.y, Z[k] = w.z; }
	}
	// The micro-triangles of the leaves whose bit is set, in order, with the triangle test a BVH over them uses (TriHit):
	// the same code as the tessellated reference's, so the hits are its hits also where the compiler fuses multiply-adds.
	for (uint32_t g = 0; mask; g++, mask >>= 1)
	{
		if (!(mask & 1)) continue;
		const uint32_t i = i0 + (g >> 2), j = j0 + (g & 3), k = (g >> 2) * W + (g & 3);
		const uint32_t tri[2][3] = { { k, k + W, k + 1 }, { k + W, k + W + 1, k + 1 } }; // MicroTriangle's vertex order
		for (uint32_t s = 0, ns = i + j + 2 <= n ? 2 : 1; s < ns; s++)
		{
			const uint32_t* w = tri[s];
			const bvhvec3 va( X[w[0]], Y[w[0]], Z[w[0]] ), vb( X[w[1]], Y[w[1]], Z[w[1]] ), vc( X[w[2]], Y[w[2]], Z[w[2]] );
			if (!TriHit( ray, va, vb, vc, t, u, v )) continue;
			if (anyHit) return true;
			ray.hit.t = t, ray.hit.u = u, ray.hit.v = v, hit = true;
			local = 2 * (i * n + j) + s;
		}
	}
#else
	bvhvec4 vert[25];
	uint32_t have = 0;
	for (uint32_t g = 0; mask; g++, mask >>= 1)
	{
		if (!(mask & 1)) continue;
		const uint32_t i = i0 + (g >> 2), j = j0 + (g & 3), k = (g >> 2) * W + (g & 3);
		const uint32_t tri[2][3] = { { k, k + W, k + 1 }, { k + W, k + W + 1, k + 1 } };
		for (uint32_t s = 0, ns = i + j + 2 <= n ? 2 : 1; s < ns; s++)
		{
			for (uint32_t c = 0; c < 3; c++)
			{
				const uint32_t p = tri[s][c];
				if (!((have >> p) & 1)) vert[p] = MicroVertex( f, i0 + p / W, j0 + p % W ), have |= 1u << p;
			}
			if (!TriHit( ray, vert[tri[s][0]], vert[tri[s][1]], vert[tri[s][2]], t, u, v )) continue;
			if (anyHit) return true;
			ray.hit.t = t, ray.hit.u = u, ray.hit.v = v, hit = true;
			local = 2 * (i * n + j) + s;
		}
	}
	(void)points;
#endif
	return hit;
}

// The slab test: the distance at which a ray (origin O, reciprocal direction rD) enters the box [lo, hi], or 1e30 when
// it misses the box or enters it at or beyond tmax.
static inline float DispEnter( const bvhvec3& lo, const bvhvec3& hi, const bvhvec3& O, const bvhvec3& rD, const float tmax )
{
	const float x0 = (lo.x - O.x) * rD.x, x1 = (hi.x - O.x) * rD.x;
	const float y0 = (lo.y - O.y) * rD.y, y1 = (hi.y - O.y) * rD.y;
	const float z0 = (lo.z - O.z) * rD.z, z1 = (hi.z - O.z) * rD.z;
	const float tmin = tinybvh_max( tinybvh_max( tinybvh_min( x0, x1 ), tinybvh_min( y0, y1 ) ), tinybvh_max( tinybvh_min( z0, z1 ), 0.0f ) );
	const float tfar = tinybvh_min( tinybvh_min( tinybvh_max( x0, x1 ), tinybvh_max( y0, y1 ) ), tinybvh_max( z0, z1 ) );
	return tmin <= tfar && tmin < tmax ? tmin : 1e30f;
}

// A grid position's height (s = (hhi - hlo) * (1.0f / 65535.0f); GetGPURanges)
static inline float DispH( const uint32_t P, const float hlo, const float hhi, const float s ) { return P == 65535 ? hhi : hlo + (float)P * s; }

// The walk: base nodes nearest first, a face entered by its root box, then per face cell visit the boxes of its (up to)
// 16 grandchildren at once (the cell box of GetGPUFaces(), over the grandchildren's absolute ranges, GetGPURanges); a
// cell of side 4 tests the micro-triangles of the leaf squares whose box the ray hits, a cell of side 2 (odd levels) its
// four leaf squares. The stack holds the entries Build checked (WALK_STACK).
template <bool ANY> bool BVH_Displaced::Walk( Ray& ray, uint32_t& face, uint32_t& local, int32_t& visits ) const
{
	WalkEntry stack[WALK_STACK];
	uint32_t sp = 0;
	bool hit = false;
	stack[sp++] = { 0, ~0u, 0, 0 };
	const uint32_t n = gridN;
	const uint64_t perFace = GPURangesPerFace();
	const bvhvec3 O = ray.O, rD = ray.rD;
#ifdef BVH_USESSE
	const __m128 ox4 = _mm_set1_ps( O.x ), oy4 = _mm_set1_ps( O.y ), oz4 = _mm_set1_ps( O.z );
	const __m128 rx4 = _mm_set1_ps( rD.x ), ry4 = _mm_set1_ps( rD.y ), rz4 = _mm_set1_ps( rD.z ), zero4 = _mm_setzero_ps();
#endif
#ifdef BVH_USEAVX
	const __m256 zero8 = _mm256_setzero_ps();
#endif
	// the ray in the frame of face lf: lO = G (O - origin), lrD = 1 / (G D); t is the world t
	uint32_t lf = ~0u;
	bvhvec3 lO( 0 ), lrD( 0 );
	// entries onto the stack, farthest first, so the nearest ends on top (of equal ones, the later)
	auto push = [&]( WalkEntry* c, const uint32_t nc )
	{
		for (uint32_t x = 1; x < nc; x++)
		{
			const WalkEntry v = c[x];
			uint32_t y = x;
			while (y > 0 && c[y - 1].t < v.t) c[y] = c[y - 1], y--;
			c[y] = v;
		}
		BVH_FATAL_ERROR_IF( sp + nc > WALK_STACK, "BVH_Displaced::Intersect( .. ), stack overflow." );
		for (uint32_t x = 0; x < nc; x++) stack[sp++] = c[x];
	};
	while (sp)
	{
		const WalkEntry e = stack[--sp];
		if (!(e.t < ray.hit.t)) continue; // behind the nearest hit so far
		visits++;
		if (e.m == ~0u) // a base node: its slots, and the faces of a leaf slot by their root boxes
		{
			const Node& nd = gpuNode[e.a];
			ALIGNED( 16 ) float tn[4];
			uint32_t mask = 0;
		#ifdef BVH_USESSE
			const __m128 x0 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( nd.xmin ), ox4 ), rx4 ), x1 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( nd.xmax ), ox4 ), rx4 );
			const __m128 y0 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( nd.ymin ), oy4 ), ry4 ), y1 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( nd.ymax ), oy4 ), ry4 );
			const __m128 z0 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( nd.zmin ), oz4 ), rz4 ), z1 = _mm_mul_ps( _mm_sub_ps( _mm_loadu_ps( nd.zmax ), oz4 ), rz4 );
			const __m128 tmin = _mm_max_ps( _mm_max_ps( _mm_min_ps( x0, x1 ), _mm_min_ps( y0, y1 ) ), _mm_max_ps( _mm_min_ps( z0, z1 ), zero4 ) );
			const __m128 tfar = _mm_min_ps( _mm_min_ps( _mm_max_ps( x0, x1 ), _mm_max_ps( y0, y1 ) ), _mm_max_ps( z0, z1 ) );
			_mm_store_ps( tn, tmin );
			mask = (uint32_t)_mm_movemask_ps( _mm_and_ps( _mm_cmple_ps( tmin, tfar ), _mm_cmplt_ps( tmin, _mm_set1_ps( ray.hit.t ) ) ) );
		#else
			for (int k = 0; k < 4; k++)
			{
				tn[k] = DispEnter( bvhvec3( nd.xmin[k], nd.ymin[k], nd.zmin[k] ), bvhvec3( nd.xmax[k], nd.ymax[k], nd.zmax[k] ), O, rD, ray.hit.t );
				if (tn[k] < 1e30f) mask |= 1u << k;
			}
		#endif
			WalkEntry hits[4 * 16];
			uint32_t nh = 0;
			for (uint32_t k = 0; k < 4; k++)
			{
				const uint32_t c = nd.child[k];
				if (!((mask >> k) & 1) || !c) continue;
				if (!(c & LEAF_BIT)) { hits[nh++] = { c, ~0u, 0, tn[k] }; continue; }
				for (uint32_t x = c & (MAX_FACES - 1), end = x + ((c >> 27) & 15) + 1; x < end; x++)
				{
					const GPUFace& r = gpuFace[gpuFaceList[x]];
					const float t = DispEnter( r.bmin, r.bmax, O, rD, ray.hit.t );
					if (t < 1e30f) hits[nh++] = { gpuFaceList[x], 0, 0, t }; // the root: level 0, cell (0, 0)
				}
			}
			push( hits, nh );
			continue;
		}
		const uint32_t f = e.a, lvl = e.m, ca = e.cell & 0xffff, cb = e.cell >> 16, S = n >> lvl;
		const bool diag = ca + cb == (1u << lvl) - 1; // the cell is a diagonal one (its lower triangle)
		if (S == 2) // odd levels: the four leaf squares (three on the diagonal)
		{
			if (TestBlock( ray, ANY, f, 2 * ca, 2 * cb, 2, diag ? 0x13 : 0x33, local )) { if (ANY) return true; hit = true, face = f; }
			continue;
		}
		// the grandchildren (lvl + 2, 4 ca + r, 4 cb + c): per child its four children's ranges together (GetGPURanges), absolute
		const GPUFace& rec = gpuFace[f];
		const float flo = rec.hlo, fhi = rec.hhi, hs = (fhi - flo) * (1.0f / 65535.0f);
		if (f != lf) // the ray in the face's frame: G (O - origin), G D
		{
			const bvhvec3 d = O - rec.origin, D = ray.D;
			const float* G = rec.G;
			lO = bvhvec3( G[0] * d.x + G[1] * d.y + G[2] * d.z, G[3] * d.x + G[4] * d.y + G[5] * d.z, G[6] * d.x + G[7] * d.y + G[8] * d.z );
			lrD = tinybvh_safercp( bvhvec3( G[0] * D.x + G[1] * D.y + G[2] * D.z, G[3] * D.x + G[4] * D.y + G[5] * D.z, G[6] * D.x + G[7] * D.y + G[8] * D.z ) );
			lf = f;
		}
		// in the frame: lattice point (i, j) at height h is (i, j, 0) + h (DA + i DEi + j DEj)
		const float DA[3] = { rec.DA.x, rec.DA.y, rec.DA.z }, DEi[3] = { rec.DEi.x, rec.DEi.y, rec.DEi.z }, DEj[3] = { rec.DEj.x, rec.DEj.y, rec.DEj.z };
		const float ep[3] = { rec.epsU, rec.epsV, rec.epsW };
		const uint16_t* gq = gpuRange + ((size_t)f * perFace) * 2;
		// the children's groups: (0, 0) and (0, 1) in a row, (1, 0) and (1, 1) in the next row (a diagonal cell's (1, 1) is
		// empty: its group is another cell's, masked below)
		const uint64_t g0 = QIndex( lvl + 1, 2 * ca, 2 * cb ) + 1, g2 = QIndex( lvl + 1, 2 * ca + 1, 2 * cb ) + 1;
		const uint64_t grp[4] = { g0, g0 + 1, g2, g2 + 1 };
		ALIGNED( 32 ) float gl[16], gh[16], tt[16];
		{
		#ifdef BVH_USESSE
			const __m128i top4 = _mm_set1_epi32( 65535 );
			const __m128 hs4 = _mm_set1_ps( hs ), flo4 = _mm_set1_ps( flo ), fhi4 = _mm_set1_ps( fhi );
		#endif
			for (uint32_t r = 0; r < 4; r++) // child r's group: its (Pl, Ph) as Pl | Ph << 16, then DispH, 4 at once
			{
				const uint64_t rq = 4 * grp[r];
			#ifdef BVH_USESSE
				const __m128i raw = _mm_loadu_si128( (const __m128i*)(gq + 2 * rq) );
				const __m128i Cl = _mm_and_si128( raw, top4 ), Ch = _mm_srli_epi32( raw, 16 );
				_mm_store_ps( gl + 4 * r, _mm_blendv_ps( _mm_add_ps( flo4, _mm_mul_ps( _mm_cvtepi32_ps( Cl ), hs4 ) ), fhi4, _mm_castsi128_ps( _mm_cmpeq_epi32( Cl, top4 ) ) ) );
				_mm_store_ps( gh + 4 * r, _mm_blendv_ps( _mm_add_ps( flo4, _mm_mul_ps( _mm_cvtepi32_ps( Ch ), hs4 ) ), fhi4, _mm_castsi128_ps( _mm_cmpeq_epi32( Ch, top4 ) ) ) );
			#else
				for (uint32_t c = 0; c < 4; c++) gl[4 * r + c] = DispH( gq[2 * (rq + c)], flo, fhi, hs ), gh[4 * r + c] = DispH( gq[2 * (rq + c) + 1], flo, fhi, hs );
			#endif
			}
		}
		// the 16 boxes: per grandchild the min and max over its four corners of the point at hl and at hh, then +- eps
		const float fi0 = (float)(ca * S), fj0 = (float)(cb * S), qs = (float)(S >> 2);
		uint32_t mask = 0;
	#ifdef BVH_USEAVX
		for (uint32_t G = 0; G < 2; G++)
		{
			const __m256 hl = _mm256_load_ps( gl + 8 * G ), hh = _mm256_load_ps( gh + 8 * G ), q8 = _mm256_set1_ps( qs );
			const __m256 fiA = _mm256_add_ps( _mm256_set1_ps( fi0 ), _mm256_mul_ps( _mm256_load_ps( dispGR + 8 * G ), q8 ) ), fiB = _mm256_add_ps( fiA, q8 );
			const __m256 fjA = _mm256_add_ps( _mm256_set1_ps( fj0 ), _mm256_mul_ps( _mm256_load_ps( dispGC + 8 * G ), q8 ) ), fjB = _mm256_add_ps( fjA, q8 );
			__m256 lo[3], hi[3];
			for (uint32_t c = 0; c < 4; c++)
			{
				const __m256 fi = c & 1 ? fiB : fiA, fj = c & 2 ? fjB : fjA;
				for (uint32_t a = 0; a < 3; a++)
				{
					const __m256 P = a == 0 ? fi : (a == 1 ? fj : zero8);
					const __m256 D = _mm256_add_ps( _mm256_add_ps( _mm256_set1_ps( DA[a] ), _mm256_mul_ps( fi, _mm256_set1_ps( DEi[a] ) ) ), _mm256_mul_ps( fj, _mm256_set1_ps( DEj[a] ) ) );
					const __m256 u = _mm256_add_ps( P, _mm256_mul_ps( hl, D ) ), w = _mm256_add_ps( P, _mm256_mul_ps( hh, D ) );
					if (c == 0) lo[a] = _mm256_min_ps( u, w ), hi[a] = _mm256_max_ps( u, w );
					else lo[a] = _mm256_min_ps( lo[a], _mm256_min_ps( u, w ) ), hi[a] = _mm256_max_ps( hi[a], _mm256_max_ps( u, w ) );
				}
			}
			const __m256 lox = _mm256_set1_ps( lO.x ), loy = _mm256_set1_ps( lO.y ), loz = _mm256_set1_ps( lO.z );
			const __m256 lrx = _mm256_set1_ps( lrD.x ), lry = _mm256_set1_ps( lrD.y ), lrz = _mm256_set1_ps( lrD.z );
			const __m256 ex = _mm256_set1_ps( ep[0] ), ey = _mm256_set1_ps( ep[1] ), ez = _mm256_set1_ps( ep[2] );
			const __m256 tx1 = _mm256_mul_ps( _mm256_sub_ps( _mm256_sub_ps( lo[0], ex ), lox ), lrx ), tx2 = _mm256_mul_ps( _mm256_sub_ps( _mm256_add_ps( hi[0], ex ), lox ), lrx );
			const __m256 ty1 = _mm256_mul_ps( _mm256_sub_ps( _mm256_sub_ps( lo[1], ey ), loy ), lry ), ty2 = _mm256_mul_ps( _mm256_sub_ps( _mm256_add_ps( hi[1], ey ), loy ), lry );
			const __m256 tz1 = _mm256_mul_ps( _mm256_sub_ps( _mm256_sub_ps( lo[2], ez ), loz ), lrz ), tz2 = _mm256_mul_ps( _mm256_sub_ps( _mm256_add_ps( hi[2], ez ), loz ), lrz );
			const __m256 tmin = _mm256_max_ps( _mm256_max_ps( _mm256_min_ps( tx1, tx2 ), _mm256_min_ps( ty1, ty2 ) ), _mm256_max_ps( _mm256_min_ps( tz1, tz2 ), zero8 ) );
			const __m256 tfar = _mm256_min_ps( _mm256_min_ps( _mm256_max_ps( tx1, tx2 ), _mm256_max_ps( ty1, ty2 ) ), _mm256_max_ps( tz1, tz2 ) );
			_mm256_store_ps( tt + 8 * G, tmin );
			mask |= (uint32_t)_mm256_movemask_ps( _mm256_and_ps( _mm256_cmp_ps( tmin, tfar, _CMP_LE_OQ ), _mm256_cmp_ps( tmin, _mm256_set1_ps( ray.hit.t ), _CMP_LT_OQ ) ) ) << (8 * G);
		}
	#else
		for (uint32_t g = 0; g < 16; g++)
		{
			float lo[3] = { 0, 0, 0 }, hi[3] = { 0, 0, 0 };
			for (uint32_t c = 0; c < 4; c++)
			{
				const float fi = fi0 + (dispGR[g] + (float)(c & 1)) * qs, fj = fj0 + (dispGC[g] + (float)(c >> 1)) * qs;
				for (uint32_t a = 0; a < 3; a++)
				{
					const float P = a == 0 ? fi : (a == 1 ? fj : 0.0f), D = (DA[a] + fi * DEi[a]) + fj * DEj[a];
					const float u = P + gl[g] * D, w = P + gh[g] * D;
					lo[a] = c ? tinybvh_min( lo[a], tinybvh_min( u, w ) ) : tinybvh_min( u, w ), hi[a] = c ? tinybvh_max( hi[a], tinybvh_max( u, w ) ) : tinybvh_max( u, w );
				}
			}
			tt[g] = DispEnter( bvhvec3( lo[0] - ep[0], lo[1] - ep[1], lo[2] - ep[2] ), bvhvec3( hi[0] + ep[0], hi[1] + ep[1], hi[2] + ep[2] ), lO, lrD, ray.hit.t );
			if (tt[g] < 1e30f) mask |= 1u << g;
		}
	#endif
		mask &= diag ? 0x077fu : 0xffffu; // a diagonal cell's grandchildren: r + c <= 3
		if (!mask) continue;
		if (S == 4) // the grandchildren are leaf squares
		{
			uint32_t bits = 0;
			for (uint32_t m = mask; m; m &= m - 1) bits |= 1u << dispGB[tinybvh_ctz( m )];
			if (TestBlock( ray, ANY, f, ca * 4, cb * 4, 4, bits, local )) { if (ANY) return true; hit = true, face = f; }
			continue;
		}
		// the grandchildren the ray enters (of equal distances the lower g on top)
		WalkEntry hits[16];
		uint32_t nh = 0;
		for (uint32_t g = 16; g-- > 0; ) if ((mask >> g) & 1) hits[nh++] = { f, lvl + 2, (4 * ca + (uint32_t)dispGR[g]) | (4 * cb + (uint32_t)dispGC[g]) << 16, tt[g] };
		push( hits, nh );
	}
	return hit;
}

void BVH_Displaced::Build( const bvhvec4* positions, const bvhvec3* normals, const bvhvec2* uvs, const uint32_t vertexCount,
	const uint32_t* indices, const uint32_t triangleCount, const float* heights, const uint32_t width, const uint32_t height )
{
	BVH_FATAL_ERROR_IF( triangleCount > 0 && (!positions || !normals || !uvs || !indices), "BVH_Displaced::Build( .. ), missing mesh data." );
	BVH_FATAL_ERROR_IF( !heights || width == 0 || height == 0, "BVH_Displaced::Build( .. ), missing height map." );
	BVH_FATAL_ERROR_IF( displacementSettings.level > MAX_LEVEL, "BVH_Displaced::Build( .. ), level must be 0..12." );
	BVH_FATAL_ERROR_IF( !(displacementSettings.creaseCos >= 0.01f && displacementSettings.creaseCos <= 1), "BVH_Displaced::Build( .. ), creaseCos must be 0.01..1." );
	BVH_FATAL_ERROR_IF( (uint64_t)triangleCount > (uint64_t)PRIM_IDX_MASK + 1, "BVH_Displaced::Build( .. ), too many triangles." );
	BVH_FATAL_ERROR_IF( width == 0 || height == 0 || (width & (width - 1)) != 0 || (height & (height - 1)) != 0, "BVH_Displaced::Build( .. ), map sides must be powers of two." );
	BVH_FATAL_ERROR_IF( (uint64_t)width * height > 0xffffffffull, "BVH_Displaced::Build( .. ), height map too large." );
	Release();
	triCount = idxCount = triangleCount;
	const uint32_t C = triangleCount * 3;
	corner = (bvhvec4*)AlignedAlloc( (size_t)C * 2 * sizeof( bvhvec4 ) );
	bvhvec3* cornerN = (bvhvec3*)AlignedAlloc( (size_t)C * sizeof( bvhvec3 ) ); // the unit normals, during Build
	for (uint32_t c = 0; c < C; c++)
	{
		const uint32_t v = indices[c];
		BVH_FATAL_ERROR_IF( v >= vertexCount, "BVH_Displaced::Build( .. ), index out of range." );
		corner[2 * c] = bvhvec4( tinybvh_xyz( positions[v] ), uvs[v].x ), corner[2 * c + 1] = bvhvec4( 0, 0, 0, uvs[v].y ), cornerN[c] = normals[v];
	}
	// normals: unit length; a zero normal becomes the face normal
	for (uint32_t f = 0; f < triangleCount; f++)
	{
		const bvhvec3 ng = tinybvh_cross( Pos( f * 3 + 1 ) - Pos( f * 3 ), Pos( f * 3 + 2 ) - Pos( f * 3 ) );
		for (uint32_t k = 0; k < 3; k++)
		{
			bvhvec3& nk = cornerN[f * 3 + k];
			const float l = tinybvh_length( nk ), lg = tinybvh_length( ng );
			nk = l > 0 ? nk * (1.0f / l) : (lg > 0 ? ng * (1.0f / lg) : bvhvec3( 0, 0, 1 ));
		}
	}
	mapW = width, mapH = height, mapLogW = 0;
	while ((1u << mapLogW) < width) mapLogW++;
	mapData = (float*)AlignedAlloc( (size_t)width * height * sizeof( float ) );
	memcpy( mapData, heights, (size_t)width * height * sizeof( float ) );
	// level: micro-triangles of about one texel (mean over the base triangles, in texture space)
	gridLevel = displacementSettings.level ? displacementSettings.level : AutoLevel();
	gridN = 1u << gridLevel;
	// c_i: the mean of max( N_i . N_g, creaseCos ) over the faces that share the corner's position and normal
	{
		const double minDot = displacementSettings.creaseCos;
		double* cd = (double*)AlignedAlloc( (size_t)C * sizeof( double ) + 8 );
		uint32_t* order = (uint32_t*)AlignedAlloc( (size_t)C * 4 + 4 );
		for (uint32_t f = 0; f < triangleCount; f++)
		{
			// the face normal in double: (P1 - P0) x (P2 - P0)
			const bvhvec3 p0 = Pos( f * 3 ), p1 = Pos( f * 3 + 1 ), p2 = Pos( f * 3 + 2 );
			const double ax = (double)p1.x - p0.x, ay = (double)p1.y - p0.y, az = (double)p1.z - p0.z;
			const double bx = (double)p2.x - p0.x, by = (double)p2.y - p0.y, bz = (double)p2.z - p0.z;
			const double cx = ay * bz - az * by, cy = az * bx - ax * bz, cz = ax * by - ay * bx, l = sqrt( cx * cx + cy * cy + cz * cz );
			for (uint32_t k = 0; k < 3; k++)
			{
				const bvhvec3& nk = cornerN[f * 3 + k];
				const double d = l > 0 ? ((double)nk.x * cx + (double)nk.y * cy + (double)nk.z * cz) / l : -1; // -1: no face normal
				cd[f * 3 + k] = l > 0 ? (d < minDot ? minDot : d) : -1;
			}
		}
		for (uint32_t c = 0; c < C; c++) order[c] = c;
		auto key = [&]( uint32_t a, uint32_t b ) { // exact position, then exact normal
			const int p = memcmp( &corner[2 * a], &corner[2 * b], 12 );
			return p != 0 ? p < 0 : memcmp( &cornerN[a], &cornerN[b], 12 ) < 0;
		};
		std::sort( order, order + C, key );
		for (uint32_t s = 0; s < C; )
		{
			uint32_t e = s + 1;
			while (e < C && memcmp( &corner[2 * order[s]], &corner[2 * order[e]], 12 ) == 0 && memcmp( &cornerN[order[s]], &cornerN[order[e]], 12 ) == 0) e++;
			double sum = 0;
			uint32_t count = 0;
			for (uint32_t i = s; i < e; i++) if (cd[order[i]] > 0) sum += cd[order[i]], count++;
			const float scale = count ? (float)(count / sum) : 1.0f;
			for (uint32_t i = s; i < e; i++) // D_k = N_k / c_k
			{
				const bvhvec3 d = cornerN[order[i]] * scale;
				corner[2 * order[i] + 1].x = d.x, corner[2 * order[i] + 1].y = d.y, corner[2 * order[i] + 1].z = d.z;
			}
			s = e;
		}
		AlignedFree( cd ), AlignedFree( order );
	}
	AlignedFree( cornerN );
	if (displacementSettings.curvedBase) BuildCurve();
	BakeHeights();
	BakeHeights16();
	BuildTree();
	const float hs = displacementSettings.heightScale, ho = displacementSettings.heightOffset;
	gpuMeta[0] = mapW, gpuMeta[1] = mapH, gpuMeta[3] = gridN;
	memcpy( gpuMeta + 4, &hs, 4 ), memcpy( gpuMeta + 5, &ho, 4 );
}

// Build( SubdivMesh ): refine the cage k times (the base mesh) and r more times, keeping per base face the vertex ids of
// its micro-grid (vertex ids stay the same on every finer level), take the limit points of level k + r, and hand the
// base triangles to the triangle Build with the limit points for BakeHeights.
void BVH_Displaced::Build( const SubdivMesh& mesh, const float* heights, const uint32_t width, const uint32_t height )
{
	BVH_FATAL_ERROR_IF( displacementSettings.level == 0 || displacementSettings.level > MAX_LEVEL, "BVH_Displaced::Build( SubdivMesh .. ), level must be 1..12." );
	BVH_FATAL_ERROR_IF( displacementSettings.curvedBase, "BVH_Displaced::Build( SubdivMesh .. ), curvedBase must be off (the surface is curved already)." );
	BVH_FATAL_ERROR_IF( heights && !mesh.uvs, "BVH_Displaced::Build( SubdivMesh .. ), a height map needs the mesh's uvs." );
	const bool loop = mesh.scheme == SubdivMesh::LOOP;
	const uint32_t k = displacementSettings.subdivLevels, r = displacementSettings.level;
	subdiv::Level L, C;
	subdiv::FromMesh( mesh, L );
	BVH_FATAL_ERROR_IF( !loop && k == 0 && !subdiv::AllQuads( L ), "BVH_Displaced::Build( SubdivMesh .. ), Catmull-Clark needs subdivLevels >= 1 for faces other than quads." );
	if (L.fuv.empty()) L.fuv.assign( L.fv.size(), bvhvec2( 0 ) );
	for (uint32_t l = 0; l < k; l++) subdiv::Refine( L, C, loop ), std::swap( L, C );
	// the base triangles: corner vertex ids and uvs; a quad q0 q1 q2 q3 gives (q0, q1, q3) and (q2, q3, q1)
	const uint32_t G = L.F(), T = loop ? G : 2 * G;
	BVH_FATAL_ERROR_IF( (uint64_t)T > (uint64_t)PRIM_IDX_MASK + 1, "BVH_Displaced::Build( SubdivMesh .. ), too many base triangles." );
	std::vector<uint32_t> cid( 3 * (size_t)T );
	std::vector<bvhvec2> cuv( 3 * (size_t)T );
	for (uint32_t g = 0; g < G; g++)
	{
		const uint32_t s = L.fStart[g];
		static const uint32_t A[6] = { 0, 1, 3, 2, 3, 1 };
		for (uint32_t c = 0; c < (loop ? 3u : 6u); c++)
		{
			const uint32_t q = loop ? c : A[c], t = loop ? 3 * g + c : 6 * g + c;
			cid[t] = L.fv[s + q], cuv[t] = L.fuv[s + q];
		}
	}
	// per base face the vertex ids of its grid: (u, v) at u (s + 1) + v, u along q0 -> q1, v along q0 -> q3
	// (Catmull-Clark), or (i, j) at i (2 s + 3 - i) / 2 + j, i along v0 -> v1, j along v0 -> v2 (Loop)
	uint32_t s = 1;
	auto gridSize = [&]( const uint32_t m ) { return loop ? (m + 1) * (m + 2) / 2 : (m + 1) * (m + 1); };
	auto tri = [&]( const uint32_t i, const uint32_t j, const uint32_t m ) { return i * (2 * m + 3 - i) / 2 + j; };
	std::vector<uint32_t> grid( (size_t)G * gridSize( 1 ) ), next;
	for (uint32_t g = 0; g < G; g++)
	{
		const uint32_t* q = &L.fv[L.fStart[g]];
		uint32_t* o = &grid[(size_t)g * gridSize( 1 )];
		if (loop) o[0] = q[0], o[1] = q[2], o[2] = q[1];
		else o[0] = q[0], o[1] = q[3], o[2] = q[1], o[3] = q[2];
	}
	for (uint32_t step = 0; step < r; step++)
	{
		subdiv::Refine( L, C, loop );
		const uint32_t nV = L.V(), base = nV + (loop ? 0 : L.F()), m = 2 * s, os = gridSize( s ), ns = gridSize( m );
		auto edgePoint = [&]( const uint32_t a, const uint32_t b ) {
			const uint32_t e = L.FindEdge( a, b );
			BVH_FATAL_ERROR_IF( e == ~0u, "BVH_Displaced::Build( SubdivMesh .. ), internal error: a grid edge is not a mesh edge." );
			return base + e;
		};
		auto facePoint = [&]( const uint32_t a, const uint32_t b, const uint32_t c, const uint32_t d ) {
			for (uint32_t x = L.vfStart[a]; x < L.vfStart[a + 1]; x++)
			{
				const uint32_t f = L.vFace[x], *q = &L.fv[L.fStart[f]];
				if (L.Size( f ) != 4) continue;
				uint32_t hits = 0;
				for (uint32_t y = 0; y < 4; y++) hits += q[y] == b || q[y] == c || q[y] == d;
				if (hits == 3) return nV + f;
			}
			BVH_FATAL_ERROR_IF( true, "BVH_Displaced::Build( SubdivMesh .. ), internal error: a grid cell is not a mesh face." );
			return 0u;
		};
		next.resize( (size_t)G * ns );
		const uint32_t slices = TaskCount( PoolAvailable(), G, 64, MT_PREP_MAX_TASKS );
		ParallelFor( PoolAvailable(), slices, [&]( uint32_t sl )
		{
			for (uint32_t g = SliceStart( G, sl, slices ); g < SliceStart( G, sl + 1, slices ); g++)
			{
				const uint32_t* o = &grid[(size_t)g * os];
				uint32_t* w = &next[(size_t)g * ns];
				if (!loop) for (uint32_t u = 0; u <= m; u++) for (uint32_t v = 0; v <= m; v++)
				{
					auto O = [&]( const uint32_t a, const uint32_t b ) { return o[a * (s + 1) + b]; };
					const uint32_t hu = u >> 1, hv = v >> 1;
					uint32_t id;
					if (!(u & 1) && !(v & 1)) id = O( hu, hv );
					else if (!(v & 1)) id = edgePoint( O( hu, hv ), O( hu + 1, hv ) );
					else if (!(u & 1)) id = edgePoint( O( hu, hv ), O( hu, hv + 1 ) );
					else id = facePoint( O( hu, hv ), O( hu + 1, hv ), O( hu + 1, hv + 1 ), O( hu, hv + 1 ) );
					w[u * (m + 1) + v] = id;
				}
				else for (uint32_t i = 0; i <= m; i++) for (uint32_t j = 0; i + j <= m; j++)
				{
					auto O = [&]( const uint32_t a, const uint32_t b ) { return o[tri( a, b, s )]; };
					const uint32_t hi = i >> 1, hj = j >> 1;
					uint32_t id;
					if (!(i & 1) && !(j & 1)) id = O( hi, hj );
					else if (!(j & 1)) id = edgePoint( O( hi, hj ), O( hi + 1, hj ) );
					else if (!(i & 1)) id = edgePoint( O( hi, hj ), O( hi, hj + 1 ) );
					else id = edgePoint( O( hi + 1, hj ), O( hi, hj + 1 ) );
					w[tri( i, j, m )] = id;
				}
			}
		} );
		std::swap( L, C ), std::swap( grid, next ), s = m;
	}
	// the limit points, per base triangle in the baked table's order
	std::vector<bvhvec3> lim, nrm;
	subdiv::Limit( L, loop, lim, nrm );
	const uint32_t n = s, perFace = (n + 1) * (n + 2) / 2, gs = gridSize( n );
	std::vector<bvhvec3> S( (size_t)T * perFace ), SN( (size_t)T * perFace );
	for (uint32_t t = 0; t < T; t++)
	{
		const uint32_t g = loop ? t : t >> 1, half = loop ? 0 : t & 1;
		const uint32_t* o = &grid[(size_t)g * gs];
		bvhvec3* out = &S[(size_t)t * perFace], * outN = &SN[(size_t)t * perFace];
		for (uint32_t i = 0; i <= n; i++) for (uint32_t j = 0; i + j <= n; j++)
		{
			const uint32_t v = loop ? o[tri( i, j, n )] : (half ? o[(n - i) * (n + 1) + (n - j)] : o[i * (n + 1) + j]);
			*out++ = lim[v], *outN++ = nrm[v];
		}
	}
	// the base mesh at the limit, unindexed (corners share D where they share position and normal)
	std::vector<bvhvec4> P4( 3 * (size_t)T );
	std::vector<bvhvec3> N3( 3 * (size_t)T );
	std::vector<uint32_t> idx( 3 * (size_t)T );
	for (uint32_t c = 0; c < 3 * T; c++) P4[c] = bvhvec4( lim[cid[c]], 0 ), N3[c] = nrm[cid[c]], idx[c] = c;
	L = subdiv::Level(), C = subdiv::Level();
	const float zero = 0;
	subdivS = S.data(), subdivN = SN.data();
	Build( P4.data(), N3.data(), cuv.data(), 3 * T, idx.data(), T, heights ? heights : &zero, heights ? width : 1, heights ? height : 1 );
	subdivS = subdivN = 0;
}

// The level for level 0: micro-triangles of about one texel (mean over the base triangles, in texture space).
uint32_t BVH_Displaced::AutoLevel() const
{
	double area = 0;
	for (uint32_t f = 0; f < triCount; f++)
	{
		const bvhvec2 a = UV( f * 3 ), b = UV( f * 3 + 1 ), c = UV( f * 3 + 2 );
		area += fabs( (double)(b.x - a.x) * (c.y - a.y) - (double)(b.y - a.y) * (c.x - a.x) ) * 0.5;
	}
	const double texels = triCount ? area / triCount * mapW * mapH : 1, lv = log( tinybvh_max( 1.0, texels ) ) / log( 4.0 );
	return (uint32_t)tinybvh_max( 1.0, tinybvh_min( (double)MAX_LEVEL, floor( lv + 0.5 ) ) );
}

BVH_Displaced::BuildReport BVH_Displaced::Report() const
{
	BuildReport r = { 0, AutoLevel(), microH != 0, "" };
	r.lateralMax = lateralMax, r.lateralRms = lateralRms, r.surfaceMax = surfaceMax, r.surfaceRms = surfaceRms;
	const double cells = (double)gridN * gridN, texelArea = 1.0 / ((double)mapW * mapH);
	for (uint32_t f = 0; f < triCount; f++)
	{
		const bvhvec2 a = UV( f * 3 ), b = UV( f * 3 + 1 ), e = UV( f * 3 + 2 );
		const double uvArea = fabs( (double)(b.x - a.x) * (e.y - a.y) - (double)(b.y - a.y) * (e.x - a.x) ) * 0.5;
		if (uvArea / cells < 0.25 * texelArea) r.fineFaces++;
	}
	if (triCount && r.fineFaces * 2 > triCount) r.hint = "The level is finer than the map on most faces: a lower level, or level 0, adds little detail and costs less.";
	return r;
}

int32_t BVH_Displaced::Intersect( Ray& ray ) const
{
	if (!triCount) return 0;
	uint32_t face = 0, local = 0;
	int32_t visits = 0;
	if (Walk<false>( ray, face, local, visits )) SetHitBary( face, local, ray ), ray.SetHitPrim( face );
	return visits;
}

bool BVH_Displaced::IsOccluded( const Ray& ray ) const
{
	if (!triCount) return false;
	Ray r = ray;
	uint32_t face = 0, local = 0;
	int32_t visits = 0;
	return Walk<true>( r, face, local, visits );
}
void BVH_Displaced::IntersectBatch( Ray* rays, const uint32_t count, const uint32_t maxThreads ) const { tinybvh_intersect_batch( *this, rays, count, maxThreads ); }
void BVH_Displaced::IsOccludedBatch( const Ray* rays, const uint32_t count, bool* occluded, const uint32_t maxThreads ) const { tinybvh_occluded_batch( *this, rays, count, occluded, maxThreads ); }

TEMPLATED int32_t BVH_Displaced::Intersect( impl::Ray<Float, Index>& ) const
{
	BVH_FATAL_ERROR( "BVH_Displaced::Intersect, a BVH_Displaced can only be traversed with a single precision ray." );
}
TEMPLATED bool BVH_Displaced::IsOccluded( const impl::Ray<Float, Index>& ) const
{
	BVH_FATAL_ERROR( "BVH_Displaced::IsOccluded, a BVH_Displaced can only be traversed with a single precision ray." );
}

uint32_t BVH_Displaced::HitMicro( const Ray& ray ) const
{
	const uint32_t n = gridN;
	const float x = ray.hit.u * n, y = ray.hit.v * n;
	int32_t i = tinybvh_min( (int32_t)floorf( x ), (int32_t)n - 1 ), j = tinybvh_min( (int32_t)floorf( y ), (int32_t)n - 1 );
	i = tinybvh_max( i, 0 ), j = tinybvh_max( j, 0 );
	while (i + j > (int32_t)n - 1) { if (i > j) i--; else j--; }
	const bool down = (x - i) + (y - j) > 1 && i + j + 1 < (int32_t)n;
	return 2 * ((uint32_t)i * n + (uint32_t)j) + (down ? 1 : 0);
}

bvhvec3 BVH_Displaced::GetNormal( const Ray& ray ) const
{
	const uint32_t f = (uint32_t)ray.hit.prim & PRIM_IDX_MASK;
	bvhvec4 v0, v1, v2;
	MicroTriangle( f, HitMicro( ray ), v0, v1, v2 );
	bvhvec3 N = tinybvh_normalize( tinybvh_cross( tinybvh_xyz( v1 ) - tinybvh_xyz( v0 ), tinybvh_xyz( v2 ) - tinybvh_xyz( v0 ) ) );
	return tinybvh_dot( N, ray.D ) > 0 ? N * -1.0f : N;
}

// MicroVertex's position part, without the map's height: the corner, the point on the base edge in the edge's canonical
// order, or the barycentric blend, in the same floats, so that a micro-vertex with height 0 is this point exactly; with
// curvedBase the point on the curved base (P + h_s D).
bvhvec3 BVH_Displaced::BasePoint( const uint32_t f, const uint32_t i, const uint32_t j ) const
{
	const uint32_t c = f * 3, n = gridN;
	if (i + j == 0 || i == n || j == n) return Pos( c + (i == n ? 1 : (j == n ? 2 : 0)) );
	if (j == 0 || i == 0 || i + j == n)
	{
		uint32_t ca = j == 0 ? c : (i == 0 ? c : c + 1), cb = j == 0 ? c + 1 : c + 2, k = j == 0 ? i : j;
		bvhvec3 pa = Pos( ca ), pb = Pos( cb );
		if (pb.x < pa.x || (pb.x == pa.x && (pb.y < pa.y || (pb.y == pa.y && pb.z < pa.z)))) { const uint32_t t = ca; ca = cb, cb = t, k = n - k, pa = Pos( ca ), pb = Pos( cb ); }
		const float w = (float)k / (float)n;
		if (curve) { const bvhvec3 da = Dir( ca ), db = Dir( cb ); return pa + (pb - pa) * w + CurveHeight( f, i, j ) * (da + (db - da) * w); }
		return pa + (pb - pa) * w;
	}
	const float invn = 1.0f / (float)n, b1 = (float)i * invn, b2 = (float)j * invn, b0 = (float)(n - i - j) * invn;
	if (curve) return Pos( c ) * b0 + Pos( c + 1 ) * b1 + Pos( c + 2 ) * b2 + CurveHeight( f, i, j ) * (Dir( c ) * b0 + Dir( c + 1 ) * b1 + Dir( c + 2 ) * b2);
	return Pos( c ) * b0 + Pos( c + 1 ) * b1 + Pos( c + 2 ) * b2;
}

bvhvec3 BVH_Displaced::GetShadingNormal( const Ray& ray ) const
{
	const uint32_t f = (uint32_t)ray.hit.prim & PRIM_IDX_MASK, c = f * 3, local = HitMicro( ray );
	// the micro-triangle, displaced and with zero heights
	uint32_t g[6];
	MicroGrid( local, g );
	bvhvec4 v0, v1, v2;
	MicroTriangle( f, local, v0, v1, v2 );
	const bvhvec3 p0 = BasePoint( f, g[0], g[1] ), p1 = BasePoint( f, g[2], g[3] ), p2 = BasePoint( f, g[4], g[5] );
	bvhvec3 Nm = tinybvh_normalize( tinybvh_cross( tinybvh_xyz( v1 ) - tinybvh_xyz( v0 ), tinybvh_xyz( v2 ) - tinybvh_xyz( v0 ) ) );
	bvhvec3 N0 = tinybvh_normalize( tinybvh_cross( p1 - p0, p2 - p0 ) );
	// the interpolated corner normal
	const float b1 = ray.hit.u, b2 = ray.hit.v, b0 = 1 - b1 - b2;
	const bvhvec3 Ni = tinybvh_normalize( Dir( c ) ) * b0 + tinybvh_normalize( Dir( c + 1 ) ) * b1 + tinybvh_normalize( Dir( c + 2 ) ) * b2;
	const float li = tinybvh_length( Ni );
	if (li == 0) return tinybvh_dot( Nm, ray.D ) > 0 ? Nm * -1.0f : Nm; // opposing corner normals: the micro-triangle's
	if (tinybvh_dot( Ni, N0 ) < 0) Nm = Nm * -1.0f, N0 = N0 * -1.0f; // the corner normals' side of the face
	const bvhvec3 Ns = tinybvh_normalize( Ni + (Nm - N0) * li );
	return tinybvh_dot( Nm, ray.D ) > 0 ? Ns * -1.0f : Ns;
}

uint64_t BVH_Displaced::Bytes() const
{
	return (uint64_t)triCount * (3 * 2 * sizeof( bvhvec4 ) + 4 + sizeof( GPUFace ))
		+ (uint64_t)mapW * mapH * 4 + (uint64_t)triCount * MicroHeightsPerFace() * 4 + (uint64_t)gpuNodes * sizeof( Node ) + GPURangeBytes()
		+ (uint64_t)gpuItems * sizeof( GPUItem ) + (uint64_t)gpuItemNodes * sizeof( Node ) + (uint64_t)CurveFloats() * 4
		+ (microH16 ? (uint64_t)triCount * MicroHeightsPerFace() * 2 : 0);
}

// The zero tree's data. Per face the bottom (up to) three tree levels are handled in blocks of side 8 micro-cells, so
// the scratch is the upper levels' ranges only (2.8 MB per task at level 12). DispMin and DispMax pick between equal
// values (+0, -0) as std::min and std::max do
static inline float DispMin( const float a, const float b ) { return b < a ? b : a; }
static inline float DispMax( const float a, const float b ) { return a < b ? b : a; }
static inline uint32_t DispMax( const uint32_t a, const uint32_t b ) { return a < b ? b : a; }
static inline uint32_t DispMinU( const uint32_t a, const uint32_t b ) { return b < a ? b : a; }
// The bottom levels done per block (up to 3), no more than Level() - k so that the level-k cells are blocks or above
static inline uint32_t DispBlockLevels( const uint32_t L, const uint32_t k ) { const uint32_t B = L < 3 ? L : 3; return L - B < k ? L - k : B; }

// The face's sheared frame (GetGPUFaces()): G = [PEi PEj z]^-1 in double, rounded to float; DA, DEi, DEj are G times the
// world vectors (in double, from the float G); per axis eps times the row's sum of |G|, plus the error G makes at the
// lattice points (G PEi and G PEj are not exactly the unit vectors). A face without area or with nearly parallel edges
// gets a nearby invertible matrix: the longer edge vector moved by tau along itself, the other by tau across it,
// tau = max( eps / n, 1e-20 ), which the error term covers. Should G still not be finite, every cell box of the face is
// unbounded (the face's root box still culls).
void BVH_Displaced::BuildFrame( const uint32_t f, const float hmin, const float hmax, const float eps )
{
	(void)hmin, (void)hmax;
	const uint32_t c0 = f * 3, n = gridN;
	const float invn = 1.0f / (float)n;
	const bvhvec3 P0 = Pos( c0 ), D0 = Dir( c0 );
	const bvhvec3 PEi = (Pos( c0 + 1 ) - P0) * invn, PEj = (Pos( c0 + 2 ) - P0) * invn, DEi = (Dir( c0 + 1 ) - D0) * invn, DEj = (Dir( c0 + 2 ) - D0) * invn;
	auto cross = []( const double* a, const double* b, double* o ) { o[0] = a[1] * b[2] - a[2] * b[1], o[1] = a[2] * b[0] - a[0] * b[2], o[2] = a[0] * b[1] - a[1] * b[0]; };
	auto dot = []( const double* a, const double* b ) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
	double ei[3] = { PEi.x, PEi.y, PEi.z }, ej[3] = { PEj.x, PEj.y, PEj.z }, z[3], M[3][3]; // M[k]: column k
	cross( ei, ej, z );
	const double li = sqrt( dot( ei, ei ) ), lj = sqrt( dot( ej, ej ) ), lz = sqrt( dot( z, z ) );
	if (li > 0 && lj > 0 && lz >= 1e-3 * li * lj)
	{
		const double s = sqrt( lz ) / lz; // z as long as the lattice vectors' geometric mean
		for (int a = 0; a < 3; a++) M[0][a] = ei[a], M[1][a] = ej[a], M[2][a] = z[a] * s;
	}
	else
	{
		const bool iLong = li >= lj;
		const double* A = iLong ? ei : ej, * Bv = iLong ? ej : ei, ll = iLong ? li : lj;
		double u1[3] = { 1, 0, 0 }, u2[3], u3[3];
		if (ll > 0) for (int a = 0; a < 3; a++) u1[a] = A[a] / ll;
		if (lz > 0) for (int a = 0; a < 3; a++) u3[a] = z[a] / lz;
		else // a unit vector normal to u1
		{
			const int k = fabs( u1[0] ) <= fabs( u1[1] ) && fabs( u1[0] ) <= fabs( u1[2] ) ? 0 : (fabs( u1[1] ) <= fabs( u1[2] ) ? 1 : 2);
			double ek[3] = { 0, 0, 0 };
			ek[k] = 1, cross( u1, ek, u3 );
			const double l3 = sqrt( dot( u3, u3 ) );
			for (int a = 0; a < 3; a++) u3[a] /= l3;
		}
		cross( u3, u1, u2 );
		const double tau = tinybvh_max( (double)eps / n, 1e-20 ), side = dot( Bv, u2 ) >= 0 ? tau : -tau;
		double Ap[3], Bp[3], u3s[3];
		for (int a = 0; a < 3; a++) Ap[a] = A[a] + tau * u1[a], Bp[a] = Bv[a] + side * u2[a], u3s[a] = u3[a] * tinybvh_max( ll, tau );
		for (int a = 0; a < 3; a++) M[0][a] = iLong ? Ap[a] : Bp[a], M[1][a] = iLong ? Bp[a] : Ap[a], M[2][a] = u3s[a];
	}
	// G: rows (M1 x M2, M2 x M0, M0 x M1) / det
	double r[3][3], G[9];
	cross( M[1], M[2], r[0] ), cross( M[2], M[0], r[1] ), cross( M[0], M[1], r[2] );
	const double det = dot( M[0], r[0] );
	GPUFace& g = gpuFace[f];
	float Gf[9];
	bool finite = det != 0 && fabs( det ) < 1e300;
	for (int k = 0; k < 9; k++)
	{
		G[k] = finite ? r[k / 3][k % 3] / det : 0;
		finite = finite && fabs( G[k] ) < 1e30;
		Gf[k] = (float)G[k];
	}
	g.origin = P0;
	if (!finite)
	{
		for (int k = 0; k < 9; k++) g.G[k] = 0;
		g.DA = g.DEi = g.DEj = bvhvec3( 0 ), g.epsU = g.epsV = g.epsW = 1e30f;
		return;
	}
	auto apply = [&]( const bvhvec3& v, double* o ) { for (int k = 0; k < 3; k++) o[k] = (double)Gf[3 * k] * v.x + (double)Gf[3 * k + 1] * v.y + (double)Gf[3 * k + 2] * v.z; };
	double dA[3], dI[3], dJ[3], gi[3], gj[3];
	apply( D0, dA ), apply( DEi, dI ), apply( DEj, dJ ), apply( PEi, gi ), apply( PEj, gj );
	gi[0] -= 1, gj[1] -= 1; // G's error at the lattice vectors
	float ep[3];
	for (int k = 0; k < 3; k++)
	{
		const double rowSum = fabs( (double)Gf[3 * k] ) + fabs( (double)Gf[3 * k + 1] ) + fabs( (double)Gf[3 * k + 2] );
		const double e = ((double)eps * rowSum + (double)n * tinybvh_max( fabs( gi[k] ), fabs( gj[k] ) )) * (1 + 1e-5);
		ep[k] = (float)e;
		if ((double)ep[k] < e) ep[k] = nextafterf( ep[k], 1e38f );
		g.G[3 * k] = Gf[3 * k], g.G[3 * k + 1] = Gf[3 * k + 1], g.G[3 * k + 2] = Gf[3 * k + 2];
	}
	g.DA = bvhvec3( (float)dA[0], (float)dA[1], (float)dA[2] ), g.DEi = bvhvec3( (float)dI[0], (float)dI[1], (float)dI[2] );
	g.DEj = bvhvec3( (float)dJ[0], (float)dJ[1], (float)dJ[2] ), g.epsU = ep[0], g.epsV = ep[1], g.epsW = ep[2];
}

void BVH_Displaced::BuildTreeFace( const uint32_t f, float* hUp, float* bUp )
{
	const uint32_t L = gridLevel, B = DispBlockLevels( L, itemLevel ), lb = L - B, S8 = 1u << B, mb = 1u << lb;
	const uint64_t perFace = GPURangesPerFace();
	// the blocks (cells of level lb), their micro-vertices: the root box, the face's height range, each block's height
	// range and (items) world box in the upper scratch (cells of levels 1 .. lb at QIndex)
	float rl[3] = { 1e30f, 1e30f, 1e30f }, rh[3] = { -1e30f, -1e30f, -1e30f }, hmin = 1e30f, hmax = -1e30f;
	for (uint32_t a = 0; a < mb; a++) for (uint32_t b = 0; a + b < mb; b++)
	{
		const bool diag = a + b == mb - 1;
		float lo = 1e30f, hi = -1e30f, bl[3] = { 1e30f, 1e30f, 1e30f }, bh[3] = { -1e30f, -1e30f, -1e30f };
		for (uint32_t x = 0; x <= S8; x++) for (uint32_t y = 0; y <= S8; y++)
		{
			if (diag && x + y > S8) continue;
			float h;
			const bvhvec4 p = MicroVertex( f, a * S8 + x, b * S8 + y, &h );
			rl[0] = DispMin( rl[0], p.x ), rh[0] = DispMax( rh[0], p.x ), rl[1] = DispMin( rl[1], p.y ), rh[1] = DispMax( rh[1], p.y );
			rl[2] = DispMin( rl[2], p.z ), rh[2] = DispMax( rh[2], p.z ), lo = DispMin( lo, h ), hi = DispMax( hi, h );
			if (bUp) bl[0] = DispMin( bl[0], p.x ), bh[0] = DispMax( bh[0], p.x ), bl[1] = DispMin( bl[1], p.y ), bh[1] = DispMax( bh[1], p.y ), bl[2] = DispMin( bl[2], p.z ), bh[2] = DispMax( bh[2], p.z );
		}
		hmin = DispMin( hmin, lo ), hmax = DispMax( hmax, hi );
		if (!lb) continue; // the block is the root
		const uint64_t m = QIndex( lb, a, b );
		hUp[m * 2] = lo, hUp[m * 2 + 1] = hi;
		if (bUp) for (int k = 0; k < 3; k++) bUp[m * 6 + k] = bl[k], bUp[m * 6 + 3 + k] = bh[k];
	}
	// the upper levels from their children (a diagonal cell's (1, 1) child is empty)
	for (uint32_t l = lb; l-- > 1; ) for (uint32_t a = 0, m = 1u << l; a < m; a++) for (uint32_t b = 0; a + b < m; b++)
	{
		const uint64_t p = QIndex( l, a, b );
		float lo = 1e30f, hi = -1e30f, bl[3] = { 1e30f, 1e30f, 1e30f }, bh[3] = { -1e30f, -1e30f, -1e30f };
		for (uint32_t x = 0; x < 2; x++) for (uint32_t y = 0; y < 2; y++)
		{
			if (2 * (a + b) + x + y > 2 * m - 1) continue;
			const uint64_t c = QIndex( l + 1, 2 * a + x, 2 * b + y );
			lo = DispMin( lo, hUp[c * 2] ), hi = DispMax( hi, hUp[c * 2 + 1] );
			if (bUp && l >= itemLevel) for (int k = 0; k < 3; k++) bl[k] = DispMin( bl[k], bUp[c * 6 + k] ), bh[k] = DispMax( bh[k], bUp[c * 6 + 3 + k] );
		}
		hUp[p * 2] = lo, hUp[p * 2 + 1] = hi;
		if (bUp && l >= itemLevel) for (int k = 0; k < 3; k++) bUp[p * 6 + k] = bl[k], bUp[p * 6 + 3 + k] = bh[k];
	}
	// eps, the padded root box and the frame
	const uint32_t c0 = f * 3;
	const bvhvec3 D0 = Dir( c0 ), D1 = Dir( c0 + 1 ), D2 = Dir( c0 + 2 );
	float mag = 0;
	for (int k = 0; k < 2; k++)
	{
		const float hh = k ? hmax : hmin;
		const bvhvec3 A = Pos( c0 ) + D0 * hh, Bc = Pos( c0 + 1 ) + D1 * hh, C = Pos( c0 + 2 ) + D2 * hh;
		const bvhvec3 pts[3] = { A, Bc, C };
		for (const bvhvec3& q : pts) mag = DispMax( mag, DispMax( fabsf( q.x ), DispMax( fabsf( q.y ), fabsf( q.z ) ) ) );
	}
	const float eps = 4e-6f * mag + 1e-30f;
	float ext = 0, amax = 0;
	for (int a = 0; a < 3; a++) ext = DispMax( ext, rh[a] - rl[a] ), amax = DispMax( amax, DispMax( fabsf( rl[a] ), fabsf( rh[a] ) ) );
	const float pad = DispMax( eps, 1e-5f * ext + 1e-6f * amax + 1e-30f );
	GPUFace& g = gpuFace[f];
	BuildFrame( f, hmin, hmax, eps );
	g.hlo = hmin, g.hhi = hmax, g.unused0 = g.unused1 = g.unused2 = g.unused3 = 0;
	g.bmin = bvhvec3( rl[0] - pad, rl[1] - pad, rl[2] - pad ), g.bmax = bvhvec3( rh[0] + pad, rh[1] + pad, rh[2] + pad );
	// ranges: a cell's grid interval [El, Eh] (the largest position whose height is at most its lowest micro-vertex
	// height, the smallest whose height is at least its highest), absolute (GetGPURanges); returns El | Eh << 16
	uint16_t* q = gpuRange + (size_t)f * perFace * 2;
	const float hs = (hmax - hmin) * (1.0f / 65535.0f);
	auto encode = [&]( const uint64_t m, const float tl, const float th ) -> uint32_t
	{
		const uint32_t lo = 0, hi = 65535;
		uint32_t El = lo, Eh = lo;
		if (hs > 0)
		{
			const float el = (tl - hmin) / hs, eh = (th - hmin) / hs;
			El = el <= (float)lo ? lo : (el >= (float)hi ? hi : (uint32_t)el);
			while (El > lo && DispH( El, hmin, hmax, hs ) > tl) El--;
			while (El < hi && DispH( El + 1, hmin, hmax, hs ) <= tl) El++;
			Eh = eh <= (float)El ? El : (eh >= (float)hi ? hi : (uint32_t)ceilf( eh ));
			while (Eh < hi && DispH( Eh, hmin, hmax, hs ) < th) Eh++;
			while (Eh > El && DispH( Eh - 1, hmin, hmax, hs ) >= th) Eh--;
		}
		q[m * 2] = (uint16_t)El, q[m * 2 + 1] = (uint16_t)Eh;
		return El | Eh << 16;
	};
	// the upper cells; the items (level k): world boxes padded as the root box, and their intervals
	const uint64_t perItem = itemLevel ? ((1ull << (2 * itemLevel)) + (1ull << itemLevel)) / 2 : 0;
	for (uint32_t l = 1; l <= lb; l++) for (uint32_t a = 0, m = 1u << l; a < m; a++) for (uint32_t b = 0; a + b < m; b++)
	{
		const uint64_t p = QIndex( l, a, b );
		const uint32_t d = encode( RangeIndex( l, a, b ), hUp[p * 2], hUp[p * 2 + 1] );
		if (!bUp || l != itemLevel) continue;
		const float* x = bUp + p * 6;
		float iext = 0, iamax = 0;
		for (int k = 0; k < 3; k++) iext = DispMax( iext, x[3 + k] - x[k] ), iamax = DispMax( iamax, DispMax( fabsf( x[k] ), fabsf( x[3 + k] ) ) );
		const float ipad = DispMax( eps, 1e-5f * iext + 1e-6f * iamax + 1e-30f );
		GPUItem& it = gpuItem[(size_t)f * perItem + (p - QOff( l ))];
		it.bmin = bvhvec3( x[0] - ipad, x[1] - ipad, x[2] - ipad ), it.bmax = bvhvec3( x[3] + ipad, x[4] + ipad, x[5] + ipad );
		it.face = f, it.node = 1u << (2 * l) | a << l | b, it.Pl = (float)(d & 0xffff), it.Ph = (float)(d >> 16), it.unused[0] = it.unused[1] = 0;
	}
	// the bottom levels, per block: its micro-vertex heights, then the cells of levels lb + 1 .. L in it, each from its
	// micro-vertices
	float hb[9 * 9];
	for (uint32_t a = 0; a < mb; a++) for (uint32_t b = 0; a + b < mb; b++)
	{
		const bool diag = a + b == mb - 1;
		for (uint32_t x = 0; x <= S8; x++) for (uint32_t y = 0; y <= S8; y++)
			if (!diag || x + y <= S8) MicroVertex( f, a * S8 + x, b * S8 + y, &hb[x * 9 + y] );
		for (uint32_t d = 1; d <= B; d++) // level lb + d: 2^d x 2^d cells of side s in the block
		{
			const uint32_t k = 1u << d, s = S8 >> d, l = lb + d, m = 1u << l;
			for (uint32_t x = 0; x < k; x++) for (uint32_t y = 0; y < k; y++)
			{
				const uint32_t ca = a * k + x, cb = b * k + y;
				if (ca + cb > m - 1) continue;
				const bool cd = ca + cb == m - 1; // a diagonal cell: its lower triangle
				float lo = 1e30f, hi = -1e30f;
				for (uint32_t u = 0; u <= s; u++) for (uint32_t v = 0; v <= s; v++)
					if (!cd || u + v <= s) lo = DispMin( lo, hb[(x * s + u) * 9 + y * s + v] ), hi = DispMax( hi, hb[(x * s + u) * 9 + y * s + v] );
				encode( RangeIndex( l, ca, cb ), lo, hi );
			}
		}
	}
}

void BVH_Displaced::BuildTree()
{
	const uint32_t L = gridLevel;
	aabbMin = bvhvec3( 1e30f ), aabbMax = bvhvec3( -1e30f );
	if (!triCount) return;
	// per face: the record and the ranges
	static_assert( sizeof( GPUFace ) == GPU_FACE_FLOAT4 * 16, "GPUFace: 9 float4" );
	gpuFace = (GPUFace*)AlignedAlloc( (size_t)triCount * sizeof( GPUFace ) );
	const uint64_t perFace = 4 * (QOff( L ) + 1); // GPURangesPerFace(): 4 per cell of levels 0 .. L - 1
	gpuRange = (uint16_t*)AlignedAlloc( (size_t)(4ull * triCount * perFace) + 16 ); // + 16: SIMD loads past the last face's ranges
	memset( gpuRange, 0, (size_t)(4ull * triCount * perFace) + 16 ); // the empty children's slots stay 0, 0
	itemLevel = DispMinU( displacementSettings.gpuItemLevel, L - 1 );
	const uint64_t perItem = itemLevel ? ((1ull << (2 * itemLevel)) + (1ull << itemLevel)) / 2 : 0;
	if (itemLevel)
	{
		BVH_FATAL_ERROR_IF( (uint64_t)triCount * perItem > MAX_FACES, "BVH_Displaced::Build( .. ), too many items (gpuItemLevel)." );
		gpuItems = (uint32_t)(triCount * perItem);
		gpuItem = (GPUItem*)AlignedAlloc( (size_t)gpuItems * sizeof( GPUItem ) );
	}
	const uint32_t B = DispBlockLevels( L, itemLevel );
	const uint64_t up = L - B ? QOff( L - B + 1 ) : 1; // the upper scratch: cells of levels 1 .. L - B
	const uint32_t perTask = L >= 7 ? 1 : 1u << (14 - 2 * L);
	const uint32_t slices = TaskCount( PoolAvailable(), triCount, perTask, MT_PREP_MAX_TASKS );
	ParallelFor( PoolAvailable(), slices, [&]( uint32_t sl )
	{
		float* hUp = (float*)AlignedAlloc( (size_t)up * 2 * sizeof( float ) );
		float* bUp = itemLevel ? (float*)AlignedAlloc( (size_t)up * 6 * sizeof( float ) ) : 0;
		for (uint32_t f = SliceStart( triCount, sl, slices ); f < SliceStart( triCount, sl + 1, slices ); f++) BuildTreeFace( f, hUp, bUp );
		AlignedFree( hUp ), AlignedFree( bUp );
	} );
	// the tree over whole faces: a BVH over the root boxes, at most 4 faces per leaf, emitted 4-wide
	BVH tree( context );
	tree.settings = settings, tree.settings.keepSplitting = true, tree.hqLeafPrims = 4;
	tree.customUserdata = gpuFace;
	tree.Build( DispRootAABB, triCount );
	tree.SplitLeafs( 16 ); // a no-op unless the builder left a larger leaf: a leaf reference holds up to 16 faces
	BVH_FATAL_ERROR_IF( tree.idxCount > MAX_FACES, "BVH_Displaced::Build( .. ), too many base triangles." );
	gpuFaceList = (uint32_t*)AlignedAlloc( (size_t)tree.idxCount * 4 );
	for (uint32_t i = 0; i < tree.idxCount; i++) gpuFaceList[i] = tree.primIdx[i];
	EmitNodes( tree, gpuNode, gpuNodes );
	usedNodes = gpuNodes, aabbMin = tree.aabbMin, aabbMax = tree.aabbMax;
	// the GPU's tree over the items, the items in its leaf order
	if (itemLevel)
	{
		BVH itree( context );
		itree.settings = settings, itree.settings.keepSplitting = true, itree.hqLeafPrims = 4;
		itree.customUserdata = gpuItem;
		itree.Build( DispItemAABB, gpuItems );
		itree.SplitLeafs( 16 );
		GPUItem* sorted = (GPUItem*)AlignedAlloc( (size_t)gpuItems * sizeof( GPUItem ) );
		for (uint32_t i = 0; i < gpuItems; i++) sorted[i] = gpuItem[itree.primIdx[i]];
		AlignedFree( gpuItem ), gpuItem = sorted;
		EmitNodes( itree, gpuItemNode, gpuItemNodes );
	}
	// the stack: a base node popped with e entries on the stack leaves e - 1 + its pushes (inner slots and the faces or
	// items of its leaf slots); then the GPU kernel pushes at most 3 more per face level below the face root or the item
	// (4 children, one of them visited next), Walk 16 grandchildren per two levels
	auto deepest = [&]( const Node* nodes, const uint32_t count )
	{
		uint32_t* depth = (uint32_t*)AlignedAlloc( (size_t)count * 4 );
		depth[0] = 1;
		uint32_t most = 1;
		for (uint32_t k = 0; k < count; k++)
		{
			const Node& nd = nodes[k];
			uint32_t pushes = 0;
			for (uint32_t s = 0; s < 4; s++) if (nd.child[s]) pushes += (nd.child[s] & LEAF_BIT) ? ((nd.child[s] >> 27) & 15) + 1 : 1;
			const uint32_t after = depth[k] - 1 + pushes;
			most = DispMax( most, after );
			for (uint32_t s = 0; s < 4; s++) if (nd.child[s] && !(nd.child[s] & LEAF_BIT)) depth[nd.child[s]] = after;
		}
		AlignedFree( depth );
		return most;
	};
	const uint32_t most = deepest( gpuNode, gpuNodes );
	gpuStack = itemLevel ? deepest( gpuItemNode, gpuItemNodes ) + 3 * (L - itemLevel) : most + 3 * L;
	BVH_FATAL_ERROR_IF( most + 15 * (L > 1 ? (L - 1) / 2 : 0) > WALK_STACK, "BVH_Displaced::Build( .. ), traversal stack too small." );
	int w = snprintf( gpuOptions, sizeof( gpuOptions ), "-DDISP_TREE_L=%u -DDISP_TREE_STACK=%u -DDISP_FACES=%u", L, gpuStack, triCount );
	if (itemLevel) w += snprintf( gpuOptions + w, sizeof( gpuOptions ) - w, " -DDISP_ITEMS=%u", itemLevel );
	if (microH) w += snprintf( gpuOptions + w, sizeof( gpuOptions ) - w, " -DDISP_BAKED=0u" ); // albert-054: no map in front (GetGPUHeights())
	if (microH16) w += snprintf( gpuOptions + w, sizeof( gpuOptions ) - w, " -DDISP_BAKED16=%af -DDISP_BAKED16_LO=%af", (double)h16Step, (double)h16Lo );
	if (curve) snprintf( gpuOptions + w, sizeof( gpuOptions ) - w, " -DDISP_CURVED=%uu", (uint32_t)(GPUHeightFloats() - CurveFloats()) );
}

#endif

namespace impl {

// TLAS dispatch for the layouts of this file; declared in tiny_bvh_base.h.
TEMPLATED int32_t tinybvh_experimental_intersect( const BVHBase<Float, Index>* blas, Ray<Float, Index>& ray )
{
	if (blas->layout == LAYOUT_BVH_MOTION) return ((const BVH_Motion<Float, Index>*)blas)->Intersect( ray );
#ifdef ENABLE_HAIR_SUPPORT
	if (blas->layout == LAYOUT_HAIR) return ((const BVH_Hair*)blas)->Intersect( ray );
#endif
#ifdef ENABLE_DISPLACEMENT_SUPPORT
	if (blas->layout == LAYOUT_DISPLACED) return ((const BVH_Displaced*)blas)->Intersect( ray );
#endif
	if constexpr (sizeof( Float ) == 4) if (blas->layout == LAYOUT_DOBB) return ((const BVH_DOBB<Float, Index>*)blas)->Intersect( ray ); // single precision only
	assert( !"unsupported BLAS layout" );
	return 0;
}
TEMPLATED bool tinybvh_experimental_occluded( const BVHBase<Float, Index>* blas, const Ray<Float, Index>& ray )
{
	if (blas->layout == LAYOUT_BVH_MOTION) return ((const BVH_Motion<Float, Index>*)blas)->IsOccluded( ray );
#ifdef ENABLE_HAIR_SUPPORT
	if (blas->layout == LAYOUT_HAIR) return ((const BVH_Hair*)blas)->IsOccluded( ray );
#endif
#ifdef ENABLE_DISPLACEMENT_SUPPORT
	if (blas->layout == LAYOUT_DISPLACED) return ((const BVH_Displaced*)blas)->IsOccluded( ray );
#endif
	if constexpr (sizeof( Float ) == 4) if (blas->layout == LAYOUT_DOBB) return ((const BVH_DOBB<Float, Index>*)blas)->IsOccluded( ray ); // single precision only
	assert( !"unsupported BLAS layout" );
	return false;
}

} // namespace impl

} // namespace tinybvh

#ifdef _MSC_VER
#pragma warning ( pop )
#endif

#endif // TINY_BVH_EXPERIMENTAL_H_IMPL
#endif // TINYBVH_IMPLEMENTATION
