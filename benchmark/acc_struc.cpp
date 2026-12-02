#include "headers.h"

namespace tinybvh
{

extern bvh::v2::ThreadPool thread_pool;
extern bvh::v2::ParallelExecutor executor;
extern RTCScene embreeScene;
extern RTCDevice embreeDevice;
extern RTCGeometry embreeGeom;

BVHContext context; // use a default context for the threading hooks.

AccStruc::AccStruc( BVHLayout bvhLayout, BuildFlags bvhFlags )
{
	layout = bvhLayout;
	flags = bvhFlags;
	// Note: BVH_Verbose, BVH_Double and VoxelSet currently do not make sense.
	if (layout == BVH2) bvh = new BVH();
	if (layout == BVH4) bvh = new MBVH<4>();
	if (layout == BVH4_WIVE) bvh = new BVH4_CPU();
	if (layout == BVH8_WIVE) bvh = new BVH8_CPU();
	if (layout == GPU_BVH) bvh = new BVH_GPU();
	if (layout == GPU_BVH4 || layout == GPU_CWBVH4) bvh = new BVH4_GPU(); // GPU_CWBVH4 converts from BVH4_GPU's tree
	if (layout == CWBVH) bvh = new BVH8_CWBVH();
	if (layout == AMD_HWRT) bvh = new BVH4_AMD_HW();
	if (layout == AMD_HWRT8) bvh = new CWBVH8_AMD_HW();
	// set specified flags
	if (bvh)
	{
		bvh->settings.usePresplitting = false;
		bvh->settings.useSpatialSplits = false;
		bvh->settings.presplitPostPass = false;
		bvh->settings.useFullSweep = false;
		bvh->settings.binnedBVH = false;
		bvh->settings.useHPLOC = false;
		bvh->settings.useSIMDifavailable = true;
		bvh->settings.enableThreading = true;
		if (flags & BuildFlags::SPATIALSPLITS) bvh->settings.useSpatialSplits = true;
		if (flags & BuildFlags::FULLSWEEP) bvh->settings.useFullSweep = true;
		else if (flags & BuildFlags::HPLOC) bvh->settings.useHPLOC = true;
		else if (!(flags & BuildFlags::BONSAI)) bvh->settings.binnedBVH = true;
		if (flags & BuildFlags::PRESPLIT) bvh->settings.usePresplitting = true;
		if (flags & BuildFlags::SIMDBUILD) bvh->settings.useSIMDifavailable = true;
		if (flags & BuildFlags::OPTIMIZE) bvh->settings.postOptimize = true;
	}
	// rotation: most tinybvh layouts carry it themselves (orientation), VULKAN_RT in its TLAS instance; others can't
	const bool canRotate = layout == BVH2 || layout == BVH4_WIVE || layout == BVH8_WIVE || layout == GPU_BVH ||
		layout == GPU_BVH4 || layout == CWBVH || layout == VULKAN_RT;
	if ((flags & ROTATE) && !canRotate)
	{
		printf( "note: ROTATE is not supported by this layout; ignored.\n" );
		flags = (BuildFlags)(flags & ~ROTATE);
	}
	if (bvh && (flags & ROTATE)) bvh->settings.autoOrient = true;
	// fix flags for Embree / Madmann91 / the Vulkan driver
	if (layout == EMBREE || layout == MADMANN91)
	{
		if ((flags & (MEDIUM | HIGH)) == 0) flags = LOW;
	}
	if (layout == VULKAN_RT)
	{
		vulkan = new VulkanRT();
		if ((flags & (MEDIUM | HIGH)) == 0) flags = flags | LOW;
		flags = (BuildFlags)(flags & (LOW | MEDIUM | HIGH | INDEXED | ROTATE));
	}
	// construct description
	switch (layout)
	{
	case BVH2:
	{
		strncpy( desc, "2-wide BVH", sizeof( desc ) );
		strncpy( shrt, "BVH2", 60 );
		break;
	}
	case BVH4:
	{
		strncpy( desc, "4-wide BVH", sizeof( desc ) );
		strncpy( shrt, "BVH4", sizeof( shrt ) );
		break;
	}
	case BVH4_WIVE:
	{
		strncpy( desc, "SSE 4-wide CPU BVH", sizeof( desc ) );
		strncpy( shrt, "WiVe4", sizeof( shrt ) );
		break;
	}
	case BVH8_WIVE:
	{
		strncpy( desc, "AVX2 8-wide CPU BVH", sizeof( desc ) );
		strncpy( shrt, "Wive8", sizeof( shrt ) );
		break;
	}
	case GPU_BVH:
	{
		strncpy( desc, "2-wide GPU BVH", sizeof( desc ) );
		strncpy( shrt, "GPUBVH2", sizeof( shrt ) );
		break;
	}
	case GPU_BVH4:
	{
		strncpy( desc, "4-wide GPU BVH", sizeof( desc ) );
		strncpy( shrt, "GPUBVH4", sizeof( shrt ) );
		break;
	}
	case GPU_CWBVH4:
	{
		strncpy( desc, "4-wide CWBVH 48B", sizeof( desc ) );
		strncpy( shrt, "CW4", sizeof( shrt ) );
		break;
	}
	case CWBVH:
	{
		strncpy( desc, "8-wide CWBVH", sizeof( desc ) );
		strncpy( shrt, "CWBVH", sizeof( shrt ) );
		break;
	}
	case AMD_HWRT:
	{
		strncpy( desc, "4-wide AMD BVH", sizeof( desc ) );
		strncpy( shrt, "AMD4", sizeof( shrt ) );
		break;
	}
	case AMD_HWRT8:
	{
		strncpy( desc, "8-wide AMD BVH", sizeof( desc ) );
		strncpy( shrt, "AMD8", sizeof( shrt ) );
		break;
	}
	case MADMANN91:
	{
		strncpy( desc, "madmann91 BVH", sizeof( desc ) );
		strncpy( shrt, "MM'91", sizeof( shrt ) );
		break;
	}
	case EMBREE:
	{
		strncpy( desc, "embree4 BVH", sizeof( desc ) );
		strncpy( shrt, "Embree", sizeof( shrt ) );
		break;
	}
	case VULKAN_RT:
	{
		strncpy( desc, "Vulkan driver BVH", sizeof( desc ) );
		strncpy( shrt, "VkRT", sizeof( shrt ) );
		break;
	}
	default:
	{
		strncpy( desc, "UNKNOWN LAYOUT", sizeof( desc ) );
		strncpy( shrt, "Unkown", sizeof( shrt ) );
		break;
	}
	}
	uint32_t f = flags;
	bool first = true;
	flagShrt[0] = 0;
	while (f != BuildFlags::NO_FLAGS)
	{
		if (first) strncat( desc, " (", 100 ); else { strncat( desc, " + ", 100 ); strncat( flagShrt, "+", 32 ); }
		if (f & BuildFlags::SIMDBUILD) { strncat( desc, "SIMD builder", 100 ); strncat( flagShrt, "A", 32 ); f -= BuildFlags::SIMDBUILD; }
		else if (f & BuildFlags::INDEXED) { strncat( desc, "indexed", 100 ); strncat( flagShrt, "I", 32 ); f -= BuildFlags::INDEXED; }
		else if (f & BuildFlags::FULLSWEEP) { strncat( desc, "full-sweep", 100 ); strncat( flagShrt, "F", 32 ); f -= BuildFlags::FULLSWEEP; }
		else if (f & BuildFlags::LBVH) { strncat( desc, "LBVH", 100 ); strncat( flagShrt, "L", 32 ); f -= BuildFlags::LBVH; }
		else if (f & BuildFlags::BAKED) { strncat( desc, "baked", 100 ); strncat( flagShrt, "~", 32 ); f -= BuildFlags::BAKED; }
		else if (f & BuildFlags::BONSAI) { strncat( desc, "Bonsai", 100 ); strncat( flagShrt, "B", 32 ); f -= BuildFlags::BONSAI; }
		else if (f & BuildFlags::HPLOC) { strncat( desc, "H-PLOC", 100 ); strncat( flagShrt, "H", 32 ); f -= BuildFlags::HPLOC; }
		else if (f & BuildFlags::SPATIALSPLITS) { strncat( desc, "SBVH", 100 ); strncat( flagShrt, "S", 32 ); f -= BuildFlags::SPATIALSPLITS; }
		else if (f & BuildFlags::PRESPLIT) { strncat( desc, "presplit", 100 ); strncat( flagShrt, "P", 32 ); f -= BuildFlags::PRESPLIT; }
		else if (f & BuildFlags::OPTIMIZE) { strncat( desc, "optimize", 100 ); strncat( flagShrt, "O", 32 ); f -= BuildFlags::OPTIMIZE; }
		else if (f & BuildFlags::LOW) { strncat( desc, "LOW", 100 ); strncat( flagShrt, "LOW", 32 ); f -= BuildFlags::LOW; }
		else if (f & BuildFlags::MEDIUM) { strncat( desc, "MEDIUM", 100 ); strncat( flagShrt, "MED", 32 ); f -= BuildFlags::MEDIUM; }
		else if (f & BuildFlags::HIGH) { strncat( desc, "HIGH", 100 ); strncat( flagShrt, "HI", 32 ); f -= BuildFlags::HIGH; }
		else if (f & BuildFlags::ROTATE) { strncat( desc, "rotate", 100 ); strncat( flagShrt, "R", 32 ); f -= BuildFlags::ROTATE; }
		else break; // a flag without a description
		first = false;
	}
	if (flags) strncat( desc, ")", 128 );
}

void AccStruc::PrepareBuild()
{
	// for Embree; so we can detach setting geometry etc. from actual build.
	if (layout == EMBREE)
	{
		RTCBuildQuality q = RTC_BUILD_QUALITY_LOW;
		if (flags & MEDIUM) q = RTC_BUILD_QUALITY_MEDIUM;
		if (flags & HIGH) q = RTC_BUILD_QUALITY_HIGH;
		rtcSetGeometryBuildQuality( embreeGeom, q );
		rtcCommitGeometry( embreeGeom );
		rtcAttachGeometry( embreeScene, embreeGeom );
		rtcReleaseGeometry( embreeGeom );
		rtcSetSceneBuildQuality( embreeScene, q );
		rtcSetSceneFlags( embreeScene, RTC_SCENE_FLAG_NONE );
	}
}

static BVH loadedBVH;
static BVH4_CPU loadedBVH4;
static BVH8_CPU loadedBVH8;
static BVH_GPU loadedBVHGPU;
static BVH4_GPU loadedBVH4GPU;
static BVH8_CWBVH loadedBVH8GPU;
static BVH4_AMD_HW loadedAMD4;
static CWBVH8_AMD_HW loadedAMD8;

BVHBase* AccStruc::LoadBVH( const char* bakedBVH )
{
	switch (layout)
	{
	case BVH2:
	{
		loadedBVH = BVH::Load( bakedBVH );
		bvh = &loadedBVH;
		break;
	}
	case BVH4_WIVE:
	{
		loadedBVH4 = BVH4_CPU::Load( bakedBVH );
		bvh = &loadedBVH4;
		break;
	}
	case BVH8_WIVE:
	{
		loadedBVH8 = BVH8_CPU::Load( bakedBVH );
		bvh = &loadedBVH8;
		break;
	}
	case GPU_BVH:
	{
		loadedBVHGPU = BVH_GPU::Load( bakedBVH );
		bvh = &loadedBVHGPU;
		break;
	}
	case GPU_BVH4:
	{
		loadedBVH4GPU = BVH4_GPU::Load( bakedBVH );
		bvh = &loadedBVH4GPU;
		break;
	}
	case CWBVH:
	{
		loadedBVH8GPU = BVH8_CWBVH::Load( bakedBVH );
		bvh = &loadedBVH8GPU;
		break;
	}
	case AMD_HWRT:
	{
		loadedAMD4 = BVH4_AMD_HW::Load( bakedBVH );
		bvh = &loadedAMD4;
		break;
	}
	case AMD_HWRT8:
	{
		loadedAMD8 = CWBVH8_AMD_HW::Load( bakedBVH );
		bvh = &loadedAMD8;
		break;
	}
	default:
		// bad.
		break;
	}
	return bvh;
}

BVHBase* AccStruc::Build( PrimitiveSet* prims )
{
	primSet = prims;
	switch (layout)
	{
	case BVH2:
	{
		BVH* accstruc = (BVH*)bvh;
		if (flags & BAKED) exit( 0 ); // deprecated
		else if (flags & INDEXED) accstruc->Build( primSet->verts, primSet->indices, primSet->primCount );
		else accstruc->Build( primSet->verts, primSet->primCount );
		if (flags & HPLOC) accstruc->MergeLeafs();
		break;
	}
#if 0
	case BVH4:
	{
		MBVH<4>* accstruc = (MBVH<4>*)bvh;
		if (flags & INDEXED) accstruc->Build( primSet->verts, primSet->indices, primSet->primCount );
		else accstruc->Build( primSet->verts, primSet->primCount );
		break;
	}
#endif
	case BVH4_WIVE:
	{
		BVH4_CPU* accstruc = (BVH4_CPU*)bvh;
		if (flags & BAKED) exit( 0 ); // deprecated
		else if (flags & INDEXED) accstruc->Build( primSet->verts, primSet->indices, primSet->primCount );
		else accstruc->Build( primSet->verts, primSet->primCount );
		break;
	}
	case BVH8_WIVE:
	{
		BVH8_CPU* accstruc = (BVH8_CPU*)bvh;
		if (flags & BAKED) exit( 0 ); // deprecated
		else if (flags & INDEXED) accstruc->Build( primSet->verts, primSet->indices, primSet->primCount );
		else accstruc->Build( primSet->verts, primSet->primCount );
		break;
	}
	case GPU_BVH:
	{
		BVH_GPU* accstruc = (BVH_GPU*)bvh;
		if (flags & BAKED) exit( 0 ); // deprecated
		else if (flags & INDEXED) accstruc->Build( primSet->verts, primSet->indices, primSet->primCount );
		else accstruc->Build( primSet->verts, primSet->primCount );
		break;
	}
	case GPU_BVH4:
	case GPU_CWBVH4:
	{
		BVH4_GPU* accstruc = (BVH4_GPU*)bvh;
		if (flags & BAKED) exit( 0 ); // deprecated
		else if (flags & INDEXED) accstruc->Build( primSet->verts, primSet->indices, primSet->primCount );
		else accstruc->Build( primSet->verts, primSet->primCount );
		break;
	}
	case CWBVH:
	{
		BVH8_CWBVH* accstruc = (BVH8_CWBVH*)bvh;
		if (flags & BAKED) exit( 0 ); // deprecated
		else if (flags & INDEXED) accstruc->Build( primSet->verts, primSet->indices, primSet->primCount );
		else accstruc->Build( primSet->verts, primSet->primCount );
		break;
	}
	case AMD_HWRT:
	{
		BVH4_AMD_HW* accstruc = (BVH4_AMD_HW*)bvh;
		if (flags & BAKED) exit( 0 ); // deprecated
		else if (flags & INDEXED) accstruc->Build( primSet->verts, primSet->indices, primSet->primCount );
		else accstruc->Build( primSet->verts, primSet->primCount );
		break;
	}
	case AMD_HWRT8:
	{
		CWBVH8_AMD_HW* accstruc = (CWBVH8_AMD_HW*)bvh;
		if (flags & BAKED) exit( 0 ); // deprecated
		else if (flags & INDEXED) accstruc->Build( primSet->verts, primSet->indices, primSet->primCount );
		else accstruc->Build( primSet->verts, primSet->primCount );
		break;
	}
	case MADMANN91:
	{
		bvh::v2::ThreadPool thread_pool;
		bvh::v2::ParallelExecutor executor( thread_pool );
		typename bvh::v2::DefaultBuilder<_Node>::Config config;
		// abuse tinybvh flags to steer madmann91 build speed / quality tradeoff.
		if (flags & MEDIUM) config.quality = bvh::v2::DefaultBuilder<_Node>::Quality::Medium;
		else if (flags & HIGH) config.quality = bvh::v2::DefaultBuilder<_Node>::Quality::High;
		else config.quality = bvh::v2::DefaultBuilder<_Node>::Quality::Low;
		madmannbvh = bvh::v2::DefaultBuilder<_Node>::build( thread_pool, primSet->bboxes, primSet->centers, config );
		break;
	}
	case EMBREE:
	{
		// this command presumably does the actual build.
		rtcCommitGeometry( embreeGeom );
		rtcCommitScene( embreeScene );
		break;
	}
	case VULKAN_RT:
	{
		if (vulkanPrims != primSet)
		{
			// geometry upload, once per scene and outside the build time (as Embree's). ROTATE: the vertices in the
			// frame BVH::Orient picks, and the TLAS instance turns them back (the transpose of the rotation). The
			// angle search is outside the build time here, unlike BVH2's. The probe is not indexed: PrimitiveSet's
			// indices are the identity, so they also index the rotated copy.
			BVH probe;
			const bvhvec4* v = primSet->verts;
			float xf[12] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0 };
			if (flags & ROTATE)
			{
				probe.settings.autoOrient = true;
				probe.BuildQuick( primSet->verts, primSet->primCount );
				if (probe.isOriented())
				{
					v = (const bvhvec4*)probe.verts.data;
					for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) xf[r * 4 + c] = probe.orientation[c * 4 + r];
				}
				ReportRotation( probe.isOriented(), &probe.orientation[0] );
			}
			vulkan->SetGeometry( v, (flags & INDEXED) ? primSet->indices : 0, primSet->primCount, xf );
			vulkanPrims = primSet;
		}
		vulkan->Build( (flags & HIGH) ? 2 : (flags & MEDIUM) ? 1 : 0 );
		break;
	}
	default:
		exit( 0 ); // unsupported layout. See note in constructor.
	};
	if (layout == BVH2 && (flags & ROTATE))
	{
		const BVH* b = (const BVH*)bvh;
		ReportRotation( b->isOriented(), &b->orientation[0] );
	}
	if (flags & ROTATE) switch (layout)
	{
	case BVH4_WIVE: ReportRotation( ((const BVH4_CPU*)bvh)->isOriented(), &((const BVH4_CPU*)bvh)->orientation[0] ); break;
	case BVH8_WIVE: ReportRotation( ((const BVH8_CPU*)bvh)->isOriented(), &((const BVH8_CPU*)bvh)->orientation[0] ); break;
	case GPU_BVH: ReportRotation( ((const BVH_GPU*)bvh)->isOriented(), &((const BVH_GPU*)bvh)->orientation[0] ); break;
	case GPU_CWBVH4:
	case GPU_BVH4: ReportRotation( ((const BVH4_GPU*)bvh)->isOriented(), &((const BVH4_GPU*)bvh)->orientation[0] ); break;
	case CWBVH: ReportRotation( ((const BVH8_CWBVH*)bvh)->isOriented(), &((const BVH8_CWBVH*)bvh)->orientation[0] ); break;
	default: break;
	}
	return bvh;
}

// ROTATE: say once which rotation was chosen (about x, y or z), or that none beat the identity
void AccStruc::ReportRotation( const bool oriented, const float* m )
{
	if (rotationReported) return;
	rotationReported = true;
	if (!oriented) { printf( "rotation: none (no angle beats the identity)\n" ); return; }
	for (int axis = 0; axis < 3; axis++) if (m[axis * 5] == 1.0f)
	{
		const int a0 = axis == 0 ? 1 : 0, a1 = axis == 2 ? 1 : 2;
		printf( "rotation: %.1f degrees about %c\n", atan2f( m[a0 * 4 + a1], m[a0 * 4 + a0] ) * 57.29578f, "xyz"[axis] );
		return;
	}
}

void AccStruc::PostBuild()
{
	// for Madmann91; triangle precomputations are needed for intersection.
	if (layout == MADMANN91)
	{
		if (!mmTrisPrecomputed)
		{
			std::vector<size_t>& prim_ids = madmannbvh.prim_ids;
			precomputed_tris.resize( primSet->tris.size() );
			executor.for_each( 0, primSet->tris.size(), [&]( size_t begin, size_t end )
				{
					for (size_t i = begin; i < end; ++i) precomputed_tris[i] = primSet->tris[prim_ids[i]];
				} );
			mmTrisPrecomputed = true;
		}
	}
}

float AccStruc::SAHCost()
{
	switch (layout)
	{
	case BVH2: return ((BVH*)bvh)->SAHCost();
	case BVH4_WIVE: return ((BVH4_CPU*)bvh)->bvh4.SAHCost();
	case BVH8_WIVE: return ((BVH8_CPU*)bvh)->bvh8.SAHCost();
	case GPU_BVH:return ((BVH_GPU*)bvh)->SAHCost();
	case GPU_CWBVH4:
	case GPU_BVH4: return ((BVH4_GPU*)bvh)->SAHCost();
	case CWBVH: return ((BVH8_CWBVH*)bvh)->SAHCost();
	case AMD_HWRT: return ((BVH4_AMD_HW*)bvh)->SAHCost();
	case AMD_HWRT8: return ((CWBVH8_AMD_HW*)bvh)->SAHCost();
	case MADMANN91:
	{
		// directly walk the madmann91 bvh to calculate its SAH cost.
		uint32_t nodeIdx = 0, stack[64], stackPtr = 0;
		const _Node& root = madmannbvh.nodes[0];
		float cost = 0;
		while (1)
		{
			_Node& node = madmannbvh.nodes[nodeIdx];
			const bvhvec3 bmin( node.bounds[0], node.bounds[2], node.bounds[4] );
			const bvhvec3 bmax( node.bounds[1], node.bounds[3], node.bounds[5] );
			if (node.is_leaf())
			{
				cost += C_INT * tinybvh_halfarea( bmax - bmin ) * node.index.prim_count();
				if (!stackPtr) break; else nodeIdx = stack[--stackPtr];
			}
			else
			{
				cost += C_TRAV * tinybvh_halfarea( bmax - bmin );
				uint32_t childId = node.index.first_id();
				stack[stackPtr++] = childId + 1, nodeIdx = childId;
			}
		}
		const bvhvec3 rbmin( root.bounds[0], root.bounds[2], root.bounds[4] );
		const bvhvec3 rbmax( root.bounds[1], root.bounds[3], root.bounds[5] );
		return cost / tinybvh_halfarea( rbmax - rbmin );
	}
	case EMBREE:
	{
		return 0; // TODO; see kernels/bvh/bvh_statistics.h
	}
	default: return -1; // unsupported layout.
	}
}

float AccStruc::EPOCost()
{
	switch (layout)
	{
	case BVH2: return ((BVH*)bvh)->EPOCost();
	case BVH4_WIVE: return ((BVH4_CPU*)bvh)->bvh4.bvh.EPOCost();
	case BVH8_WIVE: return ((BVH8_CPU*)bvh)->bvh8.bvh.EPOCost();
	case GPU_BVH:return ((BVH_GPU*)bvh)->bvh.EPOCost();
	case GPU_CWBVH4:
	case GPU_BVH4: return ((BVH4_GPU*)bvh)->bvh4.bvh.EPOCost();
	case CWBVH: return ((BVH8_CWBVH*)bvh)->bvh8.bvh.EPOCost();
	case AMD_HWRT: return ((BVH4_AMD_HW*)bvh)->bvh4.bvh.EPOCost();
	case AMD_HWRT8: return ((CWBVH8_AMD_HW*)bvh)->bvh8.bvh.EPOCost();
	default: return 0; // unsupported layout. See note in constructor.
	}
	// note: there is (intentionally) no full class derivation in tinybvh.
	// We thus have to specialize here for each possible layout.
}

void AccStruc::IntersectBatchMT( char* rayData, int rayCount )
{
	int slices = std::thread::hardware_concurrency() * 4;
	int sliceSize = rayCount / slices;
	tinybvh_parallel_for( context, slices, [&]( uint32_t i )
		{
			// the last slice takes the remainder.
			int size = sliceSize;
			if ((int)i == slices - 1) size = rayCount - (slices - 1) * sliceSize;
			IntersectBatch( rayData + sliceSize * i * 64, size );
		} );
}

void AccStruc::IntersectBatchMTPackets( char* rayData, int rayCount )
{
	constexpr int slices = 64; // intentional power of 2 so we always get bundles of 64N.
	int sliceSize = rayCount / slices;
	tinybvh_parallel_for( context, slices, [&]( uint32_t i )
		{ IntersectBatchPackets( rayData + sliceSize * i * 64, sliceSize ); } );
}

float AccStruc::IntersectBatch( char* rayData, int rayCount )
{
	float origDist = ((Ray*)rayData)[0].hit.t;
	float dist = origDist;
	switch (layout)
	{
	case BVH2:
	{
		BVH* accstruc = (BVH*)bvh;
		if (rayCount == 1)
		{
			accstruc->Intersect( ((Ray*)rayData)[0] );
			dist = ((Ray*)rayData)[0].hit.t, ((Ray*)rayData)[0].hit.t = origDist; // reset
		}
		else for (int i = 0; i < rayCount; i++, rayData += 64)
		{
			accstruc->Intersect( ((Ray*)rayData)[0] );
			((Ray*)rayData)[0].hit.t = origDist; // reset
		}
		break;
	}
	case BVH4_WIVE:
	{
		BVH4_CPU* accstruc = (BVH4_CPU*)bvh;
		if (rayCount == 1)
		{
			accstruc->Intersect( ((Ray*)rayData)[0] );
			dist = ((Ray*)rayData)[0].hit.t, ((Ray*)rayData)[0].hit.t = origDist; // reset
		}
		else for (int i = 0; i < rayCount; i++, rayData += 64)
		{
			accstruc->Intersect( ((Ray*)rayData)[0] );
			((Ray*)rayData)[0].hit.t = origDist; // reset
		}
		break;
	}
	case BVH8_WIVE:
	{
		BVH8_CPU* accstruc = (BVH8_CPU*)bvh;
		if (rayCount == 1)
		{
			accstruc->Intersect( ((Ray*)rayData)[0] );
			dist = ((Ray*)rayData)[0].hit.t, ((Ray*)rayData)[0].hit.t = origDist; // reset
		}
		else for (int i = 0; i < rayCount; i++, rayData += 64)
		{
			accstruc->Intersect( ((Ray*)rayData)[0] );
			((Ray*)rayData)[0].hit.t = origDist; // reset
		}
		break;
	}
	case GPU_BVH:
	{
		BVH_GPU* accstruc = (BVH_GPU*)bvh;
		if (rayCount == 1)
		{
			accstruc->Intersect( ((Ray*)rayData)[0] );
			dist = ((Ray*)rayData)[0].hit.t, ((Ray*)rayData)[0].hit.t = origDist; // reset
		}
		else for (int i = 0; i < rayCount; i++, rayData += 64)
		{
			accstruc->Intersect( ((Ray*)rayData)[0] );
			((Ray*)rayData)[0].hit.t = origDist; // reset
		}
		break;
	}
	case GPU_BVH4:
	case GPU_CWBVH4:
	{
		BVH4_GPU* accstruc = (BVH4_GPU*)bvh;
		if (rayCount == 1)
		{
			accstruc->Intersect( ((Ray*)rayData)[0] );
			dist = ((Ray*)rayData)[0].hit.t, ((Ray*)rayData)[0].hit.t = origDist; // reset
		}
		else for (int i = 0; i < rayCount; i++, rayData += 64)
		{
			accstruc->Intersect( ((Ray*)rayData)[0] );
			((Ray*)rayData)[0].hit.t = origDist; // reset
		}
		break;
	}
	case CWBVH:
	{
		BVH8_CWBVH* accstruc = (BVH8_CWBVH*)bvh;
		if (rayCount == 1)
		{
			accstruc->Intersect( ((Ray*)rayData)[0] );
			dist = ((Ray*)rayData)[0].hit.t, ((Ray*)rayData)[0].hit.t = origDist; // reset
		}
		else for (int i = 0; i < rayCount; i++, rayData += 64)
		{
			accstruc->Intersect( ((Ray*)rayData)[0] );
			((Ray*)rayData)[0].hit.t = origDist; // reset
		}
		break;
	}
	case AMD_HWRT:
	{
		// TODO: we're simply intersecting the underlying bvh for now.
		BVH4_AMD_HW* accstruc = (BVH4_AMD_HW*)bvh;
		if (rayCount == 1)
		{
			accstruc->bvh4.bvh.Intersect( ((Ray*)rayData)[0] );
			dist = ((Ray*)rayData)[0].hit.t, ((Ray*)rayData)[0].hit.t = origDist; // reset
		}
		else for (int i = 0; i < rayCount; i++, rayData += 64)
		{
			accstruc->bvh4.bvh.Intersect( ((Ray*)rayData)[0] );
			((Ray*)rayData)[0].hit.t = origDist; // reset
		}
		break;
	}
	case AMD_HWRT8:
	{
		// TODO: we're simply intersecting the underlying bvh for now.
		CWBVH8_AMD_HW* accstruc = (CWBVH8_AMD_HW*)bvh;
		if (rayCount == 1)
		{
			accstruc->bvh8.bvh.Intersect( ((Ray*)rayData)[0] );
			dist = ((Ray*)rayData)[0].hit.t, ((Ray*)rayData)[0].hit.t = origDist; // reset
		}
		else for (int i = 0; i < rayCount; i++, rayData += 64)
		{
			accstruc->bvh8.bvh.Intersect( ((Ray*)rayData)[0] );
			((Ray*)rayData)[0].hit.t = origDist; // reset
		}
		break;
	}
	case MADMANN91:
	{
		// for this experiment we use ideal circumstances for the Manmann91 library:
		// - Precomputed triangle data (Woop?), precomputation not included in timing;
		// - The fast traversal path (rather than the robust one).
		static constexpr size_t invalid_id = 9999999;
		bvh::v2::SmallStack<_Bvh::Index, 64> stack;
		float u, v;
		std::optional<std::tuple<float, float, float>> hit;
		for (int i = 0; i < rayCount; i++)
		{
			const Ray& r = *(Ray*)(rayData + i * 64);
			size_t prim_id = invalid_id;
			_Ray ray( _Vec3( r.O.x, r.O.y, r.O.z ), _Vec3( r.D.x, r.D.y, r.D.z ) );
			madmannbvh.intersect<false, false>( ray, madmannbvh.get_root().index, stack, [&]( size_t begin, size_t end )
				{
					for (size_t i = begin; i < end; ++i)
					{
						hit = precomputed_tris[i].intersect( ray );
						if (hit) prim_id = i, std::tie( ray.tmax, u, v ) = *hit;
					}
					return prim_id != invalid_id;
				} );
		}
		dist = hit.has_value() ? get<0>( hit.value() ) : 1e30f;
		break;
	}
	case EMBREE:
	{
		RTCRayHit embreeRay;
		for (int i = 0; i < rayCount; i++)
		{
			const Ray& r = *(Ray*)(rayData + i * 64);
			embreeRay.ray.org_x = r.O.x, embreeRay.ray.org_y = r.O.y, embreeRay.ray.org_z = r.O.z;
			embreeRay.ray.dir_x = r.D.x, embreeRay.ray.dir_y = r.D.y, embreeRay.ray.dir_z = r.D.z;
			embreeRay.ray.tnear = 0, embreeRay.ray.tfar = r.hit.t;
			embreeRay.ray.mask = -1, embreeRay.ray.flags = 0;
			embreeRay.hit.geomID = RTC_INVALID_GEOMETRY_ID;
			embreeRay.hit.instID[0] = RTC_INVALID_GEOMETRY_ID;
			rtcIntersect1( embreeScene, &embreeRay );
		}
		dist = embreeRay.ray.tfar;
		break;
	}
	default: // unsupported layout. See note in constructor.
		break;
	}
	return dist;
}

float AccStruc::IntersectBatchPackets( char* rayData, int rayCount )
{
	float origDist = ((Ray*)rayData)[0].hit.t;
	float dist = origDist;
	Ray batch[TINYBVH_BUNDLE_RAYS];
	switch (layout)
	{
	case BVH4_WIVE:
	{
		BVH4_CPU* accstruc = (BVH4_CPU*)bvh;
		for (int i = 0; i < rayCount; i += TINYBVH_BUNDLE_RAYS)
		{
			char* rd = rayData + i * 64;
			for (int j = 0; j < TINYBVH_BUNDLE_RAYS; j++, rd += 64) memcpy( (char*)(batch + j), rd, 64 );
			accstruc->IntersectBundle( batch );
		}
		break;
	}
	default: // unsupported layout. Packets require BVH4_WIVE.
		break;
	}
	return dist;
}

void AccStruc::OcclusionBatchMT( char* rayData, int rayCount )
{
	int slices = std::thread::hardware_concurrency() * 4;
	int sliceSize = rayCount / slices;
	tinybvh_parallel_for( context, slices, [&]( uint32_t i )
		{ OcclusionBatch( rayData + sliceSize * i * 64, sliceSize ); } );
}
void AccStruc::OcclusionBatchMTPackets( char* rayData, int rayCount )
{
	constexpr int slices = 64; // intentional power of 2 so we always get bundles of 64N.
	int sliceSize = rayCount / slices;
	tinybvh_parallel_for( context, slices, [&]( uint32_t i )
		{ OcclusionBatchPackets( rayData + sliceSize * i * 64, sliceSize ); } );
}

void AccStruc::OcclusionBatch( char* rayData, int rayCount )
{
	switch (layout)
	{
	case BVH2:
	{
		BVH* accstruc = (BVH*)bvh;
		for (int i = 0; i < rayCount; i++, rayData += 64) accstruc->IsOccluded( ((Ray*)rayData)[0] );
		break;
	}
	case BVH4_WIVE:
	{
		BVH4_CPU* accstruc = (BVH4_CPU*)bvh;
		for (int i = 0; i < rayCount; i++, rayData += 64) accstruc->IsOccluded( ((Ray*)rayData)[0] );
		break;
	}
	case BVH8_WIVE:
	{
		BVH8_CPU* accstruc = (BVH8_CPU*)bvh;
		for (int i = 0; i < rayCount; i++, rayData += 64) accstruc->IsOccluded( ((Ray*)rayData)[0] );
		break;
	}
	case GPU_BVH:
	{
		BVH_GPU* accstruc = (BVH_GPU*)bvh;
		for (int i = 0; i < rayCount; i++, rayData += 64) accstruc->IsOccluded( ((Ray*)rayData)[0] );
		break;
	}
	case GPU_BVH4:
	case GPU_CWBVH4:
	{
		BVH4_GPU* accstruc = (BVH4_GPU*)bvh;
		for (int i = 0; i < rayCount; i++, rayData += 64) accstruc->IsOccluded( ((Ray*)rayData)[0] );
		break;
	}
	case CWBVH:
	{
		BVH8_CWBVH* accstruc = (BVH8_CWBVH*)bvh;
		for (int i = 0; i < rayCount; i++, rayData += 64) accstruc->IsOccluded( ((Ray*)rayData)[0] );
		break;
	}
	case AMD_HWRT:
	{
		BVH4_AMD_HW* accstruc = (BVH4_AMD_HW*)bvh;
		for (int i = 0; i < rayCount; i++, rayData += 64) accstruc->bvh4.bvh.IsOccluded( ((Ray*)rayData)[0] );
		break;
	}
	case AMD_HWRT8:
	{
		CWBVH8_AMD_HW* accstruc = (CWBVH8_AMD_HW*)bvh;
		for (int i = 0; i < rayCount; i++, rayData += 64) accstruc->bvh8.bvh.IsOccluded( ((Ray*)rayData)[0] );
		break;
	}
	case MADMANN91:
	{
		// for this experiment we use ideal circumstances for the Manmann91 library:
		// - Precomputed triangle data (Woop?), precomputation not included in timing;
		// - The fast traversal path (rather than the robust one);
		// - For shadow rays we use the AnyHit code.
		// NOTE: for now we skip this test as a stack overflow is triggered.
		bvh::v2::SmallStack<_Bvh::Index, 64> stack;
		for (int i = 0; i < rayCount; i++)
		{
			const Ray& r = *(Ray*)(rayData + 64 * i);
			_Ray ray = { _Vec3( r.O.x, r.O.y, r.O.z ), _Vec3( r.D.x, r.D.y, r.D.z ), 0, r.hit.t };
			madmannbvh.intersect<true, false>( ray, madmannbvh.get_root().index, stack, [&]( size_t begin, size_t end )
				{
					for (size_t i = begin; i < end; ++i)
						if (precomputed_tris[i].intersect( ray )) return false;
					return true;
				} );
		}
		break;
	}
	case EMBREE:
	{
		RTCRay embreeRay;
		for (int i = 0; i < rayCount; i++)
		{
			const Ray& r = *(Ray*)(rayData + 64 * i);
			embreeRay.org_x = r.O.x, embreeRay.org_y = r.O.y, embreeRay.org_z = r.O.z;
			embreeRay.dir_x = r.D.x, embreeRay.dir_y = r.D.y, embreeRay.dir_z = r.D.z;
			embreeRay.tnear = 0, embreeRay.tfar = r.hit.t;
			embreeRay.mask = -1, embreeRay.flags = RTC_RAY_QUERY_FLAG_COHERENT;
			rtcOccluded1( embreeScene, &embreeRay );
		}
		break;
	}
	default: // unsupported layout. See note in constructor.
		break;
	}
}

void AccStruc::OcclusionBatchPackets( char* rayData, int rayCount )
{
	Ray batch[TINYBVH_BUNDLE_RAYS];
	bool occluded[TINYBVH_BUNDLE_RAYS];
	switch (layout)
	{
	case BVH4_WIVE:
	{
		BVH4_CPU* accstruc = (BVH4_CPU*)bvh;
		for (int i = 0; i < rayCount; i += TINYBVH_BUNDLE_RAYS)
		{
			char* rd = rayData + i * 64;
			for (int j = 0; j < TINYBVH_BUNDLE_RAYS; j++, rd += 64) memcpy( (char*)(batch + j), rd, 64 );
			accstruc->IsOccludedBundle( batch, occluded );
		}
		break;
	}
	default: // unsupported layout, must be BVH4_WIVE.
		break;
	}
}

bvhvec3 AccStruc::SceneExtent()
{
	if (layout == EMBREE || layout == MADMANN91 || layout == VULKAN_RT)
	{
		// hacky way to get scene extents, via a TinyBVH bvh.
		BVH bvh;
		if (flags & INDEXED) bvh.Build( primSet->verts, primSet->indices, primSet->primCount );
		else bvh.Build( primSet->verts, primSet->primCount );
		bvhvec3 extent = bvh.aabbMax - bvh.aabbMin;
		return extent;
	}
	else return bvh->aabbMax - bvh->aabbMin;
}

}; // namespace tinybvh