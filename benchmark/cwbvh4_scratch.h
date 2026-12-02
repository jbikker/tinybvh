// 48-byte CWBVH-style 4-wide GPU node (layout GPU_CWBVH4), converted from the
// MBVH<4> that BVH4_GPU builds. Node, 3 blocks of 16 bytes:
// block0: origin xyz (float), ex, ey, ez (exponent + 127, child bound = origin + q * 2^e), imask (bit i: interior)
// block1: base (first block of the child group), meta[4] (leaf tri count, 0 otherwise), qlo.x[4], qhi.x[4]
// A leaf's first tri is the sum of the counts of the slots before it (kernel: meta * 0x01010100).
// block2: qlo.y[4], qhi.y[4], qlo.z[4], qhi.z[4]
// Child group at base: interior children (3 blocks each), then leaf triangles (v0 + primIdx, e1, e2; 3 blocks each).
#pragma once
#include <vector>

struct CW4Stats { uint32_t nodes = 0, tris = 0, blocks = 0, maxLeaf = 0, maxNodeTris = 0; };

inline int32_t CW4QuantExp( const float extent )
{
	if (!(extent > 0)) return -126;
	const uint32_t b = tinybvh_as_uint( extent * (1.0f / 255.0f) );
	const int32_t e = (int32_t)((b >> 23) & 255) - 127;
	if (e < -126) return -126;
	if (e > 125) return 126;
	return (b & 0x7FFFFF) ? e + 1 : e;
}

// returns false if the counts do not fit: 127 per leaf, 255 per node, 2^24 blocks in all (leaf child word)
inline bool ConvertCW4( const MBVH<4>& bvh4, std::vector<bvhvec4>& out, CW4Stats& stats )
{
	struct Item { uint32_t node, addr; };
	std::vector<Item> stack;
	// pass 1: size, and the limits of the meta byte
	uint64_t blocks = 3;
	{
		std::vector<uint32_t> todo{ 0 };
		while (!todo.empty())
		{
			const MBVH<4>::MBVHNode& n = bvh4.mbvhNode[todo.back()];
			todo.pop_back();
			uint32_t nodeTris = 0;
			for (int i = 0; i < 4; i++) if (n.child[i])
			{
				const MBVH<4>::MBVHNode& c = bvh4.mbvhNode[n.child[i]];
				if (c.isLeaf())
				{
					stats.maxLeaf = tinybvh_max( stats.maxLeaf, (uint32_t)c.triCount );
					nodeTris += c.triCount, blocks += 3 * c.triCount;
					if (c.triCount > 127 || nodeTris > 255) return false;
				}
				else todo.push_back( n.child[i] ), blocks += 3;
			}
			stats.maxNodeTris = tinybvh_max( stats.maxNodeTris, nodeTris );
		}
	}
	if (blocks >= (1u << 24)) return false;
	out.assign( (size_t)blocks, bvhvec4( 0 ) );
	uint32_t ptr = 3;
	stack.push_back( { 0, 0 } );
	while (!stack.empty())
	{
		const Item item = stack.back();
		stack.pop_back();
		const MBVH<4>::MBVHNode& n = bvh4.mbvhNode[item.node];
		const bvhvec3 lo = n.aabbMin, ext = n.aabbMax - n.aabbMin;
		const int32_t e[3] = { CW4QuantExp( ext.x ), CW4QuantExp( ext.y ), CW4QuantExp( ext.z ) };
		const float step[3] = { tinybvh_as_float( (uint32_t)(e[0] + 127) << 23 ), tinybvh_as_float( (uint32_t)(e[1] + 127) << 23 ), tinybvh_as_float( (uint32_t)(e[2] + 127) << 23 ) };
		const float rstep[3] = { tinybvh_as_float( (uint32_t)(127 - e[0]) << 23 ), tinybvh_as_float( (uint32_t)(127 - e[1]) << 23 ), tinybvh_as_float( (uint32_t)(127 - e[2]) << 23 ) };
		uint32_t interior = 0, imask = 0;
		for (int i = 0; i < 4; i++) if (n.child[i] && !bvh4.mbvhNode[n.child[i]].isLeaf()) imask |= 1 << i, interior++;
		const uint32_t base = ptr;
		uint32_t triPtr = base + 3 * interior, triIdx = 0, rank = 0;
		uint8_t meta[4] = {}, qlo[3][4], qhi[3][4];
		for (int a = 0; a < 3; a++) for (int i = 0; i < 4; i++) qlo[a][i] = 255, qhi[a][i] = 0;
		for (int i = 0; i < 4; i++) if (n.child[i])
		{
			const MBVH<4>::MBVHNode& c = bvh4.mbvhNode[n.child[i]];
			for (int a = 0; a < 3; a++)
			{
				// floor / ceil, then step outward until the decoded box contains the child box
				const float cmin = c.aabbMin[a], cmax = c.aabbMax[a];
				int32_t ql = (int32_t)floorf( (cmin - lo[a]) * rstep[a] ), qh = (int32_t)ceilf( (cmax - lo[a]) * rstep[a] );
				ql = tinybvh_clamp( ql, 0, 255 ), qh = tinybvh_clamp( qh, 0, 255 );
				while (ql > 0 && lo[a] + (float)ql * step[a] > cmin) ql--;
				while (qh < 255 && lo[a] + (float)qh * step[a] < cmax) qh++;
				qlo[a][i] = (uint8_t)ql, qhi[a][i] = (uint8_t)qh;
			}
			if (!c.isLeaf())
			{
				stack.push_back( { n.child[i], base + 3 * rank++ } );
				continue;
			}
			meta[i] = (uint8_t)c.triCount;
			for (uint32_t j = 0; j < c.triCount; j++, triIdx++)
			{
				const uint32_t primIdx = bvh4.bvh.primIdx[c.firstTri + j];
				const uint32_t i0 = bvh4.bvh.vertIdx ? bvh4.bvh.vertIdx[primIdx * 3] : primIdx * 3;
				const uint32_t i1 = bvh4.bvh.vertIdx ? bvh4.bvh.vertIdx[primIdx * 3 + 1] : primIdx * 3 + 1;
				const uint32_t i2 = bvh4.bvh.vertIdx ? bvh4.bvh.vertIdx[primIdx * 3 + 2] : primIdx * 3 + 2;
				bvhvec4 v0 = bvh4.bvh.verts[i0];
				out[triPtr + 1] = bvh4.bvh.verts[i1] - v0;
				out[triPtr + 2] = bvh4.bvh.verts[i2] - v0;
				v0.w = tinybvh_as_float( primIdx );
				out[triPtr] = v0, triPtr += 3;
			}
			stats.tris += c.triCount;
		}
		ptr = triPtr;
		uint32_t* w = (uint32_t*)&out[item.addr];
		w[0] = tinybvh_as_uint( lo.x ), w[1] = tinybvh_as_uint( lo.y ), w[2] = tinybvh_as_uint( lo.z );
		w[3] = (uint32_t)(e[0] + 127) | ((uint32_t)(e[1] + 127) << 8) | ((uint32_t)(e[2] + 127) << 16) | (imask << 24);
		w[4] = base;
		memcpy( &w[5], meta, 4 );
		memcpy( &w[6], qlo[0], 4 ), memcpy( &w[7], qhi[0], 4 );
		memcpy( &w[8], qlo[1], 4 ), memcpy( &w[9], qhi[1], 4 );
		memcpy( &w[10], qlo[2], 4 ), memcpy( &w[11], qhi[2], 4 );
		stats.nodes++;
	}
	stats.blocks = ptr;
	return ptr == blocks;
}
