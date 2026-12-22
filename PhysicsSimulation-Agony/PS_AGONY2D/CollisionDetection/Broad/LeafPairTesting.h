#pragma once
#include "BvhNode.h"
#include "BvhTreeView.h"
#include "Math.h"

#include "PS_AGONY2D/Simd.h"
#include "PS_AGONY2D/ScratchStorage/DynamicScratch.h"

#include "Ecstasy/Core/Portability.h"

#include <array>
#include <bit>
#include <cstdint>

namespace PS_AGONY2D::BroadPhaseInternal
{
	inline constexpr uint32_t upperTriMask(uint32_t i, uint32_t laneBase, uint32_t laneCount, uint32_t allLanesMask)
	{
		if (i < laneBase)
		{
			return allLanesMask;
		}
		if (i >= laneBase + laneCount)
		{
			return 0u;
		}
		const uint32_t offset = i - laneBase;
		return (allLanesMask << (offset + 1)) & allLanesMask;
	}

	template<uint32_t Width, uint32_t Height>
	constexpr auto makeMaskArray()
	{
		constexpr uint32_t LANES = RealV::lanes;
		constexpr uint32_t ALL_LANES_MASK = (1u << LANES) - 1u;
		constexpr uint32_t LANES_LOG2 = ceilLog2(LANES);

		std::array<std::array<uint32_t, Height>, Width> masks{};
		for (uint32_t i = 0; i < Width; i++)
		{
			for (uint32_t j = 0; j < Height; j++)
			{
				masks[i][j] = upperTriMask(i, j << LANES_LOG2, LANES, ALL_LANES_MASK);
			}
		}
		return masks;
	}

	inline constexpr uint32_t LEAF_TEST_LANES = RealV::lanes;
	inline constexpr uint32_t LEAF_TEST_LANES_LOG2 = ceilLog2(LEAF_TEST_LANES);
	inline constexpr auto leafSelfCrossMaskArray = makeMaskArray<BvhNode::KD_LEAF_SIZE, BvhNode::KD_LEAF_SIZE / LEAF_TEST_LANES>();
	inline constexpr size_t PAIR_PUSH_BUFFER_CAPACITY = 256;

	// Batches ObjectPair writes and flushes them to 'dest' in bulk. One instance per thread.
	struct PairPushBuffer
	{
		ObjectPair buffer[PAIR_PUSH_BUFFER_CAPACITY];
		uint32_t size = 0;
		DynamicScratch<ObjectPair>& dest;

		explicit PairPushBuffer(DynamicScratch<ObjectPair>& destIn) noexcept : dest(destIn) {}

		inline void push(ObjectDenseIndex a, ObjectDenseIndex b) noexcept
		{
			buffer[size++] = { a, b };
			if (size == PAIR_PUSH_BUFFER_CAPACITY)
			{
				flush();
			}
		}

		inline void flush() noexcept
		{
			dest.insert(dest.end(), buffer, buffer + size);
			size = 0;
		}
	};

	// Tests all colliders within one leaf against each other.
	inline void testLeafSelfCross(
		const BvhNode& node,
		const BvhTreeView& tree,
		const ObjectDenseIndex* ECSTASY_RESTRICT colliderOwnerPtr,
		uint32_t* ECSTASY_RESTRICT masks,
		PairPushBuffer& pushBuffer)
	{
		// Skipping empty mask rows with a branch is faster than computing the start lane.

		const size_t srcIndex = node.leafIndex * BvhNode::KD_LEAF_SIZE;
		const Real* ECSTASY_RESTRICT leafMinX = tree.leafMinX + srcIndex;
		const Real* ECSTASY_RESTRICT leafMaxX = tree.leafMaxX + srcIndex;
		const Real* ECSTASY_RESTRICT leafMinY = tree.leafMinY + srcIndex;
		const Real* ECSTASY_RESTRICT leafMaxY = tree.leafMaxY + srcIndex;
		const ObjectDenseIndex* ECSTASY_RESTRICT nodeIndicesPtr = tree.indices + node.begin;
		const uint32_t count = node.end - node.begin;

		for (uint32_t i = 0; i < count; i++)
		{
			const RealV vMinXi(leafMinX[i]);
			const RealV vMaxXi(leafMaxX[i]);
			const RealV vMinYi(leafMinY[i]);
			const RealV vMaxYi(leafMaxY[i]);

			const uint32_t* maskRow = leafSelfCrossMaskArray[i].data();
			uint32_t totalMask = 0;
			for (uint32_t j = 0; j < BvhNode::KD_LEAF_SIZE / LEAF_TEST_LANES; j++)
			{
				const uint32_t overlapMask = maskRow[j];
				if (overlapMask == 0) [[unlikely]]
				{
					continue;
				}

				const uint32_t bigJ = j << LEAF_TEST_LANES_LOG2;

				const RealV vMinXj = Simd::load(leafMinX + bigJ);
				const RealV vMaxXj = Simd::load(leafMaxX + bigJ);
				const RealV vMinYj = Simd::load(leafMinY + bigJ);
				const RealV vMaxYj = Simd::load(leafMaxY + bigJ);

				const auto overlap =
					(vMinXi < vMaxXj) & (vMaxXi > vMinXj) &
					(vMinYi < vMaxYj) & (vMaxYi > vMinYj);

				totalMask |= (Simd::movemask(overlap) & overlapMask) << bigJ;
			}
			masks[i] = totalMask;
		}
		for (uint32_t i = 0; i < count; i++)
		{
			uint32_t mask = masks[i];
			while (mask)
			{
				const uint32_t lane = std::countr_zero(mask);
				mask &= mask - 1;
				const ObjectDenseIndex colliderA = nodeIndicesPtr[i];
				const ObjectDenseIndex colliderB = nodeIndicesPtr[lane];
				if (colliderOwnerPtr[colliderA] == colliderOwnerPtr[colliderB]) // Same body.
				{
					continue;
				}
				pushBuffer.push(colliderA, colliderB);
			}
		}
	}

	// Tests every collider in leaf A against every collider in leaf B.
	// CheckSameBody = true for leaves of one tree; false for leaves of different trees
	// (a body lives in one tree only), where 'colliderOwnerPtr' may be null.
	// Pairs are pushed as (A, B).
	template<bool CheckSameBody>
	inline void testLeafPairCross(
		const BvhNode& nodeA,
		const BvhTreeView& treeA,
		const BvhNode& nodeB,
		const BvhTreeView& treeB,
		[[maybe_unused]] const ObjectDenseIndex* ECSTASY_RESTRICT colliderOwnerPtr,
		uint32_t* ECSTASY_RESTRICT masks,
		PairPushBuffer& pushBuffer)
	{
		const uint32_t countA = nodeA.end - nodeA.begin;

		const size_t srcIndexA = nodeA.leafIndex * BvhNode::KD_LEAF_SIZE;
		const Real* ECSTASY_RESTRICT leafAMinX = treeA.leafMinX + srcIndexA;
		const Real* ECSTASY_RESTRICT leafAMaxX = treeA.leafMaxX + srcIndexA;
		const Real* ECSTASY_RESTRICT leafAMinY = treeA.leafMinY + srcIndexA;
		const Real* ECSTASY_RESTRICT leafAMaxY = treeA.leafMaxY + srcIndexA;

		const size_t srcIndexB = nodeB.leafIndex * BvhNode::KD_LEAF_SIZE;
		const Real* ECSTASY_RESTRICT leafBMinX = treeB.leafMinX + srcIndexB;
		const Real* ECSTASY_RESTRICT leafBMaxX = treeB.leafMaxX + srcIndexB;
		const Real* ECSTASY_RESTRICT leafBMinY = treeB.leafMinY + srcIndexB;
		const Real* ECSTASY_RESTRICT leafBMaxY = treeB.leafMaxY + srcIndexB;

		const ObjectDenseIndex* ECSTASY_RESTRICT nodeAIndicesPtr = treeA.indices + nodeA.begin;
		const ObjectDenseIndex* ECSTASY_RESTRICT nodeBIndicesPtr = treeB.indices + nodeB.begin;

		for (uint32_t i = 0; i < countA; i++)
		{
			const RealV vMinXi(leafAMinX[i]);
			const RealV vMaxXi(leafAMaxX[i]);
			const RealV vMinYi(leafAMinY[i]);
			const RealV vMaxYi(leafAMaxY[i]);

			uint32_t totalMask = 0;
			for (uint32_t j = 0; j < BvhNode::KD_LEAF_SIZE; j += LEAF_TEST_LANES)
			{
				const RealV vMinXj = Simd::load(leafBMinX + j);
				const RealV vMaxXj = Simd::load(leafBMaxX + j);
				const RealV vMinYj = Simd::load(leafBMinY + j);
				const RealV vMaxYj = Simd::load(leafBMaxY + j);

				const auto overlap =
					(vMinXi < vMaxXj) & (vMaxXi > vMinXj) &
					(vMinYi < vMaxYj) & (vMaxYi > vMinYj);

				totalMask |= Simd::movemask(overlap) << j;
			}
			masks[i] = totalMask;
		}
		for (uint32_t i = 0; i < countA; i++)
		{
			uint32_t mask = masks[i];
			while (mask)
			{
				const uint32_t lane = std::countr_zero(mask);
				mask &= mask - 1;
				const ObjectDenseIndex colliderA = nodeAIndicesPtr[i];
				const ObjectDenseIndex colliderB = nodeBIndicesPtr[lane];
				if constexpr (CheckSameBody)
				{
					if (colliderOwnerPtr[colliderA] == colliderOwnerPtr[colliderB])
					{
						continue;
					}
				}
				pushBuffer.push(colliderA, colliderB);
			}
		}
	}
}
