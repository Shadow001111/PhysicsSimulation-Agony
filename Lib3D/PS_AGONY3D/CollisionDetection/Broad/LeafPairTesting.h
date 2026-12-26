#pragma once
#include "BvhNode.h"
#include "BvhTreeView.h"

#include "Common/CollisionDetection/Broad/LeafPairTesting.h"

#include "Ecstasy/Core/Portability.h"

#include <bit>

namespace PS_AGONY3D::BroadPhaseInternal::LeafPairTesting
{
	using namespace PS_AGONY_COMMON::BroadPhaseInternal::LeafPairTesting;

	// Tests all colliders within one leaf against each other.
	inline void selfCross(
		const BvhNode& node,
		const BvhTreeView& tree,
		const DenseIndex* ECSTASY_RESTRICT colliderOwnerPtr,
		uint32_t* ECSTASY_RESTRICT masks,
		PairPushBuffer& pushBuffer)
	{
		// Skipping empty mask rows with a branch is faster than computing the start lane.

		constexpr auto leafSelfCrossMaskArray = makeMaskArray<BvhNode::KD_LEAF_SIZE, BvhNode::KD_LEAF_SIZE / LEAF_TEST_LANES>();

		const size_t srcIndex = node.leafIndex * BvhNode::KD_LEAF_SIZE;
		const Real* ECSTASY_RESTRICT leafMinX = tree.leafMinX + srcIndex;
		const Real* ECSTASY_RESTRICT leafMaxX = tree.leafMaxX + srcIndex;
		const Real* ECSTASY_RESTRICT leafMinY = tree.leafMinY + srcIndex;
		const Real* ECSTASY_RESTRICT leafMaxY = tree.leafMaxY + srcIndex;
		const Real* ECSTASY_RESTRICT leafMinZ = tree.leafMinZ + srcIndex;
		const Real* ECSTASY_RESTRICT leafMaxZ = tree.leafMaxZ + srcIndex;
		const DenseIndex* ECSTASY_RESTRICT nodeIndicesPtr = tree.indices + node.begin;
		const uint32_t count = node.end - node.begin;

		for (uint32_t i = 0; i < count; i++)
		{
			const RealV vMinXi(leafMinX[i]);
			const RealV vMaxXi(leafMaxX[i]);
			const RealV vMinYi(leafMinY[i]);
			const RealV vMaxYi(leafMaxY[i]);
			const RealV vMinZi(leafMinZ[i]);
			const RealV vMaxZi(leafMaxZ[i]);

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
				const RealV vMinZj = Simd::load(leafMinZ + bigJ);
				const RealV vMaxZj = Simd::load(leafMaxZ + bigJ);

				const auto overlap =
					(vMinXi < vMaxXj) & (vMaxXi > vMinXj) &
					(vMinYi < vMaxYj) & (vMaxYi > vMinYj) &
					(vMinZi < vMaxZj) & (vMaxZi > vMinZj);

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
				const DenseIndex colliderA = nodeIndicesPtr[i];
				const DenseIndex colliderB = nodeIndicesPtr[lane];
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
	inline void pairCross(
		const BvhNode& nodeA,
		const BvhTreeView& treeA,
		const BvhNode& nodeB,
		const BvhTreeView& treeB,
		[[maybe_unused]] const DenseIndex* ECSTASY_RESTRICT colliderOwnerPtr,
		uint32_t* ECSTASY_RESTRICT masks,
		PairPushBuffer& pushBuffer)
	{
		const uint32_t countA = nodeA.end - nodeA.begin;

		const size_t srcIndexA = nodeA.leafIndex * BvhNode::KD_LEAF_SIZE;
		const Real* ECSTASY_RESTRICT leafAMinX = treeA.leafMinX + srcIndexA;
		const Real* ECSTASY_RESTRICT leafAMaxX = treeA.leafMaxX + srcIndexA;
		const Real* ECSTASY_RESTRICT leafAMinY = treeA.leafMinY + srcIndexA;
		const Real* ECSTASY_RESTRICT leafAMaxY = treeA.leafMaxY + srcIndexA;
		const Real* ECSTASY_RESTRICT leafAMinZ = treeA.leafMinZ + srcIndexA;
		const Real* ECSTASY_RESTRICT leafAMaxZ = treeA.leafMaxZ + srcIndexA;

		const size_t srcIndexB = nodeB.leafIndex * BvhNode::KD_LEAF_SIZE;
		const Real* ECSTASY_RESTRICT leafBMinX = treeB.leafMinX + srcIndexB;
		const Real* ECSTASY_RESTRICT leafBMaxX = treeB.leafMaxX + srcIndexB;
		const Real* ECSTASY_RESTRICT leafBMinY = treeB.leafMinY + srcIndexB;
		const Real* ECSTASY_RESTRICT leafBMaxY = treeB.leafMaxY + srcIndexB;
		const Real* ECSTASY_RESTRICT leafBMinZ = treeB.leafMinZ + srcIndexB;
		const Real* ECSTASY_RESTRICT leafBMaxZ = treeB.leafMaxZ + srcIndexB;

		const DenseIndex* ECSTASY_RESTRICT nodeAIndicesPtr = treeA.indices + nodeA.begin;
		const DenseIndex* ECSTASY_RESTRICT nodeBIndicesPtr = treeB.indices + nodeB.begin;

		for (uint32_t i = 0; i < countA; i++)
		{
			const RealV vMinXi(leafAMinX[i]);
			const RealV vMaxXi(leafAMaxX[i]);
			const RealV vMinYi(leafAMinY[i]);
			const RealV vMaxYi(leafAMaxY[i]);
			const RealV vMinZi(leafAMinZ[i]);
			const RealV vMaxZi(leafAMaxZ[i]);

			uint32_t totalMask = 0;
			for (uint32_t j = 0; j < BvhNode::KD_LEAF_SIZE; j += LEAF_TEST_LANES)
			{
				const RealV vMinXj = Simd::load(leafBMinX + j);
				const RealV vMaxXj = Simd::load(leafBMaxX + j);
				const RealV vMinYj = Simd::load(leafBMinY + j);
				const RealV vMaxYj = Simd::load(leafBMaxY + j);
				const RealV vMinZj = Simd::load(leafBMinZ + j);
				const RealV vMaxZj = Simd::load(leafBMaxZ + j);

				const auto overlap =
					(vMinXi < vMaxXj) & (vMaxXi > vMinXj) &
					(vMinYi < vMaxYj) & (vMaxYi > vMinYj) &
					(vMinZi < vMaxZj) & (vMaxZi > vMinZj);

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
				const DenseIndex colliderA = nodeAIndicesPtr[i];
				const DenseIndex colliderB = nodeBIndicesPtr[lane];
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
