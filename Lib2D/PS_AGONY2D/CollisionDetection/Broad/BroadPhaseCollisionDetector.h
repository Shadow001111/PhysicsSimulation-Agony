#pragma once
#include "BvhTree.h"
#include "QueryShapes.h"

#include "Common/CollisionDetection/Broad/Detector.h"

#include "Common/MemoryUsageTracking.h"
#include "Common/Types/ExecutionPolicy.h"

#include <cstdint>
#include <vector>
#include <array>

namespace PS_AGONY2D
{
	// This detector operates over COLLIDER AABBs.
	// Each tree type holds its own colliders. Only dynamic colliders start queries.
	class BroadPhaseCollisionDetector
	{
		AABBSoAViewer collidersAABB;
		const DenseIndex* colliderBodyIndex = nullptr; // Collider -> owning body; rejects same-body pairs.

		std::array<BvhTree, size_t(BvhTreeType::COUNT)> trees;

		PS_AGONY_COMMON::BroadPhaseInternal::Detector::CapacityHints capacityHints;
		PS_AGONY_COMMON::BroadPhaseInternal::Detector::QueryPairsThreadedResources queryPairsThreadedResources;

		ExecutionPolicy executionPolicy{ 1 };
	public:
		BroadPhaseCollisionDetector() = default;
		~BroadPhaseCollisionDetector() = default;
		BroadPhaseCollisionDetector(const BroadPhaseCollisionDetector&) = delete;
		BroadPhaseCollisionDetector& operator=(const BroadPhaseCollisionDetector&) = delete;
		BroadPhaseCollisionDetector(BroadPhaseCollisionDetector&&) = delete;
		BroadPhaseCollisionDetector& operator=(BroadPhaseCollisionDetector&&) = delete;

		// 'aabbs' must be COLLIDER AABBs. 'colliderBodyIndexIn' maps collider index -> owning
		// body index and is used to reject pairs of colliders that belong to the same body.
		void setDataViewers(
			const AABBSoAViewer& colliderAABBs, const DenseIndex* colliderBodyIndex
		);

		// Clears all trees. Call when there are zero colliders so stale tree data
		// isn't served to queries.
		void resetCollisionData();

		void updateTrees(const TreesUpdateParams& params, ScratchPool& scratchPool);

		void refitTrees(BvhTreeTypeFlag flags);

		// Initial capacity for the output of findCollisions.
		[[nodiscard]] size_t getPairCapacityHint() const noexcept
		{
			return capacityHints.outputPairs;
		}

		// Writes overlapping COLLIDER pairs into 'outPairs', which must have a buffer.
		// Cross-tree pairs are ordered as in CROSS_TREE_PAIRS. 'scratchPool' is used for temporaries.
		void findCollisions(
			ScratchPool& scratchPool,
			DynamicScratch<DensePair>& outPairs
		);

		void getLeafNodeAABBs(BvhTreeTypeFlag flags, std::vector<AABB>& outAABBs) const;

		// Returns COLLIDER indices (in tree type order) whose AABB overlaps the query shape.
		template <typename ShapeQuery>
		void queryCollidersInShape(const ShapeQuery& shape, BvhTreeTypeFlag flags, std::vector<DenseIndex>& outColliders) const;

		// Returns the AABBs of leaf nodes (of the selected trees) overlapping the query shape.
		template <typename ShapeQuery>
		void queryLeafNodeAABBsInShape(const ShapeQuery& shape, BvhTreeTypeFlag flags, std::vector<AABB>& outAABBs) const;

		// Returns nullptr if type is invalid.
		const BvhTree* getTree(BvhTreeType type) const noexcept
		{
			if (size_t(type) < size_t(BvhTreeType::COUNT)) [[likely]]
			{
				return &trees[size_t(type)];
			}
			return nullptr;
		}

		ExecutionPolicy& getExecutionPolicy() noexcept { return executionPolicy; }

		void collectMemoryUsage(MemoryUsageTracking& memoryTracking, uint32_t parentNodeIndex) const;
	private:
		void updateTree(BvhTree& tree, TreeUpdate updateType, IndexRange colliderRange, Real adaptiveRebuildRatio, ScratchPool& scratchPool);

		void queryPairs(ScratchPool& scratchPool, DynamicScratch<DensePair>& outPairs);
		void queryPairsThreaded(ScratchPool& scratchPool, size_t workerCount, DynamicScratch<DensePair>& outPairs);
	};

	template <typename ShapeQuery>
	inline void BroadPhaseCollisionDetector::queryCollidersInShape(
		const ShapeQuery& shape,
		BvhTreeTypeFlag flags,
		std::vector<DenseIndex>& outColliders
	) const
	{
		uint32_t mask = static_cast<uint32_t>(flags);
		while (mask)
		{
			const uint32_t treeIndex = std::countr_zero(mask);
			mask &= mask - 1;
			trees[treeIndex].queryCollidersInShape(shape, outColliders);
		}
	}

	template <typename ShapeQuery>
	inline void BroadPhaseCollisionDetector::queryLeafNodeAABBsInShape(
		const ShapeQuery& shape,
		BvhTreeTypeFlag flags,
		std::vector<AABB>& outAABBs
	) const
	{
		uint32_t mask = static_cast<uint32_t>(flags);
		while (mask)
		{
			const uint32_t treeIndex = std::countr_zero(mask);
			mask &= mask - 1;
			trees[treeIndex].queryLeafNodeAABBsInShape(shape, outAABBs);
		}
	}
}