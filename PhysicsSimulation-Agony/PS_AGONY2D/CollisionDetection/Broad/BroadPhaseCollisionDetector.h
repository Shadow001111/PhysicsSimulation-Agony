#pragma once
#include "BvhNode.h"
#include "BvhTree.h"
#include "QueryShapes.h"
#include "Math.h"

#include "PS_AGONY2D/MemoryUsageTracking.h"
#include "PS_AGONY2D/Types/ExecutionPolicy.h"

#include <atomic>
#include <cstdint>
#include <vector>
#include <array>

namespace PS_AGONY2D
{
	// How a tree is updated by updateTrees.
	enum class TreeUpdate : uint8_t
	{
		None,
		Refit,
		RefitAdaptive, // Refit, but rebuild once the tree quality degrades.
		Rebuild
	};

	// Cross-tree query pairs, ordered (first, second). Add a line here to enable another pair.
	struct TreePair
	{
		BvhTreeType first, second;
	};
	inline constexpr std::array CROSS_TREE_PAIRS{
		TreePair{ BvhTreeType::Dynamic, BvhTreeType::Static },
		TreePair{ BvhTreeType::Dynamic, BvhTreeType::Sleeping }
	};
	inline constexpr size_t CROSS_PAIR_COUNT = CROSS_TREE_PAIRS.size();

	struct TreesUpdateParams
	{
		std::array<TreeUpdate, 3> types{};
		std::array<IndexRange, 3> ranges{};
		Real adaptiveRebuildRatio = Real(1.5);
	};

	// NOTE: This detector operates over COLLIDER AABBs, not body AABBs.
	// Every ObjectIndex produced or consumed here is a ColliderIndex. Callers that
	// need the owning body must resolve it via ColliderSoAViewer::bodyIndex.
	//
	// Each tree type holds its own colliders. Only dynamic colliders start queries.
	class BroadPhaseCollisionDetector
	{
		// Sizes from the previous query, used to pick scratch buffers.
		struct CapacityHints
		{
			size_t selfLeafPairs = 0;
			std::array<size_t, CROSS_PAIR_COUNT> crossLeafPairs{};
			size_t workerLeafPairs = 0;
			size_t workerPairs = 0;
		};

		struct QueryPairsThreadedResources
		{
			struct alignas(64) WorkerData
			{
				DynamicScratch<BvhNodePair> leafPairs;
				DynamicScratch<ObjectPair> pairs;
				size_t peakLeafPairCount = 0;

				std::atomic<bool> isDone{ false };

				WorkerData() = default;

				// Only moved between queries, when it holds no data.
				WorkerData(WorkerData&&) noexcept
				{
				}
			};

			// Ordered work list. Concatenating task outputs in this order reproduces
			// the single-threaded pair order exactly, for any worker count.
			enum class TaskKind : uint8_t
			{
				SelfLeaves,    // Range of self leaves, ascending.
				SelfLeafPairs, // Range of self leaf pairs, ascending.
				SelfNodes,     // Range of self node pairs, processed DESCENDING (stack order).
				CrossNodes     // Range of cross node pairs, ascending (already DFS-ordered).
			};

			struct Task
			{
				TaskKind kind;
				uint32_t pair, begin, end; // 'pair' indexes CROSS_TREE_PAIRS (CrossNodes only).
			};

			// Where a task's pairs live: workerData[worker].pairs[begin, end).
			struct TaskOutput
			{
				uint32_t worker, begin, end;
			};

			std::vector<WorkerData> workerData;
			std::vector<Task> tasks;
			std::vector<TaskOutput> taskOutputs;
		};

		AABBSoAViewer collidersAABB;
		const ObjectDenseIndex* colliderBodyIndex = nullptr; // Collider -> owning body; rejects same-body pairs.

		std::array<BvhTree, 3> trees;

		CapacityHints capacityHints;
		QueryPairsThreadedResources queryPairsThreadedResources;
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
			const AABBSoAViewer& aabbs,
			const ObjectDenseIndex* colliderBodyIndexIn
		);

		// Clears all trees. Call when there are zero colliders so stale tree data
		// isn't served to queries.
		void resetCollisionData();

		void updateTrees(const TreesUpdateParams& params, ScratchPool& scratchPool);

		void refitTrees(BvhTreeTypeFlag flags);

		// Writes overlapping COLLIDER pairs into 'outPairs', which must have a buffer.
		// Cross-tree pairs are ordered as in CROSS_TREE_PAIRS. 'scratchPool' is used for temporaries.
		void findCollisions(
			ScratchPool& scratchPool,
			DynamicScratch<ObjectPair>& outPairs,
			ExecutionPolicy executionPolicy = ExecutionPolicy::Auto
		);

		void getLeafNodeAABBs(BvhTreeTypeFlag flags, std::vector<AABB>& outAABBs) const;

		// Returns COLLIDER indices (in tree type order) whose AABB overlaps the query shape.
		template <typename ShapeQuery>
		void queryCollidersInShape(const ShapeQuery& shape, BvhTreeTypeFlag flags, std::vector<ObjectDenseIndex>& outColliders) const;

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

		void collectMemoryUsage(MemoryUsageTracking& memoryTracking, uint32_t parentNodeIndex) const;
	private:
		void updateTree(BvhTree& tree, TreeUpdate updateType, IndexRange colliderRange, Real adaptiveRebuildRatio, ScratchPool& scratchPool);

		void queryPairs(ScratchPool& scratchPool, DynamicScratch<ObjectPair>& outPairs);
		void queryPairsThreaded(ScratchPool& scratchPool, DynamicScratch<ObjectPair>& outPairs);
	};

	template <typename ShapeQuery>
	inline void BroadPhaseCollisionDetector::queryCollidersInShape(
		const ShapeQuery& shape,
		BvhTreeTypeFlag flags,
		std::vector<ObjectDenseIndex>& outColliders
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