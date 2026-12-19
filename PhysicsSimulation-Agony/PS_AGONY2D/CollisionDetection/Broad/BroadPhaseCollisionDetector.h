#pragma once
#include "BvhNode.h"
#include "BvhTree.h"
#include "QueryShapes.h"
#include "Math.h"

#include "PS_AGONY2D/MemoryUsageTracking.h"
#include "PS_AGONY2D/Types/ExecutionPolicy.h"

#include <atomic>
#include <cstdint>
#include <span>
#include <vector>
#include <array>

namespace PS_AGONY2D
{
	using BvhNode = BroadPhaseInternal::BvhNode;
	using BvhNodePair = BroadPhaseInternal::BvhNodePair;

	// How the static tree is updated by buildTrees.
	enum class TreeUpdate : uint8_t
	{
		None,
		Refit,
		RefitAdaptive, // Refit, but rebuild once the tree quality degrades.
		Rebuild
	};

	// Cross-tree query pairs, ordered (first, second). Add a line here to enable another pair.
	struct TreePair { BroadPhaseInternal::BvhTreeType first, second; };
	inline constexpr std::array CROSS_TREE_PAIRS{
		TreePair{ BroadPhaseInternal::BvhTreeType::Dynamic, BroadPhaseInternal::BvhTreeType::Static },
		TreePair{ BroadPhaseInternal::BvhTreeType::Dynamic, BroadPhaseInternal::BvhTreeType::Sleeping }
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
	// Dynamic and static colliders live in separate trees. Static-static pairs are
	// never tested.
	class BroadPhaseCollisionDetector
	{
		struct QueryResources
		{
			CacheLineAlignedVector<BvhNodePair> selfNodePairs;
			CacheLineAlignedVector<BvhNodePair> selfLeafPairs;
			CacheLineAlignedVector<uint32_t> selfLeaves;
			std::array<CacheLineAlignedVector<BvhNodePair>, CROSS_PAIR_COUNT> crossNodePairs;
			std::array<CacheLineAlignedVector<BvhNodePair>, CROSS_PAIR_COUNT> crossLeafPairs;
		};

		struct QueryPairsThreadedResources
		{
			struct alignas(64) WorkerData
			{
				CacheLineAlignedVector<BvhNodePair> nodePairsToTraverse;
				CacheLineAlignedVector<BvhNodePair> selfLeafPairs;
				CacheLineAlignedVector<BvhNodePair> crossLeafPairs;
				CacheLineAlignedVector<ObjectPair> collisionData;

				std::atomic<bool> isDone{ false };

				WorkerData() = default;
				~WorkerData() = default;
				WorkerData(const WorkerData&) = delete;
				WorkerData& operator=(const WorkerData&) = delete;

				WorkerData(WorkerData&& other) noexcept
				{
					nodePairsToTraverse = std::move(other.nodePairsToTraverse);
					selfLeafPairs = std::move(other.selfLeafPairs);
					crossLeafPairs = std::move(other.crossLeafPairs);
					collisionData = std::move(other.collisionData);
				}
				WorkerData& operator=(WorkerData&& other) noexcept
				{
					if (this != &other)
					{
						nodePairsToTraverse = std::move(other.nodePairsToTraverse);
						selfLeafPairs = std::move(other.selfLeafPairs);
						crossLeafPairs = std::move(other.crossLeafPairs);
						collisionData = std::move(other.collisionData);
					}
					return *this;
				}
			};

			// Ordered work list. Concatenating task outputs in this order reproduces
			// the single-threaded pair order exactly, for any worker count.
			enum class TaskKind : uint8_t
			{
				SelfLeaves,    // Range of queryResources.selfLeaves, ascending.
				SelfLeafPairs, // Range of queryResources.selfLeafPairs, ascending.
				SelfNodes,     // Range of queryResources.selfNodePairs, processed DESCENDING (stack order).
				CrossNodes     // Range of queryResources.crossNodePairs[pair], ascending (already DFS-ordered).
			};

			struct Task
			{
				TaskKind kind;
				uint32_t pair, begin, end; // 'pair' indexes CROSS_TREE_PAIRS (CrossNodes only).
			};

			// Where a task's pairs live: workerData[worker].collisionData[begin, end).
			struct TaskOutput
			{
				uint32_t worker, begin, end;
			};

			std::vector<WorkerData> workerData;
			std::vector<Task> tasks;
			std::vector<TaskOutput> taskOutputs;
			std::array<CacheLineAlignedVector<BvhNodePair>, CROSS_PAIR_COUNT> crossScratch;
		};

		AABBSoAViewer collidersAABB;
		const ObjectDenseIndex* colliderBodyIndex = nullptr; // Collider -> owning body; rejects same-body pairs.

		std::array<BroadPhaseInternal::BvhTree, 3> trees;

		QueryResources queryResources;
		QueryPairsThreadedResources queryPairsThreadedResources;

		CacheLineAlignedVector<ObjectPair> collisionData; // Pairs of COLLIDER indices.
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

		// Clears both trees and cached pairs. Call when there are zero colliders so stale
		// tree data isn't served to queries.
		void resetCollisionData();

		void updateTrees(const TreesUpdateParams& params);

		void refitTrees(BroadPhaseInternal::BvhTreeTypeFlag flags);

		// Finds overlapping collider pairs: dynamic-dynamic and dynamic-static. Dynamic-static
		// pairs are ordered (dynamic, static). Returns empty if there are no dynamic colliders.
		std::span<const ObjectPair> findCollisions(ExecutionPolicy executionPolicy = ExecutionPolicy::Auto);

		void getLeafNodeAABBs(BroadPhaseInternal::BvhTreeTypeFlag flags, std::vector<AABB>& outAABBs) const;

		// Returns COLLIDER indices (dynamic first, then static) whose AABB overlaps the query shape.
		template <typename ShapeQuery>
		void queryCollidersInShape(const ShapeQuery& shape, BroadPhaseInternal::BvhTreeTypeFlag flags, std::vector<ObjectDenseIndex>& outColliders) const;

		// Returns the AABBs of leaf nodes (of both trees) overlapping the query shape.
		template <typename ShapeQuery>
		void queryLeafNodeAABBsInShape(const ShapeQuery& shape, BroadPhaseInternal::BvhTreeTypeFlag flags, std::vector<AABB>& outAABBs) const;

		// Returns nullptr if type is invalid.
		const BroadPhaseInternal::BvhTree* getTree(BroadPhaseInternal::BvhTreeType type) const noexcept
		{
			if (size_t(type) < size_t(BroadPhaseInternal::BvhTreeType::COUNT)) [[likely]]
			{
				return &trees[size_t(type)];
			}
			return nullptr;
		}

		void collectMemoryUsage(MemoryUsageTracking& memoryTracking, uint32_t parentNodeIndex) const;
	private:
		void updateTree(BroadPhaseInternal::BvhTree& tree, TreeUpdate updateType, IndexRange colliderRange, Real adaptiveRebuildRatio);

		void queryPairs();
		void queryPairsThreaded();
	};

	template <typename ShapeQuery>
	inline void BroadPhaseCollisionDetector::queryCollidersInShape(
		const ShapeQuery& shape,
		BroadPhaseInternal::BvhTreeTypeFlag flags,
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
		BroadPhaseInternal::BvhTreeTypeFlag flags,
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