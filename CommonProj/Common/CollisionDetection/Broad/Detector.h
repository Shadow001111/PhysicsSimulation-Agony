#pragma once
#include "TreeTypes.h"

#include "Common/Types/Dense.h"
#include "Common/Types/FloatingPoint.h"

#include "Common/CollisionDetection/Broad/BvhNodePair.h"

#include <cstdint>
#include <array>
#include <vector>
#include <atomic>

namespace PS_AGONY_COMMON
{
	// How a tree is updated by updateTrees.
	enum class TreeUpdate : uint8_t
	{
		None,
		Refit,
		RefitAdaptive, // Refit, but rebuild once the tree quality degrades.
		Rebuild
	};

	struct TreesUpdateParams
	{
		std::array<TreeUpdate, 3> types{};
		std::array<IndexRange, 3> ranges{};
		Real adaptiveRebuildRatio = Real(1.5);
	};
}

namespace PS_AGONY_COMMON::BroadPhaseInternal::Detector
{
	// Cross-tree query pairs, ordered (first, second).
	constexpr std::array CROSS_TREE_PAIRS{
		TreePair{ BvhTreeType::Dynamic, BvhTreeType::Static },
		TreePair{ BvhTreeType::Dynamic, BvhTreeType::Sleeping }
	};
	constexpr size_t CROSS_PAIR_COUNT = CROSS_TREE_PAIRS.size();

	// Sizes from the previous query, used to pick scratch buffers.
	struct CapacityHints
	{
		size_t selfLeafPairs = 0;
		std::array<size_t, CROSS_PAIR_COUNT> crossLeafPairs{};
		size_t workerLeafPairs = 0;
		size_t workerPairs = 0;
		size_t outputPairs = 0;
	};

	struct QueryPairsThreadedResources
	{
		struct alignas(64) WorkerData
		{
			DynamicScratch<BvhNodePair> leafPairs;
			DynamicScratch<DensePair> pairs;
			size_t peakLeafPairCount = 0;

			std::atomic<bool> isDone{ false };

			WorkerData() = default;

			// Only moved between queries, when it holds no data.
			WorkerData(WorkerData&&) noexcept {}
		};

		// Ordered work list. Concatenating task outputs in this order reproduces
		// the single-threaded pair order exactly, for any worker count.
		enum class TaskKind : uint32_t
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
}