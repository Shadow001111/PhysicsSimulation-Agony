#include "BroadPhaseCollisionDetector.h"
#include "LeafPairTesting.h"

#include "Common/CollisionDetection/Broad/BvhPairTraversal.h"

#include "Common/Threading/BaseBackend.h"
#include "Common/LowLevel/ControlStatus.h"

#include "Common/Profiling/Profiler.h"

#include <algorithm>
#include <array>
#include <bit>
#include <utility>

namespace PS_AGONY3D
{
	namespace BPI = BroadPhaseInternal;
	namespace Traversal = PS_AGONY_COMMON::BroadPhaseInternal::Traversal;
	namespace LeafPairTesting = BroadPhaseInternal::LeafPairTesting;
	namespace Detector = PS_AGONY_COMMON::BroadPhaseInternal::Detector;

	namespace
	{
		constexpr size_t THREADING_NODE_PER_WORKER = 200;
		constexpr size_t CROSS_TASKS_PER_WORKER = 4;
		constexpr size_t TASKS_PER_WORKER = 16; // Per task category; more tasks = better balance.

		template <size_t N, size_t... I>
		std::array<BvhTreeView, N> makeViewsImpl(const std::array<BvhTree, N>& trees, std::index_sequence<I...>)
		{
			return { trees[I].view()... };
		}

		template <size_t N>
		std::array<BvhTreeView, N> makeViews(const std::array<BvhTree, N>& trees)
		{
			return makeViewsImpl(trees, std::make_index_sequence<N>{});
		}

		// Runs leaf tests for one thread and batches the resulting pairs.
		struct LeafTester
		{
			const BvhTreeView& dynamicView;
			const DenseIndex* owner;
			std::array<uint32_t, BvhNode::KD_LEAF_SIZE> masks;
			LeafPairTesting::PairPushBuffer pushBuffer;

			LeafTester(
				const BvhTreeView& dynamicViewIn,
				const DenseIndex* ownerIn,
				DynamicScratch<DensePair>& dest) noexcept :
				dynamicView(dynamicViewIn), owner(ownerIn), pushBuffer(dest)
			{
			}

			void self(uint32_t leaf)
			{
				LeafPairTesting::selfCross(dynamicView.nodes[leaf], dynamicView, owner, masks.data(), pushBuffer);
			}

			void selfPair(const BvhNodePair& pair)
			{
				LeafPairTesting::pairCross<true>(
					dynamicView.nodes[pair.a], dynamicView,
					dynamicView.nodes[pair.b], dynamicView,
					owner, masks.data(), pushBuffer);
			}

			void crossPair(const BvhTreeView& viewA, const BvhTreeView& viewB, const BvhNodePair& pair)
			{
				LeafPairTesting::pairCross<false>(viewA.nodes[pair.a], viewA, viewB.nodes[pair.b], viewB, nullptr, masks.data(), pushBuffer);
			}

			void flush()
			{
				if (pushBuffer.size > 0)
				{
					pushBuffer.flush();
				}
			}
		};
	}

	void BroadPhaseCollisionDetector::setDataViewers(const AABBSoAViewer& colliderAABBs, const DenseIndex* colliderBodyIndex)
	{
		this->collidersAABB = colliderAABBs;
		this->colliderBodyIndex = colliderBodyIndex;
	}

	void BroadPhaseCollisionDetector::resetCollisionData()
	{
		for (auto& tree : trees)
		{
			tree.clear();
		}
	}

	void BroadPhaseCollisionDetector::updateTrees(const TreesUpdateParams& params, ScratchPool& scratchPool)
	{
		PROFILE_SCOPE_N("Update broad-phase trees");

		for (size_t i = 0; i < params.ranges.size(); i++)
		{
			updateTree(trees[i], params.types[i], params.ranges[i], params.adaptiveRebuildRatio, scratchPool);
		}
	}

	void BroadPhaseCollisionDetector::refitTrees(BvhTreeTypeFlag flags)
	{
		uint32_t mask = static_cast<uint32_t>(flags);
		while (mask)
		{
			const uint32_t treeIndex = std::countr_zero(mask);
			mask &= mask - 1;
			trees[treeIndex].refit(collidersAABB);
		}
	}

	void BroadPhaseCollisionDetector::findCollisions(
		ScratchPool& scratchPool,
		DynamicScratch<DensePair>& outPairs
	)
	{
		PROFILE_SCOPE_N("Find broad-phase collisions");

		outPairs.clear();

		constexpr size_t dynamicIndex = size_t(BvhTreeType::Dynamic);
		if (trees[dynamicIndex].empty())
		{
			return;
		}

		outPairs.reserve(trees[dynamicIndex].colliderCount());

		size_t nodeTotal = 0;
		for (const auto& tree : trees)
		{
			nodeTotal += tree.nodeCount();
		}

		size_t workerCount = 0;
		{
			auto& threadingBackend = Threading::getThreadingBackend();

			const size_t availableThreadCount = threadingBackend.getThreadCount() + 1; // Include main thread.
			const size_t neededWorkerCount = nodeTotal / THREADING_NODE_PER_WORKER;

			workerCount = std::min<size_t>({ availableThreadCount, neededWorkerCount, executionPolicy.maxWorkerCount });
		}

		if (workerCount > 1)
		{
			queryPairsThreaded(scratchPool, workerCount, outPairs);
		}
		else
		{
			queryPairs(scratchPool, outPairs);
		}

		capacityHints.outputPairs = std::max(outPairs.size(), trees[dynamicIndex].colliderCount());
	}

	void BroadPhaseCollisionDetector::getLeafNodeAABBs(BvhTreeTypeFlag flags, std::vector<AABB>& outAABBs) const
	{
		uint32_t mask = static_cast<uint32_t>(flags);
		while (mask)
		{
			const uint32_t treeIndex = std::countr_zero(mask);
			mask &= mask - 1;
			trees[treeIndex].getLeafNodeAABBs(outAABBs);
		}
	}

	void BroadPhaseCollisionDetector::collectMemoryUsage(MemoryUsageTracking& memoryTracking, uint32_t parentNodeIndex) const
	{
		const uint32_t root = memoryTracking.createNode("Broad phase", 0, parentNodeIndex);

		const uint32_t treesNode = memoryTracking.createNode("Trees", 0, root);
		for (size_t i = 0; i < trees.size(); i++)
		{
			memoryTracking.createNode(treeTypeToString(BvhTreeType(i)), trees[i].getMemoryUsage(), treesNode);
		}

		size_t bytes = 0;
		bytes += getVectorMemoryUsage(queryPairsThreadedResources.workerData);
		bytes += getVectorMemoryUsage(queryPairsThreadedResources.tasks);
		bytes += getVectorMemoryUsage(queryPairsThreadedResources.taskOutputs);

		memoryTracking.createNode("Threaded queries", bytes, root);
	}

	void BroadPhaseCollisionDetector::updateTree(BvhTree& tree, TreeUpdate updateType, IndexRange colliderRange, Real adaptiveRebuildRatio, ScratchPool& scratchPool)
	{
		if (updateType == TreeUpdate::None)
		{
			return;
		}

		const bool rebuild =
			updateType == TreeUpdate::Rebuild ||
			tree.colliderCount() != colliderRange.size() ||
			(updateType == TreeUpdate::RefitAdaptive && tree.isDegraded(adaptiveRebuildRatio));

		if (rebuild)
		{
			tree.build(collidersAABB, colliderRange, scratchPool);
		}
		else
		{
			tree.refit(collidersAABB);
		}
	}

	void BroadPhaseCollisionDetector::queryPairs(ScratchPool& scratchPool, DynamicScratch<DensePair>& outPairs)
	{
		PROFILE_SCOPE_N("Query pairs");

		const auto views = makeViews(trees);
		const BvhTreeView& dynamicView = views[size_t(BvhTreeType::Dynamic)];

		const size_t nodeCount = trees[size_t(BvhTreeType::Dynamic)].nodeCount();
		const size_t internalCount = nodeCount / 2;
		const size_t leafCount = nodeCount - internalCount;

		auto selfNodePairs = scratchPool.acquireDynamic<BvhNodePair>(internalCount);
		auto selfLeafPairs = scratchPool.acquireDynamic<BvhNodePair>(std::max(internalCount, capacityHints.selfLeafPairs));
		auto selfLeaves = scratchPool.acquireDynamic<uint32_t>(leafCount);

		std::array<DynamicScratch<BvhNodePair>, Detector::CROSS_PAIR_COUNT> crossLeafPairs;
		for (size_t crossIndex = 0; crossIndex < Detector::CROSS_PAIR_COUNT; crossIndex++)
		{
			crossLeafPairs[crossIndex] = scratchPool.acquireDynamic<BvhNodePair>(capacityHints.crossLeafPairs[crossIndex]);
		}

		{
			PROFILE_SCOPE_N("Traverse");

			Traversal::traverseRootForInitialPairs<BvhNode, BPI::MAX_STACK_CAPACITY>(dynamicView.nodes, selfNodePairs, selfLeafPairs, selfLeaves);
			for (size_t i = selfNodePairs.size(); i-- > 0; )
			{
				Traversal::traverseNodePairStack<BvhNode, BPI::MAX_STACK_CAPACITY>(dynamicView.nodes, dynamicView.nodes, selfNodePairs[i], selfLeafPairs);
			}

			for (size_t crossIndex = 0; crossIndex < Detector::CROSS_PAIR_COUNT; crossIndex++)
			{
				const size_t indexA = size_t(Detector::CROSS_TREE_PAIRS[crossIndex].first);
				const size_t indexB = size_t(Detector::CROSS_TREE_PAIRS[crossIndex].second);
				if (trees[indexA].empty() || trees[indexB].empty() || !views[indexA].nodes[0].overlaps(views[indexB].nodes[0]))
				{
					continue;
				}

				Traversal::traverseNodePairStack<BvhNode, BPI::MAX_STACK_CAPACITY>(views[indexA].nodes, views[indexB].nodes, { 0, 0 }, crossLeafPairs[crossIndex]);
			}
		}

		{
			PROFILE_SCOPE_N("Test collisions in leaves");

			LeafTester tester(dynamicView, colliderBodyIndex, outPairs);

			for (const uint32_t leaf : selfLeaves)
			{
				tester.self(leaf);
			}
			for (const BvhNodePair& pair : selfLeafPairs)
			{
				tester.selfPair(pair);
			}
			for (size_t crossIndex = 0; crossIndex < Detector::CROSS_PAIR_COUNT; crossIndex++)
			{
				const auto& viewA = views[size_t(Detector::CROSS_TREE_PAIRS[crossIndex].first)];
				const auto& viewB = views[size_t(Detector::CROSS_TREE_PAIRS[crossIndex].second)];
				for (const BvhNodePair& pair : crossLeafPairs[crossIndex])
				{
					tester.crossPair(viewA, viewB, pair);
				}
			}

			tester.flush();
		}

		capacityHints.selfLeafPairs = selfLeafPairs.size();
		for (size_t crossIndex = 0; crossIndex < Detector::CROSS_PAIR_COUNT; crossIndex++)
		{
			capacityHints.crossLeafPairs[crossIndex] = crossLeafPairs[crossIndex].size();
			crossLeafPairs[crossIndex].release();
		}
	}

	void BroadPhaseCollisionDetector::queryPairsThreaded(ScratchPool& scratchPool, size_t workerCount, DynamicScratch<DensePair>& outPairs)
	{
		PROFILE_SCOPE_N("Query pairs (Threaded)");

		const size_t participants = workerCount; // Pool workers + main thread.

		using TaskKind = Detector::QueryPairsThreadedResources::TaskKind;
		auto& resources = queryPairsThreadedResources;

		const auto views = makeViews(trees);
		const BvhTreeView& dynamicView = views[size_t(BvhTreeType::Dynamic)];

		const size_t nodeCount = trees[size_t(BvhTreeType::Dynamic)].nodeCount();
		const size_t internalCount = nodeCount / 2;
		const size_t leafCount = nodeCount - internalCount;

		auto selfNodePairs = scratchPool.acquireDynamic<BvhNodePair>(internalCount);
		auto selfLeafPairs = scratchPool.acquireDynamic<BvhNodePair>(internalCount);
		auto selfLeaves = scratchPool.acquireDynamic<uint32_t>(leafCount);
		std::array<DynamicScratch<BvhNodePair>, Detector::CROSS_PAIR_COUNT> crossNodePairs;

		// Initial frontiers (same as single-threaded, so ordering is shared).
		{
			PROFILE_SCOPE_N("Initial traverse");

			Traversal::traverseRootForInitialPairs<BvhNode, BPI::MAX_STACK_CAPACITY>(dynamicView.nodes, selfNodePairs, selfLeafPairs, selfLeaves);

			const size_t minCrossTasks = participants * CROSS_TASKS_PER_WORKER;
			for (size_t crossIndex = 0; crossIndex < Detector::CROSS_PAIR_COUNT; crossIndex++)
			{
				crossNodePairs[crossIndex] = scratchPool.acquireDynamic<BvhNodePair>(2 * minCrossTasks);

				const size_t indexA = size_t(Detector::CROSS_TREE_PAIRS[crossIndex].first);
				const size_t indexB = size_t(Detector::CROSS_TREE_PAIRS[crossIndex].second);
				if (trees[indexA].empty() || trees[indexB].empty())
				{
					continue;
				}

				auto expandScratch = scratchPool.acquireDynamic<BvhNodePair>(2 * minCrossTasks);
				Traversal::expandCrossRootPairsOrdered(
					views[indexA].nodes, views[indexB].nodes, minCrossTasks,
					crossNodePairs[crossIndex], expandScratch);
				expandScratch.release();
			}
		}

		// Ordered task list: selfLeaves, selfLeafPairs, selfNodePairs (reverse), cross.
		resources.tasks.clear();
		auto addRanges = [&](TaskKind kind, uint32_t pair, size_t count, bool reverse)
			{
				if (count == 0)
				{
					return;
				}
				const size_t divisor = participants * TASKS_PER_WORKER;
				const size_t chunk = std::max<size_t>(1, (count + divisor - 1) / divisor);
				const size_t first = resources.tasks.size();
				for (size_t begin = 0; begin < count; begin += chunk)
				{
					resources.tasks.push_back({ kind, pair, static_cast<uint32_t>(begin), static_cast<uint32_t>(std::min(begin + chunk, count)) });
				}
				if (reverse)
				{
					std::reverse(resources.tasks.begin() + first, resources.tasks.end());
				}
			};

		addRanges(TaskKind::SelfLeaves, 0, selfLeaves.size(), false);
		addRanges(TaskKind::SelfLeafPairs, 0, selfLeafPairs.size(), false);
		addRanges(TaskKind::SelfNodes, 0, selfNodePairs.size(), true);
		for (uint32_t crossIndex = 0; crossIndex < Detector::CROSS_PAIR_COUNT; crossIndex++)
		{
			addRanges(TaskKind::CrossNodes, crossIndex, crossNodePairs[crossIndex].size(), false);
		}

		const uint32_t taskCount = static_cast<uint32_t>(resources.tasks.size()); // Never zero: the dynamic tree has leaves.

		resources.taskOutputs.resize(taskCount);

		// Main thread always works too (slot 0), so the pool needs at most taskCount - 1 workers.
		const size_t launchCount = std::min<size_t>(workerCount, taskCount);
		if (resources.workerData.size() < launchCount)
		{
			resources.workerData.resize(launchCount);
		}

		alignas(64) std::atomic<uint32_t> globalWorkerIndex{ 1 }; // Slot 0 is reserved for main.
		alignas(64) std::atomic<uint32_t> nextTask{ 0 };

		auto runWorker = [&](uint32_t workerIndex)
			{
				PROFILE_SCOPE_N("Query pairs worker thread");

				auto& worker = resources.workerData[workerIndex];

				LeafTester tester(dynamicView, colliderBodyIndex, worker.pairs);

				for (;;)
				{
					const uint32_t taskIndex = nextTask.fetch_add(1, std::memory_order_relaxed);
					if (taskIndex >= taskCount)
					{
						break;
					}

					const auto& task = resources.tasks[taskIndex];
					const uint32_t outBegin = static_cast<uint32_t>(worker.pairs.size());

					switch (task.kind)
					{
					case TaskKind::SelfLeaves:
						for (uint32_t i = task.begin; i < task.end; i++)
						{
							tester.self(selfLeaves[i]);
						}
						break;

					case TaskKind::SelfLeafPairs:
						for (uint32_t i = task.begin; i < task.end; i++)
						{
							tester.selfPair(selfLeafPairs[i]);
						}
						break;

					case TaskKind::SelfNodes:
						// Descending: matches the single-threaded order.
						for (uint32_t i = task.end; i-- > task.begin; )
						{
							worker.leafPairs.clear();
							Traversal::traverseNodePairStack<BvhNode, BPI::MAX_STACK_CAPACITY>(dynamicView.nodes, dynamicView.nodes, selfNodePairs[i], worker.leafPairs);
							worker.peakLeafPairCount = std::max(worker.peakLeafPairCount, worker.leafPairs.size());
							for (const BvhNodePair& pair : worker.leafPairs)
							{
								tester.selfPair(pair);
							}
						}
						break;

					case TaskKind::CrossNodes:
					{
						const auto& viewA = views[size_t(Detector::CROSS_TREE_PAIRS[task.pair].first)];
						const auto& viewB = views[size_t(Detector::CROSS_TREE_PAIRS[task.pair].second)];
						const auto& nodePairs = crossNodePairs[task.pair];
						for (uint32_t i = task.begin; i < task.end; i++)
						{
							worker.leafPairs.clear();
							Traversal::traverseNodePairStack<BvhNode, BPI::MAX_STACK_CAPACITY>(viewA.nodes, viewB.nodes, nodePairs[i], worker.leafPairs);
							worker.peakLeafPairCount = std::max(worker.peakLeafPairCount, worker.leafPairs.size());
							for (const BvhNodePair& pair : worker.leafPairs)
							{
								tester.crossPair(viewA, viewB, pair);
							}
						}
						break;
					}
					}

					tester.flush(); // Task output must be contiguous and complete.
					resources.taskOutputs[taskIndex] = { workerIndex, outBegin, static_cast<uint32_t>(worker.pairs.size()) };
				}
			};

		auto poolFunc = [&]()
			{
				const uint32_t workerIndex = globalWorkerIndex.fetch_add(1, std::memory_order_relaxed);
				runWorker(workerIndex);

				auto& worker = resources.workerData[workerIndex];
				worker.isDone.store(true, std::memory_order_release);
				worker.isDone.notify_one();
			};

		auto& threadingBackend = Threading::getThreadingBackend();

		{
			PROFILE_SCOPE_N("Launch workers");

			for (size_t i = 0; i < launchCount; i++) // Includes main slot 0.
			{
				auto& worker = resources.workerData[i];
				worker.leafPairs = scratchPool.acquireDynamic<BvhNodePair>(capacityHints.workerLeafPairs);
				worker.pairs = scratchPool.acquireDynamic<DensePair>(capacityHints.workerPairs);
				worker.peakLeafPairCount = 0;
				worker.isDone = false;
			}

			if (launchCount > 1)
			{
				threadingBackend.launchPrivate(
					launchCount - 1,
					[](void* context, size_t)
					{
						const ControlStatus::RAII controlStatus{ ControlStatus::LIBRARY_STATE };
						(*static_cast<decltype(poolFunc)*>(context))();
					},
					&poolFunc,
					Threading::WorkerRange{ 0u, uint32_t(launchCount) - 1 }
				);
			}
		}

		runWorker(0); // Main thread participates.

		// Wait for pool workers only (slots 1..launchCount), then concatenate in canonical task order.
		{
			PROFILE_SCOPE_N("Wait for workers to finish and combine data");

			for (size_t i = 1; i < launchCount; i++)
			{
				resources.workerData[i].isDone.wait(false, std::memory_order_acquire);
			}
		}
		{
			PROFILE_SCOPE_N("Combine");

			size_t total = 0;
			for (const auto& output : resources.taskOutputs)
			{
				total += output.end - output.begin;
			}
			outPairs.reserve(total);

			for (const auto& output : resources.taskOutputs)
			{
				if (output.end == output.begin)
				{
					continue;
				}
				const auto& source = resources.workerData[output.worker].pairs;
				outPairs.insert(outPairs.end(), source.begin() + output.begin, source.begin() + output.end);
			}
		}

		capacityHints.workerLeafPairs = 0;
		capacityHints.workerPairs = 0;
		for (size_t i = 0; i < launchCount; i++)
		{
			auto& worker = resources.workerData[i];
			capacityHints.workerLeafPairs = std::max(capacityHints.workerLeafPairs, worker.peakLeafPairCount);
			capacityHints.workerPairs = std::max(capacityHints.workerPairs, worker.pairs.size());

			worker.leafPairs.release();
			worker.pairs.release();
			worker.leafPairs = {};
			worker.pairs = {};
		}
	}
}