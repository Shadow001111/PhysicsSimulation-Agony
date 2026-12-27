#pragma once
#include "BvhNodePair.h"

#include "Common/ScratchStorage/DynamicScratch.h"

#include "Ecstasy/Core/Portability.h"

#include <algorithm>
#include <cstdint>

namespace PS_AGONY_COMMON::BroadPhaseInternal::Traversal
{
	// Self-tree only. Walks down from the root to build the initial frontier:
	// leaves for self-cross testing, leaf/leaf pairs for AxB testing, and
	// node/node pairs that still need splitting (independent sub-traversals).
	template<typename BvhNode, size_t MAX_STACK_CAPACITY>
	inline void traverseRootForInitialPairs(
		const BvhNode* ECSTASY_RESTRICT nodesPtr,
		DynamicScratch<BvhNodePair>& outNodePairsToTraverse,
		DynamicScratch<BvhNodePair>& outLeafPairsToTestCollisions,
		DynamicScratch<uint32_t>& outLeavesToTestCollisions)
	{
		if (nodesPtr[0].leftChildIndex == BvhNode::INVALID_INDEX) [[unlikely]] // Root is leaf.
		{
			outLeavesToTestCollisions.push_back(0);
			return;
		}

		uint32_t stack[MAX_STACK_CAPACITY];
		uint32_t stackSize = 0;
		stack[stackSize++] = 0; // Root index.

		while (stackSize > 0)
		{
			const uint32_t nodeIndex = stack[--stackSize];
			const BvhNode& node = nodesPtr[nodeIndex];

			const uint32_t leftIndex = node.leftChildIndex;
			const uint32_t rightIndex = leftIndex + 1;

			const BvhNode& leftNode = nodesPtr[leftIndex];
			const BvhNode& rightNode = nodesPtr[rightIndex];

			const bool isLeftLeaf = leftNode.leftChildIndex == BvhNode::INVALID_INDEX;
			const bool isRightLeaf = rightNode.leftChildIndex == BvhNode::INVALID_INDEX;

			if (isRightLeaf)
			{
				outLeavesToTestCollisions.push_back(rightIndex);
			}
			else
			{
				stack[stackSize++] = rightIndex;
			}
			if (isLeftLeaf)
			{
				outLeavesToTestCollisions.push_back(leftIndex);
			}
			else
			{
				stack[stackSize++] = leftIndex;
			}

			// Prune non-overlapping siblings.
			if (leftNode.overlaps(rightNode))
			{
				if (isLeftLeaf && isRightLeaf)
				{
					outLeafPairsToTestCollisions.emplace_back(leftIndex, rightIndex);
				}
				else
				{
					outNodePairsToTraverse.emplace_back(leftIndex, rightIndex);
				}
			}
		}
	}

	// Splits the larger node of 'pair' (a in nodesA, b in nodesB) and appends the
	// overlapping child pairs to 'out'. The pair must not be leaf/leaf.
	template<typename BvhNode>
	inline void splitLargerNode(
		const BvhNode* nodesA,
		const BvhNode* nodesB,
		const BvhNodePair pair,
		DynamicScratch<BvhNodePair>& out)
	{
		const BvhNode& nodeA = nodesA[pair.a];
		const BvhNode& nodeB = nodesB[pair.b];

		const bool isLeafA = nodeA.leftChildIndex == BvhNode::INVALID_INDEX;
		const bool isLeafB = nodeB.leftChildIndex == BvhNode::INVALID_INDEX;

		const Real metricA = nodeA.surfaceMetric();
		const Real metricB = nodeB.surfaceMetric();

		const bool splitB = isLeafA || (!isLeafB && (metricB > metricA));
		if (splitB)
		{
			const uint32_t leftChildB = nodeB.leftChildIndex;
			const uint32_t rightChildB = leftChildB + 1;

			if (nodeA.overlaps(nodesB[leftChildB]))
			{
				out.push_back({ pair.a, leftChildB });
			}
			if (nodeA.overlaps(nodesB[rightChildB]))
			{
				out.push_back({ pair.a, rightChildB });
			}
		}
		else
		{
			const uint32_t leftChildA = nodeA.leftChildIndex;
			const uint32_t rightChildA = leftChildA + 1;

			if (nodeB.overlaps(nodesA[leftChildA]))
			{
				out.push_back({ leftChildA, pair.b });
			}
			if (nodeB.overlaps(nodesA[rightChildA]))
			{
				out.push_back({ rightChildA, pair.b });
			}
		}
	}

	// Drains 'rootPair' down to leaf/leaf pairs (appended to 'outLeafPairs').
	// Pairs are (node in nodesA, node in nodesB); pass the same array twice for self-tree traversal.
	template<typename BvhNode, size_t MAX_STACK_CAPACITY>
	inline void traverseNodePairStack(
		const BvhNode* nodesA,
		const BvhNode* nodesB,
		const BvhNodePair rootPair,
		DynamicScratch<BvhNodePair>& outLeafPairs)
	{
		BvhNodePair stack[MAX_STACK_CAPACITY];
		uint32_t stackSize = 0;
		stack[stackSize++] = rootPair;

		// Leaf/leaf child pairs that would be popped next are written straight to the output.
		auto emitChildren = [&](
			const BvhNodePair left, const BvhNodePair right,
			const bool overlapLeft, const bool overlapRight,
			const bool isLeafLeafLeft, const bool isLeafLeafRight)
			{
				if (overlapRight)
				{
					if (isLeafLeafRight)
					{
						outLeafPairs.push_back(right);
					}
					else
					{
						if (overlapLeft) // Must wait for right's subtree.
						{
							stack[stackSize++] = left;
						}
						stack[stackSize++] = right;
						return;
					}
				}
				if (overlapLeft)
				{
					if (isLeafLeafLeft)
					{
						outLeafPairs.push_back(left);
					}
					else
					{
						stack[stackSize++] = left;
					}
				}
			};

		while (stackSize > 0)
		{
			const BvhNodePair nodePair = stack[--stackSize];

			const BvhNode& nodeA = nodesA[nodePair.a];
			const BvhNode& nodeB = nodesB[nodePair.b];

			const bool isLeafA = nodeA.leftChildIndex == BvhNode::INVALID_INDEX;
			const bool isLeafB = nodeB.leftChildIndex == BvhNode::INVALID_INDEX;
			if (isLeafA && isLeafB)
			{
				outLeafPairs.push_back(nodePair);
				continue;
			}

			const Real metricA = nodeA.surfaceMetric();
			const Real metricB = nodeB.surfaceMetric();

			const bool splitB = isLeafA || (!isLeafB && (metricB > metricA));
			if (splitB)
			{
				const uint32_t leftIndex = nodeB.leftChildIndex;
				const uint32_t rightIndex = leftIndex + 1;
				const BvhNode& leftNode = nodesB[leftIndex];
				const BvhNode& rightNode = nodesB[rightIndex];

				emitChildren(
					{ nodePair.a, leftIndex }, { nodePair.a, rightIndex },
					nodeA.overlaps(leftNode), nodeA.overlaps(rightNode),
					isLeafA && leftNode.leftChildIndex == BvhNode::INVALID_INDEX,
					isLeafA && rightNode.leftChildIndex == BvhNode::INVALID_INDEX);
			}
			else
			{
				const uint32_t leftIndex = nodeA.leftChildIndex;
				const uint32_t rightIndex = leftIndex + 1;
				const BvhNode& leftNode = nodesA[leftIndex];
				const BvhNode& rightNode = nodesA[rightIndex];

				emitChildren(
					{ leftIndex, nodePair.b }, { rightIndex, nodePair.b },
					nodeB.overlaps(leftNode), nodeB.overlaps(rightNode),
					isLeafB && leftNode.leftChildIndex == BvhNode::INVALID_INDEX,
					isLeafB && rightNode.leftChildIndex == BvhNode::INVALID_INDEX);
			}
		}
	}

	// Cross-tree only. Expands (rootA, rootB) level by level until at least 'minTasks'
	// pairs are pending (or none can be split further), PRESERVING the single-threaded
	// DFS output order: 'outPairs' is ordered exactly as traverseNodePairStack would
	// visit them (right child before left). Leaf/leaf pairs stay in the list as ordered
	// entries; draining each entry in sequence reproduces the single-threaded leaf-pair order.
	// 'outPairs' must be empty on entry; 'scratch' is temporary storage.
	// Both end up holding fewer than 2 * minTasks pairs.
	template<typename BvhNode>
	inline void expandCrossRootPairsOrdered(
		const BvhNode* nodesA,
		const BvhNode* nodesB,
		size_t minTasks,
		DynamicScratch<BvhNodePair>& outPairs,
		DynamicScratch<BvhNodePair>& scratch)
	{
		if (!nodesA[0].overlaps(nodesB[0]))
		{
			return;
		}

		outPairs.push_back({ 0, 0 });

		while (outPairs.size() < minTasks)
		{
			scratch.clear();
			bool split = false;
			for (const BvhNodePair pair : outPairs)
			{
				const bool isLeafA = nodesA[pair.a].leftChildIndex == BvhNode::INVALID_INDEX;
				const bool isLeafB = nodesB[pair.b].leftChildIndex == BvhNode::INVALID_INDEX;
				if (isLeafA && isLeafB)
				{
					scratch.push_back(pair);
					continue;
				}

				const size_t before = scratch.size();
				splitLargerNode(nodesA, nodesB, pair, scratch); // Appends [left, right] (stack order).
				std::reverse(scratch.begin() + before, scratch.end()); // Output order: [right, left].
				split = true;
			}
			outPairs.swapContents(scratch);
			if (!split)
			{
				break;
			}
		}
	}
}
