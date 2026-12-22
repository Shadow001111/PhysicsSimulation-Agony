#pragma once
#include "BvhNode.h"
#include "BvhTreeView.h"

#include "PS_AGONY2D/Simd.h"
#include "PS_AGONY2D/ContainerUtilities.h"
#include "PS_AGONY2D/ScratchStorage/ScratchPool.h"
#include "PS_AGONY2D/Objects/SoA/ColliderSoA.h"

#include "Ecstasy/Core/Portability.h"

#include <array>
#include <bit>
#include <cstdint>
#include <vector>

namespace PS_AGONY2D
{
	enum class BvhTreeType : uint8_t
	{
		Dynamic,
		Static,
		Sleeping,
		COUNT
	};

	enum class BvhTreeTypeFlag : uint8_t
	{
		None = 0,
		Dynamic = 1 << size_t(BvhTreeType::Dynamic),
		Static = 1 << size_t(BvhTreeType::Static),
		Sleeping = 1 << size_t(BvhTreeType::Sleeping),
		All = (1 << size_t(BvhTreeType::COUNT)) - 1
	};

	constexpr BvhTreeTypeFlag operator|(BvhTreeTypeFlag a, BvhTreeTypeFlag b) noexcept
	{
		return static_cast<BvhTreeTypeFlag>(static_cast<uint8_t>(a) | static_cast<uint8_t>(b));
	}

	// With 'tree' at the end. Because used for memory collection.
	constexpr const char* treeTypeToString(BvhTreeType type) noexcept
	{
		switch (type)
		{
		case BvhTreeType::Dynamic: return "Dynamic tree";
		case BvhTreeType::Static: return "Static tree";
		case BvhTreeType::Sleeping: return "Sleeping tree";
		default: [[unlikely]] return "Unknown tree";
		}
	}

	// Morton-ordered BVH over a subset of collider AABBs.
	class BvhTree
	{
		struct PackedIndex
		{
			uint32_t key;
			uint32_t colliderIndex;
		};

		struct LeafData
		{
			std::array<Real, BvhNode::KD_LEAF_SIZE> data;
		};

		struct LeafAABBSoA
		{
			CacheLineAlignedVector<LeafData> minX;
			CacheLineAlignedVector<LeafData> minY;
			CacheLineAlignedVector<LeafData> maxX;
			CacheLineAlignedVector<LeafData> maxY;
		};

		std::vector<BvhNode> nodes;
		CacheLineAlignedVector<ObjectDenseIndex> colliderIndices; // Collider indices, sorted by Morton code.
		LeafAABBSoA leafAABBs;

		Real baselinePerimeterSum = 0;
		Real perimeterSum = 0;
	public:
		// Rebuilds the tree over the colliders in 'colliderRange'.
		void build(const AABBSoAViewer& aabbs, IndexRange colliderRange, ScratchPool& scratchPool);

		// Refits to the current AABBs. Membership must match the last build().
		void refit(const AABBSoAViewer& aabbs);

		void clear();

		bool empty() const noexcept { return nodes.empty(); }
		size_t colliderCount() const noexcept { return colliderIndices.size(); }
		size_t nodeCount() const noexcept { return nodes.size(); }
		const BvhNode* nodeData() const noexcept { return nodes.data(); }
		const ObjectDenseIndex* colliderIndexData() const noexcept { return colliderIndices.data(); }

		// Whether the perimeter sum grew past 'ratio' times its value at the last build.
		bool isDegraded(Real ratio) const noexcept { return perimeterSum > baselinePerimeterSum * ratio; }

		BvhTreeView view() const noexcept;

		void getLeafNodeAABBs(std::vector<AABB>& outAABBs) const;

		template <typename ShapeQuery>
		void queryCollidersInShape(const ShapeQuery& shape, std::vector<ObjectDenseIndex>& outColliders) const;

		template <typename ShapeQuery>
		void queryLeafNodeAABBsInShape(const ShapeQuery& shape, std::vector<AABB>& outAABBs) const;

		size_t getMemoryUsage() const;
	private:
		static AABB gatherCentroids(const AABBSoAViewer& aabbs, IndexRange colliderRange, Real* centroidXPtr, Real* centroidYPtr);
		static void transformCentroids(uint32_t count, const AABB& bounds, Real* centroidXPtr, Real* centroidYPtr);
		static void computeMortonCodes(uint32_t count, const Real* centroidXPtr, const Real* centroidYPtr, uint32_t* mortonCodePtr);
		void sortByMortonCodes(IndexRange colliderRange, uint32_t* mortonCodePtr, PackedIndex* packedSource, PackedIndex* packedTarget);
		uint32_t buildNodes(uint32_t count, const uint32_t* mortonCodePtr); // Returns leaf count.
		void fitNodes(const AABBSoAViewer& aabbs, bool isRebuild);
	};

	template <typename ShapeQuery>
	inline void BvhTree::queryCollidersInShape(const ShapeQuery& shape, std::vector<ObjectDenseIndex>& outColliders) const
	{
		if (nodes.empty()) return;

		// Quick escape if root node does not overlap shape.
		if (!shape.overlaps(nodes[0])) return;

		const Real* ECSTASY_RESTRICT leafMinXPtr = reinterpret_cast<const Real*>(leafAABBs.minX.data());
		const Real* ECSTASY_RESTRICT leafMaxXPtr = reinterpret_cast<const Real*>(leafAABBs.maxX.data());
		const Real* ECSTASY_RESTRICT leafMinYPtr = reinterpret_cast<const Real*>(leafAABBs.minY.data());
		const Real* ECSTASY_RESTRICT leafMaxYPtr = reinterpret_cast<const Real*>(leafAABBs.maxY.data());
		const BvhNode* ECSTASY_RESTRICT nodePtr = nodes.data();
		const ObjectDenseIndex* ECSTASY_RESTRICT indicesPtr = colliderIndices.data();

		uint32_t stack[BroadPhaseInternal::MAX_STACK_CAPACITY];
		uint32_t stackSize = 0;

		stack[stackSize++] = 0;

		while (stackSize > 0)
		{
			const uint32_t nodeIdx = stack[--stackSize];
			const BvhNode& node = nodePtr[nodeIdx];

			// Fully contained node: bulk-insert all of its colliders.
			if (shape.contains(node))
			{
				outColliders.insert(outColliders.end(), indicesPtr + node.begin, indicesPtr + node.end);
				continue;
			}

			if (node.leftChildIndex == BvhNode::INVALID_INDEX) // Leaf node.
			{
				const uint32_t count = node.end - node.begin;

				const uint32_t srcIndex = node.leafIndex * BvhNode::KD_LEAF_SIZE;
				const Real* leafMinX = leafMinXPtr + srcIndex;
				const Real* leafMaxX = leafMaxXPtr + srcIndex;
				const Real* leafMinY = leafMinYPtr + srcIndex;
				const Real* leafMaxY = leafMaxYPtr + srcIndex;

				uint32_t mask = 0;
				for (uint32_t j = 0; j < BvhNode::KD_LEAF_SIZE; j += RealV::lanes)
				{
					const RealV minXV = Simd::load(leafMinX + j);
					const RealV maxXV = Simd::load(leafMaxX + j);
					const RealV minYV = Simd::load(leafMinY + j);
					const RealV maxYV = Simd::load(leafMaxY + j);

					const auto overlap = shape.simdOverlap(minXV, maxXV, minYV, maxYV);

					mask |= Simd::movemask(overlap) << j;
				}

				// Mask out padded elements past count.
				mask &= static_cast<uint32_t>((1ULL << count) - 1ULL);

				while (mask)
				{
					const uint32_t lane = std::countr_zero(mask);
					mask &= mask - 1;
					outColliders.push_back(indicesPtr[node.begin + lane]);
				}
			}
			else // Internal node.
			{
				const BvhNode& left = nodePtr[node.leftChildIndex];
				const BvhNode& right = nodePtr[node.leftChildIndex + 1];

				if (shape.overlaps(right))
				{
					stack[stackSize++] = node.leftChildIndex + 1;
				}
				if (shape.overlaps(left))
				{
					stack[stackSize++] = node.leftChildIndex;
				}
			}
		}
	}

	template <typename ShapeQuery>
	inline void BvhTree::queryLeafNodeAABBsInShape(const ShapeQuery& shape, std::vector<AABB>& outAABBs) const
	{
		if (nodes.empty()) return;

		if (!shape.overlaps(nodes[0])) return;

		const BvhNode* ECSTASY_RESTRICT nodePtr = nodes.data();

		uint32_t stack[BroadPhaseInternal::MAX_STACK_CAPACITY];
		uint32_t stackSize = 0;

		stack[stackSize++] = 0;

		while (stackSize > 0)
		{
			const uint32_t nodeIdx = stack[--stackSize];
			const BvhNode& node = nodePtr[nodeIdx];

			if (node.leftChildIndex == BvhNode::INVALID_INDEX) // Leaf node.
			{
				outAABBs.push_back({
					.minX = node.minX,
					.maxX = node.maxX,
					.minY = node.minY,
					.maxY = node.maxY
					});
			}
			else // Internal node.
			{
				const BvhNode& left = nodePtr[node.leftChildIndex];
				const BvhNode& right = nodePtr[node.leftChildIndex + 1];

				if (shape.overlaps(right))
				{
					stack[stackSize++] = node.leftChildIndex + 1;
				}
				if (shape.overlaps(left))
				{
					stack[stackSize++] = node.leftChildIndex;
				}
			}
		}
	}
}