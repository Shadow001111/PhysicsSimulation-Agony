#pragma once
#include "BvhNode.h"
#include "BvhTreeView.h"

#include "Common/Simd.h"
#include "Common/ContainerUtilities.h"
#include "Common/ScratchStorage/ScratchPool.h"
#include "Common/CollisionDetection/Broad/TreeTypes.h"

#include "PS_AGONY3D/Types/AABB.h"
#include "PS_AGONY3D/Objects/SoA/ColliderSoA.h"

#include "Ecstasy/Core/Portability.h"

#include <array>
#include <bit>
#include <cstdint>
#include <vector>

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	// Morton-ordered BVH over a subset of collider AABBs.
	class BvhTree
	{
		using MortonCode = uint32_t;

		// TODO: Make it asymmetric to gain more precision.
		static constexpr size_t BITS_PER_AXIS = (sizeof(MortonCode) * 8) / 3;
		static constexpr size_t AXIS_MAX_VALUE = (1ull << BITS_PER_AXIS) - 1;

		struct LeafData
		{
			std::array<Real, BvhNode::KD_LEAF_SIZE> data;
		};

		struct LeafAABBSoA
		{
			CacheLineAlignedVector<LeafData> minX;
			CacheLineAlignedVector<LeafData> maxX;
			CacheLineAlignedVector<LeafData> minY;
			CacheLineAlignedVector<LeafData> maxY;
			CacheLineAlignedVector<LeafData> minZ;
			CacheLineAlignedVector<LeafData> maxZ;
		};

		std::vector<BvhNode> nodes;
		CacheLineAlignedVector<DenseIndex> colliderIndices; // Collider indices, sorted by Morton code.
		LeafAABBSoA leafAABBs;

		Real baselineSurfaceMetricSum = 0;
		Real surfaceMetricSum = 0;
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
		const DenseIndex* colliderIndexData() const noexcept { return colliderIndices.data(); }

		// Whether the perimeter sum grew past 'ratio' times its value at the last build.
		bool isDegraded(Real ratio) const noexcept { return surfaceMetricSum > baselineSurfaceMetricSum * ratio; }

		BvhTreeView view() const noexcept;

		void getLeafNodeAABBs(std::vector<AABB>& outAABBs) const;

		template <typename ShapeQuery>
		void queryCollidersInShape(const ShapeQuery& shape, std::vector<DenseIndex>& outColliders) const;

		template <typename ShapeQuery>
		void queryLeafNodeAABBsInShape(const ShapeQuery& shape, std::vector<AABB>& outAABBs) const;

		size_t getMemoryUsage() const;
	private:
		static AABB gatherCentroids(
			const AABBSoAViewer& aabbs,
			IndexRange colliderRange,
			Real* centroidXPtr,
			Real* centroidYPtr,
			Real* centroidZPtr
		);

		static void transformCentroids(
			uint32_t count,
			const AABB& bounds,
			Real* centroidXPtr,
			Real* centroidYPtr,
			Real* centroidZPtr
		);

		uint32_t buildNodes(uint32_t count, const MortonCode* mortonCodePtr); // Returns leaf count.
		void fitNodes(const AABBSoAViewer& aabbs, bool isRebuild);
	};

	template <typename ShapeQuery>
	inline void BvhTree::queryCollidersInShape(const ShapeQuery& shape, std::vector<DenseIndex>& outColliders) const
	{
		if (nodes.empty())
		{
			return;
		}

		// Quick escape if root node does not overlap shape.
		if (!shape.overlaps(nodes[0]))
		{
			return;
		}

		const Real* ECSTASY_RESTRICT leafMinXPtr = reinterpret_cast<const Real*>(leafAABBs.minX.data());
		const Real* ECSTASY_RESTRICT leafMaxXPtr = reinterpret_cast<const Real*>(leafAABBs.maxX.data());
		const Real* ECSTASY_RESTRICT leafMinYPtr = reinterpret_cast<const Real*>(leafAABBs.minY.data());
		const Real* ECSTASY_RESTRICT leafMaxYPtr = reinterpret_cast<const Real*>(leafAABBs.maxY.data());
		const Real* ECSTASY_RESTRICT leafMinZPtr = reinterpret_cast<const Real*>(leafAABBs.minZ.data());
		const Real* ECSTASY_RESTRICT leafMaxZPtr = reinterpret_cast<const Real*>(leafAABBs.maxZ.data());
		const BvhNode* ECSTASY_RESTRICT nodePtr = nodes.data();
		const DenseIndex* ECSTASY_RESTRICT indicesPtr = colliderIndices.data();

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
				const Real* leafMinZ = leafMinZPtr + srcIndex;
				const Real* leafMaxZ = leafMaxZPtr + srcIndex;

				uint32_t mask = 0;
				for (uint32_t j = 0; j < BvhNode::KD_LEAF_SIZE; j += RealV::lanes)
				{
					const RealV minXV = Simd::load(leafMinX + j);
					const RealV maxXV = Simd::load(leafMaxX + j);
					const RealV minYV = Simd::load(leafMinY + j);
					const RealV maxYV = Simd::load(leafMaxY + j);
					const RealV minZV = Simd::load(leafMinZ + j);
					const RealV maxZV = Simd::load(leafMaxZ + j);

					const auto overlap = shape.simdOverlap(minXV, maxXV, minYV, maxYV, minZV, maxZV);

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
		if (nodes.empty())
		{
			return;
		}

		if (!shape.overlaps(nodes[0]))
		{
			return;
		}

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
					.maxY = node.maxY,
					.minZ = node.minZ,
					.maxZ = node.maxZ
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
