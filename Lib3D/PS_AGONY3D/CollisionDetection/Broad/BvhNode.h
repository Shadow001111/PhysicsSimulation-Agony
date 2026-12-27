#pragma once
#include "Common/Simd.h"
#include "Common/Math.h"
#include "Common/Types/FloatingPoint.h"

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	// Note: Splitting on cold and hot didn't help.
	struct BvhNode
	{
		// (We can change mask type to uint64_t to allow max KD_LEAF_SIZE to be 64, but increasing KD_LEAF_SIZE leads to perfomance decrease in narrow phase.)
		static constexpr uint32_t KD_LEAF_SIZE = 16;
		static_assert((KD_LEAF_SIZE % SimdReg<Real>::lanes) == 0, "KD_LEAF_SIZE must be multiple of Simd<Real>::lanes.");
		static_assert(KD_LEAF_SIZE <= 32, "Max KD_LEAF_SIZE is 32. Larger size will fuck up bitwise mask.");

		static constexpr uint32_t INVALID_INDEX = -1;

		// AABB data must stay first.
		Real minX, maxX, minY, maxY, minZ, maxZ; // Merged AABB of all colliders in this subtree.
		uint32_t leftChildIndex = INVALID_INDEX; // INVALID_INDEX for leaves.
		uint32_t begin, end; // Range in kdIndices: [start, end).
		uint32_t leafIndex; // If node is a leaf, it's its index.

		BvhNode() :
			begin(0), end(0)
		{}

		BvhNode(uint32_t begin, uint32_t end) :
			begin(begin), end(end)
		{}

		inline bool overlaps(const BvhNode& other) const noexcept
		{
			return
				minX < other.maxX && maxX > other.minX &&
				minY < other.maxY && maxY > other.minY &&
				minZ < other.maxZ && maxZ > other.minZ;
		}

		// Half surface area.
		inline Real surfaceMetric() const noexcept
		{
			Real dx = maxX - minX;
			Real dy = maxY - minY;
			Real dz = maxZ - minZ;
			return dx * dy + dy * dz + dz * dx;
		}
	};

	namespace BroadPhaseInternal
	{
		// Upper bound on traversal stack depth for a tree over up to UINT32_MAX
		// colliders with leaves of size BvhNode::KD_LEAF_SIZE.
		static constexpr uint64_t MAX_STACK_CAPACITY =
			2ull * (32ull + Math::ceilLog2(UINT32_MAX, BvhNode::KD_LEAF_SIZE)) + 1ull;
	}
}