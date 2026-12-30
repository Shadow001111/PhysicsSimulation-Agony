#include "BvhTree.h"
#include "MortonCodes.h"

#include "Common/Simd.h"
#include "Common/Profiling/Profiler.h"
#include "Common/CollisionDetection/Broad/SortByMorton.h"

#include <algorithm>
#include <limits>

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON::BroadPhaseInternal;

	void BvhTree::clear()
	{
		nodes.clear();
		colliderIndices.clear();
		baselineSurfaceMetricSum = 0;
		surfaceMetricSum = 0;
	}

	BvhTreeView BvhTree::view() const noexcept
	{
		return {
			nodes.data(),
			reinterpret_cast<const Real*>(leafAABBs.minX.data()),
			reinterpret_cast<const Real*>(leafAABBs.maxX.data()),
			reinterpret_cast<const Real*>(leafAABBs.minY.data()),
			reinterpret_cast<const Real*>(leafAABBs.maxY.data()),
			reinterpret_cast<const Real*>(leafAABBs.minZ.data()),
			reinterpret_cast<const Real*>(leafAABBs.maxZ.data()),
			colliderIndices.data()
		};
	}

	void BvhTree::build(const AABBSoAViewer& aabbs, IndexRange colliderRange, ScratchPool& scratchPool)
	{
		PROFILE_SCOPE_N("Build tree");

		if (colliderRange.empty())
		{
			clear();
			return;
		}

		const uint32_t count = colliderRange.size();

		nodes.clear();
		nodes.reserve(count / 4 + 1);
		colliderIndices.resize(count);

		ScratchSpan<MortonCode> mortonCodes = scratchPool.acquireSpan<MortonCode>(count);
		{
			ScratchSpan<Real> centroidX = scratchPool.acquireSpan<Real>(count);
			ScratchSpan<Real> centroidY = scratchPool.acquireSpan<Real>(count);
			ScratchSpan<Real> centroidZ = scratchPool.acquireSpan<Real>(count);

			const AABB bounds = gatherCentroids(aabbs, colliderRange, centroidX.data(), centroidY.data(), centroidZ.data());
			transformCentroids(count, bounds, centroidX.data(), centroidY.data(), centroidZ.data());
			{
				PROFILE_SCOPE_N("Compute morton codes");
				MortonCodes::encode3D<MortonCode, Real>(count, centroidX.data(), centroidY.data(), centroidZ.data(), mortonCodes.data());
			}
		}
		{
			PROFILE_SCOPE_N("Sort indices by morton codes");
			// Profiling also touches scratch memory allocation :(.
			SortByMorton::packedRadix8(scratchPool, colliderRange, mortonCodes.data(), colliderIndices.data());
		}

		const uint32_t leafCount = buildNodes(count, mortonCodes.data());

		leafAABBs.minX.resize(leafCount);
		leafAABBs.maxX.resize(leafCount);
		leafAABBs.minY.resize(leafCount);
		leafAABBs.maxY.resize(leafCount);
		leafAABBs.minZ.resize(leafCount);
		leafAABBs.maxZ.resize(leafCount);
		fitNodes(aabbs, true);
	}

	void BvhTree::refit(const AABBSoAViewer& aabbs)
	{
		if (nodes.empty())
		{
			return;
		}

		fitNodes(aabbs, false);
	}

	void BvhTree::getLeafNodeAABBs(std::vector<AABB>& outAABBs) const
	{
		outAABBs.reserve(outAABBs.size() + nodes.size());
		for (const auto& node : nodes)
		{
			if (node.leftChildIndex == BvhNode::INVALID_INDEX)
			{
				outAABBs.emplace_back(node.minX, node.maxX, node.minY, node.maxY, node.minZ, node.maxZ);
			}
		}
	}

	size_t BvhTree::getMemoryUsage() const
	{
		size_t total = 0;

		total += getVectorMemoryUsage(nodes);
		total += getVectorMemoryUsage(colliderIndices);

		total += getVectorMemoryUsage(leafAABBs.minX);
		total += getVectorMemoryUsage(leafAABBs.maxX);
		total += getVectorMemoryUsage(leafAABBs.minY);
		total += getVectorMemoryUsage(leafAABBs.maxY);
		total += getVectorMemoryUsage(leafAABBs.minZ);
		total += getVectorMemoryUsage(leafAABBs.maxZ);

		return total;
	}

	// Gathers 2*centroid (min + max) and returns the
	// bounds of the gathered AABBs.
	AABB BvhTree::gatherCentroids(
		const AABBSoAViewer& aabbs,
		IndexRange colliderRange,
		Real* centroidXPtr,
		Real* centroidYPtr,
		Real* centroidZPtr
	)
	{
		PROFILE_SCOPE_N("Gather centroids");

		const Real* ECSTASY_RESTRICT minXPtr = aabbs.minX + colliderRange.begin;
		const Real* ECSTASY_RESTRICT maxXPtr = aabbs.maxX + colliderRange.begin;
		const Real* ECSTASY_RESTRICT minYPtr = aabbs.minY + colliderRange.begin;
		const Real* ECSTASY_RESTRICT maxYPtr = aabbs.maxY + colliderRange.begin;
		const Real* ECSTASY_RESTRICT minZPtr = aabbs.minZ + colliderRange.begin;
		const Real* ECSTASY_RESTRICT maxZPtr = aabbs.maxZ + colliderRange.begin;

		Real* ECSTASY_RESTRICT sumXPtr = centroidXPtr;
		Real* ECSTASY_RESTRICT sumYPtr = centroidYPtr;
		Real* ECSTASY_RESTRICT sumZPtr = centroidZPtr;

		AABB bounds{
			.minX = std::numeric_limits<Real>::max(),
			.maxX = -std::numeric_limits<Real>::max(),
			.minY = std::numeric_limits<Real>::max(),
			.maxY = -std::numeric_limits<Real>::max(),
			.minZ = std::numeric_limits<Real>::max(),
			.maxZ = -std::numeric_limits<Real>::max()
		};

		// No need for manual SIMD.
		for (size_t i = 0; i < colliderRange.size(); i++)
		{
			const Real minX = minXPtr[i];
			const Real maxX = maxXPtr[i];
			const Real minY = minYPtr[i];
			const Real maxY = maxYPtr[i];
			const Real minZ = minZPtr[i];
			const Real maxZ = maxZPtr[i];

			sumXPtr[i] = minX + maxX;
			sumYPtr[i] = minY + maxY;
			sumZPtr[i] = minZ + maxZ;

			bounds.minX = std::fmin(bounds.minX, minX);
			bounds.maxX = std::fmax(bounds.maxX, maxX);
			bounds.minY = std::fmin(bounds.minY, minY);
			bounds.maxY = std::fmax(bounds.maxY, maxY);
			bounds.minZ = std::fmin(bounds.minZ, minZ);
			bounds.maxZ = std::fmax(bounds.maxZ, maxZ);
		}
		return bounds;
	}

	// In place: 2*centroid -> centroid scaled to [0, AXIS_MAX_VALUE].
	void BvhTree::transformCentroids(
		uint32_t count,
		const AABB& bounds,
		Real* centroidXPtr,
		Real* centroidYPtr,
		Real* centroidZPtr
	)
	{
		PROFILE_SCOPE_N("Transform centroids");

		// Prevent division by zero for degenerate scenes.
		constexpr Real MIN_EXTENT = Real(1e-5);
		const Real maxX = std::fmax(bounds.maxX, bounds.minX + MIN_EXTENT);
		const Real maxY = std::fmax(bounds.maxY, bounds.minY + MIN_EXTENT);
		const Real maxZ = std::fmax(bounds.maxZ, bounds.minZ + MIN_EXTENT);

		constexpr Real MAX_COORDINATE = Real(AXIS_MAX_VALUE);
		const Real scaleX = MAX_COORDINATE / (maxX - bounds.minX);
		const Real scaleY = MAX_COORDINATE / (maxY - bounds.minY);
		const Real scaleZ = MAX_COORDINATE / (maxZ - bounds.minZ);

		const Real negScaledMinX = -bounds.minX * scaleX;
		const Real negScaledMinY = -bounds.minY * scaleY;
		const Real negScaledMinZ = -bounds.minZ * scaleZ;

		const Real halfScaleX = scaleX * Real(0.5);
		const Real halfScaleY = scaleY * Real(0.5);
		const Real halfScaleZ = scaleZ * Real(0.5);

		const RealV negScaledMinXV(negScaledMinX);
		const RealV negScaledMinYV(negScaledMinY);
		const RealV negScaledMinZV(negScaledMinZ);

		const RealV halfScaleXV(halfScaleX);
		const RealV halfScaleYV(halfScaleY);
		const RealV halfScaleZV(halfScaleZ);

		const RealV clampMaxV(MAX_COORDINATE);

		Real* ECSTASY_RESTRICT xPtr = centroidXPtr;
		Real* ECSTASY_RESTRICT yPtr = centroidYPtr;
		Real* ECSTASY_RESTRICT zPtr = centroidZPtr;

		size_t i = 0;
		for (; i + RealV::lanes <= count; i += RealV::lanes)
		{
			const RealV x = Simd::load(xPtr + i);
			const RealV y = Simd::load(yPtr + i);
			const RealV z = Simd::load(zPtr + i);

			RealV tx = x * halfScaleXV + negScaledMinXV;
			RealV ty = y * halfScaleYV + negScaledMinYV;
			RealV tz = z * halfScaleZV + negScaledMinZV;

			tx = Simd::clamp(tx, RealV(0), clampMaxV);
			ty = Simd::clamp(ty, RealV(0), clampMaxV);
			tz = Simd::clamp(tz, RealV(0), clampMaxV);

			Simd::store(xPtr + i, tx);
			Simd::store(yPtr + i, ty);
			Simd::store(zPtr + i, tz);
		}
		for (; i < count; i++)
		{
			const Real x = xPtr[i];
			const Real y = yPtr[i];
			const Real z = zPtr[i];

			Real tx = x * halfScaleX + negScaledMinX;
			Real ty = y * halfScaleY + negScaledMinY;
			Real tz = z * halfScaleZ + negScaledMinZ;

			tx = std::clamp(tx, Real(0), MAX_COORDINATE);
			ty = std::clamp(ty, Real(0), MAX_COORDINATE);
			tz = std::clamp(tz, Real(0), MAX_COORDINATE);

			xPtr[i] = tx;
			yPtr[i] = ty;
			zPtr[i] = tz;
		}
	}

	// Top-down split on the highest differing Morton bit of the node's first and last code.
	// Equal codes fall back to a median split.
	uint32_t BvhTree::buildNodes(uint32_t count, const uint32_t* mortonCodePtr)
	{
		PROFILE_SCOPE_N("Build nodes");

		const uint32_t* ECSTASY_RESTRICT codePtr = mortonCodePtr;

		uint32_t leafCount = 0;

		uint32_t stack[BroadPhaseInternal::MAX_STACK_CAPACITY];
		uint32_t stackSize = 0;

		nodes.emplace_back(0u, count); // Insert root.
		stack[stackSize++] = 0u;

		while (stackSize > 0)
		{
			const uint32_t nodeIdx = stack[--stackSize];
			BvhNode& node = nodes[nodeIdx];

			const uint32_t nodeStart = node.begin;
			const uint32_t nodeEnd = node.end;
			const uint32_t rangeSize = nodeEnd - nodeStart;

			if (rangeSize <= BvhNode::KD_LEAF_SIZE)
			{
				node.leafIndex = leafCount++;
				continue;
			}

			const uint32_t mcFirst = codePtr[nodeStart];
			const uint32_t mcLast = codePtr[nodeEnd - 1];

			uint32_t mid;
			if (mcFirst == mcLast) [[unlikely]]
			{
				mid = nodeStart + (rangeSize >> 1);
			}
			else
			{
				// Codes are sorted: [nodeStart, mid) have splitBit clear, [mid, nodeEnd) have it set.
				const uint32_t splitBit = std::bit_floor(mcFirst ^ mcLast);

				uint32_t lo = nodeStart, hi = nodeEnd - 1;
				while (lo < hi)
				{
					const uint32_t middle = (lo + hi) >> 1;
					if ((codePtr[middle] & splitBit) == 0u)
					{
						lo = middle + 1;
					}
					else
					{
						hi = middle;
					}
				}

				mid = std::clamp(lo, nodeStart + 1u, nodeEnd - 1u); // Non-empty children.
			}

			const uint32_t leftIdx = static_cast<uint32_t>(nodes.size());
			node.leftChildIndex = leftIdx;

			stack[stackSize++] = leftIdx + 1;
			stack[stackSize++] = leftIdx;

			nodes.emplace_back(nodeStart, mid);
			nodes.emplace_back(mid, nodeEnd);
		}

		return leafCount;
	}

	void BvhTree::fitNodes(const AABBSoAViewer& aabbs, bool isRebuild)
	{
		PROFILE_SCOPE_N("Fit bvh nodes");

		const DenseIndex* ECSTASY_RESTRICT indicesPtr = colliderIndices.data();
		const Real* ECSTASY_RESTRICT bodyMinXPtr = aabbs.minX;
		const Real* ECSTASY_RESTRICT bodyMaxXPtr = aabbs.maxX;
		const Real* ECSTASY_RESTRICT bodyMinYPtr = aabbs.minY;
		const Real* ECSTASY_RESTRICT bodyMaxYPtr = aabbs.maxY;
		const Real* ECSTASY_RESTRICT bodyMinZPtr = aabbs.minZ;
		const Real* ECSTASY_RESTRICT bodyMaxZPtr = aabbs.maxZ;

		const size_t nodeCount = nodes.size();

		constexpr Real DEAD_MIN = std::numeric_limits<Real>::max();
		constexpr Real DEAD_MAX = -DEAD_MIN;
		if (isRebuild)
		{
			// Writing the whole range at once is faster than padding each leaf.
			PROFILE_SCOPE_N("Dead writes");

			const size_t totalReals = leafAABBs.minX.size() * BvhNode::KD_LEAF_SIZE;

			const RealV deadMinV(DEAD_MIN);
			const RealV deadMaxV(DEAD_MAX);

			Real* minXPtr = reinterpret_cast<Real*>(leafAABBs.minX.data());
			Real* maxXPtr = reinterpret_cast<Real*>(leafAABBs.maxX.data());
			Real* minYPtr = reinterpret_cast<Real*>(leafAABBs.minY.data());
			Real* maxYPtr = reinterpret_cast<Real*>(leafAABBs.maxY.data());
			Real* minZPtr = reinterpret_cast<Real*>(leafAABBs.minZ.data());
			Real* maxZPtr = reinterpret_cast<Real*>(leafAABBs.maxZ.data());
			for (size_t i = 0; i < totalReals; i += RealV::lanes)
			{
				Simd::store(minXPtr + i, deadMinV);
				Simd::store(maxXPtr + i, deadMaxV);
				Simd::store(minYPtr + i, deadMinV);
				Simd::store(maxYPtr + i, deadMaxV);
				Simd::store(minZPtr + i, deadMinV);
				Simd::store(maxZPtr + i, deadMaxV);
			}
		}

		Real sum = 0;
		for (size_t idx = nodeCount; idx-- > 0; ) // Reverse order.
		{
			BvhNode& node = nodes[idx];
			if (node.leftChildIndex != BvhNode::INVALID_INDEX)
			{
				// Internal: merge children.
				const BvhNode& left = nodes[node.leftChildIndex];
				const BvhNode& right = nodes[node.leftChildIndex + 1];

				node.minX = std::fmin(left.minX, right.minX);
				node.maxX = std::fmax(left.maxX, right.maxX);
				node.minY = std::fmin(left.minY, right.minY);
				node.maxY = std::fmax(left.maxY, right.maxY);
				node.minZ = std::fmin(left.minZ, right.minZ);
				node.maxZ = std::fmax(left.maxZ, right.maxZ);

				sum += node.surfaceMetric();
				continue;
			}

			// Leaf: copy collider AABBs into the leaf SoA and merge them.
			Real* ECSTASY_RESTRICT leafMinXPtr = reinterpret_cast<Real*>(leafAABBs.minX.data() + node.leafIndex);
			Real* ECSTASY_RESTRICT leafMaxXPtr = reinterpret_cast<Real*>(leafAABBs.maxX.data() + node.leafIndex);
			Real* ECSTASY_RESTRICT leafMinYPtr = reinterpret_cast<Real*>(leafAABBs.minY.data() + node.leafIndex);
			Real* ECSTASY_RESTRICT leafMaxYPtr = reinterpret_cast<Real*>(leafAABBs.maxY.data() + node.leafIndex);
			Real* ECSTASY_RESTRICT leafMinZPtr = reinterpret_cast<Real*>(leafAABBs.minZ.data() + node.leafIndex);
			Real* ECSTASY_RESTRICT leafMaxZPtr = reinterpret_cast<Real*>(leafAABBs.maxZ.data() + node.leafIndex);

			const uint32_t nodeStart = node.begin;
			const uint32_t nodeRange = node.end - nodeStart;

			// TODO: Verify that this compiles without AVX2.
			// Gather treats indices as signed.
			if constexpr (Simd::IS_GATHER_AVAILABLE)
			{
				RealV4 nodeMinX(DEAD_MIN);
				RealV4 nodeMaxX(DEAD_MAX);
				RealV4 nodeMinY(DEAD_MIN);
				RealV4 nodeMaxY(DEAD_MAX);
				RealV4 nodeMinZ(DEAD_MIN);
				RealV4 nodeMaxZ(DEAD_MAX);

				uint32_t k = 0;
				for (; k + RealV4::lanes <= nodeRange; k += RealV4::lanes)
				{
					const I32V4 colliderIndex = Simd::loadu<I32V4::ValueType, I32V4::bits>(reinterpret_cast<const int32_t*>(indicesPtr) + nodeStart + k);

					const RealV4 bodyMinX = Simd::gather<RealV4::ValueType, RealV4::bits, I32V4::bits>(bodyMinXPtr, colliderIndex);
					const RealV4 bodyMaxX = Simd::gather<RealV4::ValueType, RealV4::bits, I32V4::bits>(bodyMaxXPtr, colliderIndex);
					const RealV4 bodyMinY = Simd::gather<RealV4::ValueType, RealV4::bits, I32V4::bits>(bodyMinYPtr, colliderIndex);
					const RealV4 bodyMaxY = Simd::gather<RealV4::ValueType, RealV4::bits, I32V4::bits>(bodyMaxYPtr, colliderIndex);
					const RealV4 bodyMinZ = Simd::gather<RealV4::ValueType, RealV4::bits, I32V4::bits>(bodyMinZPtr, colliderIndex);
					const RealV4 bodyMaxZ = Simd::gather<RealV4::ValueType, RealV4::bits, I32V4::bits>(bodyMaxZPtr, colliderIndex);

					Simd::storeu(leafMinXPtr + k, bodyMinX);
					Simd::storeu(leafMaxXPtr + k, bodyMaxX);
					Simd::storeu(leafMinYPtr + k, bodyMinY);
					Simd::storeu(leafMaxYPtr + k, bodyMaxY);
					Simd::storeu(leafMinZPtr + k, bodyMinZ);
					Simd::storeu(leafMaxZPtr + k, bodyMaxZ);

					nodeMinX = Simd::min(nodeMinX, bodyMinX);
					nodeMaxX = Simd::max(nodeMaxX, bodyMaxX);
					nodeMinY = Simd::min(nodeMinY, bodyMinY);
					nodeMaxY = Simd::max(nodeMaxY, bodyMaxY);
					nodeMinZ = Simd::min(nodeMinZ, bodyMinZ);
					nodeMaxZ = Simd::max(nodeMaxZ, bodyMaxZ);
				}
				node.minX = Simd::horizontalMin(nodeMinX);
				node.maxX = Simd::horizontalMax(nodeMaxX);
				node.minY = Simd::horizontalMin(nodeMinY);
				node.maxY = Simd::horizontalMax(nodeMaxY);
				node.minZ = Simd::horizontalMin(nodeMinZ);
				node.maxZ = Simd::horizontalMax(nodeMaxZ);
				for (; k < nodeRange; k++)
				{
					const DenseIndex colliderIndex = indicesPtr[nodeStart + k];

					const Real bodyMinX = bodyMinXPtr[colliderIndex];
					const Real bodyMaxX = bodyMaxXPtr[colliderIndex];
					const Real bodyMinY = bodyMinYPtr[colliderIndex];
					const Real bodyMaxY = bodyMaxYPtr[colliderIndex];
					const Real bodyMinZ = bodyMinZPtr[colliderIndex];
					const Real bodyMaxZ = bodyMaxZPtr[colliderIndex];

					leafMinXPtr[k] = bodyMinX;
					leafMaxXPtr[k] = bodyMaxX;
					leafMinYPtr[k] = bodyMinY;
					leafMaxYPtr[k] = bodyMaxY;
					leafMinZPtr[k] = bodyMinZ;
					leafMaxZPtr[k] = bodyMaxZ;

					node.minX = std::fmin(node.minX, bodyMinX);
					node.maxX = std::fmax(node.maxX, bodyMaxX);
					node.minY = std::fmin(node.minY, bodyMinY);
					node.maxY = std::fmax(node.maxY, bodyMaxY);
					node.minZ = std::fmin(node.minZ, bodyMinZ);
					node.maxZ = std::fmax(node.maxZ, bodyMaxZ);
				}
			}
			else
			{
				node.minX = DEAD_MIN;
				node.maxX = DEAD_MAX;
				node.minY = DEAD_MIN;
				node.maxY = DEAD_MAX;
				node.minZ = DEAD_MIN;
				node.maxZ = DEAD_MAX;
				for (uint32_t k = 0; k < nodeRange; k++)
				{
					const DenseIndex colliderIndex = indicesPtr[nodeStart + k];

					const Real bodyMinX = bodyMinXPtr[colliderIndex];
					const Real bodyMaxX = bodyMaxXPtr[colliderIndex];
					const Real bodyMinY = bodyMinYPtr[colliderIndex];
					const Real bodyMaxY = bodyMaxYPtr[colliderIndex];
					const Real bodyMinZ = bodyMinZPtr[colliderIndex];
					const Real bodyMaxZ = bodyMaxZPtr[colliderIndex];

					leafMinXPtr[k] = bodyMinX;
					leafMaxXPtr[k] = bodyMaxX;
					leafMinYPtr[k] = bodyMinY;
					leafMaxYPtr[k] = bodyMaxY;
					leafMinZPtr[k] = bodyMinZ;
					leafMaxZPtr[k] = bodyMaxZ;

					node.minX = std::fmin(node.minX, bodyMinX);
					node.maxX = std::fmax(node.maxX, bodyMaxX);
					node.minY = std::fmin(node.minY, bodyMinY);
					node.maxY = std::fmax(node.maxY, bodyMaxY);
					node.minZ = std::fmin(node.minZ, bodyMinZ);
					node.maxZ = std::fmax(node.maxZ, bodyMaxZ);
				}
			}

			sum += node.surfaceMetric();
		}

		surfaceMetricSum = sum;
		if (isRebuild)
		{
			baselineSurfaceMetricSum = sum;
		}
	}
}
