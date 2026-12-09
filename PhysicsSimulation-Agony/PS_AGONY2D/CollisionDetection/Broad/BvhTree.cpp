#include "BvhTree.h"

#include "PS_AGONY2D/Profiling/TracyProfiler.h"

#include <algorithm>
#include <limits>
#include <type_traits>

namespace PS_AGONY2D::BroadPhaseInternal
{
	using RealSimd = Ecstasy::Core::Simd<Real>;

	namespace
	{
		using MortonU32Simd = std::conditional_t<
			std::is_same_v<Real, float>,
			Ecstasy::Core::Simd<uint32_t>,
			Ecstasy::Core::Simd<uint32_t, 128> // Double.
		>;

		using MortonI32Simd = std::conditional_t<
			std::is_same_v<Real, float>,
			Ecstasy::Core::Simd<int32_t>,
			Ecstasy::Core::Simd<int32_t, 128> // Double.
		>;

		inline uint32_t part1By1(uint32_t x)
		{
			x &= 0x0000ffffu;
			x = (x | (x << 8)) & 0x00FF00FFu;
			x = (x | (x << 4)) & 0x0F0F0F0Fu;
			x = (x | (x << 2)) & 0x33333333u;
			x = (x | (x << 1)) & 0x55555555u;
			return x;
		}

		inline uint32_t morton2D(uint32_t x, uint32_t y)
		{
			return (part1By1(y) << 1) | part1By1(x);
		}

		inline MortonU32Simd part1By1Simd(MortonU32Simd x)
		{
			x &= MortonU32Simd(0x0000ffffu);
			x = (x | (x << 8)) & MortonU32Simd(0x00FF00FFu);
			x = (x | (x << 4)) & MortonU32Simd(0x0F0F0F0Fu);
			x = (x | (x << 2)) & MortonU32Simd(0x33333333u);
			x = (x | (x << 1)) & MortonU32Simd(0x55555555u);
			return x;
		}

		inline MortonU32Simd morton2DSimd(const MortonU32Simd& x, const MortonU32Simd& y)
		{
			return (part1By1Simd(y) << 1) | part1By1Simd(x);
		}
	}

	void BvhTree::clear()
	{
		nodes.clear();
		colliderIndices.clear();
		baselinePerimeterSum = 0;
		perimeterSum = 0;
	}

	BvhTreeView BvhTree::view() const noexcept
	{
		return {
			nodes.data(),
			reinterpret_cast<const Real*>(leafAABBs.minX.data()),
			reinterpret_cast<const Real*>(leafAABBs.maxX.data()),
			reinterpret_cast<const Real*>(leafAABBs.minY.data()),
			reinterpret_cast<const Real*>(leafAABBs.maxY.data()),
			colliderIndices.data()
		};
	}

	void BvhTree::build(const AABBSoAViewer& aabbs, IndexRange colliderRange)
	{
		TRACY_SCOPE_N("Build tree");

		if (colliderRange.empty())
		{
			clear();
			return;
		}

		const uint32_t count = static_cast<uint32_t>(colliderRange.size());

		nodes.clear();
		nodes.reserve(count / 4 + 1);
		colliderIndices.resize(count);

		const AABB bounds = gatherCentroids(aabbs, colliderRange);
		transformCentroids(count, bounds);
		computeMortonCodes(count);
		sortByMortonCodes(colliderRange);

		const uint32_t leafCount = buildNodes(count); // Handles count == 1 (single leaf).

		leafAABBs.minX.resize(leafCount);
		leafAABBs.maxX.resize(leafCount);
		leafAABBs.minY.resize(leafCount);
		leafAABBs.maxY.resize(leafCount);
		fitNodes(aabbs, true);
	}

	void BvhTree::refit(const AABBSoAViewer& aabbs)
	{
		if (nodes.empty()) return;

		fitNodes(aabbs, false);
	}

	void BvhTree::getLeafNodeAABBs(std::vector<AABB>& outAABBs) const
	{
		outAABBs.reserve(outAABBs.size() + nodes.size());
		for (const auto& node : nodes)
		{
			if (node.leftChildIndex == BvhNode::INVALID_INDEX)
			{
				outAABBs.emplace_back(node.minX, node.minY, node.maxX, node.maxY);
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

		total += getVectorMemoryUsage(centroidX);
		total += getVectorMemoryUsage(centroidY);
		total += getVectorMemoryUsage(mortonCodes);
		total += getVectorMemoryUsage(packedA);
		total += getVectorMemoryUsage(packedB);

		return total;
	}

	// Gathers 2*centroid (min + max) and returns the
	// bounds of the gathered AABBs.
	AABB BvhTree::gatherCentroids(const AABBSoAViewer& aabbs, IndexRange colliderRange)
	{
		TRACY_SCOPE_N("Gather centroids");

		const size_t count = colliderRange.size();
		centroidX.resize(count);
		centroidY.resize(count);

		const Real* ECSTASY_RESTRICT minXPtr = aabbs.minX + colliderRange.begin;
		const Real* ECSTASY_RESTRICT minYPtr = aabbs.minY + colliderRange.begin;
		const Real* ECSTASY_RESTRICT maxXPtr = aabbs.maxX + colliderRange.begin;
		const Real* ECSTASY_RESTRICT maxYPtr = aabbs.maxY + colliderRange.begin;

		Real* ECSTASY_RESTRICT sumXPtr = centroidX.data();
		Real* ECSTASY_RESTRICT sumYPtr = centroidY.data();

		AABB b{
			.minX = std::numeric_limits<Real>::max(),
			.minY = std::numeric_limits<Real>::max(),
			.maxX = -std::numeric_limits<Real>::max(),
			.maxY = -std::numeric_limits<Real>::max()
		};

		// No need for manual SIMD.
		for (size_t i = 0; i < count; i++)
		{
			const Real minX = minXPtr[i];
			const Real minY = minYPtr[i];
			const Real maxX = maxXPtr[i];
			const Real maxY = maxYPtr[i];

			sumXPtr[i] = minX + maxX;
			sumYPtr[i] = minY + maxY;

			b.minX = std::fmin(b.minX, minX);
			b.minY = std::fmin(b.minY, minY);
			b.maxX = std::fmax(b.maxX, maxX);
			b.maxY = std::fmax(b.maxY, maxY);
		}
		return b;
	}

	// In place: 2*centroid -> centroid scaled to [0, 0xFFFF].
	void BvhTree::transformCentroids(uint32_t count, const AABB& bounds)
	{
		TRACY_SCOPE_N("Transform centroids");

		// Prevent division by zero for degenerate scenes.
		constexpr Real kEps = Real(1e-5);
		const Real maxX = std::fmax(bounds.maxX, bounds.minX + kEps);
		const Real maxY = std::fmax(bounds.maxY, bounds.minY + kEps);

		constexpr Real clampMax = Real(0xFFFFu);
		const Real scaleX = clampMax / (maxX - bounds.minX);
		const Real scaleY = clampMax / (maxY - bounds.minY);

		const Real negScaledMinX = -bounds.minX * scaleX;
		const Real negScaledMinY = -bounds.minY * scaleY;

		const Real halfScaleX = scaleX * Real(0.5);
		const Real halfScaleY = scaleY * Real(0.5);

		const RealSimd negScaledMinXV(negScaledMinX);
		const RealSimd negScaledMinYV(negScaledMinY);

		const RealSimd halfScaleXV(scaleX * Real(0.5));
		const RealSimd halfScaleYV(scaleY * Real(0.5));

		const RealSimd clampMaxV(clampMax);

		Real* ECSTASY_RESTRICT cxPtr = centroidX.data();
		Real* ECSTASY_RESTRICT cyPtr = centroidY.data();

		size_t i = 0;
		for (; i + RealSimd::lanes <= count; i += RealSimd::lanes)
		{
			const RealSimd x = RealSimd::load(cxPtr + i);
			const RealSimd y = RealSimd::load(cyPtr + i);

			RealSimd tx = x * halfScaleXV + negScaledMinXV;
			RealSimd ty = y * halfScaleYV + negScaledMinYV;

			tx = RealSimd::clamp(tx, RealSimd(0), clampMaxV);
			ty = RealSimd::clamp(ty, RealSimd(0), clampMaxV);

			tx.store(cxPtr + i);
			ty.store(cyPtr + i);
		}
		for (; i < count; i++)
		{
			const Real x = cxPtr[i];
			const Real y = cyPtr[i];

			Real tx = x * halfScaleX + negScaledMinX;
			Real ty = y * halfScaleY + negScaledMinY;

			tx = std::clamp(tx, Real(0), clampMax);
			ty = std::clamp(ty, Real(0), clampMax);

			cxPtr[i] = tx;
			cyPtr[i] = ty;
		}
	}

	void BvhTree::computeMortonCodes(uint32_t count)
	{
		mortonCodes.resize(count);

		uint32_t* ECSTASY_RESTRICT mortonCodePtr = mortonCodes.data();
		const Real* ECSTASY_RESTRICT cxPtr = centroidX.data();
		const Real* ECSTASY_RESTRICT cyPtr = centroidY.data();

		TRACY_SCOPE_N("Compute morton codes");

		size_t i = 0;

		// SIMD loop. Runs only when lane counts match.
		if constexpr (MortonU32Simd::lanes == RealSimd::lanes)
		{
			for (; i + RealSimd::lanes <= count; i += RealSimd::lanes)
			{
				// Centroids are in range [0; 2^16].
				const MortonU32Simd qx = RealSimd::load(cxPtr + i).to<MortonI32Simd>().as<MortonU32Simd>();
				const MortonU32Simd qy = RealSimd::load(cyPtr + i).to<MortonI32Simd>().as<MortonU32Simd>();
				morton2DSimd(qx, qy).store(mortonCodePtr + i);
			}
		}

		for (; i < count; i++)
		{
			mortonCodePtr[i] = morton2D(static_cast<uint32_t>(cxPtr[i]), static_cast<uint32_t>(cyPtr[i]));
		}
	}

	void BvhTree::sortByMortonCodes(IndexRange colliderRange)
	{
		TRACY_SCOPE_N("Sort indices by morton codes");

		constexpr uint32_t RADIX_BITS = 8;
		constexpr uint32_t RADIX_SIZE = 1u << RADIX_BITS;
		constexpr uint32_t RADIX_MASK = RADIX_SIZE - 1u;

		const uint32_t count = static_cast<uint32_t>(colliderRange.size());

		uint32_t* ECSTASY_RESTRICT mortonCodePtr = mortonCodes.data();

		packedA.resize(count);
		packedB.resize(count);

		PackedIndex* ECSTASY_RESTRICT a = packedA.data();
		PackedIndex* ECSTASY_RESTRICT b = packedB.data();

		for (uint32_t i = 0; i < count; i++)
		{
			a[i].key = mortonCodePtr[i];
			a[i].index = colliderRange.begin + i;
		}

		alignas(64) uint32_t counts[4][RADIX_SIZE] = {};

		// Note: Combining packing pass with counting pass worsens performance.
		for (uint32_t i = 0; i < count; i++)
		{
			const uint32_t k = a[i].key;
			counts[0][k & 0xFF]++;
			counts[1][(k >> 8) & 0xFF]++;
			counts[2][(k >> 16) & 0xFF]++;
			counts[3][(k >> 24) & 0xFF]++;
		}

		auto radixPass = [&](
			uint32_t shift,
			const PackedIndex* ECSTASY_RESTRICT src,
			PackedIndex* ECSTASY_RESTRICT dst,
			uint32_t* ECSTASY_RESTRICT countSegment)
			{
				// Exclusive prefix sum.
				uint32_t sum = 0;
				for (uint32_t i = 0; i < RADIX_SIZE; i++)
				{
					const uint32_t c = countSegment[i];
					countSegment[i] = sum;
					sum += c;
				}

				// Stable scatter.
				for (uint32_t i = 0; i < count; i++)
				{
					const PackedIndex item = src[i];
					dst[countSegment[(item.key >> shift) & RADIX_MASK]++] = item;
				}
			};

		radixPass(0, a, b, counts[0]);
		radixPass(8, b, a, counts[1]);
		radixPass(16, a, b, counts[2]);
		radixPass(24, b, a, counts[3]);

		// Write sorted collider indices and keys back.
		// Note: Tried to write directly to final arrays instead of scattering in last pass,
		//       But for some reason, it was slower.
		ObjectDenseIndex* ECSTASY_RESTRICT outIndexPtr = colliderIndices.data();
		for (uint32_t i = 0; i < count; i++)
		{
			const PackedIndex item = a[i];
			outIndexPtr[i] = item.index;
			mortonCodePtr[i] = item.key;
		}
	}

	// Top-down split on the highest differing Morton bit of the node's first and last code.
	// Equal codes fall back to a median split.
	uint32_t BvhTree::buildNodes(uint32_t count)
	{
		TRACY_SCOPE_N("Build nodes");

		const uint32_t* ECSTASY_RESTRICT mortonCodePtr = mortonCodes.data();

		uint32_t leafCount = 0;

		uint32_t stack[MAX_STACK_CAPACITY];
		uint32_t stackSize = 0;

		nodes.emplace_back(0u, count); // Insert root.
		stack[stackSize++] = 0u;

		while (stackSize > 0)
		{
			const uint32_t nodeIdx = stack[--stackSize];
			BvhNode& node = nodes[nodeIdx];

			const uint32_t nodeStart = node.start;
			const uint32_t nodeEnd = node.end;
			const uint32_t rangeSize = nodeEnd - nodeStart;

			if (rangeSize <= BvhNode::KD_LEAF_SIZE)
			{
				node.leafIndex = leafCount++;
				continue;
			}

			const uint32_t mcFirst = mortonCodePtr[nodeStart];
			const uint32_t mcLast = mortonCodePtr[nodeEnd - 1];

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
					const uint32_t m = (lo + hi) >> 1;
					if ((mortonCodePtr[m] & splitBit) == 0u)
						lo = m + 1;
					else
						hi = m;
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
		TRACY_SCOPE_N("Fit bvh nodes");

		// InternalRealSimd must hold exactly 4 Reals.
		using InternalRealSimd = std::conditional_t<
			std::is_same_v<Real, float>,
			Ecstasy::Core::Simd<Real, 128>,
			Ecstasy::Core::Simd<Real, 256>
		>;

		using InternalIntSimd = std::conditional_t<
			std::is_same_v<Real, float>,
			Ecstasy::Core::Simd<int32_t, 128>,
			Ecstasy::Core::Simd<int64_t, 256>
		>;

		const InternalRealSimd minMaxBlendMask = InternalIntSimd::set(-1, 0, -1, 0).as<InternalRealSimd>();

		const ObjectDenseIndex* ECSTASY_RESTRICT indicesPtr = colliderIndices.data();
		const Real* ECSTASY_RESTRICT bodyMinXPtr = aabbs.minX;
		const Real* ECSTASY_RESTRICT bodyMaxXPtr = aabbs.maxX;
		const Real* ECSTASY_RESTRICT bodyMinYPtr = aabbs.minY;
		const Real* ECSTASY_RESTRICT bodyMaxYPtr = aabbs.maxY;

		const size_t nodeCount = nodes.size();

		constexpr Real DEAD_MIN = std::numeric_limits<Real>::max();
		constexpr Real DEAD_MAX = -DEAD_MIN;
		if (isRebuild)
		{
			// Faster (1%) to write the whole range at once than the leftovers in the loop.
			TRACY_SCOPE_N("Dead writes");

			const size_t totalReals = leafAABBs.minX.size() * BvhNode::KD_LEAF_SIZE;

			const RealSimd deadMinV(DEAD_MIN);
			const RealSimd deadMaxV(DEAD_MAX);

			Real* minXPtr = reinterpret_cast<Real*>(leafAABBs.minX.data());
			Real* maxXPtr = reinterpret_cast<Real*>(leafAABBs.maxX.data());
			Real* minYPtr = reinterpret_cast<Real*>(leafAABBs.minY.data());
			Real* maxYPtr = reinterpret_cast<Real*>(leafAABBs.maxY.data());
			for (size_t i = 0; i < totalReals; i += RealSimd::lanes)
			{
				deadMinV.store(minXPtr + i);
				deadMaxV.store(maxXPtr + i);
				deadMinV.store(minYPtr + i);
				deadMaxV.store(maxYPtr + i);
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

				const InternalRealSimd leftV = InternalRealSimd::loadu(&left.minX);
				const InternalRealSimd rightV = InternalRealSimd::loadu(&right.minX);
				const auto minV = InternalRealSimd::min(leftV, rightV);
				const auto maxV = InternalRealSimd::max(leftV, rightV);
				const auto result = InternalRealSimd::blendv(minV, maxV, minMaxBlendMask);
				result.storeu(&node.minX);
				sum += (node.maxX - node.minX) + (node.maxY - node.minY);
				continue;
			}

			// Leaf: copy collider AABBs into the leaf SoA and merge them.
			Real* ECSTASY_RESTRICT leafMinXPtr = reinterpret_cast<Real*>(leafAABBs.minX.data() + node.leafIndex);
			Real* ECSTASY_RESTRICT leafMaxXPtr = reinterpret_cast<Real*>(leafAABBs.maxX.data() + node.leafIndex);
			Real* ECSTASY_RESTRICT leafMinYPtr = reinterpret_cast<Real*>(leafAABBs.minY.data() + node.leafIndex);
			Real* ECSTASY_RESTRICT leafMaxYPtr = reinterpret_cast<Real*>(leafAABBs.maxY.data() + node.leafIndex);

			const uint32_t nodeStart = node.start;
			const uint32_t nodeRange = node.end - nodeStart;

			// TODO: Check if it will cause compiler error without AVX2.
			// Note: Indices break when most significant bit is 1.
			if constexpr (InternalIntSimd::isGatherAvailable())
			{
				InternalRealSimd nodeMinX(DEAD_MIN);
				InternalRealSimd nodeMaxX(DEAD_MAX);
				InternalRealSimd nodeMinY(DEAD_MIN);
				InternalRealSimd nodeMaxY(DEAD_MAX);

				uint32_t k = 0;
				for (; k + InternalRealSimd::lanes <= nodeRange; k += InternalRealSimd::lanes)
				{
					const InternalIntSimd colliderIndex = InternalIntSimd::loadu(reinterpret_cast<const int32_t*>(indicesPtr) + nodeStart + k);

					const InternalRealSimd bodyMinX = InternalRealSimd::gather(bodyMinXPtr, colliderIndex);
					const InternalRealSimd bodyMaxX = InternalRealSimd::gather(bodyMaxXPtr, colliderIndex);
					const InternalRealSimd bodyMinY = InternalRealSimd::gather(bodyMinYPtr, colliderIndex);
					const InternalRealSimd bodyMaxY = InternalRealSimd::gather(bodyMaxYPtr, colliderIndex);

					bodyMinX.storeu(leafMinXPtr + k);
					bodyMaxX.storeu(leafMaxXPtr + k);
					bodyMinY.storeu(leafMinYPtr + k);
					bodyMaxY.storeu(leafMaxYPtr + k);

					nodeMinX = InternalRealSimd::min(nodeMinX, bodyMinX);
					nodeMaxX = InternalRealSimd::max(nodeMaxX, bodyMaxX);
					nodeMinY = InternalRealSimd::min(nodeMinY, bodyMinY);
					nodeMaxY = InternalRealSimd::max(nodeMaxY, bodyMaxY);
				}
				node.minX = InternalRealSimd::horizontalMin(nodeMinX);
				node.maxX = InternalRealSimd::horizontalMax(nodeMaxX);
				node.minY = InternalRealSimd::horizontalMin(nodeMinY);
				node.maxY = InternalRealSimd::horizontalMax(nodeMaxY);
				for (; k < nodeRange; k++)
				{
					const ObjectDenseIndex colliderIndex = indicesPtr[nodeStart + k];

					const Real bodyMinX = bodyMinXPtr[colliderIndex];
					const Real bodyMaxX = bodyMaxXPtr[colliderIndex];
					const Real bodyMinY = bodyMinYPtr[colliderIndex];
					const Real bodyMaxY = bodyMaxYPtr[colliderIndex];

					leafMinXPtr[k] = bodyMinX;
					leafMaxXPtr[k] = bodyMaxX;
					leafMinYPtr[k] = bodyMinY;
					leafMaxYPtr[k] = bodyMaxY;

					node.minX = std::fmin(node.minX, bodyMinX);
					node.maxX = std::fmax(node.maxX, bodyMaxX);
					node.minY = std::fmin(node.minY, bodyMinY);
					node.maxY = std::fmax(node.maxY, bodyMaxY);
				}
			}
			else
			{
				node.minX = DEAD_MIN;
				node.maxX = DEAD_MAX;
				node.minY = DEAD_MIN;
				node.maxY = DEAD_MAX;
				for (uint32_t k = 0; k < nodeRange; k++)
				{
					const ObjectDenseIndex colliderIndex = indicesPtr[nodeStart + k];

					const Real bodyMinX = bodyMinXPtr[colliderIndex];
					const Real bodyMaxX = bodyMaxXPtr[colliderIndex];
					const Real bodyMinY = bodyMinYPtr[colliderIndex];
					const Real bodyMaxY = bodyMaxYPtr[colliderIndex];

					leafMinXPtr[k] = bodyMinX;
					leafMaxXPtr[k] = bodyMaxX;
					leafMinYPtr[k] = bodyMinY;
					leafMaxYPtr[k] = bodyMaxY;

					node.minX = std::fmin(node.minX, bodyMinX);
					node.maxX = std::fmax(node.maxX, bodyMaxX);
					node.minY = std::fmin(node.minY, bodyMinY);
					node.maxY = std::fmax(node.maxY, bodyMaxY);
				}
			}

			sum += (node.maxX - node.minX) + (node.maxY - node.minY);
		}

		perimeterSum = sum;
		if (isRebuild) baselinePerimeterSum = sum;
	}
}