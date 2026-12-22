#include "BvhTree.h"

#include "PS_AGONY2D/Simd.h"
#include "PS_AGONY2D/Profiling/TracyProfiler.h"

#include <algorithm>
#include <limits>

namespace PS_AGONY2D
{
	namespace
	{
		using MortonU32Simd = SimdReg<uint32_t, Simd::REG_MAX_BYTES / sizeof(Real) * sizeof(uint32_t) * 8>;
		using MortonI32Simd = SimdReg< int32_t, Simd::REG_MAX_BYTES / sizeof(Real) * sizeof(int32_t) * 8>;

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

	void BvhTree::build(const AABBSoAViewer& aabbs, IndexRange colliderRange, ScratchPool& scratchPool)
	{
		TRACY_SCOPE_N("Build tree");

		if (colliderRange.empty())
		{
			clear();
			return;
		}

		const uint32_t count = colliderRange.size();

		nodes.clear();
		nodes.reserve(count / 4 + 1);
		colliderIndices.resize(count);

		TypedScratch<Real> centroidX = scratchPool.acquire<Real>(count);
		TypedScratch<Real> centroidY = scratchPool.acquire<Real>(count);
		TypedScratch<uint32_t> mortonCodes = scratchPool.acquire<uint32_t>(count);

		const AABB bounds = gatherCentroids(aabbs, colliderRange, centroidX.data(), centroidY.data());
		transformCentroids(count, bounds, centroidX.data(), centroidY.data());
		computeMortonCodes(count, centroidX.data(), centroidY.data(), mortonCodes.data());

		// Centroid buffers are reused for sorting.
		TypedScratch<PackedIndex> packedSource;
		TypedScratch<PackedIndex> packedTarget;
		packedSource = std::move(centroidX);
		packedTarget = std::move(centroidY);
		packedSource.grow(count);
		packedTarget.grow(count);

		sortByMortonCodes(colliderRange, mortonCodes.data(), packedSource.data(), packedTarget.data());

		scratchPool.giveBack(packedSource);
		scratchPool.giveBack(packedTarget);

		const uint32_t leafCount = buildNodes(count, mortonCodes.data());

		scratchPool.giveBack(mortonCodes);

		leafAABBs.minX.resize(leafCount);
		leafAABBs.maxX.resize(leafCount);
		leafAABBs.minY.resize(leafCount);
		leafAABBs.maxY.resize(leafCount);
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

		return total;
	}

	// Gathers 2*centroid (min + max) and returns the
	// bounds of the gathered AABBs.
	AABB BvhTree::gatherCentroids(const AABBSoAViewer& aabbs, IndexRange colliderRange, Real* centroidXPtr, Real* centroidYPtr)
	{
		TRACY_SCOPE_N("Gather centroids");

		const Real* ECSTASY_RESTRICT minXPtr = aabbs.minX + colliderRange.begin;
		const Real* ECSTASY_RESTRICT minYPtr = aabbs.minY + colliderRange.begin;
		const Real* ECSTASY_RESTRICT maxXPtr = aabbs.maxX + colliderRange.begin;
		const Real* ECSTASY_RESTRICT maxYPtr = aabbs.maxY + colliderRange.begin;

		Real* ECSTASY_RESTRICT sumXPtr = centroidXPtr;
		Real* ECSTASY_RESTRICT sumYPtr = centroidYPtr;

		AABB bounds{
			.minX = std::numeric_limits<Real>::max(),
			.minY = std::numeric_limits<Real>::max(),
			.maxX = -std::numeric_limits<Real>::max(),
			.maxY = -std::numeric_limits<Real>::max()
		};

		// No need for manual SIMD.
		for (size_t i = 0; i < colliderRange.size(); i++)
		{
			const Real minX = minXPtr[i];
			const Real minY = minYPtr[i];
			const Real maxX = maxXPtr[i];
			const Real maxY = maxYPtr[i];

			sumXPtr[i] = minX + maxX;
			sumYPtr[i] = minY + maxY;

			bounds.minX = std::fmin(bounds.minX, minX);
			bounds.minY = std::fmin(bounds.minY, minY);
			bounds.maxX = std::fmax(bounds.maxX, maxX);
			bounds.maxY = std::fmax(bounds.maxY, maxY);
		}
		return bounds;
	}

	// In place: 2*centroid -> centroid scaled to [0, 0xFFFF].
	void BvhTree::transformCentroids(uint32_t count, const AABB& bounds, Real* centroidXPtr, Real* centroidYPtr)
	{
		TRACY_SCOPE_N("Transform centroids");

		// Prevent division by zero for degenerate scenes.
		constexpr Real MIN_EXTENT = Real(1e-5);
		const Real maxX = std::fmax(bounds.maxX, bounds.minX + MIN_EXTENT);
		const Real maxY = std::fmax(bounds.maxY, bounds.minY + MIN_EXTENT);

		constexpr Real MAX_COORDINATE = Real(0xFFFFu);
		const Real scaleX = MAX_COORDINATE / (maxX - bounds.minX);
		const Real scaleY = MAX_COORDINATE / (maxY - bounds.minY);

		const Real negScaledMinX = -bounds.minX * scaleX;
		const Real negScaledMinY = -bounds.minY * scaleY;

		const Real halfScaleX = scaleX * Real(0.5);
		const Real halfScaleY = scaleY * Real(0.5);

		const RealV negScaledMinXV(negScaledMinX);
		const RealV negScaledMinYV(negScaledMinY);

		const RealV halfScaleXV(halfScaleX);
		const RealV halfScaleYV(halfScaleY);

		const RealV clampMaxV(MAX_COORDINATE);

		Real* ECSTASY_RESTRICT xPtr = centroidXPtr;
		Real* ECSTASY_RESTRICT yPtr = centroidYPtr;

		size_t i = 0;
		for (; i + RealV::lanes <= count; i += RealV::lanes)
		{
			const RealV x = Simd::load(xPtr + i);
			const RealV y = Simd::load(yPtr + i);

			RealV tx = x * halfScaleXV + negScaledMinXV;
			RealV ty = y * halfScaleYV + negScaledMinYV;

			tx = Simd::clamp(tx, RealV(0), clampMaxV);
			ty = Simd::clamp(ty, RealV(0), clampMaxV);

			Simd::store(xPtr + i, tx);
			Simd::store(yPtr + i, ty);
		}
		for (; i < count; i++)
		{
			const Real x = xPtr[i];
			const Real y = yPtr[i];

			Real tx = x * halfScaleX + negScaledMinX;
			Real ty = y * halfScaleY + negScaledMinY;

			tx = std::clamp(tx, Real(0), MAX_COORDINATE);
			ty = std::clamp(ty, Real(0), MAX_COORDINATE);

			xPtr[i] = tx;
			yPtr[i] = ty;
		}
	}

	void BvhTree::computeMortonCodes(uint32_t count, const Real* centroidXPtr, const Real* centroidYPtr, uint32_t* mortonCodePtr)
	{
		TRACY_SCOPE_N("Compute morton codes");

		const Real* ECSTASY_RESTRICT xPtr = centroidXPtr;
		const Real* ECSTASY_RESTRICT yPtr = centroidYPtr;
		uint32_t* ECSTASY_RESTRICT codePtr = mortonCodePtr;

		size_t i = 0;

		// Requires matching lane counts.
		if constexpr (MortonU32Simd::lanes == RealV::lanes)
		{
			// Centroids are in [0, 2^16), so the cheaper signed conversion is safe.
			for (; i + RealV::lanes <= count; i += RealV::lanes)
			{
				const RealV xV = Simd::load(xPtr + i);
				const MortonU32Simd intX = Simd::as<MortonU32Simd>(
					Simd::to<MortonI32Simd>(xV)
				);

				const RealV yV = Simd::load(yPtr + i);
				const MortonU32Simd intY = Simd::as<MortonU32Simd>(
					Simd::to<MortonI32Simd>(yV)
				);

				Simd::store(codePtr + i, morton2DSimd(intX, intY));
			}
		}

		for (; i < count; i++)
		{
			const int32_t intX = static_cast<int32_t>(xPtr[i]);
			const int32_t intY = static_cast<int32_t>(yPtr[i]);

			codePtr[i] = morton2D(
				static_cast<uint32_t>(intX),
				static_cast<uint32_t>(intY)
			);
		}
	}

	void BvhTree::sortByMortonCodes(IndexRange colliderRange, uint32_t* mortonCodePtr, PackedIndex* packedSource, PackedIndex* packedTarget)
	{
		TRACY_SCOPE_N("Sort indices by morton codes");

		constexpr uint32_t RADIX_BITS = 8;
		constexpr uint32_t RADIX_SIZE = 1u << RADIX_BITS;
		constexpr uint32_t RADIX_MASK = RADIX_SIZE - 1u;

		const uint32_t count = static_cast<uint32_t>(colliderRange.size());

		uint32_t* ECSTASY_RESTRICT codePtr = mortonCodePtr;

		PackedIndex* ECSTASY_RESTRICT source = packedSource;
		PackedIndex* ECSTASY_RESTRICT target = packedTarget;

		for (uint32_t i = 0; i < count; i++)
		{
			source[i].key = codePtr[i];
			source[i].colliderIndex = colliderRange.begin + i;
		}

		alignas(64) uint32_t counts[4][RADIX_SIZE] = {};

		// Separate from the packing pass for performance.
		for (uint32_t i = 0; i < count; i++)
		{
			const uint32_t key = source[i].key;
			counts[0][key & 0xFF]++;
			counts[1][(key >> 8) & 0xFF]++;
			counts[2][(key >> 16) & 0xFF]++;
			counts[3][(key >> 24) & 0xFF]++;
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
					const uint32_t bucketCount = countSegment[i];
					countSegment[i] = sum;
					sum += bucketCount;
				}

				// Stable scatter.
				for (uint32_t i = 0; i < count; i++)
				{
					const PackedIndex item = src[i];
					dst[countSegment[(item.key >> shift) & RADIX_MASK]++] = item;
				}
			};

		radixPass(0, source, target, counts[0]);
		radixPass(8, target, source, counts[1]);
		radixPass(16, source, target, counts[2]);
		radixPass(24, target, source, counts[3]);

		// Separate from the last radix pass for performance.
		ObjectDenseIndex* ECSTASY_RESTRICT outIndexPtr = colliderIndices.data();
		for (uint32_t i = 0; i < count; i++)
		{
			const PackedIndex item = source[i];
			outIndexPtr[i] = item.colliderIndex;
			codePtr[i] = item.key;
		}
	}

	// Top-down split on the highest differing Morton bit of the node's first and last code.
	// Equal codes fall back to a median split.
	uint32_t BvhTree::buildNodes(uint32_t count, const uint32_t* mortonCodePtr)
	{
		TRACY_SCOPE_N("Build nodes");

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
		TRACY_SCOPE_N("Fit bvh nodes");

		const auto minMaxBlendMask = Simd::simdToMask(Simd::as<RealV4>(
			Simd::set<RealIntV4::ValueType, RealIntV4::bits>(-1, 0, -1, 0)
		));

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
			// Writing the whole range at once is faster than padding each leaf.
			TRACY_SCOPE_N("Dead writes");

			const size_t totalReals = leafAABBs.minX.size() * BvhNode::KD_LEAF_SIZE;

			const RealV deadMinV(DEAD_MIN);
			const RealV deadMaxV(DEAD_MAX);

			Real* minXPtr = reinterpret_cast<Real*>(leafAABBs.minX.data());
			Real* maxXPtr = reinterpret_cast<Real*>(leafAABBs.maxX.data());
			Real* minYPtr = reinterpret_cast<Real*>(leafAABBs.minY.data());
			Real* maxYPtr = reinterpret_cast<Real*>(leafAABBs.maxY.data());
			for (size_t i = 0; i < totalReals; i += RealV::lanes)
			{
				Simd::store(minXPtr + i, deadMinV);
				Simd::store(maxXPtr + i, deadMaxV);
				Simd::store(minYPtr + i, deadMinV);
				Simd::store(maxYPtr + i, deadMaxV);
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

				const RealV4 leftV = Simd::loadu<RealV4::ValueType, RealV4::bits>(&left.minX);
				const RealV4 rightV = Simd::loadu<RealV4::ValueType, RealV4::bits>(&right.minX);
				const auto minV = Simd::min(leftV, rightV);
				const auto maxV = Simd::max(leftV, rightV);
				const auto result = Simd::blendv(minV, maxV, minMaxBlendMask);
				Simd::storeu(&node.minX, result);
				sum += (node.maxX - node.minX) + (node.maxY - node.minY);
				continue;
			}

			// Leaf: copy collider AABBs into the leaf SoA and merge them.
			Real* ECSTASY_RESTRICT leafMinXPtr = reinterpret_cast<Real*>(leafAABBs.minX.data() + node.leafIndex);
			Real* ECSTASY_RESTRICT leafMaxXPtr = reinterpret_cast<Real*>(leafAABBs.maxX.data() + node.leafIndex);
			Real* ECSTASY_RESTRICT leafMinYPtr = reinterpret_cast<Real*>(leafAABBs.minY.data() + node.leafIndex);
			Real* ECSTASY_RESTRICT leafMaxYPtr = reinterpret_cast<Real*>(leafAABBs.maxY.data() + node.leafIndex);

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

				uint32_t k = 0;
				for (; k + RealV4::lanes <= nodeRange; k += RealV4::lanes)
				{
					const I32V4 colliderIndex = Simd::loadu<I32V4::ValueType, I32V4::bits>(reinterpret_cast<const int32_t*>(indicesPtr) + nodeStart + k);

					const RealV4 bodyMinX = Simd::gather<RealV4::ValueType, RealV4::bits, I32V4::bits>(bodyMinXPtr, colliderIndex);
					const RealV4 bodyMaxX = Simd::gather<RealV4::ValueType, RealV4::bits, I32V4::bits>(bodyMaxXPtr, colliderIndex);
					const RealV4 bodyMinY = Simd::gather<RealV4::ValueType, RealV4::bits, I32V4::bits>(bodyMinYPtr, colliderIndex);
					const RealV4 bodyMaxY = Simd::gather<RealV4::ValueType, RealV4::bits, I32V4::bits>(bodyMaxYPtr, colliderIndex);

					Simd::storeu(leafMinXPtr + k, bodyMinX);
					Simd::storeu(leafMaxXPtr + k, bodyMaxX);
					Simd::storeu(leafMinYPtr + k, bodyMinY);
					Simd::storeu(leafMaxYPtr + k, bodyMaxY);

					nodeMinX = Simd::min(nodeMinX, bodyMinX);
					nodeMaxX = Simd::max(nodeMaxX, bodyMaxX);
					nodeMinY = Simd::min(nodeMinY, bodyMinY);
					nodeMaxY = Simd::max(nodeMaxY, bodyMaxY);
				}
				node.minX = Simd::horizontalMin(nodeMinX);
				node.maxX = Simd::horizontalMax(nodeMaxX);
				node.minY = Simd::horizontalMin(nodeMinY);
				node.maxY = Simd::horizontalMax(nodeMaxY);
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
		if (isRebuild)
		{
			baselinePerimeterSum = sum;
		}
	}
}