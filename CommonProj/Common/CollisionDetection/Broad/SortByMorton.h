#pragma once
#include "Common/Types/Dense.h"
#include "Common/ScratchStorage/ScratchPool.h"

#include <type_traits>

namespace PS_AGONY_COMMON::BroadPhaseInternal::SortByMorton
{
	template<typename T>
	concept MortonCodeType =
		std::same_as<T, uint32_t> || std::same_as<T, uint64_t>;

	template<MortonCodeType MortonCode>
	void radix8(
		ScratchPool& scratchPool,
		IndexRange colliderRange,
		MortonCode* ECSTASY_RESTRICT mortonCodePtr,
		DenseIndex* ECSTASY_RESTRICT outIndexPtr
	)
	{
		constexpr uint32_t RADIX_BITS = 8;
		constexpr uint32_t RADIX_SIZE = 1u << RADIX_BITS;
		constexpr uint32_t RADIX_MASK = RADIX_SIZE - 1u;
		constexpr uint32_t RADIX_PASSES = sizeof(MortonCode);

		const uint32_t count = colliderRange.size();

		ScratchSpan<MortonCode> keyScratch = scratchPool.acquireSpan<MortonCode>(count);
		ScratchSpan<DenseIndex> indexScratch = scratchPool.acquireSpan<DenseIndex>(count);

		MortonCode* ECSTASY_RESTRICT keySource = mortonCodePtr;
		MortonCode* ECSTASY_RESTRICT keyTarget = keyScratch.data();

		DenseIndex* ECSTASY_RESTRICT indexSource = outIndexPtr;
		DenseIndex* ECSTASY_RESTRICT indexTarget = indexScratch.data();

		// Initialize indices using the actual collider range.
		for (uint32_t i = 0; i < count; i++)
			indexSource[i] = colliderRange.begin + i;

		alignas(64) uint32_t counts[RADIX_PASSES][RADIX_SIZE] = {};

		for (uint32_t i = 0; i < count; i++)
		{
			const MortonCode key = keySource[i];

			for (uint32_t pass = 0; pass < RADIX_PASSES; pass++)
				counts[pass][(key >> (pass * RADIX_BITS)) & RADIX_MASK]++;
		}

		auto radixPass = [&](
			uint32_t shift,
			const MortonCode* ECSTASY_RESTRICT srcKeys,
			const DenseIndex* ECSTASY_RESTRICT srcIndices,
			MortonCode* ECSTASY_RESTRICT dstKeys,
			DenseIndex* ECSTASY_RESTRICT dstIndices,
			uint32_t* ECSTASY_RESTRICT countSegment)
			{
				uint32_t sum = 0;
				for (uint32_t i = 0; i < RADIX_SIZE; i++)
				{
					const uint32_t bucketCount = countSegment[i];
					countSegment[i] = sum;
					sum += bucketCount;
				}

				for (uint32_t i = 0; i < count; i++)
				{
					const MortonCode key = srcKeys[i];
					const uint32_t bucket = (key >> shift) & RADIX_MASK;
					const uint32_t dstIndex = countSegment[bucket]++;

					dstKeys[dstIndex] = key;
					dstIndices[dstIndex] = srcIndices[i];
				}
			};

		for (uint32_t pass = 0; pass < RADIX_PASSES; pass++)
		{
			radixPass(
				pass * RADIX_BITS,
				keySource,
				indexSource,
				keyTarget,
				indexTarget,
				counts[pass]);

			MortonCode* ECSTASY_RESTRICT tmpKeys = keySource;
			keySource = keyTarget;
			keyTarget = tmpKeys;

			DenseIndex* ECSTASY_RESTRICT tmpIndices = indexSource;
			indexSource = indexTarget;
			indexTarget = tmpIndices;
		}

		for (uint32_t i = 0; i < count; i++)
		{
			mortonCodePtr[i] = keySource[i];
			outIndexPtr[i] = indexSource[i];
		}
	}

	template<MortonCodeType MortonCode>
	void packedRadix8(
		ScratchPool& scratchPool,
		IndexRange colliderRange,
		MortonCode* ECSTASY_RESTRICT mortonCodePtr,
		DenseIndex* ECSTASY_RESTRICT outIndexPtr
	)
	{
		struct PackedIndex
		{
			MortonCode key;
			DenseIndex colliderIndex;
		};

		constexpr uint32_t RADIX_BITS = 8;
		constexpr uint32_t RADIX_SIZE = 1u << RADIX_BITS;
		constexpr uint32_t RADIX_MASK = RADIX_SIZE - 1u;
		constexpr uint32_t RADIX_PASSES = sizeof(MortonCode);

		const uint32_t count = colliderRange.size();

		ScratchSpan<PackedIndex> packedSource = scratchPool.acquireSpan<PackedIndex>(count);
		ScratchSpan<PackedIndex> packedTarget = scratchPool.acquireSpan<PackedIndex>(count);

		PackedIndex* ECSTASY_RESTRICT source = packedSource.data();
		PackedIndex* ECSTASY_RESTRICT target = packedTarget.data();

		for (uint32_t i = 0; i < count; i++)
		{
			source[i].key = mortonCodePtr[i];
			source[i].colliderIndex = colliderRange.begin + i;
		}

		alignas(64) uint32_t counts[RADIX_PASSES][RADIX_SIZE] = {};

		for (uint32_t i = 0; i < count; i++)
		{
			const MortonCode key = source[i].key;

			for (uint32_t pass = 0; pass < RADIX_PASSES; pass++)
				counts[pass][(key >> (pass * RADIX_BITS)) & RADIX_MASK]++;
		}

		auto radixPass = [&](
			uint32_t shift,
			const PackedIndex* ECSTASY_RESTRICT src,
			PackedIndex* ECSTASY_RESTRICT dst,
			uint32_t* ECSTASY_RESTRICT countSegment)
			{
				uint32_t sum = 0;
				for (uint32_t i = 0; i < RADIX_SIZE; i++)
				{
					const uint32_t bucketCount = countSegment[i];
					countSegment[i] = sum;
					sum += bucketCount;
				}

				for (uint32_t i = 0; i < count; i++)
				{
					const PackedIndex item = src[i];
					dst[countSegment[(item.key >> shift) & RADIX_MASK]++] = item;
				}
			};

		PackedIndex* src = source;
		PackedIndex* dst = target;

		for (uint32_t pass = 0; pass < RADIX_PASSES; pass++)
		{
			radixPass(pass * RADIX_BITS, src, dst, counts[pass]);

			PackedIndex* tmp = src;
			src = dst;
			dst = tmp;
		}

		for (uint32_t i = 0; i < count; i++)
		{
			const PackedIndex item = src[i];
			outIndexPtr[i] = item.colliderIndex;
			mortonCodePtr[i] = item.key;
		}
	}
}