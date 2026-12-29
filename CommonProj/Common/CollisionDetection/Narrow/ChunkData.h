#include "Common/ScratchStorage/ScratchPool.h"

#include <atomic>

namespace PS_AGONY_COMMON::NarrowPhaseInternal
{
	template<typename CollisionData>
	struct alignas(64) ChunkData
	{
		AppendBuffer<CollisionData> results;
		alignas(64) std::atomic<bool> finished{ false };

		ChunkData() = default;
		ChunkData(const ChunkData&) = delete;
		ChunkData& operator=(const ChunkData&) = delete;

		ChunkData(ChunkData&& other) noexcept :
			results(std::move(other.results))
		{
		}
	};
}