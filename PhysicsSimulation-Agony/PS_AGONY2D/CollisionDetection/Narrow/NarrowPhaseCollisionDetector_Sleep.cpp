#include "NarrowPhaseCollisionDetector.h"
#include "Constants.h"

#include "PS_AGONY2D/Profiling/TracyProfiler.h"
#include "Ecstasy/Core/Portability.h"

#include <algorithm>

namespace PS_AGONY2D
{
	void NarrowPhaseCollisionDetector::sleepContactData(IndexRange sleepingBodies)
	{
		TRACY_SCOPE_N("Sleep contact data");

		if (sleepingBodies.empty() || previousCollisionArray->empty())
		{
			return;
		}

		const HandleTable& handles = *colliders.handles;
		const ObjectDenseIndex* ECSTASY_RESTRICT colliderBody = colliders.bodyIndex;
		const ObjectDenseIndex* ECSTASY_RESTRICT sleepIslandIdPtr = bodies.sleepIslandId;
		const uint32_t sleepBegin = static_cast<uint32_t>(sleepingBodies.begin);
		const uint32_t sleepSize = static_cast<uint32_t>(sleepingBodies.size());

		// Single stable compaction pass: preserves order. Manifolds of deleted colliders are dropped.
		CollisionData* ECSTASY_RESTRICT data = previousCollisionArray->data();
		const size_t count = previousCollisionArray->size();
		size_t writeIndex = 0;
		for (size_t readIndex = 0; readIndex < count; readIndex++)
		{
			const CollisionData& collision = data[readIndex];

			const uint32_t indexA = handles.indexOf(collision.colliderA);
			const uint32_t indexB = handles.indexOf(collision.colliderB);
			if ((indexA == Handle::NULL_DENSE_INDEX) || (indexB == Handle::NULL_DENSE_INDEX))
			{
				continue;
			}

			// Unsigned wrap rejects bodies below the range as well.
			const uint32_t bodyA = colliderBody[indexA];
			const uint32_t bodyB = colliderBody[indexB];
			uint32_t islandId = 0;
			if (bodyA - sleepBegin < sleepSize)
			{
				islandId = sleepIslandIdPtr[bodyA];
			}
			else if (bodyB - sleepBegin < sleepSize)
			{
				islandId = sleepIslandIdPtr[bodyB];
			}

			if (islandId != 0)
			{
				const size_t islandSlot = size_t(islandId) - FIRST_SLEEP_ISLAND_ID;
				if (islandSlot >= islandManifolds.size()) [[unlikely]]
				{
					islandManifolds.resize(islandSlot + 1);
				}
				islandManifolds[islandSlot].push_back(collision);
				continue;
			}
			if (writeIndex != readIndex)
			{
				data[writeIndex] = collision;
			}
			writeIndex++;
		}

		if (writeIndex != count)
		{
			previousCollisionArray->resize(writeIndex);
			contactCacheDirty = true;
		}
	}

	void NarrowPhaseCollisionDetector::wakeContactData(ScratchPool& scratchPool, std::span<const uint32_t> islandIds)
	{
		TRACY_SCOPE_N("Wake contact data");

		size_t storedCount = 0;
		for (const uint32_t islandId : islandIds)
		{
			const size_t islandSlot = size_t(islandId) - FIRST_SLEEP_ISLAND_ID; // id < FIRST wraps and fails the bound check.
			if (islandSlot < islandManifolds.size()) [[likely]]
			{
				storedCount += islandManifolds[islandSlot].size();
			}
		}
		if (storedCount == 0)
		{
			return;
		}

		// Stage the woken islands' manifolds (in the given island order: deterministic). Deleted colliders are dropped.
		TypedScratch<CollisionData> stagingScratch = scratchPool.acquire<CollisionData>(storedCount);
		CollisionData* ECSTASY_RESTRICT staged = stagingScratch.data();
		size_t stagedCount = 0;
		for (const uint32_t islandId : islandIds)
		{
			const size_t islandSlot = size_t(islandId) - FIRST_SLEEP_ISLAND_ID;
			if (islandSlot >= islandManifolds.size()) [[unlikely]]
			{
				continue;
			}

			std::vector<CollisionData>& stored = islandManifolds[islandSlot];
			for (const CollisionData& collision : stored)
			{
				if (isAlive(collision))
				{
					staged[stagedCount++] = collision;
				}
			}
			stored.clear();
		}

		if (stagedCount == 0)
		{
			scratchPool.giveBack(stagingScratch);
			return;
		}

		// Small table over the staged pair keys. Duplicate pairs: the first one wins, the rest are dropped.
		TypedScratch<uint8_t> consumedScratch = scratchPool.acquire<uint8_t>(stagedCount);
		uint8_t* ECSTASY_RESTRICT consumed = consumedScratch.data();
		std::fill_n(consumed, stagedCount, uint8_t(0));

		ScratchContactCache wakeCache{ acquireDynamicScratch<ContactCacheSlot>(
			scratchPool, ScratchContactCache::slotCountFor(stagedCount)) };
		wakeCache.reset(stagedCount);

		for (size_t i = 0; i < stagedCount; i++)
		{
			const uint64_t key = makePairKey(staged[i].colliderA, staged[i].colliderB);
			if (wakeCache.find(key) == ScratchContactCache::NONE)
			{
				wakeCache.insert(key, uint32_t(i));
			}
			else
			{
				consumed[i] = 1;
			}
		}

		// One read-only pass over this frame's manifolds: pairs generated this frame keep their fresh geometry and
		// take the stored impulses. A flipped collider order means different normal and ids: nothing to take.
		CollisionData* ECSTASY_RESTRICT currentPtr = previousCollisionArray->data();
		const size_t currentCount = previousCollisionArray->size();
		for (size_t i = 0; i < currentCount; i++)
		{
			CollisionData& current = currentPtr[i];
			const uint32_t stagedIndex = wakeCache.find(makePairKey(current.colliderA, current.colliderB));
			if (stagedIndex == ScratchContactCache::NONE)
			{
				continue;
			}

			consumed[stagedIndex] = 1;
			const CollisionData& saved = staged[stagedIndex];
			if (current.colliderA != saved.colliderA || current.colliderB != saved.colliderB)
			{
				continue;
			}

			for (uint32_t contact = 0; contact < current.contactCount; contact++)
			{
				for (uint32_t savedContact = 0; savedContact < saved.contactCount; savedContact++)
				{
					if (current.contactIds[contact] == saved.contactIds[savedContact])
					{
						current.persistentContactData[contact] = saved.persistentContactData[savedContact];
						break;
					}
				}
			}
		}

		// Not generated this frame (partner static, or broad phase skipped the pair): restore the whole manifold.
		for (size_t i = 0; i < stagedCount; i++)
		{
			if (consumed[i])
			{
				continue;
			}
			previousCollisionArray->push_back(staged[i]);
			contactCacheDirty = true;
		}

		scratchPool.giveBack(wakeCache.slots.buffer());
		scratchPool.giveBack(consumedScratch);
		scratchPool.giveBack(stagingScratch);
	}

	void NarrowPhaseCollisionDetector::takeContactsOfColliders(
		ScratchPool& scratchPool,
		std::span<const Handle> colliderHandles,
		std::vector<uint32_t>& outSleepIslandIds,
		std::vector<Handle>& outAwakePartners)
	{
		if (colliderHandles.empty())
		{
			return;
		}

		uint32_t maxSlot = 0;
		for (const Handle handle : colliderHandles)
		{
			maxSlot = std::max(maxSlot, handle.slot);
		}

		const size_t maskSize = size_t(maxSlot) + 1;
		TypedScratch<uint8_t> editedColliderMask = scratchPool.acquire<uint8_t>(maskSize);

		uint8_t* ECSTASY_RESTRICT maskPtr = editedColliderMask.data();
		std::fill_n(maskPtr, maskSize, uint8_t(0));
		for (const Handle handle : colliderHandles)
		{
			maskPtr[handle.slot] = 1;
		}

		const auto isEdited = [maskPtr, maskSize](Handle handle) noexcept
			{
				return size_t(handle.slot) < maskSize && maskPtr[handle.slot] != 0;
			};

		for (size_t islandSlot = 0; islandSlot < islandManifolds.size(); islandSlot++)
		{
			std::vector<CollisionData>& stored = islandManifolds[islandSlot];
			size_t writeIndex = 0;
			const size_t count = stored.size();
			for (size_t readIndex = 0; readIndex < count; readIndex++)
			{
				if (isEdited(stored[readIndex].colliderA) || isEdited(stored[readIndex].colliderB))
				{
					continue;
				}
				if (writeIndex != readIndex)
				{
					stored[writeIndex] = stored[readIndex];
				}
				writeIndex++;
			}
			if (writeIndex == count)
			{
				continue;
			}

			stored.erase(stored.begin() + writeIndex, stored.end());
			outSleepIslandIds.push_back(static_cast<uint32_t>(islandSlot + FIRST_SLEEP_ISLAND_ID));
		}

		for (const CollisionData& collision : *previousCollisionArray)
		{
			const bool editedA = isEdited(collision.colliderA);
			const bool editedB = isEdited(collision.colliderB);
			if (editedA == editedB)
			{
				continue;
			}
			outAwakePartners.push_back(editedA ? collision.colliderB : collision.colliderA);
		}

		scratchPool.giveBack(editedColliderMask);
	}
}