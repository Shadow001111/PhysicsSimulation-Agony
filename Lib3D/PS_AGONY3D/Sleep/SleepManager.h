#pragma once
#include "PS_AGONY3D/Objects/ObjectStorage.h"
#include "Common/Sleep/SleepIslands.h"

#include "Common/MemoryUsageTracking.h"
#include "PS_AGONY3D/Interactivity/BodyHolder.h"

#include <cstdint>
#include <span>
#include <vector>

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	// Puts islands to sleep and wakes them, moving their bodies, colliders and constraints between groups.
	class SleepManager
	{
		ObjectStorage& objectStorage;
		ConstraintStorage& constraintStorage;

		SleepIslands sleepIslands;

		std::vector<DenseIndex> wakeScratch;
		std::vector<uint32_t> wakeIdScratch;

		// Set by sleepBody, cleared by consumeSleptFlag.
		bool sleptSincePass = false;
	public:
		SleepManager(ObjectStorage& objectStorage, ConstraintStorage& constraintStorage) noexcept :
			objectStorage(objectStorage),
			constraintStorage(constraintStorage)
		{
		}

		SleepManager(const SleepManager&) = delete;
		SleepManager& operator=(const SleepManager&) = delete;

		// Wakes the body's whole sleeping island, which changes body and collider indices.
		// Returns the new body index. No-op if the body is not sleeping.
		// Not safe for callbacks or during solving.
		DenseIndex wakeBody(DenseIndex bodyIndex);

		// Wakes every sleeping body.
		void wakeAllBodies();

		// Wakes the given sleeping islands (ids >= 2, any order, duplicates and dead ids are skipped).
		// Cost is proportional to the woken bodies only.
		void wakeSleepIslands(std::span<const uint32_t> sortedUniqueIds);

		// Wakes the sleeping islands of every body in the contacts. Contact needs colliderA and colliderB handles.
		template<class ContactRange>
		void wakeIslandsOfContacts(const ContactRange& contacts)
		{
			const IndexRange sleeping = objectStorage.bodies.range(BodyGroup::Sleeping);
			if (sleeping.empty())
			{
				return;
			}

			const DenseIndex* const bodyIndexPtr = objectStorage.colliders.bodyIndex.data();
			const uint32_t* const sleepIdPtr = objectStorage.bodies.sleepIslandId.data();

			wakeIdScratch.clear();
			for (const auto& contact : contacts)
			{
				const DenseIndex firstBody = bodyIndexPtr[objectStorage.colliders.handles.indexOfUnchecked(contact.colliderA)];
				const DenseIndex secondBody = bodyIndexPtr[objectStorage.colliders.handles.indexOfUnchecked(contact.colliderB)];

				if (firstBody - sleeping.begin < sleeping.size())
				{
					pushWakeId(sleepIdPtr[firstBody]);
				}
				if (secondBody - sleeping.begin < sleeping.size())
				{
					pushWakeId(sleepIdPtr[secondBody]);
				}
			}
			wakeCollectedIslandIds();
		}

		// Advances sleep timers of Dynamic bodies and sleeps every island whose bodies are all quiet long enough.
		// Islands containing held bodies stay awake.
		void updateSleeping(
			ScratchPool& scratchPool,
			float deltaTime, Real speedThreshold, float sleepTimeThreshold,
			uint32_t islandCount, const Interactivity::BodyHolder& holder
		);

		// Island ids woken since the last call, in wake order. Also releases the ids for reuse, so the caller must
		// consume the list (clear the island's stored data) before the next sleep pass. Reused by the next call.
		std::span<const uint32_t> takeWokenIslandIds();
		bool hasWokenIslands() const noexcept;

		// True if any body was put to sleep since the last call (its contact data has to be stashed). Clears the flag.
		bool consumeSleptFlag() noexcept;

		void collectSleepMemoryUsage(MemoryUsageTracking& memoryTracking, uint32_t parentNodeIndex) const noexcept;
	private:
		void pushWakeId(uint32_t islandId)
		{
			if (wakeIdScratch.empty() || wakeIdScratch.back() != islandId)
			{
				wakeIdScratch.push_back(islandId);
			}
		}

		// Moves one member of an island to sleep. Every member of the island must be moved.
		void sleepBody(DenseIndex bodyIndex, uint32_t sleepIslandId);
		// Wakes exactly one body (no island logic). Returns its new index.
		DenseIndex wakeOne(DenseIndex bodyIndex);
		// Wakes the islands in wakeIdScratch (duplicates are skipped).
		void wakeCollectedIslandIds();
	};
}
