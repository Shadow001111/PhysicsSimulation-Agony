#pragma once
#include "PS_AGONY2D/Objects/ObjectStorage.h"
#include "SleepDetector.h"
#include "SleepIslands.h"

#include "PS_AGONY2D/MemoryUsageTracking.h"
#include "PS_AGONY2D/Interactivity/BodyHolder.h"

#include <cstdint>
#include <span>
#include <vector>

namespace PS_AGONY2D
{
	// Puts islands to sleep and wakes them, moving their bodies, colliders and constraints between groups.
	class SleepManager
	{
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
		ObjectDenseIndex wakeBody(ObjectDenseIndex bodyIndex);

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
			if (sleeping.empty()) return;

			const ObjectDenseIndex* const bodyIndexPtr = objectStorage.colliders.bodyIndex.data();
			const uint32_t* const sleepIdPtr = objectStorage.bodies.sleepIslandId.data();

			wakeIdScratch.clear();
			for (const auto& contact : contacts)
			{
				const ObjectDenseIndex bodyA = bodyIndexPtr[objectStorage.colliders.handles.indexOfUnchecked(contact.colliderA)];
				const ObjectDenseIndex bodyB = bodyIndexPtr[objectStorage.colliders.handles.indexOfUnchecked(contact.colliderB)];

				if (bodyA - sleeping.begin < sleeping.size())
				{
					pushWakeId(sleepIdPtr[bodyA]);
				}
				if (bodyB - sleeping.begin < sleeping.size())
				{
					pushWakeId(sleepIdPtr[bodyB]);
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
		ObjectStorage& objectStorage;
		ConstraintStorage& constraintStorage;

		SleepIslands sleepIslands;

		std::vector<ObjectDenseIndex> wakeScratch;
		std::vector<uint32_t> wakeIdScratch;

		// Set by sleepBody, cleared by consumeSleptFlag.
		bool sleptSincePass = false;

		void pushWakeId(uint32_t islandId)
		{
			if (wakeIdScratch.empty() || wakeIdScratch.back() != islandId)
			{
				wakeIdScratch.push_back(islandId);
			}
		}

		// Moves one member of an island to sleep. Every member of the island must be moved.
		void sleepBody(ObjectDenseIndex bodyIndex, uint32_t sleepIslandId);
		// Wakes exactly one body (no island logic). Returns its new index.
		ObjectDenseIndex wakeOne(ObjectDenseIndex bodyIndex);
		// Wakes the islands in wakeIdScratch (duplicates are skipped).
		void wakeCollectedIslandIds();
	};
}
