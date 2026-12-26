#include "SleepManager.h"
#include "SleepDetector.h"

#include "Common/Profiling/TracyProfiler.h"

#include <algorithm>

namespace PS_AGONY3D
{
	namespace
	{
		// 'ascendingIndices' must be sorted ascending. Visits the body nearest the Dynamic/Sleeping boundary first,
		// because each adjacent move swaps with the boundary-side body of the source group.
		template<bool TO_SLEEP, class Function>
		void forEachNearestBoundaryFirst(std::span<const DenseIndex> ascendingIndices, Function&& function)
		{
			constexpr bool DESCENDING = TO_SLEEP == SLEEPING_AFTER_DYNAMIC;
			if constexpr (DESCENDING)
			{
				for (size_t position = ascendingIndices.size(); position-- > 0;)
				{
					function(ascendingIndices[position]);
				}
			}
			else
			{
				for (const DenseIndex index : ascendingIndices)
				{
					function(index);
				}
			}
		}
	}

	void SleepManager::sleepBody(DenseIndex bodyIndex, uint32_t sleepIslandId)
	{
		objectStorage.bodies.sleepIslandId[bodyIndex] = sleepIslandId;

		// preUpdate no longer refreshes render-old values for this body.
		objectStorage.bodies.renderOldCom[bodyIndex] = objectStorage.bodies.com[bodyIndex];
		objectStorage.bodies.renderOldRotation[bodyIndex] = objectStorage.bodies.rotation[bodyIndex];

		bodyIndex = objectStorage.moveBodyToGroup(bodyIndex, BodyGroup::Sleeping);

		objectStorage.moveBodyColliders(bodyIndex, BodyGroup::Sleeping);

		constraintStorage.moveBodyConstraints(objectStorage.bodies, bodyIndex, ConstraintGroup::Sleeping);

		sleepIslands.addMember(sleepIslandId, objectStorage.bodies.handleAtUnchecked(bodyIndex));
		sleptSincePass = true;
	}

	DenseIndex SleepManager::wakeOne(DenseIndex bodyIndex)
	{
		if (!objectStorage.bodies.inGroup(bodyIndex, BodyGroup::Sleeping)) [[unlikely]]
		{
			return bodyIndex;
		}

		objectStorage.bodies.sleepingTimer[bodyIndex] = 0.0f;

		bodyIndex = objectStorage.moveBodyToGroup(bodyIndex, BodyGroup::Dynamic);

		objectStorage.moveBodyColliders(bodyIndex, BodyGroup::Dynamic);

		constraintStorage.moveBodyConstraints(objectStorage.bodies, bodyIndex, ConstraintGroup::Active);

		return bodyIndex;
	}

	DenseIndex SleepManager::wakeBody(DenseIndex bodyIndex)
	{
		if (!objectStorage.bodies.inGroup(bodyIndex, BodyGroup::Sleeping)) [[unlikely]]
		{
			return bodyIndex;
		}

		// Other members move too, so track this body by handle.
		const uint32_t islandId = objectStorage.bodies.sleepIslandId[bodyIndex];
		const Handle handle = objectStorage.bodies.handleAtUnchecked(bodyIndex);
		wakeSleepIslands(std::span<const uint32_t>(&islandId, 1));
		return objectStorage.bodies.indexOfUnchecked(handle);
	}

	void SleepManager::wakeSleepIslands(std::span<const uint32_t> islandIds)
	{
		if (islandIds.empty() || objectStorage.bodies.range(BodyGroup::Sleeping).empty())
		{
			return;
		}

		wakeScratch.clear();
		for (const uint32_t islandId : islandIds)
		{
			const std::span<const Handle> members = sleepIslands.findMembers(islandId);
			if (members.empty())
			{
				continue; // Unknown or duplicate id.
			}

			for (const Handle handle : members)
			{
				wakeScratch.push_back(objectStorage.bodies.indexOfUnchecked(handle));
			}
			sleepIslands.release(islandId);
		}

		// Indices are resolved once and ordered, so each move swaps only with the boundary-side body.
		std::sort(wakeScratch.begin(), wakeScratch.end());
		forEachNearestBoundaryFirst<false>(wakeScratch, [this](DenseIndex index)
			{
				wakeOne(index);
			});
	}

	void SleepManager::wakeAllBodies()
	{
		if (objectStorage.bodies.range(BodyGroup::Sleeping).empty())
		{
			return;
		}

		wakeIdScratch.clear();
		sleepIslands.appendLiveIds(wakeIdScratch);
		wakeSleepIslands(wakeIdScratch);
	}

	void SleepManager::wakeCollectedIslandIds()
	{
		if (wakeIdScratch.empty())
		{
			return;
		}
		wakeSleepIslands(wakeIdScratch);
	}

	void SleepManager::updateSleeping(
		ScratchPool& scratchPool,
		float deltaTime, Real speedThreshold, float sleepTimeThreshold,
		uint32_t islandCount, const Interactivity::BodyHolder& holder
	)
	{
		TRACY_SCOPE_N("Update sleeping");

		SleepDetector::Result result = SleepDetector::findSleepyBodies(
			scratchPool, objectStorage.bodies, deltaTime, speedThreshold, sleepTimeThreshold, islandCount, holder, sleepIslands
		);

		if (result.sleepyBodies.data() == nullptr || result.sleepyBodies.empty())
		{
			return;
		}

		forEachNearestBoundaryFirst<true>(result.sleepyBodies, [this, &result](DenseIndex index)
			{
				sleepBody(index, result.getSleepIslandId(objectStorage.bodies.islandId[index]));
			});
	}

	std::span<const uint32_t> SleepManager::takeWokenIslandIds()
	{
		return sleepIslands.takeWokenIds();
	}

	bool SleepManager::hasWokenIslands() const noexcept
	{
		return sleepIslands.hasWokenIds();
	}

	bool SleepManager::consumeSleptFlag() noexcept
	{
		const bool slept = sleptSincePass;
		sleptSincePass = false;
		return slept;
	}

	void SleepManager::collectSleepMemoryUsage(MemoryUsageTracking& memoryTracking, uint32_t parentNodeIndex) const noexcept
	{
		const uint32_t rootNode = memoryTracking.createNode("SleepManager", 0, parentNodeIndex);

		memoryTracking.createNode("Wake scratch", getVectorMemoryUsage(wakeScratch), rootNode);
		memoryTracking.createNode("Wake id scratch", getVectorMemoryUsage(wakeIdScratch), rootNode);
		memoryTracking.createNode("Sleep islands", sleepIslands.getMemoryUsage(), rootNode);
	}
}
