#pragma once
#include "PS_AGONY3D/Updaters/UpdaterBase.h"

#include <algorithm>
#include <span>

namespace PS_AGONY3D
{
	struct TargetUpdaterContext
	{
		BodySoA& bodies;
		const Simulation& simulation;
		std::span<const DenseIndex> targets; // Live dynamic bodies, valid for this call only.
		Real deltaTime;
	};

	class TargetUpdaterBase : public UpdaterBase
	{
		CacheLineAlignedVector<Handle> targets;
	public:
		// Called once per phase run, even when there are no live dynamic targets.
		virtual void update(const TargetUpdaterContext& context) = 0;

		// Duplicates are applied twice. Stale handles are dropped lazily.
		void addTarget(Handle body)
		{
			targets.push_back(body);
		}

		void removeTarget(Handle body)
		{
			const auto found = std::find(targets.begin(), targets.end(), body);
			if (found == targets.end())
			{
				return;
			}
			*found = targets.back();
			targets.pop_back();
		}

		void clearTargets() noexcept
		{
			targets.clear();
		}

		std::span<const Handle> getTargets() const noexcept
		{
			return targets;
		}

		size_t getTargetsCapacity() const noexcept
		{
			return targets.capacity();
		}

		size_t getExtraMemoryUsage() const noexcept override
		{
			return targets.capacity() * sizeof(Handle);
		}

		TargetUpdaterBase* asTarget() noexcept override
		{
			return this;
		}
	private:
		void execute(const UpdaterRunData& runData) final
		{
			CacheLineAlignedVector<DenseIndex>& resolvedTargets = runData.resolvedTargets;
			resolvedTargets.clear();
			for (size_t targetIndex = 0; targetIndex < targets.size();)
			{
				const DenseIndex bodyIndex = runData.bodies.indexOf(targets[targetIndex]);
				if (bodyIndex == Handle::NULL_DENSE_INDEX)
				{
					targets[targetIndex] = targets.back();
					targets.pop_back();
					continue;
				}
				if (bodyIndex - runData.dynamicRange.begin < runData.dynamicRange.size())
				{
					resolvedTargets.push_back(bodyIndex);
				}
				targetIndex++;
			}
			update({ runData.bodies, runData.simulation, resolvedTargets, runData.deltaTime });
		}
	};
}
