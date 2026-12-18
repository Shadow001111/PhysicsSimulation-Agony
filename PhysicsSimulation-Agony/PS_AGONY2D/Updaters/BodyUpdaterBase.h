#pragma once
#include "PS_AGONY2D/HandleTable.h"
#include "PS_AGONY2D/Objects/SoA/BodySoA.h"
#include "PS_AGONY2D/Types/Types.h"

#include <algorithm>
#include <span>
#include <vector>

namespace PS_AGONY2D
{
	class Simulation;

	struct UpdaterContext
	{
		BodySoA& bodies;
		const Simulation& simulation;
		std::span<const ObjectDenseIndex> targets; // Live dynamic bodies, valid for this call only.
		Real deltaTime;
	};

	class BodyUpdaterBase
	{
		friend class UpdaterManager;
		CacheLineAlignedVector<Handle> targets;
	public:
		virtual ~BodyUpdaterBase() = default;

		// Called once per physics step, after velocity integration and before constraint solving.
		// Skipped when no target is a live dynamic body.
		virtual void update(const UpdaterContext& context) = 0;

		// Duplicates are applied twice. Stale handles are dropped lazily.
		void addTarget(Handle body) { targets.push_back(body); }

		void removeTarget(Handle body)
		{
			const auto it = std::find(targets.begin(), targets.end(), body);
			if (it == targets.end()) return;
			*it = targets.back();
			targets.pop_back();
		}

		void clearTargets() noexcept { targets.clear(); }

		std::span<const Handle> getTargets() const noexcept { return targets; }

		size_t getTargetsCapacity() const noexcept { return targets.capacity(); }
	};
}
