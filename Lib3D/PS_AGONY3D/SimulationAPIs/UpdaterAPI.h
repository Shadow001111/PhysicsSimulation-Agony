#pragma once
#include "PS_AGONY3D/SimulationImpl/UpdaterManager.h"

namespace PS_AGONY3D
{
	class UpdaterAPI
	{
		UpdaterManager& updaterManager;
	public:
		explicit UpdaterAPI(UpdaterManager& updaterManager) noexcept :
			updaterManager(updaterManager)
		{
		}

		UpdaterAPI(const UpdaterAPI&) = delete;
		UpdaterAPI& operator=(const UpdaterAPI&) = delete;

		// Returns the handle immediately. The updater first runs after the next flush.
		// Warning: updaters run with the control status of the library (see ControlStatus.h), not of the caller.
		template<class T, class... Args>
		Handle create(UpdaterPhase phase, int32_t priority, Args&&... args)
		{
			return updaterManager.create<T>(phase, priority, std::forward<Args>(args)...);
		}

		// Deferred. Stale handle: no-op.
		void destroy(Handle updater) { updaterManager.destroy(updater); }

		void setEnabled(Handle updater, bool enabled) noexcept { updaterManager.setEnabled(updater, enabled); }

		// Larger runs first. Equal priorities run in creation order.
		void setPriority(Handle updater, int32_t priority) noexcept { updaterManager.setPriority(updater, priority); }

		bool isValid(Handle updater) const noexcept { return updaterManager.isValid(updater); }

		// Unchecked downcast: T must be the type passed to create. nullptr if stale.
		template<class T>
		T* get(Handle updater) noexcept { return updaterManager.get<T>(updater); }

		// Targets are body handles. Only live dynamic bodies are passed to the updater.
		// No-op for range updaters.
		void addTarget(Handle updater, Handle body)
		{
			if (TargetUpdaterBase* targetUpdater = updaterManager.getTargetUpdater(updater))
			{
				targetUpdater->addTarget(body);
			}
		}

		void removeTarget(Handle updater, Handle body)
		{
			if (TargetUpdaterBase* targetUpdater = updaterManager.getTargetUpdater(updater))
			{
				targetUpdater->removeTarget(body);
			}
		}

		void clearTargets(Handle updater)
		{
			if (TargetUpdaterBase* targetUpdater = updaterManager.getTargetUpdater(updater))
			{
				targetUpdater->clearTargets();
			}
		}
	};
}
