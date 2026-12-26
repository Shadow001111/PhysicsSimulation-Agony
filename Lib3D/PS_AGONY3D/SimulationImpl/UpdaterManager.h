#pragma once
#include "PS_AGONY3D/Updaters/UpdaterBase.h"
#include "PS_AGONY3D/Updaters/TargetUpdaterBase.h"
#include "PS_AGONY3D/Updaters/RangeUpdaterBase.h"

#include <array>
#include <cstdint>
#include <memory>
#include <type_traits>
#include <vector>

namespace PS_AGONY3D
{
	class UpdaterManager
	{
		struct Entry
		{
			std::unique_ptr<UpdaterBase> updater;
			int32_t priority = 0;
			uint32_t creationId = 0; // For stable sorting/ordering.
			UpdaterPhase phase = UpdaterPhase::BeforeConstraints;
			bool enabled = true;
		};

		HandleTable handles;
		std::vector<Entry> entries; // Dense, mirrors handles.
		std::array<CacheLineAlignedVector<uint32_t>, size_t(UpdaterPhase::Count)> orders; // Entry indices by execution order, per phase.
		CacheLineAlignedVector<Handle> pendingDestroy;
		CacheLineAlignedVector<DenseIndex> resolvedTargets;
		uint32_t nextCreationId = 0;
		bool orderDirty = false;
	public:
		// Returns the handle immediately. The updater first runs after the next flush.
		template<class T, class... Args>
		Handle create(UpdaterPhase phase, int32_t priority, Args&&... args)
		{
			static_assert(std::is_base_of_v<UpdaterBase, T>);
			return add(std::make_unique<T>(std::forward<Args>(args)...), phase, priority);
		}

		// Applied at the next flush. Stale handle: no-op.
		void destroy(Handle handle)
		{
			if (handles.isValid(handle))
			{
				pendingDestroy.push_back(handle);
			}
		}

		void setEnabled(Handle handle, bool enabled) noexcept;

		// Larger runs first. Equal priorities run in creation order. Applied at the next flush.
		void setPriority(Handle handle, int32_t priority) noexcept;

		bool isValid(Handle handle) const noexcept
		{
			return handles.isValid(handle);
		}

		UpdaterBase* get(Handle handle) noexcept;

		// Null for a stale handle or a range updater.
		TargetUpdaterBase* getTargetUpdater(Handle handle) noexcept;

		// Unchecked downcast: T must be the type passed to create.
		template<class T>
		T* get(Handle handle) noexcept
		{
			return static_cast<T*>(get(handle));
		}

		// Applies destroys and re-sorts if anything changed. Must not run during run().
		void flush();

		// Runs every enabled updater of the phase, even when there are no dynamic bodies.
		void run(UpdaterPhase phase, const Simulation& simulation, BodySoA& bodies, Real deltaTime);

		size_t getMemoryUsage() const noexcept;
	private:
		Handle add(std::unique_ptr<UpdaterBase> updater, UpdaterPhase phase, int32_t priority);
	};
}
