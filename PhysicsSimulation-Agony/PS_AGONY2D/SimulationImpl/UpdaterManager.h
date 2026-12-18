#pragma once
#include "PS_AGONY2D/Updaters/BodyUpdaterBase.h"

#include <cstdint>
#include <memory>
#include <type_traits>

namespace PS_AGONY2D
{
	class UpdaterManager
	{
		struct Entry
		{
			std::unique_ptr<BodyUpdaterBase> updater;
			int32_t priority = 0;
			uint32_t creationId = 0; // For stable sorting/ordering.
			bool enabled = true;
		};

		HandleTable handles;
		std::vector<Entry> entries; // Dense, mirrors handles.
		CacheLineAlignedVector<uint32_t> order; // Entry indices by execution order.
		CacheLineAlignedVector<Handle> pendingDestroy;
		CacheLineAlignedVector<ObjectDenseIndex> resolvedTargets;
		uint32_t nextCreationId = 0;
		bool orderDirty = false;
	public:
		// Returns the handle immediately. The updater first runs after the next flush.
		template<class T, class... Args>
		Handle create(int32_t priority, Args&&... args)
		{
			static_assert(std::is_base_of_v<BodyUpdaterBase, T>);
			return add(std::make_unique<T>(std::forward<Args>(args)...), priority);
		}

		// Applied at the next flush. Stale handle: no-op.
		void destroy(Handle handle) { if (handles.isValid(handle)) pendingDestroy.push_back(handle); }

		void setEnabled(Handle handle, bool enabled) noexcept;

		// Larger runs first. Equal priorities run in creation order. Applied at the next flush.
		void setPriority(Handle handle, int32_t priority) noexcept;

		bool isValid(Handle handle) const noexcept { return handles.isValid(handle); }

		BodyUpdaterBase* get(Handle handle) noexcept;

		// Unchecked downcast: T must be the type passed to create.
		template<class T>
		T* get(Handle handle) noexcept { return static_cast<T*>(get(handle)); }

		// Applies destroys and re-sorts if anything changed. Must not run during run().
		void flush();

		void run(const Simulation& simulation, BodySoA& bodies, Real deltaTime);

		size_t getMemoryUsage() const noexcept;
	private:
		Handle add(std::unique_ptr<BodyUpdaterBase> updater, int32_t priority);
	};
}
