#include "UpdaterManager.h"

#include <algorithm>
#include <numeric>

namespace PS_AGONY2D
{
    Handle UpdaterManager::add(std::unique_ptr<BodyUpdaterBase> updater, int32_t priority)
    {
        const Handle handle = handles.push();
        Entry entry;
        entry.updater = std::move(updater);
        entry.priority = priority;
        entry.sequence = nextSequence++;
        entries.push_back(std::move(entry));
        orderDirty = true;
        return handle;
    }

    void UpdaterManager::setEnabled(Handle handle, bool enabled) noexcept
    {
        const uint32_t index = handles.indexOf(handle);
        if (index == Handle::NULL_DENSE_INDEX) return;
        entries[index].enabled = enabled;
    }

    void UpdaterManager::setPriority(Handle handle, int32_t priority) noexcept
    {
        const uint32_t index = handles.indexOf(handle);
        if (index == Handle::NULL_DENSE_INDEX) return;
        entries[index].priority = priority;
        orderDirty = true;
    }

    BodyUpdaterBase* UpdaterManager::get(Handle handle) noexcept
    {
        const uint32_t index = handles.indexOf(handle);
        return index == Handle::NULL_DENSE_INDEX ? nullptr : entries[index].updater.get();
    }

    void UpdaterManager::flush()
    {
        for (const Handle handle : pendingDestroy)
        {
            const uint32_t index = handles.indexOf(handle);
            if (index == Handle::NULL_DENSE_INDEX) continue;

            handles.swapWithBack(index);
            entries[index] = std::move(entries.back());
            entries.pop_back();
            handles.popBack();
            orderDirty = true;
        }
        pendingDestroy.clear();

        if (!orderDirty) return;
        orderDirty = false;

        order.resize(entries.size());
        std::iota(order.begin(), order.end(), uint32_t(0));
        std::sort(order.begin(), order.end(), [this](uint32_t a, uint32_t b)
        {
            const Entry& entryA = entries[a];
            const Entry& entryB = entries[b];
            return entryA.priority != entryB.priority ? entryA.priority > entryB.priority : entryA.sequence < entryB.sequence;
        });
    }

    void UpdaterManager::run(const Simulation& simulation, BodySoA& bodies, Real deltaTime)
    {
        const IndexRange dynamicRange = bodies.range(BodyGroup::Dynamic);
        if (dynamicRange.empty()) return;

        for (const uint32_t entryIndex : order)
        {
            if (!entries[entryIndex].enabled) continue;
            BodyUpdaterBase& updater = *entries[entryIndex].updater;

            resolvedTargets.clear();
            std::vector<Handle>& targets = updater.targets;
            for (size_t t = 0; t < targets.size();)
            {
                const ObjectDenseIndex bodyIndex = bodies.indexOf(targets[t]);
                if (bodyIndex == Handle::NULL_DENSE_INDEX)
                {
                    targets[t] = targets.back();
                    targets.pop_back();
                    continue;
                }
                if (bodyIndex - dynamicRange.begin < dynamicRange.size()) resolvedTargets.push_back(bodyIndex);
                t++;
            }

            if (resolvedTargets.empty()) continue;
            updater.update({ bodies, simulation, resolvedTargets, deltaTime });
        }
    }

    size_t UpdaterManager::getMemoryUsage() const noexcept
    {
        size_t bytes = handles.getMemoryUsage() +
            entries.capacity() * sizeof(Entry) +
            order.capacity() * sizeof(uint32_t) +
            pendingDestroy.capacity() * sizeof(Handle) +
            resolvedTargets.capacity() * sizeof(ObjectDenseIndex);
        for (const Entry& entry : entries)
        {
            bytes += entry.updater->getTargets().size() * sizeof(Handle);
        }
        return bytes;
    }
}
