#include "UpdaterManager.h"

#include <algorithm>

namespace PS_AGONY2D
{
    Handle UpdaterManager::add(std::unique_ptr<UpdaterBase> updater, UpdaterPhase phase, int32_t priority)
    {
        const Handle handle = handles.push();
        Entry entry;
        entry.updater = std::move(updater);
        entry.priority = priority;
        entry.creationId = nextCreationId++;
        entry.phase = phase;
        entries.push_back(std::move(entry));
        orderDirty = true;
        return handle;
    }

    void UpdaterManager::setEnabled(Handle handle, bool enabled) noexcept
    {
        const uint32_t index = handles.indexOf(handle);
        if (index == Handle::NULL_DENSE_INDEX)
        {
            return;
        }
        entries[index].enabled = enabled;
    }

    void UpdaterManager::setPriority(Handle handle, int32_t priority) noexcept
    {
        const uint32_t index = handles.indexOf(handle);
        if (index == Handle::NULL_DENSE_INDEX)
        {
            return;
        }
        entries[index].priority = priority;
        orderDirty = true;
    }

    UpdaterBase* UpdaterManager::get(Handle handle) noexcept
    {
        const uint32_t index = handles.indexOf(handle);
        return index == Handle::NULL_DENSE_INDEX ? nullptr : entries[index].updater.get();
    }

    TargetUpdaterBase* UpdaterManager::getTargetUpdater(Handle handle) noexcept
    {
        UpdaterBase* updater = get(handle);
        return updater ? updater->asTarget() : nullptr;
    }

    void UpdaterManager::flush()
    {
        for (const Handle handle : pendingDestroy)
        {
            const uint32_t index = handles.indexOf(handle);
            if (index == Handle::NULL_DENSE_INDEX)
            {
                continue;
            }

            handles.swapWithBack(index);
            entries[index] = std::move(entries.back());
            entries.pop_back();
            handles.popBack();
            orderDirty = true;
        }
        pendingDestroy.clear();

        if (!orderDirty)
        {
            return;
        }
        orderDirty = false;

        for (auto& phaseOrder : orders)
        {
            phaseOrder.clear();
        }
        for (uint32_t entryIndex = 0; entryIndex < entries.size(); entryIndex++)
        {
            orders[size_t(entries[entryIndex].phase)].push_back(entryIndex);
        }
        for (auto& phaseOrder : orders)
        {
            std::sort(phaseOrder.begin(), phaseOrder.end(), [this](uint32_t a, uint32_t b)
                {
                    const Entry& entryA = entries[a];
                    const Entry& entryB = entries[b];
                    return entryA.priority != entryB.priority ? entryA.priority > entryB.priority : entryA.creationId < entryB.creationId;
                });
        }
    }

    void UpdaterManager::run(UpdaterPhase phase, const Simulation& simulation, BodySoA& bodies, Real deltaTime)
    {
        const UpdaterRunData runData{ bodies, simulation, bodies.range(BodyGroup::Dynamic), deltaTime, resolvedTargets };
        for (const uint32_t entryIndex : orders[size_t(phase)])
        {
            const Entry& entry = entries[entryIndex];
            if (!entry.enabled)
            {
                continue;
            }
            entry.updater->execute(runData);
        }
    }

    size_t UpdaterManager::getMemoryUsage() const noexcept
    {
        size_t bytes = handles.getMemoryUsage() +
            getVectorMemoryUsage(entries) +
            getVectorMemoryUsage(pendingDestroy) +
            getVectorMemoryUsage(resolvedTargets);
        for (const auto& phaseOrder : orders)
        {
            bytes += getVectorMemoryUsage(phaseOrder);
        }
        for (const Entry& entry : entries)
        {
            bytes += entry.updater->getExtraMemoryUsage();
        }
        return bytes;
    }
}