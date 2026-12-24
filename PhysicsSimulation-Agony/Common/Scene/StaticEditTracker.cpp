#include "StaticEditTracker.h"

namespace PS_AGONY_COMMON
{
    void StaticEditTracker::markCollider(const BodyContext& context, DenseIndex colliderIndex)
    {
        if (!context.isStatic(context.bodyIndexPtr[colliderIndex])) return;
        editedColliders.push_back(context.colliderHandles.handleAtUnchecked(colliderIndex));
    }

    void StaticEditTracker::markBody(const BodyContext& context, DenseIndex bodyIndex)
    {
        if (!context.isStatic(bodyIndex)) return;

        for (const DenseIndex colliderIndex : context.colliderIndicesPtr[bodyIndex])
        {
            editedColliders.push_back(context.colliderHandles.handleAtUnchecked(colliderIndex));
        }
    }

    std::span<const Handle> StaticEditTracker::getColliders() const noexcept
    {
        return editedColliders;
    }

    void StaticEditTracker::clear() noexcept
    {
        editedColliders.clear();
    }
}
