#include "StaticEditTracker.h"

namespace PS_AGONY2D
{
    void StaticEditTracker::markCollider(BodySoA& bodies, ColliderSoA& colliders, DenseIndex colliderIndex)
    {
        if (!bodies.inGroup(colliders.bodyIndex[colliderIndex], BodyGroup::Static)) return;
        editedColliders.push_back(colliders.handles.handleAtUnchecked(colliderIndex));
    }

    void StaticEditTracker::markBody(BodySoA& bodies, ColliderSoA& colliders, DenseIndex bodyIndex)
    {
        if (!bodies.inGroup(bodyIndex, BodyGroup::Static)) return;

        for (const DenseIndex colliderIndex : bodies.colliderIndices[bodyIndex])
        {
            editedColliders.push_back(colliders.handles.handleAtUnchecked(colliderIndex));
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
