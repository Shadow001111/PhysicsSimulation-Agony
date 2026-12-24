#include "ObjectManager.h"

#include <iostream>

namespace PS_AGONY2D
{
    ObjectManager::ObjectManager(
        MaterialManager& materialManager,
        ObjectStorage& objectStorage,
        ConstraintStorage& constraintStorage,
        SleepManager& sleepManager
    ) :
        bodies(objectStorage.bodies),
        colliders(objectStorage.colliders),
        circles(objectStorage.circles),
        boxes(objectStorage.boxes),
        polygons(objectStorage.polygons),
        capsules(objectStorage.capsules),
        spatialDirty(objectStorage.spatialDirty),
        materialManager(materialManager),
        objectStorage(objectStorage),
        constraintStorage(constraintStorage),
        sleepManager(sleepManager)
    {}

    ObjectDenseIndex ObjectManager::findBody(Handle body, const char* callerName) const
    {
        const ObjectDenseIndex bodyIndex = bodies.indexOf(body);
        if (bodyIndex == Handle::NULL_DENSE_INDEX)
        {
            std::cerr << "[AGONY][Simulation::" << callerName << "]: Failed: bodyHandle is stale.\n";
        }
        return bodyIndex;
    }

    std::span<const Handle> ObjectManager::getEditedStaticColliders() const noexcept
    {
        return staticEdits.getColliders();
    }

    void ObjectManager::clearEditedStaticColliders() noexcept
    {
        staticEdits.clear();
    }

    void ObjectManager::markColliderEdited(ObjectDenseIndex colliderIndex)
    {
        staticEdits.markCollider(bodies, colliders, colliderIndex);
    }
}
