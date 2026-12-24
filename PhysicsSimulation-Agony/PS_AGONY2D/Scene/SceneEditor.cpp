#include "SceneEditor.h"

#include <iostream>

namespace PS_AGONY2D
{
    SceneEditor::SceneEditor(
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

    ObjectDenseIndex SceneEditor::findBody(Handle body, const char* callerName) const
    {
        const ObjectDenseIndex bodyIndex = bodies.indexOf(body);
        if (bodyIndex == Handle::NULL_DENSE_INDEX)
        {
            std::cerr << "[AGONY][Simulation::" << callerName << "]: Failed: bodyHandle is stale.\n";
        }
        return bodyIndex;
    }

    std::span<const Handle> SceneEditor::getEditedStaticColliders() const noexcept
    {
        return staticEdits.getColliders();
    }

    void SceneEditor::clearEditedStaticColliders() noexcept
    {
        staticEdits.clear();
    }

    void SceneEditor::markColliderEdited(ObjectDenseIndex colliderIndex)
    {
        staticEdits.markCollider(bodies, colliders, colliderIndex);
    }
}
