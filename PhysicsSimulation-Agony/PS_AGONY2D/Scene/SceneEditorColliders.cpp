#include "SceneEditor.h"
#include "PS_AGONY2D/Objects/ObjectHelpers.h"

#include "PS_AGONY2D/Geometry/PhysicsGeometry.h"

#include "PS_AGONY2D/Limits.h"

#include <cmath>
#include <iostream>

namespace PS_AGONY2D
{
    std::optional<ObjectDenseIndex> SceneEditor::createCircleCollider(const CreateParams::CircleCollider& params)
    {
        ObjectDenseIndex bodyIndex = findBody(params.base.bodyHandle, "createCircleCollider");
        if (bodyIndex == Handle::NULL_DENSE_INDEX) return std::nullopt;

        bodyIndex = sleepManager.wakeBody(bodyIndex);

        const Real radius = std::fmax(Real(0), params.radius);
        const MaterialIndex materialIndex = materialManager.validMaterialIndex(params.base.materialIndex);
        const ObjectDenseIndex newShapeIndex = static_cast<ObjectDenseIndex>(circles.getCount());

        const ObjectDenseIndex newCollider = createColliderInternal(
            bodyIndex, params.base.localOffset, params.base.localRotation, materialIndex, ColliderShapeType::Circle, newShapeIndex
        );
        circles.append(newCollider, radius);
        ObjectHelpers::setColliderExtents(colliders, newCollider, radius, radius);

        return objectStorage.placeNewCollider(newCollider);
    }

    std::optional<ObjectDenseIndex> SceneEditor::createBoxCollider(const CreateParams::BoxCollider& params)
    {
        ObjectDenseIndex bodyIndex = findBody(params.base.bodyHandle, "createBoxCollider");
        if (bodyIndex == Handle::NULL_DENSE_INDEX) return std::nullopt;

        bodyIndex = sleepManager.wakeBody(bodyIndex);

        const Real width = std::fmax(Real(0), params.size.x);
        const Real height = std::fmax(Real(0), params.size.y);
        const MaterialIndex materialIndex = materialManager.validMaterialIndex(params.base.materialIndex);
        const ObjectDenseIndex newShapeIndex = static_cast<ObjectDenseIndex>(boxes.getCount());

        const ObjectDenseIndex newCollider = createColliderInternal(
            bodyIndex, params.base.localOffset, params.base.localRotation, materialIndex, ColliderShapeType::Box, newShapeIndex
        );
        const Real halfWidth = width * Real(0.5);
        const Real halfHeight = height * Real(0.5);
        boxes.append(newCollider, halfWidth, halfHeight);

        const Real minExtent = std::fmin(halfWidth, halfHeight);
        const Real maxExtent = std::sqrt(halfWidth * halfWidth + halfHeight * halfHeight);
        ObjectHelpers::setColliderExtents(colliders, newCollider, minExtent, maxExtent);

        return objectStorage.placeNewCollider(newCollider);
    }

    std::optional<PolygonColliderCreateResult> SceneEditor::createPolygonCollider(const CreateParams::PolygonCollider& params)
    {
        if (params.localVertices == nullptr)
        {
            std::cerr << "[AGONY][Simulation::createPolygonCollider]: Failed: vertices pointer is nullptr.\n";
            return std::nullopt;
        }
        if (params.verticesCount < 3)
        {
            std::cerr << "[AGONY][Simulation::createPolygonCollider]: Failed: vertices count is less than three.\n";
            return std::nullopt;
        }
        ObjectDenseIndex bodyIndex = findBody(params.base.bodyHandle, "createPolygonCollider");
        if (bodyIndex == Handle::NULL_DENSE_INDEX) return std::nullopt;

        std::optional<std::vector<Vec2>> outline = PhysicsGeometry::preparePolygonOutline({ params.localVertices, params.verticesCount });
        if (!outline)
        {
            std::cerr << "[AGONY][Simulation::createPolygonCollider]: Failed: outline is degenerate or self-intersecting.\n";
            return std::nullopt;
        }
        std::span<Vec2> uniqueVertices = *outline; // Deduped, no collinear points, CCW, simple.

        const MaterialIndex materialIndex = materialManager.validMaterialIndex(params.base.materialIndex);

        std::vector<std::vector<Vec2>> convexPieces = PhysicsGeometry::decomposeConcave(uniqueVertices, params.concaveDecompositionMethod);
        PhysicsGeometry::limitConvexPieceVertexCount(
            convexPieces, MAX_POLYGON_VERTEX_COUNT, params.convexDecompositionMethod
        );

        if (convexPieces.empty())
        {
            std::cerr << "[AGONY][Simulation::createPolygonCollider]: Failed: decomposition produced no pieces.\n";
            return std::nullopt;
        }

        bodyIndex = sleepManager.wakeBody(bodyIndex);

        std::vector<Handle> handles;
        handles.resize(convexPieces.size());
        for (size_t i = 0; i < convexPieces.size(); i++)
        {
            handles[i] = colliders.handleAtUnchecked(createConvexPolygonColliderInternal(
                bodyIndex, params.base.localOffset, params.base.localRotation, materialIndex, std::move(convexPieces[i])
            ));
        }

        std::vector<ObjectDenseIndex> indices;
        indices.resize(handles.size());
        for (size_t i = 0; i < handles.size(); i++)
        {
            indices[i] = colliders.indexOfUnchecked(handles[i]);
        }

        return PolygonColliderCreateResult{ std::move(indices) };
    }

    std::optional<ObjectDenseIndex> SceneEditor::createCapsuleCollider(const CreateParams::CapsuleCollider& params)
    {
        ObjectDenseIndex bodyIndex = findBody(params.base.bodyHandle, "createCapsuleCollider");
        if (bodyIndex == Handle::NULL_DENSE_INDEX) return std::nullopt;

        bodyIndex = sleepManager.wakeBody(bodyIndex);

        Real length = std::fmax(Real(0), params.length);
        Vec2 localOffset = params.base.localOffset;
        Real localRotation = params.base.localRotation;
        if (params.localStart && params.localEnd)
        {
            // Endpoints dominate length/localOffset/localRotation. Axis is local +X at rotation 0.
            const Vec2 axis = *params.localEnd - *params.localStart;
            length = std::sqrt(axis.x * axis.x + axis.y * axis.y);
            localOffset = (*params.localStart + *params.localEnd) * Real(0.5);
            localRotation = std::atan2(axis.y, axis.x); // 0 when degenerate.
        }

        const Real radius = std::fmax(Real(0), params.radius);
        const MaterialIndex materialIndex = materialManager.validMaterialIndex(params.base.materialIndex);
        const ObjectDenseIndex newShapeIndex = static_cast<ObjectDenseIndex>(capsules.getCount());

        const ObjectDenseIndex newCollider = createColliderInternal(
            bodyIndex, localOffset, localRotation, materialIndex, ColliderShapeType::Capsule, newShapeIndex
        );
        capsules.append(newCollider, length * Real(0.5), radius);
        ObjectHelpers::setColliderExtents(colliders, newCollider, radius, length * Real(0.5) + radius);

        return objectStorage.placeNewCollider(newCollider);
    }

    ObjectDenseIndex SceneEditor::createColliderInternal(
        ObjectDenseIndex bodyIndex, Vec2 localOffset, Real localRotation,
        MaterialIndex materialIndex, ColliderShapeType shapeType, ObjectDenseIndex shapeIndex
    )
    {
        const ObjectDenseIndex newCollider = colliders.append(
            bodyIndex, localOffset, localRotation, materialIndex, shapeType, shapeIndex
        );
        ObjectHelpers::refreshComOffset(bodies, colliders, newCollider);
        bodies.addCollider(bodyIndex, newCollider);
        spatialDirty = true;

        // The caller appends the shape, then calls placeNewCollider (moves collider and shape into the body's group).
        return newCollider;
    }

    ObjectDenseIndex SceneEditor::createConvexPolygonColliderInternal(
        ObjectDenseIndex bodyIndex, Vec2 localOffset, Real localRotation,
        MaterialIndex materialIndex, std::vector<Vec2> convexVertices
    )
    {
        const ObjectDenseIndex newShapeIndex = static_cast<ObjectDenseIndex>(polygons.getCount());

        // Recenter on the piece centroid (always inside a convex piece) and move the shift into localOffset.
        // Guarantees origin-inside, which CCD relies on (minExtent = in-radius about the origin).
        // Collider frame -> body frame: localOffset + R(localRotation) * v.
        const Vec2 centroid = PhysicsGeometry::calculatePolygonInertia(Real(1), convexVertices, std::nullopt).second;
        for (Vec2& vertex : convexVertices) vertex -= centroid;

        const Real cosL = std::cos(localRotation);
        const Real sinL = std::sin(localRotation);
        localOffset += Vec2(cosL * centroid.x - sinL * centroid.y, sinL * centroid.x + cosL * centroid.y);

        PolygonGeometry geometry{ convexVertices };
        const Real minExtent = PhysicsGeometry::calculatePolygonInnerRadius(geometry);
        const Real maxExtent = PhysicsGeometry::calculatePolygonOuterRadius(geometry);

        const ObjectDenseIndex newCollider = createColliderInternal(
            bodyIndex, localOffset, localRotation, materialIndex, ColliderShapeType::Polygon, newShapeIndex
        );
        polygons.append(newCollider, std::move(geometry));
        ObjectHelpers::setColliderExtents(colliders, newCollider, minExtent, maxExtent);

        return objectStorage.placeNewCollider(newCollider);
    }

    void SceneEditor::destroyColliderImmediate(ObjectDenseIndex colliderIndex)
    {
        if (colliderIndex >= colliders.getCount()) return;

        // Waking reorders colliders, so the collider is tracked by handle.
        const Handle colliderHandle = colliders.handleAtUnchecked(colliderIndex);
        const ObjectDenseIndex bodyIndex = sleepManager.wakeBody(colliders.bodyIndex[colliderIndex]);
        destroyColliderInternal(bodyIndex, colliders.indexOfUnchecked(colliderHandle));
        ObjectHelpers::refreshBoundRadius(bodies, colliders, bodyIndex);
    }

    void SceneEditor::destroyColliderInternal(ObjectDenseIndex bodyIndex, ObjectDenseIndex colliderIndex)
    {
        staticEdits.markCollider(bodies, colliders, colliderIndex);
        spatialDirty = true;

        // Move to the Unused tail (collider and shape both become the last element), then pop. No swap-remove fixups needed.
        const ColliderShapeType shapeType = colliders.shapeType[colliderIndex];
        colliderIndex = objectStorage.moveColliderToGroup(colliderIndex, BodyGroup::Unused);

        bodies.removeCollider(bodyIndex, colliderIndex);
        objectStorage.popBackShape(shapeType);
        colliders.popBack();
    }

    std::optional<ColliderData> SceneEditor::getColliderData(ObjectDenseIndex colliderIndex) const noexcept
    {
        if (colliderIndex >= colliders.getCount()) return std::nullopt;

        ColliderData data;
        data.bodyHandle = bodies.handleAtUnchecked(colliders.bodyIndex[colliderIndex]);
        data.localOffset = colliders.localOffset[colliderIndex];
        data.localRotation = colliders.localRotation[colliderIndex];
        data.worldPosition = Vec2(colliders.worldPosX[colliderIndex], colliders.worldPosY[colliderIndex]);
        data.worldRotation = colliders.worldRotation[colliderIndex];
        data.materialIndex = colliders.materialIndex[colliderIndex];
        data.shapeType = colliders.shapeType[colliderIndex];
        data.callbackId = colliders.callbackId[colliderIndex];
        data.eventThreshold = colliders.eventThreshold[colliderIndex];

        const ObjectDenseIndex shapeIndex = colliders.shapeIndex[colliderIndex];
        switch (data.shapeType)
        {
        case ColliderShapeType::Circle:
            data.radius = circles.radius[shapeIndex];
            break;
        case ColliderShapeType::Box:
            data.halfExtents = Vec2(boxes.halfWidth[shapeIndex], boxes.halfHeight[shapeIndex]);
            break;
        case ColliderShapeType::Capsule:
            data.halfLength = capsules.halfLength[shapeIndex];
            data.radius = capsules.radius[shapeIndex];
            break;
        case ColliderShapeType::Polygon:
            data.polygon = &polygons.geometry[shapeIndex];
            break;
        default:
            break;
        }
        return data;
    }

    std::optional<ColliderData> SceneEditor::getColliderData(Handle collider) const noexcept
    {
        return getColliderData(colliders.indexOf(collider));
    }
}
