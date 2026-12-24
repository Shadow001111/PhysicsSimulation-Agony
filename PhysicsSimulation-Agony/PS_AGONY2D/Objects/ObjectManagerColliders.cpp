#include "ObjectManager.h"
#include "ObjectManagerInternal.h"

#include "PS_AGONY2D/Geometry/PhysicsGeometry.h"

#include "PS_AGONY2D/Limits.h"

#include <cmath>
#include <iostream>

namespace PS_AGONY2D
{
    namespace
    {
        // Moves 'index' to group 'target' with boundary swaps. 'swapFn(a, b)' must swap two dense entries.
        // Only one element may live in Unused at a time (the one being created/destroyed).
        template<class SwapFn>
        ObjectDenseIndex moveInGroups(GroupRanges& ranges, ObjectDenseIndex index, BodyGroup targetGroup, SwapFn&& swapFn)
        {
            uint32_t* starts = ranges.starts;
            BodyGroup currentGroup = ranges.groupOf(index);

            while (currentGroup != targetGroup)
            {
                if (currentGroup < targetGroup)
                {
                    const ObjectDenseIndex last = starts[size_t(currentGroup + 1)] - 1;
                    swapFn(index, last);
                    index = last;
                    starts[size_t(++currentGroup)]--;
                }
                else
                {
                    const ObjectDenseIndex first = starts[size_t(currentGroup)];
                    swapFn(index, first);
                    index = first;
                    starts[size_t(currentGroup--)]++;
                }
            }
            return index;
        }
    }

    std::optional<ObjectDenseIndex> ObjectManager::createCircleCollider(const CreateParams::CircleCollider& params)
    {
        ObjectDenseIndex bodyIndex = findBody(params.base.bodyHandle, "createCircleCollider");
        if (bodyIndex == Handle::NULL_DENSE_INDEX) return std::nullopt;

        bodyIndex = wakeBody(bodyIndex);

        const Real radius = std::fmax(Real(0), params.radius);
        const MaterialIndex materialIndex = materialManager.validMaterialIndex(params.base.materialIndex);
        const ObjectDenseIndex newShapeIndex = static_cast<ObjectDenseIndex>(circles.getCount());

        const ObjectDenseIndex newCollider = createColliderInternal(
            bodyIndex, params.base.localOffset, params.base.localRotation, materialIndex, ColliderShapeType::Circle, newShapeIndex
        );
        circles.append(newCollider, radius);
        ObjectManagerInternal::setColliderExtents(colliders, newCollider, radius, radius);

        return placeNewCollider(newCollider);
    }

    std::optional<ObjectDenseIndex> ObjectManager::createBoxCollider(const CreateParams::BoxCollider& params)
    {
        ObjectDenseIndex bodyIndex = findBody(params.base.bodyHandle, "createBoxCollider");
        if (bodyIndex == Handle::NULL_DENSE_INDEX) return std::nullopt;

        bodyIndex = wakeBody(bodyIndex);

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
        ObjectManagerInternal::setColliderExtents(colliders, newCollider, minExtent, maxExtent);

        return placeNewCollider(newCollider);
    }

    std::optional<PolygonColliderCreateResult> ObjectManager::createPolygonCollider(const CreateParams::PolygonCollider& params)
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

        bodyIndex = wakeBody(bodyIndex);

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

    std::optional<ObjectDenseIndex> ObjectManager::createCapsuleCollider(const CreateParams::CapsuleCollider& params)
    {
        ObjectDenseIndex bodyIndex = findBody(params.base.bodyHandle, "createCapsuleCollider");
        if (bodyIndex == Handle::NULL_DENSE_INDEX) return std::nullopt;

        bodyIndex = wakeBody(bodyIndex);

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
        ObjectManagerInternal::setColliderExtents(colliders, newCollider, radius, length * Real(0.5) + radius);

        return placeNewCollider(newCollider);
    }

    ObjectDenseIndex ObjectManager::createColliderInternal(
        ObjectDenseIndex bodyIndex, Vec2 localOffset, Real localRotation,
        MaterialIndex materialIndex, ColliderShapeType shapeType, ObjectDenseIndex shapeIndex
    )
    {
        const ObjectDenseIndex newCollider = colliders.append(
            bodyIndex, localOffset, localRotation, materialIndex, shapeType, shapeIndex
        );
        ObjectManagerInternal::refreshComOffset(bodies, colliders, newCollider);
        bodies.addCollider(bodyIndex, newCollider);
        spatialDirty = true;

        // The caller appends the shape, then calls placeNewCollider (moves collider and shape into the body's group).
        return newCollider;
    }

    ObjectDenseIndex ObjectManager::createConvexPolygonColliderInternal(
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
        ObjectManagerInternal::setColliderExtents(colliders, newCollider, minExtent, maxExtent);

        return placeNewCollider(newCollider);
    }

    void ObjectManager::destroyColliderImmediate(ObjectDenseIndex colliderIndex)
    {
        if (colliderIndex >= colliders.getCount()) return;

        // Waking reorders colliders, so the collider is tracked by handle.
        const Handle colliderHandle = colliders.handleAtUnchecked(colliderIndex);
        const ObjectDenseIndex bodyIndex = wakeBody(colliders.bodyIndex[colliderIndex]);
        destroyColliderInternal(bodyIndex, colliders.indexOfUnchecked(colliderHandle));
        ObjectManagerInternal::refreshBoundRadius(bodies, colliders, bodyIndex);
    }

    void ObjectManager::destroyColliderInternal(ObjectDenseIndex bodyIndex, ObjectDenseIndex colliderIndex)
    {
        staticEdits.markCollider(bodies, colliders, colliderIndex);
        spatialDirty = true;

        // Move to the Unused tail (collider and shape both become the last element), then pop. No swap-remove fixups needed.
        const ColliderShapeType shapeType = colliders.shapeType[colliderIndex];
        colliderIndex = moveColliderToGroup(colliderIndex, BodyGroup::Unused);

        bodies.removeCollider(bodyIndex, colliderIndex);
        popBackShape(shapeType);
        colliders.popBack();
    }

    void ObjectManager::swapColliders(ObjectDenseIndex indexA, ObjectDenseIndex indexB)
    {
        if (indexA == indexB) return;

        colliders.swap(indexA, indexB);

        // Owner lists: collider data moved, so each owner's entry changes. Same owner: the set is unchanged.
        const ObjectDenseIndex ownerA = colliders.bodyIndex[indexA];
        const ObjectDenseIndex ownerB = colliders.bodyIndex[indexB];
        if (ownerA != ownerB)
        {
            const auto replaceFirst = [this](ObjectDenseIndex owner, ObjectDenseIndex from, ObjectDenseIndex to)
                {
                    for (ObjectDenseIndex& colliderIndex : bodies.colliderIndices[owner])
                    {
                        if (colliderIndex == from)
                        {
                            colliderIndex = to;
                            break;
                        }
                    }
                };

            // Collider now at indexA belongs to ownerA and was at indexB before.
            replaceFirst(ownerA, indexB, indexA);
            replaceFirst(ownerB, indexA, indexB);
        }

        const auto fixShape = [this](ObjectDenseIndex colliderIndex)
            {
                const ObjectDenseIndex shapeIndex = colliders.shapeIndex[colliderIndex];
                switch (colliders.shapeType[colliderIndex])
                {
                case ColliderShapeType::Circle:
                    circles.colliderIndices[shapeIndex] = colliderIndex;
                    break;
                case ColliderShapeType::Box:
                    boxes.colliderIndices[shapeIndex] = colliderIndex;
                    break;
                case ColliderShapeType::Polygon:
                    polygons.colliderIndices[shapeIndex] = colliderIndex;
                    break;
                case ColliderShapeType::Capsule:
                    capsules.colliderIndices[shapeIndex] = colliderIndex;
                    break;
                default:
                    break;
                }
            };
        fixShape(indexA);
        fixShape(indexB);
    }

    void ObjectManager::swapShapes(ColliderShapeType type, ObjectDenseIndex indexA, ObjectDenseIndex indexB)
    {
        if (indexA == indexB) return;

        const auto swapEntries = [this, indexA, indexB](auto& shapes)
            {
                shapes.swap(indexA, indexB);
                colliders.shapeIndex[shapes.colliderIndices[indexA]] = indexA;
                colliders.shapeIndex[shapes.colliderIndices[indexB]] = indexB;
            };

        switch (type)
        {
        case ColliderShapeType::Circle:
            swapEntries(circles);
            break;
        case ColliderShapeType::Box:
            swapEntries(boxes);
            break;
        case ColliderShapeType::Polygon:
            swapEntries(polygons);
            break;
        case ColliderShapeType::Capsule:
            swapEntries(capsules);
            break;
        default:
            break;
        }
    }

    GroupRanges& ObjectManager::shapeGroups(ColliderShapeType type) noexcept
    {
        switch (type)
        {
        case ColliderShapeType::Circle:
            return circles.groups;
        case ColliderShapeType::Box:
            return boxes.groups;
        case ColliderShapeType::Polygon:
            return polygons.groups;
        default:
            return capsules.groups;
        }
    }

    void ObjectManager::popBackShape(ColliderShapeType type)
    {
        switch (type)
        {
        case ColliderShapeType::Circle:
            circles.popBack();
            break;
        case ColliderShapeType::Box:
            boxes.popBack();
            break;
        case ColliderShapeType::Polygon:
            polygons.popBack();
            break;
        case ColliderShapeType::Capsule:
            capsules.popBack();
            break;
        default:
            break;
        }
    }

    ObjectDenseIndex ObjectManager::moveColliderToGroup(ObjectDenseIndex colliderIndex, BodyGroup target)
    {
        colliderIndex = moveInGroups(colliders.groups, colliderIndex, target,
            [this](ObjectDenseIndex a, ObjectDenseIndex b) { swapColliders(a, b); });

        const ColliderShapeType type = colliders.shapeType[colliderIndex];
        moveInGroups(shapeGroups(type), colliders.shapeIndex[colliderIndex], target,
            [this, type](ObjectDenseIndex a, ObjectDenseIndex b) { swapShapes(type, a, b); });

        return colliderIndex;
    }

    ObjectDenseIndex ObjectManager::placeNewCollider(ObjectDenseIndex colliderIndex)
    {
        const ObjectDenseIndex bodyIndex = colliders.bodyIndex[colliderIndex];
        bodies.boundRadius[bodyIndex] = std::fmax(bodies.boundRadius[bodyIndex], ObjectManagerInternal::colliderReach(colliders, colliderIndex));
        return moveColliderToGroup(colliderIndex, bodies.groupOf(bodyIndex));
    }

    void ObjectManager::moveBodyColliders(ObjectDenseIndex bodyIndex, BodyGroup target)
    {
        spatialDirty = true;

        std::span<const ObjectDenseIndex> colliderList = bodies.colliderIndices[bodyIndex];
        if (colliderList.size() == 1)
        {
            moveColliderToGroup(colliderList[0], target);
            return;
        }

        // Moves colliders in memory, making indices go stale. Handles prevent that.
        colliderMoveScratch.clear();
        for (const ObjectDenseIndex colliderIndex : colliderList)
        {
            colliderMoveScratch.push_back(colliders.handleAtUnchecked(colliderIndex));
        }
        for (const Handle handle : colliderMoveScratch)
        {
            moveColliderToGroup(colliders.indexOfUnchecked(handle), target);
        }
    }

    std::optional<ColliderData> ObjectManager::getColliderData(ObjectDenseIndex colliderIndex) const noexcept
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

    std::optional<ColliderData> ObjectManager::getColliderData(Handle collider) const noexcept
    {
        return getColliderData(colliders.indexOf(collider));
    }
}
