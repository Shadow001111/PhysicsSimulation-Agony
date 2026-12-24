#include "ObjectStorage.h"
#include "ObjectHelpers.h"

#include <cmath>

namespace PS_AGONY2D
{
    void ObjectStorage::swapBodies(DenseIndex indexA, DenseIndex indexB)
    {
        if (indexA == indexB) return;

        bodies.swap(indexA, indexB);

        for (const DenseIndex colliderIndex : bodies.colliderIndices[indexA])
        {
            colliders.bodyIndex[colliderIndex] = indexA;
        }
        for (const DenseIndex colliderIndex : bodies.colliderIndices[indexB])
        {
            colliders.bodyIndex[colliderIndex] = indexB;
        }

        constraintStorage.remapBodies(bodies, indexA, indexB);
    }

    DenseIndex ObjectStorage::moveBodyToGroup(DenseIndex bodyIndex, BodyGroup target)
    {
        return moveInGroups(bodies.groups, bodyIndex, target,
            [this](DenseIndex indexA, DenseIndex indexB) { swapBodies(indexA, indexB); });
    }

    void ObjectStorage::swapColliders(DenseIndex indexA, DenseIndex indexB)
    {
        if (indexA == indexB) return;

        colliders.swap(indexA, indexB);

        // Owner lists: collider data moved, so each owner's entry changes. Same owner: the set is unchanged.
        const DenseIndex ownerA = colliders.bodyIndex[indexA];
        const DenseIndex ownerB = colliders.bodyIndex[indexB];
        if (ownerA != ownerB)
        {
            const auto replaceFirst = [this](DenseIndex owner, DenseIndex from, DenseIndex to)
                {
                    for (DenseIndex& colliderIndex : bodies.colliderIndices[owner])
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

        const auto fixShape = [this](DenseIndex colliderIndex)
            {
                const DenseIndex shapeIndex = colliders.shapeIndex[colliderIndex];
                switch (ColliderShapeType(colliders.shapeType[colliderIndex]))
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

    void ObjectStorage::swapShapes(ColliderShapeType type, DenseIndex indexA, DenseIndex indexB)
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

    GroupRanges<BodyGroup>& ObjectStorage::shapeGroups(ColliderShapeType type) noexcept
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

    void ObjectStorage::popBackShape(ColliderShapeType type)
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

    DenseIndex ObjectStorage::moveColliderToGroup(DenseIndex colliderIndex, BodyGroup target)
    {
        colliderIndex = moveInGroups(colliders.groups, colliderIndex, target,
            [this](DenseIndex a, DenseIndex b) { swapColliders(a, b); });

        const ColliderShapeType type = ColliderShapeType(colliders.shapeType[colliderIndex]);
        moveInGroups(shapeGroups(type), colliders.shapeIndex[colliderIndex], target,
            [this, type](DenseIndex a, DenseIndex b) { swapShapes(type, a, b); });

        return colliderIndex;
    }

    DenseIndex ObjectStorage::placeNewCollider(DenseIndex colliderIndex)
    {
        const DenseIndex bodyIndex = colliders.bodyIndex[colliderIndex];
        bodies.boundRadius[bodyIndex] = std::fmax(bodies.boundRadius[bodyIndex], ObjectHelpers::colliderReach(colliders, colliderIndex));
        return moveColliderToGroup(colliderIndex, bodies.groupOf(bodyIndex));
    }

    void ObjectStorage::moveBodyColliders(DenseIndex bodyIndex, BodyGroup target)
    {
        spatialDirty = true;

        std::span<const DenseIndex> colliderList = bodies.colliderIndices[bodyIndex];
        if (colliderList.size() == 1)
        {
            moveColliderToGroup(colliderList[0], target);
            return;
        }

        // Moves colliders in memory, making indices go stale. Handles prevent that.
        colliderMoveScratch.clear();
        for (const DenseIndex colliderIndex : colliderList)
        {
            colliderMoveScratch.push_back(colliders.handleAtUnchecked(colliderIndex));
        }
        for (const Handle handle : colliderMoveScratch)
        {
            moveColliderToGroup(colliders.indexOfUnchecked(handle), target);
        }
    }
}
