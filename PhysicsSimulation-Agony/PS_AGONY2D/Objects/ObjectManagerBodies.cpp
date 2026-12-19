#include "ObjectManager.h"
#include "ObjectManagerInternal.h"

#include "PS_AGONY2D/Geometry/PhysicsGeometry.h"
#include "PS_AGONY2D/Geometry/PolygonBuild.h"

#include <cmath>
#include <iostream>

namespace PS_AGONY2D
{
    namespace
    {
        Real colliderArea(const ObjectManager& objects, ObjectDenseIndex colliderIndex)
        {
            const ObjectDenseIndex shapeIndex = objects.colliders.shapeIndex[colliderIndex];
            switch (objects.colliders.shapeType[colliderIndex])
            {
            case ColliderShapeType::Circle:
                return PhysicsGeometry::calculateCircleArea(objects.circles.radius[shapeIndex]);
            case ColliderShapeType::Box:
                return PhysicsGeometry::calculateBoxArea(
                    objects.boxes.halfWidth[shapeIndex] * Real(2),
                    objects.boxes.halfHeight[shapeIndex] * Real(2)
                );
            case ColliderShapeType::Capsule:
                return PhysicsGeometry::calculateCapsuleArea(
                    objects.capsules.halfLength[shapeIndex] * Real(2),
                    objects.capsules.radius[shapeIndex]
                );
            case ColliderShapeType::Polygon:
            {
                const PolygonGeometry& geometry = objects.polygons.geometry[shapeIndex];
                return PhysicsGeometry::calculatePolygonArea({ geometry.vertices(), geometry.size() });
            }
            default:
                return Real(0);
            }
        }

        Real colliderInertia(const ObjectManager& objects, ObjectDenseIndex colliderIndex, Real colliderMass)
        {
            const ObjectDenseIndex shapeIndex = objects.colliders.shapeIndex[colliderIndex];
            switch (objects.colliders.shapeType[colliderIndex])
            {
            case ColliderShapeType::Circle:
                return PhysicsGeometry::calculateCircleInertia(
                    colliderMass,
                    objects.circles.radius[shapeIndex],
                    Vec2(0)
                );
            case ColliderShapeType::Box:
                return PhysicsGeometry::calculateBoxInertia(
                    colliderMass,
                    objects.boxes.halfWidth[shapeIndex] * Real(2),
                    objects.boxes.halfHeight[shapeIndex] * Real(2),
                    Vec2(0)
                );
            case ColliderShapeType::Capsule:
                return PhysicsGeometry::calculateCapsuleInertia(
                    colliderMass,
                    objects.capsules.halfLength[shapeIndex] * Real(2),
                    objects.capsules.radius[shapeIndex],
                    Vec2(0)
                );
            case ColliderShapeType::Polygon:
            {
                // Polygons are centroid-centered, so the collider origin is their centroid.
                const PolygonGeometry& geometry = objects.polygons.geometry[shapeIndex];
                return PhysicsGeometry::calculatePolygonInertia(
                    colliderMass, geometry.verticesSpan(), std::nullopt
                ).first;
            }
            default:
                return 0;
            }
        }
    }

    std::optional<ObjectDenseIndex> ObjectManager::createBody(const CreateParams::Body& params)
    {
        const Vec2 centerOfMass = params.centerOfMass.value_or(Vec2(0));

        const Real mass = std::fmax(Real(0), params.mass);
        const Real inertia = std::fmax(Real(0), params.inertia);

        const Real invMass = ObjectManagerInternal::inverseOrZero(mass);
        const Real invInertia = ObjectManagerInternal::inverseOrZero(inertia);

        // No shape yet, so inertia starts at zero: no angular response until a collider/inertia is set.
        const ObjectDenseIndex newBodyIndex = appendBody(
            params.position, params.velocity, params.rotation, params.angularVelocity,
            mass, invMass, inertia, invInertia, centerOfMass
        );

        return newBodyIndex;
    }

    std::optional<ObjectDenseIndex> ObjectManager::createCircle(const CreateParams::Circle& params)
    {
        const Real mass = std::fmax(Real(0), params.base.mass);
        const Real radius = std::fmax(Real(0), params.radius);
        const Vec2 centerOfMass = params.base.centerOfMass.value_or(Vec2(0));

        const Real inertia = PhysicsGeometry::calculateCircleInertia(mass, radius, centerOfMass);
        const Real invMass = ObjectManagerInternal::inverseOrZero(mass);
        const Real invInertia = ObjectManagerInternal::inverseOrZero(inertia);

        const ObjectDenseIndex newBodyIndex = appendBody(
            params.base.position, params.base.velocity, params.base.rotation, params.base.angularVelocity,
            mass, invMass, inertia, invInertia, centerOfMass
        );

        createCircleCollider({
            .base.bodyHandle = bodies.handleAtUnchecked(newBodyIndex),
            .base.localOffset = Vec2(0),
            .base.localRotation = Real(0),
            .base.materialIndex = params.base.materialIndex,
            .radius = radius
            });

        return newBodyIndex;
    }

    std::optional<ObjectDenseIndex> ObjectManager::createBox(const CreateParams::Box& params)
    {
        const Real mass = std::fmax(Real(0), params.base.mass);
        const Real width = std::fmax(Real(0), params.size.x);
        const Real height = std::fmax(Real(0), params.size.y);
        const Vec2 centerOfMass = params.base.centerOfMass.value_or(Vec2(0));

        const Real inertia = PhysicsGeometry::calculateBoxInertia(mass, width, height, centerOfMass);
        const Real invMass = ObjectManagerInternal::inverseOrZero(mass);
        const Real invInertia = ObjectManagerInternal::inverseOrZero(inertia);

        const ObjectDenseIndex newBodyIndex = appendBody(
            params.base.position, params.base.velocity, params.base.rotation, params.base.angularVelocity,
            mass, invMass, inertia, invInertia, centerOfMass
        );

        createBoxCollider({
            .base.bodyHandle = bodies.handleAtUnchecked(newBodyIndex),
            .base.localOffset = Vec2(0),
            .base.localRotation = Real(0),
            .base.materialIndex = params.base.materialIndex,
            .size = Vec2(width, height)
            });

        return newBodyIndex;
    }

    std::optional<ObjectDenseIndex> ObjectManager::createPolygon(const CreateParams::Polygon& params)
    {
        if (params.localVertices.data() == nullptr)
        {
            std::cerr << "[AGONY][Simulation::createPolygon]: Failed to create a polygon: Vertices container is nullptr.\n";
            return std::nullopt;
        }
        if (params.localVertices.size() < 3)
        {
            std::cerr << "[AGONY][Simulation::createPolygon]: Failed to create a polygon: Vertices count is less than three.\n";
            return std::nullopt;
        }

        const Real mass = std::fmax(Real(0), params.base.mass);

        // Decompose BEFORE touching storage so a failure leaves no orphan body.
        PhysicsGeometry::PolygonBuild build = PhysicsGeometry::buildPolygon(
            params.localVertices,
            params.concaveDecompositionMethod, mass, params.base.centerOfMass, params.convexDecompositionMethod
        );
        if (!build.ok())
        {
            std::cerr << "[AGONY][Simulation::createPolygon]: Failed to create a polygon: "
                << PhysicsGeometry::polygonBuildErrorMessage(build.error) << "\n";
            return std::nullopt;
        }

        const Real inertia = build.inertia;
        const Vec2 trueCenterOfMass = build.trueCenterOfMass;
        const Vec2 neededCenterOfMass = build.neededCenterOfMass;
        std::vector<std::vector<Vec2>>& convexPieces = build.pieces;

        // The outline is centered on the true COM, so the body origin sits there.
        const Real cosR = std::cos(params.base.rotation);
        const Real sinR = std::sin(params.base.rotation);
        const Vec2 origin = params.base.position + Vec2(
            cosR * trueCenterOfMass.x - sinR * trueCenterOfMass.y,
            sinR * trueCenterOfMass.x + cosR * trueCenterOfMass.y
        );

        const Real invMass = ObjectManagerInternal::inverseOrZero(mass);
        const Real invInertia = ObjectManagerInternal::inverseOrZero(inertia);

        const ObjectDenseIndex newBodyIndex = appendBody(
            origin,
            params.base.velocity,
            params.base.rotation,
            params.base.angularVelocity,
            mass, invMass,
            inertia, invInertia,
            neededCenterOfMass
        );

        const MaterialIndex materialIndex = ObjectManagerInternal::validMaterialIndex(materials, params.base.materialIndex);

        for (std::vector<Vec2>& piece : convexPieces)
        {
            createConvexPolygonColliderInternal(
                newBodyIndex, Vec2(0), Real(0), materialIndex, std::move(piece)
            );
        }

        return newBodyIndex;
    }

    std::optional<ObjectDenseIndex> ObjectManager::createCapsule(const CreateParams::Capsule& params)
    {
        Vec2 position = params.base.position;
        Real rotation = params.base.rotation;
        Real length = std::fmax(Real(0), params.length);
        if (params.begin && params.end)
        {
            // World-space endpoints dominate length/position/rotation. Axis is local +X at rotation 0.
            const Vec2 axis = *params.end - *params.begin;
            length = std::sqrt(axis.x * axis.x + axis.y * axis.y);
            position = (*params.begin + *params.end) * Real(0.5);
            rotation = std::atan2(axis.y, axis.x); // 0 when degenerate.
        }

        const Real mass = std::fmax(Real(0), params.base.mass);
        const Real radius = std::fmax(Real(0), params.radius);
        const Vec2 centerOfMass = params.base.centerOfMass.value_or(Vec2(0));

        const Real inertia = PhysicsGeometry::calculateCapsuleInertia(mass, length, radius, centerOfMass);
        const Real invMass = ObjectManagerInternal::inverseOrZero(mass);
        const Real invInertia = ObjectManagerInternal::inverseOrZero(inertia);

        const ObjectDenseIndex newBodyIndex = appendBody(
            position, params.base.velocity, rotation, params.base.angularVelocity,
            mass, invMass, inertia, invInertia, centerOfMass
        );

        createCapsuleCollider({
            .base.bodyHandle = bodies.handleAtUnchecked(newBodyIndex),
            .base.localOffset = Vec2(0),
            .base.localRotation = Real(0),
            .base.materialIndex = params.base.materialIndex,
            .length = length,
            .radius = radius,
            });

        return newBodyIndex;
    }

    ObjectDenseIndex ObjectManager::appendBody(
        Vec2 position, Vec2 velocity, Real rotation, Real angularVelocity,
        Real mass, Real invMass, Real inertia, Real invInertia,
        Vec2 localCenterOfMass
    )
    {
        // TODO: Use FastCosSin;
        const Real cosR = std::cos(rotation);
        const Real sinR = std::sin(rotation);
        const Vec2 centerOfMass = position + Vec2(
            cosR * localCenterOfMass.x - sinR * localCenterOfMass.y,
            sinR * localCenterOfMass.x + cosR * localCenterOfMass.y
        );

        const ObjectDenseIndex index = bodies.append(
            centerOfMass, velocity, rotation, angularVelocity, mass, invMass, inertia, invInertia, localCenterOfMass
        );
        return moveBodyToGroup(index, invMass == Real(0) ? BodyGroup::Static : BodyGroup::Dynamic);
    }

    void ObjectManager::destroyBodyImmediate(ObjectDenseIndex bodyIndex)
    {
        const size_t bodyCount = bodies.getCount();
        if (bodyIndex >= bodyCount) return;

        // Removing a body from a sleeping island invalidates its rest state: wake the island.
        bodyIndex = wakeBody(bodyIndex);

        // Cascade-delete constraints. Waking the other bodies moves indices (possibly ours), so track by handle.
        const Handle bodyHandle = bodies.handleAtUnchecked(bodyIndex);
        for (;;)
        {
            bodyIndex = bodies.indexOfUnchecked(bodyHandle);
            const auto& attachments = bodies.attachments[bodyIndex];
            if (attachments.empty()) break;

            const BodyAttachment attachment = attachments.back();
            destroyConstraintInternal(attachment.type, attachment.objectIndex);
        }
        bodyIndex = bodies.indexOfUnchecked(bodyHandle);

        while (!bodies.colliderIndices[bodyIndex].empty())
        {
            const ObjectDenseIndex colliderIndex = bodies.colliderIndices[bodyIndex].back();
            destroyColliderInternal(bodyIndex, colliderIndex);
        }

        moveBodyToGroup(bodyIndex, BodyGroup::Unused);
        bodies.popBack();
    }

    void ObjectManager::swapBodies(ObjectDenseIndex indexA, ObjectDenseIndex indexB)
    {
        if (indexA == indexB) return;

        bodies.swap(indexA, indexB);

        for (const ObjectDenseIndex colliderIndex : bodies.colliderIndices[indexA])
        {
            colliders.bodyIndex[colliderIndex] = indexA;
        }
        for (const ObjectDenseIndex colliderIndex : bodies.colliderIndices[indexB])
        {
            colliders.bodyIndex[colliderIndex] = indexB;
        }

        // Attachments swapped with the bodies: lists at indexB reference old index A, lists at indexA old index B.
        const auto& attachmentsFromA = bodies.attachments[indexB];
        const auto& attachmentsFromB = bodies.attachments[indexA];
        if (attachmentsFromA.empty() && attachmentsFromB.empty()) return;

        const auto remap = [this](const auto& attachments, ObjectDenseIndex from, ObjectDenseIndex to)
            {
                for (const auto& attachment : attachments)
                {
                    constraintSystems[static_cast<size_t>(attachment.type)]->remapBodyIndex(attachment.objectIndex, from, to);
                }
            };

        // Sentinel pass so constraints touching both bodies are not remapped twice.
        constexpr ObjectDenseIndex SENTINEL = Handle::NULL_DENSE_INDEX;
        remap(attachmentsFromA, indexA, SENTINEL);
        remap(attachmentsFromB, indexB, indexA);
        remap(attachmentsFromA, SENTINEL, indexB);
    }

    ObjectDenseIndex ObjectManager::moveBodyToGroup(ObjectDenseIndex bodyIndex, BodyGroup target)
    {
        uint32_t* counts = bodies.groupCounts;
        uint32_t* starts = bodies.groupStarts;

        uint32_t group = static_cast<uint32_t>(bodies.groupOf(bodyIndex));
        const uint32_t targetGroup = static_cast<uint32_t>(target);

        while (group != targetGroup)
        {
            if (group < targetGroup)
            {
                // Up: swap with the last body of the group, then the boundary moves under it.
                const ObjectDenseIndex last = bodies.range(static_cast<BodyGroup>(group)).end - 1;
                swapBodies(bodyIndex, last);
                bodyIndex = last;
                counts[group]--;
                if (group + 1 < size_t(BodyGroup::Unused)) counts[group + 1]++;
                starts[group + 1]--;
                group++;
            }
            else
            {
                // Down: swap with the first body of the group, then the boundary moves over it.
                const ObjectDenseIndex first = bodies.range(static_cast<BodyGroup>(group)).begin;
                swapBodies(bodyIndex, first);
                bodyIndex = first;
                if (group < size_t(BodyGroup::Unused)) counts[group]--;
                counts[group - 1]++;
                starts[group]++;
                group--;
            }
        }

        return bodyIndex;
    }

    void ObjectManager::applyBodyMass(ObjectDenseIndex bodyIndex, Real newMass)
    {
        newMass = std::fmax(Real(0), newMass);
        const Real oldMass = bodies.mass[bodyIndex];

        BodyGroup target;
        if (newMass > Real(0))
        {
            Real inertia = bodies.inertia[bodyIndex];
            if (oldMass > Real(0)) inertia *= newMass / oldMass;

            bodies.mass[bodyIndex] = newMass;
            bodies.invMass[bodyIndex] = Real(1) / newMass;
            bodies.inertia[bodyIndex] = inertia;
            bodies.invInertia[bodyIndex] = ObjectManagerInternal::inverseOrZero(inertia);

            target = BodyGroup::Dynamic;
        }
        else
        {
            bodies.mass[bodyIndex] = Real(0);
            bodies.invMass[bodyIndex] = Real(0);
            bodies.inertia[bodyIndex] = Real(0);
            bodies.invInertia[bodyIndex] = Real(0);
            bodies.velocity[bodyIndex] = Vec2();
            bodies.angularVelocity[bodyIndex] = Real(0);

            bodies.renderOldCom[bodyIndex] = bodies.com[bodyIndex];
            bodies.renderOldRotation[bodyIndex] = bodies.rotation[bodyIndex];
            bodies.renderRotationWrapCount[bodyIndex] = 0;

            target = BodyGroup::Static;
        }

        const BodyGroup current = bodies.groupOf(bodyIndex);
        if (current != target)
        {
            bodyIndex = moveBodyToGroup(bodyIndex, target);
            moveBodyColliders(bodyIndex, target);
            refreshBodyConstraintGroups(bodyIndex);
        }
    }

    void ObjectManager::applyBodyMassFromDensity(ObjectDenseIndex bodyIndex, Real density)
    {
        Real totalArea = Real(0);
        for (const ObjectDenseIndex colliderIndex : bodies.colliderIndices[bodyIndex])
        {
            totalArea += colliderArea(*this, colliderIndex);
        }
        if (totalArea <= Real(0)) return;

        applyBodyMass(bodyIndex, std::fmax(Real(0), density) * totalArea);
    }

    void ObjectManager::recomputeBodyInertia(ObjectDenseIndex bodyIndex)
    {
        const Real mass = bodies.mass[bodyIndex];
        if (mass <= Real(0)) return;

        const std::vector<ObjectDenseIndex>& colliderList = bodies.colliderIndices[bodyIndex];

        Real totalArea = Real(0);
        for (const ObjectDenseIndex colliderIndex : colliderList)
        {
            totalArea += colliderArea(*this, colliderIndex);
        }
        if (totalArea <= Real(0)) return;

        const Real massPerArea = mass / totalArea;

        // Sum of each collider's inertia about its own centroid plus parallel-axis shift to the body COM.
        Real inertia = Real(0);
        for (const ObjectDenseIndex colliderIndex : colliderList)
        {
            const Real area = colliderArea(*this, colliderIndex);
            if (area <= Real(0)) continue;

            const Real colliderMass = massPerArea * area;
            const Vec2 offset = colliders.comOffset[colliderIndex];

            const Real ownInertia = colliderInertia(*this, colliderIndex, colliderMass);
            
            inertia += ownInertia + colliderMass * (offset.x * offset.x + offset.y * offset.y);
        }

        bodies.inertia[bodyIndex] = inertia;
        bodies.invInertia[bodyIndex] = ObjectManagerInternal::inverseOrZero(inertia);
    }

    std::optional<BodyData> ObjectManager::getBodyData(Handle body) const noexcept
    {
        return bodies.getBodyData(bodies.indexOf(body));
    }
}
