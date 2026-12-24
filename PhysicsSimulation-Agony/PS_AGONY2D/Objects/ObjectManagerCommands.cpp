#include "ObjectManager.h"
#include "ObjectManagerInternal.h"

#include "PS_AGONY2D/Geometry/PhysicsGeometry.h"

#include "PS_AGONY2D/Constants.h"

#include <cmath>

namespace PS_AGONY2D
{
    namespace
    {
        Real wrapAngle(Real angle)
        {
            Real wrapped = std::fmod(angle, Constants::TWO_PI);
            if (wrapped < Real(0)) wrapped += Constants::TWO_PI;
            return wrapped;
        }
    }

    void ObjectManager::destroyBody(Handle handle)
    {
        commandQueue.push(ObjectCommandType::DestroyBody, handle);
    }

    void ObjectManager::destroyCollider(Handle handle)
    {
        commandQueue.push(ObjectCommandType::DestroyCollider, handle);
    }

    void ObjectManager::destroyConstraint(ConstraintType type, Handle handle)
    {
        commandQueue.push(ObjectCommandType::DestroyConstraint, handle, 0, 0, static_cast<uint32_t>(type));
    }

    void ObjectManager::queueBodyPosition(Handle body, Vec2 position)
    {
        commandQueue.push(ObjectCommandType::SetBodyPosition, body, position.x, position.y);
    }

    void ObjectManager::queueBodyRotation(Handle body, Real rotation)
    {
        commandQueue.push(ObjectCommandType::SetBodyRotation, body, rotation);
    }

    void ObjectManager::queueBodyVelocity(Handle body, Vec2 velocity)
    {
        commandQueue.push(ObjectCommandType::SetBodyVelocity, body, velocity.x, velocity.y);
    }

    void ObjectManager::queueBodyAngularVelocity(Handle body, Real angularVelocity)
    {
        commandQueue.push(ObjectCommandType::SetBodyAngularVelocity, body, angularVelocity);
    }

    void ObjectManager::queueBodyMass(Handle body, Real mass)
    {
        commandQueue.push(ObjectCommandType::SetBodyMass, body, mass);
    }

    void ObjectManager::queueBodyInertia(Handle body, Real inertia)
    {
        commandQueue.push(ObjectCommandType::SetBodyInertia, body, inertia);
    }

    void ObjectManager::queueBodyLocalCenterOfMass(Handle body, Vec2 localCenterOfMass)
    {
        commandQueue.push(ObjectCommandType::SetBodyLocalCenterOfMass, body, localCenterOfMass.x, localCenterOfMass.y);
    }

    void ObjectManager::queueRecomputeBodyInertia(Handle body)
    {
        commandQueue.push(ObjectCommandType::RecomputeBodyInertia, body);
    }

    void ObjectManager::queueBodyMassFromDensity(Handle body, Real density)
    {
        commandQueue.push(ObjectCommandType::SetBodyMassFromDensity, body, density);
    }

    void ObjectManager::queueColliderLocalOffset(Handle collider, Vec2 localOffset)
    {
        commandQueue.push(ObjectCommandType::SetColliderLocalOffset, collider, localOffset.x, localOffset.y);
    }

    void ObjectManager::queueColliderLocalRotation(Handle collider, Real localRotation)
    {
        commandQueue.push(ObjectCommandType::SetColliderLocalRotation, collider, localRotation);
    }

    void ObjectManager::queueColliderMaterial(Handle collider, MaterialIndex materialIndex)
    {
        commandQueue.push(ObjectCommandType::SetColliderMaterial, collider, 0, 0, static_cast<uint32_t>(materialIndex));
    }

    void ObjectManager::queueCircleRadius(Handle collider, Real radius)
    {
        commandQueue.push(ObjectCommandType::SetCircleRadius, collider, radius);
    }

    void ObjectManager::queueBoxSize(Handle collider, Vec2 size)
    {
        commandQueue.push(ObjectCommandType::SetBoxSize, collider, size.x, size.y);
    }

    void ObjectManager::queueCapsuleShape(Handle collider, Real length, Real radius)
    {
        commandQueue.push(ObjectCommandType::SetCapsuleShape, collider, length, radius);
    }

    bool ObjectManager::queueColliderPolygon(Handle collider, std::span<const Vec2> localVertices)
    {
        return commandQueue.pushPolygon(collider, localVertices);
    }

    void ObjectManager::flushCommands()
    {
        if (!commandQueue.empty())
        {
            for (const ObjectCommand& command : commandQueue.getCommands())
            {
                applyCommand(command);
            }
            commandQueue.clear();
        }

        constraintWakeScratch.clear();
        for (IConstraintSystem* system : constraintSystems)
        {
            if (system) system->flushCommands(bodies, constraintWakeScratch);
        }

        wakeBodies(constraintWakeScratch);
    }

    void ObjectManager::wakeBodies(std::span<const Handle> bodyHandles)
    {
        for (const Handle handle : bodyHandles)
        {
            const ObjectDenseIndex bodyIndex = bodies.indexOf(handle);
            if (bodyIndex != Handle::NULL_DENSE_INDEX) wakeBody(bodyIndex);
        }
    }

    void ObjectManager::wakeConstraintPartners(ObjectDenseIndex bodyIndex)
    {
        constraintWakeScratch.clear();
        for (const BodyAttachment& attachment : bodies.attachments[bodyIndex])
        {
            ObjectDenseIndex bodyIndexA, bodyIndexB;
            constraintSystems[size_t(attachment.type)]->getBodyIndices(attachment.objectIndex, bodyIndexA, bodyIndexB);

            const ObjectDenseIndex partnerIndex = bodyIndexA == bodyIndex ? bodyIndexB : bodyIndexA;
            if (partnerIndex != Handle::NULL_DENSE_INDEX)
            {
                constraintWakeScratch.push_back(bodies.handleAtUnchecked(partnerIndex));
            }
        }
        wakeBodies(constraintWakeScratch);
    }

    void ObjectManager::applyCommand(const ObjectCommand& command)
    {
        if (command.type < ObjectCommandType::DestroyCollider)
        {
            applyBodyCommand(command);
        }
        else if (command.type < ObjectCommandType::DestroyConstraint)
        {
            applyColliderCommand(command);
        }
        else if (command.type < ObjectCommandType::COUNT)
        {
            applyConstraintCommand(command);
        }
    }

    void ObjectManager::applyConstraintCommand(const ObjectCommand& command)
    {
        // The only command is destroy, so no command type handling.
        const ConstraintType type = static_cast<ConstraintType>(command.index);
        const ObjectDenseIndex index = constraintSystems[size_t(type)]->indexOf(command.handle);
        if (index != Handle::NULL_DENSE_INDEX) destroyConstraintInternal(type, index);
    }

    void ObjectManager::applyBodyCommand(const ObjectCommand& command)
    {
        using Type = ObjectCommandType;

        ObjectDenseIndex bodyIndex = bodies.indexOf(command.handle);
        if (bodyIndex == Handle::NULL_DENSE_INDEX) return;

        switch (command.type)
        {
        case Type::SetBodyPosition:
        case Type::SetBodyRotation:
        case Type::SetBodyMass:
        case Type::SetBodyLocalCenterOfMass:
        case Type::SetBodyMassFromDensity:
            staticEdits.markBody(bodies, colliders, bodyIndex);
            // Static bodies belong to no island, so their constraint partners are woken directly.
            if (bodies.inGroup(bodyIndex, BodyGroup::Static)) wakeConstraintPartners(bodyIndex);
            break;
        default:
            break;
        }

        if (command.type != Type::DestroyBody)
        {
            bodyIndex = wakeBody(bodyIndex);
        }

        switch (command.type)
        {
        case Type::DestroyBody:
            destroyBodyImmediate(bodyIndex);
            break;

        case Type::SetBodyPosition:
        {
            const Real rotation = bodies.rotation[bodyIndex];
            const Real cosR = std::cos(rotation);
            const Real sinR = std::sin(rotation);
            const Vec2 localCOM = bodies.localCenterOfMass[bodyIndex];
            const Real x = command.valueX + cosR * localCOM.x - sinR * localCOM.y;
            const Real y = command.valueY + sinR * localCOM.x + cosR * localCOM.y;
            bodies.com[bodyIndex] = { x, y };
            bodies.renderOldCom[bodyIndex] = { x, y }; // Teleport: no render interpolation.
            spatialDirty = true;
            break;
        }

        case Type::SetBodyRotation:
        {
            const Real rotation = wrapAngle(command.valueX);
            bodies.rotation[bodyIndex] = rotation;
            bodies.rotationCos[bodyIndex] = std::cos(rotation);
            bodies.rotationSin[bodyIndex] = std::sin(rotation);
            bodies.renderOldRotation[bodyIndex] = rotation;
            bodies.renderRotationWrapCount[bodyIndex] = Real(0);
            spatialDirty = true;
            break;
        }

        case Type::SetBodyVelocity:
            bodies.velocity[bodyIndex] = { command.valueX, command.valueY };
            break;

        case Type::SetBodyAngularVelocity:
            bodies.angularVelocity[bodyIndex] = command.valueX;
            break;

        case Type::SetBodyMass:
            applyBodyMass(bodyIndex, command.valueX);
            break;

        case Type::SetBodyInertia:
        {
            if (bodies.invMass[bodyIndex] == 0) break;
            const Real inertia = std::fmax(Real(0), command.valueX);
            bodies.inertia[bodyIndex] = inertia;
            bodies.invInertia[bodyIndex] = ObjectManagerInternal::inverseOrZero(inertia);
            break;
        }

        case Type::SetBodyLocalCenterOfMass:
        {
            // The body origin stays in place, so the world COM moves.
            const Real rotation = bodies.rotation[bodyIndex];
            const Real cosR = std::cos(rotation);
            const Real sinR = std::sin(rotation);
            const Vec2 delta = Vec2(command.valueX, command.valueY) - bodies.localCenterOfMass[bodyIndex];
            bodies.com[bodyIndex].x += cosR * delta.x - sinR * delta.y;
            bodies.com[bodyIndex].y += sinR * delta.x + cosR * delta.y;
            bodies.renderOldCom[bodyIndex] = bodies.com[bodyIndex];
            bodies.localCenterOfMass[bodyIndex] = { command.valueX, command.valueY };
            for (const ObjectDenseIndex colliderIndex : bodies.colliderIndices[bodyIndex])
            {
                ObjectManagerInternal::refreshComOffset(bodies, colliders, colliderIndex);
            }
            ObjectManagerInternal::refreshBoundRadius(bodies, colliders, bodyIndex);
            spatialDirty = true;
            break;
        }

        case Type::RecomputeBodyInertia:
            recomputeBodyInertia(bodyIndex);
            break;

        case Type::SetBodyMassFromDensity:
            applyBodyMassFromDensity(bodyIndex, command.valueX);
            break;

        default:
            break;
        }
    }

    void ObjectManager::applyColliderCommand(const ObjectCommand& command)
    {
        using Type = ObjectCommandType;

        ObjectDenseIndex colliderIndex = colliders.indexOf(command.handle);
        if (colliderIndex == Handle::NULL_DENSE_INDEX) return;

        staticEdits.markCollider(bodies, colliders, colliderIndex);
        wakeBody(colliders.bodyIndex[colliderIndex]);
        colliderIndex = colliders.indexOfUnchecked(command.handle);
        const ObjectDenseIndex shapeIndex = colliders.shapeIndex[colliderIndex];
        const ColliderShapeType shapeType = colliders.shapeType[colliderIndex];

        switch (command.type)
        {
        case Type::DestroyCollider:
            destroyColliderImmediate(colliderIndex);
            return;

        case Type::SetColliderLocalOffset:
            colliders.localOffset[colliderIndex] = { command.valueX, command.valueY };
            ObjectManagerInternal::refreshComOffset(bodies, colliders, colliderIndex);
            spatialDirty = true;
            break;

        case Type::SetColliderLocalRotation:
            colliders.localRotation[colliderIndex] = wrapAngle(command.valueX);
            spatialDirty = true;
            break;

        case Type::SetColliderMaterial:
            colliders.materialIndex[colliderIndex] = materialManager.validMaterialIndex(command.index);
            break;

        case Type::SetCircleRadius:
            if (shapeType != ColliderShapeType::Circle) break;
            circles.radius[shapeIndex] = std::fmax(Real(0), command.valueX);
            ObjectManagerInternal::setColliderExtents(colliders, colliderIndex, circles.radius[shapeIndex], circles.radius[shapeIndex]);
            spatialDirty = true;
            break;

        case Type::SetBoxSize:
        {
            if (shapeType != ColliderShapeType::Box) break;
            const Real halfWidth = boxes.halfWidth[shapeIndex] = std::fmax(Real(0), command.valueX) * Real(0.5);
            const Real halfHeight = boxes.halfHeight[shapeIndex] = std::fmax(Real(0), command.valueY) * Real(0.5);
            const Real minExtent = std::fmin(halfWidth, halfHeight);
            const Real maxExtent = std::sqrt(halfWidth * halfWidth + halfHeight * halfHeight);
            ObjectManagerInternal::setColliderExtents(colliders, colliderIndex, minExtent, maxExtent);
            spatialDirty = true;
            break;
        }

        case Type::SetCapsuleShape:
            if (shapeType != ColliderShapeType::Capsule) break;
            capsules.halfLength[shapeIndex] = std::fmax(Real(0), command.valueX) * Real(0.5);
            capsules.radius[shapeIndex] = std::fmax(Real(0), command.valueY);
            ObjectManagerInternal::setColliderExtents(
                colliders, colliderIndex,
                capsules.radius[shapeIndex], capsules.halfLength[shapeIndex] + capsules.radius[shapeIndex]
            );
            spatialDirty = true;
            break;

        case Type::SetPolygonGeometry:
        {
            if (shapeType != ColliderShapeType::Polygon) break;
            // Recenter on the centroid (inside a convex polygon) so CCD always applies; the shift goes into the
            // collider's local offset (rotated by its current local rotation), so the visual placement is unchanged.
            PolygonGeometry& pending = commandQueue.getPendingPolygon(command.index);
            const Vec2 centroid = PhysicsGeometry::calculatePolygonInertia(Real(1), pending, std::nullopt).second;
            for (Vec2& vertex : pending) vertex -= centroid;

            const Real cosL = std::cos(colliders.localRotation[colliderIndex]);
            const Real sinL = std::sin(colliders.localRotation[colliderIndex]);
            colliders.localOffset[colliderIndex].x += cosL * centroid.x - sinL * centroid.y;
            colliders.localOffset[colliderIndex].y += sinL * centroid.x + cosL * centroid.y;
            ObjectManagerInternal::refreshComOffset(bodies, colliders, colliderIndex);

            polygons.geometry[shapeIndex] = std::move(pending);
            ObjectManagerInternal::setColliderExtents(
                colliders, colliderIndex,
                PhysicsGeometry::calculatePolygonInnerRadius(polygons.geometry[shapeIndex]),
                PhysicsGeometry::calculatePolygonOuterRadius(polygons.geometry[shapeIndex])
            );
            spatialDirty = true;
            break;
        }

        default:
            break;
        }

        ObjectManagerInternal::refreshBoundRadius(bodies, colliders, colliders.bodyIndex[colliderIndex]);
    }
}
