#include "SceneEditor.h"
#include "PS_AGONY2D/Objects/ObjectHelpers.h"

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

    void SceneEditor::destroyBody(Handle handle)
    {
        commandQueue.push(SceneCommandType::DestroyBody, handle);
    }

    void SceneEditor::destroyCollider(Handle handle)
    {
        commandQueue.push(SceneCommandType::DestroyCollider, handle);
    }

    void SceneEditor::destroyConstraint(ConstraintType type, Handle handle)
    {
        commandQueue.push(SceneCommandType::DestroyConstraint, handle, 0, 0, static_cast<uint32_t>(type));
    }

    void SceneEditor::queueBodyPosition(Handle body, Vec2 position)
    {
        commandQueue.push(SceneCommandType::SetBodyPosition, body, position.x, position.y);
    }

    void SceneEditor::queueBodyRotation(Handle body, Real rotation)
    {
        commandQueue.push(SceneCommandType::SetBodyRotation, body, rotation);
    }

    void SceneEditor::queueBodyVelocity(Handle body, Vec2 velocity)
    {
        commandQueue.push(SceneCommandType::SetBodyVelocity, body, velocity.x, velocity.y);
    }

    void SceneEditor::queueBodyAngularVelocity(Handle body, Real angularVelocity)
    {
        commandQueue.push(SceneCommandType::SetBodyAngularVelocity, body, angularVelocity);
    }

    void SceneEditor::queueBodyMass(Handle body, Real mass)
    {
        commandQueue.push(SceneCommandType::SetBodyMass, body, mass);
    }

    void SceneEditor::queueBodyInertia(Handle body, Real inertia)
    {
        commandQueue.push(SceneCommandType::SetBodyInertia, body, inertia);
    }

    void SceneEditor::queueBodyLocalCenterOfMass(Handle body, Vec2 localCenterOfMass)
    {
        commandQueue.push(SceneCommandType::SetBodyLocalCenterOfMass, body, localCenterOfMass.x, localCenterOfMass.y);
    }

    void SceneEditor::queueRecomputeBodyInertia(Handle body)
    {
        commandQueue.push(SceneCommandType::RecomputeBodyInertia, body);
    }

    void SceneEditor::queueBodyMassFromDensity(Handle body, Real density)
    {
        commandQueue.push(SceneCommandType::SetBodyMassFromDensity, body, density);
    }

    void SceneEditor::queueColliderLocalOffset(Handle collider, Vec2 localOffset)
    {
        commandQueue.push(SceneCommandType::SetColliderLocalOffset, collider, localOffset.x, localOffset.y);
    }

    void SceneEditor::queueColliderLocalRotation(Handle collider, Real localRotation)
    {
        commandQueue.push(SceneCommandType::SetColliderLocalRotation, collider, localRotation);
    }

    void SceneEditor::queueColliderMaterial(Handle collider, MaterialIndex materialIndex)
    {
        commandQueue.push(SceneCommandType::SetColliderMaterial, collider, 0, 0, static_cast<uint32_t>(materialIndex));
    }

    void SceneEditor::queueCircleRadius(Handle collider, Real radius)
    {
        commandQueue.push(SceneCommandType::SetCircleRadius, collider, radius);
    }

    void SceneEditor::queueBoxSize(Handle collider, Vec2 size)
    {
        commandQueue.push(SceneCommandType::SetBoxSize, collider, size.x, size.y);
    }

    void SceneEditor::queueCapsuleShape(Handle collider, Real length, Real radius)
    {
        commandQueue.push(SceneCommandType::SetCapsuleShape, collider, length, radius);
    }

    bool SceneEditor::queueColliderPolygon(Handle collider, std::span<const Vec2> localVertices)
    {
        return commandQueue.pushPolygon(collider, localVertices);
    }

    void SceneEditor::flushCommands()
    {
        if (!commandQueue.empty())
        {
            for (const SceneCommand& command : commandQueue.getCommands())
            {
                applyCommand(command);
            }
            commandQueue.clear();
        }

        constraintWakeScratch.clear();
        constraintStorage.flushCommands(bodies, constraintWakeScratch);

        wakeBodies(constraintWakeScratch);
    }

    void SceneEditor::wakeBodies(std::span<const Handle> bodyHandles)
    {
        for (const Handle handle : bodyHandles)
        {
            const ObjectDenseIndex bodyIndex = bodies.indexOf(handle);
            if (bodyIndex != Handle::NULL_DENSE_INDEX) sleepManager.wakeBody(bodyIndex);
        }
    }

    void SceneEditor::wakeConstraintPartners(ObjectDenseIndex bodyIndex)
    {
        constraintWakeScratch.clear();
        constraintStorage.appendPartners(bodies, bodyIndex, constraintWakeScratch);
        wakeBodies(constraintWakeScratch);
    }

    void SceneEditor::applyCommand(const SceneCommand& command)
    {
        if (command.type < SceneCommandType::DestroyCollider)
        {
            applyBodyCommand(command);
        }
        else if (command.type < SceneCommandType::DestroyConstraint)
        {
            applyColliderCommand(command);
        }
        else if (command.type < SceneCommandType::COUNT)
        {
            applyConstraintCommand(command);
        }
    }

    void SceneEditor::applyConstraintCommand(const SceneCommand& command)
    {
        // The only command is destroy, so no command type handling.
        const ConstraintType type = static_cast<ConstraintType>(command.index);
        const ObjectDenseIndex index = constraintStorage.getSystem(type).indexOf(command.handle);
        if (index != Handle::NULL_DENSE_INDEX) destroyConstraintInternal(type, index);
    }

    void SceneEditor::applyBodyCommand(const SceneCommand& command)
    {
        using Type = SceneCommandType;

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
            bodyIndex = sleepManager.wakeBody(bodyIndex);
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
            bodies.invInertia[bodyIndex] = ObjectHelpers::inverseOrZero(inertia);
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
                ObjectHelpers::refreshComOffset(bodies, colliders, colliderIndex);
            }
            ObjectHelpers::refreshBoundRadius(bodies, colliders, bodyIndex);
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

    void SceneEditor::applyColliderCommand(const SceneCommand& command)
    {
        using Type = SceneCommandType;

        ObjectDenseIndex colliderIndex = colliders.indexOf(command.handle);
        if (colliderIndex == Handle::NULL_DENSE_INDEX) return;

        staticEdits.markCollider(bodies, colliders, colliderIndex);
        sleepManager.wakeBody(colliders.bodyIndex[colliderIndex]);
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
            ObjectHelpers::refreshComOffset(bodies, colliders, colliderIndex);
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
            ObjectHelpers::setColliderExtents(colliders, colliderIndex, circles.radius[shapeIndex], circles.radius[shapeIndex]);
            spatialDirty = true;
            break;

        case Type::SetBoxSize:
        {
            if (shapeType != ColliderShapeType::Box) break;
            const Real halfWidth = boxes.halfWidth[shapeIndex] = std::fmax(Real(0), command.valueX) * Real(0.5);
            const Real halfHeight = boxes.halfHeight[shapeIndex] = std::fmax(Real(0), command.valueY) * Real(0.5);
            const Real minExtent = std::fmin(halfWidth, halfHeight);
            const Real maxExtent = std::sqrt(halfWidth * halfWidth + halfHeight * halfHeight);
            ObjectHelpers::setColliderExtents(colliders, colliderIndex, minExtent, maxExtent);
            spatialDirty = true;
            break;
        }

        case Type::SetCapsuleShape:
            if (shapeType != ColliderShapeType::Capsule) break;
            capsules.halfLength[shapeIndex] = std::fmax(Real(0), command.valueX) * Real(0.5);
            capsules.radius[shapeIndex] = std::fmax(Real(0), command.valueY);
            ObjectHelpers::setColliderExtents(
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
            ObjectHelpers::refreshComOffset(bodies, colliders, colliderIndex);

            polygons.geometry[shapeIndex] = std::move(pending);
            ObjectHelpers::setColliderExtents(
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

        ObjectHelpers::refreshBoundRadius(bodies, colliders, colliders.bodyIndex[colliderIndex]);
    }
}
