#include "SceneEditor.h"
#include "PS_AGONY3D/Geometry/PhysicsGeometry.h"
#include "PS_AGONY3D/Objects/ObjectHelpers.h"

#include <cmath>

namespace PS_AGONY3D
{
	namespace
	{
		SceneCommandValues toValues(const Vec3& vector) noexcept
		{
			return { vector.x, vector.y, vector.z };
		}

		SceneCommandValues toValues(const Quat& rotation) noexcept
		{
			return { rotation.w, rotation.x, rotation.y, rotation.z };
		}

		SceneCommandValues toValues(const SymmetricMat3& matrix) noexcept
		{
			return { matrix.xx, matrix.yy, matrix.zz, matrix.xy, matrix.xz, matrix.yz };
		}

		Vec3 toVec3(const SceneCommandValues& values) noexcept
		{
			return Vec3(values[0], values[1], values[2]);
		}

		Quat toRotation(const SceneCommandValues& values) noexcept
		{
			return glm::normalize(Quat(values[0], values[1], values[2], values[3]));
		}

		SymmetricMat3 toSymmetricMat3(const SceneCommandValues& values) noexcept
		{
			return { values[0], values[1], values[2], values[3], values[4], values[5] };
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
		commandQueue.push(SceneCommandType::DestroyConstraint, handle, {}, static_cast<uint32_t>(type));
	}

	void SceneEditor::queueBodyPosition(Handle body, const Vec3& position)
	{
		commandQueue.push(SceneCommandType::SetBodyPosition, body, toValues(position));
	}

	void SceneEditor::queueBodyRotation(Handle body, const Quat& rotation)
	{
		commandQueue.push(SceneCommandType::SetBodyRotation, body, toValues(rotation));
	}

	void SceneEditor::queueBodyVelocity(Handle body, const Vec3& velocity)
	{
		commandQueue.push(SceneCommandType::SetBodyVelocity, body, toValues(velocity));
	}

	void SceneEditor::queueBodyAngularVelocity(Handle body, const Vec3& angularVelocity)
	{
		commandQueue.push(SceneCommandType::SetBodyAngularVelocity, body, toValues(angularVelocity));
	}

	void SceneEditor::queueBodyMass(Handle body, Real mass)
	{
		commandQueue.push(SceneCommandType::SetBodyMass, body, { mass });
	}

	void SceneEditor::queueBodyInertia(Handle body, const SymmetricMat3& inertia)
	{
		commandQueue.push(SceneCommandType::SetBodyInertia, body, toValues(inertia));
	}

	void SceneEditor::queueBodyLocalCenterOfMass(Handle body, const Vec3& localCenterOfMass)
	{
		commandQueue.push(SceneCommandType::SetBodyLocalCenterOfMass, body, toValues(localCenterOfMass));
	}

	void SceneEditor::queueRecomputeBodyInertia(Handle body)
	{
		commandQueue.push(SceneCommandType::RecomputeBodyInertia, body);
	}

	void SceneEditor::queueBodyMassFromDensity(Handle body, Real density)
	{
		commandQueue.push(SceneCommandType::SetBodyMassFromDensity, body, { density });
	}

	void SceneEditor::queueColliderLocalOffset(Handle collider, const Vec3& localOffset)
	{
		commandQueue.push(SceneCommandType::SetColliderLocalOffset, collider, toValues(localOffset));
	}

	void SceneEditor::queueColliderLocalRotation(Handle collider, const Quat& localRotation)
	{
		commandQueue.push(SceneCommandType::SetColliderLocalRotation, collider, toValues(localRotation));
	}

	void SceneEditor::queueColliderMaterial(Handle collider, MaterialIndex materialIndex)
	{
		commandQueue.push(SceneCommandType::SetColliderMaterial, collider, {}, static_cast<uint32_t>(materialIndex));
	}

	void SceneEditor::queueSphereRadius(Handle collider, Real radius)
	{
		commandQueue.push(SceneCommandType::SetSphereRadius, collider, { radius });
	}

	void SceneEditor::queueBoxSize(Handle collider, const Vec3& size)
	{
		commandQueue.push(SceneCommandType::SetBoxSize, collider, toValues(size));
	}

	void SceneEditor::queueCapsuleShape(Handle collider, Real length, Real radius)
	{
		commandQueue.push(SceneCommandType::SetCapsuleShape, collider, { length, radius });
	}

	bool SceneEditor::queueColliderPolyhedron(Handle collider, std::span<const Vec3> localVertices)
	{
		return commandQueue.pushPolyhedron(collider, localVertices);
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
			const DenseIndex bodyIndex = bodies.indexOf(handle);
			if (bodyIndex != Handle::NULL_DENSE_INDEX)
			{
				sleepManager.wakeBody(bodyIndex);
			}
		}
	}

	void SceneEditor::wakeConstraintPartners(DenseIndex bodyIndex)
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
		// Destroy is the only constraint command.
		const ConstraintType type = static_cast<ConstraintType>(command.index);
		const DenseIndex constraintIndex = constraintStorage.getSystem(type).indexOf(command.handle);
		if (constraintIndex != Handle::NULL_DENSE_INDEX)
		{
			destroyConstraintInternal(type, constraintIndex);
		}
	}

	void SceneEditor::applyBodyCommand(const SceneCommand& command)
	{
		using Type = SceneCommandType;

		DenseIndex bodyIndex = bodies.indexOf(command.handle);
		if (bodyIndex == Handle::NULL_DENSE_INDEX)
		{
			return;
		}

		switch (command.type)
		{
		case Type::SetBodyPosition:
		case Type::SetBodyRotation:
		case Type::SetBodyMass:
		case Type::SetBodyLocalCenterOfMass:
		case Type::SetBodyMassFromDensity:
			staticEdits.markBody(getStaticEditContext(), bodyIndex);
			// Static bodies belong to no island, so their constraint partners are woken directly.
			if (bodies.inGroup(bodyIndex, BodyGroup::Static))
			{
				wakeConstraintPartners(bodyIndex);
			}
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
			const Vec3 centerOfMass = toVec3(command.values) + bodies.rotation[bodyIndex] * bodies.localCenterOfMass[bodyIndex];
			bodies.com[bodyIndex] = centerOfMass;
			bodies.renderOldCom[bodyIndex] = centerOfMass; // Teleport: no render interpolation.
			spatialDirty = true;
			break;
		}

		case Type::SetBodyRotation:
		{
			const Quat rotation = toRotation(command.values);
			bodies.rotation[bodyIndex] = rotation;
			bodies.renderOldRotation[bodyIndex] = rotation;
			spatialDirty = true;
			break;
		}

		case Type::SetBodyVelocity:
			bodies.velocity[bodyIndex] = toVec3(command.values);
			break;

		case Type::SetBodyAngularVelocity:
			bodies.angularVelocity[bodyIndex] = toVec3(command.values);
			break;

		case Type::SetBodyMass:
			applyBodyMass(bodyIndex, command.values[0]);
			break;

		case Type::SetBodyInertia:
			if (bodies.invMass[bodyIndex] == Real(0))
			{
				break;
			}
			bodies.invInertia[bodyIndex] = inverseOrZero(toSymmetricMat3(command.values));
			break;

		case Type::SetBodyLocalCenterOfMass:
		{
			// The body origin stays in place, so the world COM moves.
			const Vec3 localCenterOfMass = toVec3(command.values);
			bodies.com[bodyIndex] += bodies.rotation[bodyIndex] * (localCenterOfMass - bodies.localCenterOfMass[bodyIndex]);
			bodies.renderOldCom[bodyIndex] = bodies.com[bodyIndex];
			bodies.localCenterOfMass[bodyIndex] = localCenterOfMass;
			for (const DenseIndex colliderIndex : bodies.colliderIndices[bodyIndex])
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
			applyBodyMassFromDensity(bodyIndex, command.values[0]);
			break;

		default:
			break;
		}
	}

	void SceneEditor::applyColliderCommand(const SceneCommand& command)
	{
		using Type = SceneCommandType;

		DenseIndex colliderIndex = colliders.indexOf(command.handle);
		if (colliderIndex == Handle::NULL_DENSE_INDEX)
		{
			return;
		}

		staticEdits.markCollider(getStaticEditContext(), colliderIndex);
		sleepManager.wakeBody(colliders.bodyIndex[colliderIndex]);
		colliderIndex = colliders.indexOfUnchecked(command.handle);
		const DenseIndex shapeIndex = colliders.shapeIndex[colliderIndex];
		const ColliderShapeType shapeType = ColliderShapeType(colliders.shapeType[colliderIndex]);

		switch (command.type)
		{
		case Type::DestroyCollider:
			destroyColliderImmediate(colliderIndex);
			return;

		case Type::SetColliderLocalOffset:
			colliders.localOffset[colliderIndex] = toVec3(command.values);
			ObjectHelpers::refreshComOffset(bodies, colliders, colliderIndex);
			spatialDirty = true;
			break;

		case Type::SetColliderLocalRotation:
			colliders.localRotation[colliderIndex] = toRotation(command.values);
			spatialDirty = true;
			break;

		case Type::SetColliderMaterial:
			colliders.materialIndex[colliderIndex] = materialManager.validMaterialIndex(command.index);
			break;

		case Type::SetSphereRadius:
		{
			if (shapeType != ColliderShapeType::Sphere)
			{
				break;
			}
			const Real radius = std::fmax(Real(0), command.values[0]);
			spheres.radius[shapeIndex] = radius;
			ObjectHelpers::setColliderExtents(colliders, colliderIndex, radius, radius);
			spatialDirty = true;
			break;
		}

		case Type::SetBoxSize:
		{
			if (shapeType != ColliderShapeType::Box)
			{
				break;
			}
			const Vec3 halfExtents = glm::max(toVec3(command.values), Vec3(0)) * Real(0.5);
			boxes.halfWidth[shapeIndex] = halfExtents.x;
			boxes.halfHeight[shapeIndex] = halfExtents.y;
			boxes.halfDepth[shapeIndex] = halfExtents.z;
			const Real minExtent = std::fmin(halfExtents.x, std::fmin(halfExtents.y, halfExtents.z));
			const Real maxExtent = glm::length(halfExtents);
			ObjectHelpers::setColliderExtents(colliders, colliderIndex, minExtent, maxExtent);
			spatialDirty = true;
			break;
		}

		case Type::SetCapsuleShape:
		{
			if (shapeType != ColliderShapeType::Capsule)
			{
				break;
			}
			const Real halfLength = std::fmax(Real(0), command.values[0]) * Real(0.5);
			const Real radius = std::fmax(Real(0), command.values[1]);
			capsules.halfLength[shapeIndex] = halfLength;
			capsules.radius[shapeIndex] = radius;
			ObjectHelpers::setColliderExtents(colliders, colliderIndex, radius, halfLength + radius);
			spatialDirty = true;
			break;
		}

		case Type::SetPolyhedronGeometry:
		{
			if (shapeType != ColliderShapeType::Polyhedron) break;
			// Recenter on the centroid so CCD always applies; the shift goes into the collider's local offset,
			// so the visual placement is unchanged.
			PolyhedronGeometry& pending = commandQueue.getPendingPolyhedron(command.index);
			const Vec3 centroid = PhysicsGeometry::calculatePolyhedronMassProperties(pending).centroid;
			pending.translate(-centroid);

			colliders.localOffset[colliderIndex] += colliders.localRotation[colliderIndex] * centroid;
			ObjectHelpers::refreshComOffset(bodies, colliders, colliderIndex);

			polyhedra.geometry[shapeIndex] = std::move(pending);
			ObjectHelpers::setColliderExtents(
				colliders, colliderIndex,
				PhysicsGeometry::calculatePolyhedronInnerRadius(polyhedra.geometry[shapeIndex]),
				PhysicsGeometry::calculatePolyhedronOuterRadius(polyhedra.geometry[shapeIndex])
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
