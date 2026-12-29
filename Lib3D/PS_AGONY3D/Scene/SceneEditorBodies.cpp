#include "SceneEditor.h"
#include "PS_AGONY3D/Objects/ObjectHelpers.h"

#include "PS_AGONY3D/Geometry/PhysicsGeometry.h"
#include "PS_AGONY3D/Geometry/PolyhedronBuild.h"

#include "Common/Constants.h"

#include <cmath>
#include <iostream>

namespace PS_AGONY3D
{
	namespace
	{
		Real colliderVolume(const ObjectStorage& objects, DenseIndex colliderIndex)
		{
			const DenseIndex shapeIndex = objects.colliders.shapeIndex[colliderIndex];
			switch (ColliderShapeType(objects.colliders.shapeType[colliderIndex]))
			{
			case ColliderShapeType::Sphere:
			{
				const Real radius = objects.spheres.radius[shapeIndex];
				return Real(4) / Real(3) * Constants::PI * radius * radius * radius;
			}
			case ColliderShapeType::Box:
				return PhysicsGeometry::calculateBoxVolume(
					objects.boxes.halfWidth[shapeIndex] * Real(2),
					objects.boxes.halfHeight[shapeIndex] * Real(2),
					objects.boxes.halfDepth[shapeIndex] * Real(2)
				);
			case ColliderShapeType::Polyhedron:
				return PhysicsGeometry::calculatePolyhedronMassProperties(objects.polyhedra.geometry[shapeIndex]).volume;
			case ColliderShapeType::Capsule:
				return PhysicsGeometry::calculateCapsuleVolume(objects.capsules.halfLength[shapeIndex], objects.capsules.radius[shapeIndex]);
			default:
				return Real(0);
			}
		}

		// About the body center of mass.
		SymmetricMat3 colliderInertia(const ObjectStorage& objects, DenseIndex colliderIndex, Real colliderMass)
		{
			const DenseIndex shapeIndex = objects.colliders.shapeIndex[colliderIndex];
			switch (ColliderShapeType(objects.colliders.shapeType[colliderIndex]))
			{
			case ColliderShapeType::Sphere:
				return PhysicsGeometry::calculateSphereInertia(
					colliderMass,
					objects.spheres.radius[shapeIndex],
					objects.colliders.comOffset[colliderIndex]
				);
			case ColliderShapeType::Box:
			{
				// The box tensor is collider-local: rotate it into body space, then shift to the body COM.
				const SymmetricMat3 localInertia = PhysicsGeometry::calculateBoxInertia(
					colliderMass,
					objects.boxes.halfWidth[shapeIndex] * Real(2),
					objects.boxes.halfHeight[shapeIndex] * Real(2),
					objects.boxes.halfDepth[shapeIndex] * Real(2),
					Vec3(0)
				);
				SymmetricMat3 inertia = rotateTensor(glm::mat3_cast(objects.colliders.localRotation[colliderIndex]), localInertia);
				inertia += pointMassInertia(colliderMass, objects.colliders.comOffset[colliderIndex]);
				return inertia;
			}
			case ColliderShapeType::Polyhedron:
			{
				// Polyhedra are centroid-centered, so the collider origin is their centroid.
				const PhysicsGeometry::PolyhedronMassProperties properties =
					PhysicsGeometry::calculatePolyhedronMassProperties(objects.polyhedra.geometry[shapeIndex]);
				if (properties.volume <= Real(0)) return SymmetricMat3{};

				SymmetricMat3 inertia = rotateTensor(glm::mat3_cast(objects.colliders.localRotation[colliderIndex]), properties.inertia);
				inertia *= colliderMass / properties.volume;
				inertia += pointMassInertia(colliderMass, objects.colliders.comOffset[colliderIndex]);
				return inertia;
			}
			case ColliderShapeType::Capsule:
			{
				const SymmetricMat3 localInertia = PhysicsGeometry::calculateCapsuleInertia(
					colliderMass,
					objects.capsules.halfLength[shapeIndex],
					objects.capsules.radius[shapeIndex],
					Vec3(0)
				);
				SymmetricMat3 inertia = rotateTensor(glm::mat3_cast(objects.colliders.localRotation[colliderIndex]), localInertia);
				inertia += pointMassInertia(colliderMass, objects.colliders.comOffset[colliderIndex]);
				return inertia;
			}
			default:
				return SymmetricMat3{};
			}
		}
	}

	std::optional<DenseIndex> SceneEditor::createBody(const CreateParams::Body& params)
	{
		const Real mass = std::fmax(Real(0), params.mass);

		return appendBody(
			params.position, params.velocity, params.rotation, params.angularVelocity,
			mass, params.inertia, params.centerOfMass.value_or(Vec3(0))
		);
	}

	std::optional<DenseIndex> SceneEditor::createSphere(const CreateParams::Sphere& params)
	{
		const Real mass = std::fmax(Real(0), params.base.mass);
		const Real radius = std::fmax(Real(0), params.radius);
		const Vec3 centerOfMass = params.base.centerOfMass.value_or(Vec3(0));

		const DenseIndex newBodyIndex = appendBody(
			params.base.position, params.base.velocity, params.base.rotation, params.base.angularVelocity,
			mass, PhysicsGeometry::calculateSphereInertia(mass, radius, centerOfMass), centerOfMass
		);

		createSphereCollider({
			.base = { .bodyHandle = bodies.handleAtUnchecked(newBodyIndex), .materialIndex = params.base.materialIndex },
			.radius = radius
			});

		return newBodyIndex;
	}

	std::optional<DenseIndex> SceneEditor::createBox(const CreateParams::Box& params)
	{
		const Real mass = std::fmax(Real(0), params.base.mass);
		const Vec3 size = glm::max(params.size, Vec3(0));
		const Vec3 centerOfMass = params.base.centerOfMass.value_or(Vec3(0));

		const DenseIndex newBodyIndex = appendBody(
			params.base.position, params.base.velocity, params.base.rotation, params.base.angularVelocity,
			mass, PhysicsGeometry::calculateBoxInertia(mass, size.x, size.y, size.z, centerOfMass), centerOfMass
		);

		createBoxCollider({
			.base = { .bodyHandle = bodies.handleAtUnchecked(newBodyIndex), .materialIndex = params.base.materialIndex },
			.size = size
			});

		return newBodyIndex;
	}

	std::optional<DenseIndex> SceneEditor::createPolyhedron(const CreateParams::Polyhedron& params)
	{
		if (params.localVertices.data() == nullptr)
		{
			std::cerr << "[AGONY][Simulation::createPolyhedron]: Failed to create a polyhedron: Vertices container is nullptr.\n";
			return std::nullopt;
		}

		const Real mass = std::fmax(Real(0), params.base.mass);

		// Decompose BEFORE touching storage so a failure leaves no orphan body.
		PhysicsGeometry::PolyhedronBuild build = PhysicsGeometry::buildPolyhedron(
			params.localVertices, mass, params.base.centerOfMass
		);
		if (!build.ok())
		{
			std::cerr << "[AGONY][Simulation::createPolyhedron]: Failed to create a polyhedron: "
				<< PhysicsGeometry::polyhedronBuildErrorMessage(build.error) << "\n";
			return std::nullopt;
		}

		// The hull is centered on the true COM, so the body origin sits there.
		const Vec3 origin = params.base.position + glm::normalize(params.base.rotation) * build.trueCenterOfMass;

		const DenseIndex newBodyIndex = appendBody(
			origin, params.base.velocity, params.base.rotation, params.base.angularVelocity,
			mass, build.inertia, build.neededCenterOfMass
		);

		const MaterialIndex materialIndex = materialManager.validMaterialIndex(params.base.materialIndex);

		for (PhysicsGeometry::HullMesh& piece : build.pieces)
		{
			createConvexPolyhedronColliderInternal(
				newBodyIndex, Vec3(0), Quat(1, 0, 0, 0), materialIndex, std::move(piece)
			);
		}

		return newBodyIndex;
	}

	std::optional<DenseIndex> SceneEditor::createCapsule(const CreateParams::Capsule& params)
	{
		Vec3 position = params.base.position;
		Quat rotation = params.base.rotation;
		Real length = std::fmax(Real(0), params.length);
		if (params.begin && params.end)
		{
			const Vec3 axis = *params.end - *params.begin;
			length = glm::length(axis);
			position = (*params.begin + *params.end) * Real(0.5);
			rotation = ObjectHelpers::rotationFromUpAxis(axis);
		}

		const Real mass = std::fmax(Real(0), params.base.mass);
		const Real radius = std::fmax(Real(0), params.radius);
		const Vec3 centerOfMass = params.base.centerOfMass.value_or(Vec3(0));

		const DenseIndex newBodyIndex = appendBody(
			position, params.base.velocity, rotation, params.base.angularVelocity,
			mass, PhysicsGeometry::calculateCapsuleInertia(mass, length * Real(0.5), radius, centerOfMass), centerOfMass
		);

		createCapsuleCollider({
			.base = { .bodyHandle = bodies.handleAtUnchecked(newBodyIndex), .materialIndex = params.base.materialIndex },
			.length = length,
			.radius = radius
			});

		return newBodyIndex;
	}

	DenseIndex SceneEditor::appendBody(
		const Vec3& position, const Vec3& velocity, const Quat& rotation, const Vec3& angularVelocity,
		Real mass, const SymmetricMat3& inertia, const Vec3& localCenterOfMass
	)
	{
		const Quat normalizedRotation = glm::normalize(rotation);
		const Real invMass = ObjectHelpers::inverseOrZero(mass);
		const SymmetricMat3 invInertia = mass > Real(0) ? inverseOrZero(inertia) : SymmetricMat3{};

		const DenseIndex index = bodies.append(
			position + normalizedRotation * localCenterOfMass, velocity, normalizedRotation, angularVelocity,
			mass, invMass, invInertia, localCenterOfMass
		);
		return objectStorage.moveBodyToGroup(index, invMass == Real(0) ? BodyGroup::Static : BodyGroup::Dynamic);
	}

	void SceneEditor::destroyBodyImmediate(DenseIndex bodyIndex)
	{
		if (bodyIndex >= bodies.getCount())
		{
			return;
		}

		// Removing a body from a sleeping island invalidates its rest state: wake the island.
		bodyIndex = sleepManager.wakeBody(bodyIndex);

		// Waking the other bodies of constraints moves indices, so the body is tracked by handle.
		const Handle bodyHandle = bodies.handleAtUnchecked(bodyIndex);
		for (;;)
		{
			bodyIndex = bodies.indexOfUnchecked(bodyHandle);
			const auto& attachments = bodies.attachments[bodyIndex];
			if (attachments.empty())
			{
				break;
			}

			const BodyAttachment attachment = attachments.back();
			destroyConstraintInternal(ConstraintType(attachment.type), attachment.objectIndex);
		}

		while (!bodies.colliderIndices[bodyIndex].empty())
		{
			const DenseIndex colliderIndex = bodies.colliderIndices[bodyIndex].back();
			destroyColliderInternal(bodyIndex, colliderIndex);
		}

		objectStorage.moveBodyToGroup(bodyIndex, BodyGroup::Unused);
		bodies.popBack();
	}

	void SceneEditor::applyBodyMass(DenseIndex bodyIndex, Real newMass)
	{
		newMass = std::fmax(Real(0), newMass);
		const Real oldMass = bodies.mass[bodyIndex];

		BodyGroup target;
		if (newMass > Real(0))
		{
			if (oldMass > Real(0))
			{
				bodies.invInertia[bodyIndex] *= oldMass / newMass;
			}

			bodies.mass[bodyIndex] = newMass;
			bodies.invMass[bodyIndex] = Real(1) / newMass;

			target = BodyGroup::Dynamic;
		}
		else
		{
			bodies.mass[bodyIndex] = Real(0);
			bodies.invMass[bodyIndex] = Real(0);
			bodies.invInertia[bodyIndex] = SymmetricMat3{};
			bodies.velocity[bodyIndex] = Vec3(0);
			bodies.angularVelocity[bodyIndex] = Vec3(0);

			bodies.renderOldCom[bodyIndex] = bodies.com[bodyIndex];
			bodies.renderOldRotation[bodyIndex] = bodies.rotation[bodyIndex];

			target = BodyGroup::Static;
		}

		if (bodies.groupOf(bodyIndex) != target)
		{
			bodyIndex = objectStorage.moveBodyToGroup(bodyIndex, target);
			objectStorage.moveBodyColliders(bodyIndex, target);
			constraintStorage.refreshBodyGroups(bodies, bodyIndex);
		}
	}

	void SceneEditor::applyBodyMassFromDensity(DenseIndex bodyIndex, Real density)
	{
		Real totalVolume = Real(0);
		for (const DenseIndex colliderIndex : bodies.colliderIndices[bodyIndex])
		{
			totalVolume += colliderVolume(objectStorage, colliderIndex);
		}
		if (totalVolume <= Real(0))
		{
			return;
		}

		applyBodyMass(bodyIndex, std::fmax(Real(0), density) * totalVolume);
	}

	void SceneEditor::recomputeBodyInertia(DenseIndex bodyIndex)
	{
		const Real mass = bodies.mass[bodyIndex];
		if (mass <= Real(0))
		{
			return;
		}

		const std::span<const DenseIndex> colliderList = bodies.colliderIndices[bodyIndex];

		Real totalVolume = Real(0);
		for (const DenseIndex colliderIndex : colliderList)
		{
			totalVolume += colliderVolume(objectStorage, colliderIndex);
		}
		if (totalVolume <= Real(0))
		{
			return;
		}

		const Real massPerVolume = mass / totalVolume;

		SymmetricMat3 inertia{};
		for (const DenseIndex colliderIndex : colliderList)
		{
			const Real colliderMass = massPerVolume * colliderVolume(objectStorage, colliderIndex);
			inertia += colliderInertia(objectStorage, colliderIndex, colliderMass);
		}

		bodies.invInertia[bodyIndex] = inverseOrZero(inertia);
	}

	std::optional<BodyData> SceneEditor::getBodyData(Handle body) const noexcept
	{
		return bodies.getBodyData(bodies.indexOf(body));
	}
}
