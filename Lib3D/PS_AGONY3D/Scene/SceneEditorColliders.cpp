#include "SceneEditor.h"
#include "PS_AGONY3D/Objects/ObjectHelpers.h"
#include "PS_AGONY3D/Geometry/PolyhedronBuild.h"
#include "PS_AGONY3D/Limits.h"

#include <cmath>
#include <iostream>

namespace PS_AGONY3D
{
	std::optional<DenseIndex> SceneEditor::createSphereCollider(const CreateParams::SphereCollider& params)
	{
		DenseIndex bodyIndex = findBody(params.base.bodyHandle, "createSphereCollider");
		if (bodyIndex == Handle::NULL_DENSE_INDEX)
		{
			return std::nullopt;
		}

		bodyIndex = sleepManager.wakeBody(bodyIndex);

		const Real radius = std::fmax(Real(0), params.radius);
		const MaterialIndex materialIndex = materialManager.validMaterialIndex(params.base.materialIndex);
		const DenseIndex newShapeIndex = static_cast<DenseIndex>(spheres.getCount());

		const DenseIndex newCollider = createColliderInternal(
			bodyIndex, params.base.localOffset, params.base.localRotation, materialIndex, ColliderShapeType::Sphere, newShapeIndex
		);
		spheres.append(newCollider, radius);
		ObjectHelpers::setColliderExtents(colliders, newCollider, radius, radius);

		return objectStorage.placeNewCollider(newCollider);
	}

	std::optional<DenseIndex> SceneEditor::createBoxCollider(const CreateParams::BoxCollider& params)
	{
		DenseIndex bodyIndex = findBody(params.base.bodyHandle, "createBoxCollider");
		if (bodyIndex == Handle::NULL_DENSE_INDEX)
		{
			return std::nullopt;
		}

		bodyIndex = sleepManager.wakeBody(bodyIndex);

		const Vec3 halfExtents = glm::max(params.size, Vec3(0)) * Real(0.5);
		const MaterialIndex materialIndex = materialManager.validMaterialIndex(params.base.materialIndex);
		const DenseIndex newShapeIndex = static_cast<DenseIndex>(boxes.getCount());

		const DenseIndex newCollider = createColliderInternal(
			bodyIndex, params.base.localOffset, params.base.localRotation, materialIndex, ColliderShapeType::Box, newShapeIndex
		);
		boxes.append(newCollider, halfExtents.x, halfExtents.y, halfExtents.z);

		const Real minExtent = std::fmin(halfExtents.x, std::fmin(halfExtents.y, halfExtents.z));
		const Real maxExtent = glm::length(halfExtents);
		ObjectHelpers::setColliderExtents(colliders, newCollider, minExtent, maxExtent);

		return objectStorage.placeNewCollider(newCollider);
	}

	std::optional<PolyhedronColliderCreateResult> SceneEditor::createPolyhedronCollider(const CreateParams::PolyhedronCollider& params)
	{
		if (params.localVertices == nullptr)
		{
			std::cerr << "[AGONY][Simulation::createPolyhedronCollider]: Failed: vertices pointer is nullptr.\n";
			return std::nullopt;
		}
		if (params.verticesCount < MIN_POLYHEDRON_VERTEX_COUNT)
		{
			std::cerr << "[AGONY][Simulation::createPolyhedronCollider]: Failed: vertices count is less than four.\n";
			return std::nullopt;
		}
		DenseIndex bodyIndex = findBody(params.base.bodyHandle, "createPolyhedronCollider");
		if (bodyIndex == Handle::NULL_DENSE_INDEX) return std::nullopt;

		std::optional<PhysicsGeometry::HullMesh> hull = PhysicsGeometry::buildConvexHull({ params.localVertices, params.verticesCount });
		if (!hull)
		{
			std::cerr << "[AGONY][Simulation::createPolyhedronCollider]: Failed: points are flat or degenerate.\n";
			return std::nullopt;
		}

		std::vector<PhysicsGeometry::HullMesh> convexPieces = PhysicsGeometry::limitConvexHull(std::move(*hull));
		if (convexPieces.empty())
		{
			std::cerr << "[AGONY][Simulation::createPolyhedronCollider]: Failed: decomposition produced no pieces.\n";
			return std::nullopt;
		}

		const MaterialIndex materialIndex = materialManager.validMaterialIndex(params.base.materialIndex);
		bodyIndex = sleepManager.wakeBody(bodyIndex);

		std::vector<Handle> handles;
		handles.resize(convexPieces.size());
		for (size_t i = 0; i < convexPieces.size(); i++)
		{
			handles[i] = colliders.handleAtUnchecked(createConvexPolyhedronColliderInternal(
				bodyIndex, params.base.localOffset, params.base.localRotation, materialIndex, std::move(convexPieces[i])
			));
		}

		std::vector<DenseIndex> indices;
		indices.resize(handles.size());
		for (size_t i = 0; i < handles.size(); i++)
		{
			indices[i] = colliders.indexOfUnchecked(handles[i]);
		}
		return PolyhedronColliderCreateResult{ std::move(indices) };
	}

	std::optional<DenseIndex> SceneEditor::createCapsuleCollider(const CreateParams::CapsuleCollider& params)
	{
		DenseIndex bodyIndex = findBody(params.base.bodyHandle, "createCapsuleCollider");
		if (bodyIndex == Handle::NULL_DENSE_INDEX)
		{
			return std::nullopt;
		}

		bodyIndex = sleepManager.wakeBody(bodyIndex);

		Real length = std::fmax(Real(0), params.length);
		Vec3 localOffset = params.base.localOffset;
		Quat localRotation = params.base.localRotation;
		if (params.localStart && params.localEnd)
		{
			const Vec3 axis = *params.localEnd - *params.localStart;
			length = glm::length(axis);
			localOffset = (*params.localStart + *params.localEnd) * Real(0.5);
			localRotation = ObjectHelpers::rotationFromUpAxis(axis);
		}

		const Real halfLength = length * Real(0.5);
		const Real radius = std::fmax(Real(0), params.radius);
		const MaterialIndex materialIndex = materialManager.validMaterialIndex(params.base.materialIndex);
		const DenseIndex newShapeIndex = static_cast<DenseIndex>(capsules.getCount());

		const DenseIndex newCollider = createColliderInternal(
			bodyIndex, localOffset, localRotation, materialIndex, ColliderShapeType::Capsule, newShapeIndex
		);
		capsules.append(newCollider, halfLength, radius);
		ObjectHelpers::setColliderExtents(colliders, newCollider, radius, halfLength + radius);

		return objectStorage.placeNewCollider(newCollider);
	}

	DenseIndex SceneEditor::createConvexPolyhedronColliderInternal(
		DenseIndex bodyIndex, Vec3 localOffset, const Quat& localRotation,
		MaterialIndex materialIndex, PhysicsGeometry::HullMesh mesh
	)
	{
		const DenseIndex newShapeIndex = static_cast<DenseIndex>(polyhedra.getCount());

		// Recenter on the piece centroid and move the shift into localOffset.
		// Guarantees origin-inside, which CCD relies on (minExtent = in-radius about the origin).
		const Vec3 centroid = PhysicsGeometry::calculatePolyhedronMassProperties(mesh).centroid;
		for (Vec3& vertex : mesh.vertices) vertex -= centroid;
		localOffset += localRotation * centroid;

		PolyhedronGeometry geometry{ mesh };
		const Real minExtent = PhysicsGeometry::calculatePolyhedronInnerRadius(geometry);
		const Real maxExtent = PhysicsGeometry::calculatePolyhedronOuterRadius(geometry);

		const DenseIndex newCollider = createColliderInternal(
			bodyIndex, localOffset, localRotation, materialIndex, ColliderShapeType::Polyhedron, newShapeIndex
		);
		polyhedra.append(newCollider, std::move(geometry));
		ObjectHelpers::setColliderExtents(colliders, newCollider, minExtent, maxExtent);

		return objectStorage.placeNewCollider(newCollider);
	}

	DenseIndex SceneEditor::createColliderInternal(
		DenseIndex bodyIndex, const Vec3& localOffset, const Quat& localRotation,
		MaterialIndex materialIndex, ColliderShapeType shapeType, DenseIndex shapeIndex
	)
	{
		const DenseIndex newCollider = colliders.append(
			bodyIndex, localOffset, localRotation, materialIndex, shapeType, shapeIndex
		);
		ObjectHelpers::refreshComOffset(bodies, colliders, newCollider);
		bodies.addCollider(bodyIndex, newCollider);
		spatialDirty = true;

		// The caller appends the shape, then calls placeNewCollider.
		return newCollider;
	}

	void SceneEditor::destroyColliderImmediate(DenseIndex colliderIndex)
	{
		if (colliderIndex >= colliders.getCount())
		{
			return;
		}

		// Waking reorders colliders, so the collider is tracked by handle.
		const Handle colliderHandle = colliders.handleAtUnchecked(colliderIndex);
		const DenseIndex bodyIndex = sleepManager.wakeBody(colliders.bodyIndex[colliderIndex]);
		destroyColliderInternal(bodyIndex, colliders.indexOfUnchecked(colliderHandle));
		ObjectHelpers::refreshBoundRadius(bodies, colliders, bodyIndex);
	}

	void SceneEditor::destroyColliderInternal(DenseIndex bodyIndex, DenseIndex colliderIndex)
	{
		staticEdits.markCollider(getStaticEditContext(), colliderIndex);
		spatialDirty = true;

		// Moving to the Unused tail makes both collider and shape the last element.
		const ColliderShapeType shapeType = ColliderShapeType(colliders.shapeType[colliderIndex]);
		colliderIndex = objectStorage.moveColliderToGroup(colliderIndex, BodyGroup::Unused);

		bodies.removeCollider(bodyIndex, colliderIndex);
		objectStorage.popBackShape(shapeType);
		colliders.popBack();
	}

	std::optional<ColliderData> SceneEditor::getColliderData(DenseIndex colliderIndex) const noexcept
	{
		if (colliderIndex >= colliders.getCount())
		{
			return std::nullopt;
		}

		ColliderData data;
		data.bodyHandle = bodies.handleAtUnchecked(colliders.bodyIndex[colliderIndex]);
		data.localOffset = colliders.localOffset[colliderIndex];
		data.localRotation = colliders.localRotation[colliderIndex];
		data.worldPosition = Vec3(colliders.worldPosX[colliderIndex], colliders.worldPosY[colliderIndex], colliders.worldPosZ[colliderIndex]);
		data.worldRotation = colliders.worldRotation[colliderIndex];
		data.materialIndex = colliders.materialIndex[colliderIndex];
		data.shapeType = ColliderShapeType(colliders.shapeType[colliderIndex]);
		data.callbackId = colliders.callbackId[colliderIndex];
		data.eventThreshold = colliders.eventThreshold[colliderIndex];

		const DenseIndex shapeIndex = colliders.shapeIndex[colliderIndex];
		switch (data.shapeType)
		{
		case ColliderShapeType::Sphere:
			data.radius = spheres.radius[shapeIndex];
			break;
		case ColliderShapeType::Box:
			data.halfExtents = Vec3(boxes.halfWidth[shapeIndex], boxes.halfHeight[shapeIndex], boxes.halfDepth[shapeIndex]);
			break;
		case ColliderShapeType::Polyhedron:
			data.polyhedron = &polyhedra.geometry[shapeIndex];
			break;
		case ColliderShapeType::Capsule:
			data.radius = capsules.radius[shapeIndex];
			data.halfLength = capsules.halfLength[shapeIndex];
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
