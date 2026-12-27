#include "SceneEditor.h"
#include "PS_AGONY3D/Objects/ObjectHelpers.h"

#include <cmath>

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
