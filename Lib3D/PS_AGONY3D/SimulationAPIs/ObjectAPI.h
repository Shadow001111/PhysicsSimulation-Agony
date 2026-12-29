#pragma once
#include "PS_AGONY3D/Scene/SceneEditor.h"


#include <optional>
#include <span>

namespace PS_AGONY3D
{
	class ObjectAPI
	{
		SceneEditor& sceneEditor;
		const ObjectStorage& objectStorage;
	public:
		ObjectAPI(SceneEditor& sceneEditor, const ObjectStorage& objectStorage) noexcept :
			sceneEditor(sceneEditor),
			objectStorage(objectStorage)
		{
		}

		ObjectAPI(const ObjectAPI&) = delete;
		ObjectAPI& operator=(const ObjectAPI&) = delete;

		// Creation (dense indices).
		std::optional<DenseIndex> createBody(const CreateParams::Body& params) { return sceneEditor.createBody(params); }
		std::optional<DenseIndex> createSphereCollider(const CreateParams::SphereCollider& params) { return sceneEditor.createSphereCollider(params); }
		std::optional<DenseIndex> createBoxCollider(const CreateParams::BoxCollider& params) { return sceneEditor.createBoxCollider(params); }
		std::optional<PolyhedronColliderCreateResult> createPolyhedronCollider(const CreateParams::PolyhedronCollider& params) { return sceneEditor.createPolyhedronCollider(params); }
		std::optional<DenseIndex> createCapsuleCollider(const CreateParams::CapsuleCollider& params) { return sceneEditor.createCapsuleCollider(params); }
		std::optional<DenseIndex> createSphere(const CreateParams::Sphere& params) { return sceneEditor.createSphere(params); }
		std::optional<DenseIndex> createBox(const CreateParams::Box& params) { return sceneEditor.createBox(params); }
		std::optional<DenseIndex> createPolyhedron(const CreateParams::Polyhedron& params) { return sceneEditor.createPolyhedron(params); }
		std::optional<DenseIndex> createCapsule(const CreateParams::Capsule& params) { return sceneEditor.createCapsule(params); }

		// Persistent handles. Valid across swap-and-pop; stale after destroy (generation bump).
		// Dense indices are only stable until the next create/destroy; handles survive it.
		Handle getBodyHandle(DenseIndex bodyIndex) const noexcept
		{
			return bodyIndex < objectStorage.bodies.getCount() ? objectStorage.bodies.handleAtUnchecked(bodyIndex) : Handle{};
		}
		Handle getColliderHandle(DenseIndex colliderIndex) const noexcept
		{
			return colliderIndex < objectStorage.colliders.getCount() ? objectStorage.colliders.handleAtUnchecked(colliderIndex) : Handle{};
		}

		bool isBodyValid(Handle handle) const noexcept { return objectStorage.bodies.isValid(handle); }
		bool isColliderValid(Handle handle) const noexcept { return objectStorage.colliders.isValid(handle); }

		DenseIndex getBodyIndex(Handle handle) const noexcept { return objectStorage.bodies.indexOf(handle); }
		DenseIndex getColliderIndex(Handle handle) const noexcept { return objectStorage.colliders.indexOf(handle); }

		// Hot path: no validation. Handle must be alive.
		DenseIndex getBodyIndexUnchecked(Handle handle) const noexcept { return objectStorage.bodies.indexOfUnchecked(handle); }
		DenseIndex getColliderIndexUnchecked(Handle handle) const noexcept { return objectStorage.colliders.indexOfUnchecked(handle); }

		// Handle-returning creators.
		std::optional<Handle> createBodyH(const CreateParams::Body& params) { return toBodyHandle(sceneEditor.createBody(params)); }
		std::optional<Handle> createSphereH(const CreateParams::Sphere& params) { return toBodyHandle(sceneEditor.createSphere(params)); }
		std::optional<Handle> createBoxH(const CreateParams::Box& params) { return toBodyHandle(sceneEditor.createBox(params)); }
		std::optional<Handle> createPolyhedronH(const CreateParams::Polyhedron& params) { return toBodyHandle(sceneEditor.createPolyhedron(params)); }
		std::optional<Handle> createCapsuleH(const CreateParams::Capsule& params) { return toBodyHandle(sceneEditor.createCapsule(params)); }
		std::optional<Handle> createSphereColliderH(const CreateParams::SphereCollider& params) { return toColliderHandle(sceneEditor.createSphereCollider(params)); }
		std::optional<Handle> createBoxColliderH(const CreateParams::BoxCollider& params) { return toColliderHandle(sceneEditor.createBoxCollider(params)); }
		std::optional<Handle> createCapsuleColliderH(const CreateParams::CapsuleCollider& params) { return toColliderHandle(sceneEditor.createCapsuleCollider(params)); }

		// Stale handle: no-op.
		void destroyBody(Handle handle) { sceneEditor.destroyBody(handle); }
		void destroyCollider(Handle handle) { sceneEditor.destroyCollider(handle); }

		// Deferred modifications.
		void setBodyPosition(Handle body, const Vec3& position) { sceneEditor.queueBodyPosition(body, position); }
		void setBodyRotation(Handle body, const Quat& rotation) { sceneEditor.queueBodyRotation(body, rotation); }
		void setBodyVelocity(Handle body, const Vec3& velocity) { sceneEditor.queueBodyVelocity(body, velocity); }
		void setBodyAngularVelocity(Handle body, const Vec3& angularVelocity) { sceneEditor.queueBodyAngularVelocity(body, angularVelocity); }
		void setBodyMass(Handle body, Real mass) { sceneEditor.queueBodyMass(body, mass); }
		void setBodyInertia(Handle body, const SymmetricMat3& inertia) { sceneEditor.queueBodyInertia(body, inertia); }
		void setBodyLocalCenterOfMass(Handle body, const Vec3& localCenterOfMass) { sceneEditor.queueBodyLocalCenterOfMass(body, localCenterOfMass); }
		void recomputeBodyInertia(Handle body) { sceneEditor.queueRecomputeBodyInertia(body); }
		void setBodyMassFromDensity(Handle body, Real density) { sceneEditor.queueBodyMassFromDensity(body, density); }

		void setColliderLocalOffset(Handle collider, const Vec3& localOffset) { sceneEditor.queueColliderLocalOffset(collider, localOffset); }
		void setColliderLocalRotation(Handle collider, const Quat& localRotation) { sceneEditor.queueColliderLocalRotation(collider, localRotation); }
		void setColliderMaterial(Handle collider, MaterialIndex materialIndex) { sceneEditor.queueColliderMaterial(collider, materialIndex); }
		void setSphereRadius(Handle collider, Real radius) { sceneEditor.queueSphereRadius(collider, radius); }
		void setBoxSize(Handle collider, const Vec3& size) { sceneEditor.queueBoxSize(collider, size); }
		void setCapsuleShape(Handle collider, Real length, Real radius) { sceneEditor.queueCapsuleShape(collider, length, radius); }
		bool setPolyhedronShape(Handle collider, std::span<const Vec3> localVertices) { return sceneEditor.queueColliderPolyhedron(collider, localVertices); }

		// Viewers.
		BodySoAViewer getBodies() const noexcept { return BodySoAViewer(objectStorage.bodies); }
		ColliderSoAViewer getColliders() const noexcept { return ColliderSoAViewer(objectStorage.colliders); }
		SphereSoAViewer getSpheres() const noexcept { return SphereSoAViewer(objectStorage.spheres); }
		BoxSoAViewer getBoxes() const noexcept { return BoxSoAViewer(objectStorage.boxes); }
		PolyhedronSoAViewer getPolyhedra() const noexcept { return PolyhedronSoAViewer(objectStorage.polyhedra); }
		CapsuleSoAViewer getCapsules() const noexcept { return CapsuleSoAViewer(objectStorage.capsules); }

		std::optional<BodyData> getBodyData(DenseIndex index) const noexcept
		{
			return objectStorage.bodies.getBodyData(index);
		}

		// Instant reads of current stored state (not the queue); nullopt if the handle is stale.
		std::optional<BodyData> getBodyDataH(Handle body) const noexcept { return sceneEditor.getBodyData(body); }
		std::optional<ColliderData> getColliderDataH(Handle collider) const noexcept { return sceneEditor.getColliderData(collider); }

		std::span<const DenseIndex> getBodyColliders(DenseIndex bodyIndex) const
		{
			if (bodyIndex >= objectStorage.bodies.getCount())
			{
				return {};
			}
			return objectStorage.bodies.colliderIndices[bodyIndex];
		}

		IndexRange getBodyRange(BodyGroup group) const noexcept
		{
			return objectStorage.bodies.range(group);
		}
	private:
		std::optional<Handle> toBodyHandle(std::optional<DenseIndex> index) const noexcept
		{
			return index ? std::optional<Handle>(objectStorage.bodies.handleAtUnchecked(*index)) : std::nullopt;
		}
		std::optional<Handle> toColliderHandle(std::optional<DenseIndex> index) const noexcept
		{
			return index ? std::optional<Handle>(objectStorage.colliders.handleAtUnchecked(*index)) : std::nullopt;
		}
	};
}
