#pragma once
#include "PS_AGONY2D/Scene/SceneEditor.h"
#include "PS_AGONY2D/Types/Types.h"

#include <optional>
#include <span>

namespace PS_AGONY2D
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
		std::optional<ObjectDenseIndex> createBody(const CreateParams::Body& params) { return sceneEditor.createBody(params); }
		std::optional<ObjectDenseIndex> createCircleCollider(const CreateParams::CircleCollider& params) { return sceneEditor.createCircleCollider(params); }
		std::optional<ObjectDenseIndex> createBoxCollider(const CreateParams::BoxCollider& params) { return sceneEditor.createBoxCollider(params); }
		std::optional<PolygonColliderCreateResult> createPolygonCollider(const CreateParams::PolygonCollider& params) { return sceneEditor.createPolygonCollider(params); }
		std::optional<ObjectDenseIndex> createCapsuleCollider(const CreateParams::CapsuleCollider& params) { return sceneEditor.createCapsuleCollider(params); }

		std::optional<ObjectDenseIndex> createCircle(const CreateParams::Circle& params) { return sceneEditor.createCircle(params); }
		std::optional<ObjectDenseIndex> createBox(const CreateParams::Box& params) { return sceneEditor.createBox(params); }
		std::optional<ObjectDenseIndex> createPolygon(const CreateParams::Polygon& params) { return sceneEditor.createPolygon(params); }
		std::optional<ObjectDenseIndex> createCapsule(const CreateParams::Capsule& params) { return sceneEditor.createCapsule(params); }

		// Persistent handles. Valid across swap-and-pop; stale after destroy (generation bump).
		// Dense indices are only stable until the next create/destroy; handles survive it.
		Handle getBodyHandle(ObjectDenseIndex bodyIndex) const noexcept
		{
			return bodyIndex < objectStorage.bodies.getCount() ? objectStorage.bodies.handleAtUnchecked(bodyIndex) : Handle{};
		}
		Handle getColliderHandle(ObjectDenseIndex colliderIndex) const noexcept
		{
			return colliderIndex < objectStorage.colliders.getCount() ? objectStorage.colliders.handleAtUnchecked(colliderIndex) : Handle{};
		}

		bool isBodyValid(Handle h) const noexcept { return objectStorage.bodies.isValid(h); }
		bool isColliderValid(Handle h) const noexcept { return objectStorage.colliders.isValid(h); }

		ObjectDenseIndex getBodyIndex(Handle h) const noexcept { return objectStorage.bodies.indexOf(h); }
		ObjectDenseIndex getColliderIndex(Handle h) const noexcept { return objectStorage.colliders.indexOf(h); }

		// Hot path: no validation. Handle must be alive.
		ObjectDenseIndex getBodyIndexUnchecked(Handle h) const noexcept { return objectStorage.bodies.indexOfUnchecked(h); }
		ObjectDenseIndex getColliderIndexUnchecked(Handle h) const noexcept { return objectStorage.colliders.indexOfUnchecked(h); }

		// Handle-returning creators.
		std::optional<Handle> createBodyH(const CreateParams::Body& params) { return toBodyHandle(sceneEditor.createBody(params)); }
		std::optional<Handle> createCircleH(const CreateParams::Circle& params) { return toBodyHandle(sceneEditor.createCircle(params)); }
		std::optional<Handle> createBoxH(const CreateParams::Box& params) { return toBodyHandle(sceneEditor.createBox(params)); }
		std::optional<Handle> createPolygonH(const CreateParams::Polygon& params) { return toBodyHandle(sceneEditor.createPolygon(params)); }
		std::optional<Handle> createCapsuleH(const CreateParams::Capsule& params) { return toBodyHandle(sceneEditor.createCapsule(params)); }

		std::optional<Handle> createCircleColliderH(const CreateParams::CircleCollider& params) { return toColliderHandle(sceneEditor.createCircleCollider(params)); }
		std::optional<Handle> createBoxColliderH(const CreateParams::BoxCollider& params) { return toColliderHandle(sceneEditor.createBoxCollider(params)); }
		std::optional<Handle> createCapsuleColliderH(const CreateParams::CapsuleCollider& params) { return toColliderHandle(sceneEditor.createCapsuleCollider(params)); }

		// Stale handle: no-op.
		void destroyBody(Handle h) { sceneEditor.destroyBody(h); }
		void destroyCollider(Handle h) { sceneEditor.destroyCollider(h); }

		// Deferred modifications.
		void setBodyPosition(Handle body, Vec2 position) { sceneEditor.queueBodyPosition(body, position); }
		void setBodyRotation(Handle body, Real rotation) { sceneEditor.queueBodyRotation(body, rotation); }
		void setBodyVelocity(Handle body, Vec2 velocity) { sceneEditor.queueBodyVelocity(body, velocity); }
		void setBodyAngularVelocity(Handle body, Real angularVelocity) { sceneEditor.queueBodyAngularVelocity(body, angularVelocity); }
		void setBodyMass(Handle body, Real mass) { sceneEditor.queueBodyMass(body, mass); }
		void setBodyInertia(Handle body, Real inertia) { sceneEditor.queueBodyInertia(body, inertia); }
		void setBodyLocalCenterOfMass(Handle body, Vec2 localCenterOfMass) { sceneEditor.queueBodyLocalCenterOfMass(body, localCenterOfMass); }
		void recomputeBodyInertia(Handle body) { sceneEditor.queueRecomputeBodyInertia(body); }
		void setBodyMassFromDensity(Handle body, Real density) { sceneEditor.queueBodyMassFromDensity(body, density); }

		void setColliderLocalOffset(Handle collider, Vec2 localOffset) { sceneEditor.queueColliderLocalOffset(collider, localOffset); }
		void setColliderLocalRotation(Handle collider, Real localRotation) { sceneEditor.queueColliderLocalRotation(collider, localRotation); }
		void setColliderMaterial(Handle collider, MaterialIndex materialIndex) { sceneEditor.queueColliderMaterial(collider, materialIndex); }
		void setCircleRadius(Handle collider, Real radius) { sceneEditor.queueCircleRadius(collider, radius); }
		void setBoxSize(Handle collider, Vec2 size) { sceneEditor.queueBoxSize(collider, size); }
		void setCapsuleShape(Handle collider, Real length, Real radius) { sceneEditor.queueCapsuleShape(collider, length, radius); }
		// False (nothing queued) if the polygon is invalid or not convex.
		bool setPolygonShape(Handle collider, std::span<const Vec2> localVertices) { return sceneEditor.queueColliderPolygon(collider, localVertices); }

		// Viewers.
		BodySoAViewer getBodies() const noexcept { return BodySoAViewer(objectStorage.bodies); }
		ColliderSoAViewer getColliders() const noexcept { return ColliderSoAViewer(objectStorage.colliders); }
		CircleSoAViewer getCircles() const noexcept { return CircleSoAViewer(objectStorage.circles); }
		BoxSoAViewer getBoxes() const noexcept { return BoxSoAViewer(objectStorage.boxes); }
		PolygonSoAViewer getPolygons() const noexcept { return PolygonSoAViewer(objectStorage.polygons); }
		CapsuleSoAViewer getCapsules() const noexcept { return CapsuleSoAViewer(objectStorage.capsules); }

		std::optional<BodyData> getBodyData(ObjectDenseIndex index) const noexcept
		{
			return objectStorage.bodies.getBodyData(index);
		}

		// Instant reads of current stored state (not the queue); nullopt if the handle is stale.
		std::optional<BodyData> getBodyDataH(Handle body) const noexcept { return sceneEditor.getBodyData(body); }
		std::optional<ColliderData> getColliderDataH(Handle collider) const noexcept { return sceneEditor.getColliderData(collider); }

		std::span<const ObjectDenseIndex> getBodyColliders(ObjectDenseIndex bodyIndex) const
		{
			if (bodyIndex >= objectStorage.bodies.getCount()) { return {}; }
			std::span<const ObjectDenseIndex> indicesSpan = objectStorage.bodies.colliderIndices[bodyIndex];
			return indicesSpan;
		}

		IndexRange getBodyRange(BodyGroup group) const noexcept
		{
			return objectStorage.bodies.range(group);
		}
	private:
		std::optional<Handle> toBodyHandle(std::optional<ObjectDenseIndex> index) const noexcept
		{
			return index ? std::optional<Handle>(objectStorage.bodies.handleAtUnchecked(*index)) : std::nullopt;
		}
		std::optional<Handle> toColliderHandle(std::optional<ObjectDenseIndex> index) const noexcept
		{
			return index ? std::optional<Handle>(objectStorage.colliders.handleAtUnchecked(*index)) : std::nullopt;
		}
	};
}