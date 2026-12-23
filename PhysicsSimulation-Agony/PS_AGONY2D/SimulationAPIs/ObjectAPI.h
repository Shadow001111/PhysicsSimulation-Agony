#pragma once
#include "PS_AGONY2D/Objects/ObjectManager.h"
#include "PS_AGONY2D/Types/Types.h"

#include <optional>
#include <span>

namespace PS_AGONY2D
{
	class ObjectAPI
	{
		ObjectManager& objectManager;
	public:
		ObjectAPI(ObjectManager& objectManager) noexcept :
			objectManager(objectManager)
		{
		}

		ObjectAPI(const ObjectAPI&) = delete;
		ObjectAPI& operator=(const ObjectAPI&) = delete;

		// Creation (dense indices).
		std::optional<ObjectDenseIndex> createBody(const CreateParams::Body& params) { return objectManager.createBody(params); }
		std::optional<ObjectDenseIndex> createCircleCollider(const CreateParams::CircleCollider& params) { return objectManager.createCircleCollider(params); }
		std::optional<ObjectDenseIndex> createBoxCollider(const CreateParams::BoxCollider& params) { return objectManager.createBoxCollider(params); }
		std::optional<PolygonColliderCreateResult> createPolygonCollider(const CreateParams::PolygonCollider& params) { return objectManager.createPolygonCollider(params); }
		std::optional<ObjectDenseIndex> createCapsuleCollider(const CreateParams::CapsuleCollider& params) { return objectManager.createCapsuleCollider(params); }

		std::optional<ObjectDenseIndex> createCircle(const CreateParams::Circle& params) { return objectManager.createCircle(params); }
		std::optional<ObjectDenseIndex> createBox(const CreateParams::Box& params) { return objectManager.createBox(params); }
		std::optional<ObjectDenseIndex> createPolygon(const CreateParams::Polygon& params) { return objectManager.createPolygon(params); }
		std::optional<ObjectDenseIndex> createCapsule(const CreateParams::Capsule& params) { return objectManager.createCapsule(params); }

		// Persistent handles. Valid across swap-and-pop; stale after destroy (generation bump).
		// Dense indices are only stable until the next create/destroy; handles survive it.
		Handle getBodyHandle(ObjectDenseIndex bodyIndex) const noexcept
		{
			return bodyIndex < objectManager.bodies.getCount() ? objectManager.bodies.handleAtUnchecked(bodyIndex) : Handle{};
		}
		Handle getColliderHandle(ObjectDenseIndex colliderIndex) const noexcept
		{
			return colliderIndex < objectManager.colliders.getCount() ? objectManager.colliders.handleAtUnchecked(colliderIndex) : Handle{};
		}

		bool isBodyValid(Handle h) const noexcept { return objectManager.bodies.isValid(h); }
		bool isColliderValid(Handle h) const noexcept { return objectManager.colliders.isValid(h); }

		ObjectDenseIndex getBodyIndex(Handle h) const noexcept { return objectManager.bodies.indexOf(h); }
		ObjectDenseIndex getColliderIndex(Handle h) const noexcept { return objectManager.colliders.indexOf(h); }

		// Hot path: no validation. Handle must be alive.
		ObjectDenseIndex getBodyIndexUnchecked(Handle h) const noexcept { return objectManager.bodies.indexOfUnchecked(h); }
		ObjectDenseIndex getColliderIndexUnchecked(Handle h) const noexcept { return objectManager.colliders.indexOfUnchecked(h); }

		// Handle-returning creators.
		std::optional<Handle> createBodyH(const CreateParams::Body& params) { return toBodyHandle(objectManager.createBody(params)); }
		std::optional<Handle> createCircleH(const CreateParams::Circle& params) { return toBodyHandle(objectManager.createCircle(params)); }
		std::optional<Handle> createBoxH(const CreateParams::Box& params) { return toBodyHandle(objectManager.createBox(params)); }
		std::optional<Handle> createPolygonH(const CreateParams::Polygon& params) { return toBodyHandle(objectManager.createPolygon(params)); }
		std::optional<Handle> createCapsuleH(const CreateParams::Capsule& params) { return toBodyHandle(objectManager.createCapsule(params)); }

		std::optional<Handle> createCircleColliderH(const CreateParams::CircleCollider& params) { return toColliderHandle(objectManager.createCircleCollider(params)); }
		std::optional<Handle> createBoxColliderH(const CreateParams::BoxCollider& params) { return toColliderHandle(objectManager.createBoxCollider(params)); }
		std::optional<Handle> createCapsuleColliderH(const CreateParams::CapsuleCollider& params) { return toColliderHandle(objectManager.createCapsuleCollider(params)); }

		// Stale handle: no-op.
		void destroyBody(Handle h) { objectManager.destroyBody(h); }
		void destroyCollider(Handle h) { objectManager.destroyCollider(h); }

		// Deferred modifications.
		void setBodyPosition(Handle body, Vec2 position) { objectManager.queueBodyPosition(body, position); }
		void setBodyRotation(Handle body, Real rotation) { objectManager.queueBodyRotation(body, rotation); }
		void setBodyVelocity(Handle body, Vec2 velocity) { objectManager.queueBodyVelocity(body, velocity); }
		void setBodyAngularVelocity(Handle body, Real angularVelocity) { objectManager.queueBodyAngularVelocity(body, angularVelocity); }
		void setBodyMass(Handle body, Real mass) { objectManager.queueBodyMass(body, mass); }
		void setBodyInertia(Handle body, Real inertia) { objectManager.queueBodyInertia(body, inertia); }
		void setBodyLocalCenterOfMass(Handle body, Vec2 localCenterOfMass) { objectManager.queueBodyLocalCenterOfMass(body, localCenterOfMass); }
		void recomputeBodyInertia(Handle body) { objectManager.queueRecomputeBodyInertia(body); }
		void setBodyMassFromDensity(Handle body, Real density) { objectManager.queueBodyMassFromDensity(body, density); }

		void setColliderLocalOffset(Handle collider, Vec2 localOffset) { objectManager.queueColliderLocalOffset(collider, localOffset); }
		void setColliderLocalRotation(Handle collider, Real localRotation) { objectManager.queueColliderLocalRotation(collider, localRotation); }
		void setColliderMaterial(Handle collider, MaterialIndex materialIndex) { objectManager.queueColliderMaterial(collider, materialIndex); }
		void setCircleRadius(Handle collider, Real radius) { objectManager.queueCircleRadius(collider, radius); }
		void setBoxSize(Handle collider, Vec2 size) { objectManager.queueBoxSize(collider, size); }
		void setCapsuleShape(Handle collider, Real length, Real radius) { objectManager.queueCapsuleShape(collider, length, radius); }
		// False (nothing queued) if the polygon is invalid or not convex.
		bool setPolygonShape(Handle collider, std::span<const Vec2> localVertices) { return objectManager.queueColliderPolygon(collider, localVertices); }

		// Viewers.
		BodySoAViewer getBodies() const noexcept { return BodySoAViewer(objectManager.bodies); }
		ColliderSoAViewer getColliders() const noexcept { return ColliderSoAViewer(objectManager.colliders); }
		CircleSoAViewer getCircles() const noexcept { return CircleSoAViewer(objectManager.circles); }
		BoxSoAViewer getBoxes() const noexcept { return BoxSoAViewer(objectManager.boxes); }
		PolygonSoAViewer getPolygons() const noexcept { return PolygonSoAViewer(objectManager.polygons); }
		CapsuleSoAViewer getCapsules() const noexcept { return CapsuleSoAViewer(objectManager.capsules); }

		std::optional<BodyData> getBodyData(ObjectDenseIndex index) const noexcept
		{
			return objectManager.bodies.getBodyData(index);
		}

		// Instant reads of current stored state (not the queue); nullopt if the handle is stale.
		std::optional<BodyData> getBodyDataH(Handle body) const noexcept { return objectManager.getBodyData(body); }
		std::optional<ColliderData> getColliderDataH(Handle collider) const noexcept { return objectManager.getColliderData(collider); }

		std::span<const ObjectDenseIndex> getBodyColliders(ObjectDenseIndex bodyIndex) const
		{
			if (bodyIndex >= objectManager.bodies.getCount()) { return {}; }
			std::span<const ObjectDenseIndex> indicesSpan = objectManager.bodies.colliderIndices[bodyIndex];
			return indicesSpan;
		}

		IndexRange getBodyRange(BodyGroup group) const noexcept
		{
			return objectManager.bodies.range(group);
		}
	private:
		std::optional<Handle> toBodyHandle(std::optional<ObjectDenseIndex> index) const noexcept
		{
			return index ? std::optional<Handle>(objectManager.bodies.handleAtUnchecked(*index)) : std::nullopt;
		}
		std::optional<Handle> toColliderHandle(std::optional<ObjectDenseIndex> index) const noexcept
		{
			return index ? std::optional<Handle>(objectManager.colliders.handleAtUnchecked(*index)) : std::nullopt;
		}
	};
}