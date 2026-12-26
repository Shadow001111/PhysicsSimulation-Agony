#pragma once
#include "SceneCommandQueue.h"

#include "Common/Scene/StaticEditTracker.h"
#include "Common/SimulationImpl/MaterialManager.h"

#include "PS_AGONY2D/Objects/ObjectCreateParams.h"
#include "PS_AGONY2D/Objects/ObjectStorage.h"
#include "PS_AGONY2D/Sleep/SleepManager.h"

#include "PS_AGONY2D/Types/Types.h"
#include "PS_AGONY2D/Constraints/ConstraintStorage.h"

#include <cstdint>
#include <optional>
#include <span>

namespace PS_AGONY2D
{
	using namespace PS_AGONY_COMMON;

	// Instant snapshot of a collider and its shape. Only the fields of its shapeType are meaningful.
	// 'polygon' points into SoA storage: valid only until the next create/destroy/flush.
	struct ColliderData
	{
		Handle bodyHandle{};
		Vec2 localOffset{ 0 };
		Real localRotation{ 0 };
		Vec2 worldPosition{ 0 };
		Real worldRotation{ 0 };
		MaterialIndex materialIndex{ 0 };
		ColliderShapeType shapeType{};
		CollisionCallbackIndex callbackId{ 0 };
		Real eventThreshold{ 0 };
		Real radius{ 0 };            // Circle, Capsule.
		Vec2 halfExtents{ 0 };       // Box.
		Real halfLength{ 0 };        // Capsule.
		const PolygonGeometry* polygon = nullptr; // Polygon.
	};

	class SceneEditor
	{
		// Owned by ObjectStorage.
		BodySoA& bodies;
		ColliderSoA& colliders;
		CircleSoA& circles;
		BoxSoA& boxes;
		PolygonSoA& polygons;
		CapsuleSoA& capsules;
		bool& spatialDirty;

		const MaterialManager& materialManager;

		ObjectStorage& objectStorage;
		ConstraintStorage& constraintStorage;
		SleepManager& sleepManager;

		// TODO: Add un-added vectors to getMemoryUsage or alternative.

		SceneCommandQueue commandQueue;
		StaticEditTracker staticEdits;

		StaticEditTracker::BodyContext getStaticEditContext() const noexcept
		{
			return { bodies.range(BodyGroup::Static), bodies.colliderIndices.data(), colliders.bodyIndex.data(), colliders.handles };
		}

		std::vector<Handle> constraintWakeScratch;
	public:
		// Static colliders modified or destroyed since the last clear (by handle). Their saved contacts are stale.
		std::span<const Handle> getEditedStaticColliders() const noexcept;
		void clearEditedStaticColliders() noexcept;

		// Marks the collider as edited if its body is Static (no-op otherwise), so islands resting on it wake.
		void markColliderEdited(DenseIndex colliderIndex);

		explicit SceneEditor(
			MaterialManager& materialManager,
			ObjectStorage& objectStorage,
			ConstraintStorage& constraintStorage,
			SleepManager& sleepManager
		);

		// Creates a body with NO colliders. Mass/inertia are taken from params;
		// attaching colliders later does not recompute mass/inertia/COM.
		std::optional<DenseIndex> createBody(const CreateParams::Body& params);

		// Attaches a new collider of the given shape to an EXISTING body immediately. Wakes the body if it sleeps.
		// Returns std::nullopt if the body handle is stale.
		std::optional<DenseIndex> createCircleCollider(const CreateParams::CircleCollider& params);
		std::optional<DenseIndex> createBoxCollider(const CreateParams::BoxCollider& params);
		std::optional<PolygonColliderCreateResult> createPolygonCollider(const CreateParams::PolygonCollider& params);
		std::optional<DenseIndex> createCapsuleCollider(const CreateParams::CapsuleCollider& params);


		std::optional<DenseIndex> createCircle(const CreateParams::Circle& params);
		std::optional<DenseIndex> createBox(const CreateParams::Box& params);
		std::optional<DenseIndex> createPolygon(const CreateParams::Polygon& params);
		std::optional<DenseIndex> createCapsule(const CreateParams::Capsule& params);

		// Destroys a body and cascade-deletes every collider/spring attached to it.
		// Not safe for callbacks.
		void destroyBodyImmediate(DenseIndex bodyIndex);

		// Destroys a single collider without touching its owning body.
		// Not safe for callbacks.
		void destroyColliderImmediate(DenseIndex colliderIndex);

		// Constraint lifetime. Creating/destroying wakes the touched bodies
		// (and their sleeping islands). Not safe for callbacks or during solving.
		// Create: nullopt if a body handle is stale.
		std::optional<Handle> createSpring(const SpringConstraintSystem::CreateParams& params);
		std::optional<Handle> createRevoluteJoint(const RevoluteJointConstraintSystem::CreateParams& params);
		std::optional<Handle> createPrismaticJoint(const PrismaticJointConstraintSystem::CreateParams& params);
		std::optional<Handle> createSliderJoint(const SliderJointConstraintSystem::CreateParams& params);
		std::optional<Handle> createMotor(const MotorConstraintSystem::CreateParams& params);

		void destroyBody(Handle handle);
		void destroyCollider(Handle handle);
		void destroyConstraint(ConstraintType type, Handle handle);

		// Deferred modification commands.
		// Queued in call order, applied by flushCommands(). Stale handles and shape-type mismatches are dropped.
		// Values are sanitized on apply (negatives clamped, angles wrapped, material index validated).
		// Body position is the body origin offset (BodyData::offset), not the world center of mass.
		void queueBodyPosition(Handle body, Vec2 position);
		void queueBodyRotation(Handle body, Real rotation);
		void queueBodyVelocity(Handle body, Vec2 velocity);
		void queueBodyAngularVelocity(Handle body, Real angularVelocity);

		// Mass 0 -> static: inertia and velocities zeroed, colliders move to the static list.
		// Nonzero -> dynamic. Inertia is scaled by newMass / oldMass; coming from 0 it is left as is (usually 0),
		// so queue queueRecomputeBodyInertia afterwards. Ignored for inertia of static bodies.
		void queueBodyMass(Handle body, Real mass);
		void queueBodyInertia(Handle body, Real inertia);

		// Moves the rotation pivot only; collider geometry is untouched. Does not recompute inertia.
		void queueBodyLocalCenterOfMass(Handle body, Vec2 localCenterOfMass);

		// Inertia from current mass + collider shapes + local COM (mass split by area, parallel axis). No-op for static
		// bodies or bodies without area.
		void queueRecomputeBodyInertia(Handle body);

		// mass = density * total collider area (no-op if the body has no area). Density 0 makes the body static.
		void queueBodyMassFromDensity(Handle body, Real density);

		void queueColliderLocalOffset(Handle collider, Vec2 localOffset);
		void queueColliderLocalRotation(Handle collider, Real localRotation);
		void queueColliderMaterial(Handle collider, MaterialIndex materialIndex);

		// Shape commands do nothing if the collider's shape type differs. Mass/inertia are NOT touched.
		void queueCircleRadius(Handle collider, Real radius);
		void queueBoxSize(Handle collider, Vec2 size);
		void queueCapsuleShape(Handle collider, Real length, Real radius);

		// Validated now (>= 3 vertices, simple, convex, <= MAX_POLYGON_VERTEX_COUNT after cleanup); false = nothing queued.
		// Vertices are collider-local and are not re-centered.
		bool queueColliderPolygon(Handle collider, std::span<const Vec2> localVertices);

		// Applies and clears the queue. Must not run during collision-event dispatch or solving.
		void flushCommands();

		// Instant reads (no queue). nullopt if index is out of range.
		std::optional<ColliderData> getColliderData(DenseIndex colliderIndex) const noexcept;
		// By handle; nullopt if stale.
		std::optional<BodyData> getBodyData(Handle body) const noexcept;
		std::optional<ColliderData> getColliderData(Handle collider) const noexcept;
	private:
		// Logs and returns Handle::NULL_DENSE_INDEX if the handle is stale.
		DenseIndex findBody(Handle body, const char* callerName) const;

		// Commands.
		void applyCommand(const SceneCommand& command);
		void applyConstraintCommand(const SceneCommand& command);
		void applyBodyCommand(const SceneCommand& command);
		void applyColliderCommand(const SceneCommand& command);

		// Mass properties.
		void applyBodyMass(DenseIndex bodyIndex, Real newMass);
		void applyBodyMassFromDensity(DenseIndex bodyIndex, Real density);
		void recomputeBodyInertia(DenseIndex bodyIndex);

		// BodySoA::append + moves the new body into Static (invMass == 0) or Dynamic. Returns its final index.
		DenseIndex appendBody(
			Vec2 position, Vec2 velocity, Real rotation, Real angularVelocity,
			Real mass, Real invMass, Real inertia, Real invInertia,
			Vec2 localCenterOfMass
		);

		// Collider lifetime.
		DenseIndex createColliderInternal(
			DenseIndex bodyIndex, Vec2 localOffset, Real localRotation,
			MaterialIndex materialIndex, ColliderShapeType shapeType, DenseIndex shapeIndex
		);
		// Appends a single convex-polygon collider (assumed convex, CCW, >=3 vertices; not validated) to bodyIndex.
		DenseIndex createConvexPolygonColliderInternal(
			DenseIndex bodyIndex, Vec2 localOffset, Real localRotation,
			MaterialIndex materialIndex, std::vector<Vec2> convexVertices
		);
		// Removes a single collider (and its shape-SoA entry) from bodyIndex's owned list.
		void destroyColliderInternal(DenseIndex bodyIndex, DenseIndex colliderIndex);

		// Constraints.
		// Validates and wakes the bodies, then creates the constraint.
		template<class System, class Params>
		std::optional<Handle> createConstraint(const Params& params);
		// Destroys the constraint and wakes its bodies. Not safe during solving.
		void destroyConstraintInternal(ConstraintType type, DenseIndex constraintIndex);

		void wakeBodies(std::span<const Handle> bodyHandles);
		// Wakes the other body of every constraint attached to the body.
		void wakeConstraintPartners(DenseIndex bodyIndex);
	};
}
