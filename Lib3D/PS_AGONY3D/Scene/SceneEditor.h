#pragma once
#include "SceneCommandQueue.h"

#include "Common/Scene/StaticEditTracker.h"
#include "Common/SimulationImpl/MaterialManager.h"

#include "PS_AGONY3D/Objects/ObjectCreateParams.h"
#include "PS_AGONY3D/Objects/ObjectStorage.h"
#include "PS_AGONY3D/Sleep/SleepManager.h"


#include "PS_AGONY3D/Constraints/ConstraintStorage.h"

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	// Instant snapshot of a collider and its shape. Only the fields of its shapeType are meaningful.
	// 'polyhedron' points into SoA storage: valid only until the next create/destroy/flush.
	struct ColliderData
	{
		Handle bodyHandle{};
		Vec3 localOffset{ 0 };
		Quat localRotation{ 1, 0, 0, 0 };
		Vec3 worldPosition{ 0 };
		Quat worldRotation{ 1, 0, 0, 0 };
		MaterialIndex materialIndex{ 0 };
		ColliderShapeType shapeType{};
		CollisionCallbackIndex callbackId{ 0 };
		Real eventThreshold{ 0 };
		Real radius{ 0 }; // Sphere, Capsule.
		Real halfLength{ 0 }; // Capsule.
		Vec3 halfExtents{ 0 }; // Box.
		const PolyhedronGeometry* polyhedron = nullptr; // Polyhedron.
	};

	class SceneEditor
	{
		// Owned by ObjectStorage.
		BodySoA& bodies;
		ColliderSoA& colliders;
		SphereSoA& spheres;
		BoxSoA& boxes;
		PolyhedronSoA& polyhedra;
		CapsuleSoA& capsules;
		bool& spatialDirty;

		const MaterialManager& materialManager;

		ObjectStorage& objectStorage;
		ConstraintStorage& constraintStorage;
		SleepManager& sleepManager;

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

		// Attaches a new collider to an EXISTING body immediately. Wakes the body if it sleeps.
		// Returns std::nullopt if the body handle is stale.
		std::optional<DenseIndex> createSphereCollider(const CreateParams::SphereCollider& params);
		std::optional<DenseIndex> createBoxCollider(const CreateParams::BoxCollider& params);
		std::optional<PolyhedronColliderCreateResult> createPolyhedronCollider(const CreateParams::PolyhedronCollider& params);
		std::optional<DenseIndex> createCapsuleCollider(const CreateParams::CapsuleCollider& params);

		std::optional<DenseIndex> createSphere(const CreateParams::Sphere& params);
		std::optional<DenseIndex> createBox(const CreateParams::Box& params);
		std::optional<DenseIndex> createPolyhedron(const CreateParams::Polyhedron& params);
		std::optional<DenseIndex> createCapsule(const CreateParams::Capsule& params);

		// Destroys a body and cascade-deletes every collider/constraint attached to it.
		// Not safe for callbacks.
		void destroyBodyImmediate(DenseIndex bodyIndex);

		// Destroys a single collider without touching its owning body.
		// Not safe for callbacks.
		void destroyColliderImmediate(DenseIndex colliderIndex);

		// Wakes the touched bodies. Not safe for callbacks or during solving.
		// nullopt if a body handle is stale.
		std::optional<Handle> createSpring(const SpringConstraintSystem::CreateParams& params);
		std::optional<Handle> createRevoluteJoint(const RevoluteJointConstraintSystem::CreateParams& params);
		std::optional<Handle> createPrismaticJoint(const PrismaticJointConstraintSystem::CreateParams& params);
		std::optional<Handle> createMotor(const MotorConstraintSystem::CreateParams& params);
		std::optional<Handle> createSphericalJoint(const SphericalJointConstraintSystem::CreateParams& params);

		void destroyBody(Handle handle);
		void destroyCollider(Handle handle);
		void destroyConstraint(ConstraintType type, Handle handle);

		// Deferred modification commands.
		// Queued in call order, applied by flushCommands(). Stale handles and shape-type mismatches are dropped.
		// Values are sanitized on apply (negatives clamped, rotations normalized, material index validated).
		// Body position is the body origin offset (BodyData::position), not the world center of mass.
		void queueBodyPosition(Handle body, const Vec3& position);
		void queueBodyRotation(Handle body, const Quat& rotation);
		void queueBodyVelocity(Handle body, const Vec3& velocity);
		void queueBodyAngularVelocity(Handle body, const Vec3& angularVelocity);

		// Mass 0 -> static: inertia and velocities zeroed, colliders move to the static list.
		// Nonzero -> dynamic. Inertia is scaled by newMass / oldMass; coming from 0 it stays zero,
		// so queue queueRecomputeBodyInertia afterwards.
		void queueBodyMass(Handle body, Real mass);
		// Body space, about the center of mass. A tensor that is not positive definite disables angular response.
		// Ignored for static bodies.
		void queueBodyInertia(Handle body, const SymmetricMat3& inertia);

		// Moves the rotation pivot only; collider geometry is untouched. Does not recompute inertia.
		void queueBodyLocalCenterOfMass(Handle body, const Vec3& localCenterOfMass);

		// Inertia from current mass + collider shapes + local COM (mass split by volume, parallel axis).
		// No-op for static bodies or bodies without volume.
		void queueRecomputeBodyInertia(Handle body);

		// mass = density * total collider volume (no-op if the body has no volume). Density 0 makes the body static.
		void queueBodyMassFromDensity(Handle body, Real density);

		void queueColliderLocalOffset(Handle collider, const Vec3& localOffset);
		void queueColliderLocalRotation(Handle collider, const Quat& localRotation);
		void queueColliderMaterial(Handle collider, MaterialIndex materialIndex);

		// Does nothing if the collider's shape type differs. Mass/inertia are NOT touched.
		void queueSphereRadius(Handle collider, Real radius);
		void queueBoxSize(Handle collider, const Vec3& size);
		void queueCapsuleShape(Handle collider, Real length, Real radius);
		// Validated now (hull of the points within polyhedron limits); false = nothing queued.
		bool queueColliderPolyhedron(Handle collider, std::span<const Vec3> localVertices);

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
			const Vec3& position, const Vec3& velocity, const Quat& rotation, const Vec3& angularVelocity,
			Real mass, const SymmetricMat3& inertia, const Vec3& localCenterOfMass
		);

		// Collider lifetime.
		DenseIndex createColliderInternal(
			DenseIndex bodyIndex, const Vec3& localOffset, const Quat& localRotation,
			MaterialIndex materialIndex, ColliderShapeType shapeType, DenseIndex shapeIndex
		);
		// Appends a single convex-polyhedron collider (assumed within limits) to bodyIndex.
		DenseIndex createConvexPolyhedronColliderInternal(
			DenseIndex bodyIndex, Vec3 localOffset, const Quat& localRotation,
			MaterialIndex materialIndex, PhysicsGeometry::HullMesh mesh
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
