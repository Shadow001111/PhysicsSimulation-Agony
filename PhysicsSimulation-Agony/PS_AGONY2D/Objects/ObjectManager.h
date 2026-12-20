#pragma once
#include "ObjectCreateParams.h"
#include "ObjectCommandQueue.h"
#include "SleepDetector.h"
#include "SleepIslands.h"
#include "StaticEditTracker.h"

#include "PS_AGONY2D/Types/Types.h"

#include "PS_AGONY2D/SimulationImpl/MaterialManager.h"

#include "PS_AGONY2D/Constraints/AllConstraintSystem.h"
#include "PS_AGONY2D/IslandBuilder.h"
#include "PS_AGONY2D/Interactivity/BodyHolder.h"

#include <cstdint>
#include <optional>
#include <span>

namespace PS_AGONY2D
{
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

	class ObjectManager
	{
	public:
		BodySoA bodies;
		ColliderSoA colliders;
		CircleSoA circles;
		BoxSoA boxes;
		PolygonSoA polygons;
		CapsuleSoA capsules;

		const MaterialManager& materialManager;

		// Set by sleepBody, cleared by consumeSleptFlag.
		bool sleptSincePass = false;

		//std::span<const Material> materials;
		ConstraintSystemArray& constraintSystems;

		// Set when a collider is created/destroyed. Cleared by Simulation once the BVH trees are rebuilt.
		bool spatialDirty = false;

		// Static colliders modified or destroyed since the last clear (by handle). Their saved contacts are stale.
		std::span<const Handle> getEditedStaticColliders() const noexcept;
		void clearEditedStaticColliders() noexcept;

		// Marks the collider as edited if its body is Static (no-op otherwise), so islands resting on it wake.
		void markColliderEdited(ObjectDenseIndex colliderIndex);

		explicit ObjectManager(
			MaterialManager& materialManager,
			ConstraintSystemArray& constraintSystems
		);

		// Creates a body with NO colliders. Mass/inertia are taken from params;
		// attaching colliders later does not recompute mass/inertia/COM.
		std::optional<ObjectDenseIndex> createBody(const CreateParams::Body& params);

		// Attaches a new collider of the given shape to an EXISTING body immediately. Wakes the body if it sleeps.
		// Returns std::nullopt if the body handle is stale.
		std::optional<ObjectDenseIndex> createCircleCollider(const CreateParams::CircleCollider& params);
		std::optional<ObjectDenseIndex> createBoxCollider(const CreateParams::BoxCollider& params);
		std::optional<PolygonColliderCreateResult> createPolygonCollider(const CreateParams::PolygonCollider& params);
		std::optional<ObjectDenseIndex> createCapsuleCollider(const CreateParams::CapsuleCollider& params);


		std::optional<ObjectDenseIndex> createCircle(const CreateParams::Circle& params);
		std::optional<ObjectDenseIndex> createBox(const CreateParams::Box& params);
		std::optional<ObjectDenseIndex> createPolygon(const CreateParams::Polygon& params);
		std::optional<ObjectDenseIndex> createCapsule(const CreateParams::Capsule& params);

		// Destroys a body and cascade-deletes every collider/spring attached to it.
		// Not safe for callbacks.
		void destroyBodyImmediate(ObjectDenseIndex bodyIndex);

		// Destroys a single collider without touching its owning body.
		// Not safe for callbacks.
		void destroyColliderImmediate(ObjectDenseIndex colliderIndex);

		// Constraint lifetime. ObjectManager owns body attachments; creating/destroying wakes the touched bodies
		// (and their sleeping islands). Not safe for callbacks or during solving.
		// Create: nullopt if a body handle is stale.
		std::optional<Handle> createSpring(const SpringConstraintSystem::CreateParams& params);
		std::optional<Handle> createRevoluteJoint(const RevoluteJointConstraintSystem::CreateParams& params);
		std::optional<Handle> createPrismaticJoint(const PrismaticJointConstraintSystem::CreateParams& params);
		std::optional<Handle> createSliderJoint(const SliderJointConstraintSystem::CreateParams& params);
		std::optional<Handle> createMotor(const MotorConstraintSystem::CreateParams& params);

		// Sleeping: moves the body to the Sleeping group and its colliders to the sleeping list. Body data is kept.
		// Any modification of a sleeping body or its colliders (commands, collider create/destroy) wakes it first.
		// Both return the NEW dense index (group moves change body indices). No-op if the body is in the wrong group.
		// Not safe for callbacks or during solving.
		//
		// Sleeping islands: bodies put to sleep together share a sleepIslandId (>= 2); pass it as sleepIslandId, or 0
		// for a standalone body (fresh id). wakeBody wakes the body's WHOLE island, so other bodies change index too:
		// only the returned index is valid afterwards. Single calls only: batches go through updateSleeping and
		// wakeSleepIslands, which order the moves by SLEEPING_AFTER_DYNAMIC.
		ObjectDenseIndex sleepBody(ObjectDenseIndex bodyIndex, uint32_t sleepIslandId = 0);
		ObjectDenseIndex wakeBody(ObjectDenseIndex bodyIndex);

		// Wakes every sleeping body. Woken island ids are queued for takeWokenIslandIds.
		void wakeAllBodies();

		// Wakes the given sleeping islands (ids >= 2, any order, duplicates and dead ids are skipped).
		// Cost is proportional to the woken bodies only: members come from the island's own list.
		// Woken ids are queued for takeWokenIslandIds.
		void wakeSleepIslands(std::span<const uint32_t> sortedUniqueIds);

		// Wakes the sleeping islands of every body in the contacts. Contact needs colliderA and colliderB handles.
		template<class ContactRange>
		void wakeIslandsOfContacts(const ContactRange& contacts)
		{
			const IndexRange sleeping = bodies.range(BodyGroup::Sleeping);
			if (sleeping.empty()) return;

			const ObjectDenseIndex* const bodyIndexPtr = colliders.bodyIndex.data();
			const uint32_t* const sleepIdPtr = bodies.sleepIslandId.data();

			wakeIdScratch.clear();
			for (const auto& contact : contacts)
			{
				const ObjectDenseIndex bodyA = bodyIndexPtr[colliders.handles.indexOfUnchecked(contact.colliderA)];
				const ObjectDenseIndex bodyB = bodyIndexPtr[colliders.handles.indexOfUnchecked(contact.colliderB)];

				if (bodyA - sleeping.begin < sleeping.size())
				{
					pushWakeId(sleepIdPtr[bodyA]);
				}
				if (bodyB - sleeping.begin < sleeping.size())
				{
					pushWakeId(sleepIdPtr[bodyB]);
				}
			}
			wakeCollectedIslandIds();
		}

		// Advances sleep timers of Dynamic bodies and sleeps every island whose bodies are all quiet long enough.
		// Islands containing held bodies stay awake.
		void updateSleeping(
			float deltaTime, Real speedThreshold, float sleepTimeThreshold,
			const IslandBuilder& islandBuilder, const Interactivity::BodyHolder& holder
		);

		// Island ids woken since the last call, in wake order. Also releases the ids for reuse, so the caller must
		// consume the list (clear the island's stored data) before the next sleep pass. Reused by the next call.
		std::span<const uint32_t> takeWokenIslandIds();
		bool hasWokenIslands() const noexcept;

		// True if any body was put to sleep since the last call (its contact data has to be stashed). Clears the flag.
		bool consumeSleptFlag() noexcept;

		size_t getSleepMemoryUsage() const noexcept;

		// Unique among live sleeping islands (id = pool slot + 2, recycled after the wake is drained). Never 0 or 1.
		uint32_t newSleepIslandId();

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
		std::optional<ColliderData> getColliderData(ObjectDenseIndex colliderIndex) const noexcept;
		// By handle; nullopt if stale.
		std::optional<BodyData> getBodyData(Handle body) const noexcept;
		std::optional<ColliderData> getColliderData(Handle collider) const noexcept;

	private:
		// TODO: Add un-added vectors to getMemoryUsage or alternative.

		ObjectCommandQueue commandQueue;
		SleepIslands sleepIslands;
		SleepDetector sleepDetector;
		StaticEditTracker staticEdits;

		std::vector<ObjectDenseIndex> wakeScratch;
		std::vector<uint32_t> wakeIdScratch;
		std::vector<Handle> constraintWakeScratch;
		std::vector<Handle> colliderMoveScratch;

		void pushWakeId(uint32_t islandId)
		{
			if (wakeIdScratch.empty() || wakeIdScratch.back() != islandId)
			{
				wakeIdScratch.push_back(islandId);
			}
		}

		// Logs and returns Handle::NULL_DENSE_INDEX if the handle is stale.
		ObjectDenseIndex findBody(Handle body, const char* callerName) const;

		// Commands.
		void applyCommand(const ObjectCommand& command);
		void applyConstraintCommand(const ObjectCommand& command);
		void applyBodyCommand(const ObjectCommand& command);
		void applyColliderCommand(const ObjectCommand& command);

		// Mass properties.
		void applyBodyMass(ObjectDenseIndex bodyIndex, Real newMass);
		void applyBodyMassFromDensity(ObjectDenseIndex bodyIndex, Real density);
		void recomputeBodyInertia(ObjectDenseIndex bodyIndex);

		// Body groups. Body memory order follows BodyGroup.
		// swapBodies: swaps two bodies and re-points their colliders.
		void swapBodies(ObjectDenseIndex indexA, ObjectDenseIndex indexB);
		// Moves a body across group boundaries with boundary swaps (<= 3). Returns the new dense index. Collider lists untouched.
		ObjectDenseIndex moveBodyToGroup(ObjectDenseIndex bodyIndex, BodyGroup target);
		// BodySoA::append + moves the new body into Static (invMass == 0) or Dynamic. Returns its final index.
		ObjectDenseIndex appendBody(
			Vec2 position, Vec2 velocity, Real rotation, Real angularVelocity,
			Real mass, Real invMass, Real inertia, Real invInertia,
			Vec2 localCenterOfMass
		);

		// Collider lifetime.
		ObjectDenseIndex createColliderInternal(
			ObjectDenseIndex bodyIndex, Vec2 localOffset, Real localRotation,
			MaterialIndex materialIndex, ColliderShapeType shapeType, ObjectDenseIndex shapeIndex
		);
		// Appends a single convex-polygon collider (assumed convex, CCW, >=3 vertices; not validated) to bodyIndex.
		ObjectDenseIndex createConvexPolygonColliderInternal(
			ObjectDenseIndex bodyIndex, Vec2 localOffset, Real localRotation,
			MaterialIndex materialIndex, std::vector<Vec2> convexVertices
		);
		// Removes a single collider (and its shape-SoA entry) from bodyIndex's owned list.
		void destroyColliderInternal(ObjectDenseIndex bodyIndex, ObjectDenseIndex colliderIndex);

		// Collider and shape groups (same scheme as bodies).
		// swapColliders: swaps two colliders and re-points owner bodies' lists and shape back-references.
		void swapColliders(ObjectDenseIndex indexA, ObjectDenseIndex indexB);
		// swapShapes: swaps two entries of one shape SoA and re-points their colliders.
		void swapShapes(ColliderShapeType type, ObjectDenseIndex indexA, ObjectDenseIndex indexB);
		GroupRanges& shapeGroups(ColliderShapeType type) noexcept;
		void popBackShape(ColliderShapeType type);
		// Moves a collider and its shape across group boundaries. Returns the new collider index.
		ObjectDenseIndex moveColliderToGroup(ObjectDenseIndex colliderIndex, BodyGroup target);
		// Moves a just-appended collider (+ its already appended shape) from Unused to its body's group. Returns the new collider index.
		ObjectDenseIndex placeNewCollider(ObjectDenseIndex colliderIndex);
		// Moves every collider of the body (and their shapes) to the group.
		void moveBodyColliders(ObjectDenseIndex bodyIndex, BodyGroup target);

		// Constraints.
		// Validates and wakes the bodies, appends via System::createAt, attaches.
		template<class System, class Params>
		std::optional<Handle> createConstraint(const Params& params);
		// Removes attachments and wakes the bodies. Not safe during solving.
		void destroyConstraintInternal(ConstraintType type, ObjectDenseIndex constraintIndex);
		// swapConstraints: swaps two constraints of one system and relinks their body attachments.
		void swapConstraints(ConstraintType type, ObjectDenseIndex indexA, ObjectDenseIndex indexB);
		// Moves a constraint across group boundaries (boundary swaps). Returns the new dense index.
		ObjectDenseIndex moveConstraintToGroup(ConstraintType type, ObjectDenseIndex constraintIndex, ConstraintGroup targetGroup);

		// Inactive if every body is static, else Active (Sleeping constraints are left alone). Returns the new index.
		ObjectDenseIndex refreshConstraintGroup(ConstraintType type, ObjectDenseIndex constraintIndex);

		// Refreshes every constraint attached to the body (call after body's static/dynamic state changed).
		void refreshBodyConstraintGroups(ObjectDenseIndex bodyIndex);

		// Sleeping.
		// Wakes exactly one body (no island logic). Returns its new index.
		ObjectDenseIndex wakeOne(ObjectDenseIndex bodyIndex);
		// Wakes the islands in wakeIdScratch (duplicates are skipped).
		void wakeCollectedIslandIds();
		// Moves a body across the boundary shared by two adjacent groups with a single swap. Returns the new index.
		template<BodyGroup FROM, BodyGroup TO>
		ObjectDenseIndex moveBodyToAdjacentGroup(ObjectDenseIndex bodyIndex);
	};
}
