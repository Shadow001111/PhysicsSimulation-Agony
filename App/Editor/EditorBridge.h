#pragma once
#include "PS_AGONY2D/Simulation.h"
#include "PS_AGONY2D/Types/Types.h"

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

// The only place that talks to Simulation, ObjectAPI, ConstraintAPI, the broad phase and the body holder.
// Objects are addressed by handles. Materials are addressed by index.
namespace PS_AGONY_EDITOR::Bridge
{
	using namespace PS_AGONY2D;

	using ColliderInfo = ColliderData;

	inline bool slotLess(Handle first, Handle second) noexcept
	{
		return first.slot < second.slot;
	}

	inline bool slotEqual(Handle first, Handle second) noexcept
	{
		return first.slot == second.slot;
	}

	struct QueryScratch
	{
		std::vector<ObjectDenseIndex> found;
	};

	struct BodyInfo
	{
		Vec2 position{ 0 };
		Real rotation = 0;
		Vec2 velocity{ 0 };
		Real angularVelocity = 0;
		Real mass = 0;
		Real inertia = 0;
		Vec2 localCenterOfMass{ 0 };
		bool isStatic = false;
	};

	// Body transform snapshot. Local points are relative to the center of mass.
	struct BodyFrame
	{
		Vec2 center{ 0 };
		Real rotationCos = 1;
		Real rotationSin = 0;
		Vec2 localCenterOfMass{ 0 };
		bool isStatic = false;
	};

	inline Vec2 localToWorld(const BodyFrame& frame, Vec2 local) noexcept
	{
		return Vec2(
			frame.center.x + local.x * frame.rotationCos - local.y * frame.rotationSin,
			frame.center.y + local.x * frame.rotationSin + local.y * frame.rotationCos);
	}

	inline Vec2 worldDirectionToLocal(const BodyFrame& frame, Vec2 direction) noexcept
	{
		return Vec2(
			direction.x * frame.rotationCos + direction.y * frame.rotationSin,
			-direction.x * frame.rotationSin + direction.y * frame.rotationCos);
	}

	inline Vec2 worldToLocal(const BodyFrame& frame, Vec2 world) noexcept
	{
		return worldDirectionToLocal(frame, world - frame.center);
	}

	struct PickResult
	{
		Handle body;
		Handle collider;
	};

	// Bodies.
	bool isBodyValid(Simulation& sim, Handle body);
	std::optional<BodyInfo> getBodyInfo(Simulation& sim, Handle body);
	std::optional<BodyFrame> getBodyFrame(Simulation& sim, Handle body);
	void setBodyPosition(Simulation& sim, Handle body, Vec2 position);
	void setBodyRotation(Simulation& sim, Handle body, Real rotation);
	void setBodyVelocity(Simulation& sim, Handle body, Vec2 velocity);
	void setBodyAngularVelocity(Simulation& sim, Handle body, Real angularVelocity);
	void setBodyMass(Simulation& sim, Handle body, Real mass);
	void setBodyInertia(Simulation& sim, Handle body, Real inertia);
	void setBodyMassFromDensity(Simulation& sim, Handle body, Real density);
	void setBodyLocalCenterOfMass(Simulation& sim, Handle body, Vec2 localCenterOfMass);
	void recomputeBodyInertia(Simulation& sim, Handle body);
	void destroyBody(Simulation& sim, Handle body);
	std::optional<Handle> createCircle(Simulation& sim, const CreateParams::Circle& params);
	std::optional<Handle> createBox(Simulation& sim, const CreateParams::Box& params);
	std::optional<Handle> createCapsule(Simulation& sim, const CreateParams::Capsule& params);
	std::optional<Handle> createPolygon(Simulation& sim, const CreateParams::Polygon& params);

	// Colliders. Lists are sorted by slot.
	bool isColliderValid(Simulation& sim, Handle collider);
	std::optional<ColliderInfo> getColliderInfo(Simulation& sim, Handle collider);
	void getBodyColliders(Simulation& sim, Handle body, std::vector<Handle>& out);
	void getBodyColliderBounds(Simulation& sim, Handle body, std::vector<AABB>& out);
	void setColliderLocalOffset(Simulation& sim, Handle collider, Vec2 offset);
	void setColliderLocalRotation(Simulation& sim, Handle collider, Real rotation);
	void setColliderMaterial(Simulation& sim, Handle collider, int materialIndex);
	void setCircleRadius(Simulation& sim, Handle collider, Real radius);
	void setBoxSize(Simulation& sim, Handle collider, Vec2 size);
	void setCapsuleShape(Simulation& sim, Handle collider, Real length, Real radius);
	bool setColliderCallback(Simulation& sim, Handle collider, CollisionCallbackIndex callbackId, Real threshold);
	bool addCircleCollider(Simulation& sim, Handle body, Real radius);
	bool addBoxCollider(Simulation& sim, Handle body, Vec2 size);
	bool addCapsuleCollider(Simulation& sim, Handle body, Real length, Real radius);
	void destroyCollider(Simulation& sim, Handle collider);

	// Picking. Exact shape test, smallest AABB wins.
	std::optional<PickResult> pickCollider(Simulation& sim, Vec2 point, Real tolerance, QueryScratch& scratch);
	void queryBodiesInBox(Simulation& sim, const AABB& box, QueryScratch& scratch, std::vector<Handle>& out);

	// Constraints.
	constexpr uint32_t TRAIT_TWO_BODIES = 1u << 0;
	constexpr uint32_t TRAIT_AXIS = 1u << 1;
	constexpr uint32_t TRAIT_REST_LENGTH = 1u << 2;
	constexpr uint32_t TRAIT_STIFFNESS = 1u << 3;
	constexpr uint32_t TRAIT_LIMITS = 1u << 4;
	constexpr uint32_t TRAIT_MOTOR = 1u << 5;
	constexpr uint32_t TRAIT_REFERENCE_ANGLE = 1u << 6;

	struct ConstraintRef
	{
		ConstraintType type;
		Handle handle;
	};

	struct ConstraintSettings
	{
		float stiffness = 50.0f;
		float damping = 0.0f;
		bool enableLimit = false;
		float lowerLimit = -1.0f;
		float upperLimit = 1.0f;
		float targetSpeed = 1.0f;
		float maxTorque = 100.0f;
	};

	struct ConstraintState
	{
		Handle bodyA{};
		Handle bodyB{};
		Vec2 localAnchorA{ 0 };
		Vec2 localAnchorB{ 0 };
		Vec2 localAxisA{ 0 };
		Real restLength = 0;
		Real stiffness = 0;
		Real damping = 0;
		bool enableLimit = false;
		Real lowerLimit = 0;
		Real upperLimit = 0;
		Real targetSpeed = 0;
		Real maxTorque = 0;
		Real accumulatedImpulse = 0;
	};

	struct ConstraintLink
	{
		Handle bodyA{};
		Handle bodyB{};
		Vec2 localAnchorA{ 0 };
		Vec2 localAnchorB{ 0 };
	};

	enum class ConstraintCreateResult : uint8_t { Created, StaleBody, SameBody, Failed };

	std::string getConstraintName(Simulation& sim, ConstraintType type);
	uint32_t getConstraintTraits(ConstraintType type);
	ConstraintSettings getDefaultConstraintSettings(ConstraintType type);

	// Spring rest length and joint axis are derived from the anchors. Motors use bodyA only.
	ConstraintCreateResult createConstraint(
		Simulation& sim,
		ConstraintType type,
		Handle bodyA,
		Vec2 localAnchorA,
		Handle bodyB,
		Vec2 localAnchorB,
		const ConstraintSettings& settings);

	// Sorted by type, then slot.
	void getBodyConstraints(Simulation& sim, Handle body, std::vector<ConstraintRef>& out);
	std::optional<ConstraintState> getConstraintState(Simulation& sim, ConstraintRef constraint);
	std::optional<ConstraintLink> getConstraintLink(Simulation& sim, ConstraintRef constraint);
	void setConstraintAnchorA(Simulation& sim, ConstraintRef constraint, Vec2 anchor);
	void setConstraintAnchorB(Simulation& sim, ConstraintRef constraint, Vec2 anchor);
	void setConstraintAxisA(Simulation& sim, ConstraintRef constraint, Vec2 axis);
	void setConstraintRestLength(Simulation& sim, ConstraintRef constraint, Real restLength);
	void setConstraintStiffness(Simulation& sim, ConstraintRef constraint, Real stiffness);
	void setConstraintDamping(Simulation& sim, ConstraintRef constraint, Real damping);
	void setConstraintLimits(Simulation& sim, ConstraintRef constraint, Real lowerLimit, Real upperLimit);
	void setConstraintLimitEnabled(Simulation& sim, ConstraintRef constraint, bool isEnabled);
	void setConstraintTargetSpeed(Simulation& sim, ConstraintRef constraint, Real targetSpeed);
	void setConstraintMaxTorque(Simulation& sim, ConstraintRef constraint, Real maxTorque);
	void resetConstraintReferenceAngle(Simulation& sim, ConstraintRef constraint);
	void destroyConstraint(Simulation& sim, ConstraintRef constraint);

	// Materials.
	int getMaterialCount(Simulation& sim);
	bool isMaterialAlive(Simulation& sim, int materialIndex);
	std::optional<Material> getMaterial(Simulation& sim, int materialIndex);
	void setMaterial(Simulation& sim, int materialIndex, const Material& material);
	void createMaterial(Simulation& sim);
	void destroyMaterial(Simulation& sim, int materialIndex);

	// Simulation control and body holder.
	bool isPaused(Simulation& sim);
	void setPaused(Simulation& sim, bool isPaused);

	// Holds primary at grabWorld (or at its center of mass) and every other body in `bodies` at its center of mass.
	// Fails for a busy holder, an invalid body or a static primary.
	bool beginHold(Simulation& sim, Handle primary, Vec2 grabWorld, bool anchorAtGrab, std::span<const Handle> bodies);
	void removeInvalidHeldBodies(Simulation& sim);
	void moveHolder(Simulation& sim, Vec2 target, Real deltaTime);
	void rotateHolder(Simulation& sim, Real angle);
	void releaseHeld(Simulation& sim);
}
