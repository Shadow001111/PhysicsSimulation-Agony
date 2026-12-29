#pragma once
#include "PS_AGONY3D/Simulation.h"
#include "PS_AGONY3D/Types/Camera3D.h"

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

// The only place that talks to Simulation, ObjectAPI, ConstraintAPI, the broad phase and the body holder.
// Objects are addressed by handles. Materials are addressed by index.
namespace PS_AGONY_EDITOR::Bridge
{
	using namespace PS_AGONY3D;

	using ColliderInfo = ColliderData;
	using BodyInfo = BodyData;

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
		std::vector<DenseIndex> found;
	};

	// Body transform snapshot. Local points are relative to the center of mass.
	struct BodyFrame
	{
		Vec3 center{ 0 };
		Quat rotation{ 1, 0, 0, 0 };
		Vec3 localCenterOfMass{ 0 };
		bool isStatic = false;
	};

	inline Vec3 localToWorld(const BodyFrame& frame, const Vec3& local) noexcept
	{
		return frame.center + frame.rotation * local;
	}

	inline Vec3 worldToLocal(const BodyFrame& frame, const Vec3& world) noexcept
	{
		return glm::conjugate(frame.rotation) * (world - frame.center);
	}

	struct PickResult
	{
		Handle body;
		Handle collider;
		Vec3 point{ 0 };
		Vec3 normal{ 0 };
	};

	struct ColliderBounds
	{
		ColliderShapeType shapeType{};
		Vec3 center{ 0 };
		Quat rotation{ 1, 0, 0, 0 };
		Real radius = 0;          // Sphere, Capsule.
		Vec3 halfExtents{ 0 };    // Box.
		const PolyhedronGeometry* polyhedron = nullptr; // Polyhedron.
		Real halfLength = 0;      // Capsule.
	};

	// Bodies.
	bool isBodyValid(Simulation& simulation, Handle body);
	std::optional<BodyInfo> getBodyInfo(Simulation& simulation, Handle body);
	std::optional<BodyFrame> getBodyFrame(Simulation& simulation, Handle body);
	void setBodyPosition(Simulation& simulation, Handle body, Vec3 position);
	void setBodyVelocity(Simulation& simulation, Handle body, Vec3 velocity);
	void setBodyAngularVelocity(Simulation& simulation, Handle body, Vec3 angularVelocity);
	void setBodyMass(Simulation& simulation, Handle body, Real mass);
	void setBodyMassFromDensity(Simulation& simulation, Handle body, Real density);
	void setBodyLocalCenterOfMass(Simulation& simulation, Handle body, Vec3 localCenterOfMass);
	void recomputeBodyInertia(Simulation& simulation, Handle body);
	void destroyBody(Simulation& simulation, Handle body);
	std::optional<Handle> createSphere(Simulation& simulation, const CreateParams::Sphere& params);
	std::optional<Handle> createBox(Simulation& simulation, const CreateParams::Box& params);
	std::optional<Handle> createPolyhedron(Simulation& simulation, const CreateParams::Polyhedron& params);
	std::optional<Handle> createCapsule(Simulation& simulation, const CreateParams::Capsule& params);

	// Colliders. Lists are sorted by slot.
	bool isColliderValid(Simulation& simulation, Handle collider);
	std::optional<ColliderInfo> getColliderInfo(Simulation& simulation, Handle collider);
	void getBodyColliders(Simulation& simulation, Handle body, std::vector<Handle>& out);
	void getBodyColliderBounds(Simulation& simulation, Handle body, std::vector<ColliderBounds>& out);
	void setColliderLocalOffset(Simulation& simulation, Handle collider, Vec3 offset);
	void setColliderLocalRotation(Simulation& simulation, Handle collider, Quat rotation);
	void setColliderMaterial(Simulation& simulation, Handle collider, int materialIndex);
	void setSphereRadius(Simulation& simulation, Handle collider, Real radius);
	void setBoxSize(Simulation& simulation, Handle collider, Vec3 size);
	void setCapsuleShape(Simulation& simulation, Handle collider, Real length, Real radius);
	bool setColliderCallback(Simulation& simulation, Handle collider, CollisionCallbackIndex callbackId, Real threshold);
	bool addSphereCollider(Simulation& simulation, Handle body, Real radius);
	bool addBoxCollider(Simulation& simulation, Handle body, Vec3 size);
	bool addCapsuleCollider(Simulation& simulation, Handle body, Real length, Real radius);
	void destroyCollider(Simulation& simulation, Handle collider);

	// Picking. Closest ray hit.
	std::optional<PickResult> pickCollider(Simulation& simulation, const Ray& ray);
	void queryBodiesInFrustum(Simulation& simulation, const std::array<Plane, 6>& planes, QueryScratch& scratch, std::vector<Handle>& out);

	// Constraints. Every type joins two bodies; traits describe what else it has.
	constexpr uint32_t TRAIT_ANCHORS = 1u << 0;
	constexpr uint32_t TRAIT_AXIS = 1u << 1;
	constexpr uint32_t TRAIT_AXIS_B = 1u << 2;
	constexpr uint32_t TRAIT_REST_LENGTH = 1u << 3;
	constexpr uint32_t TRAIT_STIFFNESS = 1u << 4;
	constexpr uint32_t TRAIT_LIMITS = 1u << 5;
	constexpr uint32_t TRAIT_MOTOR = 1u << 6;
	constexpr uint32_t TRAIT_REFERENCE_ROTATION = 1u << 7;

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
		float axis[3] = { 0.0f, 0.0f, 1.0f }; // World space.
	};

	struct ConstraintState
	{
		Handle bodyA{};
		Handle bodyB{};
		Vec3 localAnchorA{ 0 };
		Vec3 localAnchorB{ 0 };
		Real restLength = 0;
		Real stiffness = 0;
		Real damping = 0;
		Vec3 localAxisA{ 1, 0, 0 };
		Vec3 localAxisB{ 1, 0, 0 };
		bool enableLimit = false;
		Real lowerLimit = 0;
		Real upperLimit = 0;
		Real targetSpeed = 0;
		Real maxTorque = 0;
		Real accumulatedImpulse = 0;
	};

	enum class ConstraintCreateResult : uint8_t { Created, StaleBody, SameBody, Failed };

	std::string getConstraintName(Simulation& simulation, ConstraintType type);
	uint32_t getConstraintTraits(ConstraintType type);
	ConstraintSettings getDefaultConstraintSettings(ConstraintType type);

	// Spring rest length is derived from the anchors. Prismatic axis points from the first anchor to the second,
	// falling back to settings.axis; hinge and motor axes are settings.axis.
	ConstraintCreateResult createConstraint(
		Simulation& simulation,
		ConstraintType type,
		Handle bodyA,
		Vec3 localAnchorA,
		Handle bodyB,
		Vec3 localAnchorB,
		const ConstraintSettings& settings);

	// Sorted by type, then slot.
	void getBodyConstraints(Simulation& simulation, Handle body, std::vector<ConstraintRef>& out);
	std::optional<ConstraintState> getConstraintState(Simulation& simulation, ConstraintRef constraint);
	void setConstraintAnchorA(Simulation& simulation, ConstraintRef constraint, Vec3 anchor);
	void setConstraintAnchorB(Simulation& simulation, ConstraintRef constraint, Vec3 anchor);
	void setConstraintRestLength(Simulation& simulation, ConstraintRef constraint, Real restLength);
	void setConstraintStiffness(Simulation& simulation, ConstraintRef constraint, Real stiffness);
	void setConstraintDamping(Simulation& simulation, ConstraintRef constraint, Real damping);
	void setConstraintAxisA(Simulation& simulation, ConstraintRef constraint, Vec3 axis);
	void setConstraintAxisB(Simulation& simulation, ConstraintRef constraint, Vec3 axis);
	void setConstraintLimits(Simulation& simulation, ConstraintRef constraint, Real lowerLimit, Real upperLimit);
	void setConstraintLimitEnabled(Simulation& simulation, ConstraintRef constraint, bool isEnabled);
	void setConstraintTargetSpeed(Simulation& simulation, ConstraintRef constraint, Real targetSpeed);
	void setConstraintMaxTorque(Simulation& simulation, ConstraintRef constraint, Real maxTorque);
	void resetConstraintReferenceRotation(Simulation& simulation, ConstraintRef constraint);
	void destroyConstraint(Simulation& simulation, ConstraintRef constraint);

	// Materials.
	int getMaterialCount(Simulation& simulation);
	bool isMaterialAlive(Simulation& simulation, int materialIndex);
	std::optional<Material> getMaterial(Simulation& simulation, int materialIndex);
	void setMaterial(Simulation& simulation, int materialIndex, const Material& material);
	void createMaterial(Simulation& simulation);
	void destroyMaterial(Simulation& simulation, int materialIndex);

	// Simulation control and body holder.
	bool isPaused(Simulation& simulation);
	void setPaused(Simulation& simulation, bool isPaused);

	// Holds primary at grabWorld (or at its center of mass) and every other body in `bodies` at its center of mass.
	// Fails for a busy holder, an invalid body or a static primary.
	bool beginHold(Simulation& simulation, Handle primary, Vec3 grabWorld, bool anchorAtGrab, std::span<const Handle> bodies);
	void removeInvalidHeldBodies(Simulation& simulation);
	void moveHolder(Simulation& simulation, Vec3 target, Real deltaTime);
	void releaseHeld(Simulation& simulation);
}
