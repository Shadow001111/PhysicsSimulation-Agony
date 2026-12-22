#pragma once
#include "SolverBase.h"

#include "PS_AGONY2D/Objects/SoA/ColliderSoA.h"

#include "PS_AGONY2D/CollisionDetection/Narrow/NarrowPhaseCollisionDetector.h"

#include "PS_AGONY2D/Types/Material.h"
#include "PS_AGONY2D/Types/CollisionEvent.h"

#include <array>
#include <span>

namespace PS_AGONY2D
{
	class CollisionSolver : public SolverBase
	{
		// Structures / classes.

		struct VelocityConstraintData
		{
			struct ContactData
			{
				Real rAn, rBn; // dot(rAPerp, n), dot(rBPerp, n).
				Real rAt, rBt; // dot(rAPerp, t), dot(rBPerp, t).
				Real normalMass;
				Real tangentMass;
				Real velocityBias;
			};

			std::array<ContactData, 2> points;
		};

		struct FrictionData
		{
			Real staticFriction;
			Real dynamicFriction;
		};

		// Lean per-constraint streams: the solver loops never touch the full BodyCollisionData
		// (colliders, contact points, ids, penetration). Built once in computeConstraintData.
		struct VelocityHotData
		{
			ObjectDenseIndex bodyA, bodyB;
			Vec2 normal;
			uint32_t contactCount;
			std::array<PersistentImpulses, 2> impulses; // Working copy; scattered back to the detector's data at the end.
			Real invMassA, invMassB;
			Real invInertiaA, invInertiaB;
		};

		struct PositionHotData
		{
			ObjectDenseIndex bodyA, bodyB;
			Vec2 normal;
			Real penetrationBase;
		};

		struct BodyVelocities
		{
			Vec2 linearA, linearB;
			Real angularA, angularB;
		};

		struct SimulationSettings
		{
			enum class SolverType
			{
				Iterative,
				Block
			};

			static constexpr Real RESTITUTION_VELOCITY_THRESHOLD = 0.0;
			static constexpr Real MAX_CONDITION_NUMBER = 1000.0f;
			static constexpr SolverType NORMAL_SOLVER_TYPE = SolverType::Block;

			// Baumgarte stabilization.
			const Real positionCorrectionPercent = 0.5;
			const Real positionCorrectionSlop = 0.001;
		};

		// Member fields.

		const Material* materials = nullptr;
		ColliderSoAViewer colliders;

		CacheLineAlignedVector<ObjectPair> collidingBodyPairs;

		// All containers below are indexed in solving order.
		CacheLineAlignedVector<VelocityHotData> velocityHotContainer;
		CacheLineAlignedVector<PositionHotData> positionHotContainer;
		CacheLineAlignedVector<VelocityConstraintData> velocityConstraintContainer;
		CacheLineAlignedVector<FrictionData> frictionDataContainer;

		size_t activeCollisionCount = 0;

		// Collision events, recorded in computeConstraintData in solving order (deterministic). Cleared every solve.
		CacheLineAlignedVector<CollisionEvent> collisionEvents;
		bool recordCollisionEvents = false;

		SimulationSettings simulationSettings;
	public:
		CollisionSolver() = default;
		~CollisionSolver() override = default;
		CollisionSolver(const CollisionSolver&) = delete;
		CollisionSolver& operator=(const CollisionSolver&) = delete;
		CollisionSolver(CollisionSolver&&) = delete;
		CollisionSolver& operator=(CollisionSolver&&) = delete;

		void setDataViewers(
			BodySoA& bodies,
			const ColliderSoAViewer& colliders,
			const Material* materials
		);

		// Fills internal array with colliders' owners.
		// Must be called before solving.
		std::span<const ObjectPair> fillCollidingBodyPairs(std::span<const CollisionData> collisionData);

		void solveCollisions(
			std::span<CollisionData> collisionData,
			uint32_t velocityIterations,
			uint32_t positionIterations
		);

		void resetCollisionData();

		// Runtime gate. When false, the solver does no event work at all.
		void setCollisionEventRecording(bool enabled);

		// Valid until the next solveCollisions/reportNoCollisions.
		std::span<const CollisionEvent> getCollisionEvents() const noexcept { return collisionEvents; }

		// (Velocity, Position).
		Vec2 computeConstraintErrors() const;

		void collectMemoryUsage(MemoryUsageTracking& memoryTracking, uint32_t parentNodeIndex) const override;
	private:
		// Collision constraint solving.

		size_t planWorkerCount(size_t collisionCount) const;

		// Builds all constraint streams. If 'order' is not null, constraint c is built from source[order[c]].
		void computeConstraintData(std::span<CollisionData> source, const size_t* order);

		// Writes the solved impulses back to the detector's persistent contact data.
		void scatterImpulses(std::span<CollisionData> target, const size_t* order) const;

		void applyWarmStarting(SolvingPlan::Pass pass);

		void solveVelocityConstraints(SolvingPlan::Pass pass);

		void solvePositionConstraints(SolvingPlan::Pass pass);

		void solveConstraintsThreaded(
			uint32_t velocityIterations,
			uint32_t positionIterations
		);
	private:
		static void solveNormalIterative1P(
			const VelocityConstraintData& velocityConstraintData,
			VelocityHotData& collisionData,
			BodyVelocities& velocities,
			const Vec2& normal,
			Real& outJn
		);

		static void solveFrictionIterative1P(
			const VelocityConstraintData& velocityConstraintData,
			VelocityHotData& collisionData,
			BodyVelocities& velocities,
			const Vec2& tangent,
			Real staticFriction,
			Real dynamicFriction,
			Real jn
		);

		static void solveNormalIterative2P(
			const VelocityConstraintData& velocityConstraintData,
			VelocityHotData& collisionData,
			BodyVelocities& velocities,
			const Vec2& normal,
			std::array<Real, 2>& jnArray
		);

		static bool trySolveBlock2P(
			const VelocityConstraintData& velocityConstraintData,
			Real accumulatedImpulse0,
			Real accumulatedImpulse1,
			Real velocityAlongNormal0,
			Real velocityAlongNormal1,
			Real effectiveMass,
			Real invInertiaA,
			Real invInertiaB,
			Real& outX0,
			Real& outX1
		);

		static void solveNormalBlock2P(
			const VelocityConstraintData& velocityConstraintData,
			VelocityHotData& collisionData,
			BodyVelocities& velocities,
			const Vec2& normal,
			Real effectiveMass,
			std::array<Real, 2>& jnArray
		);

		static void solveFrictionIterative2P(
			const VelocityConstraintData& velocityConstraintData,
			VelocityHotData& collisionData,
			BodyVelocities& velocities,
			const Vec2& tangent,
			Real staticFriction,
			Real dynamicFriction,
			const std::array<Real, 2>& jnArray
		);
	};
}