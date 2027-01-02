#pragma once
#include "PS_AGONY2D/Objects/SoA/BodySoA.h"
#include "PS_AGONY2D/Types/CollisionEvent.h"
#include "PS_AGONY2D/Objects/SoA/ColliderSoA.h"
#include "PS_AGONY2D/CollisionDetection/Narrow/NarrowPhaseCollisionDetector.h"

#include "Common/SolverCore/CollisionSolverBase.h"

namespace PS_AGONY2D
{
	using namespace PS_AGONY_COMMON;
}

namespace PS_AGONY_COMMON
{
	template<>
	struct CollisionSolverTypenames<PS_AGONY2D::CollisionData>
	{
		using Vector = PS_AGONY2D::Vec2;
		using BodySoA = PS_AGONY2D::BodySoA;
		using ColliderSoAViewer = PS_AGONY2D::ColliderSoAViewer;
		using CollisionEvent = PS_AGONY2D::CollisionEvent;
		using PlannerElement = Real;

		static constexpr const char* LOG_PREFIX = "PS_AGONY2D";

		struct Settings : CollisionSolverSettings
		{
			enum class NormalSolverType
			{
				Iterative,
				Block
			};

			enum class ConstraintOrder
			{
				NormalFirst,
				FrictionFirst
			};

			static constexpr Real MAX_CONDITION_NUMBER = 1000.0f;

			NormalSolverType normalSolverType = NormalSolverType::Block;
			ConstraintOrder constraintOrder = ConstraintOrder::NormalFirst;
		};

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

		// Lean per-constraint streams: the solver loops never touch the full BodyCollisionData
		// (colliders, contact points, ids, penetration). Built once in computeConstraintData.
		struct VelocityHotData
		{
			DenseIndex bodyA, bodyB;
			PS_AGONY2D::Vec2 normal;
			uint32_t contactCount;
			std::array<PS_AGONY2D::PersistentImpulses, 2> impulses; // Working copy; scattered back to the detector's data at the end.
			Real invMassA, invMassB;
			Real invInertiaA, invInertiaB;
		};
	};
}

namespace PS_AGONY2D
{
	class CollisionSolver : public CollisionSolverBase<CollisionData>
	{
		// Structures / classes.

		struct BodyVelocities
		{
			Vec2 linearA, linearB;
			Real angularA, angularB;
		};
	private:
		void buildConstraints(
			std::span<CollisionData> source,
			size_t begin,
			size_t end,
			const size_t* order,
			CacheLineAlignedVector<CollisionEvent>& outEvents
		) override;

		void scatterImpulses(std::span<CollisionData> target, const size_t* order, SolvingPlan::Pass pass) const override;

		void applyWarmStarting(SolvingPlan::Pass pass) override;

		void solveVelocityConstraints(SolvingPlan::Pass pass) override;
	private:
		template<Settings::ConstraintOrder Order, Settings::NormalSolverType SolverType>
		void solveConstraintPass(SolvingPlan::Pass pass);

		static void solveNormalIterative1P(
			const VelocityConstraintData& velocityConstraintData,
			VelocityHotData& collisionData,
			BodyVelocities& velocities,
			const Vec2& normal
		);

		static void solveFrictionIterative1P(
			const VelocityConstraintData& velocityConstraintData,
			VelocityHotData& collisionData,
			BodyVelocities& velocities,
			const Vec2& tangent,
			Real staticFriction,
			Real dynamicFriction
		);

		static void solveNormalIterative2P(
			const VelocityConstraintData& velocityConstraintData,
			VelocityHotData& collisionData,
			BodyVelocities& velocities,
			const Vec2& normal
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
			Real effectiveMass
		);

		static void solveFrictionIterative2P(
			const VelocityConstraintData& velocityConstraintData,
			VelocityHotData& collisionData,
			BodyVelocities& velocities,
			const Vec2& tangent,
			Real staticFriction,
			Real dynamicFriction
		);
	};
}