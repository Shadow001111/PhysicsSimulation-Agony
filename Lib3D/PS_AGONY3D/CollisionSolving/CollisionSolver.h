#pragma once
#include "PS_AGONY3D/Objects/SoA/BodySoA.h"
#include "PS_AGONY3D/Types/CollisionEvent.h"
#include "PS_AGONY3D/Objects/SoA/ColliderSoA.h"
#include "PS_AGONY3D/CollisionDetection/Narrow/NarrowPhaseCollisionDetector.h"

#include "Common/SolverCore/CollisionSolverBase.h"

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;
}

namespace PS_AGONY_COMMON
{
	template<>
	struct CollisionSolverTypenames<PS_AGONY3D::CollisionData>
	{
		using Vector = PS_AGONY3D::Vec3;
		using BodySoA = PS_AGONY3D::BodySoA;
		using ColliderSoAViewer = PS_AGONY3D::ColliderSoAViewer;
		using CollisionEvent = PS_AGONY3D::CollisionEvent;
		using PlannerElement = PS_AGONY3D::Vec3;
		using Settings = CollisionSolverSettings;

		static constexpr const char* LOG_PREFIX = "PS_AGONY3D";

		struct VelocityConstraintData
		{
			struct ContactData
			{
				PS_AGONY3D::Vec3 rA, rB; // Contact point relative to the centers of mass.
				Real normalMass;
				Real tangentMass1, tangentMass2;
				Real velocityBias;
			};

			std::array<ContactData, 4> points;
		};

		struct PersistentImpulsesAoS
		{
			Real normalImpulseAccumulator = 0;
			PS_AGONY3D::Vec3 tangentImpulseAccumulator{ 0 }; // World space.
		};

		// Lean per-constraint streams: the solver loops never touch the full BodyCollisionData
		// (colliders, contact points, ids, penetration). Built once in computeConstraintData.
		struct VelocityHotData
		{
			DenseIndex bodyA, bodyB;
			PS_AGONY3D::Vec3 normal;
			PS_AGONY3D::Vec3 tangent1, tangent2;
			uint32_t contactCount;
			std::array<PersistentImpulsesAoS, 4> impulses; // Working copy; scattered back to the detector's data at the end.
			Real invMassA, invMassB;
			PS_AGONY3D::SymmetricMat3 invInertiaA, invInertiaB; // World space.
		};
	};
}

namespace PS_AGONY3D
{
	class CollisionSolver : public CollisionSolverBase<CollisionData>
	{
		// Structures / classes.

		using PersistentImpulsesAoS = Typenames::PersistentImpulsesAoS;

		struct BodyVelocities
		{
			Vec3 linearA, linearB;
			Vec3 angularA, angularB;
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
		static void solveNormal(
			const VelocityConstraintData::ContactData& contactData,
			const VelocityHotData& collisionData,
			PersistentImpulsesAoS& impulses,
			BodyVelocities& velocities
		);

		static void solveFriction(
			const VelocityConstraintData::ContactData& contactData,
			const VelocityHotData& collisionData,
			PersistentImpulsesAoS& impulses,
			BodyVelocities& velocities,
			const FrictionData& frictionData
		);

		static void applyImpulse(
			const VelocityConstraintData::ContactData& contactData,
			const VelocityHotData& collisionData,
			BodyVelocities& velocities,
			const Vec3& impulse
		);
	};
}