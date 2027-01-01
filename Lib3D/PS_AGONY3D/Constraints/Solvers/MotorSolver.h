#pragma once
#include "Common/Constraints/Solvers/ConstraintSolverBase.h"

#include "PS_AGONY3D/Constraints/SoA/MotorSoA.h"
#include "PS_AGONY3D/Objects/SoA/BodySoA.h"
#include "PS_AGONY3D/Constraints/Solvers/JointMath.h"

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	struct MotorConstraintData
	{
		DenseIndex bodyIndexA;
		DenseIndex bodyIndexB;
		JointMath::BodyPairMass mass;
		size_t soaIndex;         // Original SoA index, for impulse write-back.
		Vec3 axis;               // World space, rotates with body A.
		Real effectiveMass;      // 0 = skip.
		Real targetSpeed;
		Real maxImpulse;         // maxTorque * dt.
		Real accumulatedImpulse; // Local copy.
		bool needsWarmStart;     // Applied by the first iteration.
	};

	// Angular motor between two bodies. Warm started with the impulse of the previous step.
	// Needs up to date world inertia of the constrained bodies.
	class MotorSolver final : public PairConstraintSolverBase<MotorSolver, BodySoA, MotorSoAViewer, MotorConstraintData>
	{
		using Base = PairConstraintSolverBase<MotorSolver, BodySoA, MotorSoAViewer, MotorConstraintData>;
	public:
		MotorSolver() : Base(ConstraintSolverTuning{ 20'000, 3 }) {}

		void computeConstraintData(Real deltaTime, std::span<const size_t> jointIndices, size_t outOffset);

		void solveVelocityConstraints(SolvingPlan::Pass pass);
	};
}
