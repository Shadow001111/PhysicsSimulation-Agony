#pragma once
#include "Common/Constraints/Solvers/ConstraintSolverBase.h"
#include "PS_AGONY2D/Objects/SoA/BodySoA.h"

#include "PS_AGONY2D/Constraints/SoA/MotorSoA.h"

namespace PS_AGONY2D
{
	using namespace PS_AGONY_COMMON;

	struct MotorConstraintData
	{
		DenseIndex bodyIndex;
		size_t soaIndex;       // Original SoA index, for impulse write-back.
		Real invInertia;       // 0 = skip.
		Real inertia;          // Effective mass = 1 / invInertia, cached to avoid a divide.
		Real targetSpeed;
		Real maxImpulse;       // maxTorque * dt.
		Real accumulatedImpulse; // Local copy.
	};

	class MotorSolver final : public SingleConstraintSolverBase<MotorSolver, BodySoA, MotorSoAViewer, MotorConstraintData>
	{
		using Base = SingleConstraintSolverBase<MotorSolver, BodySoA, MotorSoAViewer, MotorConstraintData>;
	public:
		MotorSolver() : Base(ConstraintSolverTuning{ 20'000, 2 }) {}

		void computeConstraintData(Real deltaTime, std::span<const size_t> constraintIndices, size_t outOffset);

		// Applies the accumulated impulse to the body. Runs through the solving plan before the first iteration.
		void warmStart(SolvingPlan::Pass pass);

		void solveVelocityConstraints(SolvingPlan::Pass pass);
	};
}