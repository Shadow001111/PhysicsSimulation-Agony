#pragma once
#include "Common/Constraints/Solvers/ConstraintSolverBase.h"
#include "PS_AGONY2D/Objects/SoA/BodySoA.h"

#include "PS_AGONY2D/Constraints/SoA/SpringSoA.h"

namespace PS_AGONY2D
{
	using namespace PS_AGONY_COMMON;

	struct SpringConstraintData
	{
		DenseIndex bodyIndexA, bodyIndexB;
		Vec2 dir;
		Vec2 rotatedAnchorA, rotatedAnchorB;
		Real invEffectiveMass; // 1 / (effectiveMass + gamma).
		Real bias; // beta * C.
		Real softness; // gamma.
		Real accumulatedImpulse;
	};

	class SpringSolver final : public PairConstraintSolverBase<SpringSolver, BodySoA, SpringSoAViewer, SpringConstraintData>
	{
		using Base = PairConstraintSolverBase<SpringSolver, BodySoA, SpringSoAViewer, SpringConstraintData>;
	public:
		SpringSolver() : Base(ConstraintSolverTuning{ 7'000, 2 }) {}

		void computeConstraintData(Real deltaTime, std::span<const size_t> constraintIndices, size_t outOffset);

		void solveVelocityConstraints(SolvingPlan::Pass pass);
	};
}