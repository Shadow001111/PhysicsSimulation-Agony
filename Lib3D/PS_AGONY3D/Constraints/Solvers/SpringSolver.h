#pragma once
#include "Common/Constraints/Solvers/ConstraintSolverBase.h"

#include "PS_AGONY3D/Constraints/SoA/SpringSoA.h"
#include "PS_AGONY3D/Objects/SoA/BodySoA.h"

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	struct SpringConstraintData
	{
		DenseIndex bodyIndexA;
		DenseIndex bodyIndexB;
		Vec3 direction;
		Vec3 angularAxisA;        // Anchor x direction.
		Vec3 angularAxisB;
		Vec3 angularResponseA;    // World inverse inertia * angular axis.
		Vec3 angularResponseB;
		Real invEffectiveMass;    // 1 / (effective mass + softness). Zero disables the spring.
		Real bias;
		Real softness;
		Real accumulatedImpulse;  // Over the iterations of one step.
	};

	// Needs up to date world inertia of the constrained bodies.
	class SpringSolver final : public PairConstraintSolverBase<SpringSolver, BodySoA, SpringSoAViewer, SpringConstraintData>
	{
		using Base = PairConstraintSolverBase<SpringSolver, BodySoA, SpringSoAViewer, SpringConstraintData>;
	public:
		SpringSolver() : Base(ConstraintSolverTuning{ 7'000, 3 }) {}

		void computeConstraintData(Real deltaTime, std::span<const size_t> springIndices, size_t outOffset);

		void solveVelocityConstraints(SolvingPlan::Pass pass);
	};
}
