#pragma once
#include "Common/Constraints/Solvers/ConstraintSolverBase.h"

#include "PS_AGONY3D/Constraints/SoA/SphericalJointSoA.h"
#include "PS_AGONY3D/Objects/SoA/BodySoA.h"
#include "PS_AGONY3D/Constraints/Solvers/JointMath.h"

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	struct SphericalJointConstraintData
	{
		DenseIndex bodyIndexA;
		DenseIndex bodyIndexB;
		JointMath::BodyPairMass mass;
		JointMath::PointBlock point;
	};

	// Soft spherical (ball) joint: pins two body-local anchor points together.
	// Needs up to date world inertia of the constrained bodies.
	class SphericalJointSolver final : public PairConstraintSolverBase<SphericalJointSolver, BodySoA, SphericalJointSoAViewer, SphericalJointConstraintData>
	{
		using Base = PairConstraintSolverBase<SphericalJointSolver, BodySoA, SphericalJointSoAViewer, SphericalJointConstraintData>;
	public:
		SphericalJointSolver() : Base(ConstraintSolverTuning{ 7'000, 3 }) {}

		void computeConstraintData(Real deltaTime, std::span<const size_t> jointIndices, size_t outOffset);

		void solveVelocityConstraints(SolvingPlan::Pass pass);
	};
}
