#pragma once
#include "Common/Constraints/Solvers/ConstraintSolverBase.h"

#include "PS_AGONY3D/Constraints/SoA/RevoluteJointSoA.h"
#include "PS_AGONY3D/Objects/SoA/BodySoA.h"
#include "PS_AGONY3D/Constraints/Solvers/JointMath.h"

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	struct RevoluteJointConstraintData
	{
		DenseIndex bodyIndexA;
		DenseIndex bodyIndexB;
		JointMath::BodyPairMass mass;
		JointMath::PointBlock point;
		// World space, perpendicular to the hinge axis of body A.
		Vec3 tangent1;
		Vec3 tangent2;
		// Symmetric inverse effective mass of the angular block: [invK11 invK12; invK12 invK22].
		Real invK11, invK12, invK22;
		Real bias1, bias2;
		Real accumulatedImpulse1, accumulatedImpulse2; // Angular block.
	};

	// Soft revolute (hinge) joint: a point block plus a 2-DOF block keeping the axes aligned.
	// Needs up to date world inertia of the constrained bodies.
	class RevoluteJointSolver final : public PairConstraintSolverBase<RevoluteJointSolver, BodySoA, RevoluteJointSoAViewer, RevoluteJointConstraintData>
	{
		using Base = PairConstraintSolverBase<RevoluteJointSolver, BodySoA, RevoluteJointSoAViewer, RevoluteJointConstraintData>;
	public:
		RevoluteJointSolver() : Base(ConstraintSolverTuning{ 7'000, 3 }) {}

		void computeConstraintData(Real deltaTime, std::span<const size_t> jointIndices, size_t outOffset);

		void solveVelocityConstraints(SolvingPlan::Pass pass);
	};
}
