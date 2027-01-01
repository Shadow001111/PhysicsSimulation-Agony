#pragma once
#include "Common/Constraints/Solvers/ConstraintSolverBase.h"

#include "PS_AGONY3D/Constraints/SoA/PrismaticJointSoA.h"
#include "PS_AGONY3D/Objects/SoA/BodySoA.h"
#include "PS_AGONY3D/Constraints/Solvers/JointMath.h"

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	struct PrismaticJointConstraintData
	{
		DenseIndex bodyIndexA;
		DenseIndex bodyIndexB;
		JointMath::BodyPairMass mass;
		// World space. The axis rotates with body A; translation is locked perpendicular to it.
		Vec3 axis;
		Vec3 tangent1;
		Vec3 tangent2;
		// Angular Jacobians of the two perpendicular translation rows.
		Vec3 armA1, armA2;
		Vec3 armB1, armB2;

		// Soft 5-DOF block (2 translation + 3 rotation), solved through its Schur complement.
		Vec3 coupling1, coupling2;   // Rows of the translation-rotation block.
		SymmetricMat3 invAngular;    // Inverse of the rotation block.
		Real invS11, invS12, invS22; // Inverse Schur complement of the translation block.
		Real bias1, bias2;
		Vec3 angularBias;
		Real softness; // gamma.
		Real accumulatedImpulse1, accumulatedImpulse2;
		Vec3 accumulatedAngularImpulse;

		// Axis limit (hard, one-sided).
		Vec3 limitArmA, limitArmB;
		Real axisInvEffectiveMass; // 0 if the limit is inactive this step.
		Real axisBias;
		Real limitDirection;       // +1 lower limit active, -1 upper limit active, 0 inactive.
		Real accumulatedAxisImpulse;
	};

	// Prismatic (slider / piston) joint: translation locked to an axis of body A and rotation locked, solved as one
	// soft block, plus an optional hard travel limit along the axis.
	// Needs up to date world inertia of the constrained bodies.
	class PrismaticJointSolver final : public PairConstraintSolverBase<PrismaticJointSolver, BodySoA, PrismaticJointSoAViewer, PrismaticJointConstraintData>
	{
		using Base = PairConstraintSolverBase<PrismaticJointSolver, BodySoA, PrismaticJointSoAViewer, PrismaticJointConstraintData>;
	public:
		PrismaticJointSolver() : Base(ConstraintSolverTuning{ 7'000, 3 }) {}

		void computeConstraintData(Real deltaTime, std::span<const size_t> jointIndices, size_t outOffset);

		void solveVelocityConstraints(SolvingPlan::Pass pass);
	};
}
