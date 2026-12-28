#include "SphericalJointSolver.h"

#include "Common/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

namespace PS_AGONY3D
{
	void SphericalJointSolver::computeConstraintData(Real deltaTime, std::span<const size_t> jointIndices, size_t outOffset)
	{
		TRACY_SCOPE_NC("Compute spherical joint constraint data", Profiling::Color::Chocolate);

		const Vec3* ECSTASY_RESTRICT comPtr = bodies->com.data();
		const Quat* ECSTASY_RESTRICT rotationPtr = bodies->rotation.data();
		const Real* ECSTASY_RESTRICT invMassPtr = bodies->invMass.data();
		const SymmetricMat3* ECSTASY_RESTRICT invInertiaPtr = bodies->getInvInertiaWorldPtr().get();

		const size_t* ECSTASY_RESTRICT jointIndicesPtr = jointIndices.data();
		SphericalJointConstraintData* ECSTASY_RESTRICT constraintDataPtr = constraintScratch.data() + outOffset;

		const size_t jointCount = jointIndices.size();
		for (size_t slot = 0; slot < jointCount; slot++)
		{
			const size_t jointIndex = jointIndicesPtr[slot];
			SphericalJointConstraintData& constraintData = constraintDataPtr[slot];

			const DensePair pair = viewer.bodyIndexPair[jointIndex];
			const DenseIndex bodyIndexA = pair.a;
			const DenseIndex bodyIndexB = pair.b;

			constraintData.bodyIndexA = bodyIndexA;
			constraintData.bodyIndexB = bodyIndexB;
			constraintData.mass = { invMassPtr[bodyIndexA], invMassPtr[bodyIndexB], invInertiaPtr[bodyIndexA], invInertiaPtr[bodyIndexB] };

			const Vec3 anchorA = rotationPtr[bodyIndexA] * viewer.localAnchorA[jointIndex];
			const Vec3 anchorB = rotationPtr[bodyIndexB] * viewer.localAnchorB[jointIndex];
			const Vec3 positionError = (comPtr[bodyIndexB] + anchorB) - (comPtr[bodyIndexA] + anchorA);

			const JointMath::SoftParameters soft = JointMath::computeSoftParameters(deltaTime, viewer.stiffness[jointIndex], viewer.damping[jointIndex]);
			JointMath::preparePointBlock(constraintData.point, constraintData.mass, anchorA, anchorB, positionError, soft);
		}
	}

	void SphericalJointSolver::solveVelocityConstraints(SolvingPlan::Pass pass)
	{
		TRACY_SCOPE_NC("Solve spherical joint velocity constraints", Profiling::Color::Violet);

		Vec3* ECSTASY_RESTRICT velocityPtr = bodies->velocity.data();
		Vec3* ECSTASY_RESTRICT angularVelocityPtr = bodies->angularVelocity.data();
		SphericalJointConstraintData* ECSTASY_RESTRICT constraintDataPtr = constraintScratch.data() + pass.begin;

		for (size_t slot = 0; slot < pass.size; slot++)
		{
			const SphericalJointConstraintData& constraintData = constraintDataPtr[slot];

			JointMath::BodyPairVelocity velocity = JointMath::loadVelocity(velocityPtr, angularVelocityPtr, constraintData.bodyIndexA, constraintData.bodyIndexB);
			JointMath::solvePointBlock(constraintData.point, constraintData.mass, velocity);
			JointMath::storeVelocity(velocityPtr, angularVelocityPtr, constraintData.bodyIndexA, constraintData.bodyIndexB, constraintData.mass, velocity);
		}
	}
}
