#include "RevoluteJointSolver.h"

#include "Common/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

namespace PS_AGONY3D
{
	void RevoluteJointSolver::computeConstraintData(Real deltaTime, std::span<const size_t> jointIndices, size_t outOffset)
	{
		TRACY_SCOPE_NC("Compute revolute joint constraint data", Profiling::Color::Chocolate);

		const Vec3* ECSTASY_RESTRICT comPtr = bodies->com.data();
		const Quat* ECSTASY_RESTRICT rotationPtr = bodies->rotation.data();
		const Real* ECSTASY_RESTRICT invMassPtr = bodies->invMass.data();
		const SymmetricMat3* ECSTASY_RESTRICT invInertiaPtr = bodies->getInvInertiaWorldPtr().get();

		const size_t* ECSTASY_RESTRICT jointIndicesPtr = jointIndices.data();
		RevoluteJointConstraintData* ECSTASY_RESTRICT constraintDataPtr = constraintScratch.data() + outOffset;

		const size_t jointCount = jointIndices.size();
		for (size_t slot = 0; slot < jointCount; slot++)
		{
			const size_t jointIndex = jointIndicesPtr[slot];
			RevoluteJointConstraintData& constraintData = constraintDataPtr[slot];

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

			// Angular block: relative rotation perpendicular to the hinge axis is locked.
			const Vec3 axisA = rotationPtr[bodyIndexA] * viewer.localAxisA[jointIndex];
			const Vec3 axisB = rotationPtr[bodyIndexB] * viewer.localAxisB[jointIndex];

			Vec3 tangent1, tangent2;
			JointMath::buildPerpendicularBasis(axisA, tangent1, tangent2);
			constraintData.tangent1 = tangent1;
			constraintData.tangent2 = tangent2;

			// Rotation taking axisA onto axisB. Past 90 degrees the sine shrinks again, so the error is kept at full length.
			Vec3 angleError = glm::cross(axisA, axisB);
			if (glm::dot(axisA, axisB) < Real(0)) [[unlikely]]
			{
				const Real errorLength = glm::length(angleError);
				angleError = errorLength > Real(1e-6) ? angleError / errorLength : tangent1;
			}

			const Vec3 response1 = constraintData.mass.invInertiaA * tangent1 + constraintData.mass.invInertiaB * tangent1;
			const Vec3 response2 = constraintData.mass.invInertiaA * tangent2 + constraintData.mass.invInertiaB * tangent2;

			const Real k11 = glm::dot(tangent1, response1) + soft.gamma;
			const Real k22 = glm::dot(tangent2, response2) + soft.gamma;
			const Real k12 = glm::dot(tangent1, response2);

			const Real determinant = k11 * k22 - k12 * k12;
			if (determinant <= Real(1e-12)) [[unlikely]]
			{
				constraintData.invK11 = constraintData.invK12 = constraintData.invK22 = Real(0);
			}
			else
			{
				const Real invDeterminant = Real(1) / determinant;
				constraintData.invK11 = k22 * invDeterminant;
				constraintData.invK22 = k11 * invDeterminant;
				constraintData.invK12 = -k12 * invDeterminant;
			}
			constraintData.bias1 = soft.beta * glm::dot(tangent1, angleError);
			constraintData.bias2 = soft.beta * glm::dot(tangent2, angleError);
			constraintData.accumulatedImpulse1 = constraintData.accumulatedImpulse2 = Real(0);
		}
	}

	void RevoluteJointSolver::solveVelocityConstraints(SolvingPlan::Pass pass)
	{
		TRACY_SCOPE_NC("Solve revolute joint velocity constraints", Profiling::Color::Violet);

		Vec3* ECSTASY_RESTRICT velocityPtr = bodies->velocity.data();
		Vec3* ECSTASY_RESTRICT angularVelocityPtr = bodies->angularVelocity.data();
		RevoluteJointConstraintData* ECSTASY_RESTRICT constraintDataPtr = constraintScratch.data() + pass.begin;

		for (size_t slot = 0; slot < pass.size; slot++)
		{
			RevoluteJointConstraintData& constraintData = constraintDataPtr[slot];

			JointMath::BodyPairVelocity velocity = JointMath::loadVelocity(velocityPtr, angularVelocityPtr, constraintData.bodyIndexA, constraintData.bodyIndexB);

			// Angular block.
			{
				const Vec3 relativeVelocity = velocity.angularB - velocity.angularA;
				const Real rhs1 = glm::dot(constraintData.tangent1, relativeVelocity) + constraintData.bias1 + constraintData.point.softness * constraintData.accumulatedImpulse1;
				const Real rhs2 = glm::dot(constraintData.tangent2, relativeVelocity) + constraintData.bias2 + constraintData.point.softness * constraintData.accumulatedImpulse2;

				const Real lambda1 = -(constraintData.invK11 * rhs1 + constraintData.invK12 * rhs2);
				const Real lambda2 = -(constraintData.invK12 * rhs1 + constraintData.invK22 * rhs2);
				constraintData.accumulatedImpulse1 += lambda1;
				constraintData.accumulatedImpulse2 += lambda2;

				const Vec3 impulse = constraintData.tangent1 * lambda1 + constraintData.tangent2 * lambda2;
				JointMath::applyImpulse(constraintData.mass, velocity, Vec3(0), impulse, impulse);
			}

			JointMath::solvePointBlock(constraintData.point, constraintData.mass, velocity);

			JointMath::storeVelocity(velocityPtr, angularVelocityPtr, constraintData.bodyIndexA, constraintData.bodyIndexB, constraintData.mass, velocity);
		}
	}
}
