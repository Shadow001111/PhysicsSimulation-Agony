#include "PrismaticJointSolver.h"

#include "Common/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

#include <cmath>

namespace PS_AGONY3D
{
	void PrismaticJointSolver::computeConstraintData(Real deltaTime, std::span<const size_t> jointIndices, size_t outOffset)
	{
		TRACY_SCOPE_NC("Compute prismatic joint constraint data", Profiling::Color::Chocolate);

		const Vec3* ECSTASY_RESTRICT comPtr = bodies->com.data();
		const Quat* ECSTASY_RESTRICT rotationPtr = bodies->rotation.data();
		const Real* ECSTASY_RESTRICT invMassPtr = bodies->invMass.data();
		const SymmetricMat3* ECSTASY_RESTRICT invInertiaPtr = bodies->getInvInertiaWorldPtr().get();

		const size_t* ECSTASY_RESTRICT jointIndicesPtr = jointIndices.data();
		PrismaticJointConstraintData* ECSTASY_RESTRICT constraintDataPtr = constraintScratch.data() + outOffset;

		const size_t jointCount = jointIndices.size();

		const Real invDeltaTime = deltaTime > Real(1e-12) ? Real(1) / deltaTime : Real(0);

		constexpr Real LIMIT_SLOP = Real(0.005);
		constexpr Real LIMIT_BAUMGARTE = Real(0.2);

		for (size_t slot = 0; slot < jointCount; slot++)
		{
			const size_t jointIndex = jointIndicesPtr[slot];
			PrismaticJointConstraintData& constraintData = constraintDataPtr[slot];

			const DensePair pair = viewer.bodyIndexPair[jointIndex];
			const DenseIndex bodyIndexA = pair.a;
			const DenseIndex bodyIndexB = pair.b;

			constraintData.bodyIndexA = bodyIndexA;
			constraintData.bodyIndexB = bodyIndexB;
			constraintData.mass = { invMassPtr[bodyIndexA], invMassPtr[bodyIndexB], invInertiaPtr[bodyIndexA], invInertiaPtr[bodyIndexB] };
			constraintData.limitDirection = Real(0);
			constraintData.axisInvEffectiveMass = Real(0);
			constraintData.accumulatedAxisImpulse = Real(0);

			const JointMath::BodyPairMass& mass = constraintData.mass;

			const Quat rotationA = rotationPtr[bodyIndexA];
			const Quat rotationB = rotationPtr[bodyIndexB];

			const Vec3 anchorA = rotationA * viewer.localAnchorA[jointIndex];
			const Vec3 anchorB = rotationB * viewer.localAnchorB[jointIndex];
			const Vec3 anchorDelta = (comPtr[bodyIndexB] + anchorB) - (comPtr[bodyIndexA] + anchorA);

			// Axis lives on body A and rotates with it.
			const Vec3 axis = rotationA * viewer.localAxisA[jointIndex];
			Vec3 tangent1, tangent2;
			JointMath::buildPerpendicularBasis(axis, tangent1, tangent2);

			constraintData.axis = axis;
			constraintData.tangent1 = tangent1;
			constraintData.tangent2 = tangent2;

			const Vec3 leverA = anchorDelta + anchorA;
			const Vec3 armA1 = glm::cross(leverA, tangent1);
			const Vec3 armA2 = glm::cross(leverA, tangent2);
			const Vec3 armB1 = glm::cross(anchorB, tangent1);
			const Vec3 armB2 = glm::cross(anchorB, tangent2);

			constraintData.armA1 = armA1;
			constraintData.armA2 = armA2;
			constraintData.armB1 = armB1;
			constraintData.armB2 = armB2;

			// Translation + rotation block (soft).
			{
				const JointMath::SoftParameters soft = JointMath::computeSoftParameters(deltaTime, viewer.stiffness[jointIndex], viewer.damping[jointIndex]);

				SymmetricMat3 angular = mass.invInertiaA;
				angular += mass.invInertiaB;
				angular.xx += soft.gamma;
				angular.yy += soft.gamma;
				angular.zz += soft.gamma;
				const SymmetricMat3 invAngular = inverseOrZero(angular);

				const Vec3 responseA1 = mass.invInertiaA * armA1;
				const Vec3 responseA2 = mass.invInertiaA * armA2;
				const Vec3 responseB1 = mass.invInertiaB * armB1;
				const Vec3 responseB2 = mass.invInertiaB * armB2;

				const Vec3 coupling1 = responseA1 + responseB1;
				const Vec3 coupling2 = responseA2 + responseB2;
				const Vec3 reduced1 = invAngular * coupling1;
				const Vec3 reduced2 = invAngular * coupling2;

				const Real diagonal = mass.invMassA + mass.invMassB + soft.gamma;
				const Real s11 = diagonal + glm::dot(armA1, responseA1) + glm::dot(armB1, responseB1) - glm::dot(coupling1, reduced1);
				const Real s22 = diagonal + glm::dot(armA2, responseA2) + glm::dot(armB2, responseB2) - glm::dot(coupling2, reduced2);
				const Real s12 = glm::dot(armA1, responseA2) + glm::dot(armB1, responseB2) - glm::dot(coupling1, reduced2);

				const Real determinant = s11 * s22 - s12 * s12;
				if (determinant > Real(1e-12)) [[likely]]
				{
					const Real invDeterminant = Real(1) / determinant;
					constraintData.invS11 = s22 * invDeterminant;
					constraintData.invS22 = s11 * invDeterminant;
					constraintData.invS12 = -s12 * invDeterminant;
				}
				else
				{
					constraintData.invS11 = constraintData.invS12 = constraintData.invS22 = Real(0);
				}

				constraintData.coupling1 = coupling1;
				constraintData.coupling2 = coupling2;
				constraintData.invAngular = invAngular;

				// World rotation from the locked orientation to the current one.
				Quat rotationError = rotationB * glm::conjugate(rotationA * viewer.referenceRotation[jointIndex]);
				const Real shortest = rotationError.w < Real(0) ? Real(-1) : Real(1);
				const Vec3 angleError = Vec3(rotationError.x, rotationError.y, rotationError.z) * (Real(2) * shortest);

				constraintData.bias1 = soft.beta * glm::dot(tangent1, anchorDelta);
				constraintData.bias2 = soft.beta * glm::dot(tangent2, anchorDelta);
				constraintData.angularBias = soft.beta * angleError;
				constraintData.softness = soft.gamma;
				constraintData.accumulatedImpulse1 = constraintData.accumulatedImpulse2 = Real(0);
				constraintData.accumulatedAngularImpulse = Vec3(0);
			}

			// Axis limit (hard, one-sided stop).
			if (viewer.enableLimit[jointIndex])
			{
				const Real translation = glm::dot(axis, anchorDelta);
				const Real lower = viewer.lowerLimit[jointIndex];
				const Real upper = viewer.upperLimit[jointIndex];

				Real direction = 0;
				Real limitError = 0;
				if (translation <= lower + LIMIT_SLOP)
				{
					direction = Real(1);
					limitError = translation - lower;
				}
				else if (translation >= upper - LIMIT_SLOP)
				{
					direction = Real(-1);
					limitError = translation - upper;
				}

				if (direction != Real(0))
				{
					const Vec3 limitArmA = glm::cross(leverA, axis);
					const Vec3 limitArmB = glm::cross(anchorB, axis);

					const Real effectiveMass =
						mass.invMassA + mass.invMassB +
						glm::dot(limitArmA, mass.invInertiaA * limitArmA) +
						glm::dot(limitArmB, mass.invInertiaB * limitArmB);
					if (effectiveMass > Real(1e-12)) [[likely]]
					{
						constraintData.limitArmA = limitArmA;
						constraintData.limitArmB = limitArmB;
						constraintData.axisInvEffectiveMass = Real(1) / effectiveMass;
						constraintData.limitDirection = direction;
						constraintData.axisBias = LIMIT_BAUMGARTE * invDeltaTime * limitError;
					}
				}
			}
		}
	}

	void PrismaticJointSolver::solveVelocityConstraints(SolvingPlan::Pass pass)
	{
		TRACY_SCOPE_NC("Solve prismatic joint velocity constraints", Profiling::Color::Violet);

		Vec3* ECSTASY_RESTRICT velocityPtr = bodies->velocity.data();
		Vec3* ECSTASY_RESTRICT angularVelocityPtr = bodies->angularVelocity.data();
		PrismaticJointConstraintData* ECSTASY_RESTRICT constraintDataPtr = constraintScratch.data() + pass.begin;

		for (size_t slot = 0; slot < pass.size; slot++)
		{
			PrismaticJointConstraintData& constraintData = constraintDataPtr[slot];

			JointMath::BodyPairVelocity velocity = JointMath::loadVelocity(velocityPtr, angularVelocityPtr, constraintData.bodyIndexA, constraintData.bodyIndexB);

			// Translation + rotation block.
			{
				const Vec3 linearVelocity = velocity.linearB - velocity.linearA;

				const Real rhs1 =
					glm::dot(constraintData.tangent1, linearVelocity) +
					glm::dot(constraintData.armB1, velocity.angularB) - glm::dot(constraintData.armA1, velocity.angularA) +
					constraintData.bias1 + constraintData.softness * constraintData.accumulatedImpulse1;
				const Real rhs2 =
					glm::dot(constraintData.tangent2, linearVelocity) +
					glm::dot(constraintData.armB2, velocity.angularB) - glm::dot(constraintData.armA2, velocity.angularA) +
					constraintData.bias2 + constraintData.softness * constraintData.accumulatedImpulse2;
				const Vec3 angularRhs = velocity.angularB - velocity.angularA + constraintData.angularBias + constraintData.softness * constraintData.accumulatedAngularImpulse;

				const Vec3 reducedRhs = constraintData.invAngular * angularRhs;
				const Real schurRhs1 = rhs1 - glm::dot(constraintData.coupling1, reducedRhs);
				const Real schurRhs2 = rhs2 - glm::dot(constraintData.coupling2, reducedRhs);

				const Real lambda1 = -(constraintData.invS11 * schurRhs1 + constraintData.invS12 * schurRhs2);
				const Real lambda2 = -(constraintData.invS12 * schurRhs1 + constraintData.invS22 * schurRhs2);
				const Vec3 angularLambda = -(constraintData.invAngular *
					(angularRhs + constraintData.coupling1 * lambda1 + constraintData.coupling2 * lambda2));
				constraintData.accumulatedImpulse1 += lambda1;
				constraintData.accumulatedImpulse2 += lambda2;
				constraintData.accumulatedAngularImpulse += angularLambda;

				JointMath::applyImpulse(
					constraintData.mass, velocity,
					constraintData.tangent1 * lambda1 + constraintData.tangent2 * lambda2,
					constraintData.armA1 * lambda1 + constraintData.armA2 * lambda2 + angularLambda,
					constraintData.armB1 * lambda1 + constraintData.armB2 * lambda2 + angularLambda);
			}

			// Axis limit. Impulse is accumulated and clamped across iterations so the stop can only push.
			if (constraintData.limitDirection != Real(0))
			{
				const Real velocityError =
					glm::dot(constraintData.axis, velocity.linearB - velocity.linearA) +
					glm::dot(constraintData.limitArmB, velocity.angularB) - glm::dot(constraintData.limitArmA, velocity.angularA);

				const Real rawImpulse = -(velocityError + constraintData.axisBias) * constraintData.axisInvEffectiveMass;

				const Real oldImpulse = constraintData.accumulatedAxisImpulse;
				const Real newImpulse = constraintData.limitDirection > Real(0)
					? std::fmax(oldImpulse + rawImpulse, Real(0))
					: std::fmin(oldImpulse + rawImpulse, Real(0));

				const Real appliedImpulse = newImpulse - oldImpulse;
				constraintData.accumulatedAxisImpulse = newImpulse;

				JointMath::applyImpulse(
					constraintData.mass, velocity,
					constraintData.axis * appliedImpulse,
					constraintData.limitArmA * appliedImpulse,
					constraintData.limitArmB * appliedImpulse);
			}

			JointMath::storeVelocity(velocityPtr, angularVelocityPtr, constraintData.bodyIndexA, constraintData.bodyIndexB, constraintData.mass, velocity);
		}
	}
}
