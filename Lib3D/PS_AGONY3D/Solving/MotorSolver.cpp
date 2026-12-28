#include "MotorSolver.h"

#include "Common/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

#include <algorithm>

namespace PS_AGONY3D
{
	void MotorSolver::computeConstraintData(Real deltaTime, std::span<const size_t> jointIndices, size_t outOffset)
	{
		TRACY_SCOPE_NC("Compute motor constraint data", Profiling::Color::Chocolate);

		const Quat* ECSTASY_RESTRICT rotationPtr = bodies->rotation.data();
		const Real* ECSTASY_RESTRICT invMassPtr = bodies->invMass.data();
		const SymmetricMat3* ECSTASY_RESTRICT invInertiaPtr = bodies->getInvInertiaWorldPtr().get();

		const size_t* ECSTASY_RESTRICT jointIndicesPtr = jointIndices.data();
		MotorConstraintData* ECSTASY_RESTRICT constraintDataPtr = constraintScratch.data() + outOffset;

		const size_t jointCount = jointIndices.size();
		Real* ECSTASY_RESTRICT accumulatedImpulsePtr = viewer.accumulatedImpulse;

		for (size_t slot = 0; slot < jointCount; slot++)
		{
			const size_t jointIndex = jointIndicesPtr[slot];
			MotorConstraintData& constraintData = constraintDataPtr[slot];

			const DensePair pair = viewer.bodyIndexPair[jointIndex];
			const DenseIndex bodyIndexA = pair.a;
			const DenseIndex bodyIndexB = pair.b;

			constraintData.bodyIndexA = bodyIndexA;
			constraintData.bodyIndexB = bodyIndexB;
			constraintData.mass = { invMassPtr[bodyIndexA], invMassPtr[bodyIndexB], invInertiaPtr[bodyIndexA], invInertiaPtr[bodyIndexB] };

			const Vec3 axis = rotationPtr[bodyIndexA] * viewer.localAxisA[jointIndex];
			const Real inverseEffectiveMass =
				glm::dot(axis, constraintData.mass.invInertiaA * axis) +
				glm::dot(axis, constraintData.mass.invInertiaB * axis);

			constraintData.soaIndex = jointIndex;
			constraintData.axis = axis;

			if (inverseEffectiveMass <= Real(0)) [[unlikely]]
			{
				constraintData.effectiveMass = Real(0);
				accumulatedImpulsePtr[jointIndex] = Real(0);
				continue;
			}

			const Real maxImpulse = viewer.maxTorque[jointIndex] * deltaTime;

			// Clamp to the (possibly changed) limit.
			const Real accumulatedImpulse = std::clamp(accumulatedImpulsePtr[jointIndex], -maxImpulse, maxImpulse);

			constraintData.effectiveMass = Real(1) / inverseEffectiveMass;
			constraintData.targetSpeed = viewer.targetSpeed[jointIndex];
			constraintData.maxImpulse = maxImpulse;
			constraintData.accumulatedImpulse = accumulatedImpulse;
			constraintData.needsWarmStart = true;
			accumulatedImpulsePtr[jointIndex] = accumulatedImpulse;
		}
	}

	void MotorSolver::solveVelocityConstraints(SolvingPlan::Pass pass)
	{
		TRACY_SCOPE_NC("Solve motor velocity constraints", Profiling::Color::Violet);

		Vec3* ECSTASY_RESTRICT velocityPtr = bodies->velocity.data();
		Vec3* ECSTASY_RESTRICT angularVelocityPtr = bodies->angularVelocity.data();
		MotorConstraintData* ECSTASY_RESTRICT constraintDataPtr = constraintScratch.data() + pass.begin;
		Real* ECSTASY_RESTRICT accumulatedImpulsePtr = viewer.accumulatedImpulse;

		for (size_t slot = 0; slot < pass.size; slot++)
		{
			MotorConstraintData& constraintData = constraintDataPtr[slot];
			if (constraintData.effectiveMass == Real(0))
			{
				continue;
			}

			JointMath::BodyPairVelocity velocity = JointMath::loadVelocity(velocityPtr, angularVelocityPtr, constraintData.bodyIndexA, constraintData.bodyIndexB);

			const auto applyAxisImpulse = [&](Real impulse)
				{
					const Vec3 angularImpulse = constraintData.axis * impulse;
					JointMath::applyImpulse(constraintData.mass, velocity, Vec3(0), angularImpulse, angularImpulse);
				};

			if (constraintData.needsWarmStart)
			{
				applyAxisImpulse(constraintData.accumulatedImpulse);
				constraintData.needsWarmStart = false;
			}

			const Real speed = glm::dot(constraintData.axis, velocity.angularB - velocity.angularA);
			const Real lambda = (constraintData.targetSpeed - speed) * constraintData.effectiveMass;

			// Clamp the accumulated impulse, apply only the delta.
			const Real oldImpulse = constraintData.accumulatedImpulse;
			const Real newImpulse = std::clamp(oldImpulse + lambda, -constraintData.maxImpulse, constraintData.maxImpulse);
			constraintData.accumulatedImpulse = newImpulse;
			accumulatedImpulsePtr[constraintData.soaIndex] = newImpulse;

			applyAxisImpulse(newImpulse - oldImpulse);

			JointMath::storeVelocity(velocityPtr, angularVelocityPtr, constraintData.bodyIndexA, constraintData.bodyIndexB, constraintData.mass, velocity);
		}
	}
}
