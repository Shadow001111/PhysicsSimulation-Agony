#include "SpringSolver.h"

#include "Common/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

namespace PS_AGONY3D
{
	void SpringSolver::computeConstraintData(Real deltaTime, std::span<const size_t> springIndices, size_t outOffset)
	{
		TRACY_SCOPE_NC("Compute spring constraint data", Profiling::Color::Chocolate);

		const Vec3* ECSTASY_RESTRICT comPtr = bodies->com.data();
		const Quat* ECSTASY_RESTRICT rotationPtr = bodies->rotation.data();
		const Real* ECSTASY_RESTRICT invMassPtr = bodies->invMass.data();
		const SymmetricMat3* ECSTASY_RESTRICT invInertiaPtr = bodies->getInvInertiaWorldPtr().get();

		const size_t* ECSTASY_RESTRICT springIndicesPtr = springIndices.data();
		SpringConstraintData* ECSTASY_RESTRICT constraintDataPtr = constraintScratch.data() + outOffset;

		const size_t springCount = springIndices.size();
		for (size_t slot = 0; slot < springCount; slot++)
		{
			const size_t springIndex = springIndicesPtr[slot];
			SpringConstraintData& constraintData = constraintDataPtr[slot];

			const DensePair pair = viewer.bodyIndexPair[springIndex];
			const DenseIndex bodyIndexA = pair.a;
			const DenseIndex bodyIndexB = pair.b;

			constraintData.bodyIndexA = bodyIndexA;
			constraintData.bodyIndexB = bodyIndexB;
			constraintData.invEffectiveMass = Real(0);

			const Vec3 anchorA = rotationPtr[bodyIndexA] * viewer.localAnchorA[springIndex];
			const Vec3 anchorB = rotationPtr[bodyIndexB] * viewer.localAnchorB[springIndex];

			const Vec3 delta = (comPtr[bodyIndexB] + anchorB) - (comPtr[bodyIndexA] + anchorA);
			const Real lengthSquared = glm::dot(delta, delta);
			if (lengthSquared < Real(1e-12)) [[unlikely]]
			{
				continue;
			}

			// Without stiffness and damping the spring applies no force.
			const Real stiffness = viewer.stiffness[springIndex];
			const Real damping = viewer.damping[springIndex];
			const Real softnessDivisor = deltaTime * (damping + deltaTime * stiffness);
			if (softnessDivisor < Real(1e-12)) [[unlikely]]
			{
				continue;
			}

			const Real length = glm::sqrt(lengthSquared);
			const Vec3 direction = delta / length;

			const Vec3 angularAxisA = glm::cross(anchorA, direction);
			const Vec3 angularAxisB = glm::cross(anchorB, direction);
			const Vec3 angularResponseA = invInertiaPtr[bodyIndexA] * angularAxisA;
			const Vec3 angularResponseB = invInertiaPtr[bodyIndexB] * angularAxisB;

			const Real effectiveMass =
				invMassPtr[bodyIndexA] + invMassPtr[bodyIndexB] +
				glm::dot(angularAxisA, angularResponseA) + glm::dot(angularAxisB, angularResponseB);
			if (effectiveMass <= Real(0)) [[unlikely]]
			{
				continue;
			}

			const Real softness = Real(1) / softnessDivisor;
			const Real errorRate = deltaTime * stiffness * softness;

			constraintData.direction = direction;
			constraintData.angularAxisA = angularAxisA;
			constraintData.angularAxisB = angularAxisB;
			constraintData.angularResponseA = angularResponseA;
			constraintData.angularResponseB = angularResponseB;
			constraintData.invEffectiveMass = Real(1) / (effectiveMass + softness);
			constraintData.bias = errorRate * (length - viewer.restLength[springIndex]);
			constraintData.softness = softness;
			constraintData.accumulatedImpulse = Real(0);
		}
	}

	void SpringSolver::solveVelocityConstraints(SolvingPlan::Pass pass)
	{
		TRACY_SCOPE_NC("Solve spring velocity constraints", Profiling::Color::Violet);

		Vec3* ECSTASY_RESTRICT velocityPtr = bodies->velocity.data();
		Vec3* ECSTASY_RESTRICT angularVelocityPtr = bodies->angularVelocity.data();
		const Real* ECSTASY_RESTRICT invMassPtr = bodies->invMass.data();
		SpringConstraintData* ECSTASY_RESTRICT constraintDataPtr = constraintScratch.data() + pass.begin;

		const size_t springCount = pass.size;
		for (size_t slot = 0; slot < springCount; slot++)
		{
			SpringConstraintData& constraintData = constraintDataPtr[slot];
			if (constraintData.invEffectiveMass == Real(0))
			{
				continue;
			}

			const DenseIndex bodyIndexA = constraintData.bodyIndexA;
			const DenseIndex bodyIndexB = constraintData.bodyIndexB;

			const Real invMassA = invMassPtr[bodyIndexA];
			const Real invMassB = invMassPtr[bodyIndexB];

			const Vec3 velocityA = velocityPtr[bodyIndexA];
			const Vec3 velocityB = velocityPtr[bodyIndexB];
			const Vec3 angularVelocityA = angularVelocityPtr[bodyIndexA];
			const Vec3 angularVelocityB = angularVelocityPtr[bodyIndexB];

			const Real velocityError =
				glm::dot(velocityB - velocityA, constraintData.direction) +
				glm::dot(angularVelocityB, constraintData.angularAxisB) -
				glm::dot(angularVelocityA, constraintData.angularAxisA);

			const Real impulse =
				(velocityError + constraintData.bias - constraintData.softness * constraintData.accumulatedImpulse) *
				constraintData.invEffectiveMass;
			constraintData.accumulatedImpulse += impulse;

			const Vec3 linearImpulse = constraintData.direction * impulse;

			// Static bodies are shared between workers, so they are never written.
			if (invMassA > Real(0)) [[likely]]
			{
				velocityPtr[bodyIndexA] = velocityA + linearImpulse * invMassA;
				angularVelocityPtr[bodyIndexA] = angularVelocityA + constraintData.angularResponseA * impulse;
			}
			if (invMassB > Real(0)) [[likely]]
			{
				velocityPtr[bodyIndexB] = velocityB - linearImpulse * invMassB;
				angularVelocityPtr[bodyIndexB] = angularVelocityB - constraintData.angularResponseB * impulse;
			}
		}
	}
}
