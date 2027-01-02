#include "CollisionSolver.h"

#include "Common/Profiling/Profiler.h"

#include "Ecstasy/Core/Portability.h"

#include <cmath>

namespace PS_AGONY3D
{
	namespace
	{
		// Orthonormal basis around a unit normal.
		__forceinline void computeTangents(const Vec3& normal, Vec3& tangent1, Vec3& tangent2)
		{
			const Real sign = std::copysign(Real(1), normal.z);
			const Real inverseSum = Real(-1) / (sign + normal.z);
			const Real crossTerm = normal.x * normal.y * inverseSum;
			tangent1 = Vec3(Real(1) + sign * normal.x * normal.x * inverseSum, sign * crossTerm, -sign * normal.x);
			tangent2 = Vec3(crossTerm, sign + normal.y * normal.y * inverseSum, -normal.y);
		}

		__forceinline Real computeEffectiveMass(
			Real invMassSum,
			const Vec3& rA,
			const Vec3& rB,
			const SymmetricMat3& invInertiaA,
			const SymmetricMat3& invInertiaB,
			const Vec3& axis
		)
		{
			const Vec3 angularA = glm::cross(rA, axis);
			const Vec3 angularB = glm::cross(rB, axis);
			const Real denom = invMassSum
				+ glm::dot(angularA, invInertiaA * angularA)
				+ glm::dot(angularB, invInertiaB * angularB);
			return denom > Real(0) ? Real(1) / denom : Real(0);
		}
	}

	void CollisionSolver::buildConstraints(
		std::span<CollisionData> source,
		size_t begin,
		size_t end,
		const size_t* order,
		CacheLineAlignedVector<CollisionEvent>& outEvents
	)
	{
		const Vec3* ECSTASY_RESTRICT velocityPtr = bodies->velocity.data();
		const Vec3* ECSTASY_RESTRICT angularVelocityPtr = bodies->angularVelocity.data();
		const SymmetricMat3* ECSTASY_RESTRICT invInertiaPtr = bodies->getInvInertiaWorldPtr().get();
		const bool recordEvents = recordCollisionEvents;

		buildConstraintRange(source, begin, end, order, outEvents,
			[&](size_t constraintIndex, const CollisionData& data, VelocityHotData& velocityHot, const Vec3& comA, const Vec3& comB, Real elasticity)
			{
				const DenseIndex bodyA = velocityHot.bodyA;
				const DenseIndex bodyB = velocityHot.bodyB;

				const Real invMassA = velocityHot.invMassA;
				const Real invMassB = velocityHot.invMassB;
				const SymmetricMat3& invInertiaA = invInertiaPtr[bodyA];
				const SymmetricMat3& invInertiaB = invInertiaPtr[bodyB];

				Vec3 tangent1, tangent2;
				computeTangents(data.normal, tangent1, tangent2);

				velocityHot.tangent1 = tangent1;
				velocityHot.tangent2 = tangent2;
				velocityHot.invInertiaA = invInertiaA;
				velocityHot.invInertiaB = invInertiaB;

				[[assume(data.contactCount >= 1 && data.contactCount <= 4)]];

				// Copy impulses.
				// +
				// The normal may have rotated since the last step. Keep friction impulses tangential.
				for (uint32_t i = 0; i < data.contactCount; i++)
				{
					auto& imp = velocityHot.impulses[i];
					const auto& pers = data.persistentContactData;
					imp.normalImpulseAccumulator  = pers.normalImpulseAccumulator[i];
					imp.tangentImpulseAccumulator = pers.tangentImpulseAccumulator[i];

					Vec3& tangentImpulse = imp.tangentImpulseAccumulator;
					tangentImpulse -= data.normal * glm::dot(tangentImpulse, data.normal);
				}

				VelocityConstraintData& velocityConstraint = velocityConstraintContainer[constraintIndex];

				const Real effectiveMass = invMassA + invMassB;
				Real impactImpulse = Real(0);

				const Vec3 normal = data.normal;

				const Vec3 linearVelocityA = velocityPtr[bodyA];
				const Vec3 linearVelocityB = velocityPtr[bodyB];
				const Vec3 angularVelocityA = angularVelocityPtr[bodyA];
				const Vec3 angularVelocityB = angularVelocityPtr[bodyB];

				for (uint32_t i = 0; i < data.contactCount; i++)
				{
					const Vec3 contactPoint = data.contactPoints[i];
					auto& point = velocityConstraint.points[i];

					point.rA = contactPoint - comA;
					point.rB = contactPoint - comB;

					point.normalMass = computeEffectiveMass(effectiveMass, point.rA, point.rB, invInertiaA, invInertiaB, normal);
					point.tangentMass1 = computeEffectiveMass(effectiveMass, point.rA, point.rB, invInertiaA, invInertiaB, tangent1);
					point.tangentMass2 = computeEffectiveMass(effectiveMass, point.rA, point.rB, invInertiaA, invInertiaB, tangent2);

					const Vec3 relativeVelocity = linearVelocityB + glm::cross(angularVelocityB, point.rB)
						- linearVelocityA - glm::cross(angularVelocityA, point.rA);
					const Real negVelocityAlongNormal = -glm::dot(relativeVelocity, normal);

					point.velocityBias = (negVelocityAlongNormal > Settings::RESTITUTION_VELOCITY_THRESHOLD) ? elasticity * negVelocityAlongNormal : Real(0);

					if (recordEvents)
					{
						impactImpulse = std::fmax(impactImpulse, negVelocityAlongNormal * point.normalMass);
					}
				}

				return impactImpulse;
			}
		);
	}

	void CollisionSolver::scatterImpulses(std::span<CollisionData> target, const size_t* order, SolvingPlan::Pass pass) const
	{
		scatterImpulseRange(target, order, pass,
			[](const VelocityHotData& hot, CollisionData& data)
			{
				auto& persistent = data.persistentContactData;
				for (uint32_t i = 0; i < hot.contactCount; i++)
				{
					persistent.normalImpulseAccumulator[i] = hot.impulses[i].normalImpulseAccumulator;
					persistent.tangentImpulseAccumulator[i] = hot.impulses[i].tangentImpulseAccumulator;
				}
			}
		);
	}

	void CollisionSolver::applyWarmStarting(SolvingPlan::Pass pass)
	{
		PROFILE_SCOPE_NC("Apply warm starting (body collisions)", Profiling::Color::Violet);

		std::span<const VelocityHotData> collisionDataSpan(velocityHotContainer.data() + pass.begin, pass.size);
		std::span<const VelocityConstraintData> constraintDataSpan(velocityConstraintContainer.data() + pass.begin, pass.size);

		// Get pointers.
		Vec3* ECSTASY_RESTRICT velocityPtr = bodies->velocity.data();
		Vec3* ECSTASY_RESTRICT angularVelocityPtr = bodies->angularVelocity.data();

		// Main loop.
		const size_t collisionCount = collisionDataSpan.size();
		for (size_t constraintIndex = 0; constraintIndex < collisionCount; constraintIndex++)
		{
			const VelocityHotData& collisionData = collisionDataSpan[constraintIndex];
			const VelocityConstraintData& velocityConstraintData = constraintDataSpan[constraintIndex];

			// Get body indices.
			const DenseIndex bodyIndexA = collisionData.bodyA;
			const DenseIndex bodyIndexB = collisionData.bodyB;

			const Vec3 normal = collisionData.normal;
			const uint32_t contactCount = collisionData.contactCount;

			// Can apply sum of impulses, because they don't change outcome.
			Vec3 impulseSum{ 0 };
			Vec3 torqueSumA{ 0 };
			Vec3 torqueSumB{ 0 };
			for (uint32_t i = 0; i < contactCount; i++)
			{
				const auto& point = velocityConstraintData.points[i];
				const Vec3 impulse = normal * collisionData.impulses[i].normalImpulseAccumulator
					+ collisionData.impulses[i].tangentImpulseAccumulator;

				impulseSum += impulse;
				torqueSumA += glm::cross(point.rA, impulse);
				torqueSumB += glm::cross(point.rB, impulse);
			}

			// Store velocities.
			const Real invMassA = collisionData.invMassA;
			const Real invMassB = collisionData.invMassB;
			if (invMassA > Real(0)) [[likely]]
			{
				velocityPtr[bodyIndexA] -= impulseSum * invMassA;
				angularVelocityPtr[bodyIndexA] -= collisionData.invInertiaA * torqueSumA;
			}
			if (invMassB > Real(0)) [[likely]]
			{
				velocityPtr[bodyIndexB] += impulseSum * invMassB;
				angularVelocityPtr[bodyIndexB] += collisionData.invInertiaB * torqueSumB;
			}
		}
	}
}
