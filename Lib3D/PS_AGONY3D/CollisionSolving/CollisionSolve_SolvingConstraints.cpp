#include "CollisionSolver.h"

#include "Common/Profiling/Profiler.h"

#include "Ecstasy/Core/Portability.h"

#include <cmath>

namespace PS_AGONY3D
{
	__forceinline void CollisionSolver::applyImpulse(
		const VelocityConstraintData::ContactData& contactData,
		const VelocityHotData& collisionData,
		BodyVelocities& velocities,
		const Vec3& impulse
	)
	{
		velocities.linearA -= impulse * collisionData.invMassA;
		velocities.angularA -= collisionData.invInertiaA * glm::cross(contactData.rA, impulse);
		velocities.linearB += impulse * collisionData.invMassB;
		velocities.angularB += collisionData.invInertiaB * glm::cross(contactData.rB, impulse);
	}

	__forceinline void CollisionSolver::solveNormal(
		const VelocityConstraintData::ContactData& contactData,
		const VelocityHotData& collisionData,
		PersistentImpulsesAoS& impulses,
		BodyVelocities& velocities
	)
	{
		const Vec3 relativeVelocity = velocities.linearB + glm::cross(velocities.angularB, contactData.rB)
			- velocities.linearA - glm::cross(velocities.angularA, contactData.rA);
		const Real velocityAlongNormal = glm::dot(relativeVelocity, collisionData.normal);

		const Real normalImpulse = (contactData.velocityBias - velocityAlongNormal) * contactData.normalMass;

		Real& accumulatedNormal = impulses.normalImpulseAccumulator;
		const Real previousNormalImpulse = accumulatedNormal;
		accumulatedNormal = std::fmax(Real(0), previousNormalImpulse + normalImpulse);

		applyImpulse(contactData, collisionData, velocities, collisionData.normal * (accumulatedNormal - previousNormalImpulse));
	}

	__forceinline void CollisionSolver::solveFriction(
		const VelocityConstraintData::ContactData& contactData,
		const VelocityHotData& collisionData,
		PersistentImpulsesAoS& impulses,
		BodyVelocities& velocities,
		const FrictionData& frictionData
	)
	{
		const Vec3 relativeVelocity = velocities.linearB + glm::cross(velocities.angularB, contactData.rB)
			- velocities.linearA - glm::cross(velocities.angularA, contactData.rA);

		Vec3& accumulatedTangent = impulses.tangentImpulseAccumulator;
		const Vec3 previousTangent = accumulatedTangent;

		Real tangentImpulse1 = glm::dot(previousTangent, collisionData.tangent1) - glm::dot(relativeVelocity, collisionData.tangent1) * contactData.tangentMass1;
		Real tangentImpulse2 = glm::dot(previousTangent, collisionData.tangent2) - glm::dot(relativeVelocity, collisionData.tangent2) * contactData.tangentMass2;

		// Friction cone.
		const Real normalImpulse = impulses.normalImpulseAccumulator;
		const Real maxStatic = normalImpulse * frictionData.staticFriction;
		const Real squaredLength = tangentImpulse1 * tangentImpulse1 + tangentImpulse2 * tangentImpulse2;
		if (squaredLength > maxStatic * maxStatic)
		{
			const Real scale = std::fmin(Real(1), normalImpulse * frictionData.dynamicFriction / std::sqrt(squaredLength));
			tangentImpulse1 *= scale;
			tangentImpulse2 *= scale;
		}

		accumulatedTangent = collisionData.tangent1 * tangentImpulse1 + collisionData.tangent2 * tangentImpulse2;

		applyImpulse(contactData, collisionData, velocities, accumulatedTangent - previousTangent);
	}

	void CollisionSolver::solveVelocityConstraints(SolvingPlan::Pass pass)
	{
		PROFILE_SCOPE_NC("Solve collision velocity constraints", Profiling::Color::Violet);

		VelocityHotData* ECSTASY_RESTRICT collisionDataPtr = velocityHotContainer.data();
		const VelocityConstraintData* ECSTASY_RESTRICT constraintDataPtr = velocityConstraintContainer.data();
		const auto* ECSTASY_RESTRICT frictionDataSpanPtr = frictionDataContainer.data();

		Vec3* ECSTASY_RESTRICT velocityPtr = bodies->velocity.data();
		Vec3* ECSTASY_RESTRICT angularVelocityPtr = bodies->angularVelocity.data();

		for (size_t constraintIndex = pass.begin; constraintIndex < pass.begin + pass.size; constraintIndex++)
		{
			VelocityHotData& collisionData = collisionDataPtr[constraintIndex];
			const VelocityConstraintData& velocityConstraintData = constraintDataPtr[constraintIndex];
			const auto& frictionData = frictionDataSpanPtr[constraintIndex];

			const DenseIndex bodyIndexA = collisionData.bodyA;
			const DenseIndex bodyIndexB = collisionData.bodyB;

			BodyVelocities velocities;
			velocities.linearA = velocityPtr[bodyIndexA];
			velocities.linearB = velocityPtr[bodyIndexB];
			velocities.angularA = angularVelocityPtr[bodyIndexA];
			velocities.angularB = angularVelocityPtr[bodyIndexB];

			const uint32_t contactCount = collisionData.contactCount;
			const auto& points = velocityConstraintData.points;
			auto& impulses = collisionData.impulses;

			if (contactCount == 1)
			{
				solveNormal(points[0], collisionData, impulses[0], velocities);
				solveFriction(points[0], collisionData, impulses[0], velocities, frictionData);
			}
			else
			{
				for (uint32_t i = 0; i < contactCount; i++)
				{
					solveNormal(points[i], collisionData, impulses[i], velocities);
				}
				for (uint32_t i = 0; i < contactCount; i++)
				{
					solveFriction(points[i], collisionData, impulses[i], velocities, frictionData);
				}
			}

			// Store results.
			if (collisionData.invMassA > 0) [[likely]]
			{
				velocityPtr[bodyIndexA] = velocities.linearA;
				angularVelocityPtr[bodyIndexA] = velocities.angularA;
			}
			if (collisionData.invMassB > 0) [[likely]]
			{
				velocityPtr[bodyIndexB] = velocities.linearB;
				angularVelocityPtr[bodyIndexB] = velocities.angularB;
			}
		}
	}
}