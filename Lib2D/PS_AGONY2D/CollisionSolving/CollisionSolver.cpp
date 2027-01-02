#include "CollisionSolver.h"

#include "Common/Profiling/Profiler.h"

#include "Ecstasy/Core/Portability.h"

#include <cmath>

namespace PS_AGONY2D
{
	void CollisionSolver::buildConstraints(
		std::span<CollisionData> source,
		size_t begin,
		size_t end,
		const size_t* order,
		CacheLineAlignedVector<CollisionEvent>& outEvents
	)
	{
		const Vec2* ECSTASY_RESTRICT velocityPtr = bodies->velocity.data();
		const Real* ECSTASY_RESTRICT angularVelocityPtr = bodies->angularVelocity.data();
		const Real* ECSTASY_RESTRICT invInertiaPtr = bodies->invInertia.data();
		const bool recordEvents = recordCollisionEvents;

		buildConstraintRange(source, begin, end, order, outEvents,
			[&](size_t constraintIndex, const CollisionData& data, VelocityHotData& velocityHot, const Vec2& comA, const Vec2& comB, Real elasticity)
			{
				const DenseIndex bodyA = velocityHot.bodyA;
				const DenseIndex bodyB = velocityHot.bodyB;

				const Real invMassA = velocityHot.invMassA;
				const Real invMassB = velocityHot.invMassB;
				const Real invInertiaA = invInertiaPtr[bodyA];
				const Real invInertiaB = invInertiaPtr[bodyB];

				velocityHot.impulses = data.persistentContactData;
				velocityHot.invInertiaA = invInertiaA;
				velocityHot.invInertiaB = invInertiaB;

				VelocityConstraintData& velocityConstraint = velocityConstraintContainer[constraintIndex];

				const Real effectiveMass = invMassA + invMassB;
				Real impactImpulse = Real(0);

				const Vec2 normal = data.normal;
				const Vec2 tangent{ -normal.y, normal.x };

				const Vec2 linearVelocityA = velocityPtr[bodyA];
				const Vec2 linearVelocityB = velocityPtr[bodyB];
				const Real angularVelocityA = angularVelocityPtr[bodyA];
				const Real angularVelocityB = angularVelocityPtr[bodyB];

				[[assume(data.contactCount == 1 || data.contactCount == 2)]];

				// Initialize in case 'data.contactCount' is 1.
				velocityConstraint.points[1] = {};
				for (uint32_t i = 0; i < data.contactCount; i++)
				{
					const Vec2 contactPoint = data.contactPoints[i];
					auto& point = velocityConstraint.points[i];

					const Vec2 anchorA = contactPoint - comA;
					const Vec2 anchorB = contactPoint - comB;
					const Vec2 anchorPerpA = { -anchorA.y, anchorA.x };
					const Vec2 anchorPerpB = { -anchorB.y, anchorB.x };

					point.rAn = glm::dot(anchorPerpA, normal);
					point.rBn = glm::dot(anchorPerpB, normal);
					point.rAt = glm::dot(anchorPerpA, tangent);
					point.rBt = glm::dot(anchorPerpB, tangent);

					const Real normalDenom = effectiveMass
						+ point.rAn * point.rAn * invInertiaA
						+ point.rBn * point.rBn * invInertiaB;
					point.normalMass = normalDenom > Real(0) ? Real(1) / normalDenom : Real(0);

					const Real tangentDenom = effectiveMass
						+ point.rAt * point.rAt * invInertiaA
						+ point.rBt * point.rBt * invInertiaB;
					point.tangentMass = tangentDenom > Real(0) ? Real(1) / tangentDenom : Real(0);

					const Real negVelocityAlongNormal = -(glm::dot(linearVelocityB - linearVelocityA, normal) +
						point.rBn * angularVelocityB - point.rAn * angularVelocityA);

					point.velocityBias = (negVelocityAlongNormal > Settings::RESTITUTION_VELOCITY_THRESHOLD) ? elasticity * negVelocityAlongNormal : Real(0);

					if (recordEvents)
						impactImpulse = std::fmax(impactImpulse, negVelocityAlongNormal * point.normalMass);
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
				data.persistentContactData = hot.impulses;
			}
		);
	}

	void CollisionSolver::applyWarmStarting(SolvingPlan::Pass pass)
	{
		PROFILE_SCOPE_NC("Apply warm starting (body collisions)", Profiling::Color::Violet);

		std::span<const VelocityHotData> collisionDataSpan(velocityHotContainer.data() + pass.begin, pass.size);
		std::span<const VelocityConstraintData> constraintDataSpan(velocityConstraintContainer.data() + pass.begin, pass.size);

		// Get pointers.
		Vec2* ECSTASY_RESTRICT velocityPtr = bodies->velocity.data();
		Real* ECSTASY_RESTRICT angularVelocityPtr = bodies->angularVelocity.data();

		// Main loop.
		const size_t collisionCount = collisionDataSpan.size();
		for (size_t c = 0; c < collisionCount; c++)
		{
			const VelocityHotData& collisionData = collisionDataSpan[c];
			const VelocityConstraintData& velocityConstraintData = constraintDataSpan[c];

			// Get body indices.
			const DenseIndex bodyIndexA = collisionData.bodyA;
			const DenseIndex bodyIndexB = collisionData.bodyB;

			Vec2 linearVelocityA = velocityPtr[bodyIndexA];
			Vec2 linearVelocityB = velocityPtr[bodyIndexB];
			Real angularVelocityA = angularVelocityPtr[bodyIndexA];
			Real angularVelocityB = angularVelocityPtr[bodyIndexB];

			const Vec2 normal = collisionData.normal;
			const uint32_t contactCount = collisionData.contactCount;

			const Vec2 tangent = { -normal.y, normal.x };

			const Real invMassA = collisionData.invMassA;
			const Real invMassB = collisionData.invMassB;
			const Real invInertiaA = collisionData.invInertiaA;
			const Real invInertiaB = collisionData.invInertiaB;

			std::array<Real, 2> normalImpulses{};
			std::array<Real, 2> tangentImpulses{};
			for (uint32_t i = 0; i < contactCount; i++)
			{
				normalImpulses[i] = collisionData.impulses[i].normalImpulseAccumulator;
				tangentImpulses[i] = collisionData.impulses[i].tangentImpulseAccumulator;
			}
			{ // Can apply sum of impulses, because they don't change outcome.
				const auto& point0 = velocityConstraintData.points[0];
				const auto& point1 = velocityConstraintData.points[1];

				const Real normalImpulse0 = normalImpulses[0], tangentImpulse0 = tangentImpulses[0];
				const Real normalImpulse1 = normalImpulses[1], tangentImpulse1 = tangentImpulses[1];

				const Vec2 impulseSum = (normalImpulse0 + normalImpulse1) * normal + (tangentImpulse0 + tangentImpulse1) * tangent;
				linearVelocityA -= impulseSum * invMassA;
				linearVelocityB += impulseSum * invMassB;
				angularVelocityA -= (normalImpulse0 * point0.rAn + tangentImpulse0 * point0.rAt + normalImpulse1 * point1.rAn + tangentImpulse1 * point1.rAt) * invInertiaA;
				angularVelocityB += (normalImpulse0 * point0.rBn + tangentImpulse0 * point0.rBt + normalImpulse1 * point1.rBn + tangentImpulse1 * point1.rBt) * invInertiaB;
			}

			// Store velocities.
			if (invMassA > Real(0)) [[likely]]
			{
				velocityPtr[bodyIndexA] = linearVelocityA;
				angularVelocityPtr[bodyIndexA] = angularVelocityA;
			}
			if (invMassB > Real(0)) [[likely]]
			{
				velocityPtr[bodyIndexB] = linearVelocityB;
				angularVelocityPtr[bodyIndexB] = angularVelocityB;
			}
		}
	}
}
