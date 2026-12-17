#include "CollisionSolver.h"

#include "PS_AGONY2D/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

#include <cmath>

namespace PS_AGONY2D
{
	__forceinline void CollisionSolver::solveNormalIterative1P(
		const VelocityConstraintData& velocityConstraintData,
		VelocityHotData& collisionData,
		BodyVelocities& velocities,
		const Vec2& normal,
		Real& outJn
	)
	{
		const Real invMassA = collisionData.invMassA;
		const Real invMassB = collisionData.invMassB;
		const Real invInertiaA = collisionData.invInertiaA;
		const Real invInertiaB = collisionData.invInertiaB;

		const auto& contactData = velocityConstraintData.points[0];

		const Real velocityAlongNormal = glm::dot(velocities.linearB - velocities.linearA, normal) +
			contactData.rBn * velocities.angularB - contactData.rAn * velocities.angularA;

		Real& accumulatedJn = collisionData.impulses[0].normalImpulseAccumulator;
		outJn = 0;

		if (!(velocityAlongNormal > 0 && accumulatedJn == 0))
		{
			const Real jn = (contactData.velocityBias - velocityAlongNormal) * contactData.normalMass;
			const Real oldJn = accumulatedJn;
			accumulatedJn = std::fmax(Real(0), oldJn + jn);
			const Real deltaJn = accumulatedJn - oldJn;

			outJn = accumulatedJn;

			const Vec2 impulse = deltaJn * normal;
			velocities.linearA -= impulse * invMassA;
			velocities.angularA -= deltaJn * contactData.rAn * invInertiaA;
			velocities.linearB += impulse * invMassB;
			velocities.angularB += deltaJn * contactData.rBn * invInertiaB;
		}
	}

	__forceinline void CollisionSolver::solveFrictionIterative1P(
		const VelocityConstraintData& velocityConstraintData,
		VelocityHotData& collisionData,
		BodyVelocities& velocities,
		const Vec2& tangent,
		Real staticFriction,
		Real dynamicFriction,
		Real jn
	)
	{
		const Real invMassA = collisionData.invMassA;
		const Real invMassB = collisionData.invMassB;
		const Real invInertiaA = collisionData.invInertiaA;
		const Real invInertiaB = collisionData.invInertiaB;

		const auto& contactData = velocityConstraintData.points[0];

		const Real currentSlipVel = glm::dot(velocities.linearB - velocities.linearA, tangent) +
			contactData.rBt * velocities.angularB - contactData.rAt * velocities.angularA;

		const Real jt = -currentSlipVel * contactData.tangentMass;

		Real& accumulatedJt = collisionData.impulses[0].tangentImpulseAccumulator;
		const Real oldJt = accumulatedJt;
		Real targetJt = oldJt + jt;

		const Real maxStatic = jn * staticFriction;
		const Real maxDynamic = jn * dynamicFriction;
		const Real dynamicJt = glm::clamp(targetJt, -maxDynamic, maxDynamic);
		accumulatedJt = std::fabs(targetJt) <= maxStatic ? targetJt : dynamicJt;

		const Real deltaJt = accumulatedJt - oldJt;
		const Vec2 impulse = deltaJt * tangent;

		velocities.linearA -= impulse * invMassA;
		velocities.linearB += impulse * invMassB;
		velocities.angularA -= deltaJt * contactData.rAt * invInertiaA;
		velocities.angularB += deltaJt * contactData.rBt * invInertiaB;
	}

	__forceinline void CollisionSolver::solveNormalIterative2P(
		const VelocityConstraintData& velocityConstraintData,
		VelocityHotData& collisionData,
		BodyVelocities& velocities,
		const Vec2& normal,
		std::array<Real, 2>& jnArray
	)
	{
		const Real invMassA = collisionData.invMassA;
		const Real invMassB = collisionData.invMassB;
		const Real invInertiaA = collisionData.invInertiaA;
		const Real invInertiaB = collisionData.invInertiaB;

		for (uint32_t i = 0; i < 2; i++)
		{
			const auto& contactData = velocityConstraintData.points[i];

			const Real velocityAlongNormal = glm::dot(velocities.linearB - velocities.linearA, normal) +
				contactData.rBn * velocities.angularB - contactData.rAn * velocities.angularA;

			const Real jn = (contactData.velocityBias - velocityAlongNormal) * contactData.normalMass;

			Real& accumulatedJn = collisionData.impulses[i].normalImpulseAccumulator;
			const Real oldJn = accumulatedJn;
			accumulatedJn = std::fmax(Real(0), oldJn + jn);
			const Real deltaJn = accumulatedJn - oldJn;

			jnArray[i] = accumulatedJn;

			const Vec2 impulse = deltaJn * normal;

			velocities.linearA -= impulse * invMassA;
			velocities.linearB += impulse * invMassB;
			velocities.angularA -= deltaJn * contactData.rAn * invInertiaA;
			velocities.angularB += deltaJn * contactData.rBn * invInertiaB;
		}
	}

	bool CollisionSolver::trySolveBlock2P(
		const VelocityConstraintData& velocityConstraintData,
		Real accumulatedImpulse0,
		Real accumulatedImpulse1,
		Real velocityAlongNormal0,
		Real velocityAlongNormal1,
		Real effectiveMass,
		Real invInertiaA,
		Real invInertiaB,
		Real& outX0,
		Real& outX1
	)
	{
		constexpr Real EPS = Real(1e-6);

		const auto& c0 = velocityConstraintData.points[0];
		const auto& c1 = velocityConstraintData.points[1];

		const Real K00 = effectiveMass + c0.rAn * c0.rAn * invInertiaA + c0.rBn * c0.rBn * invInertiaB;
		const Real K11 = effectiveMass + c1.rAn * c1.rAn * invInertiaA + c1.rBn * c1.rBn * invInertiaB;
		const Real K01 = effectiveMass + c0.rAn * c1.rAn * invInertiaA + c0.rBn * c1.rBn * invInertiaB;

		const Real bPrime0 = c0.velocityBias - velocityAlongNormal0 + K00 * accumulatedImpulse0 + K01 * accumulatedImpulse1;
		const Real bPrime1 = c1.velocityBias - velocityAlongNormal1 + K01 * accumulatedImpulse0 + K11 * accumulatedImpulse1;

		outX0 = 0;
		outX1 = 0;

		// Solves the 2x2 normal LCP:  x >= 0,  w = Kx - b' >= 0,  x.w = 0.
		// Returns true if one of the four complementarity cases gave a valid solution.
		// Returns false only for an ill-conditioned K or rounding at a case boundary.

		// Case 1: both points active. x = K^-1 * b'.
		const Real det = K00 * K11 - K01 * K01;
		const Real maxK = std::fmax(K00, K11);
		if (maxK * maxK < SimulationSettings::MAX_CONDITION_NUMBER * det) // Implies det > 0.
		{
			const Real invDet = Real(1) / det;
			const Real s0 = (K11 * bPrime0 - K01 * bPrime1) * invDet;
			const Real s1 = (K00 * bPrime1 - K01 * bPrime0) * invDet;
			if (s0 >= -EPS && s1 >= -EPS)
			{
				outX0 = std::fmax(s0, Real(0));
				outX1 = std::fmax(s1, Real(0));
				return true;
			}
		}

		// Case 2: only point 1 active. Point 0 needs w0 = K01 * x1 - b'0 >= 0.
		if (K11 > 0)
		{
			const Real s1 = bPrime1 / K11;
			if (s1 >= -EPS && (K01 * s1 - bPrime0) >= -EPS)
			{
				outX0 = 0;
				outX1 = std::fmax(s1, Real(0));
				return true;
			}
		}

		// Case 3: only point 0 active. Point 1 needs w1 = K01 * x0 - b'1 >= 0.
		if (K00 > 0)
		{
			const Real s0 = bPrime0 / K00;
			if (s0 >= -EPS && (K01 * s0 - bPrime1) >= -EPS)
			{
				outX0 = std::fmax(s0, Real(0));
				outX1 = 0;
				return true;
			}
		}

		// Case 4: both points inactive. Valid when w = -b' >= 0 for both.
		if (bPrime0 <= EPS && bPrime1 <= EPS)
		{
			outX0 = 0;
			outX1 = 0;
			return true;
		}

		return false;
	}

	__forceinline void CollisionSolver::solveNormalBlock2P(
		const VelocityConstraintData& velocityConstraintData,
		VelocityHotData& collisionData,
		BodyVelocities& velocities,
		const Vec2& normal,
		Real effectiveMass,
		std::array<Real, 2>& jnArray
	)
	{
		const Real invMassA = collisionData.invMassA;
		const Real invMassB = collisionData.invMassB;
		const Real invInertiaA = collisionData.invInertiaA;
		const Real invInertiaB = collisionData.invInertiaB;

		const auto& c0 = velocityConstraintData.points[0];
		const auto& c1 = velocityConstraintData.points[1];

		const Real dvn = glm::dot(velocities.linearB - velocities.linearA, normal);
		const Real velocityAlongNormal0 = dvn + c0.rBn * velocities.angularB - c0.rAn * velocities.angularA;
		const Real velocityAlongNormal1 = dvn + c1.rBn * velocities.angularB - c1.rAn * velocities.angularA;

		Real& accumulatedImpulse0 = collisionData.impulses[0].normalImpulseAccumulator;
		Real& accumulatedImpulse1 = collisionData.impulses[1].normalImpulseAccumulator;

		Real x0 = 0, x1 = 0;
		if (!trySolveBlock2P(
			velocityConstraintData,
			accumulatedImpulse0,
			accumulatedImpulse1,
			velocityAlongNormal0,
			velocityAlongNormal1,
			effectiveMass,
			invInertiaA,
			invInertiaB,
			x0,
			x1
		))
		{
			solveNormalIterative2P(
				velocityConstraintData,
				collisionData,
				velocities,
				normal,
				jnArray
			);
		}
		else
		{
			const Real deltaJn0 = x0 - accumulatedImpulse0;
			const Real deltaJn1 = x1 - accumulatedImpulse1;

			accumulatedImpulse0 = x0;
			accumulatedImpulse1 = x1;

			jnArray[0] = x0;
			jnArray[1] = x1;

			const Real jnSum = deltaJn0 + deltaJn1;

			velocities.linearA -= normal * (jnSum * invMassA);
			velocities.linearB += normal * (jnSum * invMassB);
			velocities.angularA -= (deltaJn0 * c0.rAn + deltaJn1 * c1.rAn) * invInertiaA;
			velocities.angularB += (deltaJn0 * c0.rBn + deltaJn1 * c1.rBn) * invInertiaB;
		}
	}

	__forceinline void CollisionSolver::solveFrictionIterative2P(
		const VelocityConstraintData& velocityConstraintData,
		VelocityHotData& collisionData,
		BodyVelocities& velocities,
		const Vec2& tangent,
		Real staticFriction,
		Real dynamicFriction,
		const std::array<Real, 2>& jnArray
	)
	{
		const Real invMassA = collisionData.invMassA;
		const Real invMassB = collisionData.invMassB;
		const Real invInertiaA = collisionData.invInertiaA;
		const Real invInertiaB = collisionData.invInertiaB;

		for (uint32_t i = 0; i < 2; i++)
		{
			const auto& contactData = velocityConstraintData.points[i];

			const Real currentSlipVel = glm::dot(velocities.linearB - velocities.linearA, tangent) +
				contactData.rBt * velocities.angularB - contactData.rAt * velocities.angularA;

			const Real jt = -currentSlipVel * contactData.tangentMass;

			Real& accumulatedJt = collisionData.impulses[i].tangentImpulseAccumulator;
			const Real oldJt = accumulatedJt;
			Real targetJt = oldJt + jt;
			const Real jn = jnArray[i];

			const Real maxStatic = jn * staticFriction;
			const Real maxDynamic = jn * dynamicFriction;
			const Real dynamicJt = glm::clamp(targetJt, -maxDynamic, maxDynamic);
			accumulatedJt = std::fabs(targetJt) <= maxStatic ? targetJt : dynamicJt;

			const Real deltaJt = accumulatedJt - oldJt;
			const Vec2 impulse = deltaJt * tangent;

			velocities.linearA -= impulse * invMassA;
			velocities.linearB += impulse * invMassB;
			velocities.angularA -= deltaJt * contactData.rAt * invInertiaA;
			velocities.angularB += deltaJt * contactData.rBt * invInertiaB;
		}
	}

	void CollisionSolver::solveVelocityConstraints(SolvingPlan::Pass pass)
	{
		TRACY_SCOPE_NC("Solve collision velocity constraints", PS_AGONY2D::Profiling::Color::Violet);

		std::span<VelocityHotData> collisionDataSpan(velocityHotContainer.data() + pass.start, pass.size);
		std::span<const VelocityConstraintData> constraintDataSpan(velocityConstraintContainer.data() + pass.start, pass.size);
		std::span<const FrictionData> frictionDataSpan(frictionDataContainer.data() + pass.start, pass.size);

		Vec2* ECSTASY_RESTRICT velocityPtr = bodies->velocity.data();
		Real* ECSTASY_RESTRICT angularVelocityPtr = bodies->angularVelocity.data();

		for (size_t c = 0; c < pass.size; c++)
		{
			VelocityHotData& collisionData = collisionDataSpan[c];
			const VelocityConstraintData& velocityConstraintData = constraintDataSpan[c];

			const ObjectDenseIndex bodyIndexA = collisionData.bodyA;
			const ObjectDenseIndex bodyIndexB = collisionData.bodyB;

			const Real invMassA = collisionData.invMassA;
			const Real invMassB = collisionData.invMassB;

			BodyVelocities velocities;
			velocities.linearA = velocityPtr[bodyIndexA];
			velocities.linearB = velocityPtr[bodyIndexB];
			velocities.angularA = angularVelocityPtr[bodyIndexA];
			velocities.angularB = angularVelocityPtr[bodyIndexB];

			const Vec2 normal = collisionData.normal;
			const uint32_t contactCount = collisionData.contactCount;
			const Vec2 tangent = { -normal.y, normal.x };

			const FrictionData& frictionData = frictionDataSpan[c];
			const Real staticFriction = frictionData.staticFriction;
			const Real dynamicFriction = frictionData.dynamicFriction;

			if (contactCount == 1)
			{
				Real jnSingle = 0;
				solveNormalIterative1P(
					velocityConstraintData,
					collisionData,
					velocities,
					normal,
					jnSingle
				);

				solveFrictionIterative1P(
					velocityConstraintData,
					collisionData,
					velocities,
					tangent,
					staticFriction,
					dynamicFriction,
					jnSingle
				);
			}
			else
			{
				const Real effectiveMass = invMassA + invMassB;
				std::array<Real, 2> jnArray{};

				if (SimulationSettings::NORMAL_SOLVER_TYPE == SimulationSettings::SolverType::Block)
				{
					solveNormalBlock2P(
						velocityConstraintData,
						collisionData,
						velocities,
						normal,
						effectiveMass,
						jnArray
					);
				}
				else
				{
					solveNormalIterative2P(
						velocityConstraintData,
						collisionData,
						velocities,
						normal,
						jnArray
					);
				}

				solveFrictionIterative2P(
					velocityConstraintData,
					collisionData,
					velocities,
					tangent,
					staticFriction,
					dynamicFriction,
					jnArray
				);
			}

			// Store results.
			if (invMassA > 0) [[likely]]
			{
				velocityPtr[bodyIndexA] = velocities.linearA;
				angularVelocityPtr[bodyIndexA] = velocities.angularA;
			}
			if (invMassB > 0) [[likely]]
			{
				velocityPtr[bodyIndexB] = velocities.linearB;
				angularVelocityPtr[bodyIndexB] = velocities.angularB;
			}
		}
	}

	void CollisionSolver::solvePositionConstraints(SolvingPlan::Pass pass)
	{
		TRACY_SCOPE_NC("Solve collision position constraints", PS_AGONY2D::Profiling::Color::Indigo);

		std::span<const PositionHotData> collisionDataSpan(positionHotContainer.data() + pass.start, pass.size);

		Vec2* ECSTASY_RESTRICT comPtr = bodies->com.data();
		const Real* ECSTASY_RESTRICT invMassPtr = bodies->invMass.data();

		for (size_t c = 0; c < pass.size; c++)
		{
			const auto& data = collisionDataSpan[c];
			const ObjectDenseIndex bodyIndexA = data.bodyA;
			const ObjectDenseIndex bodyIndexB = data.bodyB;

			const Vec2 comA = comPtr[bodyIndexA];
			const Vec2 comB = comPtr[bodyIndexB];

			// Penetration already resolved since measurement is the change of relative position along the normal.
			const Real currentPenetration = data.penetrationBase - glm::dot(comB - comA, data.normal);

			if (currentPenetration <= Real(0)) continue;

			const Real invMassA = invMassPtr[bodyIndexA];
			const Real invMassB = invMassPtr[bodyIndexB];

			const Real totalCorrection = currentPenetration / (invMassA + invMassB) * simulationSettings.positionCorrectionPercent;
			const Real correctionA = invMassA * totalCorrection;
			const Real correctionB = invMassB * totalCorrection;

			const Vec2 correctionAVec = data.normal * correctionA;
			const Vec2 correctionBVec = data.normal * correctionB;

			// Store results.
			if (invMassA > 0) [[likely]]
			{
				comPtr[bodyIndexA] -= correctionAVec;
			}
			if (invMassB > 0) [[likely]]
			{
				comPtr[bodyIndexB] += correctionBVec;
			}
		}
	}
}