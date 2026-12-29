#include "SliderJointSolver.h"

#include "Common/Profiling/TracyProfiler.h"
#include "Ecstasy/Core/Portability.h"

#include <cmath>

namespace PS_AGONY2D
{
	void SliderJointSolver::computeConstraintData(Real deltaTime, std::span<const size_t> jointIndices, size_t outOffset)
	{
		TRACY_SCOPE_NC("Compute slider joint constraint data", Profiling::Color::Chocolate);

		auto rotate = [](const Vec2& v, Real cos, Real sin) -> Vec2
			{
				return { v.x * cos - v.y * sin, v.x * sin + v.y * cos };
			};
		auto cross = [](const Vec2& a, const Vec2& b) -> Real
			{
				return a.x * b.y - a.y * b.x;
			};

		const Vec2* ECSTASY_RESTRICT comPtr = bodies->com.data();
		const Real* ECSTASY_RESTRICT rotationCosPtr = bodies->rotationCos.data();
		const Real* ECSTASY_RESTRICT rotationSinPtr = bodies->rotationSin.data();
		const Real* ECSTASY_RESTRICT invMassPtr = bodies->invMass.data();
		const Real* ECSTASY_RESTRICT invInertiaPtr = bodies->invInertia.data();

		const Vec2* ECSTASY_RESTRICT localAxisAPtr = viewer.localAxisA;
		const Real* ECSTASY_RESTRICT stiffnessPtr = viewer.stiffness;
		const Real* ECSTASY_RESTRICT dampingPtr = viewer.damping;
		const Real* ECSTASY_RESTRICT lowerLimitPtr = viewer.lowerLimit;
		const Real* ECSTASY_RESTRICT upperLimitPtr = viewer.upperLimit;
		const uint8_t* ECSTASY_RESTRICT enableLimitPtr = viewer.enableLimit;

		const size_t jointCount = jointIndices.size();

		const size_t* ECSTASY_RESTRICT jointIndicesPtr = jointIndices.data();

		SliderJointConstraintData* ECSTASY_RESTRICT constraintDataPtr = constraintScratch.data() + outOffset;

		const Real invDeltaTime = deltaTime > Real(1e-12) ? Real(1) / deltaTime : Real(0);

		constexpr Real LIMIT_SLOP = Real(0.005);
		constexpr Real LIMIT_BAUMGARTE = Real(0.2);

		// Compute constant data.
		for (size_t jointIndex = 0; jointIndex < jointCount; jointIndex++)
		{
			const size_t i = jointIndicesPtr[jointIndex];
			SliderJointConstraintData& constraintData = constraintDataPtr[jointIndex];

			const DensePair bodyIndexPair = viewer.bodyIndexPair[i];
			const DenseIndex bodyIndexA = bodyIndexPair.a;
			const DenseIndex bodyIndexB = bodyIndexPair.b;

			constraintData.bodyIndexA = bodyIndexA;
			constraintData.bodyIndexB = bodyIndexB;
			constraintData.invK = 0;
			constraintData.limitDirection = 0;
			constraintData.axisInvEffectiveMass = 0;
			constraintData.accumulatedAxisImpulse = 0;

			const Real invMassA = invMassPtr[bodyIndexA];
			const Real invMassB = invMassPtr[bodyIndexB];
			const Real invInertiaA = invInertiaPtr[bodyIndexA];
			const Real invInertiaB = invInertiaPtr[bodyIndexB];

			const Vec2 worldCenterA = comPtr[bodyIndexA];
			const Vec2 worldCenterB = comPtr[bodyIndexB];

			const Real cosA = rotationCosPtr[bodyIndexA];
			const Real sinA = rotationSinPtr[bodyIndexA];
			const Real cosB = rotationCosPtr[bodyIndexB];
			const Real sinB = rotationSinPtr[bodyIndexB];

			const Vec2 rotatedAnchorA = rotate(viewer.localAnchorA[i], cosA, sinA);
			const Vec2 rotatedAnchorB = rotate(viewer.localAnchorB[i], cosB, sinB);

			const Vec2 worldAnchorA = worldCenterA + rotatedAnchorA;
			const Vec2 worldAnchorB = worldCenterB + rotatedAnchorB;

			const Vec2 anchorDelta = worldAnchorB - worldAnchorA;

			// Axis lives on body A and rotates with it.
			const Vec2 axis = rotate(localAxisAPtr[i], cosA, sinA);
			const Vec2 perp{ -axis.y, axis.x };

			constraintData.axis = axis;
			constraintData.perp = perp;

			const Real s1 = cross(anchorDelta + rotatedAnchorA, perp);
			const Real s2 = cross(rotatedAnchorB, perp);

			constraintData.s1 = s1;
			constraintData.s2 = s2;

			// Perpendicular translation (soft scalar row).
			{
				const Real effectiveMass = invMassA + invMassB + invInertiaA * s1 * s1 + invInertiaB * s2 * s2;

				const Real stiffness = stiffnessPtr[i];
				const Real damping = dampingPtr[i];

				Real gamma = 0;
				Real beta = 0;
				{
					const Real denom = deltaTime * (damping + deltaTime * stiffness);
					if (denom > Real(1e-12)) [[likely]]
					{
						gamma = Real(1) / denom;
						beta = deltaTime * stiffness * gamma;
					}
				}

				const Real kSoft = effectiveMass + gamma;
				if (kSoft > Real(1e-12)) [[likely]]
				{
					constraintData.invK = Real(1) / kSoft;

					// Perpendicular position error: how far the anchors have drifted off the axis line.
					constraintData.bias = beta * glm::dot(perp, anchorDelta);
					constraintData.softness = gamma;
					constraintData.accumulatedImpulse = Real(0);
				}
			}

			// Axis limit (hard, one-sided stop).
			if (enableLimitPtr[i])
			{
				const Real translation = glm::dot(axis, anchorDelta);
				const Real lower = lowerLimitPtr[i];
				const Real upper = upperLimitPtr[i];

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
					const Real a1 = cross(anchorDelta + rotatedAnchorA, axis);
					const Real a2 = cross(rotatedAnchorB, axis);

					const Real kAxis = invMassA + invMassB + invInertiaA * a1 * a1 + invInertiaB * a2 * a2;
					if (kAxis > Real(1e-12)) [[likely]]
					{
						constraintData.a1 = a1;
						constraintData.a2 = a2;
						constraintData.axisInvEffectiveMass = Real(1) / kAxis;
						constraintData.limitDirection = direction;
						constraintData.axisBias = LIMIT_BAUMGARTE * invDeltaTime * limitError;
					}
				}
			}
		}
	}

	void SliderJointSolver::solveVelocityConstraints(SolvingPlan::Pass pass)
	{
		TRACY_SCOPE_NC("Solve slider joint velocity constraints", Profiling::Color::Violet);

		// Get pointers.
		Vec2* ECSTASY_RESTRICT velocityPtr = bodies->velocity.data();
		Real* ECSTASY_RESTRICT angularVelocityPtr = bodies->angularVelocity.data();
		const Real* ECSTASY_RESTRICT invMassPtr = bodies->invMass.data();
		const Real* ECSTASY_RESTRICT invInertiaPtr = bodies->invInertia.data();
		SliderJointConstraintData* ECSTASY_RESTRICT constraintDataPtr = constraintScratch.data() + pass.begin;

		// Main loop.
		for (size_t c = 0; c < pass.size; c++)
		{
			SliderJointConstraintData& constraintData = constraintDataPtr[c];
			const bool perpActive = constraintData.invK > Real(0);
			if (!perpActive && constraintData.limitDirection == Real(0)) continue;

			const DenseIndex bodyIndexA = constraintData.bodyIndexA;
			const DenseIndex bodyIndexB = constraintData.bodyIndexB;

			const Real invMassA = invMassPtr[bodyIndexA];
			const Real invMassB = invMassPtr[bodyIndexB];
			const Real invInertiaA = invInertiaPtr[bodyIndexA];
			const Real invInertiaB = invInertiaPtr[bodyIndexB];

			Vec2 linearVelocityA = velocityPtr[bodyIndexA];
			Vec2 linearVelocityB = velocityPtr[bodyIndexB];
			Real angularVelocityA = angularVelocityPtr[bodyIndexA];
			Real angularVelocityB = angularVelocityPtr[bodyIndexB];

			// Perpendicular translation (soft).
			if (perpActive)
			{
				const Vec2 perp = constraintData.perp;
				const Real s1 = constraintData.s1;
				const Real s2 = constraintData.s2;

				const Real velocityError = glm::dot(perp, linearVelocityB - linearVelocityA) + s2 * angularVelocityB - s1 * angularVelocityA;

				const Real lambda = -constraintData.invK * (velocityError + constraintData.bias + constraintData.softness * constraintData.accumulatedImpulse);
				constraintData.accumulatedImpulse += lambda;

				const Vec2 impulse = perp * lambda;
				const Real angularImpulseA = lambda * s1;
				const Real angularImpulseB = lambda * s2;

				linearVelocityA -= impulse * invMassA;
				angularVelocityA -= angularImpulseA * invInertiaA;

				linearVelocityB += impulse * invMassB;
				angularVelocityB += angularImpulseB * invInertiaB;
			}

			// Axis limit (hard, one-sided stop). Impulse is accumulated and clamped
			// across iterations so the stop can only push (never pull) in its direction.
			if (constraintData.limitDirection != Real(0))
			{
				const Vec2 axis = constraintData.axis;
				const Real a1 = constraintData.a1;
				const Real a2 = constraintData.a2;

				const Real velocityError = glm::dot(axis, linearVelocityB - linearVelocityA) + a2 * angularVelocityB - a1 * angularVelocityA;

				const Real rawImpulse = -(velocityError + constraintData.axisBias) * constraintData.axisInvEffectiveMass;

				const Real oldImpulse = constraintData.accumulatedAxisImpulse;
				const Real newImpulse = constraintData.limitDirection > Real(0)
					? std::fmax(oldImpulse + rawImpulse, Real(0))
					: std::fmin(oldImpulse + rawImpulse, Real(0));

				const Real appliedImpulse = newImpulse - oldImpulse;
				constraintData.accumulatedAxisImpulse = newImpulse;

				const Vec2 impulse = axis * appliedImpulse;
				const Real angularImpulseA = appliedImpulse * a1;
				const Real angularImpulseB = appliedImpulse * a2;

				linearVelocityA -= impulse * invMassA;
				angularVelocityA -= angularImpulseA * invInertiaA;

				linearVelocityB += impulse * invMassB;
				angularVelocityB += angularImpulseB * invInertiaB;
			}

			// Apply impulse.
			if (invMassA > 0) [[likely]]
			{
				velocityPtr[bodyIndexA] = linearVelocityA;
				angularVelocityPtr[bodyIndexA] = angularVelocityA;
			}
			if (invMassB > 0) [[likely]]
			{
				velocityPtr[bodyIndexB] = linearVelocityB;
				angularVelocityPtr[bodyIndexB] = angularVelocityB;
			}
		}
	}
}