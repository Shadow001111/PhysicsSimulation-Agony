#include "RevoluteJointSolver.h"

#include "Common/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

namespace PS_AGONY2D
{
	void RevoluteJointSolver::computeConstraintData(Real deltaTime, std::span<const size_t> jointIndices, size_t outOffset)
	{
		TRACY_SCOPE_NC("Compute joint constraint data", Profiling::Color::Chocolate);

		auto rotate = [](const Vec2& v, Real cos, Real sin) -> Vec2
			{
				return { v.x * cos - v.y * sin, v.x * sin + v.y * cos };
			};

		const Vec2* ECSTASY_RESTRICT comPtr = bodies->com.data();
		const Real* ECSTASY_RESTRICT rotationCosPtr = bodies->rotationCos.data();
		const Real* ECSTASY_RESTRICT rotationSinPtr = bodies->rotationSin.data();
		const Real* ECSTASY_RESTRICT invMassPtr = bodies->invMass.data();
		const Real* ECSTASY_RESTRICT invInertiaPtr = bodies->invInertia.data();

		const Real* ECSTASY_RESTRICT jointStiffnessPtr = viewer.stiffness;
		const Real* ECSTASY_RESTRICT jointDampingPtr = viewer.damping;

		const size_t jointCount = jointIndices.size();

		const size_t* ECSTASY_RESTRICT jointIndicesPtr = jointIndices.data();

		RevoluteJointConstraintData* ECSTASY_RESTRICT constraintDataPtr = constraintScratch.data() + outOffset;

		// Compute constant data.
		for (size_t jointIndex = 0; jointIndex < jointCount; jointIndex++)
		{
			const size_t i = jointIndicesPtr[jointIndex];
			RevoluteJointConstraintData& constraintData = constraintDataPtr[jointIndex];

			const DensePair bodyIndexPair = viewer.bodyIndexPair[i];
			const DenseIndex bodyIndexA = bodyIndexPair.a;
			const DenseIndex bodyIndexB = bodyIndexPair.b;

			constraintData.bodyIndexA = bodyIndexA;
			constraintData.bodyIndexB = bodyIndexB;

			const Real invMassA = invMassPtr[bodyIndexA];
			const Real invMassB = invMassPtr[bodyIndexB];
			const Real invInertiaA = invInertiaPtr[bodyIndexA];
			const Real invInertiaB = invInertiaPtr[bodyIndexB];

			const Vec2 worldCenterA = comPtr[bodyIndexA];
			const Vec2 worldCenterB = comPtr[bodyIndexB];

			const Vec2 rotatedAnchorA = rotate(viewer.localAnchorA[i], rotationCosPtr[bodyIndexA], rotationSinPtr[bodyIndexA]);
			const Vec2 rotatedAnchorB = rotate(viewer.localAnchorB[i], rotationCosPtr[bodyIndexB], rotationSinPtr[bodyIndexB]);

			const Vec2 worldAnchorA = worldCenterA + rotatedAnchorA;
			const Vec2 worldAnchorB = worldCenterB + rotatedAnchorB;

			// Positional error: the two anchors should coincide.
			const Vec2 positionError = worldAnchorB - worldAnchorA;

			// Effective mass matrix (standard 2-DOF point constraint), symmetric.
			const Real k11 = invMassA + invMassB + invInertiaA * rotatedAnchorA.y * rotatedAnchorA.y + invInertiaB * rotatedAnchorB.y * rotatedAnchorB.y;
			const Real k22 = invMassA + invMassB + invInertiaA * rotatedAnchorA.x * rotatedAnchorA.x + invInertiaB * rotatedAnchorB.x * rotatedAnchorB.x;
			const Real k12 = -invInertiaA * rotatedAnchorA.x * rotatedAnchorA.y - invInertiaB * rotatedAnchorB.x * rotatedAnchorB.y;

			// Soft constraint parameters from physical stiffness/damping (same derivation as SpringSolver).
			const Real stiffness = jointStiffnessPtr[i];
			const Real damping = jointDampingPtr[i];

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

			// Regularize the diagonal (soft constraint), then invert the 2x2 matrix.
			const Real k11Soft = k11 + gamma;
			const Real k22Soft = k22 + gamma;

			const Real det = k11Soft * k22Soft - k12 * k12;
			if (det <= Real(1e-12)) [[unlikely]]
			{
				constraintData.invK11 = constraintData.invK12 = constraintData.invK22 = Real(0);
				continue;
			}
			const Real invDet = Real(1) / det;

			constraintData.rotatedAnchorA = rotatedAnchorA;
			constraintData.rotatedAnchorB = rotatedAnchorB;
			constraintData.invK11 = k22Soft * invDet;
			constraintData.invK22 = k11Soft * invDet;
			constraintData.invK12 = -k12 * invDet;
			constraintData.bias = beta * positionError;
			constraintData.softness = gamma;
			constraintData.accumulatedImpulse = Vec2(Real(0));
		}
	}

	void RevoluteJointSolver::solveVelocityConstraints(SolvingPlan::Pass pass)
	{
		TRACY_SCOPE_NC("Solve joint velocity constraints", Profiling::Color::Violet);

		// Get pointers.
		Vec2* ECSTASY_RESTRICT velocityPtr = bodies->velocity.data();
		Real* ECSTASY_RESTRICT angularVelocityPtr = bodies->angularVelocity.data();
		const Real* ECSTASY_RESTRICT invMassPtr = bodies->invMass.data();
		const Real* ECSTASY_RESTRICT invInertiaPtr = bodies->invInertia.data();
		RevoluteJointConstraintData* ECSTASY_RESTRICT constraintDataPtr = constraintScratch.data() + pass.begin;

		// Main loop.
		for (size_t c = 0; c < pass.size; c++)
		{
			RevoluteJointConstraintData& constraintData = constraintDataPtr[c];
			if (constraintData.invK11 == Real(0) && constraintData.invK12 == Real(0) && constraintData.invK22 == Real(0)) continue;

			// Get body indices.
			const DenseIndex bodyIndexA = constraintData.bodyIndexA;
			const DenseIndex bodyIndexB = constraintData.bodyIndexB;

			// Get body data.
			const Real invMassA = invMassPtr[bodyIndexA];
			const Real invMassB = invMassPtr[bodyIndexB];
			const Real invInertiaA = invInertiaPtr[bodyIndexA];
			const Real invInertiaB = invInertiaPtr[bodyIndexB];

			const Vec2 rotatedAnchorA = constraintData.rotatedAnchorA;
			const Vec2 rotatedAnchorB = constraintData.rotatedAnchorB;

			Vec2 linearVelocityA = velocityPtr[bodyIndexA];
			Vec2 linearVelocityB = velocityPtr[bodyIndexB];
			Real angularVelocityA = angularVelocityPtr[bodyIndexA];
			Real angularVelocityB = angularVelocityPtr[bodyIndexB];

			// Compute linear velocities at the anchor points.
			const Vec2 angularLinearVelA = Vec2(-rotatedAnchorA.y, rotatedAnchorA.x) * angularVelocityA;
			const Vec2 angularLinearVelB = Vec2(-rotatedAnchorB.y, rotatedAnchorB.x) * angularVelocityB;

			const Vec2 relativeVelocity =
				(linearVelocityB + angularLinearVelB) -
				(linearVelocityA + angularLinearVelA);

			const Vec2 rhs = relativeVelocity + constraintData.bias - constraintData.softness * constraintData.accumulatedImpulse;

			// Apply the inverse effective mass matrix (symmetric: [invK11 invK12; invK12 invK22]).
			const Vec2 impulse
			{
				constraintData.invK11 * rhs.x + constraintData.invK12 * rhs.y,
				constraintData.invK12 * rhs.x + constraintData.invK22 * rhs.y
			};
			constraintData.accumulatedImpulse += impulse;

			// Apply impulse.
			if (invMassA > 0) [[likely]]
			{
				linearVelocityA += impulse * invMassA;

				const Real torqueA = rotatedAnchorA.x * impulse.y - rotatedAnchorA.y * impulse.x;
				angularVelocityA += torqueA * invInertiaA;

				velocityPtr[bodyIndexA] = linearVelocityA;

				angularVelocityPtr[bodyIndexA] = angularVelocityA;
			}
			if (invMassB > 0) [[likely]]
			{
				linearVelocityB -= impulse * invMassB;

				const Real torqueB = rotatedAnchorB.x * impulse.y - rotatedAnchorB.y * impulse.x;
				angularVelocityB -= torqueB * invInertiaB;

				velocityPtr[bodyIndexB] = linearVelocityB;

				angularVelocityPtr[bodyIndexB] = angularVelocityB;
			}
		}
	}
}