#pragma once
#include "PS_AGONY3D/Types/SymmetricMat3.h"

#include "Common/Types/FloatingPoint.h"

// Math shared by the joint solvers.
namespace PS_AGONY3D::JointMath
{
	using namespace PS_AGONY_COMMON;

	struct SoftParameters
	{
		Real gamma = 0; // Softness, added to the diagonal of the effective mass matrix.
		Real beta = 0;  // Position error -> velocity bias.
	};

	// Soft constraint parameters from physical stiffness/damping (same derivation as SpringSolver).
	// Both zero: rigid, without position correction.
	inline SoftParameters computeSoftParameters(Real deltaTime, Real stiffness, Real damping) noexcept
	{
		SoftParameters parameters;
		const Real divisor = deltaTime * (damping + deltaTime * stiffness);
		if (divisor > Real(1e-12)) [[likely]]
		{
			parameters.gamma = Real(1) / divisor;
			parameters.beta = deltaTime * stiffness * parameters.gamma;
		}
		return parameters;
	}

	// Two unit vectors forming a basis with the unit vector 'axis'.
	inline void buildPerpendicularBasis(const Vec3& axis, Vec3& first, Vec3& second) noexcept
	{
		const Vec3 helper = glm::abs(axis.x) < Real(0.57735) ? Vec3(1, 0, 0) : Vec3(0, 1, 0);
		first = glm::normalize(glm::cross(axis, helper));
		second = glm::cross(axis, first);
	}

	struct BodyPairMass
	{
		Real invMassA = 0;
		Real invMassB = 0;
		SymmetricMat3 invInertiaA; // World space.
		SymmetricMat3 invInertiaB;
	};

	struct BodyPairVelocity
	{
		Vec3 linearA{ 0 };
		Vec3 angularA{ 0 };
		Vec3 linearB{ 0 };
		Vec3 angularB{ 0 };
	};

	inline BodyPairVelocity loadVelocity(const Vec3* velocity, const Vec3* angularVelocity, DenseIndex bodyIndexA, DenseIndex bodyIndexB) noexcept
	{
		return { velocity[bodyIndexA], angularVelocity[bodyIndexA], velocity[bodyIndexB], angularVelocity[bodyIndexB] };
	}

	// Static bodies are shared between workers, so they are never written.
	inline void storeVelocity(
		Vec3* velocity, Vec3* angularVelocity, DenseIndex bodyIndexA, DenseIndex bodyIndexB,
		const BodyPairMass& mass, const BodyPairVelocity& pair) noexcept
	{
		if (mass.invMassA > Real(0)) [[likely]]
		{
			velocity[bodyIndexA] = pair.linearA;
			angularVelocity[bodyIndexA] = pair.angularA;
		}
		if (mass.invMassB > Real(0)) [[likely]]
		{
			velocity[bodyIndexB] = pair.linearB;
			angularVelocity[bodyIndexB] = pair.angularB;
		}
	}

	// Impulses act on body B and, negated, on body A.
	inline void applyImpulse(
		const BodyPairMass& mass, BodyPairVelocity& pair,
		const Vec3& linearImpulse, const Vec3& angularImpulseA, const Vec3& angularImpulseB) noexcept
	{
		pair.linearA -= linearImpulse * mass.invMassA;
		pair.angularA -= mass.invInertiaA * angularImpulseA;
		pair.linearB += linearImpulse * mass.invMassB;
		pair.angularB += mass.invInertiaB * angularImpulseB;
	}

	// 3-DOF point constraint: the two anchors coincide.
	struct PointBlock
	{
		Vec3 anchorA{ 0 }; // Rotated, relative to the center of mass.
		Vec3 anchorB{ 0 };
		SymmetricMat3 inverseEffectiveMass; // Zero means "nothing to solve".
		Vec3 bias{ 0 };
		Real softness = 0; // gamma.
		Vec3 accumulatedImpulse{ 0 };
	};

	inline void preparePointBlock(
		PointBlock& block, const BodyPairMass& mass,
		const Vec3& anchorA, const Vec3& anchorB, const Vec3& positionError, const SoftParameters& soft) noexcept
	{
		// Angular axes of unit impulses along x, y, z.
		const auto angularAxes = [](const Vec3& anchor)
			{
				return Mat3(
					Vec3(0, anchor.z, -anchor.y),
					Vec3(-anchor.z, 0, anchor.x),
					Vec3(anchor.y, -anchor.x, 0));
			};
		const Mat3 axesA = angularAxes(anchorA);
		const Mat3 axesB = angularAxes(anchorB);

		const Vec3 responseAx = mass.invInertiaA * axesA[0];
		const Vec3 responseAy = mass.invInertiaA * axesA[1];
		const Vec3 responseAz = mass.invInertiaA * axesA[2];
		const Vec3 responseBx = mass.invInertiaB * axesB[0];
		const Vec3 responseBy = mass.invInertiaB * axesB[1];
		const Vec3 responseBz = mass.invInertiaB * axesB[2];

		const Real diagonal = mass.invMassA + mass.invMassB + soft.gamma;

		const SymmetricMat3 effectiveMass
		{
			diagonal + glm::dot(axesA[0], responseAx) + glm::dot(axesB[0], responseBx),
			diagonal + glm::dot(axesA[1], responseAy) + glm::dot(axesB[1], responseBy),
			diagonal + glm::dot(axesA[2], responseAz) + glm::dot(axesB[2], responseBz),
			glm::dot(axesA[0], responseAy) + glm::dot(axesB[0], responseBy),
			glm::dot(axesA[0], responseAz) + glm::dot(axesB[0], responseBz),
			glm::dot(axesA[1], responseAz) + glm::dot(axesB[1], responseBz)
		};

		block.anchorA = anchorA;
		block.anchorB = anchorB;
		block.inverseEffectiveMass = inverseOrZero(effectiveMass);
		block.bias = soft.beta * positionError;
		block.softness = soft.gamma;
		block.accumulatedImpulse = Vec3(0);
	}

	inline void solvePointBlock(PointBlock& block, const BodyPairMass& mass, BodyPairVelocity& pair) noexcept
	{
		const Vec3 relativeVelocity =
			(pair.linearB + glm::cross(pair.angularB, block.anchorB)) -
			(pair.linearA + glm::cross(pair.angularA, block.anchorA));

		const Vec3 impulse = -(block.inverseEffectiveMass * (relativeVelocity + block.bias + block.softness * block.accumulatedImpulse));
		block.accumulatedImpulse += impulse;

		applyImpulse(mass, pair, impulse, glm::cross(block.anchorA, impulse), glm::cross(block.anchorB, impulse));
	}
}
