#include "Integrator.h"

#include "Common/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

namespace PS_AGONY3D::Integrator
{
	namespace
	{
		inline bool isIsotropic(const SymmetricMat3& tensor) noexcept
		{
			return tensor.xx == tensor.yy && tensor.yy == tensor.zz &&
				tensor.xy == Real(0) && tensor.xz == Real(0) && tensor.yz == Real(0);
		}

		// One implicit Newton step of Euler's equations in body space. Angular velocity is in world space.
		inline Vec3 applyGyroscopicTerm(
			const Quat& rotation, const SymmetricMat3& inverseInertia, const Vec3& angularVelocity, Real deltaTime)
		{
			// Isotropic bodies have no gyroscopic torque.
			if (isIsotropic(inverseInertia))
			{
				return angularVelocity;
			}

			const SymmetricMat3 inertia = inverseOrZero(inverseInertia);

			// Locked rotation axes.
			if (inertia.xx == Real(0))
			{
				return angularVelocity;
			}

			const Mat3 inertiaMatrix = toMat3(inertia);
			const Vec3 localVelocity = glm::conjugate(rotation) * angularVelocity;
			const Vec3 localMomentum = inertia * localVelocity;
			const Vec3 residual = glm::cross(localVelocity, localMomentum) * deltaTime;

			const Mat3 couplingMatrix
			{
				glm::cross(localVelocity, inertiaMatrix[0]) + glm::cross(Vec3(1, 0, 0), localMomentum),
				glm::cross(localVelocity, inertiaMatrix[1]) + glm::cross(Vec3(0, 1, 0), localMomentum),
				glm::cross(localVelocity, inertiaMatrix[2]) + glm::cross(Vec3(0, 0, 1), localMomentum)
			};
			const Mat3 jacobian = inertiaMatrix + couplingMatrix * deltaTime;

			return rotation * (localVelocity - glm::inverse(jacobian) * residual);
		}

		inline Quat integrateRotation(const Quat& rotation, const Vec3& angularVelocity, Real halfDeltaTime)
		{
			const Quat spin(Real(0), angularVelocity * halfDeltaTime);
			return glm::normalize(rotation + spin * rotation);
		}
	}

	void semiImplicit_Velocities(const Context& context)
	{
		TRACY_SCOPE_NC("Integrate velocities (semi-implicit)", Profiling::Color::Red);

		const IndexRange range = context.range;
		const Real deltaTime = context.deltaTime;
		const Vec3* ECSTASY_RESTRICT accelerationPtr = context.accelerationPtr;

		Vec3* ECSTASY_RESTRICT velocityPtr = context.bodies.velocity.data();
		Vec3* ECSTASY_RESTRICT angularVelocityPtr = context.bodies.angularVelocity.data();
		const Quat* ECSTASY_RESTRICT rotationPtr = context.bodies.rotation.data();
		const SymmetricMat3* ECSTASY_RESTRICT invInertiaPtr = context.bodies.invInertia.data();
		const Real* ECSTASY_RESTRICT invMassPtr = context.bodies.invMass.data();

		for (size_t bodyIndex = range.begin; bodyIndex < range.end; bodyIndex++)
		{
			if (invMassPtr[bodyIndex] != Real(0))
			{
				velocityPtr[bodyIndex] += accelerationPtr[bodyIndex] * deltaTime;
				angularVelocityPtr[bodyIndex] = applyGyroscopicTerm(
					rotationPtr[bodyIndex], invInertiaPtr[bodyIndex], angularVelocityPtr[bodyIndex], deltaTime
				);
			}
		}
	}

	void semiImplicit_Kinematics(const Context& context)
	{
		TRACY_SCOPE_NC("Integrate kinematics (semi-implicit)", Profiling::Color::Blue);

		const IndexRange range = context.range;
		const Real deltaTime = context.deltaTime;
		const Real halfDeltaTime = deltaTime * Real(0.5);

		Vec3* ECSTASY_RESTRICT positionPtr = context.bodies.com.data();
		Quat* ECSTASY_RESTRICT rotationPtr = context.bodies.rotation.data();
		const Vec3* ECSTASY_RESTRICT velocityPtr = context.bodies.velocity.data();
		const Vec3* ECSTASY_RESTRICT angularVelocityPtr = context.bodies.angularVelocity.data();

		for (size_t bodyIndex = range.begin; bodyIndex < range.end; bodyIndex++)
		{
			positionPtr[bodyIndex] += velocityPtr[bodyIndex] * deltaTime;
			rotationPtr[bodyIndex] = integrateRotation(rotationPtr[bodyIndex], angularVelocityPtr[bodyIndex], halfDeltaTime);
		}
	}

	void velocityVerlet_Phase1(const Context& context)
	{
		TRACY_SCOPE_NC("Integrate phase1 (velocity-verlet)", Profiling::Color::Red);

		const IndexRange range = context.range;
		const Real deltaTime = context.deltaTime;
		const Real halfDeltaTime = deltaTime * Real(0.5);
		const Vec3* ECSTASY_RESTRICT accelerationPtr = context.accelerationPtr;

		Vec3* ECSTASY_RESTRICT velocityPtr = context.bodies.velocity.data();
		Vec3* ECSTASY_RESTRICT angularVelocityPtr = context.bodies.angularVelocity.data();
		const Quat* ECSTASY_RESTRICT rotationPtr = context.bodies.rotation.data();
		const SymmetricMat3* ECSTASY_RESTRICT invInertiaPtr = context.bodies.invInertia.data();
		const Real* ECSTASY_RESTRICT invMassPtr = context.bodies.invMass.data();

		for (size_t bodyIndex = range.begin; bodyIndex < range.end; bodyIndex++)
		{
			if (invMassPtr[bodyIndex] != Real(0))
			{
				velocityPtr[bodyIndex] += accelerationPtr[bodyIndex] * halfDeltaTime;
				angularVelocityPtr[bodyIndex] = applyGyroscopicTerm(
					rotationPtr[bodyIndex], invInertiaPtr[bodyIndex], angularVelocityPtr[bodyIndex], deltaTime
				);
			}
		}
	}

	void velocityVerlet_Phase2(const Context& context)
	{
		TRACY_SCOPE_NC("Integrate phase2 (velocity-verlet)", Profiling::Color::Red);

		const IndexRange range = context.range;
		const Real deltaTime = context.deltaTime;
		const Real halfDeltaTime = deltaTime * Real(0.5);
		const Vec3* ECSTASY_RESTRICT accelerationPtr = context.accelerationPtr;

		Vec3* ECSTASY_RESTRICT positionPtr = context.bodies.com.data();
		Quat* ECSTASY_RESTRICT rotationPtr = context.bodies.rotation.data();
		Vec3* ECSTASY_RESTRICT velocityPtr = context.bodies.velocity.data();
		const Vec3* ECSTASY_RESTRICT angularVelocityPtr = context.bodies.angularVelocity.data();
		const Real* ECSTASY_RESTRICT invMassPtr = context.bodies.invMass.data();

		for (size_t bodyIndex = range.begin; bodyIndex < range.end; bodyIndex++)
		{
			// Full position step.
			positionPtr[bodyIndex] += velocityPtr[bodyIndex] * deltaTime;
			rotationPtr[bodyIndex] = integrateRotation(rotationPtr[bodyIndex], angularVelocityPtr[bodyIndex], halfDeltaTime);

			// Half velocity step.
			const Real movableMask = Real(invMassPtr[bodyIndex] != Real(0));
			velocityPtr[bodyIndex] += accelerationPtr[bodyIndex] * movableMask * halfDeltaTime;
		}
	}
}
