#include "PhysicsGeometry.h"

namespace PS_AGONY3D::PhysicsGeometry
{
	SymmetricMat3 calculateSphereInertia(Real mass, Real radius, const Vec3& centerOfMass) noexcept
	{
		const Real ownMoment = Real(0.4) * mass * radius * radius;

		SymmetricMat3 inertia = pointMassInertia(mass, centerOfMass);
		inertia += SymmetricMat3{ ownMoment, ownMoment, ownMoment };
		return inertia;
	}

	SymmetricMat3 calculateBoxInertia(Real mass, Real width, Real height, Real depth, const Vec3& centerOfMass) noexcept
	{
		const Real factor = mass / Real(12);

		SymmetricMat3 inertia = pointMassInertia(mass, centerOfMass);
		inertia += SymmetricMat3{
			factor * (height * height + depth * depth),
			factor * (width * width + depth * depth),
			factor * (width * width + height * height)
		};
		return inertia;
	}

	Real calculateBoxVolume(Real width, Real height, Real depth) noexcept
	{
		return width * height * depth;
	}
}
