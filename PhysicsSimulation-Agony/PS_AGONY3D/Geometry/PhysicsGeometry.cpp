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
}
