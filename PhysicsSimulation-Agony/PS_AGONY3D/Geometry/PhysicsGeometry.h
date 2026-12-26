#pragma once
#include "PS_AGONY3D/Types/SymmetricMat3.h"

namespace PS_AGONY3D::PhysicsGeometry
{
	// 'centerOfMass' is relative to the shape center.
	SymmetricMat3 calculateSphereInertia(Real mass, Real radius, const Vec3& centerOfMass) noexcept;
}
