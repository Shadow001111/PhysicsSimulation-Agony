#pragma once
#include "PS_AGONY3D/Types/SymmetricMat3.h"

namespace PS_AGONY3D::PhysicsGeometry
{
	// 'centerOfMass' is relative to the shape center.
	SymmetricMat3 calculateSphereInertia(Real mass, Real radius, const Vec3& centerOfMass) noexcept;

	// 'centerOfMass' is relative to the shape center. Box axes are the tensor axes.
	SymmetricMat3 calculateBoxInertia(Real mass, Real width, Real height, Real depth, const Vec3& centerOfMass) noexcept;

	Real calculateBoxVolume(Real width, Real height, Real depth) noexcept;
}
