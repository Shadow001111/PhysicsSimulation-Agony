#pragma once
#include "PS_AGONY3D/Types/SymmetricMat3.h"
#include "PS_AGONY3D/Objects/SoA/Shapes/PolyhedronSoA.h"

namespace PS_AGONY3D::PhysicsGeometry
{
	// 'centerOfMass' is relative to the shape center.
	SymmetricMat3 calculateSphereInertia(Real mass, Real radius, const Vec3& centerOfMass) noexcept;

	// 'centerOfMass' is relative to the shape center. Box axes are the tensor axes.
	SymmetricMat3 calculateBoxInertia(Real mass, Real width, Real height, Real depth, const Vec3& centerOfMass) noexcept;

	Real calculateBoxVolume(Real width, Real height, Real depth) noexcept;

	// Axis is local Y. 'centerOfMass' is relative to the shape center.
	SymmetricMat3 calculateCapsuleInertia(Real mass, Real halfLength, Real radius, const Vec3& centerOfMass) noexcept;

	Real calculateCapsuleVolume(Real halfLength, Real radius) noexcept;

	struct PolyhedronMassProperties
	{
		Real volume = 0;
		Vec3 centroid{ 0 };
		SymmetricMat3 inertia{}; // Unit density, about the centroid.
	};

	PolyhedronMassProperties calculatePolyhedronMassProperties(const HullMesh& mesh) noexcept;
	PolyhedronMassProperties calculatePolyhedronMassProperties(const PolyhedronGeometry& geometry) noexcept;

	// Radii about the local origin, which must be inside.
	Real calculatePolyhedronInnerRadius(const PolyhedronGeometry& geometry) noexcept;
	Real calculatePolyhedronOuterRadius(const PolyhedronGeometry& geometry) noexcept;
}
