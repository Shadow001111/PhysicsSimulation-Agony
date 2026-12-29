#include "PhysicsGeometry.h"
#include "Common/Constants.h"
#include "PolyhedronBuild.h"

#include <cmath>
#include <limits>

namespace PS_AGONY3D::PhysicsGeometry
{
	namespace
	{
		// Sums signed tetrahedra spanned by a reference point and the surface triangles.
		struct VolumeIntegral
		{
			Vec3 reference;
			Real volume = 0;
			Vec3 moment{ 0 };
			Vec3 squares{ 0 };  // xx, yy, zz.
			Vec3 products{ 0 }; // xy, xz, yz.

			void addTriangle(Vec3 a, Vec3 b, Vec3 c) noexcept
			{
				a -= reference;
				b -= reference;
				c -= reference;
				const Real determinant = glm::dot(a, glm::cross(b, c));
				const Vec3 sum = a + b + c;
				volume += determinant / Real(6);
				moment += sum * (determinant / Real(24));

				const Real factor = determinant / Real(120);
				squares += (a * a + b * b + c * c + sum * sum) * factor;
				const auto mixed = [](const Vec3& v) { return Vec3(v.x * v.y, v.x * v.z, v.y * v.z); };
				products += (mixed(a) + mixed(b) + mixed(c) + mixed(sum)) * factor;
			}

			PolyhedronMassProperties finish() const noexcept
			{
				if (volume <= Real(0)) return {};

				const Vec3 center = moment / volume;
				const Vec3 centered = squares - center * center * volume;
				const Vec3 centeredProducts = products - Vec3(center.x * center.y, center.x * center.z, center.y * center.z) * volume;

				return {
					volume,
					reference + center,
					SymmetricMat3{
						centered.y + centered.z, centered.x + centered.z, centered.x + centered.y,
						-centeredProducts.x, -centeredProducts.y, -centeredProducts.z
					}
				};
			}
		};
	}

	PolyhedronMassProperties calculatePolyhedronMassProperties(const HullMesh& mesh) noexcept
	{
		if (mesh.vertices.empty()) return {};

		VolumeIntegral integral{ mesh.vertices.front() };
		for (const auto& face : mesh.faces)
		{
			for (size_t i = 2; i < face.size(); i++)
			{
				integral.addTriangle(mesh.vertices[face[0]], mesh.vertices[face[i - 1]], mesh.vertices[face[i]]);
			}
		}
		return integral.finish();
	}

	PolyhedronMassProperties calculatePolyhedronMassProperties(const PolyhedronGeometry& geometry) noexcept
	{
		const HullView& hull = geometry.view();
		if (hull.vertices.empty()) return {};

		VolumeIntegral integral{ hull.vertices.front() };
		for (const HullFace face : hull.faces)
		{
			const uint8_t* indices = hull.faceIndices + face.firstIndex;
			for (uint32_t i = 2; i < face.count; i++)
			{
				integral.addTriangle(hull.vertices[indices[0]], hull.vertices[indices[i - 1]], hull.vertices[indices[i]]);
			}
		}
		return integral.finish();
	}

	Real calculatePolyhedronInnerRadius(const PolyhedronGeometry& geometry) noexcept
	{
		Real radius = std::numeric_limits<Real>::max();
		for (const HullPlane& plane : geometry.view().planes)
		{
			radius = std::fmin(radius, plane.offset);
		}
		return std::fmax(radius, Real(0));
	}

	Real calculatePolyhedronOuterRadius(const PolyhedronGeometry& geometry) noexcept
	{
		Real squaredRadius = 0;
		for (const Vec3& vertex : geometry.view().vertices)
		{
			squaredRadius = std::fmax(squaredRadius, glm::dot(vertex, vertex));
		}
		return std::sqrt(squaredRadius);
	}

	const char* polyhedronBuildErrorMessage(PolyhedronBuildError error) noexcept
	{
		switch (error)
		{
		case PolyhedronBuildError::TooFewVertices: return "vertices count is less than four.";
		case PolyhedronBuildError::InvalidHull: return "points are flat or degenerate.";
		case PolyhedronBuildError::DecompositionFailed: return "decomposition produced no pieces.";
		default: return "";
		}
	}

	PolyhedronBuild buildPolyhedron(
		std::span<const Vec3> vertices,
		Real mass,
		std::optional<Vec3> centerOfMass
	)
	{
		PolyhedronBuild result;
		if (vertices.size() < 4)
		{
			result.error = PolyhedronBuildError::TooFewVertices;
			return result;
		}

		std::optional<HullMesh> hull = buildConvexHull(vertices);
		if (!hull)
		{
			result.error = PolyhedronBuildError::InvalidHull;
			return result;
		}

		const PolyhedronMassProperties properties = calculatePolyhedronMassProperties(*hull);
		if (properties.volume <= Real(0))
		{
			result.error = PolyhedronBuildError::InvalidHull;
			return result;
		}

		result.trueCenterOfMass = properties.centroid;
		result.neededCenterOfMass = centerOfMass.value_or(properties.centroid) - properties.centroid;

		// Origin == true COM from here on.
		for (Vec3& vertex : hull->vertices) vertex -= properties.centroid;

		// Parallel-axis shift to the requested pivot.
		result.inertia = properties.inertia;
		result.inertia *= mass / properties.volume;
		result.inertia += pointMassInertia(mass, result.neededCenterOfMass);

		result.pieces = limitConvexHull(std::move(*hull));
		if (result.pieces.empty()) result.error = PolyhedronBuildError::DecompositionFailed;
		return result;
	}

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

	SymmetricMat3 calculateCapsuleInertia(Real mass, Real halfLength, Real radius, const Vec3& centerOfMass) noexcept
	{
		SymmetricMat3 inertia = pointMassInertia(mass, centerOfMass);

		// Cylinder and hemispheres share the mass by volume, the radius factor cancels out.
		const Real cylinderWeight = Real(2) * halfLength;
		const Real sphereWeight = Real(4) / Real(3) * radius;
		const Real totalWeight = cylinderWeight + sphereWeight;
		if (totalWeight <= Real(0))
		{
			return inertia;
		}

		const Real cylinderMass = mass * cylinderWeight / totalWeight;
		const Real sphereMass = mass - cylinderMass;
		const Real squaredRadius = radius * radius;
		const Real squaredHalfLength = halfLength * halfLength;

		const Real axialMoment = squaredRadius * (cylinderMass * Real(0.5) + sphereMass * Real(0.4));
		const Real sideMoment =
			cylinderMass * (squaredRadius * Real(0.25) + squaredHalfLength / Real(3)) +
			sphereMass * (squaredRadius * Real(0.4) + squaredHalfLength + Real(0.75) * halfLength * radius);

		inertia += SymmetricMat3{ sideMoment, axialMoment, sideMoment };
		return inertia;
	}

	Real calculateCapsuleVolume(Real halfLength, Real radius) noexcept
	{
		return Constants::PI * radius * radius * (Real(2) * halfLength + Real(4) / Real(3) * radius);
	}

	Real calculateBoxVolume(Real width, Real height, Real depth) noexcept
	{
		return width * height * depth;
	}
}
