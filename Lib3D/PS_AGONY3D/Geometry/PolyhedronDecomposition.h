#pragma once
#include "PS_AGONY3D/Types/SymmetricMat3.h"

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace PS_AGONY3D::PhysicsGeometry
{
	using namespace PS_AGONY_COMMON;

	// Convex polyhedron under construction. Faces are CCW seen from outside.
	struct HullMesh
	{
		std::vector<Vec3> vertices;
		std::vector<std::vector<uint32_t>> faces;
	};

	// Convex hull with coplanar triangles merged into polygonal faces. std::nullopt for flat or degenerate point sets.
	std::optional<HullMesh> buildConvexHull(std::span<const Vec3> points);

	bool isWithinPolyhedronLimits(const HullMesh& hull) noexcept;

	// Cuts the hull by planes until every piece is within limits. Empty on failure.
	std::vector<HullMesh> limitConvexHull(HullMesh hull);
}
