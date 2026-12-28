#pragma once
#include "PhysicsGeometry.h"
#include "PolyhedronDecomposition.h"

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace PS_AGONY3D::PhysicsGeometry
{
	enum class PolyhedronBuildError : uint8_t
	{
		None,
		TooFewVertices,
		InvalidHull,          // Flat or degenerate.
		DecompositionFailed
	};

	const char* polyhedronBuildErrorMessage(PolyhedronBuildError error) noexcept;

	// Single source of truth for turning user points into a body-ready polyhedron.
	// Shared by SceneEditor::createPolyhedron and the creator preview.
	struct PolyhedronBuild
	{
		std::vector<HullMesh> pieces;       // Convex pieces within limits, shifted so the true COM is the origin.
		Vec3 trueCenterOfMass = Vec3(0);    // In the caller's original vertex frame.
		Vec3 neededCenterOfMass = Vec3(0);  // Requested pivot relative to true COM.
		SymmetricMat3 inertia{};            // About the needed pivot.
		PolyhedronBuildError error = PolyhedronBuildError::None;

		bool ok() const noexcept { return error == PolyhedronBuildError::None; }
	};

	PolyhedronBuild buildPolyhedron(
		std::span<const Vec3> vertices,
		Real mass,
		std::optional<Vec3> centerOfMass
	);
}
