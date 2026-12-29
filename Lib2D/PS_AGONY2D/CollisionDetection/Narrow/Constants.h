#pragma once
#include "Common/Types/FloatingPoint.h"

namespace PS_AGONY2D
{
	// Numeric tolerances.
	constexpr Real ZERO_DIVISION_BOUNDARY = 1e-4;
	constexpr Real ZERO_DIVISION_BOUNDARY_SQUARED = 1e-8;
	constexpr Real SAT_EPSILON = 1e-4;

	// Fallback normal for coincident circle centers.
	constexpr Vec2 DEFAULT_NORMAL = { 1, 0 };

	// Threading.
	constexpr size_t PAIRS_PER_WORKER = 3000;
	constexpr size_t LOAD_BALANCING_FACTOR = 4;

	// Manifolds and contact ids.
	constexpr size_t MAX_CONTACTS_PER_MANIFOLD = 2;
	constexpr uint32_t REFERENCE_BODY_TAG = 0x80000000u;

	// Circle-box contact ids: circle center outside the box (region flags).
	constexpr uint32_t BOX_FACE_RIGHT = 1;
	constexpr uint32_t BOX_FACE_LEFT = 2;
	constexpr uint32_t BOX_FACE_TOP = 4;
	constexpr uint32_t BOX_FACE_BOTTOM = 8;

	// Box incident edge ids (box vertex ids), indexed by [useX][sign > 0].
	constexpr uint32_t BOX_INCIDENT_EDGE_IDS[2][2][2] = {
		{ { 1, 2 }, { 0, 3 } },
		{ { 3, 2 }, { 0, 1 } }
	};

	// Capsules.
	constexpr uint32_t CAPSULE_VERTEX_CONTACT_TAG = 0x40000000u; // Polygon vertex vs capsule core contact ids.
	constexpr Real CAPSULE_PARALLEL_SIN_SQUARED = Real(1e-3);    // Below this, capsule axes count as parallel (2 contacts).

	// Contact reuse: a manifold whose colliders barely moved since it was computed is reused as it is.
	//constexpr bool CONTACT_REUSE_PRINT_STATS = false; // Prints the reuse statistics once per narrow phase.
	//constexpr Real CONTACT_REUSE_LINEAR_TOLERANCE = Real(5e-3); // 5 cm.
	//constexpr Real CONTACT_REUSE_LINEAR_TOLERANCE_SQUARED = CONTACT_REUSE_LINEAR_TOLERANCE * CONTACT_REUSE_LINEAR_TOLERANCE;
	//constexpr Real CONTACT_REUSE_ANGULAR_COS_TOLERANCE = 0.99500416527; // Cosine of tolerance. cos(0.1).
	//constexpr Real CONTACT_REUSE_INVALID_POSITION = Real(1e15); // Snapshot position that never passes the linear check.
}