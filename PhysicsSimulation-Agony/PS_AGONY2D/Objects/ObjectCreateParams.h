#pragma once
#include "PS_AGONY2D/Geometry/PolygonDecomposition.h"

#include "PS_AGONY2D/Types/Types.h"

#include "PS_AGONY2D/HandleTable.h"

#include <optional>
#include <span>
#include <vector>

namespace PS_AGONY2D
{
	// A concave outline may be split into several convex colliders on the same body.
	struct PolygonColliderCreateResult
	{
		std::vector<ObjectDenseIndex> colliderIndices;
	};
}

namespace PS_AGONY2D::CreateParams
{
	struct Body
	{
		Vec2 position{};
		Vec2 velocity{};
		Real rotation{ 0 };
		Real angularVelocity{ 0 };
		Real mass{ 0 };
		Real inertia{ 0 };
		std::optional<Vec2> centerOfMass = std::nullopt;
		MaterialIndex materialIndex{ 0 };
	};

	// Params for attaching a new collider to an EXISTING body immediately (no standalone colliders).
	struct Collider
	{
		Handle bodyHandle;
		Vec2 localOffset{ 0 };
		Real localRotation{ 0 };
		MaterialIndex materialIndex{ 0 };
	};

	struct CircleCollider
	{
		Collider base;
		Real radius{ 0 };
	};

	struct BoxCollider
	{
		Collider base;
		Vec2 size{ 0 };
	};

	struct PolygonCollider
	{
		Collider base;
		Vec2* localVertices = nullptr;
		size_t verticesCount = 0;
		PhysicsGeometry::ConcaveDecompositionMethod concaveDecompositionMethod = PhysicsGeometry::ConcaveDecompositionMethod::Bayazit;
		PhysicsGeometry::ConvexDecompositionMethod convexDecompositionMethod = PhysicsGeometry::ConvexDecompositionMethod::Fan;
	};

	// If 'localStart' and 'localEnd' are set, they dominate.
	struct CapsuleCollider
	{
		Collider base;
		Real length{ 0 };
		Real radius{ 0 };
		std::optional<Vec2> localStart{};
		std::optional<Vec2> localEnd{};
	};

	struct Circle
	{
		Body base; // Would better to just inherit, but field initializer can't work like this :c. For now.
		Real radius{ 0 };
	};

	struct Box
	{
		Body base;
		Vec2 size{ 0 };
	};

	struct Polygon
	{
		Body base;
		std::span<Vec2> localVertices;
		PhysicsGeometry::ConcaveDecompositionMethod concaveDecompositionMethod = PhysicsGeometry::ConcaveDecompositionMethod::Bayazit;
		PhysicsGeometry::ConvexDecompositionMethod convexDecompositionMethod = PhysicsGeometry::ConvexDecompositionMethod::Fan;
	};

	// If 'start' and 'end' are set, they dominate.
	struct Capsule
	{
		Body base;
		Real length{ 0 };
		Real radius{ 0 };
		std::optional<Vec2> begin{};
		std::optional<Vec2> end{};
	};
}
