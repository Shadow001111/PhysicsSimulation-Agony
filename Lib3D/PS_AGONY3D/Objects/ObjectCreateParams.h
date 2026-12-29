#pragma once
#include "PS_AGONY3D/Types/SymmetricMat3.h"

#include "Common/HandleTable.h"

#include <optional>
#include <span>
#include <vector>

namespace PS_AGONY3D
{
	// A hull over the limits is split into several convex colliders on the same body.
	struct PolyhedronColliderCreateResult
	{
		std::vector<DenseIndex> colliderIndices;
	};
}

namespace PS_AGONY3D::CreateParams
{
	struct Body
	{
		Vec3 position{ 0 };
		Vec3 velocity{ 0 };
		Quat rotation{ 1, 0, 0, 0 };
		Vec3 angularVelocity{ 0 };
		Real mass{ 0 };
		SymmetricMat3 inertia{};
		std::optional<Vec3> centerOfMass = std::nullopt;
		MaterialIndex materialIndex{ 0 };
	};

	// Params for attaching a new collider to an existing body.
	struct Collider
	{
		Handle bodyHandle;
		Vec3 localOffset{ 0 };
		Quat localRotation{ 1, 0, 0, 0 };
		MaterialIndex materialIndex{ 0 };
	};

	struct SphereCollider
	{
		Collider base;
		Real radius{ 0 };
	};

	struct BoxCollider
	{
		Collider base;
		Vec3 size{ 0 };
	};

	struct PolyhedronCollider
	{
		Collider base;
		const Vec3* localVertices = nullptr;
		size_t verticesCount = 0;
	};

	// The capsule axis is local +Y. 'length' is the distance between the cap centers.
	struct CapsuleCollider
	{
		Collider base;
		Real length{ 0 };
		Real radius{ 0 };
		// When both are set, they define length, local offset and local rotation.
		std::optional<Vec3> localStart{};
		std::optional<Vec3> localEnd{};
	};

	struct Sphere
	{
		Body base;
		Real radius{ 0 };
	};

	struct Box
	{
		Body base;
		Vec3 size{ 0 };
	};

	struct Polyhedron
	{
		Body base;
		std::span<const Vec3> localVertices;
	};

	struct Capsule
	{
		Body base;
		Real length{ 0 };
		Real radius{ 0 };
		// World space. When both are set, they define length, position and rotation.
		std::optional<Vec3> begin{};
		std::optional<Vec3> end{};
	};
}
