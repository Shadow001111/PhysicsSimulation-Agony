#pragma once
#include "PS_AGONY2D/Objects/AllObjectSoA.h"
#include "PS_AGONY2D/Types/Types.h"

#include <cstdint>
#include <span>
#include <vector>

namespace PS_AGONY2D
{
	// Body commands must stay before SetColliderLocalOffset (used to route resolution).
	enum class SceneCommandType : uint8_t
	{
		DestroyBody,
		SetBodyPosition,
		SetBodyRotation,
		SetBodyVelocity,
		SetBodyAngularVelocity,
		SetBodyMass,
		SetBodyInertia,
		SetBodyLocalCenterOfMass,
		RecomputeBodyInertia,
		SetBodyMassFromDensity,

		DestroyCollider,
		SetColliderLocalOffset,
		SetColliderLocalRotation,
		SetColliderMaterial,
		SetCircleRadius,
		SetBoxSize,
		SetCapsuleShape,
		SetPolygonGeometry,

		DestroyConstraint,

		COUNT
	};

	struct SceneCommand
	{
		SceneCommandType type{};
		Handle handle{};
		Real valueX{ 0 };
		Real valueY{ 0 };
		uint32_t index{ 0 }; // Material index, constraint type or pending polygon slot.
	};

	// Stores deferred modifications in call order.
	class SceneCommandQueue
	{
		CacheLineAlignedVector<SceneCommand> commands;
		CacheLineAlignedVector<PolygonGeometry> pendingPolygons;
	public:
		void push(SceneCommandType type, Handle handle, Real valueX = 0, Real valueY = 0, uint32_t index = 0);

		// Validated now (>= 3 vertices, simple, convex, <= MAX_POLYGON_VERTEX_COUNT after cleanup); false = nothing queued.
		bool pushPolygon(Handle collider, std::span<const Vec2> localVertices);

		bool empty() const noexcept { return commands.empty(); }

		std::span<const SceneCommand> getCommands() const noexcept { return commands; }

		PolygonGeometry& getPendingPolygon(uint32_t slot) noexcept { return pendingPolygons[slot]; }

		void clear() noexcept;
	};
}
