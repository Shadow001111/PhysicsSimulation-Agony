#pragma once
#include "Common/ContainerUtilities.h"
#include "Common/HandleTable.h"
#include "Common/Types/FloatingPoint.h"
#include "PS_AGONY3D/Objects/SoA/Shapes/PolyhedronSoA.h"

#include <array>
#include <cstdint>
#include <span>

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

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
		SetSphereRadius,
		SetBoxSize,
		SetPolyhedronGeometry,
		SetCapsuleShape,

		DestroyConstraint,

		COUNT
	};

	// Large enough for a scalar, Vec3, Quat (w, x, y, z) or SymmetricMat3.
	using SceneCommandValues = std::array<Real, 6>;

	struct SceneCommand
	{
		SceneCommandType type{};
		Handle handle{};
		SceneCommandValues values{};
		uint32_t index{ 0 }; // Material index, constraint type or pending polyhedron slot.
	};

	// Stores deferred modifications in call order.
	class SceneCommandQueue
	{
		CacheLineAlignedVector<SceneCommand> commands;
		CacheLineAlignedVector<PolyhedronGeometry> pendingPolyhedra;
	public:
		void push(SceneCommandType type, Handle handle, const SceneCommandValues& values = {}, uint32_t index = 0);

		// Validated now (hull of the points within polyhedron limits); false = nothing queued.
		bool pushPolyhedron(Handle collider, std::span<const Vec3> localVertices);
		PolyhedronGeometry& getPendingPolyhedron(uint32_t slot) noexcept { return pendingPolyhedra[slot]; }
		bool empty() const noexcept { return commands.empty(); }

		std::span<const SceneCommand> getCommands() const noexcept { return commands; }

		void clear() noexcept;
	};
}
