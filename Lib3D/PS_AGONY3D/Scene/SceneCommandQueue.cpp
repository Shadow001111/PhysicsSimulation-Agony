#include "SceneCommandQueue.h"

namespace PS_AGONY3D
{
	void SceneCommandQueue::push(SceneCommandType type, Handle handle, const SceneCommandValues& values, uint32_t index)
	{
		commands.push_back({ type, handle, values, index });
	}

	bool SceneCommandQueue::pushPolyhedron(Handle collider, std::span<const Vec3> localVertices)
	{
		const std::optional<PhysicsGeometry::HullMesh> hull = PhysicsGeometry::buildConvexHull(localVertices);
		if (!hull || !PhysicsGeometry::isWithinPolyhedronLimits(*hull)) return false;

		const uint32_t slot = static_cast<uint32_t>(pendingPolyhedra.size());
		pendingPolyhedra.emplace_back(*hull);
		push(SceneCommandType::SetPolyhedronGeometry, collider, {}, slot);
		return true;
	}

	void SceneCommandQueue::clear() noexcept
	{
		commands.clear();
		pendingPolyhedra.clear();
	}
}
