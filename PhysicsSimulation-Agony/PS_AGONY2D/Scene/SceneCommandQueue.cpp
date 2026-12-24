#include "SceneCommandQueue.h"

#include "PS_AGONY2D/Geometry/PhysicsGeometry.h"
#include "PS_AGONY2D/Geometry/PolygonDecomposition.h"

#include "PS_AGONY2D/Limits.h"

namespace PS_AGONY2D
{
    void SceneCommandQueue::push(SceneCommandType type, Handle handle, Real valueX, Real valueY, uint32_t index)
    {
        SceneCommand command;
        command.type = type;
        command.handle = handle;
        command.valueX = valueX;
        command.valueY = valueY;
        command.index = index;
        commands.push_back(command);
    }

    bool SceneCommandQueue::pushPolygon(Handle collider, std::span<const Vec2> localVertices)
    {
        if (localVertices.size() < MIN_POLYGON_VERTEX_COUNT) return false;

        std::optional<std::vector<Vec2>> outline = PhysicsGeometry::preparePolygonOutline(localVertices);

        if (!outline) return false;
        if (outline->size() > MAX_POLYGON_VERTEX_COUNT) return false;
        if (!PhysicsGeometry::isConvexPolygon(*outline)) return false;

        const uint32_t slot = static_cast<uint32_t>(pendingPolygons.size());
        pendingPolygons.emplace_back(std::move(*outline));
        push(SceneCommandType::SetPolygonGeometry, collider, 0, 0, slot);
        return true;
    }

    void SceneCommandQueue::clear() noexcept
    {
        commands.clear();
        pendingPolygons.clear();
    }
}
