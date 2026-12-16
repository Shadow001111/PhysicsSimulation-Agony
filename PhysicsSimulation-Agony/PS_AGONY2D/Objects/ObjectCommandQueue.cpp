#include "ObjectCommandQueue.h"

#include "PS_AGONY2D/Geometry/PhysicsGeometry.h"

#include "PS_AGONY2D/Limits.h"

#include <optional>

namespace PS_AGONY2D
{
    void ObjectCommandQueue::push(ObjectCommandType type, Handle handle, Real valueX, Real valueY, uint32_t index)
    {
        ObjectCommand command;
        command.type = type;
        command.handle = handle;
        command.valueX = valueX;
        command.valueY = valueY;
        command.index = index;
        commands.push_back(command);
    }

    bool ObjectCommandQueue::pushPolygon(Handle collider, std::span<const Vec2> localVertices)
    {
        if (localVertices.size() < 3) return false;

        std::optional<std::vector<Vec2>> outline = PhysicsGeometry::preparePolygonOutline(localVertices);
        if (!outline) return false;
        if (outline->size() > MAX_POLYGON_VERTEX_COUNT) return false;
        if (!PhysicsGeometry::isConvexPolygon(*outline)) return false;

        const uint32_t slot = static_cast<uint32_t>(pendingPolygons.size());
        pendingPolygons.emplace_back(std::move(*outline));
        push(ObjectCommandType::SetPolygonGeometry, collider, 0, 0, slot);
        return true;
    }

    bool ObjectCommandQueue::empty() const noexcept
    {
        return commands.empty();
    }

    const std::vector<ObjectCommand>& ObjectCommandQueue::getCommands() const noexcept
    {
        return commands;
    }

    PolygonGeometry& ObjectCommandQueue::getPendingPolygon(uint32_t slot) noexcept
    {
        return pendingPolygons[slot];
    }

    void ObjectCommandQueue::clear() noexcept
    {
        commands.clear();
        pendingPolygons.clear();
    }
}
