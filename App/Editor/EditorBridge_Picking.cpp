#include "EditorBridge.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace PS_AGONY_EDITOR::Bridge
{
	namespace
	{
		// Point is in the collider's local frame. Polygons are convex, normals are outward and unit length.
		bool containsLocalPoint(const ColliderInfo& collider, Real localX, Real localY, Real tolerance)
		{
			switch (collider.shapeType)
			{
			case ColliderShapeType::Circle:
			{
				const Real reach = collider.radius + tolerance;
				return localX * localX + localY * localY <= reach * reach;
			}
			case ColliderShapeType::Box:
			{
				return std::fabs(localX) <= collider.halfExtents.x + tolerance
					&& std::fabs(localY) <= collider.halfExtents.y + tolerance;
			}
			case ColliderShapeType::Capsule:
			{
				const Real axisX = std::clamp(localX, -collider.halfLength, collider.halfLength);
				const Real reach = collider.radius + tolerance;
				return (localX - axisX) * (localX - axisX) + localY * localY <= reach * reach;
			}
			case ColliderShapeType::Polygon:
			{
				if (collider.polygon == nullptr) return false;

				const Vec2* vertices = collider.polygon->vertices();
				const Vec2* normals = collider.polygon->normals();
				const size_t count = collider.polygon->size();

				Real maxSeparation = std::numeric_limits<Real>::lowest();
				for (size_t i = 0; i < count; i++)
				{
					const Real separation = normals[i].x * (localX - vertices[i].x) + normals[i].y * (localY - vertices[i].y);
					maxSeparation = std::fmax(maxSeparation, separation);
				}
				return maxSeparation <= tolerance;
			}
			default:
				return true;
			}
		}
	}

	std::optional<PickResult> pickCollider(Simulation& sim, Vec2 point, Real tolerance, QueryScratch& scratch)
	{
		scratch.found.clear();
		sim.getBroadPhaseCollisionDetector().queryCollidersInShape(
			BroadPhaseInternal::CircleQuery(point, tolerance),
			BroadPhaseInternal::BvhTreeTypeFlag::All,
			scratch.found);

		ObjectAPI& objects = sim.objects();
		const ColliderSoAViewer colliders = objects.getColliders();

		Real bestArea = std::numeric_limits<Real>::max();
		ObjectDenseIndex bestIndex = Handle::NULL_DENSE_INDEX;

		for (const ObjectDenseIndex colliderIndex : scratch.found)
		{
			const auto info = objects.getColliderDataH(objects.getColliderHandle(colliderIndex));
			if (!info) continue;

			const Real deltaX = point.x - colliders.worldPosX[colliderIndex];
			const Real deltaY = point.y - colliders.worldPosY[colliderIndex];
			const Real rotationCos = colliders.worldRotationCos[colliderIndex];
			const Real rotationSin = colliders.worldRotationSin[colliderIndex];
			const Real localX = deltaX * rotationCos + deltaY * rotationSin;
			const Real localY = -deltaX * rotationSin + deltaY * rotationCos;
			if (!containsLocalPoint(*info, localX, localY, tolerance)) continue;

			const Real area = (colliders.aabbMaxX[colliderIndex] - colliders.aabbMinX[colliderIndex])
				* (colliders.aabbMaxY[colliderIndex] - colliders.aabbMinY[colliderIndex]);
			if (area < bestArea)
			{
				bestArea = area;
				bestIndex = colliderIndex;
			}
		}

		if (bestIndex == Handle::NULL_DENSE_INDEX) return std::nullopt;
		return PickResult{ objects.getBodyHandle(colliders.bodyIndex[bestIndex]), objects.getColliderHandle(bestIndex) };
	}

	void queryBodiesInBox(Simulation& sim, const AABB& box, QueryScratch& scratch, std::vector<Handle>& out)
	{
		scratch.found.clear();
		sim.getBroadPhaseCollisionDetector().queryCollidersInShape(
			BroadPhaseInternal::AABBQuery(box),
			BroadPhaseInternal::BvhTreeTypeFlag::All,
			scratch.found);

		ObjectAPI& objects = sim.objects();
		const ColliderSoAViewer colliders = objects.getColliders();

		out.clear();
		for (const ObjectDenseIndex colliderIndex : scratch.found)
		{
			out.push_back(objects.getBodyHandle(colliders.bodyIndex[colliderIndex]));
		}
	}
}
