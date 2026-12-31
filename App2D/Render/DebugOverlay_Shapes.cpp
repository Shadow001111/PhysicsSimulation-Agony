#include "DebugOverlay.h"
#include "RenderInternal.h"

#include <cmath>

namespace PS_AGONY_RENDER
{
	void DebugOverlay::renderColliderAABBs(std::span<const DenseIndex> givenColliders)
	{
		const size_t count = givenColliders.size();
		if (count == 0) return;

		aabbInstanceData.resize(count);

		const Real* ECSTASY_RESTRICT minXPtr = colliders.aabbMinX;
		const Real* ECSTASY_RESTRICT minYPtr = colliders.aabbMinY;
		const Real* ECSTASY_RESTRICT maxXPtr = colliders.aabbMaxX;
		const Real* ECSTASY_RESTRICT maxYPtr = colliders.aabbMaxY;

		for (size_t i = 0; i < count; i++)
		{
			const DenseIndex collider = givenColliders[i];
			aabbInstanceData[i] = {
				.minX = static_cast<float>(minXPtr[collider]),
				.maxX = static_cast<float>(maxXPtr[collider]),
				.minY = static_cast<float>(minYPtr[collider]),
				.maxY = static_cast<float>(maxYPtr[collider])
			};
		}

		shapeRenderer.renderAABBShapes(aabbInstanceData, { 1.0f, 0.0f, 0.0f }, viewProjectionMatrix);
	}

	void DebugOverlay::renderLeafAABBs(std::span<const AABB> aabbs, const glm::vec3& color)
	{
		if (aabbs.empty()) return;

		aabbInstanceData.resize(aabbs.size());

		for (size_t i = 0; i < aabbs.size(); i++)
		{
			aabbInstanceData[i] = {
				.minX = static_cast<float>(aabbs[i].minX),
				.maxX = static_cast<float>(aabbs[i].maxX),
				.minY = static_cast<float>(aabbs[i].minY),
				.maxY = static_cast<float>(aabbs[i].maxY)
			};
		}

		shapeRenderer.renderAABBShapes(aabbInstanceData, color, viewProjectionMatrix);
	}

	void DebugOverlay::renderContactPoints(const Simulation& simulation, const AABB& cameraAABB)
	{
		const auto& collisionData = simulation.getBodyCollisionData();
		if (collisionData.size() == 0) return;

		const CullRect cull(cameraAABB);

		simplePointInstanceData.clear();

		for (const auto& collData : collisionData)
		{
			for (size_t j = 0; j < collData.contactCount; j++)
			{
				const auto& contact = collData.contactPoints[j];

				const float x = static_cast<float>(contact.x);
				const float y = static_cast<float>(contact.y);
				if (!cull.contains(x, y)) continue;

				simplePointInstanceData.push_back({ x, y, 0.05f, idToHexColor(collData.contactIds[j]), 0 });
			}
		}

		shapeRenderer.renderSimplePointCircles(simplePointInstanceData, viewProjectionMatrix);
	}

	void DebugOverlay::renderColliderExtents(
		std::span<const DenseIndex> givenColliders,
		const glm::vec3& color,
		const Real* extentPtr,
		const BodyTransformContext& transformContext
	)
	{
		const size_t count = givenColliders.size();
		if (count == 0) return;

		hollowCircleData.resize(count);

		const ColliderPlacer placer = ColliderPlacer::make(bodies, colliders, transformContext);
		const uint32_t packedColor = packColor(color);

		ShapeRenderer::HollowCircleInstanceData* ECSTASY_RESTRICT out = hollowCircleData.data();

		for (size_t i = 0; i < count; i++)
		{
			const DenseIndex collider = givenColliders[i];
			const ColliderPlacement p = placer.place(collider);
			const float extent = static_cast<float>(extentPtr[collider]);

			out[i] = { p.x, p.y, extent, std::fmax(0.0f, extent - 0.05f), packedColor, 0 };
		}

		shapeRenderer.renderHollowCircleShapes(hollowCircleData, viewProjectionMatrix);
	}

	// TODO: Move to separate file for bodies only.
	void DebugOverlay::renderBodyBoundRadiuses(std::span<const DenseIndex> givenBodies, const glm::vec3& color)
	{
		const size_t count = givenBodies.size();
		if (count == 0) return;

		hollowCircleData.resize(count);

		const uint32_t packedColor = packColor(color);

		const Vec2* ECSTASY_RESTRICT positionPtr = bodies.com;
		const Real* ECSTASY_RESTRICT boundRadiusPtr = bodies.boundRadius;

		ShapeRenderer::HollowCircleInstanceData* ECSTASY_RESTRICT out = hollowCircleData.data();

		for (size_t i = 0; i < count; i++)
		{
			const DenseIndex body = givenBodies[i];

			const float x = static_cast<float>(positionPtr[body].x);
			const float y = static_cast<float>(positionPtr[body].y);
			const float radius = static_cast<float>(boundRadiusPtr[body]);

			out[i] = { x, y, radius, std::fmax(0.0f, radius - 0.05f), packedColor, 0 };
		}

		shapeRenderer.renderHollowCircleShapes(hollowCircleData, viewProjectionMatrix);
	}
}
