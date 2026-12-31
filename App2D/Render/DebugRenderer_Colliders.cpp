#include "DebugRenderer.h"
#include "RenderInternal.h"

#include "Common/Profiling/Profiler.h"

#include <cmath>

namespace PS_AGONY_RENDER
{
	template<class Fn>
	void DebugRenderer::forEachColliderByGroup(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, Fn&& fn) const
	{
		for (size_t group = 0; group < FoundColliders::groupCount; group++)
		{
			const uint32_t groupColor = groupColors[group];
			const size_t begin = range.groupBegin[group];
			const size_t end = range.groupBegin[group + 1];

			if (group == size_t(BodyGroup::Dynamic) && !quietMask.empty())
			{
				const DenseIndex* ECSTASY_RESTRICT bodyIndexPtr = colliders.bodyIndex;
				const uint8_t* ECSTASY_RESTRICT quietPtr = quietMask.data();

				for (size_t i = begin; i < end; i++)
				{
					const DenseIndex collider = range.colliders[i];
					const DenseIndex body = bodyIndexPtr[collider];
					const DenseIndex dynamicBody = body - dynamicBodyBegin;
					const bool isQuiet = quietPtr[dynamicBody];
					fn(i, collider, isQuiet ? quietColor : groupColor);
				}
			}
			else
			{
				for (size_t i = begin; i < end; i++)
				{
					fn(i, range.colliders[i], groupColor);
				}
			}
		}
	}

	void DebugRenderer::renderColliders(const BodyTransformContext& transformContext, const GroupColors& groupColors)
	{
		PROFILE_SCOPE_N("Render colliders");

		renderCircleColliders(foundColliders.getRange(ColliderShapeType::Circle), groupColors, transformContext);
		renderBoxColliders(foundColliders.getRange(ColliderShapeType::Box), groupColors, transformContext);
		renderCapsuleColliders(foundColliders.getRange(ColliderShapeType::Capsule), groupColors, transformContext);
		renderPolygonColliders(foundColliders.getRange(ColliderShapeType::Polygon), groupColors, transformContext);
	}

	void DebugRenderer::renderCircleColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext)
	{
		const size_t count = range.colliders.size();
		if (count == 0) return;

		circleInstanceData.resize(count);

		const ColliderPlacer placer = ColliderPlacer::make(bodies, colliders, transformContext);
		const Real* ECSTASY_RESTRICT radiusPtr = circles.radius;
		ShapeRenderer::CircleInstanceData* ECSTASY_RESTRICT out = circleInstanceData.data();

		forEachColliderByGroup(range, groupColors, [&](size_t i, DenseIndex collider, uint32_t color)
			{
				const ColliderPlacement p = placer.place(collider);
				out[i] = {
					p.x, p.y, p.rotation,
					static_cast<float>(radiusPtr[p.shapeIndex]),
					color, static_cast<uint32_t>(collider + 1)
				};
			});

		shapeRenderer.renderCircleShapes(circleInstanceData, viewProjectionMatrix);
	}

	void DebugRenderer::renderBoxColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext)
	{
		const size_t count = range.colliders.size();
		if (count == 0) return;

		boxInstanceData.resize(count);

		const ColliderPlacer placer = ColliderPlacer::make(bodies, colliders, transformContext);
		const Real* ECSTASY_RESTRICT halfWidthPtr = boxes.halfWidth;
		const Real* ECSTASY_RESTRICT halfHeightPtr = boxes.halfHeight;
		ShapeRenderer::BoxInstanceData* ECSTASY_RESTRICT out = boxInstanceData.data();

		forEachColliderByGroup(range, groupColors, [&](size_t i, DenseIndex collider, uint32_t color)
			{
				const ColliderPlacement p = placer.place(collider);
				out[i] = {
					p.x, p.y, p.rotation,
					static_cast<float>(halfWidthPtr[p.shapeIndex]),
					static_cast<float>(halfHeightPtr[p.shapeIndex]),
					color, static_cast<uint32_t>(collider + 1)
				};
			});

		shapeRenderer.renderBoxShapes(boxInstanceData, viewProjectionMatrix);
	}

	void DebugRenderer::renderCapsuleColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext)
	{
		const size_t count = range.colliders.size();
		if (count == 0) return;

		boxInstanceData.resize(count);

		const ColliderPlacer placer = ColliderPlacer::make(bodies, colliders, transformContext);
		const Real* ECSTASY_RESTRICT halfLengthPtr = capsules.halfLength;
		const Real* ECSTASY_RESTRICT radiusPtr = capsules.radius;
		ShapeRenderer::BoxInstanceData* ECSTASY_RESTRICT out = boxInstanceData.data();

		forEachColliderByGroup(range, groupColors, [&](size_t i, DenseIndex collider, uint32_t color)
			{
				const ColliderPlacement p = placer.place(collider);
				const float radius = static_cast<float>(radiusPtr[p.shapeIndex]);
				out[i] = {
					p.x, p.y, p.rotation,
					static_cast<float>(halfLengthPtr[p.shapeIndex]) + radius,
					radius,
					color, static_cast<uint32_t>(collider + 1)
				};
			});

		shapeRenderer.renderCapsuleShapes(boxInstanceData, viewProjectionMatrix);
	}

	void DebugRenderer::renderPolygonColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext)
	{
		const size_t count = range.colliders.size();
		if (count == 0) return;

		const ColliderPlacer placer = ColliderPlacer::make(bodies, colliders, transformContext);
		const PolygonGeometry* ECSTASY_RESTRICT geometryPtr = polygons.geometry;

		size_t totalVertices = 0;
		for (const DenseIndex collider : range.colliders)
		{
			totalVertices += geometryPtr[placer.shapeIndex[collider]].size();
		}

		polygonVertexData.resize(totalVertices);
		polygonInstanceData.resize(count);
		polygonDrawCommands.resize(count);

		glm::vec2* ECSTASY_RESTRICT verts = polygonVertexData.data();
		ShapeRenderer::PolygonInstanceData* ECSTASY_RESTRICT instances = polygonInstanceData.data();
		DrawArraysIndirectCommand* ECSTASY_RESTRICT commands = polygonDrawCommands.data();

		uint32_t vertexOffset = 0;

		forEachColliderByGroup(range, groupColors, [&](size_t i, DenseIndex collider, uint32_t color)
			{
				const ColliderPlacement p = placer.place(collider);

				const PolygonGeometry& geometry = geometryPtr[p.shapeIndex];
				const Vec2* ECSTASY_RESTRICT localVerts = geometry.vertices();
				const uint32_t vertCount = static_cast<uint32_t>(geometry.size());

				for (uint32_t v = 0; v < vertCount; v++)
				{
					verts[vertexOffset + v].x = localVerts[v].x;
					verts[vertexOffset + v].y = localVerts[v].y;
				}

				instances[i] = { p.x, p.y, p.rotation, color, static_cast<uint32_t>(collider + 1) };
				commands[i] = { vertCount, 1, vertexOffset, 0 };

				vertexOffset += vertCount;
			});

		shapeRenderer.renderPolygonShapes(polygonVertexData, polygonInstanceData, polygonDrawCommands, viewProjectionMatrix);
	}
}
