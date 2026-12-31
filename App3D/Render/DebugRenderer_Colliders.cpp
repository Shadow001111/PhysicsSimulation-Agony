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
			const bool hasQuietTint = group == size_t(BodyGroup::Dynamic) && !quietMask.empty();

			for (size_t index = begin; index < end; index++)
			{
				const DenseIndex collider = range.colliders[index];
				const bool isQuiet = hasQuietTint && quietMask[colliders.bodyIndex[collider] - dynamicBodyBegin];
				fn(index, collider, isQuiet ? quietColor : groupColor);
			}
		}
	}

	void DebugRenderer::renderColliders(const BodyTransformContext& transformContext, const GroupColors& groupColors)
	{
		PROFILE_SCOPE_N("Render colliders");

		renderSphereColliders(foundColliders.getRange(ColliderShapeType::Sphere), groupColors, transformContext);
		renderBoxColliders(foundColliders.getRange(ColliderShapeType::Box), groupColors, transformContext);
		renderPolyhedronColliders(foundColliders.getRange(ColliderShapeType::Polyhedron), groupColors, transformContext);
		renderCapsuleColliders(foundColliders.getRange(ColliderShapeType::Capsule), groupColors, transformContext);
	}

	void DebugRenderer::renderSphereColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext)
	{
		if (range.colliders.empty())
		{
			return;
		}

		sphereInstanceData.resize(range.colliders.size());

		const ColliderPlacer placer = ColliderPlacer::make(colliders, transformContext);
		const Real* ECSTASY_RESTRICT radiusPtr = spheres.radius;
		ShapeRenderer::SphereInstanceData* ECSTASY_RESTRICT output = sphereInstanceData.data();

		forEachColliderByGroup(range, groupColors, [&](size_t index, DenseIndex collider, uint32_t color)
			{
				const ColliderPlacement placement = placer.place(collider);
				output[index] = {
					static_cast<float>(placement.position.x),
					static_cast<float>(placement.position.y),
					static_cast<float>(placement.position.z),
					static_cast<float>(radiusPtr[placement.shapeIndex]),
					static_cast<float>(placement.rotation.x),
					static_cast<float>(placement.rotation.y),
					static_cast<float>(placement.rotation.z),
					static_cast<float>(placement.rotation.w),
					color, static_cast<uint32_t>(collider + 1)
				};
			});

		shapeRenderer.renderSphereShapes(sphereInstanceData, frameUniforms);
	}

	void DebugRenderer::renderBoxColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext)
	{
		if (range.colliders.empty())
		{
			return;
		}

		boxInstanceData.resize(range.colliders.size());

		const ColliderPlacer placer = ColliderPlacer::make(colliders, transformContext);
		const Real* ECSTASY_RESTRICT halfWidthPtr = boxes.halfWidth;
		const Real* ECSTASY_RESTRICT halfHeightPtr = boxes.halfHeight;
		const Real* ECSTASY_RESTRICT halfDepthPtr = boxes.halfDepth;
		ShapeRenderer::BoxInstanceData* ECSTASY_RESTRICT output = boxInstanceData.data();

		forEachColliderByGroup(range, groupColors, [&](size_t index, DenseIndex collider, uint32_t color)
			{
				const ColliderPlacement placement = placer.place(collider);
				output[index] = {
					static_cast<float>(placement.position.x),
					static_cast<float>(placement.position.y),
					static_cast<float>(placement.position.z),
					static_cast<float>(halfWidthPtr[placement.shapeIndex]),
					static_cast<float>(halfHeightPtr[placement.shapeIndex]),
					static_cast<float>(halfDepthPtr[placement.shapeIndex]),
					static_cast<float>(placement.rotation.x),
					static_cast<float>(placement.rotation.y),
					static_cast<float>(placement.rotation.z),
					static_cast<float>(placement.rotation.w),
					color, static_cast<uint32_t>(collider + 1)
				};
			});

		shapeRenderer.renderBoxShapes(boxInstanceData, frameUniforms);
	}

	void DebugRenderer::renderPolyhedronColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext)
	{
		if (range.colliders.empty())
		{
			return;
		}

		polyhedronBatch.clear();

		const ColliderPlacer placer = ColliderPlacer::make(colliders, transformContext);
		const PolyhedronGeometry* ECSTASY_RESTRICT geometryPtr = polyhedra.geometry;

		forEachColliderByGroup(range, groupColors, [&](size_t, DenseIndex collider, uint32_t color)
			{
				const ColliderPlacement placement = placer.place(collider);
				polyhedronBatch.append(
					geometryPtr[placement.shapeIndex].view(), placement.position, placement.rotation,
					color, static_cast<uint32_t>(collider + 1)
				);
			});

		polyhedronBatch.draw(shapeRenderer, frameUniforms);
	}

	void DebugRenderer::renderCapsuleColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext)
	{
		if (range.colliders.empty())
		{
			return;
		}

		capsuleInstanceData.resize(range.colliders.size());

		const ColliderPlacer placer = ColliderPlacer::make(colliders, transformContext);
		const Real* ECSTASY_RESTRICT halfLengthPtr = capsules.halfLength;
		const Real* ECSTASY_RESTRICT radiusPtr = capsules.radius;
		ShapeRenderer::CapsuleInstanceData* ECSTASY_RESTRICT output = capsuleInstanceData.data();

		forEachColliderByGroup(range, groupColors, [&](size_t index, DenseIndex collider, uint32_t color)
			{
				const ColliderPlacement placement = placer.place(collider);
				output[index] = {
					static_cast<float>(placement.position.x),
					static_cast<float>(placement.position.y),
					static_cast<float>(placement.position.z),
					static_cast<float>(radiusPtr[placement.shapeIndex]),
					static_cast<float>(placement.rotation.x),
					static_cast<float>(placement.rotation.y),
					static_cast<float>(placement.rotation.z),
					static_cast<float>(placement.rotation.w),
					static_cast<float>(halfLengthPtr[placement.shapeIndex]),
					color, static_cast<uint32_t>(collider + 1)
				};
			});

		shapeRenderer.renderCapsuleShapes(capsuleInstanceData, frameUniforms);
	}
}
