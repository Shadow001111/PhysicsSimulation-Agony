#include "DebugOverlay.h"
#include "RenderInternal.h"

#include "Common/Profiling/Profiler.h"

#include <algorithm>
#include <initializer_list>
#include <utility>

namespace PS_AGONY_RENDER
{
	namespace
	{
		constexpr uint32_t previewColor = 0x00FF00;
	}

	void DebugOverlay::render(const FrameContext& frame)
	{
		PROFILE_SCOPE_N("Render debug overlay");

		const Simulation& simulation = frame.simulation;
		const RenderOptions& renderOptions = frame.options;

		bodies = simulation.objects().getBodies();
		colliders = simulation.objects().getColliders();

		viewProjectionMatrix = frame.camera.getProjectionMatrix() * frame.camera.getViewMatrix();

		const BodyTransformContext transformContext = BodyTransformContext::make(bodies, frame.interpolationAlpha, renderOptions.bodies.interpolation);
		const AABB cameraAABB = getCameraBounds(frame.camera);

		visibleColliders.clear();
		if (renderOptions.colliders.aabbs || renderOptions.colliders.minExtent
			|| renderOptions.colliders.maxExtent || renderOptions.bodies.boundRadius)
		{
			queryVisibleColliders(simulation, cameraAABB);
		}

		// The id attachment cannot be blended or overwritten by overlays.
		glDrawBuffers(1, &RenderAttachments::COLOR_DRAW_BUFFER);

		ConstraintGroupColors constraintColors;
		for (size_t group = 0; group < constraintColors.size(); group++)
		{
			constraintColors[group] = packColor(renderOptions.constraints.groupColors[group]);
		}
		renderConstraints(
			simulation,
			transformContext,
			cameraAABB,
			constraintColors,
			renderOptions.constraints.icons ? renderOptions.constraints.iconSize : 0.0f
		);

		if (renderOptions.colliders.aabbs)
		{
			renderColliderAABBs(visibleColliders);
		}
		if (renderOptions.colliders.minExtent)
		{
			renderColliderExtents(visibleColliders, renderOptions.colliders.minExtentColor, colliders.minExtent, transformContext);
		}
		if (renderOptions.colliders.maxExtent)
		{
			renderColliderExtents(visibleColliders, renderOptions.colliders.maxExtentColor, colliders.maxExtent, transformContext);
		}

		if (renderOptions.bodies.boundRadius)
		{
			foundBodies.clear();
			for (const DenseIndex colliderIndex : visibleColliders)
			{
				foundBodies.push_back(colliders.bodyIndex[colliderIndex]);
			}

			std::sort(foundBodies.begin(), foundBodies.end());
			foundBodies.erase(std::unique(foundBodies.begin(), foundBodies.end()), foundBodies.end());

			renderBodyBoundRadiuses(foundBodies, renderOptions.bodies.boundRadiusColor);
		}

		renderBroadPhaseAABBs(simulation, cameraAABB, renderOptions.broadphaseAABBs);

		if (renderOptions.contactPoints)
		{
			renderContactPoints(simulation, cameraAABB);
		}
	}

	void DebugOverlay::queryVisibleColliders(const Simulation& simulation, const AABB& cameraAABB)
	{
		PROFILE_SCOPE_N("Find colliders for overlay");

		const auto& collisionDetector = simulation.getBroadPhaseCollisionDetector();
		const PS_AGONY2D::BroadPhaseInternal::AABBQuery query(cameraAABB);

		for (const BvhTreeTypeFlag tree : { BvhTreeTypeFlag::Dynamic, BvhTreeTypeFlag::Static, BvhTreeTypeFlag::Sleeping })
		{
			collisionDetector.queryCollidersInShape(query, tree, visibleColliders);
		}
	}

	void DebugOverlay::renderBroadPhaseAABBs(const Simulation& simulation, const AABB& cameraAABB, const RenderOptions::BroadPhaseAABBs& options)
	{
		PROFILE_SCOPE_N("Broad phase leaf AABBs");

		constexpr std::pair<BvhTreeType, BvhTreeTypeFlag> trees[] = {
			{ BvhTreeType::Dynamic,  BvhTreeTypeFlag::Dynamic },
			{ BvhTreeType::Static,   BvhTreeTypeFlag::Static },
			{ BvhTreeType::Sleeping, BvhTreeTypeFlag::Sleeping }
		};

		const auto& detector = simulation.getBroadPhaseCollisionDetector();
		const PS_AGONY2D::BroadPhaseInternal::AABBQuery query(cameraAABB);

		for (const auto& [type, flag] : trees)
		{
			if (!options.enabled[size_t(type)]) continue;

			queriedAABBs.clear();
			detector.queryLeafNodeAABBsInShape(query, flag, queriedAABBs);
			renderLeafAABBs(queriedAABBs, options.colors[size_t(type)]);
		}
	}

	const char* DebugOverlay::renderObjectPreview(const void* params, ColliderShapeType type)
	{
		if (params == nullptr) return nullptr;

		if (type == ColliderShapeType::Circle)
		{
			const auto* circleParams = static_cast<const CreateParams::Circle*>(params);

			circleInstanceData.assign(1, ShapeRenderer::CircleInstanceData{
				static_cast<float>(circleParams->base.position.x),
				static_cast<float>(circleParams->base.position.y),
				static_cast<float>(circleParams->base.rotation),
				static_cast<float>(circleParams->radius),
				previewColor, 0
				});

			shapeRenderer.renderCircleShapes(circleInstanceData, viewProjectionMatrix);
		}
		else if (type == ColliderShapeType::Box)
		{
			const auto* boxParams = static_cast<const CreateParams::Box*>(params);

			boxInstanceData.assign(1, ShapeRenderer::BoxInstanceData{
				static_cast<float>(boxParams->base.position.x),
				static_cast<float>(boxParams->base.position.y),
				static_cast<float>(boxParams->base.rotation),
				static_cast<float>(boxParams->size.x * 0.5),
				static_cast<float>(boxParams->size.y * 0.5),
				previewColor, 0
				});

			shapeRenderer.renderBoxShapes(boxInstanceData, viewProjectionMatrix);
		}
		else if (type == ColliderShapeType::Polygon)
		{
			const auto* polyParams = static_cast<const CreateParams::Polygon*>(params);
			if (polyParams->localVertices.data() == nullptr) return nullptr;

			const std::span<const Vec2> src = polyParams->localVertices;
			PolygonPreviewCache& cache = polygonPreviewCache;

			const bool same = cache.valid
				&& cache.concaveMethod == polyParams->concaveDecompositionMethod
				&& cache.convexMethod == polyParams->convexDecompositionMethod
				&& cache.centerOfMass == polyParams->base.centerOfMass
				&& cache.sourceVertices.size() == src.size()
				&& std::equal(src.begin(), src.end(), cache.sourceVertices.begin());

			if (!same)
			{
				// Same pipeline as createPolygon, so preview == result (decomposition, checks, errors).
				const PhysicsGeometry::PolygonBuild build = PhysicsGeometry::buildPolygon(
					src, polyParams->concaveDecompositionMethod, Real(1), polyParams->base.centerOfMass,
					polyParams->convexDecompositionMethod
				);

				cache.valid = true;
				cache.sourceVertices.assign(src.begin(), src.end());
				cache.centerOfMass = polyParams->base.centerOfMass;
				cache.concaveMethod = polyParams->concaveDecompositionMethod;
				cache.convexMethod = polyParams->convexDecompositionMethod;
				cache.error = build.error;
				cache.vertices.clear();
				cache.commands.clear();

				if (build.ok())
				{
					// Pieces are COM-centered; shift back so the preview is drawn in the creator's
					// frame and rotates about its origin, exactly like the created body.
					for (const std::vector<Vec2>& piece : build.pieces)
					{
						cache.commands.push_back({
							static_cast<uint32_t>(piece.size()),
							1,
							static_cast<uint32_t>(cache.vertices.size()),
							static_cast<uint32_t>(cache.commands.size())
							});

						for (const Vec2& v : piece)
						{
							const Vec2 o = v + build.trueCenterOfMass;
							cache.vertices.emplace_back(static_cast<float>(o.x), static_cast<float>(o.y));
						}
					}
				}
			}

			if (cache.error != PhysicsGeometry::PolygonBuildError::None)
			{
				return PhysicsGeometry::polygonBuildErrorMessage(cache.error);
			}

			polygonInstanceData.assign(cache.commands.size(), ShapeRenderer::PolygonInstanceData{
				static_cast<float>(polyParams->base.position.x),
				static_cast<float>(polyParams->base.position.y),
				static_cast<float>(polyParams->base.rotation),
				previewColor, 0
				});

			shapeRenderer.renderPolygonShapes(cache.vertices, polygonInstanceData, cache.commands, viewProjectionMatrix);
		}

		return nullptr;
	}

	size_t DebugOverlay::getMemoryUsage() const noexcept
	{
		size_t total = 0;

		total += getVectorMemoryUsage(visibleColliders);
		total += getVectorMemoryUsage(foundBodies);
		total += getVectorMemoryUsage(queriedAABBs);
		total += getVectorMemoryUsage(simplePointInstanceData);
		total += getVectorMemoryUsage(aabbInstanceData);
		total += getVectorMemoryUsage(lineVertexData);
		total += getVectorMemoryUsage(constraintIconData);
		total += getVectorMemoryUsage(hollowCircleData);
		total += getVectorMemoryUsage(circleInstanceData);
		total += getVectorMemoryUsage(boxInstanceData);
		total += getVectorMemoryUsage(polygonInstanceData);
		total += getVectorMemoryUsage(polygonPreviewCache.sourceVertices);
		total += getVectorMemoryUsage(polygonPreviewCache.vertices);
		total += getVectorMemoryUsage(polygonPreviewCache.commands);

		return total;
	}
}
