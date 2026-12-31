#include "DebugOverlay.h"
#include "PS_AGONY3D/Geometry/PolyhedronBuild.h"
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

		frameUniforms = makeFrameUniforms(frame.camera, renderOptions.lighting);

		const BodyTransformContext transformContext = BodyTransformContext::make(bodies, frame.interpolationAlpha, renderOptions.bodies.interpolation);
		const CullFrustum cull{ frame.camera.getFrustumPlanes(Vec2(-1), Vec2(1), RENDER_DISTANCE) };

		visibleColliders.clear();
		if (renderOptions.colliders.aabbs || renderOptions.colliders.minExtent
			|| renderOptions.colliders.maxExtent || renderOptions.bodies.boundRadius)
		{
			queryVisibleColliders(simulation, frame.camera);
		}

		// The id attachment cannot be blended or overwritten by overlays.
		glDrawBuffers(1, &RenderAttachments::COLOR_DRAW_BUFFER);

		// AABBs are depth tested, everything after is an overlay.
		glEnable(GL_DEPTH_TEST);
		if (renderOptions.colliders.aabbs)
		{
			renderColliderAABBs(visibleColliders);
		}
		renderBroadPhaseAABBs(simulation, frame.camera, renderOptions.broadphaseAABBs);
		glDisable(GL_DEPTH_TEST);

		ConstraintGroupColors constraintColors;
		for (size_t group = 0; group < constraintColors.size(); group++)
		{
			constraintColors[group] = packColor(renderOptions.constraints.groupColors[group]);
		}
		renderConstraints(
			simulation,
			transformContext,
			cull,
			constraintColors,
			renderOptions.constraints.icons ? renderOptions.constraints.iconSize : 0.0f,
			renderOptions.constraints.hiddenLineOpacity
		);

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

		if (renderOptions.contactPoints)
		{
			renderContactPoints(simulation, cull);
		}
	}

	void DebugOverlay::queryVisibleColliders(const Simulation& simulation, Camera3D& camera)
	{
		PROFILE_SCOPE_N("Find colliders for overlay");

		const auto& collisionDetector = simulation.getBroadPhaseCollisionDetector();
		const PS_AGONY3D::BroadPhaseInternal::FrustumQuery query(camera.getFrustumPlanes(Vec2(-1), Vec2(1), RENDER_DISTANCE));

		for (const BvhTreeTypeFlag tree : { BvhTreeTypeFlag::Dynamic, BvhTreeTypeFlag::Static, BvhTreeTypeFlag::Sleeping })
		{
			collisionDetector.queryCollidersInShape(query, tree, visibleColliders);
		}
	}

	void DebugOverlay::renderBroadPhaseAABBs(const Simulation& simulation, Camera3D& camera, const RenderOptions::BroadPhaseAABBs& options)
	{
		PROFILE_SCOPE_N("Broad phase leaf AABBs");

		constexpr std::pair<BvhTreeType, BvhTreeTypeFlag> trees[] = {
			{ BvhTreeType::Dynamic,  BvhTreeTypeFlag::Dynamic },
			{ BvhTreeType::Static,   BvhTreeTypeFlag::Static },
			{ BvhTreeType::Sleeping, BvhTreeTypeFlag::Sleeping }
		};

		const auto& detector = simulation.getBroadPhaseCollisionDetector();
		const PS_AGONY3D::BroadPhaseInternal::FrustumQuery query(camera.getFrustumPlanes(Vec2(-1), Vec2(1), RENDER_DISTANCE));

		for (const auto& [type, flag] : trees)
		{
			if (!options.enabled[size_t(type)])
			{
				continue;
			}

			queriedAABBs.clear();
			detector.queryLeafNodeAABBsInShape(query, flag, queriedAABBs);
			renderLeafAABBs(queriedAABBs, options.colors[size_t(type)]);
		}
	}

	void DebugOverlay::renderObjectPreview(const CreateParams::Sphere& params)
	{
		const Vec3 position = params.base.position;
		const Quat rotation = params.base.rotation;

		sphereInstanceData.assign(1, ShapeRenderer::SphereInstanceData{
			static_cast<float>(position.x), static_cast<float>(position.y), static_cast<float>(position.z),
			static_cast<float>(params.radius),
			static_cast<float>(rotation.x), static_cast<float>(rotation.y), static_cast<float>(rotation.z), static_cast<float>(rotation.w),
			previewColor, 0
			});

		glEnable(GL_DEPTH_TEST);
		shapeRenderer.renderSphereShapes(sphereInstanceData, frameUniforms);
		glDisable(GL_DEPTH_TEST);
	}

	void DebugOverlay::renderObjectPreview(const CreateParams::Box& params)
	{
		const Vec3 position = params.base.position;
		const Quat rotation = params.base.rotation;
		const Vec3 halfExtents = params.size * Real(0.5);

		boxInstanceData.assign(1, ShapeRenderer::BoxInstanceData{
			static_cast<float>(position.x), static_cast<float>(position.y), static_cast<float>(position.z),
			static_cast<float>(halfExtents.x), static_cast<float>(halfExtents.y), static_cast<float>(halfExtents.z),
			static_cast<float>(rotation.x), static_cast<float>(rotation.y), static_cast<float>(rotation.z), static_cast<float>(rotation.w),
			previewColor, 0
			});

		glEnable(GL_DEPTH_TEST);
		shapeRenderer.renderBoxShapes(boxInstanceData, frameUniforms);
		glDisable(GL_DEPTH_TEST);
	}

	void DebugOverlay::renderObjectPreview(const CreateParams::Polyhedron& params)
	{
		const PhysicsGeometry::PolyhedronBuild build = PhysicsGeometry::buildPolyhedron(params.localVertices, Real(0), std::nullopt);
		if (!build.ok())
		{
			return;
		}

		const Quat rotation = params.base.rotation;
		const Vec3 position = params.base.position + rotation * build.trueCenterOfMass;

		polyhedronBatch.clear();
		for (const PhysicsGeometry::HullMesh& piece : build.pieces)
		{
			const PolyhedronGeometry geometry{ piece };
			polyhedronBatch.append(geometry.view(), position, rotation, previewColor, 0);
		}

		glEnable(GL_DEPTH_TEST);
		polyhedronBatch.draw(shapeRenderer, frameUniforms);
		glDisable(GL_DEPTH_TEST);
	}

	void DebugOverlay::renderObjectPreview(const CreateParams::Capsule& params)
	{
		const Vec3 position = params.base.position;
		const Quat rotation = params.base.rotation;

		capsuleInstanceData.assign(1, ShapeRenderer::CapsuleInstanceData{
			static_cast<float>(position.x), static_cast<float>(position.y), static_cast<float>(position.z),
			static_cast<float>(params.radius),
			static_cast<float>(rotation.x), static_cast<float>(rotation.y), static_cast<float>(rotation.z), static_cast<float>(rotation.w),
			static_cast<float>(params.length * Real(0.5)),
			previewColor, 0
			});

		glEnable(GL_DEPTH_TEST);
		shapeRenderer.renderCapsuleShapes(capsuleInstanceData, frameUniforms);
		glDisable(GL_DEPTH_TEST);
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
		total += getVectorMemoryUsage(sphereInstanceData);
		total += getVectorMemoryUsage(boxInstanceData);
		total += getVectorMemoryUsage(capsuleInstanceData);
		total += polyhedronBatch.getMemoryUsage();

		return total;
	}
}
