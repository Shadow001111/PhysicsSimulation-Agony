#include "SimulationRenderer.h"
#include "PS_AGONY3D/Geometry/PolyhedronBuild.h"
#include "SimulationRenderer_Internal.h"

#include "Common/Profiling/Profiler.h"

#include <algorithm>
#include <utility>

namespace PS_AGONY_RENDER
{
	namespace
	{
		constexpr uint32_t previewColor = 0x00FF00;
	}

	void SimulationRenderer::init()
	{
		shapeRenderer.init();
	}

	void SimulationRenderer::updateFrameUniforms()
	{
		const Mat4 view = camera.getViewMatrix();
		const Mat4 projection = camera.getProjectionMatrix();

		frameUniforms.view = glm::mat4(view);
		frameUniforms.viewProjection = glm::mat4(projection * view);
		frameUniforms.projectionScale = glm::vec2(projection[0][0], projection[1][1]);
		frameUniforms.cameraRight = glm::vec3(camera.getRight());
		frameUniforms.cameraUp = glm::vec3(camera.getUp());
		frameUniforms.nearPlane = static_cast<float>(camera.nearPlane);
	}

	void SimulationRenderer::renderSimulation(
		const Simulation& simulation,
		Real simRenderAlpha,
		const RenderOptions& renderOptions,
		GLuint idTextureID
	)
	{
		PROFILE_SCOPE_N("Render simulation");

		bodies = simulation.objects().getBodies();
		colliders = simulation.objects().getColliders();
		spheres = simulation.objects().getSpheres();
		boxes = simulation.objects().getBoxes();
		polyhedra = simulation.objects().getPolyhedra();
		capsules = simulation.objects().getCapsules();

		updateFrameUniforms();

		const RenderOptions::Lighting& lighting = renderOptions.lighting;
		frameUniforms.lighting = {
			glm::dot(lighting.direction, lighting.direction) > 0.0f ? glm::normalize(lighting.direction) : glm::vec3(0.0f, 1.0f, 0.0f),
			lighting.strength
		};

		const BodyTransformContext transformContext = BodyTransformContext::make(bodies, simRenderAlpha, renderOptions.bodies.interpolation);
		const CullFrustum cull{ camera.getFrustumPlanes(Vec2(-1), Vec2(1), RENDER_DISTANCE) };

		queryCollidersForRender(simulation);

		GroupColors groupColors;
		for (size_t group = 0; group < FoundColliders::groupCount; group++)
		{
			groupColors[group] = packColor(renderOptions.bodies.groupColors[group]);
		}

		if (renderOptions.bodies.quietMask)
		{
			simulation.getQuietMask(quietMask);
			dynamicBodyBegin = simulation.objects().getBodyRange(BodyGroup::Dynamic).begin;
			quietColor = packColor(renderOptions.bodies.quietColor);
		}
		else
		{
			quietMask.clear();
		}

		renderColliders(transformContext, groupColors);

		// Color-only from here: avoids a feedback loop when sampling the id texture.
		glDrawBuffers(1, &RenderAttachments::COLOR_DRAW_BUFFER);

		// AABBs are depth tested, everything after is an overlay.
		if (renderOptions.colliders.aabbs)
		{
			renderColliderAABBs(foundColliders.raw);
		}
		renderBroadPhaseAABBs(simulation, renderOptions.broadphaseAABBs);

		glDisable(GL_DEPTH_TEST);

		if (renderOptions.colliders.outline)
		{
			shapeRenderer.renderOutlines(idTextureID, renderOptions.colliders.outlineColor);
		}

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
			renderColliderExtents(foundColliders.raw, renderOptions.colliders.minExtentColor, colliders.minExtent, transformContext);
		}
		if (renderOptions.colliders.maxExtent)
		{
			renderColliderExtents(foundColliders.raw, renderOptions.colliders.maxExtentColor, colliders.maxExtent, transformContext);
		}

		if (renderOptions.bodies.boundRadius)
		{
			foundBodies.clear();
			for (const DenseIndex colliderIndex : foundColliders.raw)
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

	void SimulationRenderer::renderBroadPhaseAABBs(const Simulation& simulation, const RenderOptions::BroadPhaseAABBs& options)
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

	void SimulationRenderer::renderObjectPreview(const CreateParams::Sphere& params)
	{
		updateFrameUniforms();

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

	void SimulationRenderer::renderObjectPreview(const CreateParams::Box& params)
	{
		updateFrameUniforms();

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

	void SimulationRenderer::renderObjectPreview(const CreateParams::Polyhedron& params)
	{
		const PhysicsGeometry::PolyhedronBuild build = PhysicsGeometry::buildPolyhedron(params.localVertices, Real(0), std::nullopt);
		if (!build.ok())
		{
			return;
		}

		updateFrameUniforms();

		const Quat rotation = params.base.rotation;
		const Vec3 position = params.base.position + rotation * build.trueCenterOfMass;

		clearPolyhedronData();
		for (const PhysicsGeometry::HullMesh& piece : build.pieces)
		{
			const PolyhedronGeometry geometry{ piece };
			appendPolyhedron(geometry.view(), position, rotation, previewColor, 0);
		}

		glEnable(GL_DEPTH_TEST);
		drawPolyhedra();
		glDisable(GL_DEPTH_TEST);
	}

	void SimulationRenderer::renderObjectPreview(const CreateParams::Capsule& params)
	{
		updateFrameUniforms();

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

	void SimulationRenderer::FoundColliders::build(const ColliderSoAViewer& colliders)
	{
		const size_t n = raw.size();
		shapes.resize(n);
		sorted.resize(n);
		offsets.fill(0);

		// Count per bin and cache shape.
		for (size_t g = 0; g < groupCount; g++)
		{
			for (size_t i = groupBegin[g]; i < groupBegin[g + 1]; i++)
			{
				const size_t shape = size_t(colliders.shapeType[raw[i]]);
				shapes[i] = static_cast<uint8_t>(shape);
				offsets[shape * groupCount + g + 1]++;
			}
		}

		for (size_t b = 0; b < binCount; b++)
		{
			offsets[b + 1] += offsets[b];
		}

		// Scatter.
		std::array<uint32_t, binCount> cursor;
		std::copy_n(offsets.begin(), binCount, cursor.begin());

		for (size_t g = 0; g < groupCount; g++)
		{
			for (size_t i = groupBegin[g]; i < groupBegin[g + 1]; i++)
			{
				sorted[cursor[size_t(shapes[i]) * groupCount + g]++] = raw[i];
			}
		}
	}

	void SimulationRenderer::queryCollidersForRender(const Simulation& simulation)
	{
		PROFILE_SCOPE_N("Find colliders for render");

		const auto& collisionDetector = simulation.getBroadPhaseCollisionDetector();
		const PS_AGONY3D::BroadPhaseInternal::FrustumQuery query(camera.getFrustumPlanes(Vec2(-1), Vec2(1), RENDER_DISTANCE));

		BvhTreeTypeFlag groupTree[FoundColliders::groupCount];
		groupTree[size_t(BodyGroup::Dynamic)] = BvhTreeTypeFlag::Dynamic;
		groupTree[size_t(BodyGroup::Static)] = BvhTreeTypeFlag::Static;
		groupTree[size_t(BodyGroup::Sleeping)] = BvhTreeTypeFlag::Sleeping;

		foundColliders.raw.clear();
		for (size_t group = 0; group < FoundColliders::groupCount; group++)
		{
			foundColliders.groupBegin[group] = static_cast<uint32_t>(foundColliders.raw.size());
			collisionDetector.queryCollidersInShape(query, groupTree[group], foundColliders.raw);
		}
		foundColliders.groupBegin[FoundColliders::groupCount] = static_cast<uint32_t>(foundColliders.raw.size());

		foundColliders.build(colliders);
	}

	size_t SimulationRenderer::getMemoryUsage() const noexcept
	{
		size_t total = 0;

		total += getVectorMemoryUsage(foundColliders.raw);
		total += getVectorMemoryUsage(foundColliders.sorted);
		total += getVectorMemoryUsage(foundColliders.shapes);
		total += getVectorMemoryUsage(foundBodies);
		total += getVectorMemoryUsage(queriedAABBs);
		total += getVectorMemoryUsage(quietMask);

		total += getVectorMemoryUsage(sphereInstanceData);
		total += getVectorMemoryUsage(boxInstanceData);
		total += getVectorMemoryUsage(capsuleInstanceData);
		total += getVectorMemoryUsage(polyhedronVertexData);
		total += getVectorMemoryUsage(polyhedronIndexData);
		total += getVectorMemoryUsage(polyhedronInstanceData);
		total += getVectorMemoryUsage(polyhedronCommandData);
		total += getVectorMemoryUsage(polyhedronNormalData);
		total += getVectorMemoryUsage(simplePointInstanceData);
		total += getVectorMemoryUsage(aabbInstanceData);
		total += getVectorMemoryUsage(lineVertexData);
		total += getVectorMemoryUsage(constraintIconData);
		total += getVectorMemoryUsage(hollowCircleData);

		return total;
	}
}
