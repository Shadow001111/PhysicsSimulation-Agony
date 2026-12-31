#include "DebugRenderer.h"
#include "RenderInternal.h"

#include "Common/Profiling/Profiler.h"

#include <algorithm>

namespace PS_AGONY_RENDER
{
	void DebugRenderer::render(const FrameContext& frame)
	{
		PROFILE_SCOPE_N("Render debug bodies");

		const Simulation& simulation = frame.simulation;
		const RenderOptions& renderOptions = frame.options;

		bodies = simulation.objects().getBodies();
		colliders = simulation.objects().getColliders();
		spheres = simulation.objects().getSpheres();
		boxes = simulation.objects().getBoxes();
		polyhedra = simulation.objects().getPolyhedra();
		capsules = simulation.objects().getCapsules();

		frameUniforms = makeFrameUniforms(frame.camera, renderOptions.lighting);

		const BodyTransformContext transformContext = BodyTransformContext::make(bodies, frame.interpolationAlpha, renderOptions.bodies.interpolation);

		queryCollidersForRender(simulation, frame.camera);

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

		glDisable(GL_DEPTH_TEST);

		if (renderOptions.colliders.outline)
		{
			shapeRenderer.renderOutlines(frame.idTexture, renderOptions.colliders.outlineColor);
		}
	}

	void DebugRenderer::FoundColliders::build(const ColliderSoAViewer& colliders)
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

	void DebugRenderer::queryCollidersForRender(const Simulation& simulation, Camera3D& camera)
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

	size_t DebugRenderer::getMemoryUsage() const noexcept
	{
		size_t total = 0;

		total += getVectorMemoryUsage(foundColliders.raw);
		total += getVectorMemoryUsage(foundColliders.sorted);
		total += getVectorMemoryUsage(foundColliders.shapes);
		total += getVectorMemoryUsage(quietMask);
		total += getVectorMemoryUsage(sphereInstanceData);
		total += getVectorMemoryUsage(boxInstanceData);
		total += getVectorMemoryUsage(capsuleInstanceData);
		total += polyhedronBatch.getMemoryUsage();

		return total;
	}
}
