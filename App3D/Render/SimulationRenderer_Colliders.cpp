#include "SimulationRenderer.h"
#include "SimulationRenderer_Internal.h"

#include "Common/Profiling/TracyProfiler.h"

#include <cmath>

namespace PS_AGONY_RENDER
{
	namespace
	{
		constexpr float RING_WIDTH = 0.05f;
		constexpr float CONTACT_RADIUS = 0.05f;

		ShapeRenderer::HollowCircleInstanceData makeRing(const Vec3& center, float radius, uint32_t color)
		{
			return {
				static_cast<float>(center.x), static_cast<float>(center.y), static_cast<float>(center.z),
				radius, std::fmax(0.0f, radius - RING_WIDTH), color
			};
		}

		ShapeRenderer::FloatAABB toFloatAABB(Real minX, Real minY, Real minZ, Real maxX, Real maxY, Real maxZ)
		{
			return {
				static_cast<float>(minX), static_cast<float>(minY), static_cast<float>(minZ),
				static_cast<float>(maxX), static_cast<float>(maxY), static_cast<float>(maxZ)
			};
		}
	}

	void SimulationRenderer::renderColliders(const BodyTransformContext& transformContext, const GroupColors& groupColors)
	{
		TRACY_SCOPE_N("Render colliders");

		sphereInstanceData.resize(foundColliders.raw.size());

		const ColliderPlacer placer = ColliderPlacer::make(colliders, transformContext);
		const Real* ECSTASY_RESTRICT radiusPtr = spheres.radius;
		const DenseIndex* ECSTASY_RESTRICT bodyIndexPtr = colliders.bodyIndex;
		ShapeRenderer::SphereInstanceData* ECSTASY_RESTRICT output = sphereInstanceData.data();

		for (size_t group = 0; group < FoundColliders::groupCount; group++)
		{
			const bool hasQuietTint = group == size_t(BodyGroup::Dynamic) && !quietMask.empty();

			for (size_t index = foundColliders.groupBegin[group]; index < foundColliders.groupBegin[group + 1]; index++)
			{
				const DenseIndex collider = foundColliders.raw[index];
				const bool isQuiet = hasQuietTint && quietMask[bodyIndexPtr[collider] - dynamicBodyBegin];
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
					isQuiet ? quietColor : groupColors[group],
					static_cast<uint32_t>(collider + 1)
				};
			}
		}

		shapeRenderer.renderSphereShapes(sphereInstanceData, frameUniforms);
	}

	void SimulationRenderer::renderColliderAABBs(std::span<const DenseIndex> givenColliders)
	{
		aabbInstanceData.clear();
		for (const DenseIndex collider : givenColliders)
		{
			aabbInstanceData.push_back(toFloatAABB(
				colliders.aabbMinX[collider], colliders.aabbMinY[collider], colliders.aabbMinZ[collider],
				colliders.aabbMaxX[collider], colliders.aabbMaxY[collider], colliders.aabbMaxZ[collider]));
		}

		shapeRenderer.renderAABBShapes(aabbInstanceData, { 1.0f, 0.0f, 0.0f }, frameUniforms);
	}

	void SimulationRenderer::renderLeafAABBs(std::span<const AABB> aabbs, const glm::vec3& color)
	{
		aabbInstanceData.clear();
		for (const AABB& bounds : aabbs)
		{
			aabbInstanceData.push_back(toFloatAABB(bounds.minX, bounds.minY, bounds.minZ, bounds.maxX, bounds.maxY, bounds.maxZ));
		}

		shapeRenderer.renderAABBShapes(aabbInstanceData, color, frameUniforms);
	}

	void SimulationRenderer::renderContactPoints(const Simulation& simulation, const CullFrustum& cull)
	{
		simplePointInstanceData.clear();

		for (const auto& collisionData : simulation.getBodyCollisionData())
		{
			for (size_t contactIndex = 0; contactIndex < collisionData.contactCount; contactIndex++)
			{
				const Vec3 contact = collisionData.contactPoints[contactIndex];
				if (!cull.overlapsSphere(contact, CONTACT_RADIUS))
				{
					continue;
				}

				simplePointInstanceData.push_back({
					static_cast<float>(contact.x), static_cast<float>(contact.y), static_cast<float>(contact.z),
					CONTACT_RADIUS, idToHexColor(collisionData.contactIds[contactIndex])
					});
			}
		}

		shapeRenderer.renderSimplePointCircles(simplePointInstanceData, frameUniforms);
	}

	void SimulationRenderer::renderColliderExtents(
		std::span<const DenseIndex> givenColliders,
		const glm::vec3& color,
		const Real* extentPtr,
		const BodyTransformContext& transformContext
	)
	{
		const ColliderPlacer placer = ColliderPlacer::make(colliders, transformContext);
		const uint32_t packedColor = packColor(color);

		hollowCircleData.clear();
		for (const DenseIndex collider : givenColliders)
		{
			hollowCircleData.push_back(makeRing(placer.place(collider).position, static_cast<float>(extentPtr[collider]), packedColor));
		}

		shapeRenderer.renderHollowCircleShapes(hollowCircleData, frameUniforms);
	}

	void SimulationRenderer::renderBodyBoundRadiuses(std::span<const DenseIndex> givenBodies, const glm::vec3& color)
	{
		const uint32_t packedColor = packColor(color);

		hollowCircleData.clear();
		for (const DenseIndex body : givenBodies)
		{
			hollowCircleData.push_back(makeRing(bodies.com[body], static_cast<float>(bodies.boundRadius[body]), packedColor));
		}

		shapeRenderer.renderHollowCircleShapes(hollowCircleData, frameUniforms);
	}
}
