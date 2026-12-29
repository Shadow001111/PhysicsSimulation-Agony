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

	template<class Fn>
	void SimulationRenderer::forEachColliderByGroup(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, Fn&& fn) const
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

	void SimulationRenderer::renderColliders(const BodyTransformContext& transformContext, const GroupColors& groupColors)
	{
		TRACY_SCOPE_N("Render colliders");

		renderSphereColliders(foundColliders.getRange(ColliderShapeType::Sphere), groupColors, transformContext);
		renderBoxColliders(foundColliders.getRange(ColliderShapeType::Box), groupColors, transformContext);
		renderPolyhedronColliders(foundColliders.getRange(ColliderShapeType::Polyhedron), groupColors, transformContext);
		renderCapsuleColliders(foundColliders.getRange(ColliderShapeType::Capsule), groupColors, transformContext);
	}

	void SimulationRenderer::renderSphereColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext)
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

	void SimulationRenderer::renderBoxColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext)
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

	void SimulationRenderer::renderCapsuleColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext)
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

	void SimulationRenderer::renderPolyhedronColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext)
	{
		if (range.colliders.empty())
		{
			return;
		}

		clearPolyhedronData();

		const ColliderPlacer placer = ColliderPlacer::make(colliders, transformContext);
		const PolyhedronGeometry* ECSTASY_RESTRICT geometryPtr = polyhedra.geometry;

		forEachColliderByGroup(range, groupColors, [&](size_t, DenseIndex collider, uint32_t color)
			{
				const ColliderPlacement placement = placer.place(collider);
				appendPolyhedron(
					geometryPtr[placement.shapeIndex].view(), placement.position, placement.rotation,
					color, static_cast<uint32_t>(collider + 1)
				);
			});

		drawPolyhedra();
	}

	void SimulationRenderer::clearPolyhedronData() noexcept
	{
		polyhedronVertexData.clear();
		polyhedronIndexData.clear();
		polyhedronInstanceData.clear();
		polyhedronCommandData.clear();
		polyhedronNormalData.clear();
	}

	void SimulationRenderer::appendPolyhedron(const HullView& hull, const Vec3& position, const Quat& rotation, uint32_t color, uint32_t id)
	{
		const uint32_t firstIndex = static_cast<uint32_t>(polyhedronIndexData.size());
		const int32_t baseVertex = static_cast<int32_t>(polyhedronVertexData.size());

		for (const Vec3& vertex : hull.vertices)
		{
			polyhedronVertexData.push_back({ static_cast<float>(vertex.x), static_cast<float>(vertex.y), static_cast<float>(vertex.z) });
		}

		for (size_t faceIndex = 0; faceIndex < hull.faces.size(); faceIndex++)
		{
			const HullFace face = hull.faces[faceIndex];
			const Vec3 normal = hull.planes[faceIndex].normal;
			const uint8_t* indices = hull.faceIndices + face.firstIndex;
			for (uint32_t i = 2; i < face.count; i++)
			{
				polyhedronIndexData.push_back(indices[0]);
				polyhedronIndexData.push_back(indices[i - 1]);
				polyhedronIndexData.push_back(indices[i]);
				polyhedronNormalData.push_back({ static_cast<float>(normal.x), static_cast<float>(normal.y), static_cast<float>(normal.z), 0.0f });
			}
		}

		polyhedronCommandData.push_back({ static_cast<uint32_t>(polyhedronIndexData.size()) - firstIndex, 1, firstIndex, baseVertex, 0 });
		polyhedronInstanceData.push_back({
			static_cast<float>(position.x), static_cast<float>(position.y), static_cast<float>(position.z),
			static_cast<float>(rotation.x), static_cast<float>(rotation.y), static_cast<float>(rotation.z), static_cast<float>(rotation.w),
			color, id, firstIndex / 3
			});
	}

	void SimulationRenderer::drawPolyhedra()
	{
		shapeRenderer.renderPolyhedronShapes(
			polyhedronVertexData, polyhedronIndexData, polyhedronInstanceData, polyhedronCommandData, polyhedronNormalData, frameUniforms
		);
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
