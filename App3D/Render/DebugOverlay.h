#pragma once
#include "FrameContext.h"
#include "PolyhedronBatch.h"

#include <span>
#include <vector>

namespace PS_AGONY_RENDER
{
	// Defined in RenderInternal.h.
	struct BodyTransformContext;
	struct CullFrustum;

	// Debug information and creation preview, drawn on top of any renderer.
	class DebugOverlay
	{
		using ConstraintGroupColors = ConstraintGroupArray<uint32_t>; // Packed 0xRRGGBB per ConstraintGroup.

		ShapeRenderer& shapeRenderer;

		std::vector<DenseIndex> visibleColliders;
		std::vector<DenseIndex> foundBodies;
		std::vector<AABB> queriedAABBs;

		std::vector<ShapeRenderer::SimplePointInstanceData> simplePointInstanceData;
		std::vector<ShapeRenderer::FloatAABB> aabbInstanceData;
		std::vector<ShapeRenderer::LineVertex> lineVertexData;
		std::vector<ShapeRenderer::ConstraintIconInstanceData> constraintIconData;
		std::vector<ShapeRenderer::HollowCircleInstanceData> hollowCircleData;

		// Preview.
		std::vector<ShapeRenderer::SphereInstanceData> sphereInstanceData;
		std::vector<ShapeRenderer::BoxInstanceData> boxInstanceData;
		std::vector<ShapeRenderer::CapsuleInstanceData> capsuleInstanceData;
		PolyhedronBatch polyhedronBatch;

		ShapeRenderer::FrameUniforms frameUniforms{};

		// Simulation references.
		BodySoAViewer bodies;
		ColliderSoAViewer colliders;
	public:
		explicit DebugOverlay(ShapeRenderer& shapeRenderer) noexcept : shapeRenderer(shapeRenderer) {}
		DebugOverlay(const DebugOverlay&) = delete;
		DebugOverlay& operator=(const DebugOverlay&) = delete;

		void render(const FrameContext& frame);

		// Uses the camera of the last render() call.
		void renderObjectPreview(const CreateParams::Sphere& params);
		void renderObjectPreview(const CreateParams::Box& params);
		void renderObjectPreview(const CreateParams::Polyhedron& params);
		void renderObjectPreview(const CreateParams::Capsule& params);

		[[nodiscard]] size_t getMemoryUsage() const noexcept;
	private:
		void queryVisibleColliders(const Simulation& simulation, Camera3D& camera);

		void renderColliderAABBs(std::span<const DenseIndex> givenColliders);
		void renderLeafAABBs(std::span<const AABB> aabbs, const glm::vec3& color);
		void renderBroadPhaseAABBs(const Simulation& simulation, Camera3D& camera, const RenderOptions::BroadPhaseAABBs& options);
		void renderContactPoints(const Simulation& simulation, const CullFrustum& cull);
		void renderColliderExtents(std::span<const DenseIndex> givenColliders, const glm::vec3& color, const Real* extentPtr, const BodyTransformContext& transformContext);
		void renderBodyBoundRadiuses(std::span<const DenseIndex> givenBodies, const glm::vec3& color);
		void renderConstraints(const Simulation& simulation, const BodyTransformContext& transformContext, const CullFrustum& cull, const ConstraintGroupColors& groupColors, float iconSize, float hiddenLineOpacity);
	};
}
