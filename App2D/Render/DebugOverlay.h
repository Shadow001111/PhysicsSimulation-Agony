#pragma once
#include "FrameContext.h"
#include "PS_AGONY2D/Geometry/PolygonBuild.h"

#include <span>
#include <optional>
#include <vector>

namespace PS_AGONY_RENDER
{
	// Defined in RenderInternal.h.
	struct BodyTransformContext;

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
		std::vector<ShapeRenderer::CircleInstanceData> circleInstanceData;
		std::vector<ShapeRenderer::BoxInstanceData> boxInstanceData;
		std::vector<ShapeRenderer::PolygonInstanceData> polygonInstanceData;
		// Polygon creator preview: rebuilt only when the inputs change.
		struct PolygonPreviewCache
		{
			bool valid = false;
			std::vector<Vec2> sourceVertices;
			std::optional<Vec2> centerOfMass;
			PhysicsGeometry::ConcaveDecompositionMethod concaveMethod{};
			PhysicsGeometry::ConvexDecompositionMethod convexMethod{};
			PhysicsGeometry::PolygonBuildError error = PhysicsGeometry::PolygonBuildError::None;
			std::vector<glm::vec2> vertices;                    // All pieces, original (creator) frame.
			std::vector<DrawArraysIndirectCommand> commands;    // One per convex piece.
		} polygonPreviewCache;

		Mat4 viewProjectionMatrix;

		// Simulation references.
		BodySoAViewer bodies;
		ColliderSoAViewer colliders;
	public:
		explicit DebugOverlay(ShapeRenderer& shapeRenderer) noexcept : shapeRenderer(shapeRenderer) {}
		DebugOverlay(const DebugOverlay&) = delete;
		DebugOverlay& operator=(const DebugOverlay&) = delete;

		void render(const FrameContext& frame);

		// Uses the camera of the last render() call.
		// Returns nullptr if the preview is valid, otherwise an error message to show the user.
		const char* renderObjectPreview(const void* params, ColliderShapeType type);

		[[nodiscard]] size_t getMemoryUsage() const noexcept;
	private:
		void queryVisibleColliders(const Simulation& simulation, const AABB& cameraAABB);

		void renderColliderAABBs(std::span<const DenseIndex> givenColliders);
		void renderLeafAABBs(std::span<const AABB> aabbs, const glm::vec3& color);
		void renderBroadPhaseAABBs(const Simulation& simulation, const AABB& cameraAABB, const RenderOptions::BroadPhaseAABBs& options);
		void renderContactPoints(const Simulation& simulation, const AABB& cameraAABB);
		void renderColliderExtents(std::span<const DenseIndex> givenColliders, const glm::vec3& color, const Real* extentPtr, const BodyTransformContext& transformContext);
		void renderBodyBoundRadiuses(std::span<const DenseIndex> givenBodies, const glm::vec3& color);
		void renderConstraints(const Simulation& simulation, const BodyTransformContext& transformContext, const AABB& cameraAABB, const ConstraintGroupColors& groupColors, float iconSize);
	};
}
