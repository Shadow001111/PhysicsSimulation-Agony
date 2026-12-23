#pragma once
#include "ShapeRenderer.h"

#include "PS_AGONY2D/Types/Camera2D.h"
#include "PS_AGONY2D/Geometry/PolygonBuild.h"
#include "PS_AGONY2D/Simulation.h"

#include <span>
#include <array>
#include <vector>
#include <optional>
#include <cmath>

namespace PS_AGONY_RENDER
{
	using namespace PS_AGONY2D;

	// Defined in SimulationRenderer_Internal.h.
	struct BodyTransformContext;

	template<class T>
	using ConstraintGroupArray = std::array<T, size_t(ConstraintGroup::Unused)>;

	// Must match the framebuffer attachment order.
	namespace RenderAttachments
	{
		inline constexpr GLuint COLOR_INDEX = 0;
		inline constexpr GLuint ID_INDEX = 1;
		inline constexpr GLenum COLOR_DRAW_BUFFER = GL_COLOR_ATTACHMENT0 + COLOR_INDEX;
	}

	struct RenderOptions
	{
		struct Bodies
		{
			// When false, body transforms snap to the current simulation state
			// instead of blending from the previous one via simRenderAlpha.
			// Use when the render rate matches the sim rate.
			bool interpolation = true;

			// Tint per body group, indexed by BodyGroup.
			// Tint per body group, indexed by BodyGroup.
			std::array<glm::vec3, size_t(BodyGroup::Unused)> groupColors = []
				{
					std::array<glm::vec3, size_t(BodyGroup::Unused)> colors;
					colors[size_t(BodyGroup::Dynamic)] = { 1.0f, 1.0f, 1.0f };
					colors[size_t(BodyGroup::Static)] = { 0.2f, 0.4f, 1.0f };
					colors[size_t(BodyGroup::Sleeping)] = { 0.2f, 0.2f, 0.2f };
					return colors;
				}();

			bool boundRadius = false;
			glm::vec3 boundRadiusColor = { 1.0f, 0.8f, 0.0f };

			bool quietMask = false;
			glm::vec3 quietColor = { 0.3f, 1.0f, 0.3f };
		};

		struct Colliders
		{
			bool aabbs = false;

			bool outline = true;
			glm::vec3 outlineColor = { 0.0f, 0.0f, 0.0f };

			bool minExtent = false;
			bool maxExtent = false;
			glm::vec3 minExtentColor = { 1.0f, 0.8f, 0.0f };
			glm::vec3 maxExtentColor = { 1.0f, 0.8f, 0.0f };
		};

		struct BroadPhaseAABBs
		{
			std::array<bool, size_t(BvhTreeType::COUNT)> enabled{ false };
			std::array<glm::vec3, size_t(BvhTreeType::COUNT)> colors = {
				glm::vec3{ 0.0f, 1.0f, 0.0f },
				glm::vec3{ 0.2f, 0.4f, 1.0f },
				glm::vec3{ 0.2f, 0.2f, 0.2f }
			};
		};

		struct Constraints
		{
			// Constraint line and icon tint per constraint group.
			ConstraintGroupArray<glm::vec3> groupColors = []
				{
					ConstraintGroupArray<glm::vec3> colors;
					colors[size_t(ConstraintGroup::Inactive)] = { 0.2f, 0.4f, 1.0f };
					colors[size_t(ConstraintGroup::Sleeping)] = { 0.4f, 0.4f, 0.4f };
					colors[size_t(ConstraintGroup::Active)] = { 0.0f, 1.0f, 1.0f };
					return colors;
				}();

			// Draws an icon at the midpoint of every constraint.
			bool icons = false;

			// Constraint icon side length in world units.
			float iconSize = 0.5f;
		};

		Bodies bodies;
		Colliders colliders;
		BroadPhaseAABBs broadphaseAABBs;
		Constraints constraints;

		bool contactPoints = false;
	};

	inline uint32_t packColor(const glm::vec3& c) noexcept
	{
		const auto to8 = [](float v) -> uint32_t
			{
				return static_cast<uint32_t>(std::fmax(0.0f, std::fmin(1.0f, v)) * 255.0f + 0.5f);
			};
		return (to8(c.x) << 16) | (to8(c.y) << 8) | to8(c.z);
	}

	class SimulationRenderer
	{
		// Colliders in camera view, bucketed by (shape, body group).
		struct FoundColliders
		{
			static constexpr size_t groupCount = size_t(BodyGroup::Unused);
			static constexpr size_t shapeCount = size_t(ColliderShapeType::COUNT);
			static constexpr size_t binCount = shapeCount * groupCount;

			std::vector<ObjectDenseIndex> raw;     // Query output, contiguous per group.
			std::vector<ObjectDenseIndex> sorted;  // Ordered by shape, then group.
			std::vector<uint8_t> shapes;           // Scratch: shape per raw entry.
			std::array<uint32_t, binCount + 1> offsets{};     // Bin = shape * groupCount + group.
			std::array<uint32_t, groupCount + 1> groupBegin{}; // Group ranges in raw.

			void build(const ColliderSoAViewer& colliders);

			// All colliders of a shape plus per-group boundaries relative to that span.
			struct ShapeRange
			{
				std::span<const ObjectDenseIndex> colliders;
				std::array<uint32_t, groupCount + 1> groupBegin;
			};

			ShapeRange getRange(ColliderShapeType shape) const noexcept
			{
				const size_t b = size_t(shape) * groupCount;
				ShapeRange r;
				r.colliders = { sorted.data() + offsets[b], offsets[b + groupCount] - offsets[b] };
				for (size_t g = 0; g <= groupCount; g++)
					r.groupBegin[g] = offsets[b + g] - offsets[b];
				return r;
			}
		};

		using GroupColors = std::array<uint32_t, FoundColliders::groupCount>; // Packed 0xRRGGBB per BodyGroup.
		using ConstraintGroupColors = ConstraintGroupArray<uint32_t>; // Packed 0xRRGGBB per ConstraintGroup.

		// Resources.
		FoundColliders foundColliders;
		std::vector<ObjectDenseIndex> foundBodies;

		// Indexed by body index - dynamicBodyBegin. Empty when the quiet tint is off.
		std::vector<uint8_t> quietMask;
		ObjectDenseIndex dynamicBodyBegin = 0;
		uint32_t quietColor = 0;

		std::vector<AABB> queriedAABBs;

		// CPU-side per-frame draw data, owned here; ShapeRenderer only owns GPU resources.
		std::vector<ShapeRenderer::CircleInstanceData> circleInstanceData;
		std::vector<ShapeRenderer::SimplePointInstanceData> simplePointInstanceData;
		std::vector<ShapeRenderer::BoxInstanceData> boxInstanceData;
		std::vector<glm::vec2> polygonVertexData;
		std::vector<ShapeRenderer::PolygonInstanceData> polygonInstanceData;
		std::vector<DrawArraysIndirectCommand> polygonDrawCommands;
		std::vector<ShapeRenderer::FloatAABB> aabbInstanceData;
		std::vector<ShapeRenderer::LineVertex> lineVertexData;
		std::vector<ShapeRenderer::ConstraintIconInstanceData> constraintIconData;
		std::vector<ShapeRenderer::HollowCircleInstanceData> hollowCircleData;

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

		ShapeRenderer shapeRenderer;

		// Camera.
		Camera2D camera;
		Mat4 viewProjectionMatrix;

		// Simulation references.
		BodySoAViewer bodies;
		ColliderSoAViewer colliders;

		CircleSoAViewer circles;
		BoxSoAViewer boxes;
		CapsuleSoAViewer capsules;
		PolygonSoAViewer polygons;
	public:
		SimulationRenderer() = default;
		~SimulationRenderer() = default;
		SimulationRenderer(const SimulationRenderer&) = delete;
		SimulationRenderer& operator=(const SimulationRenderer&) = delete;
		SimulationRenderer(SimulationRenderer&&) = delete;
		SimulationRenderer& operator=(SimulationRenderer&&) = delete;

		void init();

		void renderSimulation(
			const Simulation& simulation,
			Real simRenderAlpha,
			const AABB& cameraAABB,
			const RenderOptions& renderOptions,
			GLuint idTextureID
		);

		// Returns nullptr if the preview is valid, otherwise an error message to show the user.
		const char* renderObjectPreview(const void* params, ColliderShapeType type);

		Camera2D& getCamera() noexcept { return camera; }

		size_t getMemoryUsage() const noexcept;
	private:
		void updateViewProjectionMatrix();
		void queryCollidersForRender(const Simulation& simulation, const AABB& cameraAABB);

		// Collect data and render.

		void renderColliders(const BodyTransformContext& transformContext, const GroupColors& groupColors);

		// Calls fn(index in range, collider, packed color), ordered by body group.
		template<class Fn>
		void forEachColliderByGroup(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, Fn&& fn) const;

		void renderCircleColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext);
		void renderBoxColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext);
		void renderCapsuleColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext);
		void renderPolygonColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext);

		void renderColliderAABBs(std::span<const ObjectDenseIndex> givenColliders);
		void renderLeafAABBs(std::span<const AABB> aabbs, const glm::vec3& color);
		void renderBroadPhaseAABBs(const Simulation& simulation, const AABB& cameraAABB, const RenderOptions::BroadPhaseAABBs& options);
		void renderContactPoints(const Simulation& simulation, const AABB& cameraAABB);

		void renderColliderExtents(std::span<const ObjectDenseIndex> givenColliders, const glm::vec3& color, const Real* extentPtr, const BodyTransformContext& transformContext);

		void renderBodyBoundRadiuses(std::span<const ObjectDenseIndex> givenBodies, const glm::vec3& color);

		void renderConstraints(const Simulation& simulation, const BodyTransformContext& transformContext, const AABB& cameraAABB, const ConstraintGroupColors& groupColors, float iconSize);
	};
}