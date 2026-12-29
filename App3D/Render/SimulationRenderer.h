#pragma once
#include "ShapeRenderer.h"

#include "PS_AGONY3D/Types/Camera3D.h"
#include "PS_AGONY3D/Simulation.h"

#include <span>
#include <array>
#include <vector>
#include <cmath>

namespace PS_AGONY_RENDER
{
	using namespace PS_AGONY3D;

	// Defined in SimulationRenderer_Internal.h.
	struct BodyTransformContext;
	struct CullFrustum;

	template<class T>
	using ConstraintGroupArray = std::array<T, size_t(ConstraintGroup::Unused)>;

	// Must match the framebuffer color attachment order.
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

			// Opacity of constraint line parts behind bodies.
			float hiddenLineOpacity = 0.25f;
		};

		struct Lighting
		{
			// World direction towards the light.
			glm::vec3 direction = { 0.4f, 1.0f, 0.3f };

			// How much the surface normal affects body color. 0 is flat.
			float strength = 0.8f;
		};

		Bodies bodies;
		Colliders colliders;
		BroadPhaseAABBs broadphaseAABBs;
		Constraints constraints;
		Lighting lighting;

		bool contactPoints = false;
	};

	inline uint32_t packColor(const glm::vec3& color) noexcept
	{
		const auto toByte = [](float value) -> uint32_t
			{
				return static_cast<uint32_t>(std::fmax(0.0f, std::fmin(1.0f, value)) * 255.0f + 0.5f);
			};
		return (toByte(color.x) << 16) | (toByte(color.y) << 8) | toByte(color.z);
	}

	class SimulationRenderer
	{
		// Colliders in camera view, contiguous per body group.
		struct FoundColliders
		{
			static constexpr size_t groupCount = size_t(BodyGroup::Unused);

			static constexpr size_t shapeCount = size_t(ColliderShapeType::COUNT);
			static constexpr size_t binCount = shapeCount * groupCount;

			std::vector<DenseIndex> raw;     // Query output, contiguous per group.
			std::vector<DenseIndex> sorted;  // Ordered by shape, then group.
			std::vector<uint8_t> shapes;           // Scratch: shape per raw entry.
			std::array<uint32_t, binCount + 1> offsets{};     // Bin = shape * groupCount + group.
			std::array<uint32_t, groupCount + 1> groupBegin{}; // Group ranges in raw.

			void build(const ColliderSoAViewer& colliders);

			// All colliders of a shape plus per-group boundaries relative to that span.
			struct ShapeRange
			{
				std::span<const DenseIndex> colliders;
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

		static constexpr Real RENDER_DISTANCE = Real(5000);

		// Resources.
		FoundColliders foundColliders;
		std::vector<DenseIndex> foundBodies;

		// Indexed by body index - dynamicBodyBegin. Empty when the quiet tint is off.
		std::vector<uint8_t> quietMask;
		DenseIndex dynamicBodyBegin = 0;
		uint32_t quietColor = 0;

		std::vector<AABB> queriedAABBs;

		// CPU-side per-frame draw data, owned here; ShapeRenderer only owns GPU resources.
		std::vector<ShapeRenderer::SphereInstanceData> sphereInstanceData;
		std::vector<ShapeRenderer::BoxInstanceData> boxInstanceData;
		std::vector<ShapeRenderer::CapsuleInstanceData> capsuleInstanceData;
		std::vector<ShapeRenderer::PolyhedronVertex> polyhedronVertexData;
		std::vector<uint16_t> polyhedronIndexData;
		std::vector<ShapeRenderer::PolyhedronInstanceData> polyhedronInstanceData;
		std::vector<ShapeRenderer::DrawElementsCommand> polyhedronCommandData;
		std::vector<ShapeRenderer::PolyhedronNormal> polyhedronNormalData;
		std::vector<ShapeRenderer::SimplePointInstanceData> simplePointInstanceData;
		std::vector<ShapeRenderer::FloatAABB> aabbInstanceData;
		std::vector<ShapeRenderer::LineVertex> lineVertexData;
		std::vector<ShapeRenderer::ConstraintIconInstanceData> constraintIconData;
		std::vector<ShapeRenderer::HollowCircleInstanceData> hollowCircleData;

		ShapeRenderer shapeRenderer;

		// Camera.
		Camera3D camera;
		ShapeRenderer::FrameUniforms frameUniforms{};

		// Simulation references.
		BodySoAViewer bodies;
		ColliderSoAViewer colliders;
		SphereSoAViewer spheres;
		BoxSoAViewer boxes;
		PolyhedronSoAViewer polyhedra;
		CapsuleSoAViewer capsules;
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
			const RenderOptions& renderOptions,
			GLuint idTextureID
		);

		void renderObjectPreview(const CreateParams::Sphere& params);
		void renderObjectPreview(const CreateParams::Box& params);
		void renderObjectPreview(const CreateParams::Polyhedron& params);
		void renderObjectPreview(const CreateParams::Capsule& params);

		Camera3D& getCamera() noexcept { return camera; }

		size_t getMemoryUsage() const noexcept;
	private:
		void updateFrameUniforms();
		void queryCollidersForRender(const Simulation& simulation);

		// Collect data and render.

		void renderColliders(const BodyTransformContext& transformContext, const GroupColors& groupColors);

		template<class Fn>
		void forEachColliderByGroup(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, Fn&& fn) const;

		void renderSphereColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext);
		void renderBoxColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext);
		void renderPolyhedronColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext);
		void renderCapsuleColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext);

		void clearPolyhedronData() noexcept;
		void appendPolyhedron(const HullView& hull, const Vec3& position, const Quat& rotation, uint32_t color, uint32_t id);
		void drawPolyhedra();

		void renderColliderAABBs(std::span<const DenseIndex> givenColliders);
		void renderLeafAABBs(std::span<const AABB> aabbs, const glm::vec3& color);
		void renderBroadPhaseAABBs(const Simulation& simulation, const RenderOptions::BroadPhaseAABBs& options);
		void renderContactPoints(const Simulation& simulation, const CullFrustum& cull);

		void renderColliderExtents(std::span<const DenseIndex> givenColliders, const glm::vec3& color, const Real* extentPtr, const BodyTransformContext& transformContext);

		void renderBodyBoundRadiuses(std::span<const DenseIndex> givenBodies, const glm::vec3& color);

		void renderConstraints(const Simulation& simulation, const BodyTransformContext& transformContext, const CullFrustum& cull, const ConstraintGroupColors& groupColors, float iconSize, float hiddenLineOpacity);
	};
}
