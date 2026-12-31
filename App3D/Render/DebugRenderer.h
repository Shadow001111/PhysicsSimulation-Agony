#pragma once
#include "FrameContext.h"
#include "PolyhedronBatch.h"

#include <span>
#include <array>
#include <vector>

namespace PS_AGONY_RENDER
{
	// Defined in RenderInternal.h.
	struct BodyTransformContext;

	// Draws colliders as flat shaded shapes with outlines.
	class DebugRenderer final : public Renderer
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

		ShapeRenderer& shapeRenderer;

		FoundColliders foundColliders;

		// Indexed by body index - dynamicBodyBegin. Empty when the quiet tint is off.
		std::vector<uint8_t> quietMask;
		DenseIndex dynamicBodyBegin = 0;
		uint32_t quietColor = 0;

		std::vector<ShapeRenderer::SphereInstanceData> sphereInstanceData;
		std::vector<ShapeRenderer::BoxInstanceData> boxInstanceData;
		std::vector<ShapeRenderer::CapsuleInstanceData> capsuleInstanceData;
		PolyhedronBatch polyhedronBatch;

		ShapeRenderer::FrameUniforms frameUniforms{};

		// Simulation references.
		BodySoAViewer bodies;
		ColliderSoAViewer colliders;
		SphereSoAViewer spheres;
		BoxSoAViewer boxes;
		PolyhedronSoAViewer polyhedra;
		CapsuleSoAViewer capsules;
	public:
		explicit DebugRenderer(ShapeRenderer& shapeRenderer) noexcept : shapeRenderer(shapeRenderer) {}

		void init() override {}
		void render(const FrameContext& frame) override;

		[[nodiscard]] size_t getMemoryUsage() const noexcept override;
	private:
		void queryCollidersForRender(const Simulation& simulation, Camera3D& camera);

		void renderColliders(const BodyTransformContext& transformContext, const GroupColors& groupColors);

		template<class Fn>
		void forEachColliderByGroup(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, Fn&& fn) const;

		void renderSphereColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext);
		void renderBoxColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext);
		void renderPolyhedronColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext);
		void renderCapsuleColliders(const FoundColliders::ShapeRange& range, const GroupColors& groupColors, const BodyTransformContext& transformContext);
	};
}
