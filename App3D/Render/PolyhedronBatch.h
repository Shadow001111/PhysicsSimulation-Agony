#pragma once
#include "ShapeRenderer.h"

#include "PS_AGONY3D/Simulation.h"

#include <vector>

namespace PS_AGONY_RENDER
{
	using namespace PS_AGONY3D;

	// CPU-side draw data of convex hulls.
	class PolyhedronBatch
	{
		std::vector<ShapeRenderer::PolyhedronVertex> polyhedronVertexData;
		std::vector<uint16_t> polyhedronIndexData;
		std::vector<ShapeRenderer::PolyhedronInstanceData> polyhedronInstanceData;
		std::vector<ShapeRenderer::DrawElementsCommand> polyhedronCommandData;
		std::vector<ShapeRenderer::PolyhedronNormal> polyhedronNormalData;
	public:
		void clear() noexcept;
		void append(const HullView& hull, const Vec3& position, const Quat& rotation, uint32_t color, uint32_t id);
		void draw(ShapeRenderer& shapeRenderer, const ShapeRenderer::FrameUniforms& frameUniforms) const;

		[[nodiscard]] size_t getMemoryUsage() const noexcept;
	};
}
