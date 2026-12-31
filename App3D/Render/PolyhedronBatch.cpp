#include "PolyhedronBatch.h"

namespace PS_AGONY_RENDER
{
	void PolyhedronBatch::clear() noexcept
	{
		polyhedronVertexData.clear();
		polyhedronIndexData.clear();
		polyhedronInstanceData.clear();
		polyhedronCommandData.clear();
		polyhedronNormalData.clear();
	}

	void PolyhedronBatch::append(const HullView& hull, const Vec3& position, const Quat& rotation, uint32_t color, uint32_t id)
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

	void PolyhedronBatch::draw(ShapeRenderer& shapeRenderer, const ShapeRenderer::FrameUniforms& frameUniforms) const
	{
		shapeRenderer.renderPolyhedronShapes(
			polyhedronVertexData, polyhedronIndexData, polyhedronInstanceData, polyhedronCommandData, polyhedronNormalData, frameUniforms
		);
	}

	size_t PolyhedronBatch::getMemoryUsage() const noexcept
	{
		size_t total = 0;
		total += getVectorMemoryUsage(polyhedronVertexData);
		total += getVectorMemoryUsage(polyhedronIndexData);
		total += getVectorMemoryUsage(polyhedronInstanceData);
		total += getVectorMemoryUsage(polyhedronCommandData);
		total += getVectorMemoryUsage(polyhedronNormalData);
		return total;
	}
}
