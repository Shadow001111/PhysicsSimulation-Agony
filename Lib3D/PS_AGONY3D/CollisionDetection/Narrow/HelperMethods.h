#pragma once
#include "Constants.h"

#include "PS_AGONY3D/Types/Types.h"

#include <cstdint>

namespace PS_AGONY3D
{
	// A face quad clipped by 4 side planes has at most 8 vertices.
	constexpr uint32_t MAX_CLIPPED_VERTICES = 8;

	struct ClipVertex
	{
		Vec3 point;
		uint32_t id;   // Stable feature id of the vertex.
		uint32_t edge; // Edge from this vertex to the next one: 0-3 incident edge, 4-7 clip plane.
	};

	// Keeps the part of the convex polygon on the side the normal points to. Returns the new vertex count.
	[[nodiscard]] inline uint32_t clipPolygon(
		const ClipVertex* input,
		uint32_t count,
		ClipVertex* output,
		const Vec3& planePoint,
		const Vec3& planeNormal,
		uint32_t planeIndex
	)
	{
		uint32_t outputCount = 0;
		for (uint32_t i = 0; i < count && outputCount < MAX_CLIPPED_VERTICES; i++)
		{
			const ClipVertex& start = input[i];
			const ClipVertex& end = input[i + 1 == count ? 0 : i + 1];

			const Real startDistance = glm::dot(start.point - planePoint, planeNormal);
			const Real endDistance = glm::dot(end.point - planePoint, planeNormal);

			if (startDistance >= 0)
			{
				output[outputCount++] = start;
			}
			if ((startDistance >= 0) != (endDistance >= 0) && outputCount < MAX_CLIPPED_VERTICES)
			{
				const Real t = startDistance / (startDistance - endDistance);
				// Leaving: the polygon continues along the plane. Entering: along the cut edge.
				output[outputCount++] = {
					start.point + (end.point - start.point) * t,
					8u + start.edge * 4u + planeIndex,
					startDistance >= 0 ? 4u + planeIndex : start.edge
				};
			}
		}
		return outputCount;
	}
}
