#pragma once
#include "Constants.h"



#include <cmath>
#include <cstdint>

namespace PS_AGONY3D
{
	struct ClipVertex
	{
		Vec3 point;
		uint32_t id;   // Stable feature id of the vertex.
		uint32_t edge; // Edge from this vertex to the next one: incident edges first, then clip planes.
	};

	// Keeps the part of the convex polygon on the side the normal points to. Returns the new vertex count.
	// Faces have at most FACE_CAPACITY vertices, buffers hold twice as many.
	template <uint32_t FACE_CAPACITY>
	[[nodiscard]] inline uint32_t clipPolygon(
		const ClipVertex* input,
		uint32_t count,
		ClipVertex* output,
		const Vec3& planePoint,
		const Vec3& planeNormal,
		uint32_t planeIndex
	)
	{
		if (count == 0) return 0;

		const Real planeOffset = glm::dot(planePoint, planeNormal);
		uint32_t outputCount = 0;
		Real startDistance = glm::dot(input[0].point, planeNormal) - planeOffset;
		for (uint32_t i = 0; i < count && outputCount < FACE_CAPACITY * 2; i++)
		{
			const ClipVertex& start = input[i];
			const ClipVertex& end = input[i + 1 == count ? 0 : i + 1];
			const Real endDistance = glm::dot(end.point, planeNormal) - planeOffset;

			if (startDistance >= 0)
			{
				output[outputCount++] = start;
			}
			if ((startDistance >= 0) != (endDistance >= 0) && outputCount < FACE_CAPACITY * 2)
			{
				const Real t = startDistance / (startDistance - endDistance);
				// Leaving: the polygon continues along the plane. Entering: along the cut edge.
				output[outputCount++] = {
					start.point + (end.point - start.point) * t,
					FACE_CAPACITY * 2 + start.edge * FACE_CAPACITY + planeIndex,
					startDistance >= 0 ? FACE_CAPACITY + planeIndex : start.edge
				};
			}
			startDistance = endDistance;
		}
		return outputCount;
	}

	// Picks at most MAX_CONTACTS_PER_MANIFOLD of the candidates. Returns their count.
	[[nodiscard]] inline uint32_t reduceContacts(
		const Vec3* candidates,
		uint32_t candidateCount,
		const Vec3& refNormal,
		uint32_t (&selected)[MAX_CONTACTS_PER_MANIFOLD]
	)
	{
		if (candidateCount <= MAX_CONTACTS_PER_MANIFOLD)
		{
			for (uint32_t i = 0; i < candidateCount; i++) selected[i] = i;
			return candidateCount;
		}

		// Deepest point, the farthest from it, then the largest area on each side of that line.
		uint32_t first = 0;
		for (uint32_t i = 1; i < candidateCount; i++)
		{
			if (glm::dot(candidates[i], refNormal) < glm::dot(candidates[first], refNormal) - SAT_EPSILON) first = i;
		}

		uint32_t second = first;
		Real farthest = 0;
		for (uint32_t i = 0; i < candidateCount; i++)
		{
			const Vec3 delta = candidates[i] - candidates[first];
			if (glm::dot(delta, delta) > farthest)
			{
				farthest = glm::dot(delta, delta);
				second = i;
			}
		}

		uint32_t third = first, fourth = first;
		Real maxArea = 0, minArea = 0;
		for (uint32_t i = 0; i < candidateCount; i++)
		{
			const Real area = glm::dot(glm::cross(candidates[second] - candidates[first], candidates[i] - candidates[first]), refNormal);
			if (area > maxArea)
			{
				maxArea = area;
				third = i;
			}
			if (area < minArea)
			{
				minArea = area;
				fourth = i;
			}
		}

		uint32_t contactCount = 0;
		selected[contactCount++] = first;
		if (second != first) selected[contactCount++] = second;
		if (third != first) selected[contactCount++] = third;
		if (fourth != first) selected[contactCount++] = fourth;
		return contactCount;
	}
}
