#pragma once
#include "PS_AGONY3D/Objects/SoA/Shapes/PolyhedronSoA.h"
#include "PS_AGONY3D/Limits.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace PS_AGONY3D
{
	// Feature ids of closest points. Plain values are face indices.
	constexpr uint32_t HULL_EDGE_FEATURE = 1u << 16;
	constexpr uint32_t HULL_VERTEX_FEATURE = 1u << 17;

	// Box as a hull. Vertex index bits select the positive x, y, z sides.
	struct BoxHull
	{
		static constexpr uint8_t FACE_INDICES[24] = {
			1, 3, 7, 5,  0, 4, 6, 2,  2, 6, 7, 3,  0, 1, 5, 4,  4, 5, 7, 6,  0, 2, 3, 1
		};
		static constexpr HullFace FACES[6] = { { 0, 4 }, { 4, 4 }, { 8, 4 }, { 12, 4 }, { 16, 4 }, { 20, 4 } };
		static constexpr HullEdge EDGES[12] = {
			{ 0, 1, 3, 5 }, { 2, 3, 2, 5 }, { 4, 5, 3, 4 }, { 6, 7, 2, 4 },
			{ 0, 2, 1, 5 }, { 1, 3, 0, 5 }, { 4, 6, 1, 4 }, { 5, 7, 0, 4 },
			{ 0, 4, 1, 3 }, { 1, 5, 0, 3 }, { 2, 6, 1, 2 }, { 3, 7, 0, 2 }
		};

		Vec3 vertices[8];
		HullPlane planes[6];

		explicit BoxHull(const Vec3& halfExtents) noexcept
		{
			for (int i = 0; i < 8; i++)
			{
				vertices[i] = {
					(i & 1) ? halfExtents.x : -halfExtents.x,
					(i & 2) ? halfExtents.y : -halfExtents.y,
					(i & 4) ? halfExtents.z : -halfExtents.z
				};
			}
			for (int i = 0; i < 6; i++)
			{
				Vec3 normal(0);
				normal[i / 2] = (i & 1) ? Real(-1) : Real(1);
				planes[i] = { normal, halfExtents[i / 2] };
			}
		}

		HullView view() const noexcept
		{
			const Vec3& halfExtents = vertices[7];
			const Real innerRadius = std::fmin(halfExtents.x, std::fmin(halfExtents.y, halfExtents.z));
			return { vertices, planes, FACES, EDGES, FACE_INDICES, Vec3(0), innerRadius };
		}
	};

	// Hull moved into another frame. Topology is shared with the source.
	struct TransformedHull
	{
		Vec3 vertices[MAX_POLYHEDRON_VERTEX_COUNT];
		HullPlane planes[MAX_POLYHEDRON_FACE_COUNT];
		HullView hull;

		void set(const HullView& source, const Mat3& rotation, const Vec3& position) noexcept
		{
			for (size_t i = 0; i < source.vertices.size(); i++)
			{
				vertices[i] = position + rotation * source.vertices[i];
			}
			for (size_t i = 0; i < source.planes.size(); i++)
			{
				const Vec3 normal = rotation * source.planes[i].normal;
				planes[i] = { normal, source.planes[i].offset + glm::dot(normal, position) };
			}
			hull = source;
			hull.vertices = { vertices, source.vertices.size() };
			hull.planes = { planes, source.planes.size() };
			hull.center = position + rotation * source.center;
		}
	};

	// Smallest projection of the vertices on the direction.
	inline Real minProjection(const HullView& hull, const Vec3& direction) noexcept
	{
		Real result = std::numeric_limits<Real>::max();
		for (const Vec3& vertex : hull.vertices)
		{
			result = std::fmin(result, glm::dot(vertex, direction));
		}
		return result;
	}

	// Face with the greatest signed distance to the point.
	inline Real findMaxSeparation(const HullView& hull, const Vec3& point, uint32_t& faceOut) noexcept
	{
		Real maxSeparation = -std::numeric_limits<Real>::max();
		faceOut = 0;
		for (uint32_t i = 0; i < uint32_t(hull.planes.size()); i++)
		{
			const Real separation = glm::dot(hull.planes[i].normal, point) - hull.planes[i].offset;
			if (separation > maxSeparation)
			{
				maxSeparation = separation;
				faceOut = i;
			}
		}
		return maxSeparation;
	}

	// True when the point projects inside the face polygon.
	inline bool isInsideFace(const HullView& hull, uint32_t faceIndex, const Vec3& point) noexcept
	{
		const HullFace face = hull.faces[faceIndex];
		const uint8_t* indices = hull.faceIndices + face.firstIndex;
		Vec3 start = hull.vertices[indices[face.count - 1]];
		for (uint32_t i = 0; i < face.count; i++)
		{
			const Vec3 end = hull.vertices[indices[i]];
			if (glm::dot(glm::cross(hull.planes[faceIndex].normal, end - start), point - start) < Real(0)) return false;
			start = end;
		}
		return true;
	}

	struct HullClosestPoint
	{
		Vec3 point{ 0 };
		Real squaredDistance = std::numeric_limits<Real>::max();
		uint32_t featureId = 0;
	};

	// Closest surface point to a point outside the hull.
	inline HullClosestPoint findClosestPoint(const HullView& hull, const Vec3& point) noexcept
	{
		HullClosestPoint closest;
		const auto consider = [&](const Vec3& candidate, uint32_t featureId)
			{
				const Vec3 delta = point - candidate;
				const Real squaredDistance = glm::dot(delta, delta);
				if (squaredDistance < closest.squaredDistance)
				{
					closest = { candidate, squaredDistance, featureId };
				}
			};

		for (uint32_t faceIndex = 0; faceIndex < uint32_t(hull.faces.size()); faceIndex++)
		{
			const HullPlane& plane = hull.planes[faceIndex];
			const Real separation = glm::dot(plane.normal, point) - plane.offset;
			if (separation <= Real(0)) continue;

			if (isInsideFace(hull, faceIndex, point))
			{
				consider(point - plane.normal * separation, faceIndex);
				continue;
			}

			const HullFace face = hull.faces[faceIndex];
			const uint8_t* indices = hull.faceIndices + face.firstIndex;
			uint32_t startIndex = indices[face.count - 1];
			for (uint32_t i = 0; i < face.count; i++)
			{
				const uint32_t endIndex = indices[i];
				const Vec3 start = hull.vertices[startIndex];
				const Vec3 edge = hull.vertices[endIndex] - start;
				const Real time = std::fmin(std::fmax(glm::dot(point - start, edge) / glm::dot(edge, edge), Real(0)), Real(1));

				uint32_t featureId = HULL_EDGE_FEATURE | (std::min(startIndex, endIndex) << 8) | std::max(startIndex, endIndex);
				if (time <= Real(0)) featureId = HULL_VERTEX_FEATURE | startIndex;
				else if (time >= Real(1)) featureId = HULL_VERTEX_FEATURE | endIndex;

				consider(start + edge * time, featureId);
				startIndex = endIndex;
			}
		}
		return closest;
	}

	// Edges with adjacent normals (a, b) and (c, d) form a face of the Minkowski difference.
	// c and d are the negated normals of the second hull.
	inline bool isMinkowskiFace(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) noexcept
	{
		const Vec3 crossBA = glm::cross(b, a);
		const Real cba = glm::dot(c, crossBA);
		const Real dba = glm::dot(d, crossBA);
		if (cba * dba >= Real(0)) return false;

		const Vec3 crossDC = glm::cross(d, c);
		const Real adc = glm::dot(a, crossDC);
		const Real bdc = glm::dot(b, crossDC);
		return adc * bdc < Real(0) && cba * bdc > Real(0);
	}

	// Ray against the hull planes grown by 'radius'. False if the ray misses them before 'best'.
	// enterTime is 0 when the start is inside all of them.
	inline bool clipRayByPlanes(
		const HullView& hull, const Vec3& start, const Vec3& delta, Real radius, Real best,
		Real& enterTime, uint32_t& enterFace
	) noexcept
	{
		enterTime = Real(0);
		enterFace = 0;
		Real exitTime = best;
		for (uint32_t i = 0; i < uint32_t(hull.planes.size()); i++)
		{
			const Real speed = glm::dot(hull.planes[i].normal, delta);
			const Real gap = glm::dot(hull.planes[i].normal, start) - hull.planes[i].offset - radius;

			if (gap > Real(0))
			{
				if (speed >= Real(0) || gap >= exitTime * -speed) return false;
				const Real time = gap / -speed;
				if (time > enterTime)
				{
					enterTime = time;
					enterFace = i;
				}
			}
			else if (speed > Real(0))
			{
				exitTime = std::fmin(exitTime, -gap / speed);
			}
		}
		return enterTime < exitTime;
	}
}