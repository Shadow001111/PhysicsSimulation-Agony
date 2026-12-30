#include "PolyhedronDecomposition.h"
#include "PS_AGONY3D/Limits.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <unordered_map>

namespace PS_AGONY3D::PhysicsGeometry
{
	namespace
	{
		constexpr Real HULL_TOLERANCE = Real(1e-5); // Relative to the point set size.
		constexpr Real MERGE_TOLERANCE = Real(1e-4);
		constexpr uint32_t MAX_SPLIT_DEPTH = 10;
		constexpr uint32_t NO_GROUP = ~uint32_t(0);

		struct Triangle
		{
			std::array<uint32_t, 3> vertices;
			Vec3 normal;
			Real offset;
			Real doubleArea;
		};

		uint64_t edgeKey(uint32_t from, uint32_t to) noexcept
		{
			return (uint64_t(from) << 32) | uint64_t(to);
		}

		Triangle makeTriangle(std::span<const Vec3> points, uint32_t a, uint32_t b, uint32_t c)
		{
			const Vec3 cross = glm::cross(points[b] - points[a], points[c] - points[a]);
			const Real length = glm::length(cross);
			const Vec3 normal = length > Real(0) ? cross / length : Vec3(0);
			return { { a, b, c }, normal, glm::dot(normal, points[a]), length };
		}

		// Index of the point with the largest measure.
		template <class Measure>
		uint32_t findFarthest(std::span<const Vec3> points, Measure&& measure, Real& outValue)
		{
			uint32_t best = 0;
			outValue = measure(points[0]);
			for (uint32_t i = 1; i < uint32_t(points.size()); i++)
			{
				const Real value = measure(points[i]);
				if (value > outValue)
				{
					outValue = value;
					best = i;
				}
			}
			return best;
		}

		std::optional<std::vector<Triangle>> buildTriangles(std::span<const Vec3> points, Real tolerance)
		{
			Real value;
			const uint32_t first = findFarthest(points, [](const Vec3& point) { return -point.x; }, value);
			uint32_t second = findFarthest(points, [&](const Vec3& point) { return glm::length(point - points[first]); }, value);
			if (value <= tolerance) return std::nullopt;

			const Vec3 line = glm::normalize(points[second] - points[first]);
			uint32_t third = findFarthest(points, [&](const Vec3& point) { return glm::length(glm::cross(point - points[first], line)); }, value);
			if (value <= tolerance) return std::nullopt;

			const Triangle base = makeTriangle(points, first, second, third);
			const uint32_t apex = findFarthest(points, [&](const Vec3& point) { return std::fabs(glm::dot(base.normal, point) - base.offset); }, value);
			if (value <= tolerance) return std::nullopt;

			// The apex must be behind the base.
			if (glm::dot(base.normal, points[apex]) > base.offset) std::swap(second, third);

			std::vector<Triangle> triangles = {
				makeTriangle(points, first, second, third),
				makeTriangle(points, first, apex, second),
				makeTriangle(points, second, apex, third),
				makeTriangle(points, third, apex, first)
			};

			std::vector<bool> isInserted(points.size(), false);
			for (const uint32_t index : { first, second, third, apex }) isInserted[index] = true;

			std::vector<uint64_t> visibleEdges;
			while (true)
			{
				uint32_t farthest = 0;
				Real farthestDistance = tolerance;
				for (uint32_t i = 0; i < uint32_t(points.size()); i++)
				{
					if (isInserted[i]) continue;
					for (const Triangle& triangle : triangles)
					{
						const Real distance = glm::dot(triangle.normal, points[i]) - triangle.offset;
						if (distance > farthestDistance)
						{
							farthestDistance = distance;
							farthest = i;
						}
					}
				}
				if (farthestDistance <= tolerance) break;
				isInserted[farthest] = true;

				visibleEdges.clear();
				std::erase_if(triangles, [&](const Triangle& triangle)
					{
						if (glm::dot(triangle.normal, points[farthest]) - triangle.offset <= tolerance) return false;
						for (int i = 0; i < 3; i++)
						{
							visibleEdges.push_back(edgeKey(triangle.vertices[i], triangle.vertices[(i + 1) % 3]));
						}
						return true;
					});

				// Horizon edges have no reverse among the removed triangles.
				std::sort(visibleEdges.begin(), visibleEdges.end());
				for (const uint64_t key : visibleEdges)
				{
					const uint32_t from = uint32_t(key >> 32);
					const uint32_t to = uint32_t(key);
					if (!std::binary_search(visibleEdges.begin(), visibleEdges.end(), edgeKey(to, from)))
					{
						triangles.push_back(makeTriangle(points, from, to, farthest));
					}
				}
			}
			return triangles;
		}

		std::optional<HullMesh> mergeTriangles(std::span<const Vec3> points, std::vector<Triangle>& triangles, Real tolerance)
		{
			// Large triangles seed the groups: their planes are the most accurate.
			std::sort(triangles.begin(), triangles.end(), [](const Triangle& a, const Triangle& b) { return a.doubleArea > b.doubleArea; });

			std::unordered_map<uint64_t, uint32_t> edgeOwners;
			for (uint32_t i = 0; i < uint32_t(triangles.size()); i++)
			{
				for (int k = 0; k < 3; k++)
				{
					edgeOwners[edgeKey(triangles[i].vertices[k], triangles[i].vertices[(k + 1) % 3])] = i;
				}
			}

			HullMesh mesh;
			std::vector<uint32_t> groups(triangles.size(), NO_GROUP);
			std::vector<uint32_t> members;
			std::unordered_map<uint32_t, uint32_t> nextVertex;
			for (uint32_t seed = 0; seed < uint32_t(triangles.size()); seed++)
			{
				if (groups[seed] != NO_GROUP) continue;

				const Triangle& plane = triangles[seed];
				const uint32_t group = uint32_t(mesh.faces.size());
				groups[seed] = group;
				members.assign(1, seed);
				nextVertex.clear();

				for (size_t member = 0; member < members.size(); member++)
				{
					const Triangle& triangle = triangles[members[member]];
					for (int k = 0; k < 3; k++)
					{
						const uint32_t from = triangle.vertices[k];
						const uint32_t to = triangle.vertices[(k + 1) % 3];
						const auto found = edgeOwners.find(edgeKey(to, from));
						if (found == edgeOwners.end()) return std::nullopt;

						const uint32_t neighbor = found->second;
						if (groups[neighbor] == group) continue;

						const bool isCoplanar = groups[neighbor] == NO_GROUP
							&& glm::dot(triangles[neighbor].normal, plane.normal) > Real(0)
							&& std::all_of(triangles[neighbor].vertices.begin(), triangles[neighbor].vertices.end(), [&](uint32_t vertex)
								{
									return std::fabs(glm::dot(plane.normal, points[vertex]) - plane.offset) <= tolerance;
								});
						if (isCoplanar)
						{
							groups[neighbor] = group;
							members.push_back(neighbor);
						}
					}
				}

				// Boundary of the group.
				for (const uint32_t member : members)
				{
					for (int k = 0; k < 3; k++)
					{
						const uint32_t from = triangles[member].vertices[k];
						const uint32_t to = triangles[member].vertices[(k + 1) % 3];
						const auto found = edgeOwners.find(edgeKey(to, from));
						if (found != edgeOwners.end() && groups[found->second] != group)
						{
							nextVertex[from] = to;
						}
					}
				}
				if (nextVertex.size() < 3) return std::nullopt;

				std::vector<uint32_t> face;
				const uint32_t start = nextVertex.begin()->first;
				uint32_t current = start;
				do
				{
					face.push_back(current);
					const auto found = nextVertex.find(current);
					if (found == nextVertex.end() || face.size() > nextVertex.size()) return std::nullopt;
					current = found->second;
				} while (current != start);
				mesh.faces.push_back(std::move(face));
			}

			// A corner belongs to at least three faces; anything else lies inside an edge.
			std::vector<uint32_t> faceCounts(points.size(), 0);
			for (const auto& face : mesh.faces)
			{
				for (const uint32_t vertex : face) faceCounts[vertex]++;
			}

			std::vector<uint32_t> remap(points.size(), NO_GROUP);
			for (auto& face : mesh.faces)
			{
				std::erase_if(face, [&](uint32_t vertex) { return faceCounts[vertex] < 3; });
				if (face.size() < 3) return std::nullopt;

				for (uint32_t& vertex : face)
				{
					if (remap[vertex] == NO_GROUP)
					{
						remap[vertex] = uint32_t(mesh.vertices.size());
						mesh.vertices.push_back(points[vertex]);
					}
					vertex = remap[vertex];
				}
			}
			if (mesh.faces.size() < 4) return std::nullopt;
			return mesh;
		}

		// Plane halving the largest oversized face, otherwise the longest axis of the hull.
		std::pair<Vec3, Real> chooseSplitPlane(const HullMesh& hull)
		{
			const auto largest = std::max_element(hull.faces.begin(), hull.faces.end(),
				[](const auto& a, const auto& b) { return a.size() < b.size(); });

			if (largest->size() > MAX_POLYHEDRON_FACE_VERTEX_COUNT)
			{
				Vec3 center(0);
				for (const uint32_t vertex : *largest) center += hull.vertices[vertex];
				center /= Real(largest->size());

				Vec3 direction(0);
				for (const uint32_t vertex : *largest)
				{
					const Vec3 delta = hull.vertices[vertex] - center;
					if (glm::dot(delta, delta) > glm::dot(direction, direction)) direction = delta;
				}
				const Vec3 normal = glm::normalize(direction);
				return { normal, glm::dot(normal, center) };
			}

			Vec3 lower = hull.vertices.front();
			Vec3 upper = hull.vertices.front();
			Vec3 mean(0);
			for (const Vec3& vertex : hull.vertices)
			{
				lower = glm::min(lower, vertex);
				upper = glm::max(upper, vertex);
				mean += vertex;
			}
			mean /= Real(hull.vertices.size());

			const Vec3 size = upper - lower;
			int axis = size.x >= size.y ? 0 : 1;
			if (size.z > size[axis]) axis = 2;

			Vec3 normal(0);
			normal[axis] = Real(1);
			return { normal, mean[axis] };
		}

		bool appendLimited(HullMesh hull, std::vector<HullMesh>& pieces, uint32_t depth)
		{
			if (isWithinPolyhedronLimits(hull))
			{
				pieces.push_back(std::move(hull));
				return true;
			}
			if (depth >= MAX_SPLIT_DEPTH) return false;

			const auto [normal, offset] = chooseSplitPlane(hull);

			std::vector<Vec3> lower;
			std::vector<Vec3> upper;
			for (const Vec3& vertex : hull.vertices)
			{
				const Real distance = glm::dot(normal, vertex) - offset;
				if (distance <= Real(0)) lower.push_back(vertex);
				if (distance >= Real(0)) upper.push_back(vertex);
			}
			for (const auto& face : hull.faces)
			{
				for (size_t i = 0; i < face.size(); i++)
				{
					const uint32_t from = face[i];
					const uint32_t to = face[(i + 1) % face.size()];
					if (from > to) continue; // Every edge is shared by two faces.

					const Real fromDistance = glm::dot(normal, hull.vertices[from]) - offset;
					const Real toDistance = glm::dot(normal, hull.vertices[to]) - offset;
					if (fromDistance * toDistance >= Real(0)) continue;

					const Vec3 point = glm::mix(hull.vertices[from], hull.vertices[to], fromDistance / (fromDistance - toDistance));
					lower.push_back(point);
					upper.push_back(point);
				}
			}

			for (const std::vector<Vec3>* side : { &lower, &upper })
			{
				std::optional<HullMesh> half = buildConvexHull(*side);
				if (!half || !appendLimited(std::move(*half), pieces, depth + 1)) return false;
			}
			return true;
		}
	}

	std::optional<HullMesh> buildConvexHull(std::span<const Vec3> points)
	{
		if (points.size() < MIN_POLYHEDRON_VERTEX_COUNT) return std::nullopt;

		Vec3 lower = points.front();
		Vec3 upper = points.front();
		for (const Vec3& point : points)
		{
			lower = glm::min(lower, point);
			upper = glm::max(upper, point);
		}
		const Real scale = glm::length(upper - lower);

		std::optional<std::vector<Triangle>> triangles = buildTriangles(points, scale * HULL_TOLERANCE);
		if (!triangles) return std::nullopt;

		return mergeTriangles(points, *triangles, scale * MERGE_TOLERANCE);
	}

	bool isWithinPolyhedronLimits(const HullMesh& hull) noexcept
	{
		return hull.vertices.size() <= MAX_POLYHEDRON_VERTEX_COUNT
			&& hull.faces.size() <= MAX_POLYHEDRON_FACE_COUNT
			&& std::all_of(hull.faces.begin(), hull.faces.end(),
				[](const auto& face) { return face.size() <= MAX_POLYHEDRON_FACE_VERTEX_COUNT; });
	}

	std::vector<HullMesh> limitConvexHull(HullMesh hull)
	{
		std::vector<HullMesh> pieces;
		if (!appendLimited(std::move(hull), pieces, 0)) pieces.clear();
		return pieces;
	}
}
