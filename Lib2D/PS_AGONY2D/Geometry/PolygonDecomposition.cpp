#include "PolygonDecomposition.h"
#include "PhysicsGeometry.h"

#include "PS_AGONY2D/Limits.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <optional>
#include <utility>

namespace PS_AGONY2D::PhysicsGeometry
{
	namespace
	{
		constexpr Real kConvexEpsilon = Real(1e-9);
		constexpr Real kParallelTolerance = Real(1e-6);
		constexpr Real kTouchEpsSq = Real(1e-12);
		constexpr Real kMinPieceArea = Real(1e-8);

		using Piece = std::vector<uint32_t>;

		inline Real cross2D(Vec2 a, Vec2 b)
		{
			return a.x * b.y - a.y * b.x;
		}

		inline Real orientation(Vec2 a, Vec2 b, Vec2 c)
		{
			return cross2D(b - a, c - a);
		}

		inline bool areParallel(Vec2 a, Vec2 b)
		{
			return std::abs(cross2D(a, b)) <= kParallelTolerance * glm::length(a) * glm::length(b);
		}

		bool isReflexCorner(Vec2 previous, Vec2 corner, Vec2 next)
		{
			return orientation(previous, corner, next) < -kConvexEpsilon;
		}

		template<typename VertexAt>
		std::optional<size_t> findReflexCorner(size_t count, VertexAt vertexAt)
		{
			if (count < 4)
			{
				return std::nullopt;
			}

			for (size_t i = 0; i < count; i++)
			{
				if (isReflexCorner(vertexAt((i + count - 1) % count), vertexAt(i), vertexAt((i + 1) % count)))
				{
					return i;
				}
			}
			return std::nullopt;
		}

		bool segmentsIntersect(Vec2 a, Vec2 b, Vec2 c, Vec2 d)
		{
			const auto areOpposite = [](Real first, Real second)
			{
				return (first > kConvexEpsilon && second < -kConvexEpsilon) || (first < -kConvexEpsilon && second > kConvexEpsilon);
			};

			return areOpposite(orientation(a, b, c), orientation(a, b, d)) && areOpposite(orientation(c, d, a), orientation(c, d, b));
		}

		inline Real pointSegDistSq(Vec2 p, Vec2 a, Vec2 b)
		{
			const Vec2 ab = b - a;
			const Real len2 = glm::dot(ab, ab);
			Real t = len2 > Real(0) ? glm::dot(p - a, ab) / len2 : Real(0);
			t = std::clamp(t, Real(0), Real(1));
			const Vec2 d = p - (a + ab * t);
			return glm::dot(d, d);
		}

		bool isInsidePolygon(Vec2 point, std::span<const Vec2> vertices, std::span<const uint32_t> polygon)
		{
			const size_t count = polygon.size();
			bool inside = false;
			for (size_t i = 0; i < count; i++)
			{
				const Vec2 start = vertices[polygon[i]];
				const Vec2 end = vertices[polygon[(i + 1) % count]];
				if ((start.y > point.y) != (end.y > point.y))
				{
					const Real intersectionX = (end.x - start.x) * (point.y - start.y) / (end.y - start.y + Real(1e-12)) + start.x;
					if (point.x < intersectionX)
					{
						inside = !inside;
					}
				}
			}
			return inside;
		}

		bool isInsideCorner(Vec2 previous, Vec2 corner, Vec2 next, Vec2 target)
		{
			const bool pastOutgoing = cross2D(next - corner, target - corner) > kConvexEpsilon;
			const bool beforeIncoming = cross2D(target - corner, previous - corner) > kConvexEpsilon;

			return isReflexCorner(previous, corner, next)
				? pastOutgoing || beforeIncoming
				: pastOutgoing && beforeIncoming;
		}

		bool isValidDiagonal(std::span<const Vec2> vertices, std::span<const uint32_t> polygon, size_t first, size_t second)
		{
			const size_t count = polygon.size();
			if (first == second || (first + 1) % count == second || (second + 1) % count == first)
			{
				return false;
			}

			const auto vertexAt = [&](size_t i) { return vertices[polygon[i % count]]; };
			const Vec2 start = vertexAt(first);
			const Vec2 end = vertexAt(second);

			for (size_t i = 0; i < count; i++)
			{
				const size_t next = (i + 1) % count;
				if (i != first && i != second && pointSegDistSq(vertexAt(i), start, end) <= kTouchEpsSq)
				{
					return false;
				}
				if (i == first || i == second || next == first || next == second)
				{
					continue;
				}
				if (segmentsIntersect(start, end, vertexAt(i), vertexAt(next)))
				{
					return false;
				}
			}

			return isInsidePolygon((start + end) * Real(0.5), vertices, polygon)
				&& isInsideCorner(vertexAt(first + count - 1), start, vertexAt(first + 1), end)
				&& isInsideCorner(vertexAt(second + count - 1), end, vertexAt(second + 1), start);
		}

		// Positions within a polygon to be connected by a split.
		using Cut = std::optional<std::pair<size_t, size_t>>;

		Cut findShortestCut(std::vector<Vec2>& vertices, Piece& polygon, size_t reflex)
		{
			Cut cut;
			Real minDistance = std::numeric_limits<Real>::max();

			for (size_t i = 0; i < polygon.size(); i++)
			{
				if (!isValidDiagonal(vertices, polygon, reflex, i))
				{
					continue;
				}

				const Real distance = glm::distance(vertices[polygon[i]], vertices[polygon[reflex]]);
				if (distance < minDistance)
				{
					minDistance = distance;
					cut.emplace(reflex, i);
				}
			}
			return cut;
		}

		Cut findBisectorCut(std::vector<Vec2>& vertices, Piece& polygon, size_t reflex)
		{
			const size_t count = polygon.size();
			const Vec2 corner = vertices[polygon[reflex]];

			Vec2 toPrevious = vertices[polygon[(reflex + count - 1) % count]] - corner;
			const Real previousLength = glm::length(toPrevious);
			if (previousLength > Real(1e-12))
			{
				toPrevious /= previousLength;
			}

			Vec2 toNext = vertices[polygon[(reflex + 1) % count]] - corner;
			const Real nextLength = glm::length(toNext);
			if (nextLength > Real(1e-12))
			{
				toNext /= nextLength;
			}

			Vec2 bisector = -(toPrevious + toNext);
			const Real bisectorLength = glm::length(bisector);
			bisector = bisectorLength < Real(1e-9) ? Vec2(-toPrevious.y, toPrevious.x) : bisector / bisectorLength;

			Real bestDistance = std::numeric_limits<Real>::max();
			std::optional<size_t> hitEdge;

			for (size_t i = 0; i < count; i++)
			{
				const size_t next = (i + 1) % count;
				if (i == reflex || next == reflex)
				{
					continue;
				}

				const Vec2 start = vertices[polygon[i]];
				const Vec2 edge = vertices[polygon[next]] - start;
				const Real denominator = cross2D(bisector, edge);
				if (std::fabs(denominator) < Real(1e-9))
				{
					continue;
				}

				const Real rayDistance = cross2D(start - corner, edge) / denominator;
				const Real edgeFraction = cross2D(start - corner, bisector) / denominator;
				if (rayDistance > Real(1e-6) && edgeFraction >= Real(0) && edgeFraction <= Real(1) && rayDistance < bestDistance)
				{
					bestDistance = rayDistance;
					hitEdge = i;
				}
			}

			if (!hitEdge)
			{
				return std::nullopt;
			}

			const Vec2 hit = corner + bisector * bestDistance;
			const size_t edgeEnd = (*hitEdge + 1) % count;
			size_t target = *hitEdge;

			if (glm::distance(hit, vertices[polygon[*hitEdge]]) >= Real(1e-5))
			{
				if (glm::distance(hit, vertices[polygon[edgeEnd]]) < Real(1e-5))
				{
					target = edgeEnd;
				}
				else
				{
					target = *hitEdge + 1;
					polygon.insert(polygon.begin() + target, static_cast<uint32_t>(vertices.size()));
					vertices.push_back(hit);
					if (target <= reflex)
					{
						reflex++;
					}
				}
			}

			// Cutting to the reflex vertex or its neighbor would not shrink the polygon.
			const size_t newCount = polygon.size();
			if (target == reflex || (target + 1) % newCount == reflex || (reflex + 1) % newCount == target)
			{
				return std::nullopt;
			}
			return Cut{ { reflex, target } };
		}

		template<typename FindCut>
		bool splitAtReflexCorners(std::vector<Vec2>& vertices, Piece polygon, FindCut findCut, std::vector<Piece>& pieces)
		{
			const std::optional<size_t> reflex = findReflexCorner(polygon.size(), [&](size_t i) { return vertices[polygon[i]]; });
			if (!reflex)
			{
				pieces.push_back(std::move(polygon));
				return true;
			}

			const Cut cut = findCut(vertices, polygon, *reflex);
			if (!cut)
			{
				return false;
			}

			const size_t first = std::min(cut->first, cut->second);
			const size_t last = std::max(cut->first, cut->second);

			Piece firstHalf(polygon.begin() + first, polygon.begin() + last + 1);
			Piece secondHalf(polygon.begin() + last, polygon.end());
			secondHalf.insert(secondHalf.end(), polygon.begin(), polygon.begin() + first + 1);

			return splitAtReflexCorners(vertices, std::move(firstHalf), findCut, pieces)
				&& splitAtReflexCorners(vertices, std::move(secondHalf), findCut, pieces);
		}

		bool isInTriangle(Vec2 p, Vec2 a, Vec2 b, Vec2 c)
		{
			const Real d1 = orientation(a, b, p);
			const Real d2 = orientation(b, c, p);
			const Real d3 = orientation(c, a, p);
			const bool hasNegative = (d1 < Real(0)) || (d2 < Real(0)) || (d3 < Real(0));
			const bool hasPositive = (d1 > Real(0)) || (d2 > Real(0)) || (d3 > Real(0));
			return !(hasNegative && hasPositive);
		}

		std::vector<Piece> triangulateEarClipping(std::span<const Vec2> vertices, Piece polygon)
		{
			std::vector<Piece> triangles;
			triangles.reserve(polygon.size() - 2);

			while (polygon.size() > 3)
			{
				const size_t count = polygon.size();
				bool clipped = false;

				for (size_t i = 0; i < count && !clipped; i++)
				{
					const size_t previous = (i + count - 1) % count;
					const size_t next = (i + 1) % count;
					const Vec2 a = vertices[polygon[previous]];
					const Vec2 b = vertices[polygon[i]];
					const Vec2 c = vertices[polygon[next]];

					if (orientation(a, b, c) <= kConvexEpsilon)
					{
						continue;
					}

					bool anyInside = false;
					for (size_t k = 0; k < count && !anyInside; k++)
					{
						anyInside = k != previous && k != i && k != next && isInTriangle(vertices[polygon[k]], a, b, c);
					}
					if (anyInside)
					{
						continue;
					}

					triangles.push_back({ polygon[previous], polygon[i], polygon[next] });
					polygon.erase(polygon.begin() + i);
					clipped = true;
				}

				if (!clipped)
				{
					break;
				}
			}

			// Fans whatever is left, which is the last triangle unless clipping got stuck.
			for (size_t i = 1; i + 1 < polygon.size(); i++)
			{
				triangles.push_back({ polygon[0], polygon[i], polygon[i + 1] });
			}
			return triangles;
		}

		// Joins two pieces across a shared edge if the result stays convex.
		bool tryMergePieces(std::span<const Vec2> vertices, const Piece& first, const Piece& second, Piece& merged)
		{
			const size_t firstCount = first.size();
			const size_t secondCount = second.size();

			for (size_t i = 0; i < firstCount; i++)
			{
				const uint32_t edgeStart = first[i];
				const uint32_t edgeEnd = first[(i + 1) % firstCount];

				for (size_t j = 0; j < secondCount; j++)
				{
					if (second[j] != edgeEnd || second[(j + 1) % secondCount] != edgeStart)
					{
						continue;
					}

					merged.assign(first.begin(), first.begin() + i + 1);
					for (size_t k = 2; k < secondCount; k++)
					{
						merged.push_back(second[(j + k) % secondCount]);
					}
					merged.insert(merged.end(), first.begin() + i + 1, first.end());

					return !findReflexCorner(merged.size(), [&](size_t k) { return vertices[merged[k]]; });
				}
			}
			return false;
		}

		void mergeConvexPieces(std::span<const Vec2> vertices, std::vector<Piece>& pieces)
		{
			Piece merged;
			for (size_t first = 0; first < pieces.size(); first++)
			{
				for (size_t second = first + 1; second < pieces.size();)
				{
					if (tryMergePieces(vertices, pieces[first], pieces[second], merged))
					{
						pieces[first].swap(merged);
						pieces.erase(pieces.begin() + second);
						second = first + 1;
					}
					else
					{
						second++;
					}
				}
			}
		}

		// Appends a convex polygon, split as needed to respect MAX_POLYGON_VERTEX_COUNT.
		void appendWithinVertexLimit(
			std::vector<std::vector<Vec2>>& pieces,
			std::vector<Vec2> polygon,
			ConvexDecompositionMethod method
		)
		{
			const size_t count = polygon.size();
			if (count <= MAX_POLYGON_VERTEX_COUNT)
			{
				pieces.push_back(std::move(polygon));
				return;
			}

			if (method == ConvexDecompositionMethod::Bisect)
			{
				const size_t half = count / 2;
				std::vector<Vec2> secondHalf(polygon.begin() + half, polygon.end());
				secondHalf.push_back(polygon.front());
				polygon.resize(half + 1);

				appendWithinVertexLimit(pieces, std::move(polygon), method);
				appendWithinVertexLimit(pieces, std::move(secondHalf), method);
				return;
			}

			for (size_t begin = 1; begin + 1 < count; begin += MAX_POLYGON_VERTEX_COUNT - 2)
			{
				const size_t end = std::min(begin + MAX_POLYGON_VERTEX_COUNT - 1, count);

				std::vector<Vec2>& piece = pieces.emplace_back();
				piece.reserve(end - begin + 1);
				piece.push_back(polygon.front());
				piece.insert(piece.end(), polygon.begin() + begin, polygon.begin() + end);
			}
		}
	}

	bool isConvexPolygon(std::span<const Vec2> vertices)
	{
		return !findReflexCorner(vertices.size(), [vertices](size_t i) { return vertices[i]; });
	}

	bool isSimplePolygon(std::span<const Vec2> vertices)
	{
		const size_t count = vertices.size();
		if (count < 3)
		{
			return false;
		}

		// Spikes overlap their own edge.
		for (size_t i = 0; i < count; i++)
		{
			const Vec2 incoming = vertices[i] - vertices[(i + count - 1) % count];
			const Vec2 outgoing = vertices[(i + 1) % count] - vertices[i];
			if (glm::dot(incoming, outgoing) < Real(0) && areParallel(incoming, outgoing))
			{
				return false;
			}
		}

		for (size_t i = 0; i < count; i++)
		{
			const Vec2 a = vertices[i];
			const Vec2 b = vertices[(i + 1) % count];
			for (size_t j = i + 2; j < count; j++)
			{
				if (i == 0 && j == count - 1)
				{
					continue;
				}

				const Vec2 c = vertices[j];
				const Vec2 d = vertices[(j + 1) % count];
				if (segmentsIntersect(a, b, c, d) ||
					pointSegDistSq(a, c, d) <= kTouchEpsSq || pointSegDistSq(b, c, d) <= kTouchEpsSq ||
					pointSegDistSq(c, a, b) <= kTouchEpsSq || pointSegDistSq(d, a, b) <= kTouchEpsSq)
				{
					return false;
				}
			}
		}
		return true;
	}

	void removeStraightCorners(std::vector<Vec2>& vertices)
	{
		bool removed = true;
		while (removed)
		{
			removed = false;
			for (size_t i = 0; i < vertices.size() && vertices.size() >= 3;)
			{
				const size_t count = vertices.size();
				const Vec2 incoming = vertices[i] - vertices[(i + count - 1) % count];
				const Vec2 outgoing = vertices[(i + 1) % count] - vertices[i];
				if (glm::dot(incoming, outgoing) > Real(0) && areParallel(incoming, outgoing))
				{
					vertices.erase(vertices.begin() + i);
					removed = true;
				}
				else
				{
					i++;
				}
			}
		}
	}

	std::vector<std::vector<Vec2>> decomposePolygon(
		std::vector<Vec2> outline,
		ConcaveDecompositionMethod concaveMethod,
		ConvexDecompositionMethod convexMethod
	)
	{
		std::vector<std::vector<Vec2>> result;
		if (outline.size() < 3)
		{
			return result;
		}

		if (isConvexPolygon(outline))
		{
			appendWithinVertexLimit(result, std::move(outline), convexMethod);
			return result;
		}

		const size_t outlineCount = outline.size();
		Piece indices(outlineCount);
		std::iota(indices.begin(), indices.end(), 0u);

		std::vector<Piece> pieces;
		const auto trySplit = [&](auto findCut)
		{
			if (splitAtReflexCorners(outline, indices, findCut, pieces))
			{
				return true;
			}
			pieces.clear();
			outline.resize(outlineCount);
			return false;
		};

		bool isSplit = concaveMethod == ConcaveDecompositionMethod::ReflexAngleBisector && trySplit(findBisectorCut);
		if (!isSplit && concaveMethod != ConcaveDecompositionMethod::EarClipping)
		{
			isSplit = trySplit(findShortestCut);
		}
		if (!isSplit)
		{
			pieces = triangulateEarClipping(outline, std::move(indices));
		}

		mergeConvexPieces(outline, pieces);

		result.reserve(pieces.size());
		for (const Piece& piece : pieces)
		{
			std::vector<Vec2> polygon;
			polygon.reserve(piece.size());
			for (const uint32_t index : piece)
			{
				polygon.push_back(outline[index]);
			}

			removeStraightCorners(polygon);
			if (calculatePolygonArea(polygon) > kMinPieceArea)
			{
				appendWithinVertexLimit(result, std::move(polygon), convexMethod);
			}
		}
		return result;
	}
}