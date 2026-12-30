#include "PhysicsGeometry.h"
#include "PolygonBuild.h"

#include "Common/Constants.h"

#include <algorithm>
#include <cstddef>
#include <cmath>
#include <iterator>
#include <limits>

namespace PS_AGONY2D::PhysicsGeometry
{
	namespace
	{
		constexpr Real DUPLICATE_DISTANCE_SQUARED = Real(1e-10);

		Real calculateSignedArea(std::span<const Vec2> vertices)
		{
			const size_t count = vertices.size();
			Real twiceArea = Real(0);
			for (size_t i = 0; i < count; i++)
			{
				const Vec2& p0 = vertices[i];
				const Vec2& p1 = vertices[(i + 1 == count) ? 0 : i + 1];
				twiceArea += p0.x * p1.y - p1.x * p0.y;
			}
			return twiceArea * Real(0.5);
		}
	}

	Real calculateCircleInertia(Real mass, Real radius, Vec2 centerOfMass)
	{
		const Real radiusSquared = radius * radius;
		const Real deltaSquared = glm::dot(centerOfMass, centerOfMass);
		return (Real(0.5) * radiusSquared + deltaSquared) * mass;
	}

	Real calculateBoxInertia(Real mass, Real width, Real height, Vec2 centerOfMass)
	{
		constexpr Real div = 1.0 / 12.0;
		const Real deltaSquared = glm::dot(centerOfMass, centerOfMass);
		return mass * (div * (width * width + height * height) + deltaSquared);
	}

	std::pair<Real, Vec2> calculatePolygonInertia(
		Real mass,
		std::span<const Vec2> vertices,
		std::optional<Vec2> centerOfMass
	)
	{
		const size_t verticesCount = vertices.size();
		if (verticesCount < 3)
		{
			return { Real(0), centerOfMass.value_or(Vec2(Real(0))) };
		}

		Real signedArea = Real(0);
		Real cx = Real(0);
		Real cy = Real(0);
		Real xx = Real(0);
		Real yy = Real(0);

		const Vec2* verticesPtr = vertices.data();

		for (size_t i = 0; i < verticesCount; i++)
		{
			const Vec2& p0 = verticesPtr[i];
			const Vec2& p1 = verticesPtr[(i + 1 == verticesCount) ? 0 : i + 1];

			const Real cross = p0.x * p1.y - p1.x * p0.y;
			signedArea += cross;

			cx += (p0.x + p1.x) * cross;
			cy += (p0.y + p1.y) * cross;

			// Area moments about origin.
			xx += (p0.y * p0.y + p0.y * p1.y + p1.y * p1.y) * cross;
			yy += (p0.x * p0.x + p0.x * p1.x + p1.x * p1.x) * cross;
		}

		// Precondition: CCW winding (guaranteed by preparePolygonOutline); a CW input yields zero inertia.
		signedArea *= Real(0.5);
		if (signedArea < std::numeric_limits<Real>::epsilon())
		{
			return { Real(0), centerOfMass.value_or(Vec2(Real(0))) };
		}

		const Real invSixArea = Real(1) / (Real(6) * signedArea);
		const Vec2 centroid(cx * invSixArea, cy * invSixArea);

		// Inertia about the origin, shifted to the centroid.
		const Real inertiaAboutCentroid = (mass / signedArea) * ((xx + yy) / Real(12)) - mass * glm::dot(centroid, centroid);

		if (!centerOfMass.has_value())
		{
			return { inertiaAboutCentroid, centroid };
		}

		// Parallel-axis shift to the requested pivot (same frame as the vertices).
		const Vec2 delta = centroid - *centerOfMass;
		return { inertiaAboutCentroid + mass * glm::dot(delta, delta), *centerOfMass };
	}

	Real calculateCapsuleInertia(Real mass, Real length, Real radius, Vec2 centerOfMass)
	{
		// Split the mass between the rectangle and the two semicircular caps by area.
		const Real rectArea = length * Real(2) * radius;
		const Real circleArea = Constants::PI * radius * radius; // two semicircles = one full circle.
		const Real totalArea = rectArea + circleArea;

		const Real rectMass = mass * rectArea / totalArea;
		const Real capMass = mass * circleArea / totalArea; // both caps combined

		// Rectangle (length * 2r) about its own center.
		const Real diameter = Real(2) * radius;
		const Real rectInertia = rectMass * (length * length + diameter * diameter) / Real(12);

		// Each semicircle has inertia 0.5 * m_s * r^2 about its circle center (on the flat edge).
		// Shift to the semicircle's centroid (distance d from the flat edge), then to the
		// capsule center (centroid is at length/2 + d from it). This simplifies to:
		//   I = 0.5 * m_s * r^2 + m_s * (length^2 / 4 + length * d)
		const Real d = Real(4) * radius / (Real(3) * Constants::PI);
		const Real capInertia = capMass * (Real(0.5) * radius * radius
			+ Real(0.25) * length * length
			+ length * d);

		// Inertia about the capsule's geometric center, then parallel axis to the given point.
		const Real deltaSquared = glm::dot(centerOfMass, centerOfMass);
		return rectInertia + capInertia + mass * deltaSquared;
	}

	Real calculateCircleArea(Real radius)
	{
		return Constants::PI * radius * radius;
	}

	Real calculateBoxArea(Real width, Real height)
	{
		return width * height;
	}

	Real calculateCapsuleArea(Real length, Real radius)
	{
		return length * Real(2) * radius + Constants::PI * radius * radius;
	}

	Real calculatePolygonArea(std::span<const Vec2> vertices)
	{
		if (vertices.size() < 3) return Real(0);

		return std::fmax(Real(0), calculateSignedArea(vertices));
	}

	Real calculatePolygonInnerRadius(const PolygonGeometry& geometry)
	{
		const Vec2* vertices = geometry.vertices();
		const Vec2* normals = geometry.normals();
		const size_t count = geometry.size();

		Real inRadius = std::numeric_limits<Real>::max();
		for (size_t i = 0; i < count; i++)
		{
			inRadius = std::fmin(inRadius, glm::dot(normals[i], vertices[i]));
		}
		return std::fmax(inRadius, Real(0));
	}

	Real calculatePolygonOuterRadius(const PolygonGeometry& geometry)
	{
		const Vec2* vertices = geometry.vertices();
		const size_t count = geometry.size();

		Real maxRadiusSq = Real(0);
		for (size_t i = 0; i < count; i++)
		{
			maxRadiusSq = std::fmax(maxRadiusSq, glm::dot(vertices[i], vertices[i]));
		}
		return std::sqrt(maxRadiusSq);
	}

	std::optional<std::vector<Vec2>> preparePolygonOutline(std::span<const Vec2> vertices)
	{
		const auto isDuplicate = [](const Vec2& a, const Vec2& b)
		{
			const Vec2 delta = a - b;
			return glm::dot(delta, delta) <= DUPLICATE_DISTANCE_SQUARED;
		};

		std::vector<Vec2> outline;
		outline.reserve(vertices.size());
		std::unique_copy(vertices.begin(), vertices.end(), std::back_inserter(outline), isDuplicate);
		while (outline.size() > 1 && isDuplicate(outline.back(), outline.front()))
		{
			outline.pop_back();
		}

		removeStraightCorners(outline);
		if (outline.size() < 3) return std::nullopt;

		const Real signedArea = calculateSignedArea(outline);
		if (std::abs(signedArea) <= std::numeric_limits<Real>::epsilon()) return std::nullopt;
		if (signedArea < Real(0)) std::reverse(outline.begin(), outline.end());

		if (!isSimplePolygon(outline)) return std::nullopt;
		return outline;
	}

	const char* polygonBuildErrorMessage(PolygonBuildError error) noexcept
	{
		switch (error)
		{
		case PolygonBuildError::None:                return "";
		case PolygonBuildError::TooFewVertices:      return "Needs at least 3 vertices.";
		case PolygonBuildError::InvalidOutline:      return "Outline is degenerate or self-intersecting.";
		}
		return "Unknown error.";
	}

	PolygonBuild buildPolygon(
		std::span<const Vec2> vertices,
		ConcaveDecompositionMethod concaveMethod,
		Real mass,
		std::optional<Vec2> centerOfMass,
		ConvexDecompositionMethod convexMethod
	)
	{
		PolygonBuild result;
		if (vertices.size() < 3)
		{
			result.error = PolygonBuildError::TooFewVertices;
			return result;
		}

		std::optional<std::vector<Vec2>> outline = preparePolygonOutline(vertices);
		if (!outline)
		{
			result.error = PolygonBuildError::InvalidOutline;
			return result;
		}
		// Shoelace formulas are valid for any simple polygon, so the full (possibly concave) outline is used.
		const auto [inertiaAboutTrueCOM, trueCOM] = calculatePolygonInertia(mass, *outline, std::nullopt);

		result.trueCenterOfMass = trueCOM;
		result.neededCenterOfMass = centerOfMass.value_or(trueCOM) - trueCOM;

		// Origin == true COM from here on.
		for (Vec2& vertex : *outline) vertex -= trueCOM;

		// Parallel-axis shift to the requested pivot.
		result.inertia = inertiaAboutTrueCOM + mass * glm::dot(result.neededCenterOfMass, result.neededCenterOfMass);

		result.pieces = decomposePolygon(std::move(*outline), concaveMethod, convexMethod);
		return result;
	}
}