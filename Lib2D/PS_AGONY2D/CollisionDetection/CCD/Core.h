#pragma once
#include "Common.h"

#include <limits>
#include <utility>

namespace PS_AGONY2D::CcdDetail
{
	__forceinline Real castCircle(Real startX, Real startY, Real deltaX, Real deltaY, Real deltaSquaredLength, Real radius, Real bestTime, Real skin)
	{
		const Real excessSquared = startX * startX + startY * startY - radius * radius;
		const Real startDotDelta = startX * deltaX + startY * deltaY;
		if (startDotDelta >= Real(0)) return NO_HIT; // Moving away.

		// Inside: moving inward by more than 'skin' is a hit at time 0.
		if (excessSquared <= Real(0)) return startDotDelta * startDotDelta > skin * skin * (excessSquared + radius * radius) ? Real(0) : NO_HIT;

		// t >= excessSquared / (-2 * startDotDelta). Reject before sqrt.
		if (excessSquared >= -Real(2) * startDotDelta * bestTime) return NO_HIT;

		const Real discriminant = startDotDelta * startDotDelta - deltaSquaredLength * excessSquared;
		if (discriminant < Real(0)) return NO_HIT;

		return excessSquared / (std::sqrt(discriminant) - startDotDelta);
	}

	inline Real castBox(Vec2 startLocal, Vec2 deltaLocal, Real deltaSquaredLength, Real halfWidth, Real halfHeight, Real radius, Real bestTime, Real skin)
	{
		// Mirror into the +x/+y quadrant.
		const Real signX = std::copysign(Real(1), startLocal.x);
		const Real signY = std::copysign(Real(1), startLocal.y);
		const Real mirroredX = startLocal.x * signX;
		const Real mirroredY = startLocal.y * signY;
		const Real mirroredDeltaX = deltaLocal.x * signX;
		const Real mirroredDeltaY = deltaLocal.y * signY;

		const Real inflatedWidth = halfWidth + radius;
		const Real inflatedHeight = halfHeight + radius;
		const Real gapX = mirroredX - inflatedWidth;
		const Real gapY = mirroredY - inflatedHeight;
		if (gapX <= Real(0) && gapY <= Real(0))
		{
			// Corner square: the rounded corner decides. Otherwise the nearest face decides.
			if (mirroredX > halfWidth && mirroredY > halfHeight)
			{
				return castCircle(mirroredX - halfWidth, mirroredY - halfHeight, mirroredDeltaX, mirroredDeltaY, deltaSquaredLength, radius, bestTime, skin);
			}
			return (gapX >= gapY ? mirroredDeltaX : mirroredDeltaY) < -skin ? Real(0) : NO_HIT;
		}

		// Slab entry time per axis: 0 when already between its planes, never when moving away or not before 'bestTime'.
		Real entryTimeX = Real(0);
		if (gapX > Real(0))
		{
			if (mirroredDeltaX >= Real(0) || gapX >= bestTime * -mirroredDeltaX) return NO_HIT;
			entryTimeX = gapX / -mirroredDeltaX;
		}
		Real entryTimeY = Real(0);
		if (gapY > Real(0))
		{
			if (mirroredDeltaY >= Real(0) || gapY >= bestTime * -mirroredDeltaY) return NO_HIT;
			entryTimeY = gapY / -mirroredDeltaY;
		}

		const Real entryTime = std::fmax(entryTimeX, entryTimeY); // Already < bestTime.

		// Entry point. Only the axis that did not set 'entryTime' needs a range check.
		const Real entryX = mirroredX + mirroredDeltaX * entryTime;
		const Real entryY = mirroredY + mirroredDeltaY * entryTime;
		if (entryTimeX >= entryTimeY ? std::fabs(entryY) > inflatedHeight : std::fabs(entryX) > inflatedWidth) return NO_HIT;

		// Entry inside a corner square: the rounded corner decides, one circle only.
		if (std::fabs(entryX) > halfWidth && std::fabs(entryY) > halfHeight)
		{
			return castCircle(
				mirroredX - std::copysign(halfWidth, entryX), mirroredY - std::copysign(halfHeight, entryY),
				mirroredDeltaX, mirroredDeltaY, deltaSquaredLength, radius, bestTime, skin
			);
		}
		return entryTime;
	}

	// Convex polygon inflated by 'radius': intersect the offset half-planes (enterTime / exitTime), then let the rounded corner decide.
	// Returns the time of impact < bestTime, otherwise NO_HIT.
	inline Real castConvex(
		Vec2 startLocal, Vec2 deltaLocal, Real deltaSquaredLength,
		const Vec2* vertices, const Vec2* normals, size_t count,
		Real radius, Real bestTime, Real skin
	)
	{
		Real enterTime = Real(0);
		Real exitTime = bestTime;
		size_t enterEdge = 0;

		for (size_t edgeIndex = 0; edgeIndex < count; edgeIndex++)
		{
			const Vec2 normal = normals[edgeIndex];
			const Real speed = glm::dot(normal, deltaLocal); // < 0: entering the plane, > 0: leaving it.
			const Real gap = glm::dot(normal, startLocal - vertices[edgeIndex]) - radius; // > 0: outside.

			if (speed < Real(0))
			{
				if (gap > Real(0))
				{
					const Real approach = -speed; // Positive, bigger than zero.
					if (gap >= exitTime * approach) // gap / approach >= exitTime, no division.
					{
						return NO_HIT;
					}
					const Real entryTime = gap / approach;
					if (entryTime > enterTime)
					{
						enterTime = entryTime;
						enterEdge = edgeIndex;
					}
				}
			}
			else if (gap > Real(0))
			{
				return NO_HIT;  // Outside and not approaching.
			}
			else if (speed > Real(0))
			{
				exitTime = std::fmin(exitTime, -gap / speed);
			}
		}

		if (enterTime >= exitTime)
		{
			return NO_HIT;
		}

		// Edge that owns the entry point.
		size_t edge = enterEdge;
		const bool startedInside = enterTime == Real(0);
		if (startedInside)
		{
			// Start inside the plane polygon: the nearest plane decides (inside the shape or in a corner zone).
			Real maxGap = std::numeric_limits<Real>::lowest();
			for (size_t edgeIndex = 0; edgeIndex < count; edgeIndex++)
			{
				const Real gap = glm::dot(normals[edgeIndex], startLocal - vertices[edgeIndex]) - radius;
				if (gap > maxGap)
				{
					maxGap = gap;
					edge = edgeIndex;
				}
			}
		}

		const Vec2 entryPoint = startLocal + deltaLocal * enterTime;

		const size_t nextIndex = edge + 1 == count ? 0 : edge + 1;
		const Vec2 edgeStart = vertices[edge];
		const Vec2 edgeEnd = vertices[nextIndex];
		const Vec2 edgeVector = edgeEnd - edgeStart;
		const Real spanProjection = glm::dot(entryPoint - edgeStart, edgeVector);

		// Entry within the edge span: a face hit. A start there is inside the shape.
		if (spanProjection >= Real(0) && spanProjection <= glm::dot(edgeVector, edgeVector))
		{
			if (!startedInside) return enterTime;
			return glm::dot(normals[edge], deltaLocal) < -skin ? Real(0) : NO_HIT;
		}

		// Entry beyond the span: the rounded corner decides, one circle only.
		const Vec2 corner = spanProjection < Real(0) ? edgeStart : edgeEnd;
		return castCircle(startLocal.x - corner.x, startLocal.y - corner.y, deltaLocal.x, deltaLocal.y, deltaSquaredLength, radius, exitTime, skin);
	}

	inline Real castCapsule(
		Vec2 startLocal, Vec2 deltaLocal, Real deltaSquaredLength,
		Real halfLength, Real capsuleRadius, Real radius, Real bestTime, Real skin
	)
	{
		const Real inflated = capsuleRadius + radius;

		// Slab on startLocal's side.
		const Real approachSpeedY = -std::copysign(Real(1), startLocal.y) * deltaLocal.y;
		const Real gap = std::fabs(startLocal.y) - inflated;

		if (gap < Real(0) && std::fabs(startLocal.x) <= halfLength) return approachSpeedY > skin ? Real(0) : NO_HIT; // Starts inside.

		// gap < bestTime * approachSpeedY guarantees time < bestTime.
		if (approachSpeedY > Real(0) && gap >= Real(0) && gap < bestTime * approachSpeedY)
		{
			const Real time = gap / approachSpeedY;
			if (std::fabs(startLocal.x + deltaLocal.x * time) <= halfLength) return time; // Convex entry point.
		}

		// castCircle may return a time above bestTime, so clamp.
		const Real endCircleTime = std::fmin(
			castCircle(startLocal.x + halfLength, startLocal.y, deltaLocal.x, deltaLocal.y, deltaSquaredLength, inflated, bestTime, skin),
			bestTime
		);
		return std::fmin(
			castCircle(startLocal.x - halfLength, startLocal.y, deltaLocal.x, deltaLocal.y, deltaSquaredLength, inflated, endCircleTime, skin),
			endCircleTime
		);
	}

	// Earliest hit time of the core against static or sleeping collider 'colliderIndex'. Only hits earlier than 'bestTime' matter.
	inline Real castCore(
		const StaticShapes& shapes, DenseIndex colliderIndex,
		Vec2 begin, Vec2 delta, Real deltaSquaredLength,
		Real coreRadius, Real bestTime, Real skin = NO_INSIDE_HIT
	)
	{
		const Real rotationCos = shapes.cosR[colliderIndex];
		const Real rotationSin = shapes.sinR[colliderIndex];
		const Real relativeX = begin.x - shapes.posX[colliderIndex];
		const Real relativeY = begin.y - shapes.posY[colliderIndex];

		// Into the static collider's local frame (inverse rotation).
		const Vec2 startLocal = { rotationCos * relativeX + rotationSin * relativeY, rotationCos * relativeY - rotationSin * relativeX };
		const Vec2 deltaLocal = { rotationCos * delta.x + rotationSin * delta.y, rotationCos * delta.y - rotationSin * delta.x };

		const DenseIndex shapeIndex = shapes.shapeIndex[colliderIndex];
		const ColliderShapeType type = ColliderShapeType(shapes.type[colliderIndex]);
		Real result = NO_HIT;
		switch (type)
		{
		case ColliderShapeType::Circle:
			result = castCircle(startLocal.x, startLocal.y, deltaLocal.x, deltaLocal.y, deltaSquaredLength, shapes.circleRadius[shapeIndex] + coreRadius, bestTime, skin);
			break;
		case ColliderShapeType::Box:
			result = castBox(startLocal, deltaLocal, deltaSquaredLength, shapes.boxHalfWidth[shapeIndex], shapes.boxHalfHeight[shapeIndex], coreRadius, bestTime, skin);
			break;
		case ColliderShapeType::Polygon:
		{
			const PolygonGeometry& geometry = shapes.polygons[shapeIndex];
			result = castConvex(startLocal, deltaLocal, deltaSquaredLength, geometry.vertices(), geometry.normals(), geometry.size(), coreRadius, bestTime, skin);
			break;
		}
		case ColliderShapeType::Capsule:
			result = castCapsule(startLocal, deltaLocal, deltaSquaredLength, shapes.capsuleHalfLength[shapeIndex], shapes.capsuleRadius[shapeIndex], coreRadius, bestTime, skin);
			break;
		default: __builtin_unreachable();
		}

		return result;
	}
}
