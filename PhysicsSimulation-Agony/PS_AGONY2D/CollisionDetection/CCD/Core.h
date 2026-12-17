#pragma once
#include "Common.h"

#include <limits>

namespace PS_AGONY2D::CcdDetail
{
	__forceinline Real castCircle(Real mx, Real my, Real dx, Real dy, Real dd, Real radius, Real best, Real skin)
	{
		const Real c = mx * mx + my * my - radius * radius;
		const Real b = mx * dx + my * dy;
		if (b >= Real(0)) return NO_HIT; // Moving away.

		// Inside: moving inward by more than 'skin' is a hit at time 0.
		if (c <= Real(0)) return b * b > skin * skin * (c + radius * radius) ? Real(0) : NO_HIT;

		// t >= c / (-2b). Reject before sqrt.
		if (c >= -Real(2) * b * best) return NO_HIT;

		const Real disc = b * b - dd * c;
		if (disc < Real(0)) return NO_HIT;

		return c / (std::sqrt(disc) - b);
	}

	inline Real castBox(Vec2 q0, Vec2 dl, Real dd, Real hw, Real hh, Real radius, Real best, Real skin)
	{
		// Mirror into the +x/+y quadrant.
		const Real sx = std::copysign(Real(1), q0.x);
		const Real sy = std::copysign(Real(1), q0.y);
		const Real qx = q0.x * sx;
		const Real qy = q0.y * sy;
		const Real vx = dl.x * sx;
		const Real vy = dl.y * sy;

		const Real w = hw + radius;
		const Real h = hh + radius;
		const Real gapX = qx - w;
		const Real gapY = qy - h;
		if (gapX <= Real(0) && gapY <= Real(0))
		{
			// Corner square: the rounded corner decides. Otherwise the nearest face decides.
			if (qx > hw && qy > hh) return castCircle(qx - hw, qy - hh, vx, vy, dd, radius, best, skin);
			return (gapX >= gapY ? vx : vy) < -skin ? Real(0) : NO_HIT;
		}

		// Slab entry time per axis: 0 when already between its planes, never when moving away or not before 'best'.
		Real tx = Real(0);
		if (gapX > Real(0))
		{
			if (vx >= Real(0) || gapX >= best * -vx) return NO_HIT;
			tx = gapX / -vx;
		}
		Real ty = Real(0);
		if (gapY > Real(0))
		{
			if (vy >= Real(0) || gapY >= best * -vy) return NO_HIT;
			ty = gapY / -vy;
		}

		const Real t = std::fmax(tx, ty); // Already < best.

		// Entry point. Only the axis that did not set 't' needs a range check.
		const Real px = qx + vx * t;
		const Real py = qy + vy * t;
		if (tx >= ty ? std::fabs(py) > h : std::fabs(px) > w) return NO_HIT;

		// Entry inside a corner square: the rounded corner decides, one circle only.
		if (std::fabs(px) > hw && std::fabs(py) > hh)
		{
			return castCircle(qx - std::copysign(hw, px), qy - std::copysign(hh, py), vx, vy, dd, radius, best, skin);
		}
		return t;
	}

	// Convex polygon inflated by 'radius': intersect the offset half-planes (tEnter / tExit), then let the rounded corner decide.
	// Returns the time of impact < best, otherwise NO_HIT.
	inline Real castConvex(Vec2 q0, Vec2 dl, Real dd, const Vec2* vertices, const Vec2* normals, size_t count, Real radius, Real best, Real skin)
	{
		Real tEnter = Real(0);
		Real tExit = best;
		size_t enterEdge = 0;

		alignas(64) Real gapArray[MAX_CONVEX_VERTEX_COUNT];

		for (size_t i = 0; i < count; i++)
		{
			const Vec2 n = normals[i];
			const Real speed = glm::dot(n, dl); // < 0: entering the plane, > 0: leaving it.
			const Real gap = glm::dot(n, q0 - vertices[i]) - radius; // > 0: outside.

			gapArray[i] = gap;

			if (speed < Real(0))
			{
				if (gap > Real(0))
				{
					// gap = t * approach
					// if (t * approach >= tExit * approach)
					// if (t >= tExit)

					const Real approach = -speed; // Positive, bigger than zero.
					if (gap >= tExit * approach) // gap / approach >= tExit, no division.
					{
						return NO_HIT;
					}
					const Real t = gap / approach;
					if (t > tEnter)
					{
						tEnter = t;
						enterEdge = i;
					}
				}
			}
			else if (gap > Real(0))
			{
				return NO_HIT;  // Outside and not approaching.
			}
			else if (speed > Real(0))
			{
				tExit = std::fmin(tExit, -gap / speed);
			}
		}

		if (tEnter >= tExit)
		{
			return NO_HIT;
		}

		// Edge that owns the entry point.
		size_t edge = enterEdge;
		const bool startedInside = tEnter == Real(0);
		if (startedInside)
		{
			// Start inside the plane polygon: the nearest plane decides (inside the shape or in a corner zone).
			Real maxGap = std::numeric_limits<Real>::lowest();
			for (size_t i = 0; i < count; i++)
			{
				const Real gap = gapArray[i];
				if (gap > maxGap)
				{
					maxGap = gap;
					edge = i;
				}
			}
		}

		const Vec2 p = q0 + dl * tEnter;

		const size_t next = edge + 1 == count ? 0 : edge + 1;
		const Vec2 a = vertices[edge];
		const Vec2 b = vertices[next];
		const Vec2 ab = b - a;
		const Real u = glm::dot(p - a, ab);

		// Entry within the edge span: a face hit. A start there is inside the shape.
		if (u >= Real(0) && u <= glm::dot(ab, ab))
		{
			if (!startedInside) return tEnter;
			return glm::dot(normals[edge], dl) < -skin ? Real(0) : NO_HIT;
		}

		// Entry beyond the span: the rounded corner decides, one circle only.
		const Vec2 corner = u < Real(0) ? a : b;
		return castCircle(q0.x - corner.x, q0.y - corner.y, dl.x, dl.y, dd, radius, tExit, skin);
	}

	inline Real castCapsule(Vec2 q0, Vec2 dl, Real dd, Real halfLength, Real capsuleRadius, Real radius, Real best, Real skin)
	{
		const Real inflated = capsuleRadius + radius;

		// Slab on q0's side.
		const Real nvy = -std::copysign(Real(1), q0.y) * dl.y;
		const Real gap = std::fabs(q0.y) - inflated;

		if (gap < Real(0) && std::fabs(q0.x) <= halfLength) return nvy > skin ? Real(0) : NO_HIT; // Starts inside.

		// gap < best * -vy guarantees time < best.
		if (nvy > Real(0) && gap >= Real(0) && gap < best * nvy)
		{
			const Real time = gap / nvy;
			if (std::fabs(q0.x + dl.x * time) <= halfLength) return time; // Convex entry point.
		}

		// castCircle may return a time above best, so clamp.
		const Real t = std::fmin(castCircle(q0.x + halfLength, q0.y, dl.x, dl.y, dd, inflated, best, skin), best);
		return std::fmin(castCircle(q0.x - halfLength, q0.y, dl.x, dl.y, dd, inflated, t, skin), t);
	}

	// Earliest hit time of the core against static or sleeping collider 'colliderIndex'. Only hits earlier than 'best' matter.
	inline Real castCore(const StaticShapes& s, ObjectDenseIndex colliderIndex, Vec2 begin, Vec2 d, Real dd, Real coreRadius, Real best, Real skin = NO_INSIDE_HIT)
	{
		const Real cs = s.cosR[colliderIndex];
		const Real sn = s.sinR[colliderIndex];
		const Real rx = begin.x - s.posX[colliderIndex];
		const Real ry = begin.y - s.posY[colliderIndex];

		// Into the static collider's local frame (inverse rotation).
		const Vec2 q0 = { cs * rx + sn * ry, cs * ry - sn * rx };
		const Vec2 dl = { cs * d.x + sn * d.y, cs * d.y - sn * d.x };

		const ObjectDenseIndex shape = s.shapeIndex[colliderIndex];
		const ColliderShapeType type = s.type[colliderIndex];
		Real result = NO_HIT;
		switch (type)
		{
		case ColliderShapeType::Circle:
			result = castCircle(q0.x, q0.y, dl.x, dl.y, dd, s.circleRadius[shape] + coreRadius, best, skin);
			break;
		case ColliderShapeType::Box:
			result = castBox(q0, dl, dd, s.boxHalfWidth[shape], s.boxHalfHeight[shape], coreRadius, best, skin);
			break;
		case ColliderShapeType::Polygon:
		{
			const PolygonGeometry& g = s.polygons[shape];
			result = castConvex(q0, dl, dd, g.vertices(), g.normals(), g.size(), coreRadius, best, skin);
			break;
		}
		case ColliderShapeType::Capsule:
			result = castCapsule(q0, dl, dd, s.capsuleHalfLength[shape], s.capsuleRadius[shape], coreRadius, best, skin);
			break;
		}
		return result;
	}
}