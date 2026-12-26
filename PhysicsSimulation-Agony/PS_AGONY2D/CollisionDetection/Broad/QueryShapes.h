#pragma once
#include "BvhNode.h"

#include "Common/Simd.h"

#include "PS_AGONY2D/Types/AABB.h"

namespace PS_AGONY2D::BroadPhaseInternal
{
	struct AABBQuery
	{
		AABB aabb;
		RealV aabbMinXV;
		RealV aabbMaxXV;
		RealV aabbMinYV;
		RealV aabbMaxYV;

		explicit AABBQuery(const AABB& inAABB) noexcept :
			aabb(inAABB),
			aabbMinXV(inAABB.minX),
			aabbMaxXV(inAABB.maxX),
			aabbMinYV(inAABB.minY),
			aabbMaxYV(inAABB.maxY)
		{
		}

		[[nodiscard]] bool overlaps(const BvhNode& node) const noexcept
		{
			return
				node.minX < aabb.maxX && node.maxX > aabb.minX &&
				node.minY < aabb.maxY && node.maxY > aabb.minY;
		}

		[[nodiscard]] bool contains(const BvhNode& node) const noexcept
		{
			return
				node.minX >= aabb.minX && node.maxX <= aabb.maxX &&
				node.minY >= aabb.minY && node.maxY <= aabb.maxY;
		}

		[[nodiscard]] auto simdOverlap(RealV minXV, RealV maxXV, RealV minYV, RealV maxYV) const noexcept
		{
			return
				(minXV < aabbMaxXV) & (maxXV > aabbMinXV) &
				(minYV < aabbMaxYV) & (maxYV > aabbMinYV);
		}
	};

	struct CircleQuery
	{
		Vec2 pos;
		Real radiusSq;
		RealV posXV;
		RealV posYV;
		RealV zeroV;
		RealV radiusSqV;

		CircleQuery(Vec2 position, Real radius) noexcept :
			pos(position),
			radiusSq(std::fmax(Real(0), radius)* std::fmax(Real(0), radius)),
			posXV(position.x),
			posYV(position.y),
			zeroV(Real(0)),
			radiusSqV(radiusSq)
		{
		}

		[[nodiscard]] bool overlaps(const BvhNode& node) const noexcept
		{
			const Real dx = std::fmax(node.minX - pos.x, std::fmax(Real(0), pos.x - node.maxX));
			const Real dy = std::fmax(node.minY - pos.y, std::fmax(Real(0), pos.y - node.maxY));
			return (dx * dx + dy * dy) <= radiusSq;
		}

		[[nodiscard]] bool contains(const BvhNode& node) const noexcept
		{
			const Real maxDx = std::fmax(std::fabs(node.minX - pos.x), std::fabs(node.maxX - pos.x));
			const Real maxDy = std::fmax(std::fabs(node.minY - pos.y), std::fabs(node.maxY - pos.y));
			return (maxDx * maxDx + maxDy * maxDy) <= radiusSq;
		}

		[[nodiscard]] auto simdOverlap(RealV minXV, RealV maxXV, RealV minYV, RealV maxYV) const noexcept
		{
			const RealV dx = Simd::max(minXV - posXV, Simd::max(zeroV, posXV - maxXV));
			const RealV dy = Simd::max(minYV - posYV, Simd::max(zeroV, posYV - maxYV));
			const RealV distSq = dx * dx + dy * dy;
			return distSq <= radiusSqV;
		}
	};
}