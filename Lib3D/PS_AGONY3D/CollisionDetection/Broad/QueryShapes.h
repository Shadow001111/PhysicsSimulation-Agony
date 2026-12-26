#pragma once
#include "BvhNode.h"

#include "Common/Simd.h"

#include "PS_AGONY3D/Types/AABB.h"

namespace PS_AGONY3D::BroadPhaseInternal
{
	struct AABBQuery
	{
		AABB aabb;
		RealV aabbMinXV;
		RealV aabbMaxXV;
		RealV aabbMinYV;
		RealV aabbMaxYV;
		RealV aabbMinZV;
		RealV aabbMaxZV;

		explicit AABBQuery(const AABB& inAABB) noexcept :
			aabb(inAABB),
			aabbMinXV(inAABB.minX),
			aabbMaxXV(inAABB.maxX),
			aabbMinYV(inAABB.minY),
			aabbMaxYV(inAABB.maxY),
			aabbMinZV(inAABB.minZ),
			aabbMaxZV(inAABB.maxZ)
		{
		}

		[[nodiscard]] bool overlaps(const BvhNode& node) const noexcept
		{
			return
				node.minX < aabb.maxX && node.maxX > aabb.minX &&
				node.minY < aabb.maxY && node.maxY > aabb.minY &&
				node.minZ < aabb.maxZ && node.maxZ > aabb.minZ;
		}

		[[nodiscard]] bool contains(const BvhNode& node) const noexcept
		{
			return
				node.minX >= aabb.minX && node.maxX <= aabb.maxX &&
				node.minY >= aabb.minY && node.maxY <= aabb.maxY &&
				node.minZ >= aabb.minZ && node.maxZ <= aabb.maxZ;
		}

		[[nodiscard]] auto simdOverlap(RealV minXV, RealV maxXV, RealV minYV, RealV maxYV, RealV minZV, RealV maxZV) const noexcept
		{
			return
				(minXV < aabbMaxXV) & (maxXV > aabbMinXV) &
				(minYV < aabbMaxYV) & (maxYV > aabbMinYV) &
				(minZV < aabbMaxZV) & (maxZV > aabbMinZV);
		}
	};

	struct CircleQuery
	{
		Vec3 pos;
		Real radiusSq;
		RealV posXV;
		RealV posYV;
		RealV posZV;
		RealV zeroV;
		RealV radiusSqV;

		CircleQuery(Vec3 position, Real radius) noexcept :
			pos(position),
			radiusSq(std::fmax(Real(0), radius)* std::fmax(Real(0), radius)),
			posXV(position.x),
			posYV(position.y),
			posZV(position.z),
			zeroV(Real(0)),
			radiusSqV(radiusSq)
		{
		}

		[[nodiscard]] bool overlaps(const BvhNode& node) const noexcept
		{
			const Real dx = std::fmax(node.minX - pos.x, std::fmax(Real(0), pos.x - node.maxX));
			const Real dy = std::fmax(node.minY - pos.y, std::fmax(Real(0), pos.y - node.maxY));
			const Real dz = std::fmax(node.minZ - pos.z, std::fmax(Real(0), pos.z - node.maxZ));
			return (dx * dx + dy * dy + dz * dz) <= radiusSq;
		}

		[[nodiscard]] bool contains(const BvhNode& node) const noexcept
		{
			const Real maxDx = std::fmax(std::fabs(node.minX - pos.x), std::fabs(node.maxX - pos.x));
			const Real maxDy = std::fmax(std::fabs(node.minY - pos.y), std::fabs(node.maxY - pos.y));
			const Real maxDz = std::fmax(std::fabs(node.minZ - pos.z), std::fabs(node.maxZ - pos.z));
			return (maxDx * maxDx + maxDy * maxDy + maxDz * maxDz) <= radiusSq;
		}

		[[nodiscard]] auto simdOverlap(RealV minXV, RealV maxXV, RealV minYV, RealV maxYV, RealV minZV, RealV maxZV) const noexcept
		{
			const RealV dx = Simd::max(minXV - posXV, Simd::max(zeroV, posXV - maxXV));
			const RealV dy = Simd::max(minYV - posYV, Simd::max(zeroV, posYV - maxYV));
			const RealV dz = Simd::max(minZV - posZV, Simd::max(zeroV, posZV - maxZV));
			const RealV distSq = dx * dx + dy * dy + dz * dz;
			return distSq <= radiusSqV;
		}
	};
}