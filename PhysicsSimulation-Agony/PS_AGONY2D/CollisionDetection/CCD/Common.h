#pragma once
#include "PS_AGONY2D/ObjectSoA.h"
#include "PS_AGONY2D/Types/Types.h"
#include "PS_AGONY2D/Limits.h"
#include "PS_AGONY2D/CollisionDetection/Broad/BvhTree.h"

#include "Ecstasy/Core/Portablity.h"
#include "Ecstasy/Core/Simd.h"

#include <bit>
#include <cmath>

// Sweep = ray of the mover origin vs the static or sleeping shape grown by the mover (Minkowski sum).
// A start already inside the grown shape hits at time 0 when it moves inward by more than 'skin', otherwise never.
// Result time is in [0, 1], NO_HIT otherwise.

namespace PS_AGONY2D::CcdDetail
{
	inline constexpr Real NO_HIT = Real(2);
	inline constexpr Real NO_INSIDE_HIT = Real(1e9); // Skin value that disables hits from inside.
	inline constexpr uint64_t TRAVERSAL_STACK_SIZE = BroadPhaseInternal::MAX_STACK_CAPACITY;
	inline constexpr size_t MAX_CONVEX_VERTEX_COUNT = 2 * MAX_POLYGON_VERTEX_COUNT;

	struct StaticShapes
	{
		const Real* posX;
		const Real* posY;
		const Real* cosR;
		const Real* sinR;
		const ColliderShapeType* type;
		const ObjectDenseIndex* shapeIndex;
		const Real* circleRadius;
		const Real* boxHalfWidth;
		const Real* boxHalfHeight;
		const Real* capsuleHalfLength;
		const Real* capsuleRadius;
		const PolygonGeometry* polygons;
	};

	struct StaticSweepData
	{
		StaticShapes shapes;
		BroadPhaseInternal::BvhTreeView staticView;
		BroadPhaseInternal::BvhTreeView sleepingView;
		bool hasStatic;
		bool hasSleeping;
	};

	struct MoverData
	{
		const ObjectDenseIndex* owner;
		const Real* worldPosX;
		const Real* worldPosY;
		const Real* minExtent;
		const Real* comX;
		const Real* comY;
		const Real* prevComX;
		const Real* prevComY;
		const Real* prevColliderX;
		const Real* prevColliderY;
		Real* shiftedHitTime; // Indexed by body index.
		Real fastFactor;
		Real minDisplacementSq;
	};

	struct Mover
	{
		ObjectDenseIndex body;
		Real minExtent;
		Vec2 start;
		Vec2 end;
		Vec2 d;
		Real dd;
	};

	inline MoverData makeMoverData(
		const BodySoA& bodies,
		const ColliderSoA& colliders,
		const Real* prevComX,
		const Real* prevComY,
		const Real* prevColliderX,
		const Real* prevColliderY,
		Real* bodyHitTime,
		Real fastFactor,
		Real minDisplacementSq
	)
	{
		return {
			colliders.bodyIndex.data(),
			colliders.worldPosX.data(), colliders.worldPosY.data(), colliders.minExtent.data(),
			bodies.comX.data(), bodies.comY.data(),
			prevComX, prevComY, prevColliderX, prevColliderY,
			bodyHitTime - bodies.range(BodyGroup::Dynamic).begin,
			fastFactor, minDisplacementSq
		};
	}

	// True when the collider moved far enough relative to its size to need a sweep.
	__forceinline bool selectMover(const MoverData& m, ObjectDenseIndex colliderIndex, Mover& out)
	{
		const ObjectDenseIndex body = m.owner[colliderIndex];

		// Cheap reject on the body origin displacement.
		const Real bodyDx = m.comX[body] - m.prevComX[body];
		const Real bodyDy = m.comY[body] - m.prevComY[body];
		const Real bodyDeltaSquaredLength = bodyDx * bodyDx + bodyDy * bodyDy;
		if (bodyDeltaSquaredLength <= m.minDisplacementSq) return false;

		const Real minExtent = m.minExtent[colliderIndex];
		if (minExtent <= Real(0)) return false;

		// This check removes most candidates.
		const Real threshold = m.fastFactor * minExtent;
		const Real thresholdSq = threshold * threshold;
		if (bodyDeltaSquaredLength <= thresholdSq) return false;

		const Vec2 start = { m.prevColliderX[colliderIndex], m.prevColliderY[colliderIndex] };
		const Vec2 end = { m.worldPosX[colliderIndex], m.worldPosY[colliderIndex] };
		const Vec2 d = end - start;
		const Real dd = glm::dot(d, d);
		if (dd <= thresholdSq) return false;

		out = { body, minExtent, start, end, d, dd };
		return true;
	}

	template<typename Vector>
	__forceinline void recordHit(const MoverData& m, Vector& hitBodies, ObjectDenseIndex body, Real time)
	{
		Real& t = m.shiftedHitTime[body];
		if (t >= Real(1)) hitBodies.push_back(body); // First hit of this body.
		t = std::fmin(t, time);
	}

	__forceinline AABB makeBounds(Vec2 a, Vec2 b, Real reach)
	{
		return {
			.minX = std::fmin(a.x, b.x) - reach,
			.maxX = std::fmax(a.x, b.x) + reach,
			.minY = std::fmin(a.y, b.y) - reach,
			.maxY = std::fmax(a.y, b.y) + reach
		};
	}

	// Earliest hit time reported by 'cast(collider, best)' over all colliders of 'tree'. Only hits earlier than 'best' matter.
	template<typename CastFn>
	Real sweepTree(const BroadPhaseInternal::BvhTreeView& tree, const AABB& sweep, Real best, const CastFn& cast)
	{
		using Node = BroadPhaseInternal::BvhNode;
		using RealSimd = Ecstasy::Core::Simd<Real>;

		const Node* ECSTASY_RESTRICT nodes = tree.nodes;
		const ObjectDenseIndex* ECSTASY_RESTRICT treeColliders = tree.indices;

		const RealSimd vSweepMinX(sweep.minX);
		const RealSimd vSweepMaxX(sweep.maxX);
		const RealSimd vSweepMinY(sweep.minY);
		const RealSimd vSweepMaxY(sweep.maxY);

		uint32_t stack[TRAVERSAL_STACK_SIZE];
		uint32_t stackSize = 0;
		stack[stackSize++] = 0;

		while (stackSize != 0)
		{
			const Node& node = nodes[stack[--stackSize]];
			if (node.maxX < sweep.minX || node.minX > sweep.maxX || node.maxY < sweep.minY || node.minY > sweep.maxY) continue;

			if (node.leftChildIndex != Node::INVALID_INDEX) // Has children.
			{
				stack[stackSize++] = node.leftChildIndex + 1;
				stack[stackSize++] = node.leftChildIndex;
				continue;
			}

			// Leaf node.
			const uint32_t srcIndex = node.leafIndex * Node::KD_LEAF_SIZE;
			const Real* ECSTASY_RESTRICT leafMinXPtr = tree.leafMinX + srcIndex;
			const Real* ECSTASY_RESTRICT leafMinYPtr = tree.leafMinY + srcIndex;
			const Real* ECSTASY_RESTRICT leafMaxXPtr = tree.leafMaxX + srcIndex;
			const Real* ECSTASY_RESTRICT leafMaxYPtr = tree.leafMaxY + srcIndex;

			uint32_t mask = 0;
			for (uint32_t j = 0; j < Node::KD_LEAF_SIZE; j += RealSimd::lanes)
			{
				const RealSimd vMinX = RealSimd::load(leafMinXPtr + j);
				const RealSimd vMaxX = RealSimd::load(leafMaxXPtr + j);
				const RealSimd vMinY = RealSimd::load(leafMinYPtr + j);
				const RealSimd vMaxY = RealSimd::load(leafMaxYPtr + j);

				const RealSimd overlap =
					(vSweepMinX < vMaxX) & (vSweepMaxX > vMinX) &
					(vSweepMinY < vMaxY) & (vSweepMaxY > vMinY);

				mask |= overlap.movemask() << j;
			}
			while (mask)
			{
				const uint32_t lane = std::countr_zero(mask);
				mask &= mask - 1;

				const ObjectDenseIndex collider = treeColliders[node.start + lane];
				best = std::fmin(best, cast(collider, best));
			}
		}
		return best;
	}

	// Earliest hit time over the static and sleeping trees, in [0, 1] or 1 when nothing is hit.
	template<typename CastFn>
	__forceinline Real sweepStatic(const StaticSweepData& data, const AABB& bounds, const CastFn& cast)
	{
		Real best = Real(1);
		if (data.hasStatic) best = sweepTree(data.staticView, bounds, best, cast);
		if (data.hasSleeping) best = sweepTree(data.sleepingView, bounds, best, cast);
		return best;
	}
}