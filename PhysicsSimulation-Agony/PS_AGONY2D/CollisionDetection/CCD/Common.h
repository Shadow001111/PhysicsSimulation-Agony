#pragma once
#include "PS_AGONY2D/Objects/AllObjectSoA.h"
#include "PS_AGONY2D/Types/Types.h"
#include "PS_AGONY2D/Limits.h"
#include "PS_AGONY2D/CollisionDetection/Broad/BvhTree.h"
#include "PS_AGONY2D/Simd.h"

#include "Ecstasy/Core/Portability.h"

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
		const Real* maxExtent;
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
		const Vec2* com;
		const Vec2* prevCom;
		const Real* prevColliderX;
		const Real* prevColliderY;
		Real* shiftedHitTime; // Indexed by body index.
		Vec2* shiftedHitShift; // Indexed by body index. Valid while the body hit time is below 1.
		Real fastFactor;
		Real minDisplacementSquared;
	};

	struct Mover
	{
		ObjectDenseIndex body;
		Real minExtent;
		Vec2 begin;
		Vec2 end;
		Vec2 delta;
		Real deltaSquaredLength;
	};

	inline MoverData makeMoverData(
		const BodySoA& bodies,
		const ColliderSoA& colliders,
		const Vec2* prevCom,
		const Real* prevColliderX,
		const Real* prevColliderY,
		Real* bodyHitTime,
		Vec2* bodyHitShift,
		Real fastFactor,
		Real minDisplacementSquared
	)
	{
		return {
			colliders.bodyIndex.data(),
			colliders.worldPosX.data(), colliders.worldPosY.data(), colliders.minExtent.data(),
			bodies.com.data(),
			prevCom, prevColliderX, prevColliderY,
			bodyHitTime - bodies.range(BodyGroup::Dynamic).begin,
			bodyHitShift - bodies.range(BodyGroup::Dynamic).begin,
			fastFactor, minDisplacementSquared
		};
	}

	// True when the collider moved far enough relative to its size to need a sweep.
	__forceinline bool selectMover(const MoverData& moverData, ObjectDenseIndex colliderIndex, Mover& outMover)
	{
		const ObjectDenseIndex body = moverData.owner[colliderIndex];

		// Cheap reject on the body origin displacement.
		const Vec2 bodyDelta = moverData.com[body] - moverData.prevCom[body];
		const Real bodyDeltaSquaredLength = bodyDelta.x * bodyDelta.x + bodyDelta.y * bodyDelta.y;
		if (bodyDeltaSquaredLength <= moverData.minDisplacementSquared) return false;

		const Real minExtent = moverData.minExtent[colliderIndex];
		if (minExtent <= Real(0)) return false;

		// This check removes most candidates.
		const Real threshold = moverData.fastFactor * minExtent;
		const Real thresholdSquared = threshold * threshold;
		if (bodyDeltaSquaredLength <= thresholdSquared) return false;

		const Vec2 begin = { moverData.prevColliderX[colliderIndex], moverData.prevColliderY[colliderIndex] };
		const Vec2 end = { moverData.worldPosX[colliderIndex], moverData.worldPosY[colliderIndex] };
		const Vec2 delta = end - begin;
		const Real deltaSquaredLength = glm::dot(delta, delta);
		if (deltaSquaredLength <= thresholdSquared) return false;

		outMover = { body, minExtent, begin, end, delta, deltaSquaredLength };
		return true;
	}

	template<typename Vector>
	__forceinline void recordHit(const MoverData& moverData, Vector& hitBodies, ObjectDenseIndex body, Vec2 delta, Real time)
	{
		Real& storedTime = moverData.shiftedHitTime[body];
		if (storedTime >= Real(1)) hitBodies.push_back(body); // First hit of this body.
		if (time < storedTime)
		{
			storedTime = time;
			moverData.shiftedHitShift[body] = delta * (time - Real(1)); // Moves the hit collider back onto its impact point.
		}
	}

	__forceinline AABB makeBounds(Vec2 begin, Vec2 end, Real reach)
	{
		return {
			.minX = std::fmin(begin.x, end.x) - reach,
			.maxX = std::fmax(begin.x, end.x) + reach,
			.minY = std::fmin(begin.y, end.y) - reach,
			.maxY = std::fmax(begin.y, end.y) + reach
		};
	}

	// Earliest hit time reported by 'castCollider(collider, bestTime)' over all colliders of 'tree'. Only hits earlier than 'bestTime' matter.
	template<typename CastFn>
	Real sweepTree(const BroadPhaseInternal::BvhTreeView& tree, const AABB& sweepBounds, Real bestTime, const CastFn& castCollider)
	{
		using Node = BroadPhaseInternal::BvhNode;

		const Node* ECSTASY_RESTRICT nodes = tree.nodes;
		const ObjectDenseIndex* ECSTASY_RESTRICT treeColliders = tree.indices;

		const RealV vSweepMinX(sweepBounds.minX);
		const RealV vSweepMaxX(sweepBounds.maxX);
		const RealV vSweepMinY(sweepBounds.minY);
		const RealV vSweepMaxY(sweepBounds.maxY);

		uint32_t stack[TRAVERSAL_STACK_SIZE];
		uint32_t stackSize = 0;
		stack[stackSize++] = 0;

		while (stackSize != 0)
		{
			const Node& node = nodes[stack[--stackSize]];
			if (node.maxX < sweepBounds.minX || node.minX > sweepBounds.maxX || node.maxY < sweepBounds.minY || node.minY > sweepBounds.maxY) continue;

			if (node.leftChildIndex != Node::INVALID_INDEX) // Has children.
			{
				stack[stackSize++] = node.leftChildIndex + 1;
				stack[stackSize++] = node.leftChildIndex;
				continue;
			}

			// Leaf node.
			const uint32_t leafStart = node.leafIndex * Node::KD_LEAF_SIZE;
			const Real* ECSTASY_RESTRICT leafMinXPtr = tree.leafMinX + leafStart;
			const Real* ECSTASY_RESTRICT leafMinYPtr = tree.leafMinY + leafStart;
			const Real* ECSTASY_RESTRICT leafMaxXPtr = tree.leafMaxX + leafStart;
			const Real* ECSTASY_RESTRICT leafMaxYPtr = tree.leafMaxY + leafStart;

			uint32_t overlapMask = 0;
			for (uint32_t laneOffset = 0; laneOffset < Node::KD_LEAF_SIZE; laneOffset += RealV::lanes)
			{
				const RealV vMinX = Simd::load(leafMinXPtr + laneOffset);
				const RealV vMaxX = Simd::load(leafMaxXPtr + laneOffset);
				const RealV vMinY = Simd::load(leafMinYPtr + laneOffset);
				const RealV vMaxY = Simd::load(leafMaxYPtr + laneOffset);

				const auto overlap =
					(vSweepMinX < vMaxX) & (vSweepMaxX > vMinX) &
					(vSweepMinY < vMaxY) & (vSweepMaxY > vMinY);

				overlapMask |= Simd::movemask(overlap) << laneOffset;
			}
			while (overlapMask)
			{
				const uint32_t lane = std::countr_zero(overlapMask);
				overlapMask &= overlapMask - 1;

				const ObjectDenseIndex collider = treeColliders[node.begin + lane];
				bestTime = std::fmin(bestTime, castCollider(collider, bestTime));
			}
		}
		return bestTime;
	}

	// Earliest hit time over the static and sleeping trees, in [0, 1] or 1 when nothing is hit.
	template<typename CastFn>
	__forceinline Real sweepStatic(const StaticSweepData& sweepData, const AABB& bounds, const CastFn& castCollider)
	{
		Real bestTime = Real(1);
		if (sweepData.hasStatic) bestTime = sweepTree(sweepData.staticView, bounds, bestTime, castCollider);
		if (sweepData.hasSleeping) bestTime = sweepTree(sweepData.sleepingView, bounds, bestTime, castCollider);
		return bestTime;
	}
}
