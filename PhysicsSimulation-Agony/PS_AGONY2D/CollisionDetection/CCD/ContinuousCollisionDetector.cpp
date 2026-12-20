#include "ContinuousCollisionDetector.h"
#include "Common.h"

#include "PS_AGONY2D/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

#include <algorithm>
#include <iostream>

namespace PS_AGONY2D
{
	void ContinuousCollisionDetector::setScratchPool(ScratchPool& scratchPool)
	{
		scratchPoolPtr = &scratchPool;
	}

	void ContinuousCollisionDetector::snapshotPoses(const BodySoA& bodies, const ColliderSoA& colliders)
	{
		if (!scratchPoolPtr) [[unlikely]]
		{
			std::cerr << "[CCD][snapshotPoses]: 'scratchPoolPtr' is null.\n";
			return;
		}

		const size_t bodyCount = bodies.getCount();
		const size_t colliderCount = colliders.getCount();

		const IndexRange dynamicBodies = bodies.range(BodyGroup::Dynamic);
		const IndexRange dynamicColliders = colliders.range(BodyGroup::Dynamic);

		// Resize scratch data (doesn't shrink).
		// TODO: Reserve for dynamic bodies only. Dynamic bodies are stored together with no spaces.
		prevComSB = scratchPoolPtr->acquire<Vec2>(bodyCount);
		prevColliderXSB = scratchPoolPtr->acquire<Real>(colliderCount);
		prevColliderYSB = scratchPoolPtr->acquire<Real>(colliderCount);

		// Copy data.
		std::copy_n(bodies.com.data() + dynamicBodies.begin, dynamicBodies.size(), prevComSB.data() + dynamicBodies.begin);
		std::copy_n(colliders.worldPosX.data() + dynamicColliders.begin, dynamicColliders.size(), prevColliderXSB.data() + dynamicColliders.begin);
		std::copy_n(colliders.worldPosY.data() + dynamicColliders.begin, dynamicColliders.size(), prevColliderYSB.data() + dynamicColliders.begin);
	}

	bool ContinuousCollisionDetector::resolve(
		BodySoA& bodies,
		ColliderSoA& colliders,
		const CircleSoA& circles,
		const BoxSoA& boxes,
		const PolygonSoA& polygons,
		const CapsuleSoA& capsules,
		const BroadPhaseInternal::BvhTree* staticTree,
		const BroadPhaseInternal::BvhTree* sleepingTree
	)
	{
		if (!scratchPoolPtr) [[unlikely]]
		{
			std::cerr << "[CCD][resolve]: 'scratchPoolPtr' is null.\n";
			return false;
		}

		TRACY_SCOPE_N("Continuous collision");

		const bool hasStatic = staticTree && !staticTree->empty();
		const bool hasSleeping = sleepingTree && !sleepingTree->empty();
		if (!hasStatic && !hasSleeping)
		{
			giveScratchBack();
			return false;
		}
		if (colliders.range(BodyGroup::Dynamic).empty())
		{
			giveScratchBack();
			return false;
		}

		const CcdDetail::StaticShapes shapes = {
			colliders.worldPosX.data(), colliders.worldPosY.data(),
			colliders.worldRotationCos.data(), colliders.worldRotationSin.data(),
			colliders.maxExtent.data(),
			colliders.shapeType.data(), colliders.shapeIndex.data(),
			circles.radius.data(),
			boxes.halfWidth.data(), boxes.halfHeight.data(),
			capsules.halfLength.data(), capsules.radius.data(),
			polygons.geometry.data()
		};

		const CcdDetail::StaticSweepData sweepData = {
			shapes,
			hasStatic ? staticTree->view() : BroadPhaseInternal::BvhTreeView{},
			hasSleeping ? sleepingTree->view() : BroadPhaseInternal::BvhTreeView{},
			hasStatic, hasSleeping
		};

		hitBodies.clear();
		const IndexRange bodyRange = bodies.range(BodyGroup::Dynamic);

		{
			const size_t bodyCount = bodyRange.size();

			bodyHitShiftSB = scratchPoolPtr->acquire<Vec2>(bodyCount);
			bodyHitTimeSB = scratchPoolPtr->acquire<Real>();

			const size_t oldSize = bodyHitTimeSB.capacity();
			if (oldSize < bodyCount)
			{
				bodyHitTimeSB.grow(bodyCount);
				for (size_t i = oldSize; i < bodyCount; i++)
				{
					bodyHitTimeSB.data()[i] = Real(1);
				}
			}
		}

		// TODO: Try rewriting in stages to use SIMD.
		// TODO: In tree traversal, replace the swept - AABB node test with a ray - vs - AABB slab test(nodes inflated by coreRadius).
		//		 Diagonal fast movers get a much tighter sweep than the AABB.
		//		 Also prune nodes whose entry time is greater than bestTime, and push the nearer child last so it is visited first.
		//	     (Tried that, but didn't work out).

		#define PASS(shapeSoA) shapeSoA.range(BodyGroup::Dynamic), shapeSoA.colliderIndices.data(), bodies, colliders, sweepData
		if (settings.cheapMode)
		{
			{
				TRACY_SCOPE_N("CCD: Circles");
				processCheap(PASS(circles));
			}
			{
				TRACY_SCOPE_N("CCD: Boxes");
				processCheap(PASS(boxes));
			}
			{
				TRACY_SCOPE_N("CCD: Polygons");
				processCheap(PASS(polygons));
			}
			{
				TRACY_SCOPE_N("CCD: Capsules");
				processCheap(PASS(capsules));
			}
		}
		else
		{
			{
				TRACY_SCOPE_N("CCD: Circles");
				processExact<ColliderShapeType::Circle>(PASS(circles));
			}
			{
				TRACY_SCOPE_N("CCD: Boxes");
				processExact<ColliderShapeType::Box>(PASS(boxes));
			}
			{
				TRACY_SCOPE_N("CCD: Polygons");
				processExact<ColliderShapeType::Polygon>(PASS(polygons));
			}
			{
				TRACY_SCOPE_N("CCD: Capsules");
				processExact<ColliderShapeType::Capsule>(PASS(capsules));
			}
		}
		#undef PASS

		if (hitBodies.empty())
		{
			giveScratchBack();
			return false;
		}

		// Move bodies back by the shift of the collider that hit first. Translation only: rotation (cos/sin) stays valid.
		Real* ECSTASY_RESTRICT shiftedHitTimePtr = bodyHitTimeSB.data() - bodyRange.begin;
		Vec2* ECSTASY_RESTRICT comPtr = bodies.com.data();
		Real* ECSTASY_RESTRICT worldPosXPtr = colliders.worldPosX.data();
		Real* ECSTASY_RESTRICT worldPosYPtr = colliders.worldPosY.data();
		const Vec2* ECSTASY_RESTRICT shiftedHitShiftPtr = bodyHitShiftSB.data() - bodyRange.begin;
		{
			TRACY_SCOPE_N("CCD: Shift hit bodies");
			for (const ObjectDenseIndex body : hitBodies)
			{
				shiftedHitTimePtr[body] = Real(1); // Restore invariant.

				const Vec2 shift = shiftedHitShiftPtr[body];

				comPtr[body] += shift;

				for (const ObjectDenseIndex collider : bodies.colliderIndices[body])
				{
					worldPosXPtr[collider] += shift.x;
					worldPosYPtr[collider] += shift.y;
				}
			}
		}
		giveScratchBack();
		return true;
	}

	size_t ContinuousCollisionDetector::getMemoryUsage() const
	{
		return getVectorMemoryUsage(hitBodies);
	}

	void ContinuousCollisionDetector::giveScratchBack()
	{
		scratchPoolPtr->giveBack(prevComSB);
		scratchPoolPtr->giveBack(prevColliderXSB);
		scratchPoolPtr->giveBack(prevColliderYSB);
		scratchPoolPtr->giveBack(bodyHitTimeSB);
		scratchPoolPtr->giveBack(bodyHitShiftSB);
	}
}