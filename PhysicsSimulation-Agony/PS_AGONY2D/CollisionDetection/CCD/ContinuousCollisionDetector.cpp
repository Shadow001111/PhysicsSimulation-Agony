#include "ContinuousCollisionDetector.h"
#include "Common.h"

#include "PS_AGONY2D/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

#include <algorithm>
#include <cstdio>

namespace PS_AGONY2D
{
	void ContinuousCollisionDetector::snapshotPoses(const BodySoA& bodies, const ColliderSoA& colliders)
	{
		const size_t bodyCount = bodies.getCount();
		if (prevComX.size() < bodyCount)
		{
			prevComX.resize(bodyCount);
			prevComY.resize(bodyCount);
		}

		const IndexRange dynamic = bodies.range(BodyGroup::Dynamic);
		std::copy_n(bodies.comX.data() + dynamic.begin, dynamic.size(), prevComX.data() + dynamic.begin);
		std::copy_n(bodies.comY.data() + dynamic.begin, dynamic.size(), prevComY.data() + dynamic.begin);

		const size_t colliderCount = colliders.worldPosX.size();
		if (prevColliderX.size() < colliderCount)
		{
			prevColliderX.resize(colliderCount);
			prevColliderY.resize(colliderCount);
		}

		const IndexRange cr = colliders.range(BodyGroup::Dynamic);
		std::copy_n(colliders.worldPosX.data() + cr.begin, cr.size(), prevColliderX.data() + cr.begin);
		std::copy_n(colliders.worldPosY.data() + cr.begin, cr.size(), prevColliderY.data() + cr.begin);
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
		TRACY_SCOPE_N("Continuous collision");

		const bool hasStatic = staticTree && !staticTree->empty();
		const bool hasSleeping = sleepingTree && !sleepingTree->empty();
		if (!hasStatic && !hasSleeping) return false;
		if (colliders.range(BodyGroup::Dynamic).empty()) return false;

		const CcdDetail::StaticShapes shapes = {
			colliders.worldPosX.data(), colliders.worldPosY.data(),
			colliders.worldRotationCos.data(), colliders.worldRotationSin.data(),
			colliders.shapeType.data(), colliders.shapeIndex.data(),
			circles.radius.data(),
			boxes.halfWidth.data(), boxes.halfHeight.data(),
			capsules.halfLength.data(), capsules.radius.data(),
			polygons.geometry.data()
		};

		const CcdDetail::StaticSweepData data = {
			shapes,
			hasStatic ? staticTree->view() : BroadPhaseInternal::BvhTreeView{},
			hasSleeping ? sleepingTree->view() : BroadPhaseInternal::BvhTreeView{},
			hasStatic, hasSleeping
		};

		hitBodies.clear();
		const IndexRange bodyRange = bodies.range(BodyGroup::Dynamic);
		if (bodyHitTime.size() < bodyRange.size()) bodyHitTime.resize(bodyRange.size(), Real(1));

		// TODO: Try rewriting in stages to use SIMD.
		// TODO: In tree traversal, replace the swept - AABB node test with a ray - vs - AABB slab test(nodes inflated by coreRadius).
		//		 Diagonal fast movers get a much tighter sweep than the AABB.
		//		 Also prune nodes whose entry time is greater than bestTime, and push the nearer child last so it is visited first.
		//	     (Tried that, but didn't work out).

		#define PASS(temp) temp.range(BodyGroup::Dynamic), temp.colliderIndices.data(), bodies, colliders, data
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

		if (hitBodies.empty()) return false;

		// Move bodies back along their own displacement. Translation only: rotation (cos/sin) stays valid.
		Real* ECSTASY_RESTRICT shiftedHitTimePtr = bodyHitTime.data() - bodyRange.begin;
		Real* ECSTASY_RESTRICT comXPtr = bodies.comX.data();
		Real* ECSTASY_RESTRICT comYPtr = bodies.comY.data();
		Real* ECSTASY_RESTRICT worldPosXPtr = colliders.worldPosX.data();
		Real* ECSTASY_RESTRICT worldPosYPtr = colliders.worldPosY.data();
		const Real* ECSTASY_RESTRICT prevComXPtr = prevComX.data();
		const Real* ECSTASY_RESTRICT prevComYPtr = prevComY.data();
		{
			TRACY_SCOPE_N("CCD: Shift hit bodies");
			for (const ObjectDenseIndex body : hitBodies)
			{
				const Real back = shiftedHitTimePtr[body] - Real(1);
				shiftedHitTimePtr[body] = Real(1); // Restore invariant.

				const Real shiftX = (comXPtr[body] - prevComXPtr[body]) * back;
				const Real shiftY = (comYPtr[body] - prevComYPtr[body]) * back;

				comXPtr[body] += shiftX;
				comYPtr[body] += shiftY;

				for (const ObjectDenseIndex collider : bodies.colliderIndices[body])
				{
					worldPosXPtr[collider] += shiftX;
					worldPosYPtr[collider] += shiftY;
				}
			}
		}
		return true;
	}

	size_t ContinuousCollisionDetector::getMemoryUsage() const
	{
		return
			getVectorMemoryUsage(prevComX) +
			getVectorMemoryUsage(prevComY) +
			getVectorMemoryUsage(prevColliderX) +
			getVectorMemoryUsage(prevColliderY) +
			getVectorMemoryUsage(hitBodies) +
			getVectorMemoryUsage(bodyHitTime);
	}
}