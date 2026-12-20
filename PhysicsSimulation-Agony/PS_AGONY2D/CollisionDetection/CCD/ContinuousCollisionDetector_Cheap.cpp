#include "ContinuousCollisionDetector.h"

#include "Core.h"

/*
 * Cheap mode: the mover is a core circle (radius rc), the static shape is inflated by rc:
 *   circle  -> circle (R + rc)
 *   capsule -> two end circles + two side slabs (capsule local x axis = collider rotation, like the narrow phase)
 *   box/polygon (convex) -> per edge: offset line hit inside the edge span, per vertex: circle (rc) hit. Exact.
 * The core is smaller than the real shape, so the body stops overlapping and the solver sees a contact.
 */

namespace PS_AGONY2D
{
	void ContinuousCollisionDetector::processCheap(
		IndexRange shapeRange,
		const ObjectDenseIndex* ECSTASY_RESTRICT colliderIndexPtr,
		const BodySoA& bodies,
		const ColliderSoA& colliders,
		const CcdDetail::StaticSweepData& sweepData
	)
	{
		using namespace CcdDetail;

		const MoverData movers = makeMoverData(
			bodies, colliders,
			prevComSB.data(), prevColliderXSB.data(), prevColliderYSB.data(),
			bodyHitTimeSB.data(), bodyHitShiftSB.data(), settings.fastFactor, MIN_DISPLACEMENT_SQUARED
		);
		const Real coreFraction = settings.coreFraction;

		for (size_t shapeIndex = shapeRange.begin; shapeIndex < shapeRange.end; shapeIndex++)
		{
			Mover mover;
			if (!selectMover(movers, colliderIndexPtr[shapeIndex], mover)) continue;

			const Real coreRadius = coreFraction * mover.minExtent;
			const Real bestTime = sweepStatic(sweepData, makeBounds(mover.begin, mover.end, coreRadius), [&](ObjectDenseIndex collider, Real bestSoFar)
				{
					return castCore(sweepData.shapes, collider, mover.begin, mover.delta, mover.deltaSquaredLength, coreRadius, bestSoFar);
				});

			if (bestTime < Real(1)) recordHit(movers, hitBodies, mover.body, mover.delta, bestTime);
		}
	}
}
