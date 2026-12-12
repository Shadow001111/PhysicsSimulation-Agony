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
		const CcdDetail::StaticSweepData& data
	)
	{
		using namespace CcdDetail;

		const MoverData movers = makeMoverData(
			bodies, colliders,
			prevComX.data(), prevComY.data(), prevColliderX.data(), prevColliderY.data(),
			bodyHitTime.data(), settings.fastFactor, MIN_DISPLACEMENT_SQ
		);
		const Real coreFraction = settings.coreFraction;

		for (size_t shapeIndex = shapeRange.begin; shapeIndex < shapeRange.end; shapeIndex++)
		{
			Mover mover;
			if (!selectMover(movers, colliderIndexPtr[shapeIndex], mover)) continue;

			const Real coreRadius = coreFraction * mover.minExtent;
			const Real bestTime = sweepStatic(data, makeBounds(mover.start, mover.end, coreRadius), [&](ObjectDenseIndex collider, Real best)
				{
					return castCore(data.shapes, collider, mover.start, mover.d, mover.dd, coreRadius, best);
				});

			if (bestTime < Real(1)) recordHit(movers, hitBodies, mover.body, bestTime);
		}
	}
}
