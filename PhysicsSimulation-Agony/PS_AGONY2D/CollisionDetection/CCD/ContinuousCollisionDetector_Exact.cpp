#include "ContinuousCollisionDetector.h"

#include "Exact.h"

/*
 * Exact mode: the mover is its real shape, a convex core (point, segment or polygon) plus a radius.
 *   circle mover -> core cast with the circle radius.
 *   other movers -> the static core and the point reflected mover core are merged by edge angle into one convex polygon,
 *                   which is cast with the radius sum.
 * The hit time is moved slightly later, so the body keeps a small overlap and the solver sees a contact.
 * A start already overlapping and moving inward (more than the overlap left at impact) is a hit at time 0.
 */

namespace PS_AGONY2D
{
	template<ColliderShapeType Type>
	void ContinuousCollisionDetector::processExact(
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
		[[maybe_unused]] const Real* ECSTASY_RESTRICT maxExtentPtr = colliders.maxExtent.data();
		[[maybe_unused]] const Real* ECSTASY_RESTRICT rotationCosPtr = colliders.worldRotationCos.data();
		[[maybe_unused]] const Real* ECSTASY_RESTRICT rotationSinPtr = colliders.worldRotationSin.data();
		const Real penetrationFraction = settings.penetrationFraction;

		for (size_t shapeIndex = shapeRange.begin; shapeIndex < shapeRange.end; shapeIndex++)
		{
			const ObjectDenseIndex colliderIndex = colliderIndexPtr[shapeIndex];
			Mover mover;
			if (!selectMover(movers, colliderIndex, mover)) continue;

			const Real skin = penetrationFraction * mover.minExtent;
			Real bestTime;
			if constexpr (Type == ColliderShapeType::Circle)
			{
				const Real radius = sweepData.shapes.circleRadius[sweepData.shapes.shapeIndex[colliderIndex]];
				bestTime = sweepStatic(sweepData, makeBounds(mover.begin, mover.end, radius), [&](ObjectDenseIndex collider, Real bestSoFar)
					{
						return castCore(sweepData.shapes, collider, mover.begin, mover.delta, mover.deltaSquaredLength, radius, bestSoFar, skin);
					});
			}
			else
			{
				const MovingShape moving = makeMovingShape<Type>(
					sweepData.shapes, sweepData.shapes.shapeIndex[colliderIndex], maxExtentPtr[colliderIndex], rotationCosPtr[colliderIndex], rotationSinPtr[colliderIndex]
				);
				bestTime = sweepStatic(sweepData, makeBounds(mover.begin, mover.end, maxExtentPtr[colliderIndex]), [&](ObjectDenseIndex collider, Real bestSoFar)
					{
						return castMoving(sweepData.shapes, collider, moving, mover.begin, mover.delta, mover.deltaSquaredLength, bestSoFar, skin);
					});
			}

			if (bestTime >= Real(1)) continue;

			if (bestTime > Real(0)) bestTime = std::fmin(bestTime + skin / std::sqrt(mover.deltaSquaredLength), Real(1));
			if (bestTime < Real(1)) recordHit(movers, hitBodies, mover.body, mover.delta, bestTime);
		}
	}

	#define INSTANTIATE(type) \
	template void ContinuousCollisionDetector::processExact<type>( \
		IndexRange, const ObjectDenseIndex*, const BodySoA&, const ColliderSoA&, const CcdDetail::StaticSweepData&)

	INSTANTIATE(ColliderShapeType::Circle);
	INSTANTIATE(ColliderShapeType::Box);
	INSTANTIATE(ColliderShapeType::Polygon);
	INSTANTIATE(ColliderShapeType::Capsule);

	#undef INSTANTIATE
}
