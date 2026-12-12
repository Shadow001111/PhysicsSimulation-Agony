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
		const CcdDetail::StaticSweepData& data
	)
	{
		using namespace CcdDetail;

		const MoverData movers = makeMoverData(
			bodies, colliders,
			prevComX.data(), prevComY.data(), prevColliderX.data(), prevColliderY.data(),
			bodyHitTime.data(), settings.fastFactor, MIN_DISPLACEMENT_SQ
		);
		[[maybe_unused]] const Real* ECSTASY_RESTRICT maxExtentPtr = colliders.maxExtent.data();
		[[maybe_unused]] const Real* ECSTASY_RESTRICT rotationCosPtr = colliders.worldRotationCos.data();
		[[maybe_unused]] const Real* ECSTASY_RESTRICT rotationSinPtr = colliders.worldRotationSin.data();
		const Real penetrationFraction = settings.penetrationFraction;

		for (size_t shapeIndex = shapeRange.begin; shapeIndex < shapeRange.end; shapeIndex++)
		{
			const ObjectDenseIndex colliderIndex = colliderIndexPtr[shapeIndex];
			Mover mover;
			if (!selectMover(movers, colliderIndex, mover))
			{
				continue;
			}

			const Real skin = penetrationFraction * mover.minExtent;
			Real bestTime;
			if constexpr (Type == ColliderShapeType::Circle)
			{
				const Real radius = data.shapes.circleRadius[data.shapes.shapeIndex[colliderIndex]];
				bestTime = sweepStatic(data, makeBounds(mover.start, mover.end, radius), [&](ObjectDenseIndex collider, Real best)
					{
						const Real t = castCore(data.shapes, collider, mover.start, mover.d, mover.dd, radius, best, skin);
						return t;
					});
			}
			else
			{
				const MovingShape moving = makeMovingShape<Type>(
					data.shapes, data.shapes.shapeIndex[colliderIndex], rotationCosPtr[colliderIndex], rotationSinPtr[colliderIndex]
				);
				bestTime = sweepStatic(data, makeBounds(mover.start, mover.end, maxExtentPtr[colliderIndex]), [&](ObjectDenseIndex collider, Real best)
					{
						const Real t = castMoving(data.shapes, collider, moving, mover.start, mover.d, mover.dd, best, skin);
						return t;
					});
			}

			if (bestTime >= Real(1)) continue;

			if (bestTime > Real(0)) bestTime = std::fmin(bestTime + skin / std::sqrt(mover.dd), Real(1));
			if (bestTime < Real(1)) recordHit(movers, hitBodies, mover.body, bestTime);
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