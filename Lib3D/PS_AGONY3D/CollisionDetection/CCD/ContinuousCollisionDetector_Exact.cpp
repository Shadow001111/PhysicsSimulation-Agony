#include "ContinuousCollisionDetector.h"

#include "Exact.h"

/*
 * Exact mode: the mover is its real shape.
 *   sphere mover -> core cast with the sphere radius.
 *   box mover -> ray vs rounded box (static sphere), swept separating axis test (static box or polyhedron).
 *   polyhedron mover -> ray vs rounded hull (static sphere), swept separating axis test (static box or polyhedron).
 *   capsule mover, or static capsule -> ray against the parts of the Minkowski sum.
 * The hit time is moved slightly later, so the body keeps a small overlap and the solver sees a contact.
 * A start already overlapping and moving inward (more than the overlap left at impact) is a hit at time 0.
 */

namespace PS_AGONY3D
{
	template<ColliderShapeType Type>
	void ContinuousCollisionDetector::processExact(
		IndexRange shapeRange,
		const DenseIndex* ECSTASY_RESTRICT colliderIndexPtr,
		const BodySoA& bodies,
		const ColliderSoA& colliders,
		const CcdDetail::StaticSweepData& sweepData
	)
	{
		using namespace CcdDetail;

		const MoverData movers = makeMoverData(
			bodies, colliders,
			prevComSB.data(), prevColliderXSB.data(), prevColliderYSB.data(), prevColliderZSB.data(),
			bodyHitTimeSB.data(), bodyHitShiftSB.data(), settings.fastFactor, MIN_DISPLACEMENT_SQUARED
		);
		const Real penetrationFraction = settings.penetrationFraction;

		for (size_t shapeIndex = shapeRange.begin; shapeIndex < shapeRange.end; shapeIndex++)
		{
			const DenseIndex colliderIndex = colliderIndexPtr[shapeIndex];
			Mover mover;
			if (!selectMover(movers, colliderIndex, mover))
			{
				continue;
			}

			const Real skin = penetrationFraction * mover.minExtent;
			Real bestTime = Real(1);
			if constexpr (Type == ColliderShapeType::Sphere)
			{
				const Real radius = sweepData.shapes.sphereRadius[sweepData.shapes.shapeIndex[colliderIndex]];
				bestTime = sweepStatic(sweepData, makeBounds(mover.begin, mover.end, radius), [&](DenseIndex collider, Real bestSoFar)
					{
						return castCore(sweepData.shapes, collider, mover.begin, mover.delta, mover.deltaSquaredLength, radius, bestSoFar, skin);
					});
			}
			else if constexpr (Type == ColliderShapeType::Box)
			{
				const DenseIndex boxIndex = sweepData.shapes.shapeIndex[colliderIndex];
				const MovingBox moving{
					Vec3(sweepData.shapes.boxHalfWidth[boxIndex], sweepData.shapes.boxHalfHeight[boxIndex], sweepData.shapes.boxHalfDepth[boxIndex]),
					sweepData.shapes.rotation[colliderIndex],
					sweepData.shapes.maxExtent[colliderIndex]
				};
				bestTime = sweepStatic(sweepData, makeBounds(mover.begin, mover.end, moving.maxExtent), [&](DenseIndex collider, Real bestSoFar)
					{
						return castMovingBox(sweepData.shapes, collider, moving, mover.begin, mover.delta, mover.deltaSquaredLength, bestSoFar, skin);
					});
			}
			else if constexpr (Type == ColliderShapeType::Polyhedron)
			{
				const MovingHull moving{
					sweepData.shapes.polyhedra[sweepData.shapes.shapeIndex[colliderIndex]].view(),
					sweepData.shapes.rotation[colliderIndex],
					sweepData.shapes.maxExtent[colliderIndex]
				};
				bestTime = sweepStatic(sweepData, makeBounds(mover.begin, mover.end, moving.maxExtent), [&](DenseIndex collider, Real bestSoFar)
					{
						return castMovingHull(sweepData.shapes, collider, moving, mover.begin, mover.delta, mover.deltaSquaredLength, bestSoFar, skin);
					});
			}
			else if constexpr (Type == ColliderShapeType::Capsule)
			{
				const DenseIndex capsuleIndex = sweepData.shapes.shapeIndex[colliderIndex];
				const MovingCapsule moving{
					capsuleAxis(sweepData.shapes.rotation[colliderIndex]) * sweepData.shapes.capsuleHalfLength[capsuleIndex],
					sweepData.shapes.capsuleRadius[capsuleIndex],
					sweepData.shapes.maxExtent[colliderIndex]
				};
				bestTime = sweepStatic(sweepData, makeBounds(mover.begin, mover.end, moving.maxExtent), [&](DenseIndex collider, Real bestSoFar)
					{
						return castMovingCapsule(sweepData.shapes, collider, moving, mover.begin, mover.delta, mover.deltaSquaredLength, bestSoFar, skin);
					});
			}

			if (bestTime >= Real(1))
			{
				continue;
			}

			if (bestTime > Real(0))
			{
				bestTime = std::fmin(bestTime + skin / std::sqrt(mover.deltaSquaredLength), Real(1));
			}
			if (bestTime < Real(1))
			{
				recordHit(movers, hitBodies, mover.body, mover.delta, bestTime);
			}
		}
	}

	#define INSTANTIATE(type) \
	template void ContinuousCollisionDetector::processExact<type>( \
		IndexRange, const DenseIndex*, const BodySoA&, const ColliderSoA&, const CcdDetail::StaticSweepData&)

	INSTANTIATE(ColliderShapeType::Sphere);
	INSTANTIATE(ColliderShapeType::Box);
	INSTANTIATE(ColliderShapeType::Polyhedron);
	INSTANTIATE(ColliderShapeType::Capsule);

	#undef INSTANTIATE
}