#include "../NarrowPhaseCollisionDetector.h"
#include "../Constants.h"
#include "../HelperMethods.h"

#include "PS_AGONY2D/Simd.h"
#include "PS_AGONY2D/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

#include <bit>

namespace PS_AGONY2D
{
    void NarrowPhaseCollisionDetector::collisionCircleCapsule(
        std::span<const ObjectPair> pairs,
        CacheLineAlignedVector<CollisionData>& outCollisionData)
    {
        TRACY_SCOPE_N("Circle-capsule collision");

        const Real* ECSTASY_RESTRICT positionXPtr = colliders.worldPosX;
        const Real* ECSTASY_RESTRICT positionYPtr = colliders.worldPosY;
        const Real* ECSTASY_RESTRICT rotationCosPtr = colliders.worldRotationCos;
        const Real* ECSTASY_RESTRICT rotationSinPtr = colliders.worldRotationSin;
        const ObjectDenseIndex* ECSTASY_RESTRICT shapeIndexPtr = colliders.shapeIndex;

        const Real* ECSTASY_RESTRICT circleRadiusPtr = circles.radius;
        const Real* ECSTASY_RESTRICT halfLengthPtr = capsules.halfLength;
        const Real* ECSTASY_RESTRICT capsuleRadiusPtr = capsules.radius;

        const size_t pairCount = pairs.size();
        size_t i = 0;
        {
            ObjectPair colliderPairsBatch[RealV::lanes];

            alignas(RealV::bytes) Real positionAXBatch[RealV::lanes];
            alignas(RealV::bytes) Real positionAYBatch[RealV::lanes];

            alignas(RealV::bytes) Real positionBXBatch[RealV::lanes];
            alignas(RealV::bytes) Real positionBYBatch[RealV::lanes];

            alignas(RealV::bytes) Real cosBBatch[RealV::lanes];
            alignas(RealV::bytes) Real sinBBatch[RealV::lanes];

            alignas(RealV::bytes) Real radiusABatch[RealV::lanes];
            alignas(RealV::bytes) Real halfLengthBBatch[RealV::lanes];
            alignas(RealV::bytes) Real radiusBBatch[RealV::lanes];

            alignas(RealV::bytes) Real normalXBatch[RealV::lanes];
            alignas(RealV::bytes) Real normalYBatch[RealV::lanes];
            alignas(RealV::bytes) Real depthBatch[RealV::lanes];

            const RealV zero(Real(0));
            const RealV one(Real(1));

            for (; i + RealV::lanes <= pairCount; i += RealV::lanes)
            {
                for (size_t j = 0; j < RealV::lanes; j++)
                {
                    const auto pair = pairs[i + j];
                    colliderPairsBatch[j] = pair;

                    const ObjectDenseIndex indexA = pair.a;
                    const ObjectDenseIndex indexB = pair.b;

                    positionAXBatch[j] = positionXPtr[indexA];
                    positionAYBatch[j] = positionYPtr[indexA];
                    positionBXBatch[j] = positionXPtr[indexB];
                    positionBYBatch[j] = positionYPtr[indexB];

                    cosBBatch[j] = rotationCosPtr[indexB];
                    sinBBatch[j] = rotationSinPtr[indexB];

                    const ObjectDenseIndex shapeA = shapeIndexPtr[indexA];
                    const ObjectDenseIndex shapeB = shapeIndexPtr[indexB];

                    radiusABatch[j] = circleRadiusPtr[shapeA];
                    halfLengthBBatch[j] = halfLengthPtr[shapeB];
                    radiusBBatch[j] = capsuleRadiusPtr[shapeB];
                }

                const RealV positionAX = Simd::load(positionAXBatch);
                const RealV positionAY = Simd::load(positionAYBatch);
                const RealV positionBX = Simd::load(positionBXBatch);
                const RealV positionBY = Simd::load(positionBYBatch);

                const RealV cosB = Simd::load(cosBBatch);
                const RealV sinB = Simd::load(sinBBatch);

                const RealV radiusA = Simd::load(radiusABatch);
                const RealV halfLengthB = Simd::load(halfLengthBBatch);
                const RealV radiusB = Simd::load(radiusBBatch);

                const RealV dX = positionAX - positionBX;
                const RealV dY = positionAY - positionBY;

                // Circle center -> closest point of the capsule core: clamp(t, -halfLength, halfLength).
                const RealV negHalfLength = zero - halfLengthB;
                const RealV alongAxis = dX * cosB + dY * sinB;
                const RealV clampedLow = Simd::blendv(alongAxis, negHalfLength, alongAxis < negHalfLength);
                const RealV t = Simd::blendv(clampedLow, halfLengthB, halfLengthB < clampedLow);

                const RealV deltaX = cosB * t - dX;
                const RealV deltaY = sinB * t - dY;

                const RealV radiusSum = radiusA + radiusB;
                const RealV squaredDistance = deltaX * deltaX + deltaY * deltaY;

                unsigned int collisionMask = Simd::movemask(squaredDistance < radiusSum * radiusSum);
                if (collisionMask == 0) continue;

                const RealV distance = Simd::sqrt(squaredDistance);
                const RealV invDistance = one / distance;
                const auto isCloseToZeroMask = distance < RealV(ZERO_DIVISION_BOUNDARY);

                // Circle center on the core: push out along the capsule side, away from the circle's side.
                const RealV sideOffset = dY * cosB - dX * sinB;
                const auto flipMask = sideOffset < zero;
                const RealV fallbackX = Simd::blendv(sinB, -sinB, flipMask);
                const RealV fallbackY = Simd::blendv(-cosB, cosB, flipMask);

                const RealV normalX = Simd::blendv(deltaX * invDistance, fallbackX, isCloseToZeroMask);
                const RealV normalY = Simd::blendv(deltaY * invDistance, fallbackY, isCloseToZeroMask);
                const RealV depth = radiusSum - distance;

                Simd::store(normalXBatch, normalX);
                Simd::store(normalYBatch, normalY);
                Simd::store(depthBatch, depth);

                while (collisionMask != 0)
                {
                    const int lane = std::countr_zero(collisionMask);
                    collisionMask &= collisionMask - 1;

                    const ObjectPair pair = colliderPairsBatch[lane];
                    const Vec2 normal{ normalXBatch[lane], normalYBatch[lane] };
                    const Vec2 positionA{ positionAXBatch[lane], positionAYBatch[lane] };

                    outCollisionData.emplace_back(
                        pair.a, pair.b,
                        normal,
                        depthBatch[lane],
                        1,
                        positionA + normal * radiusABatch[lane],
                        Vec2(),
                        0,
                        0
                    );
                }
            }
        }
        for (; i < pairCount; i++)
        {
            auto [indexA, indexB] = pairs[i];

            const Vec2 positionA = { positionXPtr[indexA], positionYPtr[indexA] };
            const Vec2 positionB = { positionXPtr[indexB], positionYPtr[indexB] };

            const Real cosB = rotationCosPtr[indexB];
            const Real sinB = rotationSinPtr[indexB];

            const ObjectDenseIndex shapeA = shapeIndexPtr[indexA];
            const ObjectDenseIndex shapeB = shapeIndexPtr[indexB];

            const Real radiusA = circleRadiusPtr[shapeA];
            const Real halfLengthB = halfLengthPtr[shapeB];
            const Real radiusB = capsuleRadiusPtr[shapeB];

            const Vec2 axisB = { cosB, sinB };
            const Vec2 d = positionA - positionB;

            // Circle center -> closest point of the capsule core.
            const Real t = clampValue(glm::dot(d, axisB), -halfLengthB, halfLengthB);
            const Vec2 delta = axisB * t - d;

            const Real radiusSum = radiusA + radiusB;
            const Real squaredDistance = glm::dot(delta, delta);
            if (squaredDistance >= radiusSum * radiusSum) continue;

            const Real distance = std::sqrt(squaredDistance);
            const Real depth = radiusSum - distance;

            Vec2 normal;
            if (distance < ZERO_DIVISION_BOUNDARY) [[unlikely]]
            {
                // Circle center on the core: push out along the capsule side, away from the circle's side.
                normal = { sinB, -cosB };
                flipSignIfNegative(normal, d.x * sinB + d.y * cosB);
            }
            else
            {
                normal = delta * (Real(1) / distance);
            }

            outCollisionData.emplace_back(
                indexA, indexB,
                normal,
                depth,
                1,
                positionA + normal * radiusA,
                Vec2(),
                0,
                0
            );
        }
    }
}