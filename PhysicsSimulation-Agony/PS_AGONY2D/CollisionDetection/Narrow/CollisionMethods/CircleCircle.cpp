#include "../NarrowPhaseCollisionDetector.h"
#include "../Constants.h"

#include "PS_AGONY2D/Simd.h"
#include "PS_AGONY2D/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

#include <bit>

namespace PS_AGONY2D
{
    void NarrowPhaseCollisionDetector::collisionCircleCircle(
        std::span<const ObjectPair> pairs,
        CacheLineAlignedVector<CollisionData>& outCollisionData)
    {
        TRACY_SCOPE_N("Circle-circle collision");

        const Real* ECSTASY_RESTRICT positionXPtr = colliders.worldPosX;
        const Real* ECSTASY_RESTRICT positionYPtr = colliders.worldPosY;
        const ObjectDenseIndex* ECSTASY_RESTRICT shapeIndexPtr = colliders.shapeIndex;

        const Real* ECSTASY_RESTRICT radiusPtr = circles.radius;

        const size_t pairCount = pairs.size();
        size_t i = 0;
        if constexpr (true)
        {
            ObjectPair colliderPairsBatch[RealV::lanes];

            alignas(RealV::bytes) Real positionAXBatch[RealV::lanes];
            alignas(RealV::bytes) Real positionAYBatch[RealV::lanes];

            alignas(RealV::bytes) Real positionBXBatch[RealV::lanes];
            alignas(RealV::bytes) Real positionBYBatch[RealV::lanes];

            alignas(RealV::bytes) Real radiusABatch[RealV::lanes];
            alignas(RealV::bytes) Real radiusBBatch[RealV::lanes];

            alignas(RealV::bytes) Real normalXBatch[RealV::lanes];
            alignas(RealV::bytes) Real normalYBatch[RealV::lanes];

            alignas(RealV::bytes) Real depthBatch[RealV::lanes];

            const RealV normalBX(DEFAULT_NORMAL.x);
            const RealV normalBY(DEFAULT_NORMAL.y);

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

                    const ObjectDenseIndex shapeA = shapeIndexPtr[indexA];
                    const ObjectDenseIndex shapeB = shapeIndexPtr[indexB];

                    radiusABatch[j] = radiusPtr[shapeA];
                    radiusBBatch[j] = radiusPtr[shapeB];
                }

                const RealV positionAX = Simd::load(positionAXBatch);
                const RealV positionAY = Simd::load(positionAYBatch);
                const RealV positionBX = Simd::load(positionBXBatch);
                const RealV positionBY = Simd::load(positionBYBatch);

                const RealV radiusA = Simd::load(radiusABatch);
                const RealV radiusB = Simd::load(radiusBBatch);

                const RealV deltaPositionX = positionBX - positionAX;
                const RealV deltaPositionY = positionBY - positionAY;

                const RealV radiusSum = radiusA + radiusB;
                const RealV radiusSumSquared = radiusSum * radiusSum;

                const RealV squaredDistance = deltaPositionX * deltaPositionX + deltaPositionY * deltaPositionY;

                const auto isCollidingMask = squaredDistance < radiusSumSquared;

                unsigned int collisionMask = Simd::movemask(isCollidingMask);
                if (collisionMask == 0) continue;

                const RealV distance = Simd::sqrt(squaredDistance);
                const RealV depth = radiusSum - distance;

                const auto isCloseToZeroMask = distance < RealV(ZERO_DIVISION_BOUNDARY);

                const RealV invDistance = RealV(1) / distance;

                const RealV normalAX = deltaPositionX * invDistance;
                const RealV normalAY = deltaPositionY * invDistance;

                const RealV normalX = Simd::blendv(normalAX, normalBX, isCloseToZeroMask);
                const RealV normalY = Simd::blendv(normalAY, normalBY, isCloseToZeroMask);

                Simd::store(normalXBatch, normalX);
                Simd::store(normalYBatch, normalY);
                Simd::store(depthBatch, depth);

                while (collisionMask != 0)
                {
                    const int lane = std::countr_zero(collisionMask);
                    collisionMask &= collisionMask - 1;

                    const ObjectPair pair = colliderPairsBatch[lane];
                    const Vec2 normal{ normalXBatch[lane], normalYBatch[lane] };
                    const Real depth = depthBatch[lane];
                    const Vec2 positionA{ positionAXBatch[lane], positionAYBatch[lane] };
                    const Real radiusA = radiusABatch[lane];

                    outCollisionData.emplace_back(
                        pair.a, pair.b,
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
        for (; i < pairCount; i++)
        {
            auto [indexA, indexB] = pairs[i];

            const Vec2 positionA = { positionXPtr[indexA], positionYPtr[indexA] };
            const Vec2 positionB = { positionXPtr[indexB], positionYPtr[indexB] };

            const ObjectDenseIndex shapeA = shapeIndexPtr[indexA];
            const ObjectDenseIndex shapeB = shapeIndexPtr[indexB];

            const Real radiusA = radiusPtr[shapeA];
            const Real radiusB = radiusPtr[shapeB];

            const Vec2 deltaPosition = positionB - positionA;
            const Real radiusSum = radiusA + radiusB;
            const Real squaredDistance = glm::dot(deltaPosition, deltaPosition);

            if (squaredDistance >= radiusSum * radiusSum) continue;

            const Real distance = std::sqrt(squaredDistance);
            const Real depth = radiusSum - distance;

            Vec2 normal;
            if (distance < ZERO_DIVISION_BOUNDARY) [[unlikely]]
            {
                normal = { DEFAULT_NORMAL.x, DEFAULT_NORMAL.y };
            }
            else
            {
                const Real invDistance = Real(1.0) / distance;
                normal = deltaPosition * invDistance;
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