#include "LeftOutFunctions.h"

#include "PS_AGONY2D/Simd.h"
#include "PS_AGONY2D/Constants.h"
#include "PS_AGONY2D/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

namespace PS_AGONY2D
{
    void wrapBodyRotations(BodySoA& bodies, IndexRange range)
    {
        TRACY_SCOPE_NC("Wrap body rotations", PS_AGONY2D::Profiling::Color::Cyan);

        // Get pointers.
        Real* ECSTASY_RESTRICT rotationPtr = bodies.rotation.data();
        Real* ECSTASY_RESTRICT rotationWrapCountPtr = bodies.renderRotationWrapCount.data();

        // Precompute.
        const RealSimd oneV(1);
        const RealSimd twoPIV(Constants::TWO_PI);
        const RealSimd invTwoPIV(Real(1) / Constants::TWO_PI);

        // Wrap.
        size_t i = range.begin;
        for (; i + RealSimd::lanes <= range.end; i += RealSimd::lanes)
        {
            RealSimd rot = Simd::loadu(rotationPtr + i);
            RealSimd oldWrapCount = Simd::loadu(rotationWrapCountPtr + i);

            RealSimd wrapCount = Simd::roundTowardsZero(rot * invTwoPIV);
            rot = Simd::negMulAdd(
                wrapCount,
                twoPIV,
                rot
            );

            RealSimd isRotNegativeMask = Simd::maskToSimd(rot < RealSimd(0));
            rot += isRotNegativeMask & twoPIV;
            wrapCount -= isRotNegativeMask & oneV;

            Simd::storeu(rotationPtr + i, rot);
            Simd::storeu(rotationWrapCountPtr + i, oldWrapCount + wrapCount);
        }
        for (; i < range.end; i++)
        {
            Real rot = rotationPtr[i];
            Real wrapCount = std::trunc(rot * Constants::INV_TWO_PI);
            rot -= wrapCount * Constants::TWO_PI;

            Real isRotNegativeMask = rot < 0;
            rot += isRotNegativeMask * Constants::TWO_PI;
            wrapCount -= isRotNegativeMask;

            rotationPtr[i] = rot;
            rotationWrapCountPtr[i] += wrapCount;
        }
    }

    void wrapColliderRotations(ColliderSoA& colliders, IndexRange range)
    {
        TRACY_SCOPE_NC("Wrap collider rotations", PS_AGONY2D::Profiling::Color::Cyan);

        // Get pointers.
        Real* ECSTASY_RESTRICT rotationPtr = colliders.worldRotation.data();

        // Precompute.
        const RealSimd twoPIV(Constants::TWO_PI);
        const RealSimd invTwoPIV(Real(1) / Constants::TWO_PI);

        // Wrap.
        size_t i = range.begin;
        for (; i + RealSimd::lanes <= range.end; i += RealSimd::lanes)
        {
            RealSimd rot = Simd::loadu(rotationPtr + i);

            RealSimd wrapCount = Simd::roundTowardsZero(rot * invTwoPIV);
            rot = Simd::negMulAdd(
                wrapCount,
                twoPIV,
                rot
            );

            RealSimd isRotNegativeMask = Simd::maskToSimd(rot < RealSimd(0));
            rot += isRotNegativeMask & twoPIV;

            Simd::storeu(rotationPtr + i, rot);
        }
        for (; i < range.end; i++)
        {
            Real rot = rotationPtr[i];
            Real wrapCount = std::trunc(rot * Constants::INV_TWO_PI);
            rot -= wrapCount * Constants::TWO_PI;

            Real isRotNegativeMask = rot < 0;
            rot += isRotNegativeMask * Constants::TWO_PI;

            rotationPtr[i] = rot;
        }
    }
}