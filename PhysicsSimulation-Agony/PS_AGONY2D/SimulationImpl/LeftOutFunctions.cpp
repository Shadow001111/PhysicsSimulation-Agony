#include "LeftOutFunctions.h"

#include "Common/Simd.h"
#include "Common/Constants.h"
#include "Common/FastCosSin.h"
#include "Common/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

namespace PS_AGONY2D
{
    void wrapBodyRotations(BodySoA& bodies, IndexRange range)
    {
        TRACY_SCOPE_NC("Wrap body rotations", Profiling::Color::Cyan);

        // Get pointers.
        Real* ECSTASY_RESTRICT rotationPtr = bodies.rotation.data();
        Real* ECSTASY_RESTRICT rotationWrapCountPtr = bodies.renderRotationWrapCount.data();

        // Precompute.
        const RealV oneV(1);
        const RealV twoPIV(Constants::TWO_PI);
        const RealV invTwoPIV(Real(1) / Constants::TWO_PI);

        // Wrap.
        size_t i = range.begin;
        for (; i + RealV::lanes <= range.end; i += RealV::lanes)
        {
            RealV rot = Simd::loadu(rotationPtr + i);
            RealV oldWrapCount = Simd::loadu(rotationWrapCountPtr + i);

            RealV wrapCount = Simd::roundTowardsZero(rot * invTwoPIV);
            rot = Simd::negMulAdd(
                wrapCount,
                twoPIV,
                rot
            );

            RealV isRotNegativeMask = Simd::maskToSimd(rot < RealV(0));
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
        TRACY_SCOPE_NC("Wrap collider rotations", Profiling::Color::Cyan);

        // Get pointers.
        Real* ECSTASY_RESTRICT rotationPtr = colliders.worldRotation.data();

        // Precompute.
        const RealV twoPIV(Constants::TWO_PI);
        const RealV invTwoPIV(Real(1) / Constants::TWO_PI);

        // Wrap.
        size_t i = range.begin;
        for (; i + RealV::lanes <= range.end; i += RealV::lanes)
        {
            RealV rot = Simd::loadu(rotationPtr + i);

            RealV wrapCount = Simd::roundTowardsZero(rot * invTwoPIV);
            rot = Simd::negMulAdd(
                wrapCount,
                twoPIV,
                rot
            );

            RealV isRotNegativeMask = Simd::maskToSimd(rot < RealV(0));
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

    void computeRotationCosSin(BodySoA& bodies, IndexRange range)
    {
        TRACY_SCOPE_NC("Compute rotation cos/sin", Profiling::Color::Teal);

        FastCosSin::array(
            bodies.rotation.data() + range.begin,
            bodies.rotationCos.data() + range.begin,
            bodies.rotationSin.data() + range.begin,
            range.size()
        );
    }
}