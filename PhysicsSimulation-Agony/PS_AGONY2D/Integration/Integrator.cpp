#include "Integrator.h"

#include "PS_AGONY2D/Simd.h"
#include "PS_AGONY2D/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

#include "PS_AGONY2D/FastCosSin.h"

// No need for Simd. I benchmarked and compiler does okay.
namespace PS_AGONY2D::Integrator
{
    void integrateVelocities_SemiImplicit(BodySoA& bodies, IndexRange range, Real deltaTime, const Settings& settings)
    {
        TRACY_SCOPE_NC("Integrate velocities (semi-implicit)", PS_AGONY2D::Profiling::Color::Red);

        // Get pointers.
        Vec2* ECSTASY_RESTRICT velocityPtr = bodies.velocity.data();
        const Real* ECSTASY_RESTRICT invMassPtr = bodies.invMass.data();

        // Precompute.
        const Vec2 gravityDelta = settings.gravity * deltaTime;

        // Integrate.
        for (size_t i = range.begin; i < range.end; i++)
        {
            const Real invMass = invMassPtr[i];
            const Real movableMask = invMass != Real(0.0);
            velocityPtr[i] += gravityDelta * movableMask;
        }
    }

    void integrateKinematics_SemiImplicit(BodySoA& bodies, IndexRange range, Real deltaTime, const Settings& settings)
    {
        TRACY_SCOPE_NC("Integrate kinematics (semi-implicit)", PS_AGONY2D::Profiling::Color::Blue);

        // Get pointers.
        Vec2* ECSTASY_RESTRICT positionPtr = bodies.com.data();
        Real* ECSTASY_RESTRICT rotationPtr = bodies.rotation.data();

        Vec2* ECSTASY_RESTRICT velocityPtr = bodies.velocity.data();
        const Real* ECSTASY_RESTRICT angularVelocityPtr = bodies.angularVelocity.data();

        // Precompute.
        const RealSimd deltaTimeV{ deltaTime };

        // Integrate.
        for (size_t i = range.begin; i < range.end; i++)
        {
            positionPtr[i] += velocityPtr[i] * deltaTime;
            rotationPtr[i] += angularVelocityPtr[i] * deltaTime;
        }
    }

    void integratePhase1_VelocityVerlet(BodySoA& bodies, IndexRange range, Real deltaTime, const Settings& settings)
    {
        TRACY_SCOPE_NC("Integrate phase1 (velocity-verlet)", PS_AGONY2D::Profiling::Color::Red);

        // Get pointers.
        Vec2* ECSTASY_RESTRICT velocityPtr = bodies.velocity.data();
        const Real* ECSTASY_RESTRICT invMassPtr = bodies.invMass.data();

        // Precompute.
        const Real halfDT = deltaTime * Real(0.5);
        const Vec2 gravityDelta = settings.gravity * halfDT;
        const RealSimd gravityDeltaXV{ gravityDelta.x };
        const RealSimd gravityDeltaYV{ gravityDelta.y };
        const RealSimd zeros = RealSimd(Real(0));

        // Integrate.
        for (size_t i = range.begin; i < range.end; i++)
        {
            const Real invMass = invMassPtr[i];
            const Real movableMask = invMass != Real(0.0);
            velocityPtr[i] += gravityDelta * movableMask;
        }
    }

    void integratePhase2_VelocityVerlet(BodySoA& bodies, IndexRange range, Real deltaTime, const Settings& settings)
    {
        TRACY_SCOPE_NC("Integrate phase2 (velocity-verlet)", PS_AGONY2D::Profiling::Color::Red);

        // Get pointers.
        Vec2* ECSTASY_RESTRICT positionPtr = bodies.com.data();
        Real* ECSTASY_RESTRICT rotationPtr = bodies.rotation.data();

        Vec2* ECSTASY_RESTRICT velocityPtr = bodies.velocity.data();
        const Real* ECSTASY_RESTRICT angularVelocityPtr = bodies.angularVelocity.data();

        const Real* ECSTASY_RESTRICT invMassPtr = bodies.invMass.data();

        // Precompute.
        const Real halfDT = deltaTime * Real(0.5);
        const Vec2 gravityDelta = settings.gravity * halfDT;
        const RealSimd deltaTimeV{ deltaTime };
        const RealSimd gravityDeltaXV{ gravityDelta.x };
        const RealSimd gravityDeltaYV{ gravityDelta.y };
        const RealSimd zeros = RealSimd(Real(0));

        // Integrate.
        for (size_t i = range.begin; i < range.end; i++)
        {
            // Full position step.
            positionPtr[i] += velocityPtr[i] * deltaTime;
            rotationPtr[i] += angularVelocityPtr[i] * deltaTime;

            // Half velocity step.
            const Real invMass = invMassPtr[i];
            const Real movableMask = invMass != Real(0.0);
            velocityPtr[i] += gravityDelta * movableMask;
        }
    }

    // TODO: Remove functions below from this file.
    void dampAngularVelocities(BodySoA& bodies, IndexRange range, Real deltaTime, const Settings& settings)
    {
        if (!(settings.angularVelocityDamping >= 0 && settings.angularVelocityDamping < 1))
        {
            return;
        }

        TRACY_SCOPE_NC("Damp angular velocities", PS_AGONY2D::Profiling::Color::Red);

        // Get pointers.
        Real* ECSTASY_RESTRICT angularVelocityPtr = bodies.angularVelocity.data();
        Real* ECSTASY_RESTRICT invInertiaPtr = bodies.invInertia.data();

        // Precompute.
        const RealSimd zeros = RealSimd(Real(0));

        const Real damping = std::pow(settings.angularVelocityDamping, deltaTime);
        const RealSimd dampingV(damping);

        for (size_t i = range.begin; i < range.end; i++)
        {
            const Real invInertia = invInertiaPtr[i];
            const Real movableMask = invInertia != Real(0.0);

            const Real angVel = angularVelocityPtr[i];

            Real newAngVel = angVel * damping;

            newAngVel = movableMask * newAngVel + (Real(1) - movableMask) * angVel;

            angularVelocityPtr[i] = newAngVel;
        }
    }

    void computeRotationCosSin(BodySoA& bodies, IndexRange range)
    {
        TRACY_SCOPE_NC("Compute rotation cos/sin", PS_AGONY2D::Profiling::Color::Teal);

        FastCosSin::array(
            bodies.rotation.data() + range.begin,
            bodies.rotationCos.data() + range.begin,
            bodies.rotationSin.data() + range.begin,
            range.size()
        );
    }
}