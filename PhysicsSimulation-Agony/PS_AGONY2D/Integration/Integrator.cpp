#include "Integrator.h"

#include "PS_AGONY2D/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

#include "PS_AGONY2D/FastCosSin.h"

// No need for Simd. I benchmarked and compiler does okay.
namespace PS_AGONY2D::Integrator
{
    void accelerateBodiesGravity(BodySoA& bodies, IndexRange range, const Settings& settings)
    {
        TRACY_SCOPE_NC("Acceelrate bodies", PS_AGONY2D::Profiling::Color::Red);

        Vec2* ECSTASY_RESTRICT accelerationPtr = bodies.acceleration.data();

        for (size_t i = range.begin; i < range.end; i++)
        {
            accelerationPtr[i] = settings.gravity;
        }
    }

    void integrateVelocities_SemiImplicit(BodySoA& bodies, IndexRange range, Real deltaTime, const Settings& settings)
    {
        TRACY_SCOPE_NC("Integrate velocities (semi-implicit)", PS_AGONY2D::Profiling::Color::Red);

        Vec2* ECSTASY_RESTRICT velocityPtr = bodies.velocity.data();
        const Vec2* ECSTASY_RESTRICT accelerationPtr = bodies.acceleration.data();
        const Real* ECSTASY_RESTRICT invMassPtr = bodies.invMass.data();

        // Integrate.
        for (size_t i = range.begin; i < range.end; i++)
        {
            const Vec2 acceleration = accelerationPtr[i];
            const Real invMass = invMassPtr[i];
            const Real movableMask = invMass != Real(0.0);
            velocityPtr[i] += acceleration * movableMask * deltaTime;
        }
    }

    void integrateKinematics_SemiImplicit(BodySoA& bodies, IndexRange range, Real deltaTime, const Settings& settings)
    {
        TRACY_SCOPE_NC("Integrate kinematics (semi-implicit)", PS_AGONY2D::Profiling::Color::Blue);

        // Get pointers.
        Vec2* ECSTASY_RESTRICT positionPtr = bodies.com.data();
        Real* ECSTASY_RESTRICT rotationPtr = bodies.rotation.data();
        const Vec2* ECSTASY_RESTRICT velocityPtr = bodies.velocity.data();
        const Real* ECSTASY_RESTRICT angularVelocityPtr = bodies.angularVelocity.data();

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
        const Vec2* ECSTASY_RESTRICT accelerationPtr = bodies.acceleration.data();
        const Real* ECSTASY_RESTRICT invMassPtr = bodies.invMass.data();

        // Precompute.
        const Real halfDeltaTime = deltaTime * Real(0.5);

        // Integrate.
        for (size_t i = range.begin; i < range.end; i++)
        {
            const Vec2 acceleration = accelerationPtr[i];
            const Real invMass = invMassPtr[i];
            const Real movableMask = invMass != Real(0.0);
            velocityPtr[i] += acceleration * movableMask * halfDeltaTime;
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
        const Vec2* ECSTASY_RESTRICT accelerationPtr = bodies.acceleration.data();
        const Real* ECSTASY_RESTRICT invMassPtr = bodies.invMass.data();

        // Precompute.
        const Real halfDeltaTime = deltaTime * Real(0.5);

        // Integrate.
        for (size_t i = range.begin; i < range.end; i++)
        {
            // Full position step.
            positionPtr[i] += velocityPtr[i] * deltaTime;
            rotationPtr[i] += angularVelocityPtr[i] * deltaTime;

            // Half velocity step.
            const Vec2 acceleration = accelerationPtr[i];
            const Real invMass = invMassPtr[i];
            const Real movableMask = invMass != Real(0.0);
            velocityPtr[i] += acceleration * movableMask * halfDeltaTime;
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
        const Real damping = std::pow(settings.angularVelocityDamping, deltaTime);
        const Real dampingM1 = damping - Real(1);

        // Damp.
        for (size_t i = range.begin; i < range.end; i++)
        {
            const Real invInertia = invInertiaPtr[i];
            const Real movableMask = invInertia != Real(0.0);

            const Real angularVelocity = angularVelocityPtr[i];

            angularVelocityPtr[i] = angularVelocity * (Real(1) + movableMask * dampingM1);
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