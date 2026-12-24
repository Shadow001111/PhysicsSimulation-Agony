#include "Integrator.h"

#include "PS_AGONY2D/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

namespace PS_AGONY2D::Integrator
{
    void semiImplicit_Velocities(const Context& context)
    {
        TRACY_SCOPE_NC("Integrate velocities (semi-implicit)", PS_AGONY2D::Profiling::Color::Red);

        const IndexRange range = context.range;
        const Real deltaTime = context.deltaTime;
        const Vec2* ECSTASY_RESTRICT accelerationPtr = context.accelerationPtr;

        Vec2* ECSTASY_RESTRICT velocityPtr = context.bodies.velocity.data();
        const Real* ECSTASY_RESTRICT invMassPtr = context.bodies.invMass.data();

        // Integrate.
        for (size_t i = range.begin; i < range.end; i++)
        {
            const Vec2 acceleration = accelerationPtr[i];
            const Real invMass = invMassPtr[i];
            const Real movableMask = invMass != Real(0.0);
            velocityPtr[i] += acceleration * movableMask * deltaTime;
        }
    }

    void semiImplicit_Kinematics(const Context& context)
    {
        TRACY_SCOPE_NC("Integrate kinematics (semi-implicit)", PS_AGONY2D::Profiling::Color::Blue);

        const IndexRange range = context.range;
        const Real deltaTime = context.deltaTime;

        Vec2* ECSTASY_RESTRICT positionPtr = context.bodies.com.data();
        Real* ECSTASY_RESTRICT rotationPtr = context.bodies.rotation.data();
        const Vec2* ECSTASY_RESTRICT velocityPtr = context.bodies.velocity.data();
        const Real* ECSTASY_RESTRICT angularVelocityPtr = context.bodies.angularVelocity.data();

        // Integrate.
        for (size_t i = range.begin; i < range.end; i++)
        {
            positionPtr[i] += velocityPtr[i] * deltaTime;
            rotationPtr[i] += angularVelocityPtr[i] * deltaTime;
        }
    }

    void velocityVerlet_Phase1(const Context& context)
    {
        TRACY_SCOPE_NC("Integrate phase1 (velocity-verlet)", PS_AGONY2D::Profiling::Color::Red);

        const IndexRange range = context.range;
        const Real deltaTime = context.deltaTime;
        const Vec2* ECSTASY_RESTRICT accelerationPtr = context.accelerationPtr;

        // Get pointers.
        Vec2* ECSTASY_RESTRICT velocityPtr = context.bodies.velocity.data();
        const Real* ECSTASY_RESTRICT invMassPtr = context.bodies.invMass.data();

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

    void velocityVerlet_Phase2(const Context& context)
    {
        TRACY_SCOPE_NC("Integrate phase2 (velocity-verlet)", PS_AGONY2D::Profiling::Color::Red);

        const IndexRange range = context.range;
        const Real deltaTime = context.deltaTime;
        const Vec2* ECSTASY_RESTRICT accelerationPtr = context.accelerationPtr;

        // Get pointers.
        Vec2* ECSTASY_RESTRICT positionPtr = context.bodies.com.data();
        Real* ECSTASY_RESTRICT rotationPtr = context.bodies.rotation.data();
        Vec2* ECSTASY_RESTRICT velocityPtr = context.bodies.velocity.data();

        const Real* ECSTASY_RESTRICT angularVelocityPtr = context.bodies.angularVelocity.data();
        const Real* ECSTASY_RESTRICT invMassPtr = context.bodies.invMass.data();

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
}