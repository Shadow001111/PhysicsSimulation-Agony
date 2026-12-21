#include "Integrator.h"

#include "PS_AGONY2D/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

#include "PS_AGONY2D/FastCosSin.h"

#include <iostream>

namespace PS_AGONY2D::Integrator
{
    void integrateVelocities_SemiImplicit(BodySoA& bodies, IndexRange range, Real deltaTime)
    {
        TRACY_SCOPE_NC("Integrate velocities (semi-implicit)", PS_AGONY2D::Profiling::Color::Red);

        auto accelerationOpt = bodies.getAccelerationPtr();
        if (!accelerationOpt) [[unlikely]]
        {
            std::cerr << "[Integrator][integrateVelocities_SemiImplicit]: 'accelerationOpt' is null.\n";
            return;
        }
        const Vec2* ECSTASY_RESTRICT accelerationPtr = accelerationOpt.get();

        // Get pointers.
        Vec2* ECSTASY_RESTRICT velocityPtr = bodies.velocity.data();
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

    void integrateKinematics_SemiImplicit(BodySoA& bodies, IndexRange range, Real deltaTime)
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

    void integratePhase1_VelocityVerlet(BodySoA& bodies, IndexRange range, Real deltaTime)
    {
        TRACY_SCOPE_NC("Integrate phase1 (velocity-verlet)", PS_AGONY2D::Profiling::Color::Red);

        auto accelerationOpt = bodies.getAccelerationPtr();
        if (!accelerationOpt) [[unlikely]]
        {
            std::cerr << "[Integrator][integrateVelocities_SemiImplicit]: 'accelerationOpt' is null.\n";
            return;
        }
        const Vec2* ECSTASY_RESTRICT accelerationPtr = accelerationOpt.get();

        // Get pointers.
        Vec2* ECSTASY_RESTRICT velocityPtr = bodies.velocity.data();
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

    void integratePhase2_VelocityVerlet(BodySoA& bodies, IndexRange range, Real deltaTime)
    {
        TRACY_SCOPE_NC("Integrate phase2 (velocity-verlet)", PS_AGONY2D::Profiling::Color::Red);

        auto accelerationOpt = bodies.getAccelerationPtr();
        if (!accelerationOpt) [[unlikely]]
        {
            std::cerr << "[Integrator][integrateVelocities_SemiImplicit]: 'accelerationOpt' is null.\n";
            return;
        }
        const Vec2* ECSTASY_RESTRICT accelerationPtr = accelerationOpt.get();

        // Get pointers.
        Vec2* ECSTASY_RESTRICT positionPtr = bodies.com.data();
        Real* ECSTASY_RESTRICT rotationPtr = bodies.rotation.data();
        Vec2* ECSTASY_RESTRICT velocityPtr = bodies.velocity.data();

        const Real* ECSTASY_RESTRICT angularVelocityPtr = bodies.angularVelocity.data();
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

    // TODO: Move that out.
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