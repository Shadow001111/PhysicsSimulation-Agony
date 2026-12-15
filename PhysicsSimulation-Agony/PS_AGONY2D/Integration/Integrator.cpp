#include "Integrator.h"

#include "PS_AGONY2D/Simd.h"
#include "PS_AGONY2D/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

#include "PS_AGONY2D/FastCosSin.h"

namespace PS_AGONY2D::Integrator
{
    void integrateVelocities_SemiImplicit(BodySoA& bodies, IndexRange range, Real deltaTime, const Settings& settings)
    {
        TRACY_SCOPE_NC("Integrate velocities (semi-implicit)", PS_AGONY2D::Profiling::Color::Red);

        // Get pointers.
        Real* ECSTASY_RESTRICT velocityXPtr = bodies.velocityX.data();
        Real* ECSTASY_RESTRICT velocityYPtr = bodies.velocityY.data();
        const Real* ECSTASY_RESTRICT invMassPtr = bodies.invMass.data();

        // Precompute.
        const Vec2 gravityDelta = settings.gravity * deltaTime;
        const RealSimd gravityDeltaXV{ gravityDelta.x };
        const RealSimd gravityDeltaYV{ gravityDelta.y };
        const RealSimd zeros = RealSimd(Real(0));

        // Integrate.
        size_t i = range.begin;
        for (; i + RealSimd::lanes <= range.end; i += RealSimd::lanes)
        {
            RealSimd velX = Simd::loadu(velocityXPtr + i);
            RealSimd velY = Simd::loadu(velocityYPtr + i);

            const RealSimd invMassV = Simd::loadu(invMassPtr + i);
            const RealSimd movableMask = Simd::maskToSimd(invMassV != zeros);

            velX += gravityDeltaXV & movableMask;
            velY += gravityDeltaYV & movableMask;

            Simd::storeu(velocityXPtr + i, velX);
            Simd::storeu(velocityYPtr + i, velY);
        }
        for (; i < range.end; i++)
        {
            const Real invMass = invMassPtr[i];
            const Real movableMask = invMass != Real(0.0);

            velocityXPtr[i] += gravityDelta.x * movableMask;
            velocityYPtr[i] += gravityDelta.y * movableMask;
        }
    }

    void integrateKinematics_SemiImplicit(BodySoA& bodies, IndexRange range, Real deltaTime, const Settings& settings)
    {
        TRACY_SCOPE_NC("Integrate kinematics (semi-implicit)", PS_AGONY2D::Profiling::Color::Blue);

        // Get pointers.
        Real* ECSTASY_RESTRICT positionXPtr = bodies.comX.data();
        Real* ECSTASY_RESTRICT positionYPtr = bodies.comY.data();
        Real* ECSTASY_RESTRICT rotationPtr = bodies.rotation.data();

        const Real* ECSTASY_RESTRICT velocityXPtr = bodies.velocityX.data();
        const Real* ECSTASY_RESTRICT velocityYPtr = bodies.velocityY.data();
        const Real* ECSTASY_RESTRICT angularVelocityPtr = bodies.angularVelocity.data();

        // Precompute.
        const RealSimd deltaTimeV{ deltaTime };

        // Integrate.
        size_t i = range.begin;
        for (; i + RealSimd::lanes <= range.end; i += RealSimd::lanes)
        {
            const RealSimd velX = Simd::loadu(velocityXPtr + i);
            const RealSimd velY = Simd::loadu(velocityYPtr + i);
            const RealSimd angVel = Simd::loadu(angularVelocityPtr + i);

            RealSimd posX = Simd::loadu(positionXPtr + i);
            RealSimd posY = Simd::loadu(positionYPtr + i);
            RealSimd rot = Simd::loadu(rotationPtr + i);

            posX = velX * deltaTimeV + posX;
            posY = velY * deltaTimeV + posY;
            rot = angVel * deltaTimeV + rot;

            Simd::storeu(positionXPtr + i, posX);
            Simd::storeu(positionYPtr + i, posY);
            Simd::storeu(rotationPtr + i, rot);
        }
        for (; i < range.end; i++)
        {
            positionXPtr[i] += velocityXPtr[i] * deltaTime;
            positionYPtr[i] += velocityYPtr[i] * deltaTime;
            rotationPtr[i] += angularVelocityPtr[i] * deltaTime;
        }
    }

    void integratePhase1_VelocityVerlet(BodySoA& bodies, IndexRange range, Real deltaTime, const Settings& settings)
    {
        TRACY_SCOPE_NC("Integrate phase1 (velocity-verlet)", PS_AGONY2D::Profiling::Color::Red);

        // Get pointers.
        Real* ECSTASY_RESTRICT velocityXPtr = bodies.velocityX.data();
        Real* ECSTASY_RESTRICT velocityYPtr = bodies.velocityY.data();
        const Real* ECSTASY_RESTRICT invMassPtr = bodies.invMass.data();

        // Precompute.
        const Real halfDT = deltaTime * Real(0.5);
        const Vec2 gravityDelta = settings.gravity * halfDT;
        const RealSimd gravityDeltaXV{ gravityDelta.x };
        const RealSimd gravityDeltaYV{ gravityDelta.y };
        const RealSimd zeros = RealSimd(Real(0));

        // Integrate.
        size_t i = range.begin;
        for (; i + RealSimd::lanes <= range.end; i += RealSimd::lanes)
        {
            RealSimd velX = Simd::loadu(velocityXPtr + i);
            RealSimd velY = Simd::loadu(velocityYPtr + i);

            const RealSimd invMassV = Simd::loadu(invMassPtr + i);
            const RealSimd movableMask = Simd::maskToSimd(invMassV != zeros);

            velX += gravityDeltaXV & movableMask;
            velY += gravityDeltaYV & movableMask;

            Simd::storeu(velocityXPtr + i, velX);
            Simd::storeu(velocityYPtr + i, velY);
        }
        for (; i < range.end; i++)
        {
            const Real invMass = invMassPtr[i];
            const Real movableMask = invMass != Real(0.0);

            velocityXPtr[i] += gravityDelta.x * movableMask;
            velocityYPtr[i] += gravityDelta.y * movableMask;
        }
    }

    void integratePhase2_VelocityVerlet(BodySoA& bodies, IndexRange range, Real deltaTime, const Settings& settings)
    {
        TRACY_SCOPE_NC("Integrate phase2 (velocity-verlet)", PS_AGONY2D::Profiling::Color::Red);

        // Get pointers.
        Real* ECSTASY_RESTRICT positionXPtr = bodies.comX.data();
        Real* ECSTASY_RESTRICT positionYPtr = bodies.comY.data();
        Real* ECSTASY_RESTRICT rotationPtr = bodies.rotation.data();

        Real* ECSTASY_RESTRICT velocityXPtr = bodies.velocityX.data();
        Real* ECSTASY_RESTRICT velocityYPtr = bodies.velocityY.data();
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
        size_t i = range.begin;
        for (; i + RealSimd::lanes <= range.end; i += RealSimd::lanes)
        {
            // Full position step.
            RealSimd velX = Simd::loadu(velocityXPtr + i);
            RealSimd velY = Simd::loadu(velocityYPtr + i);
            const RealSimd angVel = Simd::loadu(angularVelocityPtr + i);

            RealSimd posX = Simd::loadu(positionXPtr + i);
            RealSimd posY = Simd::loadu(positionYPtr + i);
            RealSimd rot = Simd::loadu(rotationPtr + i);

            posX = velX * deltaTimeV + posX;
            posY = velY * deltaTimeV + posY;
            rot = angVel * deltaTimeV + rot;

            Simd::storeu(positionXPtr + i, posX);
            Simd::storeu(positionYPtr + i, posY);
            Simd::storeu(rotationPtr + i, rot);

            // Half velocity step.
            const RealSimd invMassV = Simd::loadu(invMassPtr + i);
            const RealSimd movableMask = Simd::maskToSimd(invMassV != zeros);

            velX += gravityDeltaXV & movableMask;
            velY += gravityDeltaYV & movableMask;

            Simd::storeu(velocityXPtr + i, velX);
            Simd::storeu(velocityYPtr + i, velY);
        }
        for (; i < range.end; i++)
        {
            // Full position step.
            positionXPtr[i] += velocityXPtr[i] * deltaTime;
            positionYPtr[i] += velocityYPtr[i] * deltaTime;
            rotationPtr[i] += angularVelocityPtr[i] * deltaTime;

            // Half velocity step.
            const Real invMass = invMassPtr[i];
            const Real movableMask = invMass != Real(0.0);

            velocityXPtr[i] += gravityDelta.x * movableMask;
            velocityYPtr[i] += gravityDelta.y * movableMask;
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

        size_t i = range.begin;
        for (; i + RealSimd::lanes <= range.end; i += RealSimd::lanes)
        {
            RealSimd angVel = Simd::loadu(angularVelocityPtr + i);

            const RealSimd invInertiaV = Simd::loadu(invInertiaPtr + i);
            const auto movableMask = invInertiaV != zeros;

            RealSimd newAngVel = angVel * dampingV;

            newAngVel = Simd::blendv(angVel, newAngVel, movableMask);

            Simd::storeu(angularVelocityPtr + i, newAngVel);
        }
        for (; i < range.end; i++)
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