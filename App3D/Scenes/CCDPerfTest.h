#pragma once
#include "Shared.h"

#include "PS_AGONY3D/Updaters/AccelerationUpdater.h"

namespace Scenes
{
    // Fast spheres inside a closed box.
    void load_CCDPerfTest(
        PS_AGONY3D::SimulationAPIs simulation,
        Ecstasy::Random::Generator& randomGenerator,
        const int totalBodies
    )
    {
        auto& objects = simulation.objects;

        simulation.updaters.create<PS_AGONY3D::AccelerationUpdater>(PS_AGONY3D::UpdaterPhase::Acceleration, 0, PS_AGONY3D::Vec3(0.0, -9.81, 0.0));

        const PS_AGONY3D::MaterialIndex materialIndex = simulation.materials.create({
            .elasticity = 0.98f,
            .staticFriction = 0.0f,
            .dynamicFriction = 0.0f
            });

        constexpr float slot = 1.2f;
        constexpr float bodyRadius = 0.25f;
        constexpr float speed = 150.0f;
        constexpr float wallRadius = 2.0f;
        constexpr int wallSteps = 15;
        constexpr float halfWidth = wallSteps * wallRadius * 0.5f;

        // Box faces.
        const float wallCenter = halfWidth + wallRadius;
        for (int stepA = 0; stepA <= wallSteps; stepA++)
        {
            for (int stepB = 0; stepB <= wallSteps; stepB++)
            {
                const float alongA = -halfWidth + stepA * wallRadius;
                const float alongB = -halfWidth + stepB * wallRadius;
                for (const float side : { -wallCenter, wallCenter })
                {
                    addSphere(objects, materialIndex, PS_AGONY3D::Vec3(alongA, side, alongB), wallRadius, 0.0f);
                    addSphere(objects, materialIndex, PS_AGONY3D::Vec3(side, alongA, alongB), wallRadius, 0.0f);
                    addSphere(objects, materialIndex, PS_AGONY3D::Vec3(alongA, alongB, side), wallRadius, 0.0f);
                }
            }
        }

        constexpr int obstacleCount = 25;
        for (int obstacle = 0; obstacle < obstacleCount; obstacle++)
        {
            const float radius = randomGenerator.real<float>(1.0f, 2.0f);
            addSphere(objects, materialIndex, randomVector(randomGenerator, halfWidth - radius), radius, 0.0f);
        }

        const int cellsPerSide = static_cast<int>(std::ceil(std::cbrt(static_cast<float>(totalBodies))));

        for (int bodyIndex = 0; bodyIndex < totalBodies; bodyIndex++)
        {
            const PS_AGONY3D::Vec3 direction = glm::normalize(randomVector(randomGenerator, 1.0f));

            addSphere(objects, materialIndex, cubeCellPosition(bodyIndex, cellsPerSide, slot), bodyRadius, sphereMass(bodyRadius), direction * PS_AGONY3D::Real(speed));
        }
    }
}
