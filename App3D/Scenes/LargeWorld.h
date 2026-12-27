#pragma once
#include "Shared.h"

#include "PS_AGONY3D/Updaters/AccelerationUpdater.h"

namespace Scenes
{
    void load_LargeWorld(
        PS_AGONY3D::SimulationAPIs simulation,
        Ecstasy::Random::Generator& randomGenerator,
        SceneOrientation sceneOrientation,
        const int bodyCount
    )
    {
        auto& objects = simulation.objects;

        simulation.updaters.create<PS_AGONY3D::AccelerationUpdater>(PS_AGONY3D::UpdaterPhase::Acceleration, 0, PS_AGONY3D::Vec3(0.0, -9.81, 0.0));

        const PS_AGONY3D::MaterialIndex materialIndex = simulation.materials.create({
            .elasticity = 0.5f,
            .staticFriction = 0.8f,
            .dynamicFriction = 0.6f
            });

        constexpr float worldHalfWidth = 30.0f;
        constexpr float wallRadius = 4.0f;
        constexpr float wallSpacing = 5.0f;
        constexpr int floorSteps = 12;
        constexpr int wallRows = 4;

        const PS_AGONY3D::Vec3 offset(sceneOrientation.offsetX, sceneOrientation.offsetY, sceneOrientation.offsetZ);
        auto addStatic = [&](float x, float y, float z)
            {
                addSphere(objects, materialIndex, PS_AGONY3D::Vec3(x, y, z) + offset, wallRadius, 0.0f);
            };

        // Uneven floor.
        for (int stepX = 0; stepX <= floorSteps; stepX++)
        {
            for (int stepZ = 0; stepZ <= floorSteps; stepZ++)
            {
                const float height = randomGenerator.real<float>(-1.0f, 1.0f);
                addStatic(-worldHalfWidth + stepX * wallSpacing, height - wallRadius, -worldHalfWidth + stepZ * wallSpacing);
            }
        }

        // Walls.
        const float wallCenter = worldHalfWidth + wallRadius;
        for (int row = 0; row < wallRows; row++)
        {
            const float height = row * wallSpacing;
            for (int step = 0; step <= floorSteps; step++)
            {
                const float along = -worldHalfWidth + step * wallSpacing;
                addStatic(along, height, -wallCenter);
                addStatic(along, height, wallCenter);
                addStatic(-wallCenter, height, along);
                addStatic(wallCenter, height, along);
            }
        }

        constexpr float spawnHalfWidth = worldHalfWidth * 0.9f;

        for (int bodyIndex = 0; bodyIndex < bodyCount; bodyIndex++)
        {
            const float x = randomGenerator.real<float>(-spawnHalfWidth, spawnHalfWidth);
            const float y = randomGenerator.real<float>(5.0f, 50.0f);
            const float z = randomGenerator.real<float>(-spawnHalfWidth, spawnHalfWidth);
            const float radius = randomGenerator.real<float>(0.25f, 0.6f);

            addSphere(objects, materialIndex, PS_AGONY3D::Vec3(x, y, z) + offset, radius, sphereMass(radius));
        }
    }
}
