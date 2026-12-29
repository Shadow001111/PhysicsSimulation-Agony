#pragma once
#include "Shared.h"

#include "PS_AGONY3D/Updaters/AccelerationUpdater.h"

namespace Scenes
{
    void load_LargeWorld(
        PS_AGONY3D::SimulationAPIs simulation,
        Ecstasy::Random::Generator& randomGenerator,
        SceneOrientation sceneOrientation,
        const int bodyCountPerType
    )
    {
        auto& updaters = simulation.updaters;
        auto& objects = simulation.objects;
        auto& materials = simulation.materials;

        // Gravity.
        updaters.create<PS_AGONY3D::AccelerationUpdater>(PS_AGONY3D::UpdaterPhase::Acceleration, 0, PS_AGONY3D::Vec3(0.0, -9.81, 0.0));

        constexpr float worldWidth = 50.0f;
        constexpr float worldDepth = 50.0f;
        constexpr float terrainSegmentWidth = 16.0f;
        constexpr float wallThickness = 5.0f;
        constexpr float wallHeight = 80.0f;
        constexpr float terrainBaseY = -20.0f;

        const PS_AGONY3D::Vec3 offset(sceneOrientation.offsetX, sceneOrientation.offsetY, sceneOrientation.offsetZ);

        PS_AGONY3D::Material worldMaterial = {
            .elasticity = 0.5f,
            .staticFriction = 0.8f,
            .dynamicFriction = 0.6f
        };
        PS_AGONY3D::MaterialIndex materialIndex = materials.create(worldMaterial);

        const float wallCenter = worldWidth * 0.5f + wallThickness * 0.5f;
        const float wallLength = worldWidth + wallThickness * 2.0f;
        const float wallCenterY = terrainBaseY + wallHeight * 0.5f;

        // Left wall.
        addBox(objects, materialIndex,
            offset + PS_AGONY3D::Vec3(-wallCenter, wallCenterY, 0.0f),
            { wallThickness, wallHeight, wallLength }, 0);

        // Right wall.
        addBox(objects, materialIndex,
            offset + PS_AGONY3D::Vec3(wallCenter, wallCenterY, 0.0f),
            { wallThickness, wallHeight, wallLength }, 0);

        // Front wall.
        addBox(objects, materialIndex,
            offset + PS_AGONY3D::Vec3(0.0f, wallCenterY, -wallCenter),
            { wallLength, wallHeight, wallThickness }, 0);

        // Back wall.
        addBox(objects, materialIndex,
            offset + PS_AGONY3D::Vec3(0.0f, wallCenterY, wallCenter),
            { wallLength, wallHeight, wallThickness }, 0);

        // Terrain heights come from a clamped random walk.
        const int terrainSegments = static_cast<int>(std::ceil(worldWidth / terrainSegmentWidth));
        std::vector<float> heights(terrainSegments + 1);
        float currentHeight = 0.0f;

        for (int i = 0; i <= terrainSegments; i++) {
            heights[i] = currentHeight;
            currentHeight += randomGenerator.real<float>(-2.0f, 2.0f);
            currentHeight = std::fmax(-6.0f, std::fmin(currentHeight, 18.0f));
        }

        // Terrain segments are boxes extending along the Z axis.
        for (int i = 0; i < terrainSegments; i++) {
            const float segmentStartX = -worldWidth * 0.5f + i * terrainSegmentWidth;
            const float segmentWidth = std::fmin(terrainSegmentWidth, worldWidth - i * terrainSegmentWidth);

            const float leftHeight = heights[i];
            const float rightHeight = heights[i + 1];
            const float topHeight = (leftHeight + rightHeight) * 0.5f;
            const float segmentHeight = topHeight - terrainBaseY;

            const float positionX = segmentStartX + segmentWidth * 0.5f;
            const float positionY = terrainBaseY + segmentHeight * 0.5f;

            addBox(objects, materialIndex,
                offset + PS_AGONY3D::Vec3(positionX, positionY, 0.0f),
                { segmentWidth, segmentHeight, worldDepth }, 0);
        }

        // Keep spawns slightly away from the side walls.
        const float spawnBufferX = worldWidth * 0.45f;
        const float spawnBufferZ = worldDepth * 0.45f;
        constexpr float spawnMaxY = wallHeight + terrainBaseY;
        constexpr float spawnMinY = terrainBaseY + 25.0f;

        // Spheres.
        //for (int i = 0; i < bodyCountPerType; i++) {
        //    const float x = randomGenerator.real<float>(-spawnBufferX, spawnBufferX);
        //    const float y = randomGenerator.real<float>(spawnMinY, spawnMaxY);
        //    const float z = randomGenerator.real<float>(-spawnBufferZ, spawnBufferZ);
        //    const float velocityX = randomGenerator.real<float>(-1.5f, 1.5f);
        //    const float velocityY = randomGenerator.real<float>(-1.0f, 0.0f);
        //    const float velocityZ = randomGenerator.real<float>(-1.5f, 1.5f);
        //    const float radius = randomGenerator.real<float>(0.15f, 0.5f);
        //    const float mass = sphereMass(radius);
        //
        //    objects.createSphere({
        //        .base.position = PS_AGONY3D::Vec3(x, y, z) + offset,
        //        .base.velocity = PS_AGONY3D::Vec3(velocityX, velocityY, velocityZ),
        //        .base.mass = mass,
        //        .base.materialIndex = materialIndex,
        //        .radius = radius
        //        });
        //}

        // Boxes.
        for (int i = 0; i < bodyCountPerType; i++) {
            const float x = randomGenerator.real<float>(-spawnBufferX, spawnBufferX);
            const float y = randomGenerator.real<float>(spawnMinY, spawnMaxY);
            const float z = randomGenerator.real<float>(-spawnBufferZ, spawnBufferZ);
            const float velocityX = randomGenerator.real<float>(-1.5f, 1.5f);
            const float velocityY = randomGenerator.real<float>(-1.0f, 0.0f);
            const float velocityZ = randomGenerator.real<float>(-1.5f, 1.5f);
            const float width = randomGenerator.real<float>(0.3f, 0.8f);
            const float height = randomGenerator.real<float>(0.3f, 0.8f);
            const float depth = randomGenerator.real<float>(0.3f, 0.8f);
            const float mass = width * height * depth;

            objects.createBox({
                .base.position = PS_AGONY3D::Vec3(x, y, z) + offset,
                .base.velocity = PS_AGONY3D::Vec3(velocityX, velocityY, velocityZ),
                .base.mass = mass,
                .base.materialIndex = materialIndex,
                .size = { width, height, depth }
                });
        }
    }
}
