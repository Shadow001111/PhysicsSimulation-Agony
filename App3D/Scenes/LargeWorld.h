#pragma once
#include "Shared.h"

#include "PS_AGONY3D/Updaters/AccelerationUpdater.h"

#include <algorithm>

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
        updaters.create<PS_AGONY3D::AccelerationUpdater>(PS_AGONY3D::UpdaterPhase::Acceleration, 0, PS_AGONY3D::Vec3(0.0f, -9.81f, 0.0f));

        constexpr int terrainCellsPerSide = 5;
        constexpr float terrainCellWidth = 16.0f;
        constexpr float worldWidth = terrainCellsPerSide * terrainCellWidth;
        constexpr float wallThickness = 5.0f;
        constexpr float wallHeight = 40.0f;
        constexpr float terrainBaseY = -20.0f;

        const PS_AGONY3D::Vec3 sceneOffset{ sceneOrientation.offsetX, sceneOrientation.offsetY, sceneOrientation.offsetZ };

        PS_AGONY3D::Material worldMaterial = {
            .elasticity = 0.5f,
            .staticFriction = 0.8f,
            .dynamicFriction = 0.6f
        };
        PS_AGONY3D::MaterialIndex materialIndex = materials.create(worldMaterial);

        // Walls.
        constexpr float wallDistance = (worldWidth + wallThickness) * 0.5f;
        constexpr float wallCenterY = terrainBaseY + wallHeight * 0.5f;

        for (const float side : { -1.0f, 1.0f })
        {
            objects.createBox({
                .base.position = sceneOffset + PS_AGONY3D::Vec3(side * wallDistance, wallCenterY, 0.0f),
                .base.mass = 0, // Static body.
                .base.materialIndex = materialIndex,
                .size = { wallThickness, wallHeight, worldWidth }
                });

            objects.createBox({
                .base.position = sceneOffset + PS_AGONY3D::Vec3(0.0f, wallCenterY, side * wallDistance),
                .base.mass = 0,
                .base.materialIndex = materialIndex,
                .size = { worldWidth + 2.0f * wallThickness, wallHeight, wallThickness }
                });
        }

        // Terrain heights come from a clamped random walk over the grid corners.
        constexpr int cornersPerSide = terrainCellsPerSide + 1;
        float heights[cornersPerSide][cornersPerSide];

        for (int z = 0; z < cornersPerSide; z++)
        {
            for (int x = 0; x < cornersPerSide; x++)
            {
                float previousHeight = 0.0f;

                if (x > 0 && z > 0)
                    previousHeight = (heights[z][x - 1] + heights[z - 1][x]) * 0.5f;
                else if (x > 0)
                    previousHeight = heights[z][x - 1];
                else if (z > 0)
                    previousHeight = heights[z - 1][x];

                heights[z][x] = std::clamp(previousHeight + randomGenerator.real<float>(-3.0f, 3.0f), -6.0f, 18.0f);
            }
        }

        // Each cell is a convex prism anchored at its base center.
        constexpr float halfCellWidth = terrainCellWidth * 0.5f;

        for (int z = 0; z < terrainCellsPerSide; z++)
        {
            for (int x = 0; x < terrainCellsPerSide; x++)
            {
                const float positionX = -worldWidth * 0.5f + x * terrainCellWidth + halfCellWidth;
                const float positionZ = -worldWidth * 0.5f + z * terrainCellWidth + halfCellWidth;

                const PS_AGONY3D::Vec3 localVertices[8] = {
                    { -halfCellWidth, 0.0f, -halfCellWidth },
                    {  halfCellWidth, 0.0f, -halfCellWidth },
                    {  halfCellWidth, 0.0f,  halfCellWidth },
                    { -halfCellWidth, 0.0f,  halfCellWidth },
                    { -halfCellWidth, heights[z][x] - terrainBaseY, -halfCellWidth },
                    {  halfCellWidth, heights[z][x + 1] - terrainBaseY, -halfCellWidth },
                    {  halfCellWidth, heights[z + 1][x + 1] - terrainBaseY,  halfCellWidth },
                    { -halfCellWidth, heights[z + 1][x] - terrainBaseY,  halfCellWidth }
                };

                objects.createPolyhedron({
                    .base.position = sceneOffset + PS_AGONY3D::Vec3(positionX, terrainBaseY, positionZ),
                    .base.mass = 0,
                    .base.materialIndex = materialIndex,
                    .localVertices = localVertices
                    });
            }
        }

        // Keep spawns slightly away from the side walls.
        constexpr float spawnBuffer = worldWidth * 0.4f;
        constexpr float spawnMinY = terrainBaseY + 40.0f;
        constexpr float spawnMaxY = terrainBaseY + 75.0f;

        const auto makeSpawnPosition = [&]()
            {
                return sceneOffset + PS_AGONY3D::Vec3{
                    randomGenerator.real<float>(-spawnBuffer, spawnBuffer),
                    randomGenerator.real<float>(spawnMinY, spawnMaxY),
                    randomGenerator.real<float>(-spawnBuffer, spawnBuffer)
                };
            };

        const auto makeSpawnVelocity = [&]()
            {
                return PS_AGONY3D::Vec3{
                    randomGenerator.real<float>(-1.5f, 1.5f),
                    randomGenerator.real<float>(-1.0f, 0.0f),
                    randomGenerator.real<float>(-1.5f, 1.5f)
                };
            };

        constexpr float pi = float(PS_AGONY3D::Constants::PI);

        // Spheres.
        for (int i = 0; i < bodyCountPerType; i++)
        {
            const float radius = randomGenerator.real<float>(0.15f, 0.5f);
            const float mass = 4.0f / 3.0f * pi * radius * radius * radius;

            objects.createSphere({
                .base.position = makeSpawnPosition(),
                .base.velocity = makeSpawnVelocity(),
                .base.mass = mass,
                .base.materialIndex = materialIndex,
                .radius = radius
                });
        }

        // Boxes.
        for (int i = 0; i < bodyCountPerType; i++)
        {
            const float width = randomGenerator.real<float>(0.3f, 0.8f);
            const float height = randomGenerator.real<float>(0.3f, 0.8f);
            const float depth = randomGenerator.real<float>(0.3f, 0.8f);
            const float mass = width * height * depth;

            objects.createBox({
                .base.position = makeSpawnPosition(),
                .base.velocity = makeSpawnVelocity(),
                .base.rotation = makeRandomRotation(randomGenerator),
                .base.mass = mass,
                .base.materialIndex = materialIndex,
                .size = { width, height, depth }
                });
        }

        // Random convex polyhedra.
        std::vector<PS_AGONY3D::Vec3> localVertices;

        for (int i = 0; i < bodyCountPerType; i++)
        {
            const float radius = randomGenerator.real<float>(0.25f, 0.6f);
            const float mass = 1.2f;

            const size_t pointCount = randomGenerator.integer<size_t>(6, 14);
            makeConvexPolyhedronPoints(randomGenerator, localVertices, pointCount, radius);

            objects.createPolyhedron({
                .base.position = makeSpawnPosition(),
                .base.velocity = makeSpawnVelocity(),
                .base.rotation = makeRandomRotation(randomGenerator),
                .base.mass = mass,
                .base.materialIndex = materialIndex,
                .localVertices = localVertices
                });
        }

        // Capsules.
        for (int i = 0; i < bodyCountPerType; i++)
        {
            const float length = randomGenerator.real<float>(0.3f, 0.8f);
            const float radius = randomGenerator.real<float>(0.3f, 0.8f);
            const float mass = pi * radius * radius * (length + 4.0f / 3.0f * radius);

            objects.createCapsule({
                .base.position = makeSpawnPosition(),
                .base.velocity = makeSpawnVelocity(),
                .base.rotation = makeRandomRotation(randomGenerator),
                .base.mass = mass,
                .base.materialIndex = materialIndex,
                .length = length,
                .radius = radius
                });
        }
    }
}
