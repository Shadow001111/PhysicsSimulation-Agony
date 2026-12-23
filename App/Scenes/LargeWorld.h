#pragma once
#include "Shared.h"

#include "PS_AGONY2D/Updaters/AccelerationUpdater.h"

namespace Scenes
{
    void load_LargeWorld(
        PS_AGONY2D::SimulationAPIs simulation,
        Ecstasy::Random::Generator& randomGenerator,
        SceneOrientation sceneOrientation,
        const int bodyCountPerType
    )
    {
        auto& updaters = simulation.updaters;
        auto& objects = simulation.objects;
        auto& materials = simulation.materials;

        // Gravity.
        updaters.create<PS_AGONY2D::AccelerationUpdater>(PS_AGONY2D::UpdaterPhase::Acceleration, 0, PS_AGONY2D::Vec2(0.0, -9.81));

        //
        constexpr float worldWidth = 125.0f;
        constexpr float terrainSegmentWidth = 16.0f;
        constexpr float wallThickness = 5.0f;
        constexpr float wallHeight = 80.0f;
        constexpr float terrainBaseY = -20.0f;

        PS_AGONY2D::Material worldMaterial = {
            .elasticity = 0.5f,
            .staticFriction = 0.8f,
            .dynamicFriction = 0.6f
        };
        PS_AGONY2D::MaterialIndex materialIndex = materials.create(worldMaterial);

        // Left wall.
        objects.createBox({
            .base.position = { -worldWidth * 0.5f - wallThickness * 0.5f + sceneOrientation.offsetX, wallHeight * 0.5f + terrainBaseY + sceneOrientation.offsetY },
            .base.mass = 0, // Static body.
            .base.materialIndex = materialIndex,
            .size = { wallThickness, wallHeight }
            });

        // Right wall.
        objects.createBox({
            .base.position = { worldWidth * 0.5f + wallThickness * 0.5f + sceneOrientation.offsetX, wallHeight * 0.5f + terrainBaseY + sceneOrientation.offsetY },
            .base.mass = 0, // Static body.
            .base.materialIndex = materialIndex,
            .size = { wallThickness, wallHeight }
            });

        // Terrain heights come from a clamped random walk.
        const int terrainSegments = static_cast<int>(std::ceil(worldWidth / terrainSegmentWidth));
        std::vector<float> heights(terrainSegments + 1);
        float currentHeight = 0.0f;

        for (int i = 0; i <= terrainSegments; i++) {
            heights[i] = currentHeight;
            currentHeight += randomGenerator.real<float>(-2.0f, 2.0f);
            currentHeight = std::fmax(-6.0f, std::fmin(currentHeight, 18.0f));
        }

        // Each segment is a convex quad with its anchor at the base midpoint.
        constexpr float halfSegmentWidth = terrainSegmentWidth * 0.5f;
        for (int i = 0; i < terrainSegments; i++) {
            const float segmentStartX = -worldWidth * 0.5f + i * terrainSegmentWidth;
            const float leftHeight = heights[i];
            const float rightHeight = heights[i + 1];

            const float positionX = segmentStartX + halfSegmentWidth;
            const float positionY = terrainBaseY;

            // Counter-clockwise, relative to the body position.
            PS_AGONY2D::Vec2 localVertices[4] = {
                { -halfSegmentWidth, 0.0f },                     // Bottom left.
                {  halfSegmentWidth, 0.0f },                     // Bottom right.
                {  halfSegmentWidth, rightHeight - terrainBaseY }, // Top right.
                { -halfSegmentWidth, leftHeight - terrainBaseY }   // Top left.
            };

            objects.createPolygon({
                .base.position = { positionX + sceneOrientation.offsetX, positionY + sceneOrientation.offsetY },
                .base.mass = 0,
                .base.materialIndex = materialIndex,
                .localVertices = { localVertices, 4 }
                });
        }

        // Keep spawns slightly away from the side walls.
        const float spawnBufferX = worldWidth * 0.45f;
        constexpr float spawnMaxY = wallHeight + terrainBaseY;
        constexpr float spawnMinY = terrainBaseY + 25.0f;

        // Circles.
        for (int i = 0; i < bodyCountPerType; i++) {
            const float x = randomGenerator.real<float>(-spawnBufferX, spawnBufferX);
            const float y = randomGenerator.real<float>(spawnMinY, spawnMaxY);
            const float velocityX = randomGenerator.real<float>(-1.5f, 1.5f);
            const float velocityY = randomGenerator.real<float>(-1.0f, 0.0f);
            const float radius = randomGenerator.real<float>(0.15f, 0.5f);
            const float mass = 3.14159f * radius * radius;

            objects.createCircle({
                .base.position = { x + sceneOrientation.offsetX, y + sceneOrientation.offsetY },
                .base.velocity = { velocityX, velocityY },
                .base.rotation = 0.0f,
                .base.angularVelocity = 0.0f,
                .base.mass = mass,
                .base.materialIndex = materialIndex,
                .radius = radius
                });
        }

        // Boxes.
        for (int i = 0; i < bodyCountPerType; i++) {
            const float x = randomGenerator.real<float>(-spawnBufferX, spawnBufferX);
            const float y = randomGenerator.real<float>(spawnMinY, spawnMaxY);
            const float velocityX = randomGenerator.real<float>(-1.5f, 1.5f);
            const float velocityY = randomGenerator.real<float>(-1.0f, 0.0f);
            const float rotation = randomGenerator.real<float>(0.0f, 6.28f);
            const float width = randomGenerator.real<float>(0.3f, 0.8f);
            const float height = randomGenerator.real<float>(0.3f, 0.8f);
            const float mass = width * height;

            objects.createBox({
                .base.position = { x + sceneOrientation.offsetX, y + sceneOrientation.offsetY },
                .base.velocity = { velocityX, velocityY },
                .base.rotation = rotation,
                .base.mass = mass,
                .base.materialIndex = materialIndex,
                .size = { width, height }
                });
        }

        // Random convex polygons.
        for (int i = 0; i < bodyCountPerType; i++) {
            const float x = randomGenerator.real<float>(-spawnBufferX, spawnBufferX);
            const float y = randomGenerator.real<float>(spawnMinY, spawnMaxY);
            const float velocityX = randomGenerator.real<float>(-1.5f, 1.5f);
            const float velocityY = randomGenerator.real<float>(-1.0f, 0.0f);
            const float rotation = randomGenerator.real<float>(0.0f, 6.28f);
            const float radius = randomGenerator.real<float>(0.25f, 0.6f);
            const float mass = 1.2f;

            constexpr size_t maxVerticesCount = 8;
            const size_t verticesCount = randomGenerator.integer<size_t>(3, maxVerticesCount);
            auto localVertices = makeConvexPolygon(randomGenerator, verticesCount, radius);

            objects.createPolygon({
                .base.position = { x + sceneOrientation.offsetX, y + sceneOrientation.offsetY },
                .base.velocity = { velocityX, velocityY },
                .base.rotation = rotation,
                .base.mass = mass,
                .base.materialIndex = materialIndex,
                .localVertices = { localVertices.data(), verticesCount },
                });
        }

        // Capsules.
        for (int i = 0; i < bodyCountPerType; i++) {
            const float x = randomGenerator.real<float>(-spawnBufferX, spawnBufferX);
            const float y = randomGenerator.real<float>(spawnMinY, spawnMaxY);
            const float velocityX = randomGenerator.real<float>(-1.5f, 1.5f);
            const float velocityY = randomGenerator.real<float>(-1.0f, 0.0f);
            const float rotation = randomGenerator.real<float>(0.0f, 6.28f);
            const float length = randomGenerator.real<float>(0.3f, 0.8f);
            const float radius = randomGenerator.real<float>(0.3f, 0.8f);
            const float mass = (length * 2.0f + float(PS_AGONY2D::Constants::PI) * radius) * radius;

            objects.createCapsule({
                .base.position = { x + sceneOrientation.offsetX, y + sceneOrientation.offsetY },
                .base.velocity = { velocityX, velocityY },
                .base.rotation = rotation,
                .base.mass = mass,
                .base.materialIndex = materialIndex,
                .length = length,
                .radius = radius
                });
        }
    }
}