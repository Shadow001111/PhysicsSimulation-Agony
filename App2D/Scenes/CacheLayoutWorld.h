#pragma once
#include "Shared.h"

#include "PS_AGONY2D/Updaters/AccelerationUpdater.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

namespace Scenes
{
    // Both layouts contain identical bodies, only the creation order differs.
    // Sleeping should be disabled: it reorders bodies and stops solving them.
    void load_CacheLayoutWorld(
        PS_AGONY2D::SimulationAPIs simulation,
        Ecstasy::Random::Generator& randomGenerator,
        SceneOrientation sceneOrientation,
        const int bodyCountPerType,
        const bool isSpatiallyOrdered
    )
    {
        auto& updaters = simulation.updaters;
        auto& objects = simulation.objects;
        auto& materials = simulation.materials;

        // Gravity.
        updaters.create<PS_AGONY2D::AccelerationUpdater>(PS_AGONY2D::UpdaterPhase::Acceleration, 0, PS_AGONY2D::Vec2(0.0, -9.81));

        // No bounce, so bodies settle near their spawn neighbors.
        PS_AGONY2D::Material worldMaterial = {
            .elasticity = 0.0f,
            .staticFriction = 0.8f,
            .dynamicFriction = 0.6f
        };
        PS_AGONY2D::MaterialIndex materialIndex = materials.create(worldMaterial);

        constexpr int shapeTypeCount = 4;
        constexpr float cellSize = 1.2f; // Larger than any body.
        constexpr float wallThickness = 5.0f;
        constexpr float floorTopY = -20.0f;

        const int bodyCount = bodyCountPerType * shapeTypeCount;

        // About four times wider than tall, to keep the pile stable.
        const int columnCount = std::max(1, static_cast<int>(std::ceil(std::sqrt(bodyCount * 4.0f))));
        const int rowCount = (bodyCount + columnCount - 1) / columnCount;

        const float worldWidth = columnCount * cellSize;
        const float wallHeight = rowCount * cellSize + 20.0f;

        const auto createStaticBox = [&](float x, float y, float width, float height)
            {
                objects.createBox({
                    .base.position = { x + sceneOrientation.offsetX, y + sceneOrientation.offsetY },
                    .base.mass = 0,
                    .base.materialIndex = materialIndex,
                    .size = { width, height }
                    });
            };

        const float wallX = worldWidth * 0.5f + wallThickness * 0.5f;
        const float wallY = floorTopY + wallHeight * 0.5f;

        createStaticBox(-wallX, wallY, wallThickness, wallHeight);
        createStaticBox(wallX, wallY, wallThickness, wallHeight);
        createStaticBox(0.0f, floorTopY - wallThickness * 0.5f, worldWidth + wallThickness * 2.0f, wallThickness);

        enum class Shape
        {
            Circle,
            Box,
            Polygon,
            Capsule
        };

        constexpr size_t maxVerticesCount = 8;

        struct BodySpawn
        {
            Shape shape;
            uint32_t mortonCode;
            float x, y;
            float rotation;
            float radius;
            float width, height;
            float length;
            size_t verticesCount;
            std::vector<PS_AGONY2D::Vec2> localVertices;
        };

        std::mt19937 layoutEngine{ 12345 };

        std::vector<Shape> shapes(bodyCount);
        for (int i = 0; i < bodyCount; i++)
        {
            shapes[i] = static_cast<Shape>(i % shapeTypeCount);
        }
        std::ranges::shuffle(shapes, layoutEngine);

        const auto spreadBits = [](uint32_t value)
            {
                value = (value | (value << 8)) & 0x00FF00FFu;
                value = (value | (value << 4)) & 0x0F0F0F0Fu;
                value = (value | (value << 2)) & 0x33333333u;
                value = (value | (value << 1)) & 0x55555555u;
                return value;
            };

        // Describe all bodies first, so both layouts use the same random values.
        std::vector<BodySpawn> spawns(bodyCount);
        for (int i = 0; i < bodyCount; i++)
        {
            const int column = i % columnCount;
            const int row = i / columnCount;

            BodySpawn& spawn = spawns[i];
            spawn.shape = shapes[i];
            spawn.mortonCode = spreadBits(column) | (spreadBits(row) << 1);
            spawn.x = -worldWidth * 0.5f + (column + 0.5f) * cellSize + sceneOrientation.offsetX;
            spawn.y = floorTopY + (row + 0.5f) * cellSize + sceneOrientation.offsetY;
            spawn.rotation = randomGenerator.real<float>(0.0f, 6.28f);

            switch (spawn.shape)
            {
            case Shape::Circle:
                spawn.radius = randomGenerator.real<float>(0.25f, 0.5f);
                break;
            case Shape::Box:
                spawn.width = randomGenerator.real<float>(0.4f, 0.8f);
                spawn.height = randomGenerator.real<float>(0.4f, 0.8f);
                break;
            case Shape::Polygon:
                spawn.radius = randomGenerator.real<float>(0.3f, 0.55f);
                spawn.verticesCount = randomGenerator.integer<size_t>(3, maxVerticesCount);
                spawn.localVertices = makeConvexPolygon(randomGenerator, spawn.verticesCount, spawn.radius);
                break;
            case Shape::Capsule:
                spawn.length = randomGenerator.real<float>(0.2f, 0.5f);
                spawn.radius = randomGenerator.real<float>(0.2f, 0.3f);
                break;
            }
        }

        // Creation order becomes memory order.
        if (isSpatiallyOrdered)
        {
            std::ranges::sort(spawns, {}, &BodySpawn::mortonCode);
        }
        else
        {
            std::ranges::shuffle(spawns, layoutEngine);
        }

        for (BodySpawn& spawn : spawns)
        {
            switch (spawn.shape)
            {
            case Shape::Circle:
                objects.createCircle({
                    .base.position = { spawn.x, spawn.y },
                    .base.mass = 3.14159f * spawn.radius * spawn.radius,
                    .base.materialIndex = materialIndex,
                    .radius = spawn.radius
                    });
                break;
            case Shape::Box:
                objects.createBox({
                    .base.position = { spawn.x, spawn.y },
                    .base.rotation = spawn.rotation,
                    .base.mass = spawn.width * spawn.height,
                    .base.materialIndex = materialIndex,
                    .size = { spawn.width, spawn.height }
                    });
                break;
            case Shape::Polygon:
            {
                objects.createPolygon({
                    .base.position = { spawn.x, spawn.y },
                    .base.rotation = spawn.rotation,
                    .base.mass = 1.2f,
                    .base.materialIndex = materialIndex,
                    .localVertices = { spawn.localVertices.data(), spawn.verticesCount }
                    });
                break;
            }
            case Shape::Capsule:
                objects.createCapsule({
                    .base.position = { spawn.x, spawn.y },
                    .base.rotation = spawn.rotation,
                    .base.mass = (spawn.length * 2.0f + float(PS_AGONY2D::Constants::PI) * spawn.radius) * spawn.radius,
                    .base.materialIndex = materialIndex,
                    .length = spawn.length,
                    .radius = spawn.radius
                    });
                break;
            }
        }
    }
}
