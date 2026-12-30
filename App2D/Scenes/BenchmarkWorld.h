#pragma once
#include "Shared.h"

namespace Scenes
{
    // Grid of mixed shapes with random sizes: some neighbors overlap, others don't.
    void load_BenchmarkWorld(
        PS_AGONY2D::SimulationAPIs simulation,
        Ecstasy::Random::Generator& randomGenerator,
        int bodyCount = 20'000
    )
    {
        auto& objects = simulation.objects;

        const PS_AGONY2D::MaterialIndex materialIndex = simulation.materials.create({
            .elasticity = 0.2f,
            .staticFriction = 0.5f,
            .dynamicFriction = 0.4f
            });

        constexpr float spacing = 1.0f;
        constexpr float minExtent = 0.35f;
        constexpr float maxExtent = 0.65f;
        constexpr int shapeTypeCount = 4;
        constexpr size_t polygonVertexCount = 6;

        const int columnCount = static_cast<int>(std::ceil(std::sqrt(static_cast<float>(bodyCount))));

        for (int i = 0; i < bodyCount; i++)
        {
            const float positionX = static_cast<float>(i % columnCount) * spacing;
            const float positionY = static_cast<float>(i / columnCount) * spacing;

            const float extent = randomGenerator.real<float>(minExtent, maxExtent);
            const float rotation = randomGenerator.real<float>(0.0f, 6.28f);
            const float velocityX = randomGenerator.real<float>(-1.0f, 1.0f);
            const float velocityY = randomGenerator.real<float>(-1.0f, 1.0f);
            const float angularVelocity = randomGenerator.real<float>(-1.0f, 1.0f);
            const float mass = 4.0f * extent * extent;

            switch (i % shapeTypeCount)
            {
            case 0:
                objects.createCircle({
                    .base.position = { positionX, positionY },
                    .base.velocity = { velocityX, velocityY },
                    .base.rotation = rotation,
                    .base.angularVelocity = angularVelocity,
                    .base.mass = mass,
                    .base.materialIndex = materialIndex,
                    .radius = extent
                    });
                break;
            case 1:
                objects.createBox({
                    .base.position = { positionX, positionY },
                    .base.velocity = { velocityX, velocityY },
                    .base.rotation = rotation,
                    .base.angularVelocity = angularVelocity,
                    .base.mass = mass,
                    .base.materialIndex = materialIndex,
                    .size = { 2.0f * extent, 2.0f * extent }
                    });
                break;
            case 2:
                objects.createCapsule({
                    .base.position = { positionX, positionY },
                    .base.velocity = { velocityX, velocityY },
                    .base.rotation = rotation,
                    .base.angularVelocity = angularVelocity,
                    .base.mass = mass,
                    .base.materialIndex = materialIndex,
                    .length = extent,
                    .radius = 0.5f * extent
                    });
                break;
            default:
            {
                std::vector<PS_AGONY2D::Vec2> localVertices = makeConvexPolygon(randomGenerator, polygonVertexCount, extent);
                objects.createPolygon({
                    .base.position = { positionX, positionY },
                    .base.velocity = { velocityX, velocityY },
                    .base.rotation = rotation,
                    .base.angularVelocity = angularVelocity,
                    .base.mass = mass,
                    .base.materialIndex = materialIndex,
                    .localVertices = { localVertices.data(), localVertices.size() }
                    });
                break;
            }
            }
        }
    }
}
