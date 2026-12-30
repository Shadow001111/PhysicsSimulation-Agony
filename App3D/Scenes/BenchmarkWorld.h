#pragma once
#include "Shared.h"

namespace Scenes
{
    // Grid of mixed shapes with random sizes: some neighbors overlap, others don't.
    void load_BenchmarkWorld(
        PS_AGONY3D::SimulationAPIs simulation,
        Ecstasy::Random::Generator& randomGenerator,
        int bodyCount = 20'000
    )
    {
        auto& objects = simulation.objects;

        const PS_AGONY3D::MaterialIndex materialIndex = simulation.materials.create({
            .elasticity = 0.2f,
            .staticFriction = 0.5f,
            .dynamicFriction = 0.4f
            });

        constexpr float spacing = 1.0f;
        constexpr float minExtent = 0.35f;
        constexpr float maxExtent = 0.65f;
        constexpr int shapeTypeCount = 4;
        constexpr size_t polyhedronPointCount = 10;

        const int sideCount = static_cast<int>(std::ceil(std::cbrt(static_cast<float>(bodyCount))));

        std::vector<PS_AGONY3D::Vec3> localVertices;

        const auto makeRandomVector = [&]()
            {
                return PS_AGONY3D::Vec3{
                    randomGenerator.real<float>(-1.0f, 1.0f),
                    randomGenerator.real<float>(-1.0f, 1.0f),
                    randomGenerator.real<float>(-1.0f, 1.0f)
                };
            };

        for (int i = 0; i < bodyCount; i++)
        {
            const PS_AGONY3D::Vec3 position = spacing * PS_AGONY3D::Vec3(
                static_cast<float>(i % sideCount),
                static_cast<float>(i / sideCount % sideCount),
                static_cast<float>(i / (sideCount * sideCount))
            );

            const float extent = randomGenerator.real<float>(minExtent, maxExtent);
            const PS_AGONY3D::Quat rotation = makeRandomRotation(randomGenerator);
            const PS_AGONY3D::Vec3 velocity = makeRandomVector();
            const PS_AGONY3D::Vec3 angularVelocity = makeRandomVector();
            const float mass = 8.0f * extent * extent * extent;

            switch (i % shapeTypeCount)
            {
            case 0:
                objects.createSphere({
                    .base.position = position,
                    .base.velocity = velocity,
                    .base.rotation = rotation,
                    .base.angularVelocity = angularVelocity,
                    .base.mass = mass,
                    .base.materialIndex = materialIndex,
                    .radius = extent
                    });
                break;
            case 1:
                objects.createBox({
                    .base.position = position,
                    .base.velocity = velocity,
                    .base.rotation = rotation,
                    .base.angularVelocity = angularVelocity,
                    .base.mass = mass,
                    .base.materialIndex = materialIndex,
                    .size = { 2.0f * extent, 1.6f * extent, 1.2f * extent }
                    });
                break;
            case 2:
                objects.createCapsule({
                    .base.position = position,
                    .base.velocity = velocity,
                    .base.rotation = rotation,
                    .base.angularVelocity = angularVelocity,
                    .base.mass = mass,
                    .base.materialIndex = materialIndex,
                    .length = extent,
                    .radius = 0.5f * extent
                    });
                break;
            default:
                makeConvexPolyhedronPoints(randomGenerator, localVertices, polyhedronPointCount, extent);
                objects.createPolyhedron({
                    .base.position = position,
                    .base.velocity = velocity,
                    .base.rotation = rotation,
                    .base.angularVelocity = angularVelocity,
                    .base.mass = mass,
                    .base.materialIndex = materialIndex,
                    .localVertices = localVertices
                    });
                break;
            }
        }
    }
}
