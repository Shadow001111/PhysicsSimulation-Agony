#pragma once
#include "Shared.h"

namespace Scenes
{
    void load_NonOverlappingSpheres(
        PS_AGONY3D::SimulationAPIs simulation,
        Ecstasy::Random::Generator& randomGenerator,
        int bodyCount = 128'000,
        float minRadius = 0.15f,
        float maxRadius = 0.5f,
        float minGap = 0.01f
    )
    {
        if (bodyCount <= 0)
        {
            return;
        }

        const PS_AGONY3D::MaterialIndex materialIndex = simulation.materials.create({
            .elasticity = 0.5f,
            .staticFriction = 0.2f,
            .dynamicFriction = 0.2f
            });

        const float spacing = 2.0f * maxRadius + minGap;
        const int cellsPerSide = static_cast<int>(std::ceil(std::cbrt(static_cast<double>(bodyCount))));

        for (int bodyIndex = 0; bodyIndex < bodyCount; bodyIndex++)
        {
            const float radius = randomGenerator.real<float>(minRadius, maxRadius);

            addSphere(simulation.objects, materialIndex, cubeCellPosition(bodyIndex, cellsPerSide, spacing), radius, sphereMass(radius));
        }
    }
}
