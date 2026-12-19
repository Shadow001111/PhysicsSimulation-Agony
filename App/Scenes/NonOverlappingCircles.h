#pragma once
#include "Shared.h"

namespace Scenes
{
    void load_NonOverlappingCircles(
        PS_AGONY2D::Simulation& simulation,
        Ecstasy::Random::Generator& randomGenerator,
        int bodyCount = 128'000,
        float minRadius = 0.15f,
        float maxRadius = 0.5f,
        float minGap = 0.01f
    )
    {
        simulation.getSimulationSettings().integratorSettings.gravity = { 0.0f, 0.0f };

        if (bodyCount <= 0) return;

        auto& objects = simulation.objects();
        const PS_AGONY2D::MaterialIndex circleMaterial = simulation.createMaterial({
            .elasticity = 0.5f,
            .staticFriction = 0.2f,
            .dynamicFriction = 0.2f
            });

        const float safeMinR = std::max(0.01f, minRadius);
        const float safeMaxR = std::max(safeMinR, maxRadius);
        const float safeGap = std::max(0.0f, minGap);

        // Spacing sized for the largest possible circle so adjacent slots never touch.
        const float spacing = 2.0f * safeMaxR + safeGap;
        const float maxJitter = 0.25f * safeGap;

        const int cols = static_cast<int>(std::ceil(std::sqrt(static_cast<double>(bodyCount))));
        const int rows = (bodyCount + cols - 1) / cols;

        const float spanX = static_cast<float>(cols) * spacing;
        const float spanY = static_cast<float>(rows) * spacing;
        const float startX = -0.5f * spanX + 0.5f * spacing;
        const float startY = -0.5f * spanY + 0.5f * spacing;

        constexpr float pi = 3.14159265359f;
        constexpr float twoPi = 2.0f * pi;

        int spawned = 0;
        for (int r = 0; r < rows && spawned < bodyCount; ++r)
        {
            const float baseY = startY + static_cast<float>(r) * spacing;

            for (int c = 0; c < cols && spawned < bodyCount; ++c, ++spawned)
            {
                const float baseX = startX + static_cast<float>(c) * spacing;

                const float radius = randomGenerator.real<float>(safeMinR, safeMaxR);
                const float jitterAngle = randomGenerator.real<float>(0.0f, twoPi);
                const float jitterDist = randomGenerator.real<float>(0.0f, maxJitter);

                const float x = baseX + std::cos(jitterAngle) * jitterDist;
                const float y = baseY + std::sin(jitterAngle) * jitterDist;
                const float mass = pi * radius * radius;

                objects.createCircle({
                    .base.position = { x, y },
                    .base.velocity = { 0.0f, 0.0f },
                    .base.rotation = 0.0f,
                    .base.angularVelocity = 10000.0f,
                    .base.mass = mass,
                    .base.materialIndex = circleMaterial,
                    .radius = radius
                    });
            }
        }
    }
}