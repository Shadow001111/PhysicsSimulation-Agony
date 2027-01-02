#pragma once
#include "Shared.h"

#include "PS_AGONY2D/Updaters/AccelerationUpdater.h"

namespace Scenes
{
    void load_StackedPyramid(PS_AGONY2D::SimulationAPIs simulation, Ecstasy::Random::Generator& randomGenerator)
    {
        // Gravity.
        auto& updaters = simulation.updaters;
        auto& materials = simulation.materials;

        updaters.create<PS_AGONY2D::AccelerationUpdater>(PS_AGONY2D::UpdaterPhase::Acceleration, 0, PS_AGONY2D::Vec2(0.0, -9.81));

        //
        auto& objects = simulation.objects;

        constexpr int pyramidRows = 100;
        constexpr float boxWidth = 0.5f;
        constexpr float boxHeight = 0.5f;
        constexpr float boxMass = 1.0f;

        constexpr float floorThickness = 2.0f;
        constexpr float floorWidth = (pyramidRows + 8) * boxWidth * 3;

        // High friction and low elasticity keep the pyramid stable on spawn.
        PS_AGONY2D::Material pyramidMaterial = {
            .elasticity = 0.1f,
            .staticFriction = 0.8f,
            .dynamicFriction = 0.6f
        };
        PS_AGONY2D::MaterialIndex materialIndex = materials.create(pyramidMaterial);

        objects.createBox({
            .base.position = { 0.0f, -floorThickness * 0.5f },
            .base.mass = 0, // Static body.
            .base.materialIndex = materialIndex,
            .size = { floorWidth, floorThickness }
            });

        // Rows go from the bottom up to the apex.
        for (int row = 0; row < pyramidRows; row++)
        {
            const int boxesInRow = pyramidRows - row;

            // Center every row around x = 0.
            const float startX = -0.5f * (boxesInRow - 1) * boxWidth;
            const float y = (row + 0.5f) * boxHeight;

            for (int column = 0; column < boxesInRow; column++)
            {
                const float x = startX + column * boxWidth;

                objects.createBox({
                    .base.position = { x, y },
                    .base.velocity = { 0.0f, 0.0f },
                    .base.rotation = 0.0f,
                    .base.angularVelocity = 0.0f,
                    .base.mass = boxMass,
                    .base.materialIndex = materialIndex,
                    .size = { boxWidth, boxHeight }
                    });
            }
        }

        constexpr float ballRadius = 1.0f;
        objects.createCircle({
            .base.position = { -floorWidth * 0.5f + 2.0f, ballRadius },
            .base.velocity = { 0.0f, 0.0f },
            .base.rotation = 0.0f,
            .base.angularVelocity = 0.0f,
            .base.mass = 50.0f,
            .base.materialIndex = materialIndex,
            .radius = ballRadius
            });
    }
}