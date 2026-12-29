#pragma once
#include "Shared.h"

#include "PS_AGONY3D/Updaters/AccelerationUpdater.h"

namespace Scenes
{
    void load_StackedPyramid(PS_AGONY3D::SimulationAPIs simulation)
    {
        auto& updaters = simulation.updaters;
        auto& objects = simulation.objects;
        auto& materials = simulation.materials;

        // Gravity.
        updaters.create<PS_AGONY3D::AccelerationUpdater>(PS_AGONY3D::UpdaterPhase::Acceleration, 0, PS_AGONY3D::Vec3(0.0f, -9.81f, 0.0f));

        constexpr int pyramidRows = 20;
        constexpr float boxSize = 0.5f;
        constexpr float boxMass = 1.0f;

        constexpr float floorThickness = 2.0f;
        constexpr float floorWidth = (pyramidRows + 8) * boxSize * 3;
        constexpr float floorDepth = floorWidth;

        // High friction and low elasticity keep the pyramid stable on spawn.
        PS_AGONY3D::Material pyramidMaterial = {
            .elasticity = 0.1f,
            .staticFriction = 0.8f,
            .dynamicFriction = 0.6f
        };
        PS_AGONY3D::MaterialIndex materialIndex = materials.create(pyramidMaterial);

        objects.createBox({
            .base.position = { 0.0f, -floorThickness * 0.5f, 0.0f },
            .base.mass = 0, // Static body.
            .base.materialIndex = materialIndex,
            .size = { floorWidth, floorThickness, floorDepth }
            });

        // Square layers go from the bottom up to the apex.
        for (int row = 0; row < pyramidRows; row++)
        {
            const int boxesPerSide = pyramidRows - row;

            // Center every layer around the vertical axis.
            const float start = -0.5f * (boxesPerSide - 1) * boxSize;
            const float y = (row + 0.5f) * boxSize;

            for (int depth = 0; depth < boxesPerSide; depth++)
            {
                for (int column = 0; column < boxesPerSide; column++)
                {
                    objects.createBox({
                        .base.position = { start + column * boxSize, y, start + depth * boxSize },
                        .base.mass = boxMass,
                        .base.materialIndex = materialIndex,
                        .size = { boxSize, boxSize, boxSize }
                        });
                }
            }
        }

        constexpr float ballRadius = 1.0f;
        objects.createSphere({
            .base.position = { -floorWidth * 0.5f + 2.0f, ballRadius, 0.0f },
            .base.mass = 50.0f,
            .base.materialIndex = materialIndex,
            .radius = ballRadius
            });
    }
}
