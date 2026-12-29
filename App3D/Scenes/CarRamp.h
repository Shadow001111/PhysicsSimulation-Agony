#pragma once
#include "Shared.h"

#include "Prefabs/Car.h"

#include "PS_AGONY3D/Updaters/AccelerationUpdater.h"

#include <algorithm>

namespace Scenes
{
    void load_CarRamp(PS_AGONY3D::SimulationAPIs simulation)
    {
        auto& updaters = simulation.updaters;
        auto& objects = simulation.objects;
        auto& materials = simulation.materials;

        // Gravity.
        updaters.create<PS_AGONY3D::AccelerationUpdater>(PS_AGONY3D::UpdaterPhase::Acceleration, 0, PS_AGONY3D::Vec3(0.0f, -9.81f, 0.0f));

        PS_AGONY3D::Material environmentMaterial = {
            .elasticity = 0.05f,
            .staticFriction = 0.9f,
            .dynamicFriction = 0.7f
        };
        PS_AGONY3D::MaterialIndex environmentMaterialIndex = materials.create(environmentMaterial);

        constexpr int rampSegments = 120;
        constexpr float rampRadius = 65.0f;
        constexpr float yStart = 90.0f;
        constexpr float terrainBaseY = -60.0f;
        constexpr float flatWidth = 350.0f;
        constexpr float flatGroundY = yStart - 2.0f * rampRadius;
        constexpr float trackDepth = 40.0f;
        constexpr float halfTrackDepth = trackDepth * 0.5f;

        constexpr float pi = 3.14159265359f;
        constexpr float rampWidth = rampRadius * pi;
        constexpr float leftRampStartX = -flatWidth * 0.5f - rampWidth;

        // Solves theta - sin(theta) = targetArc with Newton iterations.
        auto solveTheta = [pi](float targetArc)
            {
                if (targetArc <= 0.0f) return 0.0f;
                if (targetArc >= pi) return pi;

                // Cubic approximation near zero as the initial guess.
                float theta = std::fmin(std::cbrt(6.0f * targetArc), pi);

                for (int iteration = 0; iteration < 5; iteration++)
                {
                    const float residual = theta - std::sin(theta) - targetArc;
                    const float derivative = 1.0f - std::cos(theta);
                    if (std::abs(derivative) < 1e-6f) break;
                    theta -= residual / derivative;
                }
                return std::clamp(theta, 0.0f, pi);
            };

        // Cycloid height at the given segment border.
        auto rampHeight = [&](int border)
            {
                const float theta = solveTheta(pi * border / rampSegments);
                return yStart - rampRadius * (1.0f - std::cos(theta));
            };

        // Both ramps are built from convex prisms, mirrored across x = 0.
        for (int i = 0; i < rampSegments; i++)
        {
            const float startX = leftRampStartX + rampWidth * i / rampSegments;
            const float endX = leftRampStartX + rampWidth * (i + 1) / rampSegments;
            const float startY = rampHeight(i);
            const float endY = rampHeight(i + 1);

            for (const float side : { 1.0f, -1.0f })
            {
                const PS_AGONY3D::Vec3 vertices[8] = {
                    { side * startX, terrainBaseY, -halfTrackDepth },
                    { side * endX, terrainBaseY, -halfTrackDepth },
                    { side * endX, endY, -halfTrackDepth },
                    { side * startX, startY, -halfTrackDepth },
                    { side * startX, terrainBaseY, halfTrackDepth },
                    { side * endX, terrainBaseY, halfTrackDepth },
                    { side * endX, endY, halfTrackDepth },
                    { side * startX, startY, halfTrackDepth }
                };

                objects.createPolyhedron({
                    .base.mass = 0,
                    .base.materialIndex = environmentMaterialIndex,
                    .localVertices = vertices
                    });
            }
        }

        // Flat runout between the ramps.
        objects.createBox({
            .base.position = { 0.0f, flatGroundY - 2.0f, 0.0f },
            .base.mass = 0,
            .base.materialIndex = environmentMaterialIndex,
            .size = { flatWidth, 4.0f, trackDepth }
            });

        // Car spawns on the left ramp, aligned with the surface.
        constexpr float spawnTheta = 0.35f;
        const PS_AGONY3D::Vec3 surfacePoint{
            leftRampStartX + 0.7f + rampRadius * (spawnTheta - std::sin(spawnTheta)),
            yStart + 20.4f - rampRadius * (1.0f - std::cos(spawnTheta)),
            0.0f
        };

        const float carAngle = std::atan2(-std::sin(spawnTheta), 1.0f - std::cos(spawnTheta));
        const PS_AGONY3D::Quat carRotation = glm::angleAxis(carAngle, PS_AGONY3D::Vec3(0.0f, 0.0f, 1.0f));
        constexpr float suspensionLift = 1.2f + 0.9f + 0.02f;
        const PS_AGONY3D::Vec3 carPosition = surfacePoint + carRotation * PS_AGONY3D::Vec3(0.0f, suspensionLift, 0.0f) + PS_AGONY3D::Vec3(0.5f, 0.0f, 0.0f);

        auto carMaterial = materials.create(Prefabs::CAR_MATERIAL);
        auto carWheelMaterial = materials.create(Prefabs::CAR_WHEEL_MATERIAL);

        Prefabs::load_Car(simulation, carPosition, carRotation, carMaterial, carWheelMaterial);

        // Destructible target wall on the flat ground.
        constexpr int wallRows = 12;
        constexpr int wallSlices = 8;
        constexpr float boxSize = 2.0f;
        constexpr float halfBoxSize = boxSize * 0.5f;
        constexpr float targetStartX = 50.0f;
        constexpr float targetStartY = flatGroundY + halfBoxSize;
        constexpr float targetStartZ = -0.5f * (wallSlices - 1) * boxSize;
        constexpr float targetMass = 2.5f;

        PS_AGONY3D::Vec3 cubeVertices[8];
        for (int i = 0; i < 8; i++)
        {
            cubeVertices[i] = {
                (i & 1) ? halfBoxSize : -halfBoxSize,
                (i & 2) ? halfBoxSize : -halfBoxSize,
                (i & 4) ? halfBoxSize : -halfBoxSize
            };
        }

        for (int slice = 0; slice < wallSlices; slice++)
        {
            const float z = targetStartZ + slice * boxSize;

            for (int row = 0; row < wallRows; row++)
            {
                const float y = targetStartY + row * boxSize;

                objects.createBox({
                    .base.position = { targetStartX, y, z },
                    .base.mass = targetMass,
                    .base.materialIndex = environmentMaterialIndex,
                    .size = { boxSize, boxSize, boxSize }
                    });

                objects.createSphere({
                    .base.position = { targetStartX + boxSize, y, z },
                    .base.mass = targetMass,
                    .base.materialIndex = environmentMaterialIndex,
                    .radius = halfBoxSize
                    });

                objects.createPolyhedron({
                    .base.position = { targetStartX + 2.0f * boxSize, y, z },
                    .base.mass = targetMass,
                    .base.materialIndex = environmentMaterialIndex,
                    .localVertices = cubeVertices
                    });

                // Upright capsules span two rows.
                if ((row & 1) == 0)
                {
                    objects.createCapsule({
                        .base.position = { targetStartX + 3.0f * boxSize, y + halfBoxSize, z },
                        .base.mass = targetMass,
                        .base.materialIndex = environmentMaterialIndex,
                        .length = boxSize,
                        .radius = halfBoxSize
                        });
                }
            }
        }
    }
}
