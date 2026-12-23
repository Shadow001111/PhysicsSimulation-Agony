#pragma once
#include "Shared.h"

#include "Prefabs/Car.h"

#include "PS_AGONY2D/Updaters/AccelerationUpdater.h"

namespace Scenes
{
    // Chassis center height above flat ground at rest for scale 1. Multiply by scale.
    static constexpr float CAR_REST_HEIGHT = 0.9f + 2.2f + 0.02f;

    void load_CarRamp(PS_AGONY2D::SimulationAPIs simulation, Ecstasy::Random::Generator& randomGenerator)
    {
        auto& updaters = simulation.updaters;
        auto& objects = simulation.objects;
        auto& materials = simulation.materials;

        // Gravity.
        updaters.create<PS_AGONY2D::AccelerationUpdater>(PS_AGONY2D::UpdaterPhase::Acceleration, 0, PS_AGONY2D::Vec2(0.0, -9.81));

        //

        PS_AGONY2D::Material environmentMaterial = {
            .elasticity = 0.05f,
            .staticFriction = 0.9f,
            .dynamicFriction = 0.7f
        };
        PS_AGONY2D::MaterialIndex environmentMaterialIndex = materials.create(environmentMaterial);

        constexpr int rampPoints = 120;
        constexpr float rampRadius = 65.0f;
        constexpr float yStart = 90.0f;
        constexpr float terrainBaseY = -60.0f;
        constexpr float flatWidth = 350.0f;
        constexpr float flatGroundY = yStart - 2.0f * rampRadius;

        constexpr float pi = 3.14159265359f;
        const float rampWidth = rampRadius * pi;

        const float leftRampStartX = -flatWidth * 0.5f - rampWidth;
        const float leftRampEndX = -flatWidth * 0.5f;

        // Left cycloid ramp with points evenly spaced on x.
        std::vector<PS_AGONY2D::Vec2> leftVertices;
        leftVertices.reserve(rampPoints + 3);

        leftVertices.push_back({ leftRampStartX, terrainBaseY });
        leftVertices.push_back({ leftRampEndX, terrainBaseY });

        // Solves theta - sin(theta) = targetArc with Newton iterations.
        auto solveTheta = [pi](float targetArc) {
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
            return std::fmax(0.0f, std::fmin(theta, pi));
            };

        for (int i = rampPoints; i >= 0; i--)
        {
            const float t = static_cast<float>(i) / rampPoints; // Goes from 1 to 0.
            const float x = leftRampStartX + t * rampWidth;

            const float theta = solveTheta(t * pi);
            const float y = yStart - rampRadius * (1.0f - std::cos(theta));

            leftVertices.push_back({ x, y });
        }

        // Mirror across the y axis. Reverse iteration keeps the counter-clockwise winding.
        std::vector<PS_AGONY2D::Vec2> rightVertices;
        rightVertices.reserve(leftVertices.size());
        for (auto it = leftVertices.rbegin(); it != leftVertices.rend(); it++)
        {
            rightVertices.push_back({ -it->x, it->y });
        }

        objects.createPolygon({
            .base.position = { 0.0f, 0.0f },
            .base.mass = 0,
            .base.materialIndex = environmentMaterialIndex,
            .localVertices = { leftVertices.data(), leftVertices.size() },
            .concaveDecompositionMethod = PS_AGONY2D::PhysicsGeometry::ConcaveDecompositionMethod::ReflexAngleBisector
            });

        objects.createPolygon({
            .base.position = { 0.0f, 0.0f },
            .base.mass = 0,
            .base.materialIndex = environmentMaterialIndex,
            .localVertices = { rightVertices.data(), rightVertices.size() },
            .concaveDecompositionMethod = PS_AGONY2D::PhysicsGeometry::ConcaveDecompositionMethod::ReflexAngleBisector
            });

        // Flat runout between the ramps.
        objects.createBox({
            .base.position = { 0.0f, flatGroundY - 2.0f },
            .base.mass = 0,
            .base.materialIndex = environmentMaterialIndex,
            .size = { flatWidth, 4.0f }
            });

        // Car spawns on the left ramp, aligned with the surface.
        const float spawnTheta = 0.35f;
        float carX = leftRampStartX + 0.7f + rampRadius * (spawnTheta - std::sin(spawnTheta));
        float carY = yStart + 20.4f - rampRadius * (1.0f - std::cos(spawnTheta));

        const float carRotation = std::atan2(-std::sin(spawnTheta), 1.0f - std::cos(spawnTheta));
        const float suspensionLift = 1.2f + 0.9f + 0.02f;
        carX += -std::sin(carRotation) * suspensionLift;
        carY += std::cos(carRotation) * suspensionLift;

        auto carMaterial = materials.create(Prefabs::CAR_MATERIAL);
        auto carWheelMaterial = materials.create(Prefabs::CAR_WHEEL_MATERIAL);

        Prefabs::load_Car(simulation, carX, carY, carRotation, carMaterial, carWheelMaterial);

        // Destructible target wall on the flat ground.
        constexpr int wallRows = 12;
        constexpr int wallColumns = 4;
        constexpr float boxSize = 2.0f;
        const float targetStartX = 50.0f;
        const float targetStartY = flatGroundY + (boxSize * 0.5f);

        PS_AGONY2D::Vec2 boxPolygonVertices[4] = {
            { -boxSize * 0.5f, -boxSize * 0.5f },
            {  boxSize * 0.5f, -boxSize * 0.5f },
            {  boxSize * 0.5f,  boxSize * 0.5f },
            { -boxSize * 0.5f,  boxSize * 0.5f }
        };

        for (int row = 0; row < wallRows; row++)
        {
            for (int column = 0; column < wallColumns; column++)
            {
                if (column == 0)
                {
                    objects.createBox({
                        .base.position = { targetStartX + (column * boxSize), targetStartY + (row * boxSize) },
                        .base.velocity = { 0.0f, 0.0f },
                        .base.rotation = 0.0f,
                        .base.mass = 2.5f,
                        .base.materialIndex = environmentMaterialIndex,
                        .size = { boxSize, boxSize }
                        });
                }
                else if (column == 1)
                {
                    objects.createCircle({
                        .base.position = { targetStartX + (column * boxSize), targetStartY + (row * boxSize) },
                        .base.velocity = { 0.0f, 0.0f },
                        .base.rotation = 0.0f,
                        .base.mass = 2.5f,
                        .base.materialIndex = environmentMaterialIndex,
                        .radius = boxSize * 0.5f
                        });
                }
                else if (column == 2)
                {
                    objects.createPolygon({
                        .base.position = { targetStartX + (column * boxSize), targetStartY + (row * boxSize) },
                        .base.velocity = { 0.0f, 0.0f },
                        .base.rotation = 0.0f,
                        .base.mass = 2.5f,
                        .base.materialIndex = environmentMaterialIndex,
                        .localVertices = { boxPolygonVertices, 4 },
                        });
                }
                else if (column == 3 && (row & 1) == 0)
                {
                    objects.createCapsule({
                        .base.position = { targetStartX + (column * boxSize), targetStartY + (row * boxSize) + (boxSize * 0.5f) },
                        .base.velocity = { 0.0f, 0.0f },
                        .base.rotation = 90.0f,
                        .base.mass = 2.5f,
                        .base.materialIndex = environmentMaterialIndex,
                        .radius = boxSize * 0.5f,
                        .length = boxSize
                        });
                }
            }
        }
    }
}