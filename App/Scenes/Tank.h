#pragma once
#include "Shared.h"

#include "Prefabs/Car.h"
#include "Prefabs/Tank.h"

#include "PS_AGONY2D/Updaters/AccelerationUpdater.h"

namespace Scenes
{
    // Flat ground with configurable obstacles, a tank (scale 2) and a car (scale 1) in front of it.
    void load_Tank(PS_AGONY2D::SimulationAPIs simulation)
    {
        auto& updaters = simulation.updaters;
        auto& objects = simulation.objects;
        auto& materials = simulation.materials;

        // Gravity.
        updaters.create<PS_AGONY2D::AccelerationUpdater>(PS_AGONY2D::UpdaterPhase::Acceleration, 0, PS_AGONY2D::Vec2(0.0, -9.81));

        //

        constexpr float groundWidth = 400.0f;
        constexpr float groundThickness = 4.0f;

        constexpr float tankScale = 2.0f;
        constexpr float carScale = 1.0f;
        constexpr float tankX = 0.0f;
        constexpr float carX = 16.0f;       // Tank front reaches about 8.3, car rear wheel edge about 12.9.

        // Obstacle x is the center. Trenches must be sorted by x and must not overlap.
        // The car chassis is 6 long, so it can't bridge any trench wider than 6.
        // The tank flat track contact spans about 8.8 (five road wheels, scale 2) plus the sloped nose.
        struct Trench { float x; float width; float depth; };
        struct Bump { float x; float width; float height; };

        const std::vector<Trench> trenches = {
            { 35.5f, 7.0f, 4.0f },
            { 58.5f, 9.0f, 4.0f },
        };
        const std::vector<Bump> bumps = {
            { 22.0f, 1.4f, 0.5f },
            { 26.0f, 1.4f, 0.5f },
            { 45.0f, 1.4f, 0.5f },
        };

        const PS_AGONY2D::MaterialIndex groundMaterial = materials.create({
            .elasticity = 0.0f, .staticFriction = 1.0f, .dynamicFriction = 0.9f });

        auto addBlock = [&](float startX, float endX, float topY)
            {
                objects.createBox({
                    .base.position = { 0.5f * (startX + endX), topY - groundThickness * 0.5f },
                    .base.mass = 0.0f,
                    .base.materialIndex = groundMaterial,
                    .size = { endX - startX, groundThickness }
                    });
            };

        float cursorX = -groundWidth * 0.5f;
        for (const Trench& trench : trenches)
        {
            const float trenchStartX = trench.x - trench.width * 0.5f;
            const float trenchEndX = trench.x + trench.width * 0.5f;
            addBlock(cursorX, trenchStartX, 0.0f);          // Ground up to the trench.
            addBlock(trenchStartX, trenchEndX, -trench.depth); // Trench floor.
            cursorX = trenchEndX;
        }
        addBlock(cursorX, groundWidth * 0.5f, 0.0f);

        for (const Bump& bump : bumps)
            addBlock(bump.x - bump.width * 0.5f, bump.x + bump.width * 0.5f, bump.height);

        auto carMaterial = materials.create(Prefabs::CAR_MATERIAL);
        auto carWheelMaterial = materials.create(Prefabs::CAR_WHEEL_MATERIAL);

        auto tankLinkMaterial = materials.create(Prefabs::TANK_LINK_MATERIAL);
        auto tankHullMaterial = materials.create(Prefabs::TANK_LINK_MATERIAL);
        auto tankWheelMaterial = materials.create(Prefabs::TANK_WHEEL_MATERIAL);

        Prefabs::load_Tank(simulation, tankX, Prefabs::TANK_REST_HEIGHT * tankScale, 0.0f,
            tankLinkMaterial, tankWheelMaterial, tankHullMaterial,
            tankScale
        );
        Prefabs::load_Car(simulation, carX, Prefabs::CAR_REST_HEIGHT * carScale, 0.0f, carMaterial, carWheelMaterial, carScale);
    }
}