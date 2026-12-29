#pragma once
#include "Shared.h"

#include "Prefabs/Tank.h"

#include "PS_AGONY3D/Updaters/AccelerationUpdater.h"

namespace Scenes
{
    // Broad square ground with trenches and bumps across its whole depth, and a tank in the middle.
    void load_Tank(PS_AGONY3D::SimulationAPIs simulation)
    {
        auto& updaters = simulation.updaters;
        auto& objects = simulation.objects;
        auto& materials = simulation.materials;

        // Gravity.
        updaters.create<PS_AGONY3D::AccelerationUpdater>(PS_AGONY3D::UpdaterPhase::Acceleration, 0, PS_AGONY3D::Vec3(0.0f, -9.81f, 0.0f));

        constexpr float groundSize = 200.0f;
        constexpr float groundThickness = 4.0f;
        constexpr float tankScale = 2.0f;

        // Obstacle x is the center. Trenches must be sorted by x and must not overlap.
        struct Trench { float x; float width; float depth; };
        struct Bump { float x; float width; float height; };

        const Trench trenches[] = {
            { 35.5f, 7.0f, 4.0f },
            { 58.5f, 9.0f, 4.0f },
        };
        const Bump bumps[] = {
            { 22.0f, 1.4f, 0.5f },
            { 26.0f, 1.4f, 0.5f },
            { 45.0f, 1.4f, 0.5f },
        };

        const PS_AGONY3D::MaterialIndex groundMaterial = materials.create({
            .elasticity = 0.0f, .staticFriction = 1.0f, .dynamicFriction = 0.9f });

        auto addBlock = [&](float startX, float endX, float topY)
            {
                objects.createBox({
                    .base.position = { 0.5f * (startX + endX), topY - groundThickness * 0.5f, 0.0f },
                    .base.mass = 0.0f,
                    .base.materialIndex = groundMaterial,
                    .size = { endX - startX, groundThickness, groundSize }
                    });
            };

        float cursorX = -groundSize * 0.5f;
        for (const Trench& trench : trenches)
        {
            const float trenchStartX = trench.x - trench.width * 0.5f;
            const float trenchEndX = trench.x + trench.width * 0.5f;
            addBlock(cursorX, trenchStartX, 0.0f);
            addBlock(trenchStartX, trenchEndX, -trench.depth);
            cursorX = trenchEndX;
        }
        addBlock(cursorX, groundSize * 0.5f, 0.0f);

        for (const Bump& bump : bumps)
            addBlock(bump.x - bump.width * 0.5f, bump.x + bump.width * 0.5f, bump.height);

        const auto linkMaterial = materials.create(Prefabs::TANK_LINK_MATERIAL);
        const auto wheelMaterial = materials.create(Prefabs::TANK_WHEEL_MATERIAL);
        const auto hullMaterial = materials.create(Prefabs::TANK_HULL_MATERIAL);

        Prefabs::load_Tank(simulation, { 0.0f, Prefabs::TANK_REST_HEIGHT * tankScale, 0.0f },
            linkMaterial, wheelMaterial, hullMaterial, tankScale);
    }
}
