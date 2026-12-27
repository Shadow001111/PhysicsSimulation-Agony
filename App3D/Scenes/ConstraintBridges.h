#pragma once
#include "Shared.h"

#include "PS_AGONY3D/Updaters/AccelerationUpdater.h"

#include <array>
#include <vector>

namespace Scenes
{
    void load_ConstraintBridges(PS_AGONY3D::SimulationAPIs simulation, Ecstasy::Random::Generator& randomGenerator)
    {
        auto& objects = simulation.objects;

        simulation.updaters.create<PS_AGONY3D::AccelerationUpdater>(PS_AGONY3D::UpdaterPhase::Acceleration, 0, PS_AGONY3D::Vec3(0.0, -9.81, 0.0));

        const PS_AGONY3D::MaterialIndex materialIndex = simulation.materials.create({
            .elasticity = 0.2f,
            .staticFriction = 0.7f,
            .dynamicFriction = 0.5f
            });

        constexpr int rowCount = 2;
        constexpr int linkCount = 50;
        constexpr float spacing = 1.0f;
        constexpr float linkRadius = 0.45f;
        constexpr float linkMass = 1.5f;
        constexpr float anchorRadius = 4.0f;
        constexpr float bridgeSpacing = 25.0f;
        constexpr float gapHalfWidth = spacing * (linkCount + 1) * 0.5f;

        auto connect = [&](PS_AGONY3D::Handle bodyA, const PS_AGONY3D::Vec3& anchorA, PS_AGONY3D::Handle bodyB, float restLength)
            {
                simulation.constraints.createSpring({
                    .bodyHandleA = bodyA,
                    .bodyHandleB = bodyB,
                    .localAnchorA = anchorA,
                    .localAnchorB = PS_AGONY3D::Vec3(0),
                    .restLength = restLength,
                    .stiffness = 2200.0f,
                    .damping = 18.0f
                    });
            };

        for (int bridge = 0; bridge < 2; bridge++)
        {
            const float height = bridge * bridgeSpacing;
            std::array<std::vector<PS_AGONY3D::Handle>, rowCount> rows;

            for (int row = 0; row < rowCount; row++)
            {
                for (int link = 0; link < linkCount; link++)
                {
                    const PS_AGONY3D::Vec3 position(-gapHalfWidth + spacing * (link + 1), height, row * spacing);
                    const auto handle = objects.createSphereH({
                        .base = { .position = position, .mass = linkMass, .materialIndex = materialIndex },
                        .radius = linkRadius
                        });
                    if (!handle)
                    {
                        return;
                    }
                    rows[row].push_back(*handle);
                }

                for (const float side : { -1.0f, 1.0f })
                {
                    const PS_AGONY3D::Vec3 center(side * (gapHalfWidth + anchorRadius), height - anchorRadius, row * spacing);
                    const auto anchor = objects.createSphereH({
                        .base = { .position = center, .materialIndex = materialIndex },
                        .radius = anchorRadius
                        });
                    if (anchor)
                    {
                        const PS_AGONY3D::Vec3 localAnchor(-side * anchorRadius, anchorRadius, 0.0f);
                        connect(*anchor, localAnchor, side < 0 ? rows[row].front() : rows[row].back(), 0.0f);
                    }
                }

                for (int link = 0; link + 1 < linkCount; link++)
                {
                    connect(rows[row][link], PS_AGONY3D::Vec3(0), rows[row][link + 1], spacing);
                }
            }

            // Cross links against twisting.
            for (int link = 0; link < linkCount; link++)
            {
                connect(rows[0][link], PS_AGONY3D::Vec3(0), rows[1][link], spacing);
            }
        }

        for (int ball = 0; ball < 5; ball++)
        {
            const float x = randomGenerator.real<float>(-gapHalfWidth * 0.7f, gapHalfWidth * 0.7f);
            const float y = randomGenerator.real<float>(bridgeSpacing + 8.0f, bridgeSpacing + 16.0f);
            const float radius = randomGenerator.real<float>(0.8f, 1.2f);

            addSphere(objects, materialIndex, PS_AGONY3D::Vec3(x, y, spacing * 0.5f), radius, sphereMass(radius));
        }
    }
}
