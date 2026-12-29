#pragma once
#include "Shared.h"

#include "PS_AGONY2D/Updaters/AccelerationUpdater.h"

namespace Scenes
{
    void load_ConstraintBridges(PS_AGONY2D::SimulationAPIs simulation, Ecstasy::Random::Generator& randomGenerator)
    {
        auto& objects = simulation.objects;
        auto& constraints = simulation.constraints;
        auto& updaters = simulation.updaters;
        auto& materials = simulation.materials;

        // Gravity.
        updaters.create<PS_AGONY2D::AccelerationUpdater>(PS_AGONY2D::UpdaterPhase::Acceleration, 0, PS_AGONY2D::Vec2(0.0, -9.81));

        //

        constexpr float cliffWidth = 25.0f;
        constexpr float cliffHeight = 60.0f;
        constexpr float cliffY = 0.0f;
        constexpr float gapWidth = 150.0f;

        constexpr int plankCount = 100;
        constexpr float plankHeight = 0.5f;
        constexpr float plankMass = 1.5f;

        // Bridges are stacked above one another, one per constraint type.
        constexpr float bridgeSpacing = 25.0f;
        constexpr float springBridgeY = 0.0f;
        constexpr float jointBridgeY = springBridgeY + bridgeSpacing;
        constexpr float ballSpawnY = jointBridgeY + bridgeSpacing;

        // Planks leave small gaps so constraints can rotate freely.
        constexpr float plankStep = gapWidth / static_cast<float>(plankCount);
        constexpr float plankWidth = plankStep * 0.9f;

        constexpr float springStiffness = 2200.0f * 4.0f;
        constexpr float springDamping = 18.0f;
        constexpr float verticalOffset = plankHeight * 0.35f; // Dual anchor separation against torsional flipping.

        constexpr float jointStiffness = 2200.0f * 4.0f;
        constexpr float jointDamping = 18.0f;

        PS_AGONY2D::Material physicsMaterial = {
            .elasticity = 0.2f,
            .staticFriction = 0.7f,
            .dynamicFriction = 0.5f
        };
        PS_AGONY2D::MaterialIndex materialIndex = materials.create(physicsMaterial);

        const float leftCliffX = -(gapWidth * 0.5f + cliffWidth * 0.5f);
        const auto leftCliffIndex = objects.createBox({
            .base.position = { leftCliffX, cliffY },
            .base.mass = 0, // Static anchor.
            .base.materialIndex = materialIndex,
            .size = { cliffWidth, cliffHeight }
            });

        const float rightCliffX = (gapWidth * 0.5f + cliffWidth * 0.5f);
        const auto rightCliffIndex = objects.createBox({
            .base.position = { rightCliffX, cliffY },
            .base.mass = 0, // Static anchor.
            .base.materialIndex = materialIndex,
            .size = { cliffWidth, cliffHeight }
            });

        if (!leftCliffIndex || !rightCliffIndex) return;

        const PS_AGONY2D::Handle leftCliff = objects.getBodyHandle(*leftCliffIndex);
        const PS_AGONY2D::Handle rightCliff = objects.getBodyHandle(*rightCliffIndex);

        const float spanStartX = -gapWidth * 0.5f;

        // Distance between adjacent anchors. Springs use it as rest length, joints ignore it.
        const float cliffToPlankRestLength = std::abs((spanStartX + plankStep * 0.5f - plankWidth * 0.5f) - (-gapWidth * 0.5f));
        const float interPlankRestLength = plankStep - plankWidth;

        // All join lambdas share one signature, so 'buildBridge' stays generic.
        auto joinWithSpring = [&](PS_AGONY2D::Handle bodyA, PS_AGONY2D::Handle bodyB,
            PS_AGONY2D::Vec2 localA, PS_AGONY2D::Vec2 localB, float restLength)
            {
                // Two vertically offset anchors resist torsional flipping.
                constraints.createSpring({
                    .bodyHandleA = bodyA,
                    .bodyHandleB = bodyB,
                    .localAnchorA = { localA.x, localA.y + verticalOffset },
                    .localAnchorB = { localB.x, localB.y + verticalOffset },
                    .restLength = restLength,
                    .stiffness = springStiffness,
                    .damping = springDamping
                    });
                constraints.createSpring({
                    .bodyHandleA = bodyA,
                    .bodyHandleB = bodyB,
                    .localAnchorA = { localA.x, localA.y - verticalOffset },
                    .localAnchorB = { localB.x, localB.y - verticalOffset },
                    .restLength = restLength,
                    .stiffness = springStiffness,
                    .damping = springDamping
                    });
            };

        auto joinWithJoint = [&](PS_AGONY2D::Handle bodyA, PS_AGONY2D::Handle bodyB,
            PS_AGONY2D::Vec2 localA, PS_AGONY2D::Vec2 localB, float /*restLength*/)
            {
                // The distance is implicit in the anchor placement.
                constraints.createRevoluteJoint({
                    .bodyHandleA = bodyA,
                    .bodyHandleB = bodyB,
                    .localAnchorA = localA,
                    .localAnchorB = localB,
                    .stiffness = jointStiffness,
                    .damping = jointDamping
                    });
            };

        // 'joinPlanks' is a template parameter, so each call gets its own inlined instantiation.
        auto buildBridge = [&](float bridgeY, auto&& joinPlanks)
            {
                std::vector<PS_AGONY2D::Handle> planks;
                planks.reserve(plankCount);

                for (int i = 0; i < plankCount; i++)
                {
                    const float plankX = spanStartX + plankStep * (static_cast<float>(i) + 0.5f);

                    const auto plankIndex = objects.createBox({
                        .base.position = { plankX, bridgeY - plankHeight * 0.5f },
                        .base.velocity = { 0.0f, 0.0f },
                        .base.rotation = 0.0f,
                        .base.angularVelocity = 0.0f,
                        .base.mass = plankMass,
                        .base.materialIndex = materialIndex,
                        .size = { plankWidth, plankHeight }
                        });

                    if (plankIndex)
                    {
                        planks.push_back(objects.getBodyHandle(*plankIndex));
                    }
                }

                if (planks.empty()) return;

                const float cliffLocalY = bridgeY - plankHeight * 0.5f - cliffY;

                joinPlanks(leftCliff, planks.front(), PS_AGONY2D::Vec2{ cliffWidth * 0.5f, cliffLocalY }, PS_AGONY2D::Vec2{ -plankWidth * 0.5f, 0.0f }, cliffToPlankRestLength);

                for (size_t i = 0; i + 1 < planks.size(); i++)
                {
                    joinPlanks(planks[i], planks[i + 1], PS_AGONY2D::Vec2{ plankWidth * 0.5f, 0.0f }, PS_AGONY2D::Vec2{ -plankWidth * 0.5f, 0.0f }, interPlankRestLength);
                }

                joinPlanks(planks.back(), rightCliff, PS_AGONY2D::Vec2{ plankWidth * 0.5f, 0.0f }, PS_AGONY2D::Vec2{ -cliffWidth * 0.5f, cliffLocalY }, cliffToPlankRestLength);
            };

        buildBridge(springBridgeY, joinWithSpring);
        buildBridge(jointBridgeY, joinWithJoint);

        // Balls dropped above the bridges.
        for (int i = 0; i < 5; i++)
        {
            const float spawnX = randomGenerator.real<float>(-gapWidth * 0.35f, gapWidth * 0.35f);
            const float spawnY = randomGenerator.real<float>(ballSpawnY + 4.0f, ballSpawnY + 12.0f);
            const float radius = randomGenerator.real<float>(0.6f, 1.2f);
            const float mass = 3.14159f * radius * radius * 2.0f;

            objects.createCircle({
                .base.position = { spawnX, spawnY },
                .base.velocity = { 0.0f, -2.0f },
                .base.rotation = 0.0f,
                .base.angularVelocity = 0.0f,
                .base.mass = mass,
                .base.materialIndex = materialIndex,
                .radius = radius
                });
        }
    }
}