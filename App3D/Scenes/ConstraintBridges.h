#pragma once
#include "Shared.h"

#include "PS_AGONY3D/Updaters/AccelerationUpdater.h"

namespace Scenes
{
    void load_ConstraintBridges(PS_AGONY3D::SimulationAPIs simulation, Ecstasy::Random::Generator& randomGenerator)
    {
        auto& objects = simulation.objects;
        auto& constraints = simulation.constraints;
        auto& updaters = simulation.updaters;
        auto& materials = simulation.materials;

        // Gravity.
        updaters.create<PS_AGONY3D::AccelerationUpdater>(PS_AGONY3D::UpdaterPhase::Acceleration, 0, PS_AGONY3D::Vec3(0.0f, -9.81f, 0.0f));

        constexpr float cliffWidth = 25.0f;
        constexpr float cliffHeight = 60.0f;
        constexpr float gapWidth = 150.0f;

        constexpr int plankCount = 100;
        constexpr float plankHeight = 0.5f;
        constexpr float plankDepth = 6.0f;
        constexpr float plankMass = 1.5f;

        // Bridges run side by side, one per constraint type.
        constexpr float bridgeSpacing = 12.0f;
        constexpr float bridgeY = 0.0f;
        constexpr float cliffDepth = 3.0f * bridgeSpacing;

        // Planks leave small gaps so constraints can rotate freely.
        constexpr float plankStep = gapWidth / static_cast<float>(plankCount);
        constexpr float plankWidth = plankStep * 0.9f;

        constexpr float constraintStiffness = 8800.0f;
        constexpr float constraintDamping = 72.0f;

        // Anchor separation against twisting.
        constexpr float verticalOffset = plankHeight * 0.35f;
        constexpr float depthOffset = plankDepth * 0.45f;

        PS_AGONY3D::Material physicsMaterial = {
            .elasticity = 0.2f,
            .staticFriction = 0.7f,
            .dynamicFriction = 0.5f
        };
        PS_AGONY3D::MaterialIndex materialIndex = materials.create(physicsMaterial);

        constexpr float cliffCenterX = (gapWidth + cliffWidth) * 0.5f;

        const auto leftCliff = objects.createBoxH({
            .base.position = { -cliffCenterX, 0.0f, 0.0f },
            .base.mass = 0, // Static anchor.
            .base.materialIndex = materialIndex,
            .size = { cliffWidth, cliffHeight, cliffDepth }
            });

        const auto rightCliff = objects.createBoxH({
            .base.position = { cliffCenterX, 0.0f, 0.0f },
            .base.mass = 0,
            .base.materialIndex = materialIndex,
            .size = { cliffWidth, cliffHeight, cliffDepth }
            });

        if (!leftCliff || !rightCliff) return;

        constexpr float spanStartX = -gapWidth * 0.5f;

        // Distance between adjacent anchors. Springs use it as rest length, joints ignore it.
        constexpr float cliffToPlankRestLength = (plankStep - plankWidth) * 0.5f;
        constexpr float interPlankRestLength = plankStep - plankWidth;

        auto joinWithSpring = [&](PS_AGONY3D::Handle bodyA, PS_AGONY3D::Handle bodyB,
            const PS_AGONY3D::Vec3& localA, const PS_AGONY3D::Vec3& localB, float restLength)
            {
                for (const float heightSide : { -verticalOffset, verticalOffset })
                {
                    for (const float depthSide : { -depthOffset, depthOffset })
                    {
                        const PS_AGONY3D::Vec3 offset{ 0.0f, heightSide, depthSide };

                        constraints.createSpring({
                            .bodyHandleA = bodyA,
                            .bodyHandleB = bodyB,
                            .localAnchorA = localA + offset,
                            .localAnchorB = localB + offset,
                            .restLength = restLength,
                            .stiffness = constraintStiffness,
                            .damping = constraintDamping
                            });
                    }
                }
            };

        auto joinWithRevoluteJoint = [&](PS_AGONY3D::Handle bodyA, PS_AGONY3D::Handle bodyB,
            const PS_AGONY3D::Vec3& localA, const PS_AGONY3D::Vec3& localB, float /*restLength*/)
            {
                constraints.createRevoluteJoint({
                    .bodyHandleA = bodyA,
                    .bodyHandleB = bodyB,
                    .localAnchorA = localA,
                    .localAnchorB = localB,
                    .localAxisA = { 0.0f, 0.0f, 1.0f },
                    .stiffness = constraintStiffness,
                    .damping = constraintDamping
                    });
            };

        auto joinWithSphericalJoint = [&](PS_AGONY3D::Handle bodyA, PS_AGONY3D::Handle bodyB,
            const PS_AGONY3D::Vec3& localA, const PS_AGONY3D::Vec3& localB, float /*restLength*/)
            {
                for (const float depthSide : { -depthOffset, depthOffset })
                {
                    const PS_AGONY3D::Vec3 offset{ 0.0f, 0.0f, depthSide };

                    constraints.createSphericalJoint({
                        .bodyHandleA = bodyA,
                        .bodyHandleB = bodyB,
                        .localAnchorA = localA + offset,
                        .localAnchorB = localB + offset,
                        .stiffness = constraintStiffness,
                        .damping = constraintDamping
                        });
                }
            };

        auto buildBridge = [&](float bridgeZ, auto&& joinPlanks)
            {
                std::vector<PS_AGONY3D::Handle> planks;
                planks.reserve(plankCount);

                for (int i = 0; i < plankCount; i++)
                {
                    const float plankX = spanStartX + plankStep * (static_cast<float>(i) + 0.5f);

                    const auto plank = objects.createBoxH({
                        .base.position = { plankX, bridgeY - plankHeight * 0.5f, bridgeZ },
                        .base.mass = plankMass,
                        .base.materialIndex = materialIndex,
                        .size = { plankWidth, plankHeight, plankDepth }
                        });

                    if (plank)
                        planks.push_back(*plank);
                }

                if (planks.empty()) return;

                const PS_AGONY3D::Vec3 plankLeft{ -plankWidth * 0.5f, 0.0f, 0.0f };
                const PS_AGONY3D::Vec3 plankRight{ plankWidth * 0.5f, 0.0f, 0.0f };

                constexpr float cliffLocalY = bridgeY - plankHeight * 0.5f;
                const PS_AGONY3D::Vec3 leftCliffAnchor{ cliffWidth * 0.5f, cliffLocalY, bridgeZ };
                const PS_AGONY3D::Vec3 rightCliffAnchor{ -cliffWidth * 0.5f, cliffLocalY, bridgeZ };

                joinPlanks(*leftCliff, planks.front(), leftCliffAnchor, plankLeft, cliffToPlankRestLength);

                for (size_t i = 0; i + 1 < planks.size(); i++)
                {
                    joinPlanks(planks[i], planks[i + 1], plankRight, plankLeft, interPlankRestLength);
                }

                joinPlanks(planks.back(), *rightCliff, plankRight, rightCliffAnchor, cliffToPlankRestLength);
            };

        buildBridge(-bridgeSpacing, joinWithSpring);
        buildBridge(0.0f, joinWithRevoluteJoint);
        buildBridge(bridgeSpacing, joinWithSphericalJoint);

        // Every bridge gets the same load, so they can be compared.
        constexpr int loadCount = 8;
        std::vector<PS_AGONY3D::Vec3> localVertices;

        for (int i = 0; i < loadCount; i++)
        {
            const float spawnX = randomGenerator.real<float>(-gapWidth * 0.35f, gapWidth * 0.35f);
            const float spawnY = randomGenerator.real<float>(bridgeY + 4.0f, bridgeY + 12.0f);
            const float radius = randomGenerator.real<float>(0.6f, 1.2f);
            const float mass = 3.14159f * radius * radius * 2.0f;
            const PS_AGONY3D::Quat rotation = makeRandomRotation(randomGenerator);

            makeConvexPolyhedronPoints(randomGenerator, localVertices, 12, radius);

            for (const float bridgeZ : { -bridgeSpacing, 0.0f, bridgeSpacing })
            {
                const PS_AGONY3D::CreateParams::Body body{
                    .position = { spawnX, spawnY, bridgeZ },
                    .velocity = { 0.0f, -2.0f, 0.0f },
                    .rotation = rotation,
                    .mass = mass,
                    .materialIndex = materialIndex
                };

                switch (i % 4)
                {
                case 0:
                    objects.createSphere({ .base = body, .radius = radius });
                    break;
                case 1:
                    objects.createBox({ .base = body, .size = PS_AGONY3D::Vec3(radius * 1.6f) });
                    break;
                case 2:
                    objects.createCapsule({ .base = body, .length = radius, .radius = radius * 0.6f });
                    break;
                default:
                    objects.createPolyhedron({ .base = body, .localVertices = localVertices });
                    break;
                }
            }
        }
    }
}