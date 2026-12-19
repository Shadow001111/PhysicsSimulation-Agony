#pragma once
#include "Shared.h"

namespace Scenes
{
    struct ConstraintHellConfig
    {
        int columns = 200;
        int rows = 200;
        float spacing = 1.0f;
        float bodyRadius = 0.3f;
        int jointInterval = 4;          // Every Nth body is joined to its lower neighbour instead of sprung.
        float longRangeFraction = 0.1f; // Extra random springs as a fraction of the body count.
        float velocityJitter = 30.0f;
        float stiffness = 500.0f;
        float damping = 2.0f;
    };

    void load_ConstraintHell(
        PS_AGONY2D::Simulation& simulation,
        Ecstasy::Random::Generator& randomGenerator,
        const ConstraintHellConfig& config = {})
    {
        simulation.getSimulationSettings().integratorSettings.gravity = { 0.0f, 0.0f };

        if (config.columns <= 0 || config.rows <= 0) return;

        auto& objects = simulation.objects();
        auto& constraints = simulation.constraints();

        const PS_AGONY2D::MaterialIndex material = simulation.createMaterial({
            .elasticity = 0.1f, .staticFriction = 0.2f, .dynamicFriction = 0.2f });

        const int columns = config.columns;
        const int rows = config.rows;
        const size_t bodyCount = static_cast<size_t>(columns) * rows;
        const float halfSpacing = 0.5f * config.spacing;

        std::vector<PS_AGONY2D::Vec2> positions(bodyCount);
        std::vector<std::optional<PS_AGONY2D::Handle>> handles(bodyCount);

        const float originX = -0.5f * static_cast<float>(columns - 1) * config.spacing;
        const float originY = -0.5f * static_cast<float>(rows - 1) * config.spacing;

        for (int y = 0; y < rows; ++y)
        {
            for (int x = 0; x < columns; ++x)
            {
                const size_t index = static_cast<size_t>(y) * columns + x;
                positions[index] = { originX + static_cast<float>(x) * config.spacing,
                                     originY + static_cast<float>(y) * config.spacing };

                const auto bodyIndex = objects.createCircle({
                    .base.position = positions[index],
                    .base.velocity = {
                        randomGenerator.real<float>(-config.velocityJitter, config.velocityJitter),
                        randomGenerator.real<float>(-config.velocityJitter, config.velocityJitter) },
                    .base.rotation = 0.0f,
                    .base.angularVelocity = 0.0f,
                    .base.mass = 1.0f,
                    .base.materialIndex = material,
                    .radius = config.bodyRadius
                    });

                if (bodyIndex)
                    handles[index] = objects.getBodyHandle(*bodyIndex);
            }
        }

        auto connectSpring = [&](size_t a, size_t b)
            {
                if (!handles[a] || !handles[b]) return;

                const float dx = positions[b].x - positions[a].x;
                const float dy = positions[b].y - positions[a].y;

                constraints.createSpring({
                    .bodyHandleA = *handles[a],
                    .bodyHandleB = *handles[b],
                    .localAnchorA = { 0.0f, 0.0f },
                    .localAnchorB = { 0.0f, 0.0f },
                    .restLength = std::sqrt(dx * dx + dy * dy),
                    .stiffness = config.stiffness,
                    .damping = config.damping
                    });
            };

        // Anchors meet halfway between the two bodies.
        auto connectJoint = [&](size_t a, size_t b)
            {
                if (!handles[a] || !handles[b]) return;

                const float dx = positions[b].x - positions[a].x;
                const float dy = positions[b].y - positions[a].y;
                const float inverseLength = 1.0f / std::sqrt(dx * dx + dy * dy);
                const float anchorX = dx * inverseLength * halfSpacing;
                const float anchorY = dy * inverseLength * halfSpacing;

                constraints.createRevoluteJoint({
                    .bodyHandleA = *handles[a],
                    .bodyHandleB = *handles[b],
                    .localAnchorA = { anchorX, anchorY },
                    .localAnchorB = { -anchorX, -anchorY },
                    .stiffness = config.stiffness,
                    .damping = config.damping
                    });
            };

        // Each body links forward to right, down, down-right and down-left, which covers all eight neighbours.
        for (int y = 0; y < rows; ++y)
        {
            for (int x = 0; x < columns; ++x)
            {
                const size_t index = static_cast<size_t>(y) * columns + x;
                const bool hasRight = x + 1 < columns;
                const bool hasDown = y + 1 < rows;

                if (hasRight)
                    connectSpring(index, index + 1);

                if (hasDown)
                {
                    const bool useJoint = config.jointInterval > 0 && index % config.jointInterval == 0;
                    if (useJoint)
                        connectJoint(index, index + columns);
                    else
                        connectSpring(index, index + columns);
                }

                if (hasDown && hasRight)
                    connectSpring(index, index + columns + 1);

                if (hasDown && x > 0)
                    connectSpring(index, index + columns - 1);
            }
        }

        const size_t longRangeCount = static_cast<size_t>(config.longRangeFraction * static_cast<float>(bodyCount));
        const size_t lastIndex = bodyCount - 1;

        auto randomBody = [&]() -> size_t
            {
                const size_t index = static_cast<size_t>(randomGenerator.real<float>(0.0f, 1.0f) * static_cast<float>(bodyCount));
                return std::min(index, lastIndex);
            };

        for (size_t i = 0; i < longRangeCount; ++i)
        {
            const size_t a = randomBody();
            const size_t b = randomBody();
            if (a != b)
                connectSpring(a, b);
        }
    }
}