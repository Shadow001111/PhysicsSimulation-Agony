#pragma once
#include "Shared.h"

#include <algorithm>
#include <optional>
#include <vector>

namespace Scenes
{
    struct ConstraintHellConfig
    {
        int sideCount = 34;
        float spacing = 1.0f;
        float bodyRadius = 0.3f;
        float longRangeFraction = 0.1f; // Extra random springs as a fraction of the body count.
        float velocityJitter = 30.0f;
        float stiffness = 500.0f;
        float damping = 2.0f;
    };

    void load_ConstraintHell(
        PS_AGONY3D::SimulationAPIs simulation,
        Ecstasy::Random::Generator& randomGenerator,
        const ConstraintHellConfig& config = {})
    {
        if (config.sideCount <= 0)
        {
            return;
        }

        const PS_AGONY3D::MaterialIndex materialIndex = simulation.materials.create({
            .elasticity = 0.1f, .staticFriction = 0.2f, .dynamicFriction = 0.2f });

        const size_t sideCount = static_cast<size_t>(config.sideCount);
        const size_t layerSize = sideCount * sideCount;
        const size_t bodyCount = layerSize * sideCount;

        std::vector<PS_AGONY3D::Vec3> positions(bodyCount);
        std::vector<std::optional<PS_AGONY3D::Handle>> handles(bodyCount);

        for (size_t index = 0; index < bodyCount; index++)
        {
            positions[index] = cubeCellPosition(index, config.sideCount, config.spacing);
            handles[index] = simulation.objects.createSphereH({
                .base = {
                    .position = positions[index],
                    .velocity = randomVector(randomGenerator, config.velocityJitter),
                    .mass = 1.0f,
                    .materialIndex = materialIndex },
                .radius = config.bodyRadius
                });
        }

        auto connectSpring = [&](size_t first, size_t second)
            {
                if (!handles[first] || !handles[second])
                {
                    return;
                }

                simulation.constraints.createSpring({
                    .bodyHandleA = *handles[first],
                    .bodyHandleB = *handles[second],
                    .localAnchorA = PS_AGONY3D::Vec3(0),
                    .localAnchorB = PS_AGONY3D::Vec3(0),
                    .restLength = glm::distance(positions[first], positions[second]),
                    .stiffness = config.stiffness,
                    .damping = config.damping
                    });
            };

        for (size_t index = 0; index < bodyCount; index++)
        {
            const bool hasNextX = index % sideCount + 1 < sideCount;
            const bool hasNextY = index / sideCount % sideCount + 1 < sideCount;
            const bool hasNextZ = index / layerSize + 1 < sideCount;

            if (hasNextX)
            {
                connectSpring(index, index + 1);
            }
            if (hasNextY)
            {
                connectSpring(index, index + sideCount);
            }
            if (hasNextZ)
            {
                connectSpring(index, index + layerSize);
            }
            if (hasNextX && hasNextY && hasNextZ)
            {
                connectSpring(index, index + layerSize + sideCount + 1);
            }
        }

        const size_t longRangeCount = static_cast<size_t>(config.longRangeFraction * static_cast<float>(bodyCount));

        auto randomBody = [&]() -> size_t
            {
                const size_t index = static_cast<size_t>(randomGenerator.real<float>(0.0f, 1.0f) * static_cast<float>(bodyCount));
                return std::min(index, bodyCount - 1);
            };

        for (size_t spring = 0; spring < longRangeCount; spring++)
        {
            const size_t first = randomBody();
            const size_t second = randomBody();
            if (first != second)
            {
                connectSpring(first, second);
            }
        }
    }
}
