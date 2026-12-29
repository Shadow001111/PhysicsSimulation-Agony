#pragma once
#include "PS_AGONY3D/Simulation.h"

#include "Ecstasy/Random.h"

#include <cmath>
#include <vector>

namespace Scenes
{
    struct SceneOrientation
    {
        float offsetX = 0;
        float offsetY = 0;
        float offsetZ = 0;
    };


    constexpr float TWO_PI = 6.28318530718f;

    // Uniformly distributed over all orientations.
    inline PS_AGONY3D::Quat makeRandomRotation(Ecstasy::Random::Generator& randomGenerator)
    {
        const float blend = randomGenerator.real<float>(0.0f, 1.0f);
        const float firstAngle = randomGenerator.real<float>(0.0f, TWO_PI);
        const float secondAngle = randomGenerator.real<float>(0.0f, TWO_PI);

        const float firstScale = std::sqrt(1.0f - blend);
        const float secondScale = std::sqrt(blend);

        return PS_AGONY3D::Quat(
            secondScale * std::cos(secondAngle),
            firstScale * std::sin(firstAngle),
            firstScale * std::cos(firstAngle),
            secondScale * std::sin(secondAngle)
        );
    }

    // Point cloud around the origin. The polyhedron creation builds its convex hull.
    inline void makeConvexPolyhedronPoints(
        Ecstasy::Random::Generator& randomGenerator,
        std::vector<PS_AGONY3D::Vec3>& points,
        size_t pointCount,
        float radius)
    {
        points.clear();

        for (size_t i = 0; i < pointCount; i++)
        {
            const float height = randomGenerator.real<float>(-1.0f, 1.0f);
            const float angle = randomGenerator.real<float>(0.0f, TWO_PI);
            const float distance = randomGenerator.real<float>(0.6f * radius, radius);
            const float planarDistance = distance * std::sqrt(1.0f - height * height);

            points.push_back({ planarDistance * std::cos(angle), distance * height, planarDistance * std::sin(angle) });
        }
    }
}
