#pragma once
#include "PS_AGONY2D/Simulation.h"

#include "Ecstasy/Random.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace Scenes
{
    struct SceneOrientation
    {
        float offsetX = 0;
        float offsetY = 0;
    };


    // Twice the signed area of the triangle (origin, pointA, pointB).
    inline PS_AGONY2D::Real cross(
        const PS_AGONY2D::Vec2& origin,
        const PS_AGONY2D::Vec2& pointA,
        const PS_AGONY2D::Vec2& pointB)
    {
        return (pointA.x - origin.x) * (pointB.y - origin.y) - (pointA.y - origin.y) * (pointB.x - origin.x);
    }

    inline std::vector<PS_AGONY2D::Vec2> makeConvexPolygon(Ecstasy::Random::Generator& randomGenerator, size_t targetVertices, float radius)
    {
        const size_t sampleCount = std::max<size_t>(targetVertices * 4, 12);

        std::vector<PS_AGONY2D::Vec2> points;
        points.reserve(sampleCount);

        for (size_t i = 0; i < sampleCount; i++) {
            const float angle = randomGenerator.real<float>(0.0f, 6.28318530718f);
            const float distance = randomGenerator.real<float>(0.25f * radius, radius);
            points.push_back({ distance * std::cos(angle), distance * std::sin(angle) });
        }

        std::sort(points.begin(), points.end(), [](const auto& p1, const auto& p2)
            {
                return (p1.x < p2.x) || (p1.x == p2.x && p1.y < p2.y);
            });

        // Monotone chain: lower hull first, then upper hull.
        std::vector<PS_AGONY2D::Vec2> hull;
        hull.reserve(points.size() * 2);

        for (const auto& point : points)
        {
            while (hull.size() >= 2 &&
                cross(hull[hull.size() - 2], hull[hull.size() - 1], point) <= 0.0f)
            {
                hull.pop_back();
            }
            hull.push_back(point);
        }

        const size_t lowerSize = hull.size();

        for (auto it = points.rbegin() + 1; it != points.rend(); it++)
        {
            while (hull.size() > lowerSize &&
                cross(hull[hull.size() - 2], hull[hull.size() - 1], *it) <= 0.0f)
            {
                hull.pop_back();
            }
            hull.push_back(*it);
        }

        if (!hull.empty())
            hull.pop_back();

        return hull;
    }
}