#pragma once
#include "PS_AGONY3D/Simulation.h"

#include "Ecstasy/Random.h"

#include <cmath>
#include <numbers>

namespace Scenes
{
    struct SceneOrientation
    {
        float offsetX = 0;
        float offsetY = 0;
        float offsetZ = 0;
    };

    inline void addSphere(
        PS_AGONY3D::ObjectAPI& objects,
        PS_AGONY3D::MaterialIndex materialIndex,
        const PS_AGONY3D::Vec3& position,
        float radius,
        float mass,
        const PS_AGONY3D::Vec3& velocity = PS_AGONY3D::Vec3(0))
    {
        objects.createSphere({
            .base = { .position = position, .velocity = velocity, .mass = mass, .materialIndex = materialIndex },
            .radius = radius
            });
    }

    inline void addBox(
        PS_AGONY3D::ObjectAPI& objects,
        PS_AGONY3D::MaterialIndex materialIndex,
        const PS_AGONY3D::Vec3& position,
        const PS_AGONY3D::Vec3& size,
        float mass,
        const PS_AGONY3D::Vec3& velocity = PS_AGONY3D::Vec3(0))
    {
        objects.createBox({
            .base = {.position = position, .velocity = velocity, .mass = mass, .materialIndex = materialIndex },
            .size = size
            });
    }

    inline float sphereMass(float radius)
    {
        return 4.0f / 3.0f * std::numbers::pi_v<float> * radius * radius * radius;
    }

    inline PS_AGONY3D::Vec3 randomVector(Ecstasy::Random::Generator& randomGenerator, float extent)
    {
        const float x = randomGenerator.real<float>(-extent, extent);
        const float y = randomGenerator.real<float>(-extent, extent);
        const float z = randomGenerator.real<float>(-extent, extent);
        return PS_AGONY3D::Vec3(x, y, z);
    }

    // Position of a cell in a cube grid centered at the origin.
    inline PS_AGONY3D::Vec3 cubeCellPosition(size_t index, int cellsPerSide, float spacing)
    {
        const size_t side = static_cast<size_t>(cellsPerSide);
        const PS_AGONY3D::Vec3 cell(index % side, index / side % side, index / (side * side));
        return (cell - PS_AGONY3D::Vec3(PS_AGONY3D::Real(0.5) * (cellsPerSide - 1))) * PS_AGONY3D::Real(spacing);
    }
}
