#pragma once
#include "Shared.h"

#include "PS_AGONY2D/Updaters/AccelerationUpdater.h"

namespace Scenes
{
    void load_CCDPerfTest(
        PS_AGONY2D::SimulationAPIs simulation,
        Ecstasy::Random::Generator& randomGenerator,
        const int totalBodies
    )
    {
        auto& updaters = simulation.updaters;
        auto& objects = simulation.objects;
        auto& materials = simulation.materials;

        // Gravity.
        updaters.create<PS_AGONY2D::AccelerationUpdater>(PS_AGONY2D::UpdaterPhase::Acceleration, 0, PS_AGONY2D::Vec2(0.0, -9.81));

        //

        PS_AGONY2D::Material ccdMaterial = {
            .elasticity = 0.98f,
            .staticFriction = 0.0f,
            .dynamicFriction = 0.0f
        };
        const PS_AGONY2D::MaterialIndex materialIndex = materials.create(ccdMaterial);

        constexpr float pi = 3.14159265f;
        constexpr float degToRad = pi / 180.0f;
        constexpr float bodySize = 0.6f;
        constexpr float slot = bodySize * 2.0f;
        constexpr float thinThickness = 0.05f;
        constexpr int outerLayerCount = 3;
        constexpr float speed = 150.0f;

        // Local RNG (xorshift32)
        uint32_t rngState = 0x9E3779B9u;
        auto rand01 = [&rngState]() {
            rngState ^= rngState << 13;
            rngState ^= rngState >> 17;
            rngState ^= rngState << 5;
            return (rngState >> 8) * (1.0f / 16777216.0f);
            };
        auto randRange = [&](float lo, float hi) { return lo + (hi - lo) * rand01(); };

        // Room layout: ~50% free space
        const int n = static_cast<int>(std::ceil(std::sqrt(static_cast<float>(totalBodies))));
        const int gridDim = static_cast<int>(std::ceil(n * 1.5f));
        const float side = gridDim * slot;
        const float half = side * 0.5f;
        const int obstacleCount = std::max(1, n / 2);

        // Wall rings: inner face of the ring sits `offset` away from the room boundary
        auto createRing = [&](float offset, float thickness) {
            const float c = half + offset + thickness * 0.5f;
            const float fullW = side + 2.0f * (offset + thickness);
            const float innerH = side + 2.0f * offset;

            objects.createBox({ .base.position = { 0.0f, -c }, .base.mass = 0, .base.materialIndex = materialIndex, .size = { fullW, thickness } });
            objects.createBox({ .base.position = { 0.0f,  c }, .base.mass = 0, .base.materialIndex = materialIndex, .size = { fullW, thickness } });
            objects.createBox({ .base.position = { -c, 0.0f }, .base.mass = 0, .base.materialIndex = materialIndex, .size = { thickness, innerH } });
            objects.createBox({ .base.position = {  c, 0.0f }, .base.mass = 0, .base.materialIndex = materialIndex, .size = { thickness, innerH } });
            };

        createRing(0.0f, thinThickness);
        for (int l = 1; l <= outerLayerCount; l++)
            createRing(l * bodySize, thinThickness);
        createRing((outerLayerCount + 1) * bodySize, side * 2.0f);

        // Shuffled cells
        std::vector<int> cells(gridDim * gridDim);
        std::iota(cells.begin(), cells.end(), 0);
        for (int i = static_cast<int>(cells.size()) - 1; i > 0; i--)
            std::swap(cells[i], cells[static_cast<int>(rand01() * (i + 1)) % (i + 1)]);

        auto cellCenter = [&](int cell) {
            const int cx = cell % gridDim;
            const int cy = cell / gridDim;
            return PS_AGONY2D::Vec2{ -half + (cx + 0.5f) * slot, -half + (cy + 0.5f) * slot };
            };

        // Obstacles (static, rotated, may overlap each other, always leave room for bodies)
        std::vector<char> cellTaken(cells.size(), 0);
        int freeCellCount = static_cast<int>(cells.size());
        int placedObstacles = 0;
        const int maxAttempts = obstacleCount * 8;

        for (int attempt = 0; attempt < maxAttempts && placedObstacles < obstacleCount; attempt++)
        {
            const int blockCells = std::min(3 + static_cast<int>(rand01() * 3.0f), gridDim);
            const int anchorX = static_cast<int>(rand01() * (gridDim - blockCells + 1));
            const int anchorY = static_cast<int>(rand01() * (gridDim - blockCells + 1));

            int newlyTaken = 0;
            for (int y = anchorY; y < anchorY + blockCells; y++)
            {
                for (int x = anchorX; x < anchorX + blockCells; x++)
                {
                    newlyTaken += cellTaken[y * gridDim + x] == 0;
                }
            }

            if (freeCellCount - newlyTaken < totalBodies)
            {
                continue;
            }

            for (int y = anchorY; y < anchorY + blockCells; y++)
            {
                for (int x = anchorX; x < anchorX + blockCells; x++)
                {
                    cellTaken[y * gridDim + x] = 1;
                }
            }
            freeCellCount -= newlyTaken;

            const float extent = blockCells * slot;
            const PS_AGONY2D::Vec2 center = {
                -half + (anchorX + blockCells * 0.5f) * slot,
                -half + (anchorY + blockCells * 0.5f) * slot
            };
            const float rotation = (std::floor(rand01() * 4.0f) * 90.0f + randRange(15.0f, 75.0f)) * degToRad;
            const int type = placedObstacles % 4;

            if (type == 0)
            {
                objects.createBox({
                    .base.position = center,
                    .base.rotation = rotation,
                    .base.mass = 0,
                    .base.materialIndex = materialIndex,
                    .size = { randRange(0.58f, 0.83f) * extent, randRange(0.12f, 0.2f) * extent }
                    });
            }
            else if (type == 1)
            {
                objects.createCapsule({
                    .base.position = center,
                    .base.rotation = rotation,
                    .base.mass = 0,
                    .base.materialIndex = materialIndex,
                    .length = randRange(0.42f, 0.58f) * extent,
                    .radius = randRange(0.08f, 0.12f) * extent
                    });
            }
            else if (type == 2)
            {
                const int vertexCount = rand01() < 0.5f ? 3 : 5;
                auto localVertices = makeConvexPolygon(randomGenerator, vertexCount, randRange(0.33f, 0.46f) * extent);
                objects.createPolygon({
                    .base.position = center,
                    .base.rotation = rotation,
                    .base.mass = 0,
                    .base.materialIndex = materialIndex,
                    .localVertices = { localVertices.data(), localVertices.size() }
                    });
            }
            else
            {
                objects.createCircle({
                    .base.position = center,
                    .base.mass = 0,
                    .base.materialIndex = materialIndex,
                    .radius = randRange(0.25f, 0.42f) * extent
                    });
            }

            placedObstacles++;
        }

        std::vector<int> freeCells;
        freeCells.reserve(cells.size());
        for (const int cell : cells)
        {
            if (!cellTaken[cell])
            {
                freeCells.push_back(cell);
            }
        }

        // Bodies (jittered inside their own cell, constant-speed diagonal velocity)
        constexpr float jitter = (slot - bodySize) * 0.5f;

        for (int i = 0; i < totalBodies; i++)
        {
            PS_AGONY2D::Vec2 pos = cellCenter(freeCells[i]);
            pos.x += randRange(-jitter, jitter);
            pos.y += randRange(-jitter, jitter);

            const float angle = randRange(20.0f, 70.0f) * degToRad;
            const PS_AGONY2D::Vec2 velocity = {
                std::cos(angle) * speed * (rand01() < 0.5f ? -1.0f : 1.0f),
                std::sin(angle) * speed * (rand01() < 0.5f ? -1.0f : 1.0f)
            };

            const int type = i % 4;

            if (type == 0)
            {
                const float radius = bodySize * 0.35f;
                objects.createCircle({
                    .base.position = pos,
                    .base.velocity = velocity,
                    .base.mass = pi * radius * radius,
                    .base.materialIndex = materialIndex,
                    .radius = radius
                    });
            }
            else if (type == 1)
            {
                const float s = bodySize * 0.6f;
                objects.createBox({
                    .base.position = pos,
                    .base.velocity = velocity,
                    .base.mass = s * s,
                    .base.materialIndex = materialIndex,
                    .size = { s, s }
                    });
            }
            else if (type == 2)
            {
                const float radius = bodySize * 0.4f;
                auto localVertices = makeConvexPolygon(randomGenerator, 4, radius);
                objects.createPolygon({
                    .base.position = pos,
                    .base.velocity = velocity,
                    .base.mass = 1.0f,
                    .base.materialIndex = materialIndex,
                    .localVertices = { localVertices.data(), localVertices.size() }
                    });
            }
            else
            {
                objects.createCapsule({
                    .base.position = pos,
                    .base.velocity = velocity,
                    .base.mass = 1.0f,
                    .base.materialIndex = materialIndex,
                    .length = bodySize * 0.3f,
                    .radius = bodySize * 0.2f
                    });
            }
        }
    }
}