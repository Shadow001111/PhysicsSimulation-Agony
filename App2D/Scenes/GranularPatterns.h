#pragma once
#include "Shared.h"

#include "PS_AGONY2D/Updaters/WallFrictionUpdater.h"
#include "PS_AGONY2D/Updaters/AccelerationUpdater.h"

namespace Scenes
{
    struct GranularSceneConfig
    {
        std::array<float, 2> beadSizes{};

        size_t containerVertexCount = 3;
        float containerRadius = 5.0f;
        float froudeNumber = 1.0e-3f;
        float dragAcceleration = 0.0f;
    };

    constexpr float granularGravity = -9.81f;

    struct GranularParams
    {
        float angularVelocity;
        float beadStaticFriction;
        float beadDynamicFriction;
        float wallStaticFriction;
        float wallDynamicFriction;
        float dragAcceleration;
    };

    // Rolling regime needs Fr = w^2 R / g in [1e-4, 1e-2]. Drag is a deceleration against the
    // velocity relative to the container wall, identical for every bead regardless of mass.
    static GranularParams computeGranularParams(const GranularSceneConfig& cfg)
    {
        constexpr float degToRad = 3.14159265359f / 180.0f;
        constexpr float gapInLargeDiameters = 4.0f;
        constexpr float layerInLargeDiameters = 3.0f;

        const float gravity = -granularGravity;
        const float largeDiameter = 2.0f * std::fmax(cfg.beadSizes[0], cfg.beadSizes[1]);

        const float sidewallFriction = std::tan(15.5f * degToRad);
        const float gapWidth = gapInLargeDiameters * largeDiameter;
        const float layerDepth = layerInLargeDiameters * largeDiameter;
        const float beadStaticFriction = std::tan(22.0f * degToRad);

        return {
            .angularVelocity = std::sqrt(cfg.froudeNumber * gravity / cfg.containerRadius),
            .beadStaticFriction = beadStaticFriction,
            .beadDynamicFriction = 0.9f * beadStaticFriction,
            .wallStaticFriction = 0.9f,
            .wallDynamicFriction = 0.8f,
            .dragAcceleration = 2.0f * sidewallFriction * gravity * layerDepth / gapWidth
        };
    }

    void load_GranularPatterns(
        PS_AGONY2D::SimulationAPIs simulation,
        Ecstasy::Random::Generator& randomGenerator,
        const GranularSceneConfig& cfg
    )
    {
        auto& objects = simulation.objects;
        auto& constraints = simulation.constraints;
        auto& updaters = simulation.updaters;
        auto& materials = simulation.materials;

        // Gravity.
        updaters.create<PS_AGONY2D::AccelerationUpdater>(PS_AGONY2D::UpdaterPhase::Acceleration, 0, PS_AGONY2D::Vec2(0.0, -9.81));

        //

        constexpr float pi = 3.14159265359f;
        constexpr float twoPi = 2.0f * pi;

        const size_t vertexCount = std::max<size_t>(3, cfg.containerVertexCount);
        const float smallRadius = std::fmax(0.01f, cfg.beadSizes[0]);
        const float largeRadius = std::fmax(smallRadius, cfg.beadSizes[1]);

        // Large container so the 50% fill area is generous and well-resolved.
        const float circumRadius = cfg.containerRadius;
        constexpr float wallThickness = 0.8f;

        const float apothem = circumRadius * std::cos(pi / static_cast<float>(vertexCount));
        const float edgeLength = 2.0f * circumRadius * std::sin(pi / static_cast<float>(vertexCount));

        const GranularParams params = computeGranularParams(cfg);

        const PS_AGONY2D::MaterialIndex beadMaterial = materials.create({
            .elasticity = 0.15f,
            .staticFriction = params.beadStaticFriction,
            .dynamicFriction = params.beadDynamicFriction
            });

        const PS_AGONY2D::MaterialIndex wallMaterial = materials.create({
            .elasticity = 0.15f,
            .staticFriction = params.wallStaticFriction,
            .dynamicFriction = params.wallDynamicFriction
            });

        // 1. Hub & container scope.
        PS_AGONY2D::Handle containerHandle;
        {
            const auto anchorIndex = objects.createBody({
                .position = { 0.0f, 0.0f },
                .velocity = { 0.0f, 0.0f },
                .rotation = 0.0f,
                .angularVelocity = 0.0f,
                .mass = 0.0f
                });
            if (!anchorIndex) return;
            const PS_AGONY2D::Handle anchorHandle = objects.getBodyHandle(*anchorIndex);

            constexpr float containerMass = 1.0e4f;
            const auto containerIndex = objects.createBody({
                .position = { 0.0f, 0.0f },
                .velocity = { 0.0f, 0.0f },
                .rotation = 0.0f,
                .angularVelocity = 0.0f,
                .mass = containerMass
                });
            if (!containerIndex) return;
            containerHandle = objects.getBodyHandle(*containerIndex);

            constexpr float sliderStiffness = 1.0e6f;
            constexpr float sliderDamping = 1.0e4f;
            constexpr float hubTravelLimit = 0.01f;

            constraints.createSliderJoint({
                .bodyHandleA = anchorHandle,
                .bodyHandleB = containerHandle,
                .localAnchorA = { 0.0f, 0.0f },
                .localAnchorB = { 0.0f, 0.0f },
                .localAxisA = { 1.0f, 0.0f },
                .stiffness = sliderStiffness,
                .damping = sliderDamping,
                .lowerLimit = -hubTravelLimit,
                .upperLimit = hubTravelLimit,
                .enableLimit = true
                });

            constraints.createSliderJoint({
                .bodyHandleA = anchorHandle,
                .bodyHandleB = containerHandle,
                .localAnchorA = { 0.0f, 0.0f },
                .localAnchorB = { 0.0f, 0.0f },
                .localAxisA = { 0.0f, 1.0f },
                .stiffness = sliderStiffness,
                .damping = sliderDamping,
                .lowerLimit = -hubTravelLimit,
                .upperLimit = hubTravelLimit,
                .enableLimit = true
                });

            const float wallCenterDist = apothem + wallThickness * 0.5f;
            const float cornerOverlap = wallThickness * std::tan(pi / static_cast<float>(vertexCount));
            const float boxWidth = edgeLength + cornerOverlap;

            for (size_t i = 0; i < vertexCount; i++)
            {
                const float edgeAngle = (static_cast<float>(i) + 0.5f) * (twoPi / static_cast<float>(vertexCount));
                const float nx = std::cos(edgeAngle);
                const float ny = std::sin(edgeAngle);

                objects.createBoxCollider({
                    .base.bodyHandle = containerHandle,
                    .base.localOffset = { nx * wallCenterDist, ny * wallCenterDist },
                    .base.localRotation = edgeAngle + pi * 0.5f,
                    .base.materialIndex = wallMaterial,
                    .size = { boxWidth, wallThickness }
                    });
            }

            objects.setBodyAngularVelocity(containerHandle, params.angularVelocity);
        }

        // 2. Beads scope.
        std::vector<PS_AGONY2D::Handle> beadHandles;
        {
            using Vec2 = PS_AGONY2D::Vec2;

            const float polygonArea =
                0.5f * static_cast<float>(vertexCount) *
                std::sin(twoPi / static_cast<float>(vertexCount)) *
                circumRadius * circumRadius;

            constexpr float targetFillFraction = 0.5f;
            const float perSizeArea = polygonArea * targetFillFraction * 0.5f;

            const float smallArea = pi * smallRadius * smallRadius;
            const float largeArea = pi * largeRadius * largeRadius;

            size_t largeCount = static_cast<size_t>(perSizeArea / largeArea);
            size_t smallCount = static_cast<size_t>(perSizeArea / smallArea);

            const float latticeSpacing = 2.0f * smallRadius * 1.08f;
            const float rowSpacing = latticeSpacing * std::sqrt(3.0f) * 0.5f;
            const float jitterRadius = latticeSpacing * 0.03f;
            const float wallClearance = smallRadius * 0.1f;

            const float gridRotation = randomGenerator.real<float>(0.0f, twoPi);
            const float gridCos = std::cos(gridRotation);
            const float gridSin = std::sin(gridRotation);

            std::vector<Vec2> edgeNormals(vertexCount);
            for (size_t i = 0; i < vertexCount; i++)
            {
                const float edgeAngle = (static_cast<float>(i) + 0.5f) * (twoPi / static_cast<float>(vertexCount));
                edgeNormals[i] = { std::cos(edgeAngle), std::sin(edgeAngle) };
            }

            struct Site
            {
                Vec2 position;
                float wallMargin;
            };

            const float smallMargin = smallRadius + wallClearance + jitterRadius;
            const float largeMargin = largeRadius + wallClearance + jitterRadius;

            std::vector<Site> sites;

            const int rowLimit = static_cast<int>(std::ceil(circumRadius / rowSpacing));
            for (int row = -rowLimit; row <= rowLimit; ++row)
            {
                const float rowF = static_cast<float>(row);
                const float y = rowF * rowSpacing;
                const int columnLimit = static_cast<int>(std::ceil(circumRadius / latticeSpacing + 0.5f * std::abs(rowF))) + 1;

                for (int column = -columnLimit; column <= columnLimit; ++column)
                {
                    const float x = (static_cast<float>(column) + 0.5f * rowF) * latticeSpacing;
                    const Vec2 position{ x * gridCos - y * gridSin, x * gridSin + y * gridCos };

                    float wallMargin = apothem;
                    for (const Vec2& normal : edgeNormals)
                    {
                        wallMargin = std::fmin(wallMargin, apothem - (position.x * normal.x + position.y * normal.y));
                    }

                    if (wallMargin >= smallMargin)
                    {
                        sites.push_back({ position, wallMargin });
                    }
                }
            }

            auto shuffle = [&](auto& items)
                {
                    for (size_t i = items.size(); i > 1; --i)
                    {
                        const size_t j = std::min(i - 1, static_cast<size_t>(randomGenerator.real<float>(0.0f, 1.0f) * static_cast<float>(i)));
                        std::swap(items[i - 1], items[j]);
                    }
                };

            shuffle(sites);

            // Uniform grid; cell size covers both large-large and small-large rejection distances.
            const float cellSize = 2.0f * largeRadius + 2.0f * jitterRadius;
            const int gridDim = static_cast<int>(std::ceil(2.0f * circumRadius / cellSize)) + 1;

            std::vector<int> cellHead(static_cast<size_t>(gridDim) * static_cast<size_t>(gridDim), -1);
            std::vector<int> nextInCell;
            std::vector<Vec2> largePositions;

            auto cellCoordinate = [&](float value)
                {
                    return std::clamp(static_cast<int>((value + circumRadius) / cellSize), 0, gridDim - 1);
                };

            auto largeWithin = [&](const Vec2& position, float distance)
                {
                    const float distanceSquared = distance * distance;
                    const int cx = cellCoordinate(position.x);
                    const int cy = cellCoordinate(position.y);

                    for (int y = std::max(cy - 1, 0); y <= std::min(cy + 1, gridDim - 1); ++y)
                    {
                        for (int x = std::max(cx - 1, 0); x <= std::min(cx + 1, gridDim - 1); ++x)
                        {
                            for (int i = cellHead[static_cast<size_t>(y) * gridDim + x]; i >= 0; i = nextInCell[i])
                            {
                                const float dx = position.x - largePositions[i].x;
                                const float dy = position.y - largePositions[i].y;
                                if (dx * dx + dy * dy < distanceSquared)
                                    return true;
                            }
                        }
                    }
                    return false;
                };

            const float largeSeparation = 2.0f * largeRadius + 2.0f * jitterRadius;
            const float smallLargeSeparation = smallRadius + largeRadius + 2.0f * jitterRadius;

            for (const Site& site : sites)
            {
                if (largePositions.size() >= largeCount)
                    break;

                if (site.wallMargin < largeMargin || largeWithin(site.position, largeSeparation))
                    continue;

                const int index = static_cast<int>(largePositions.size());
                const size_t cell = static_cast<size_t>(cellCoordinate(site.position.y)) * gridDim + cellCoordinate(site.position.x);

                largePositions.push_back(site.position);
                nextInCell.push_back(cellHead[cell]);
                cellHead[cell] = index;
            }

            std::vector<Vec2> smallPositions;
            for (const Site& site : sites)
            {
                if (smallPositions.size() >= smallCount)
                    break;

                if (!largeWithin(site.position, smallLargeSeparation))
                    smallPositions.push_back(site.position);
            }

            // Keep the equal-area split when either size runs out of room.
            const float placedArea = std::fmin(
                static_cast<float>(largePositions.size()) * largeArea,
                static_cast<float>(smallPositions.size()) * smallArea);

            largeCount = std::min(largePositions.size(), static_cast<size_t>(placedArea / largeArea));
            smallCount = std::min(smallPositions.size(), static_cast<size_t>(placedArea / smallArea));

            auto spawnBead = [&](const Vec2& latticePosition, float radius)
                {
                    const float angle = randomGenerator.real<float>(0.0f, twoPi);
                    const float distance = std::sqrt(randomGenerator.real<float>(0.0f, 1.0f)) * jitterRadius;

                    auto optIndex = objects.createCircle({
                        .base.position = { latticePosition.x + std::cos(angle) * distance, latticePosition.y + std::sin(angle) * distance },
                        .base.velocity = { 0.0f, 0.0f },
                        .base.rotation = 0.0f,
                        .base.angularVelocity = 0.0f,
                        .base.mass = radius * radius,
                        .base.materialIndex = beadMaterial,
                        .radius = radius
                        });

                    if (!optIndex) [[unlikely]] return;

                    beadHandles.push_back(objects.getBodyHandle(*optIndex));
                };

            for (size_t i = 0; i < largeCount; ++i)
            {
                spawnBead(largePositions[i], largeRadius);
            }

            for (size_t i = 0; i < smallCount; ++i)
            {
                spawnBead(smallPositions[i], smallRadius);
            }
        }

        // 3: Updater for wall friction.
        {
            auto& updaters = simulation.updaters;

            const auto friction = updaters.create<PS_AGONY2D::WallFrictionUpdater>(
                PS_AGONY2D::UpdaterPhase::BeforeConstraints,
                0,
                containerHandle,
                cfg.dragAcceleration
            );
            for (const auto body : beadHandles)
            {
                updaters.addTarget(friction, body);
            }
        }
    }
}