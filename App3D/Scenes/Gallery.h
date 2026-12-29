#pragma once
#include "Shared.h"

#include "PS_AGONY3D/Geometry/PhysicsGeometry.h"
#include "PS_AGONY3D/Updaters/AccelerationUpdater.h"

#include <array>
#include <cmath>

namespace Scenes
{
    void load_Gallery(PS_AGONY3D::SimulationAPIs simulation, Ecstasy::Random::Generator& randomGenerator)
    {
        auto& objects = simulation.objects;
        auto& constraints = simulation.constraints;
        auto& updaters = simulation.updaters;
        auto& materials = simulation.materials;

        // Multiplier from real meters to engine units (keeps g = 9.81 m/s^2 consistent).
        constexpr float scale = 10.0f;
        constexpr float gravity = -9.81f * scale;

        // Gravity.
        updaters.create<PS_AGONY3D::AccelerationUpdater>(PS_AGONY3D::UpdaterPhase::Acceleration, 0, PS_AGONY3D::Vec3(0.0f, gravity, 0.0f));

        const PS_AGONY3D::MaterialIndex arenaMaterial = materials.create({
            .elasticity = 0.25f, .staticFriction = 0.35f, .dynamicFriction = 0.22f });

        const PS_AGONY3D::MaterialIndex tipMaterial = materials.create({
            .elasticity = 0.12f, .staticFriction = 0.4f, .dynamicFriction = 0.25f });

        const PS_AGONY3D::MaterialIndex discMaterial = materials.create({
            .elasticity = 0.45f, .staticFriction = 0.5f, .dynamicFriction = 0.35f });

        // Large stadium bowl (~42 cm diameter, ~3.5 cm depth * scale).
        const PS_AGONY3D::Vec3 arenaCenter(0.0f, 0.0f, 0.65f * scale);
        const float arenaRadius = 0.21f * scale;
        const float bowlDepth = 0.035f * scale;
        constexpr size_t ringSegments = 36;
        constexpr size_t radialBands = 6;

        auto bowlHeight = [&](float r) -> float
            {
                const float t = std::fmin(r / arenaRadius, 1.25f);
                return bowlDepth * t * t;
            };

        auto bowlSlope = [&](float r) -> float
            {
                const float t = std::fmin(r / arenaRadius, 1.25f);
                return (2.0f * bowlDepth * t) / arenaRadius;
            };

        auto bowlNormal = [&](float x, float z) -> PS_AGONY3D::Vec3
            {
                const float dx = x - arenaCenter.x;
                const float dz = z - arenaCenter.z;
                const float r = std::sqrt((dx * dx) + (dz * dz));
                if (r < 1e-5f * scale)
                {
                    return { 0.0f, 1.0f, 0.0f };
                }

                const float slope = bowlSlope(r);
                const float invR = 1.0f / r;
                const PS_AGONY3D::Vec3 normal(dx * invR * slope, 1.0f, dz * invR * slope);
                const float len = std::sqrt((normal.x * normal.x) + (normal.y * normal.y) + (normal.z * normal.z));
                return normal / std::fmax(len, 1e-6f);
            };

        auto alignUpToNormal = [&](PS_AGONY3D::Vec3 targetNormal) -> PS_AGONY3D::Quat
            {
                const PS_AGONY3D::Vec3 up(0.0f, 1.0f, 0.0f);
                const float dot = std::clamp((up.x * targetNormal.x) + (up.y * targetNormal.y) + (up.z * targetNormal.z), -1.0f, 1.0f);

                if (dot > 0.9999f)
                {
                    return { 1.0f, 0.0f, 0.0f, 0.0f };
                }

                const float angle = std::acos(dot);
                const PS_AGONY3D::Vec3 axis(targetNormal.z, 0.0f, -targetNormal.x);
                const float axisLen = std::sqrt((axis.x * axis.x) + (axis.y * axis.y) + (axis.z * axis.z));
                if (axisLen < 1e-6f)
                {
                    return { 0.0f, 0.0f, 0.0f, 1.0f };
                }

                const PS_AGONY3D::Vec3 unitAxis = axis / axisLen;
                const float halfAngle = angle * 0.5f;
                const float s = std::sin(halfAngle);
                return { std::cos(halfAngle), unitAxis.x * s, unitAxis.y * s, unitAxis.z * s };
            };

        // Solid center pad sealing the bottom.
        objects.createBox({
            .base.position = { arenaCenter.x, -0.015f * scale, arenaCenter.z },
            .base.mass = 0.0f,
            .base.materialIndex = arenaMaterial,
            .size = { 0.14f * scale, 0.03f * scale, 0.14f * scale }
            });

        // Overlapping concentric stadium segments so no seams or holes appear.
        const float innerRadius = 0.02f * scale;
        const float bandStep = (arenaRadius - innerRadius) / static_cast<float>(radialBands);

        for (size_t band = 0; band < radialBands; ++band)
        {
            const float r0 = innerRadius + (static_cast<float>(band) * bandStep);
            const float r1 = r0 + bandStep;
            const float rMid = 0.5f * (r0 + r1);
            const float yMid = bowlHeight(rMid);
            const PS_AGONY3D::Vec3 bandNormal = bowlNormal(arenaCenter.x + rMid, arenaCenter.z);
            const float tiltAngle = std::atan2(bandNormal.x, bandNormal.y);
            const float radialSpan = bandStep * 1.45f;
            const float slabThickness = 0.032f * scale;

            for (size_t i = 0; i < ringSegments; ++i)
            {
                const float theta = (TWO_PI * static_cast<float>(i)) / static_cast<float>(ringSegments);
                const float cosT = std::cos(theta);
                const float sinT = std::sin(theta);
                const float arcWidth = (TWO_PI * rMid / static_cast<float>(ringSegments)) * 1.3f;

                const PS_AGONY3D::Quat yaw(std::cos(theta * 0.5f), 0.0f, -std::sin(theta * 0.5f), 0.0f);
                const PS_AGONY3D::Quat pitch(std::cos(tiltAngle * 0.5f), 0.0f, 0.0f, std::sin(tiltAngle * 0.5f));

                objects.createBox({
                    .base.position = {
                        arenaCenter.x + (rMid * cosT),
                        yMid - (slabThickness * 0.5f),
                        arenaCenter.z + (rMid * sinT)
                    },
                    .base.rotation = yaw * pitch,
                    .base.mass = 0.0f,
                    .base.materialIndex = arenaMaterial,
                    .size = { radialSpan, slabThickness, arcWidth }
                    });
            }
        }

        // Overlapping low outer rim walls.
        for (size_t i = 0; i < ringSegments; ++i)
        {
            const float theta = (TWO_PI * static_cast<float>(i)) / static_cast<float>(ringSegments);
            const float cosT = std::cos(theta);
            const float sinT = std::sin(theta);
            const float rimY = bowlHeight(arenaRadius);
            const float wallWidth = (TWO_PI * arenaRadius / static_cast<float>(ringSegments)) * 1.3f;
            const PS_AGONY3D::Quat yaw(std::cos(theta * 0.5f), 0.0f, -std::sin(theta * 0.5f), 0.0f);

            objects.createBox({
                .base.position = {
                    arenaCenter.x + (arenaRadius * cosT),
                    rimY + (0.02f * scale),
                    arenaCenter.z + (arenaRadius * sinT)
                },
                .base.rotation = yaw,
                .base.mass = 0.0f,
                .base.materialIndex = arenaMaterial,
                .size = { 0.018f * scale, 0.05f * scale, wallWidth }
                });
        }

        // Build octagonal flywheel disc vertices (~5.2 cm diameter, ~0.5 cm thick).
        constexpr size_t discSides = 8;
        constexpr size_t discVertexCount = discSides * 2;
        const float discRadius = 0.026f * scale;
        const float discHalfHeight = 0.0025f * scale;
        std::array<PS_AGONY3D::Vec3, discVertexCount> discVertices{};

        for (size_t i = 0; i < discSides; ++i)
        {
            const float angle = (TWO_PI * static_cast<float>(i)) / static_cast<float>(discSides);
            const float x = discRadius * std::cos(angle);
            const float z = discRadius * std::sin(angle);
            discVertices[i] = { x, -discHalfHeight, z };
            discVertices[i + discSides] = { x, discHalfHeight, z };
        }

        // Beyblade spawner aligned to local arena normal (~45 g total mass).
        const float tipRadius = 0.003f * scale;
        const float tipLength = 0.014f * scale;
        const float tipCenterOffset = -0.009f * scale;
        const float discCenterOffset = 0.004f * scale;
        const float bodyMass = 0.045f;

        auto spawnBeyblade = [&](float radialDistance, float azimuth, float spinSpeed)
            {
                const float contactX = arenaCenter.x + (radialDistance * std::cos(azimuth));
                const float contactZ = arenaCenter.z + (radialDistance * std::sin(azimuth));
                const float contactY = bowlHeight(radialDistance);
                const PS_AGONY3D::Vec3 surfaceContact(contactX, contactY, contactZ);

                const PS_AGONY3D::Vec3 surfaceNormal = bowlNormal(contactX, contactZ);
                const PS_AGONY3D::Quat normalRotation = alignUpToNormal(surfaceNormal);

                const PS_AGONY3D::Vec3 localTipBottom(0.0f, tipCenterOffset - (tipLength * 0.5f) - tipRadius, 0.0f);
                const PS_AGONY3D::Vec3 bodyPosition = surfaceContact - (normalRotation * localTipBottom);
                const PS_AGONY3D::Vec3 spinAxis = normalRotation * PS_AGONY3D::Vec3(0.0f, 1.0f, 0.0f);

                const auto bodyHandle = objects.createBodyH({
                    .position = bodyPosition,
                    .velocity = { 0.0f, 0.0f, 0.0f },
                    .rotation = normalRotation,
                    .angularVelocity = spinAxis * spinSpeed,
                    .mass = bodyMass,
                    .inertia = PS_AGONY3D::PhysicsGeometry::calculateBoxInertia(bodyMass, discRadius * 2.0f, 0.012f * scale, discRadius * 2.0f, { 0.0f, 0.0f, 0.0f }),
                    .centerOfMass = PS_AGONY3D::Vec3{},
                    .materialIndex = tipMaterial
                    });

                if (!bodyHandle)
                {
                    return;
                }

                objects.createPolyhedronCollider({
                    .base = {
                        .bodyHandle = *bodyHandle,
                        .localOffset = { 0.0f, discCenterOffset, 0.0f },
                        .localRotation = { 1.0f, 0.0f, 0.0f, 0.0f },
                        .materialIndex = discMaterial
                    },
                    .localVertices = discVertices.data(),
                    .verticesCount = discVertices.size()
                    });

                objects.createCapsuleCollider({
                    .base = {
                        .bodyHandle = *bodyHandle,
                        .localOffset = { 0.0f, tipCenterOffset, 0.0f },
                        .localRotation = { 1.0f, 0.0f, 0.0f, 0.0f },
                        .materialIndex = tipMaterial
                    },
                    .length = tipLength,
                    .radius = tipRadius
                    });

                objects.recomputeBodyInertia(*bodyHandle);
            };

        // Launch two Beyblades on opposite slopes, matching each point's normal.
        spawnBeyblade(0.12f * scale, 0.0f, 95.0f);
        spawnBeyblade(0.12f * scale, TWO_PI * 0.5f, 130.0f);
    }
}