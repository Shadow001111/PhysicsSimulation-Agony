#pragma once
#include "Shared.h"
#include "Prefabs/Train.h"

#include "PS_AGONY3D/Updaters/AccelerationUpdater.h"

namespace Scenes
{
    void load_CircularTrain(PS_AGONY3D::SimulationAPIs simulation, auto& randomGenerator)
    {
        auto& updaters = simulation.updaters;
        auto& objects = simulation.objects;
        auto& constraints = simulation.constraints;
        auto& materials = simulation.materials;

        updaters.create<PS_AGONY3D::AccelerationUpdater>(PS_AGONY3D::UpdaterPhase::Acceleration, 0, PS_AGONY3D::Vec3(0.0f, -Train::GRAVITY, 0.0f));

        const PS_AGONY3D::MaterialIndex gripMaterial = materials.create({
            .elasticity = 0.05f, .staticFriction = 0.7f, .dynamicFriction = 0.6f });
        const PS_AGONY3D::MaterialIndex kerbMaterial = materials.create({
            .elasticity = 0.05f, .staticFriction = 0.05f, .dynamicFriction = 0.05f });

        objects.createBox({
            .base.position = { 0.0f, -1.0f, 0.0f },
            .base.mass = 0,
            .base.materialIndex = gripMaterial,
            .size = { 100.0f, 2.0f, 100.0f }
            });

        constexpr int SEGMENT_COUNT = 128;
        constexpr float TRACK_HALF_WIDTH = 2.4f;
        constexpr float TRACK_THICKNESS = 0.5f;
        constexpr float KERB_INNER = 1.9f;
        constexpr float KERB_OUTER = 2.3f;
        constexpr float KERB_HEIGHT = 0.6f;

        const auto createSegment = [&](float startAngle, float endAngle, float startLateral, float endLateral,
            float bottomHeight, float topHeight, PS_AGONY3D::MaterialIndex materialIndex)
            {
                PS_AGONY3D::Vec3 points[8];
                int pointCount = 0;

                for (const float angle : { startAngle, endAngle })
                {
                    for (const float lateral : { startLateral, endLateral })
                    {
                        for (const float height : { bottomHeight, topHeight })
                        {
                            points[pointCount++] = Train::getSurfacePoint(angle, lateral) + Train::getSurfaceNormal(angle) * height;
                        }
                    }
                }

                objects.createPolyhedron({
                    .base.mass = 0,
                    .base.materialIndex = materialIndex,
                    .localVertices = points
                    });
            };

        for (int segment = 0; segment < SEGMENT_COUNT; ++segment)
        {
            const float startAngle = TWO_PI * segment / SEGMENT_COUNT;
            const float endAngle = TWO_PI * (segment + 1) / SEGMENT_COUNT;

            createSegment(startAngle, endAngle, -TRACK_HALF_WIDTH, TRACK_HALF_WIDTH, -TRACK_THICKNESS, 0.0f, gripMaterial);
            createSegment(startAngle, endAngle, -KERB_OUTER, -KERB_INNER, 0.0f, KERB_HEIGHT, kerbMaterial);
            createSegment(startAngle, endAngle, KERB_INNER, KERB_OUTER, 0.0f, KERB_HEIGHT, kerbMaterial);
        }

        const float startAngle = 0.25f * TWO_PI;
        const float spacingAngle = Train::CAR_SPACING / Train::TRACK_RADIUS;

        const Train::CarPose locomotivePose = Train::getCarPose(startAngle);
        const Train::CarPose passengerPose = Train::getCarPose(startAngle - spacingAngle);
        const Train::CarPose coalPose = Train::getCarPose(startAngle - 2.0f * spacingAngle);

        const auto locomotive = Train::createCar(simulation, locomotivePose, 400.0f, gripMaterial, true);
        const auto passengerWagon = Train::createCar(simulation, passengerPose, 200.0f, gripMaterial, false);
        const auto coalWagon = Train::createCar(simulation, coalPose, 200.0f, gripMaterial, false);

        // Boiler and cab.
        Train::addCarBox(simulation, locomotive, gripMaterial, { 0.9f, 0.45f, 0.0f }, { 2.6f, 0.9f, 1.2f });
        Train::addCarBox(simulation, locomotive, gripMaterial, { -1.4f, 0.75f, 0.0f }, { 1.4f, 1.5f, 1.8f });

        const auto coupleCars = [&](auto frontHandle, const Train::CarPose& frontPose, auto rearHandle, const Train::CarPose& rearPose)
            {
                const PS_AGONY3D::Vec3 couplingPoint = 0.5f * (frontPose.position + rearPose.position);

                constraints.createSphericalJoint({
                    .bodyHandleA = frontHandle,
                    .bodyHandleB = rearHandle,
                    .localAnchorA = frontPose.toLocal(couplingPoint),
                    .localAnchorB = rearPose.toLocal(couplingPoint),
                    .stiffness = Train::JOINT_STIFFNESS,
                    .damping = Train::JOINT_DAMPING });
            };

        coupleCars(locomotive, locomotivePose, passengerWagon, passengerPose);
        coupleCars(passengerWagon, passengerPose, coalWagon, coalPose);

        constexpr float WALL_HEIGHT = 1.0f;
        constexpr float DIVIDER_THICKNESS = 0.1f;

        Train::addCarWalls(simulation, passengerWagon, gripMaterial, WALL_HEIGHT);
        Train::addCarWalls(simulation, coalWagon, gripMaterial, WALL_HEIGHT);

        // Seat compartments.
        for (const float dividerOffset : { -1.175f, 0.0f, 1.175f })
        {
            Train::addCarBox(simulation, passengerWagon, gripMaterial,
                { dividerOffset, 0.5f * WALL_HEIGHT, 0.0f }, { DIVIDER_THICKNESS, WALL_HEIGHT, 1.9f });
        }

        Train::addCarBox(simulation, passengerWagon, gripMaterial,
            { 0.0f, 0.5f * WALL_HEIGHT, 0.0f }, { 4.7f, WALL_HEIGHT, DIVIDER_THICKNESS });

        const float floorTop = 0.5f * Train::FLOOR_THICKNESS;

        for (const float seatOffset : { -1.76f, -0.59f, 0.59f, 1.76f })
        {
            for (const float sideOffset : { -0.5f, 0.5f })
            {
                objects.createCapsule({
                    .base = {
                        .position = passengerPose.toWorld({ seatOffset, floorTop + 0.62f, sideOffset }),
                        .rotation = passengerPose.rotation,
                        .mass = 10.0f,
                        .materialIndex = gripMaterial },
                    .length = 0.6f,
                    .radius = 0.3f });
            }
        }

        constexpr int COAL_LAYERS = 2;
        constexpr int COAL_COLUMNS = 8;
        constexpr int COAL_ROWS = 3;
        constexpr int COAL_POINTS = 12;
        constexpr float COAL_RADIUS = 0.27f;

        for (int layer = 0; layer < COAL_LAYERS; ++layer)
        {
            for (int column = 0; column < COAL_COLUMNS; ++column)
            {
                for (int row = 0; row < COAL_ROWS; ++row)
                {
                    std::vector<PS_AGONY3D::Vec3> points;
                    makeConvexPolyhedronPoints(randomGenerator, points, COAL_POINTS, COAL_RADIUS);

                    const PS_AGONY3D::Vec3 localPosition(
                        (column - 0.5f * (COAL_COLUMNS - 1)) * 0.57f,
                        floorTop + COAL_RADIUS + 0.01f + layer * 0.56f,
                        (row - 0.5f * (COAL_ROWS - 1)) * 0.6f);

                    objects.createPolyhedron({
                        .base.position = coalPose.toWorld(localPosition),
                        .base.rotation = coalPose.rotation,
                        .base.mass = 2.5f,
                        .base.materialIndex = gripMaterial,
                        .localVertices = points
                        });
                }
            }
        }
    }
}
