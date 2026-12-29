#pragma once
#include "Shared.h"
#include "Prefabs/Train.h"

#include "PS_AGONY3D/Updaters/AccelerationUpdater.h"

namespace Scenes
{
    void load_CircularTrain(PS_AGONY3D::SimulationAPIs simulation, auto& randomGenerator, size_t wagonCount = 4)
    {
        auto& updaters = simulation.updaters;
        auto& objects = simulation.objects;
        auto& constraints = simulation.constraints;
        auto& materials = simulation.materials;

        updaters.create<PS_AGONY3D::AccelerationUpdater>(PS_AGONY3D::UpdaterPhase::Acceleration, 0, PS_AGONY3D::Vec3(0.0f, -Train::GRAVITY, 0.0f));

        const PS_AGONY3D::MaterialIndex gripMaterial = materials.create({
            .elasticity = 0.05f, .staticFriction = 0.7f, .dynamicFriction = 0.6f });
        const PS_AGONY3D::MaterialIndex guardMaterial = materials.create({
            .elasticity = 0.05f, .staticFriction = 0.05f, .dynamicFriction = 0.05f });

        constexpr float MINIMUM_RADIUS = 87.5f;
        constexpr float MAXIMUM_TRACK_FILL = 0.8f;

        const float trainLength = (wagonCount + 1) * Train::CAR_SPACING;
        const float trackRadius = std::fmax(MINIMUM_RADIUS, trainLength / (MAXIMUM_TRACK_FILL * TWO_PI));

        const float groundSize = 2.0f * (trackRadius + 20.0f);

        objects.createBox({
            .base.position = { 0.0f, -1.0f, 0.0f },
            .base.mass = 0,
            .base.materialIndex = gripMaterial,
            .size = { groundSize, 2.0f, groundSize }
            });

        constexpr float MAXIMUM_SEGMENT_LENGTH = 2.5f;
        constexpr float RAIL_HALF_WIDTH = 0.4f;
        constexpr float GUARD_THICKNESS = 0.3f;
        constexpr float GUARD_HEIGHT = 0.75f;
        constexpr float GUARD_PLAY = 0.125f;

        // Horizontal reach of a wheel at the height of the guard's top edge.
        const float wheelReach = std::sqrt(GUARD_HEIGHT * (2.0f * Train::WHEEL_RADIUS - GUARD_HEIGHT));
        const float guardOuter = Train::HALF_GAUGE - wheelReach - GUARD_PLAY;

        const int segmentCount = static_cast<int>(std::ceil(TWO_PI * trackRadius / MAXIMUM_SEGMENT_LENGTH));

        const auto createSegment = [&](float startAngle, float endAngle, float centerOffset, float width,
            float height, PS_AGONY3D::MaterialIndex materialIndex)
            {
                PS_AGONY3D::Vec3 points[8];
                int pointCount = 0;

                for (const float angle : { startAngle, endAngle })
                {
                    for (const float side : { -0.5f, 0.5f })
                    {
                        for (const float pointHeight : { 0.0f, height })
                        {
                            points[pointCount++] = Train::getTrackPoint(trackRadius + centerOffset + side * width, angle, pointHeight);
                        }
                    }
                }

                objects.createPolyhedron({
                    .base.mass = 0,
                    .base.materialIndex = materialIndex,
                    .localVertices = points
                    });
            };

        for (int segment = 0; segment < segmentCount; ++segment)
        {
            const float startAngle = TWO_PI * segment / segmentCount;
            const float endAngle = TWO_PI * (segment + 1) / segmentCount;

            for (const float side : { -1.0f, 1.0f })
            {
                createSegment(startAngle, endAngle, side * Train::HALF_GAUGE, 2.0f * RAIL_HALF_WIDTH,
                    Train::RAIL_HEIGHT, gripMaterial);
                createSegment(startAngle, endAngle, side * (guardOuter - 0.5f * GUARD_THICKNESS), GUARD_THICKNESS,
                    Train::RAIL_HEIGHT + GUARD_HEIGHT, guardMaterial);
            }
        }

        constexpr float WAGON_MASS = 200.0f;

        constexpr int PASSENGER_COUNT = 8;
        constexpr float PASSENGER_MASS = 10.0f;

        constexpr int COAL_LAYERS = 2;
        constexpr int COAL_COLUMNS = 8;
        constexpr int COAL_ROWS = 3;
        constexpr int COAL_POINTS = 12;
        constexpr float COAL_RADIUS = 0.675f;
        constexpr float COAL_MASS = 2.5f;

        constexpr float ACCELERATION = 1.5f;
        constexpr float MINIMUM_LOCOMOTIVE_MASS = 400.0f;
        constexpr float TRACTION_FRICTION = 0.35f;

        const size_t passengerWagonCount = (wagonCount + 1) / 2;
        const size_t coalWagonCount = wagonCount / 2;

        // Solid spheres add 2/5 of their mass as rotational resistance.
        const float wheelsMass = Train::WHEELS_PER_CAR * Train::WHEEL_MASS;
        const float movedMass = wagonCount * WAGON_MASS
            + (wagonCount + 1) * wheelsMass * 1.4f
            + passengerWagonCount * PASSENGER_COUNT * PASSENGER_MASS
            + coalWagonCount * COAL_LAYERS * COAL_COLUMNS * COAL_ROWS * COAL_MASS;

        // Heavy enough to pull the train without wheel slip.
        const float tractionLimit = TRACTION_FRICTION * Train::GRAVITY;
        const float locomotiveMass = std::fmax(MINIMUM_LOCOMOTIVE_MASS,
            (ACCELERATION * movedMass - tractionLimit * wheelsMass) / (tractionLimit - ACCELERATION));

        const float motorTorque = ACCELERATION * (locomotiveMass + movedMass) * Train::WHEEL_RADIUS / Train::WHEELS_PER_CAR;

        const float spacingAngle = Train::CAR_SPACING / trackRadius;

        // The train is centered on the far side of the circle.
        const float startAngle = -0.25f * TWO_PI + 0.5f * wagonCount * spacingAngle;

        Train::CarPose previousPose = Train::getCarPose(trackRadius, startAngle);
        auto previousHandle = Train::createCar(simulation, trackRadius, previousPose, locomotiveMass, gripMaterial, motorTorque);

        // Boiler and cab.
        Train::addCarBox(simulation, previousHandle, gripMaterial, { 2.25f, 1.125f, 0.0f }, { 6.5f, 2.25f, 3.0f });
        Train::addCarBox(simulation, previousHandle, gripMaterial, { -3.5f, 1.875f, 0.0f }, { 3.5f, 3.75f, 4.5f });

        constexpr float WALL_HEIGHT = 2.5f;
        constexpr float DIVIDER_THICKNESS = 0.25f;

        const float floorTop = 0.5f * Train::FLOOR_THICKNESS;

        for (size_t wagon = 0; wagon < wagonCount; ++wagon)
        {
            const Train::CarPose pose = Train::getCarPose(trackRadius, startAngle - (wagon + 1) * spacingAngle);
            const auto wagonHandle = Train::createCar(simulation, trackRadius, pose, WAGON_MASS, gripMaterial, 0.0f);

            const PS_AGONY3D::Vec3 couplingPoint = 0.5f * (previousPose.position + pose.position);

            constraints.createSphericalJoint({
                .bodyHandleA = previousHandle,
                .bodyHandleB = wagonHandle,
                .localAnchorA = previousPose.toLocal(couplingPoint),
                .localAnchorB = pose.toLocal(couplingPoint),
                .stiffness = Train::JOINT_STIFFNESS,
                .damping = Train::JOINT_DAMPING });

            previousPose = pose;
            previousHandle = wagonHandle;

            Train::addCarWalls(simulation, wagonHandle, gripMaterial, WALL_HEIGHT);

            if (wagon % 2 == 0)
            {
                // Seat compartments.
                for (const float dividerOffset : { -2.9375f, 0.0f, 2.9375f })
                {
                    Train::addCarBox(simulation, wagonHandle, gripMaterial,
                        { dividerOffset, 0.5f * WALL_HEIGHT, 0.0f }, { DIVIDER_THICKNESS, WALL_HEIGHT, 4.75f });
                }

                Train::addCarBox(simulation, wagonHandle, gripMaterial,
                    { 0.0f, 0.5f * WALL_HEIGHT, 0.0f }, { 11.75f, WALL_HEIGHT, DIVIDER_THICKNESS });

                for (const float seatOffset : { -4.4f, -1.475f, 1.475f, 4.4f })
                {
                    for (const float sideOffset : { -1.25f, 1.25f })
                    {
                        objects.createCapsule({
                            .base = {
                                .position = pose.toWorld({ seatOffset, floorTop + 1.55f, sideOffset }),
                                .rotation = pose.rotation,
                                .mass = PASSENGER_MASS,
                                .materialIndex = gripMaterial },
                            .length = 1.5f,
                            .radius = 0.75f });
                    }
                }
            }
            else
            {
                for (int layer = 0; layer < COAL_LAYERS; ++layer)
                {
                    for (int column = 0; column < COAL_COLUMNS; ++column)
                    {
                        for (int row = 0; row < COAL_ROWS; ++row)
                        {
                            std::vector<PS_AGONY3D::Vec3> points;
                            makeConvexPolyhedronPoints(randomGenerator, points, COAL_POINTS, COAL_RADIUS);

                            const PS_AGONY3D::Vec3 localPosition(
                                (column - 0.5f * (COAL_COLUMNS - 1)) * 1.42f,
                                floorTop + COAL_RADIUS + 0.025f + layer * 1.4f,
                                (row - 0.5f * (COAL_ROWS - 1)) * 1.5f);

                            objects.createPolyhedron({
                                .base.position = pose.toWorld(localPosition),
                                .base.rotation = pose.rotation,
                                .base.mass = COAL_MASS,
                                .base.materialIndex = gripMaterial,
                                .localVertices = points
                                });
                        }
                    }
                }
            }
        }
    }
}