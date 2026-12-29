#pragma once
#include "../Shared.h"

#include "PS_AGONY3D/Geometry/PhysicsGeometry.h"

#include <cmath>

namespace Scenes::Train
{
    constexpr float GRAVITY = 9.81f;
    constexpr float TOP_SPEED = 18.0f;
    constexpr float RAIL_HEIGHT = 0.4f;

    constexpr float WHEEL_RADIUS = 1.25f;
    constexpr float WHEEL_MASS = 20.0f;
    constexpr int WHEELS_PER_CAR = 4;
    constexpr float HALF_WHEELBASE = 4.0f;
    constexpr float HALF_GAUGE = 3.0f;
    constexpr float AXLE_DROP = 1.875f;

    constexpr float FLOOR_LENGTH = 12.5f;
    constexpr float FLOOR_THICKNESS = 0.75f;
    constexpr float FLOOR_WIDTH = 5.5f;
    constexpr float WALL_THICKNESS = 0.375f;
    constexpr float CAR_SPACING = 15.5f;

    constexpr float JOINT_STIFFNESS = 3.0e6f;
    constexpr float JOINT_DAMPING = 1.0e3f;

    struct CarPose
    {
        PS_AGONY3D::Vec3 position;
        PS_AGONY3D::Quat rotation;
        float trackAngle;

        PS_AGONY3D::Vec3 toWorld(const PS_AGONY3D::Vec3& localPoint) const
        {
            return position + rotation * localPoint;
        }

        PS_AGONY3D::Vec3 toLocal(const PS_AGONY3D::Vec3& worldPoint) const
        {
            return glm::conjugate(rotation) * (worldPoint - position);
        }
    };

    inline PS_AGONY3D::Vec3 getRadialDirection(float trackAngle)
    {
        return { std::cos(trackAngle), 0.0f, std::sin(trackAngle) };
    }

    inline PS_AGONY3D::Vec3 getTrackPoint(float radius, float trackAngle, float height)
    {
        return getRadialDirection(trackAngle) * radius + PS_AGONY3D::Vec3(0.0f, height, 0.0f);
    }

    inline PS_AGONY3D::Vec3 getWheelCenter(float trackRadius, float trackAngle, float longitudinalSign, float lateralSign)
    {
        const float wheelAngle = trackAngle + longitudinalSign * HALF_WHEELBASE / trackRadius;

        return getTrackPoint(trackRadius + lateralSign * HALF_GAUGE, wheelAngle, RAIL_HEIGHT + WHEEL_RADIUS);
    }

    inline CarPose getCarPose(float trackRadius, float trackAngle)
    {
        const PS_AGONY3D::Vec3 wheelMidpoint = 0.25f * (
            getWheelCenter(trackRadius, trackAngle, 1.0f, 1.0f) + getWheelCenter(trackRadius, trackAngle, 1.0f, -1.0f) +
            getWheelCenter(trackRadius, trackAngle, -1.0f, 1.0f) + getWheelCenter(trackRadius, trackAngle, -1.0f, -1.0f));

        // Local +X is forward, +Y is up, +Z points inward.
        const float yawAngle = -(trackAngle + 0.25f * TWO_PI);
        const PS_AGONY3D::Quat rotation(std::cos(0.5f * yawAngle), 0.0f, std::sin(0.5f * yawAngle), 0.0f);

        return { wheelMidpoint + PS_AGONY3D::Vec3(0.0f, AXLE_DROP, 0.0f), rotation, trackAngle };
    }

    // Chassis with floor, wheels and axles. Wheels get motors if torque is positive.
    inline auto createCar(PS_AGONY3D::SimulationAPIs simulation, float trackRadius, const CarPose& pose, float chassisMass,
        PS_AGONY3D::MaterialIndex materialIndex, float motorTorque)
    {
        auto& objects = simulation.objects;
        auto& constraints = simulation.constraints;

        const auto chassisHandle = *objects.createBodyH({
            .position = pose.position,
            .rotation = pose.rotation,
            .mass = chassisMass,
            .inertia = PS_AGONY3D::PhysicsGeometry::calculateBoxInertia(chassisMass, FLOOR_LENGTH, 2.5f, FLOOR_WIDTH, {}),
            .materialIndex = materialIndex });

        objects.createBoxCollider({
            .base = {.bodyHandle = chassisHandle, .materialIndex = materialIndex },
            .size = { FLOOR_LENGTH, FLOOR_THICKNESS, FLOOR_WIDTH } });

        for (const float longitudinalSign : { -1.0f, 1.0f })
        {
            for (const float lateralSign : { -1.0f, 1.0f })
            {
                const PS_AGONY3D::Vec3 wheelCenter = getWheelCenter(trackRadius, pose.trackAngle, longitudinalSign, lateralSign);
                const float wheelAngle = std::atan2(wheelCenter.z, wheelCenter.x);

                const auto wheelHandle = *objects.createSphereH({
                    .base = {
                        .position = wheelCenter,
                        .rotation = pose.rotation,
                        .mass = WHEEL_MASS,
                        .materialIndex = materialIndex },
                    .radius = WHEEL_RADIUS });

                // Axles point at the circle's center, so wheels follow the curve.
                const PS_AGONY3D::Vec3 localAxis = glm::conjugate(pose.rotation) * -getRadialDirection(wheelAngle);

                constraints.createRevoluteJoint({
                    .bodyHandleA = chassisHandle,
                    .bodyHandleB = wheelHandle,
                    .localAnchorA = pose.toLocal(wheelCenter),
                    .localAnchorB = {},
                    .localAxisA = localAxis,
                    .stiffness = JOINT_STIFFNESS,
                    .damping = JOINT_DAMPING });

                if (motorTorque > 0.0f)
                {
                    const float wheelTrackRadius = trackRadius + lateralSign * HALF_GAUGE;

                    constraints.createMotor({
                        .bodyHandleA = chassisHandle,
                        .bodyHandleB = wheelHandle,
                        .localAxisA = localAxis,
                        .targetSpeed = -TOP_SPEED * wheelTrackRadius / (trackRadius * WHEEL_RADIUS),
                        .maxTorque = motorTorque });
                }
            }
        }

        return chassisHandle;
    }

    // Box collider placed relative to the top of the floor.
    void addCarBox(PS_AGONY3D::SimulationAPIs simulation, auto chassisHandle, PS_AGONY3D::MaterialIndex materialIndex,
        const PS_AGONY3D::Vec3& offset, const PS_AGONY3D::Vec3& size)
    {
        simulation.objects.createBoxCollider({
            .base = {
                .bodyHandle = chassisHandle,
                .localOffset = offset + PS_AGONY3D::Vec3(0.0f, 0.5f * FLOOR_THICKNESS, 0.0f),
                .materialIndex = materialIndex },
            .size = size });
    }

    void addCarWalls(PS_AGONY3D::SimulationAPIs simulation, auto chassisHandle, PS_AGONY3D::MaterialIndex materialIndex,
        float wallHeight)
    {
        const float sideOffset = 0.5f * (FLOOR_WIDTH - WALL_THICKNESS);
        const float endOffset = 0.5f * (FLOOR_LENGTH - WALL_THICKNESS);

        for (const float side : { -1.0f, 1.0f })
        {
            addCarBox(simulation, chassisHandle, materialIndex,
                { 0.0f, 0.5f * wallHeight, side * sideOffset }, { FLOOR_LENGTH, wallHeight, WALL_THICKNESS });

            addCarBox(simulation, chassisHandle, materialIndex,
                { side * endOffset, 0.5f * wallHeight, 0.0f }, { WALL_THICKNESS, wallHeight, FLOOR_WIDTH - 2.0f * WALL_THICKNESS });
        }
    }
}