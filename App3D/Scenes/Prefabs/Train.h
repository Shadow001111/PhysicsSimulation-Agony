#pragma once
#include "../Shared.h"

#include "PS_AGONY3D/Geometry/PhysicsGeometry.h"

#include <cmath>

namespace Scenes::Train
{
    constexpr float GRAVITY = 9.81f;
    constexpr float TRACK_RADIUS = 35.0f;
    constexpr float TRACK_HEIGHT = 2.0f;
    constexpr float DESIGN_SPEED = 13.0f;

    // Gravity plus centrifugal force is normal to the track at design speed.
    // The slope stays below the friction angle, so a standing train does not slide.
    inline const float BANK_ANGLE = std::atan(DESIGN_SPEED * DESIGN_SPEED / (GRAVITY * TRACK_RADIUS));
    inline const float BANK_COSINE = std::cos(BANK_ANGLE);
    inline const float BANK_SINE = std::sin(BANK_ANGLE);

    constexpr float WHEEL_RADIUS = 0.5f;
    constexpr float WHEEL_MASS = 20.0f;
    constexpr float HALF_WHEELBASE = 1.6f;
    constexpr float HALF_GAUGE = 1.2f;
    constexpr float AXLE_DROP = 0.75f;

    constexpr float FLOOR_LENGTH = 5.0f;
    constexpr float FLOOR_THICKNESS = 0.3f;
    constexpr float FLOOR_WIDTH = 2.2f;
    constexpr float WALL_THICKNESS = 0.15f;
    constexpr float CAR_SPACING = 6.2f;

    constexpr float JOINT_STIFFNESS = 3.0e6f;
    constexpr float JOINT_DAMPING = 1.0e3f;
    constexpr float MOTOR_TORQUE = 300.0f;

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

    inline PS_AGONY3D::Vec3 getSurfaceNormal(float trackAngle)
    {
        return getRadialDirection(trackAngle) * -BANK_SINE + PS_AGONY3D::Vec3(0.0f, BANK_COSINE, 0.0f);
    }

    // Positive lateral offset points outward and up the bank.
    inline PS_AGONY3D::Vec3 getSurfacePoint(float trackAngle, float lateralOffset)
    {
        return getRadialDirection(trackAngle) * (TRACK_RADIUS + lateralOffset * BANK_COSINE)
            + PS_AGONY3D::Vec3(0.0f, TRACK_HEIGHT + lateralOffset * BANK_SINE, 0.0f);
    }

    inline PS_AGONY3D::Vec3 getWheelCenter(float trackAngle, float longitudinalSign, float lateralSign)
    {
        const float wheelAngle = trackAngle + longitudinalSign * HALF_WHEELBASE / TRACK_RADIUS;

        return getSurfacePoint(wheelAngle, lateralSign * HALF_GAUGE) + getSurfaceNormal(wheelAngle) * WHEEL_RADIUS;
    }

    inline CarPose getCarPose(float trackAngle)
    {
        const PS_AGONY3D::Vec3 wheelMidpoint = 0.25f * (
            getWheelCenter(trackAngle, 1.0f, 1.0f) + getWheelCenter(trackAngle, 1.0f, -1.0f) +
            getWheelCenter(trackAngle, -1.0f, 1.0f) + getWheelCenter(trackAngle, -1.0f, -1.0f));

        // Local +X is forward, +Y is track normal, +Z points inward.
        const float yawAngle = -(trackAngle + 0.25f * TWO_PI);
        const PS_AGONY3D::Quat yaw(std::cos(0.5f * yawAngle), 0.0f, std::sin(0.5f * yawAngle), 0.0f);
        const PS_AGONY3D::Quat roll(std::cos(0.5f * BANK_ANGLE), std::sin(0.5f * BANK_ANGLE), 0.0f, 0.0f);

        return { wheelMidpoint + getSurfaceNormal(trackAngle) * AXLE_DROP, yaw * roll, trackAngle };
    }

    // Chassis with floor, wheels and axles. Only powered cars get motors.
    auto createCar(PS_AGONY3D::SimulationAPIs simulation, const CarPose& pose, float chassisMass,
        PS_AGONY3D::MaterialIndex materialIndex, bool isPowered)
    {
        auto& objects = simulation.objects;
        auto& constraints = simulation.constraints;

        const auto chassisHandle = *objects.createBodyH({
            .position = pose.position,
            .rotation = pose.rotation,
            .mass = chassisMass,
            .inertia = PS_AGONY3D::PhysicsGeometry::calculateBoxInertia(chassisMass, FLOOR_LENGTH, 1.0f, FLOOR_WIDTH, {}),
            .materialIndex = materialIndex });

        objects.createBoxCollider({
            .base = { .bodyHandle = chassisHandle, .materialIndex = materialIndex },
            .size = { FLOOR_LENGTH, FLOOR_THICKNESS, FLOOR_WIDTH } });

        for (const float longitudinalSign : { -1.0f, 1.0f })
        {
            for (const float lateralSign : { -1.0f, 1.0f })
            {
                const PS_AGONY3D::Vec3 wheelCenter = getWheelCenter(pose.trackAngle, longitudinalSign, lateralSign);
                const float wheelAngle = std::atan2(wheelCenter.z, wheelCenter.x);

                const auto wheelHandle = *objects.createSphereH({
                    .base = {
                        .position = wheelCenter,
                        .rotation = pose.rotation,
                        .mass = WHEEL_MASS,
                        .materialIndex = materialIndex },
                    .radius = WHEEL_RADIUS });

                // Every axle crosses the track's central axis, so wheels roll in a circle without scrubbing.
                const PS_AGONY3D::Vec3 inwardAxis = -(getRadialDirection(wheelAngle) * BANK_COSINE
                    + PS_AGONY3D::Vec3(0.0f, BANK_SINE, 0.0f));
                const PS_AGONY3D::Vec3 localAxis = glm::conjugate(pose.rotation) * inwardAxis;

                constraints.createRevoluteJoint({
                    .bodyHandleA = chassisHandle,
                    .bodyHandleB = wheelHandle,
                    .localAnchorA = pose.toLocal(wheelCenter),
                    .localAnchorB = {},
                    .localAxisA = localAxis,
                    .stiffness = JOINT_STIFFNESS,
                    .damping = JOINT_DAMPING });

                if (isPowered)
                {
                    const float contactRadius = TRACK_RADIUS + lateralSign * HALF_GAUGE * BANK_COSINE;

                    constraints.createMotor({
                        .bodyHandleA = chassisHandle,
                        .bodyHandleB = wheelHandle,
                        .localAxisA = localAxis,
                        .targetSpeed = -DESIGN_SPEED * contactRadius / (TRACK_RADIUS * WHEEL_RADIUS),
                        .maxTorque = MOTOR_TORQUE });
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
