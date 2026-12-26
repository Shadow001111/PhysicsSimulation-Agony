#pragma once
#include "../Shared.h"

namespace Scenes::Prefabs
{
    // Chassis center height above flat ground at rest for scale 1. Multiply by scale.
    static constexpr float CAR_REST_HEIGHT = 0.9f + 2.2f + 0.02f;

    constexpr PS_AGONY2D::Material CAR_MATERIAL =
    {
        .elasticity = 0.1f,
        .staticFriction = 0.8f,
        .dynamicFriction = 0.6f
    };

    constexpr PS_AGONY2D::Material CAR_WHEEL_MATERIAL =
    {
        .elasticity = 0.1f,
        .staticFriction = 1.2f,
        .dynamicFriction = 0.9f
    };

    void load_Car(PS_AGONY2D::SimulationAPIs simulation,
        float positionX,
        float positionY,
        float rotation,
        PS_AGONY2D::MaterialIndex carMaterial,
        PS_AGONY2D::MaterialIndex wheelMaterial,
        float scale = 1.0f
    )
    {
        auto& objects = simulation.objects;
        auto& constraints = simulation.constraints;

        // Lengths scale linearly, mass by scale squared, stiffness linearly and damping by scale^1.5.
        const float massScale = scale * scale;
        const float stiffnessScale = scale;
        const float dampingScale = scale * std::sqrt(scale);

        const float frameWidth = 6.0f * scale;
        const float frameHeight = 1.2f * scale;
        const float chassisMass = 150.0f * massScale;

        const float wheelRadius = 0.9f * scale;
        const float wheelMass = 3.0f * massScale;
        const float wheelOffset = 2.2f * scale;      // Horizontal distance from the chassis center.
        const float suspensionDrop = 2.2f * scale;   // Vertical distance down to the wheel center.

        const float suspensionStiffness = 6000.0f * stiffnessScale;
        const float suspensionDamping = 45.0f * dampingScale;
        const float suspensionTravel = 0.5f * scale; // Max travel in both directions from the rest length.

        // The slider keeps the wheel on its axis, so it is stiff.
        const float sliderStiffness = 1.0e6f * stiffnessScale;
        const float sliderDamping = 1.0e3f * dampingScale;

        const float cosRotation = std::cos(rotation);
        const float sinRotation = std::sin(rotation);
        auto chassisToWorld = [&](float localX, float localY) -> PS_AGONY2D::Vec2 {
            return { positionX + localX * cosRotation - localY * sinRotation,
                     positionY + localX * sinRotation + localY * cosRotation };
            };

        const auto chassisIndex = objects.createBox({
            .base.position = { positionX, positionY },
            .base.velocity = { 0.0f, 0.0f },
            .base.rotation = rotation,
            .base.angularVelocity = 0.0f,
            .base.mass = chassisMass,
            .base.materialIndex = carMaterial,
            .size = { frameWidth, frameHeight }
            });
        if (!chassisIndex) return;
        const PS_AGONY2D::Handle chassis = objects.getBodyHandle(*chassisIndex);

        // Side is -1 for the left wheel and +1 for the right wheel.
        auto createWheel = [&](float side) -> std::optional<PS_AGONY2D::Handle> {
            const auto wheelIndex = objects.createCircle({
                .base.position = chassisToWorld(side * wheelOffset, -suspensionDrop),
                .base.velocity = { 0.0f, 0.0f },
                .base.rotation = rotation,
                .base.angularVelocity = 0.0f,
                .base.mass = wheelMass,
                .base.materialIndex = wheelMaterial,
                .radius = wheelRadius
                });
            if (!wheelIndex) return std::nullopt;
            return objects.getBodyHandle(*wheelIndex);
            };

        const auto leftWheel = createWheel(-1.0f);
        const auto rightWheel = createWheel(+1.0f);
        if (!leftWheel || !rightWheel) return;

        // One spring along the suspension axis plus a slider joint that restricts the wheel to that axis.
        auto createSuspension = [&](PS_AGONY2D::Handle wheel, float side)
            {
                const float anchorX = side * wheelOffset;
                const float anchorY = -frameHeight * 0.5f;
                const float restLength = suspensionDrop - frameHeight * 0.5f;

                constraints.createSpring({
                    .bodyHandleA = chassis,
                    .bodyHandleB = wheel,
                    .localAnchorA = { anchorX, anchorY },
                    .localAnchorB = { 0.0f, 0.0f },
                    .restLength = restLength,
                    .stiffness = suspensionStiffness,
                    .damping = suspensionDamping
                    });

                constraints.createSliderJoint({
                    .bodyHandleA = chassis,
                    .bodyHandleB = wheel,
                    .localAnchorA = { anchorX, anchorY },
                    .localAnchorB = { 0.0f, 0.0f },
                    .localAxisA = { 0.0f, -1.0f },   // Chassis local down.
                    .stiffness = sliderStiffness,
                    .damping = sliderDamping,
                    .lowerLimit = restLength - suspensionTravel,
                    .upperLimit = restLength + suspensionTravel,
                    .enableLimit = true
                    });
            };

        createSuspension(*leftWheel, -1.0f);
        createSuspension(*rightWheel, +1.0f);
    }
}