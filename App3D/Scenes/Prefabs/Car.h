#pragma once
#include "../Shared.h"

namespace Scenes::Prefabs
{
    constexpr PS_AGONY3D::Material CAR_MATERIAL =
    {
        .elasticity = 0.1f,
        .staticFriction = 0.8f,
        .dynamicFriction = 0.6f
    };

    constexpr PS_AGONY3D::Material CAR_WHEEL_MATERIAL =
    {
        .elasticity = 0.1f,
        .staticFriction = 1.2f,
        .dynamicFriction = 0.9f
    };

    // Drives towards chassis local +X. Jointed bodies still collide, so no parts may overlap.
    void load_Car(PS_AGONY3D::SimulationAPIs simulation,
        PS_AGONY3D::Vec3 position,
        PS_AGONY3D::Quat rotation,
        PS_AGONY3D::MaterialIndex carMaterial,
        PS_AGONY3D::MaterialIndex wheelMaterial,
        float scale = 1.0f,
        float wheelSpeed = 12.0f
    )
    {
        auto& objects = simulation.objects;
        auto& constraints = simulation.constraints;

        // Lengths scale linearly, mass by volume, stiffness by mass and damping in between.
        const float massScale = scale * scale * scale;
        const float stiffnessScale = massScale;
        const float dampingScale = massScale / std::sqrt(scale);

        const float frameWidth = 6.0f * scale;
        const float frameHeight = 1.2f * scale;
        const float frameDepth = 4.0f * scale;
        const float chassisMass = 150.0f * massScale;

        const float hubRadius = 0.35f * scale;
        const float hubMass = 5.0f * massScale;
        const float hubOffsetZ = 1.5f * scale;

        constexpr int wheelSides = 16;
        const float wheelRadius = 0.9f * scale;
        const float wheelHalfWidth = 0.3f * scale;
        const float wheelMass = 8.0f * massScale;
        const float wheelOffsetX = 2.2f * scale;
        const float wheelOffsetZ = 2.6f * scale;

        const float suspensionDrop = 2.2f * scale;
        const float suspensionStiffness = 3000.0f * stiffnessScale;
        const float suspensionDamping = 45.0f * dampingScale;
        const float suspensionTravel = 0.5f * scale;

        // Joints which keep the wheels aligned are stiff.
        const float jointStiffness = 1.0e6f * stiffnessScale;
        const float jointDamping = 1.0e3f * dampingScale;

        const float motorMaxTorque = 300.0f * massScale * scale;

        const auto chassis = objects.createBoxH({
            .base.position = position,
            .base.rotation = rotation,
            .base.mass = chassisMass,
            .base.materialIndex = carMaterial,
            .size = { frameWidth, frameHeight, frameDepth }
            });
        if (!chassis) return;

        // Prism with its axis along local Z.
        std::vector<PS_AGONY3D::Vec3> wheelVertices;
        wheelVertices.reserve(wheelSides * 2);

        for (int i = 0; i < wheelSides; i++)
        {
            const float angle = TWO_PI * i / wheelSides;
            const float x = wheelRadius * std::cos(angle);
            const float y = wheelRadius * std::sin(angle);

            wheelVertices.push_back({ x, y, -wheelHalfWidth });
            wheelVertices.push_back({ x, y, wheelHalfWidth });
        }

        // Chassis -> suspension -> hub -> motorized hinge -> wheel.
        for (const float sideX : { -1.0f, 1.0f })
        {
            for (const float sideZ : { -1.0f, 1.0f })
            {
                const PS_AGONY3D::Vec3 hubLocal{ sideX * wheelOffsetX, -suspensionDrop, sideZ * hubOffsetZ };
                const PS_AGONY3D::Vec3 wheelLocal{ sideX * wheelOffsetX, -suspensionDrop, sideZ * wheelOffsetZ };

                const auto hub = objects.createSphereH({
                    .base.position = position + rotation * hubLocal,
                    .base.rotation = rotation,
                    .base.mass = hubMass,
                    .base.materialIndex = carMaterial,
                    .radius = hubRadius
                    });

                const auto wheel = objects.createPolyhedronH({
                    .base.position = position + rotation * wheelLocal,
                    .base.rotation = rotation,
                    .base.mass = wheelMass,
                    .base.materialIndex = wheelMaterial,
                    .localVertices = wheelVertices
                    });

                if (!hub || !wheel) return;

                const PS_AGONY3D::Vec3 chassisAnchor{ hubLocal.x, -frameHeight * 0.5f, hubLocal.z };
                const float restLength = suspensionDrop - frameHeight * 0.5f;

                constraints.createSpring({
                    .bodyHandleA = *chassis,
                    .bodyHandleB = *hub,
                    .localAnchorA = chassisAnchor,
                    .localAnchorB = { 0.0f, 0.0f, 0.0f },
                    .restLength = restLength,
                    .stiffness = suspensionStiffness,
                    .damping = suspensionDamping
                    });

                constraints.createPrismaticJoint({
                    .bodyHandleA = *chassis,
                    .bodyHandleB = *hub,
                    .localAnchorA = chassisAnchor,
                    .localAnchorB = { 0.0f, 0.0f, 0.0f },
                    .localAxisA = { 0.0f, -1.0f, 0.0f },
                    .stiffness = jointStiffness,
                    .damping = jointDamping,
                    .lowerLimit = restLength - suspensionTravel,
                    .upperLimit = restLength + suspensionTravel,
                    .enableLimit = true
                    });

                constraints.createRevoluteJoint({
                    .bodyHandleA = *hub,
                    .bodyHandleB = *wheel,
                    .localAnchorA = wheelLocal - hubLocal,
                    .localAnchorB = { 0.0f, 0.0f, 0.0f },
                    .localAxisA = { 0.0f, 0.0f, 1.0f },
                    .stiffness = jointStiffness,
                    .damping = jointDamping
                    });

                // Negative spin about +Z rolls towards +X.
                constraints.createMotor({
                    .bodyHandleA = *hub,
                    .bodyHandleB = *wheel,
                    .localAxisA = { 0.0f, 0.0f, 1.0f },
                    .targetSpeed = -wheelSpeed,
                    .maxTorque = motorMaxTorque
                    });
            }
        }
    }
}
