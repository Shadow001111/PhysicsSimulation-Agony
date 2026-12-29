#pragma once
#include "../Shared.h"

#include "PS_AGONY3D/Geometry/PhysicsGeometry.h"

#include <cmath>
#include <vector>

namespace Scenes::Prefabs
{
    // Hull center height above flat ground at rest for scale 1. Multiply by scale.
    static constexpr float TANK_REST_HEIGHT = 0.725f + 0.6f + 1.6f;

    constexpr PS_AGONY3D::Material TANK_LINK_MATERIAL =
    {
        .elasticity = 0.0f, .staticFriction = 1.2f, .dynamicFriction = 1.0f
    };

    constexpr PS_AGONY3D::Material TANK_WHEEL_MATERIAL =
    {
        .elasticity = 0.0f, .staticFriction = 0.8f, .dynamicFriction = 0.7f
    };

    constexpr PS_AGONY3D::Material TANK_HULL_MATERIAL =
    {
        .elasticity = 0.0f, .staticFriction = 0.05f, .dynamicFriction = 0.03f
    };

    // Tracked vehicle with two tracks. Forward is +x, wheels spin about z.
    // Sprockets are at the rear and idlers (tensioners) at the front.
    // Sliding axles go hull -> prismatic joint -> carrier -> revolute joint -> wheel.
    // Guide horns on both sides of the wheels keep the tracks on.
    void load_Tank(PS_AGONY3D::SimulationAPIs simulation,
        const PS_AGONY3D::Vec3& position,
        PS_AGONY3D::MaterialIndex linkMaterial,
        PS_AGONY3D::MaterialIndex wheelMaterial,
        PS_AGONY3D::MaterialIndex hullMaterial,
        float scale = 1.0f)
    {
        auto& objects = simulation.objects;
        auto& constraints = simulation.constraints;

        // Lengths scale linearly, mass by scale squared, stiffness linearly and damping by scale^1.5.
        const float massScale = scale * scale;
        const float stiffnessScale = scale;
        const float dampingScale = scale * std::sqrt(scale);

        const float hullLength = 8.0f * scale;
        const float hullHeight = 1.2f * scale;
        const float hullDepth = 4.0f * scale;
        const float hullMass = 600.0f * massScale;

        constexpr int roadWheelCount = 5;
        const float roadWheelRadius = 0.5f * scale;
        const float roadWheelSpacing = 1.1f * scale;
        const float roadWheelMass = 10.0f * massScale;        // Other wheels scale with radius squared.
        const float wheelWidth = 0.4f * scale;
        const float carrierMass = 5.0f * massScale;

        const float endWheelRadius = 0.4f * scale;
        const float endWheelX = 3.6f * scale;
        const float endWheelRise = 0.9f * scale;

        constexpr int rollerCount = 3;
        const float rollerRadius = 0.2f * scale;
        const float rollerSpacing = 1.6f * scale;

        // Top row wheels share the same top edge.
        const float topEdgeRise = endWheelRise + endWheelRadius;
        const float rollerRise = topEdgeRise - rollerRadius;

        const float linkHeight = 0.2f * scale;
        const float linkWidth = 0.75f * scale;
        const float linkGap = 0.05f * scale;
        const float linkPitch = 0.24f * scale;
        const float linkMass = 3.0f * massScale;
        const float beltClearance = 0.02f * scale;
        const float trackJointStiffness = 3.0e6f * stiffnessScale;
        const float trackJointDamping = 1.0e3f * dampingScale;

        const float hornHeight = 0.25f * scale;
        const float hornThickness = 0.12f * scale;
        const float hornClearance = 0.04f * scale;
        const float hornOffset = wheelWidth * 0.5f + hornClearance + hornThickness * 0.5f;

        // Link centerline radius around a wheel of the given radius.
        auto beltRadius = [&](float wheelRadius) { return wheelRadius + linkHeight * 0.5f + beltClearance; };

        const float hullClearance = 0.08f * scale;
        const float suspensionDrop = topEdgeRise + beltClearance + linkHeight + hullClearance;   // Hull bottom edge to road wheel axle.

        const float suspensionStiffness = 25000.0f * stiffnessScale;
        const float suspensionDamping = 900.0f * dampingScale;
        const float suspensionTravel = 0.3f * scale;
        const float suspensionPreload = 0.03f * scale;
        const float prismaticStiffness = 1.0e6f * stiffnessScale;
        const float prismaticDamping = 1.0e3f * dampingScale;

        const float axleStiffness = 3.0e6f * stiffnessScale;
        const float axleDamping = 1.0e3f * dampingScale;

        const float driveSpeed = 12.0f * std::sqrt(scale);    // Track speed in m/s.
        const float driveTorque = 30000.0f * scale * scale * scale;

        const float tensionerLength = 0.4f * scale;
        const float tensionerTravel = 0.15f * scale;
        const float tensionerPreload = 0.08f * scale;
        const float tensionerStiffness = 30000.0f * stiffnessScale;
        const float tensionerDamping = 600.0f * dampingScale;

        // Hull local frame with the origin at the hull center.
        const float axleLocalY = -(hullHeight * 0.5f + suspensionDrop);
        const float endLocalY = axleLocalY + endWheelRise;
        const float rollerLocalY = axleLocalY + rollerRise;
        const float firstRoadWheelX = -0.5f * roadWheelSpacing * static_cast<float>(roadWheelCount - 1);
        const float trackOffset = (hullDepth - linkWidth) * 0.5f;

        const PS_AGONY3D::Vec3 spinAxis{ 0.0f, 0.0f, 1.0f };

        // The track wraps the outer road wheels and the end wheels, counter-clockwise from the bottom run.
        struct BeltCircle { float x, y, radius; };

        const BeltCircle beltCircles[4] = {
            { firstRoadWheelX,  axleLocalY, beltRadius(roadWheelRadius) },
            { -firstRoadWheelX, axleLocalY, beltRadius(roadWheelRadius) },
            { endWheelX,        endLocalY,  beltRadius(endWheelRadius) },
            { -endWheelX,       endLocalY,  beltRadius(endWheelRadius) }
        };

        // Outward normal angle of the external tangent between circle i and circle i + 1.
        float tangentAngle[4];
        float tangentLength[4];
        for (int i = 0; i < 4; i++)
        {
            const BeltCircle& from = beltCircles[i];
            const BeltCircle& to = beltCircles[(i + 1) % 4];
            const float deltaX = to.x - from.x;
            const float deltaY = to.y - from.y;
            const float distance = std::sqrt(deltaX * deltaX + deltaY * deltaY);
            const float radiusDifference = from.radius - to.radius;
            tangentAngle[i] = std::atan2(deltaY, deltaX) - std::acos(radiusDifference / distance);
            tangentLength[i] = std::sqrt(distance * distance - radiusDifference * radiusDifference);
        }

        struct PathSegment
        {
            bool isArc;
            float x, y;                   // Line start point or arc center.
            float directionX, directionY; // Line unit direction.
            float radius;
            float startAngle;
            float length;
        };
        std::vector<PathSegment> path;
        path.reserve(8);

        for (int i = 0; i < 4; i++)
        {
            const BeltCircle& from = beltCircles[i];
            const int next = (i + 1) % 4;
            const BeltCircle& circle = beltCircles[next];

            PathSegment line{};
            line.x = from.x + from.radius * std::cos(tangentAngle[i]);
            line.y = from.y + from.radius * std::sin(tangentAngle[i]);
            line.directionX = -std::sin(tangentAngle[i]);
            line.directionY = std::cos(tangentAngle[i]);
            line.length = tangentLength[i];
            path.push_back(line);

            float sweep = tangentAngle[next] - tangentAngle[i];
            while (sweep < 0.0f) sweep += TWO_PI;
            while (sweep >= TWO_PI) sweep -= TWO_PI;

            PathSegment arc{};
            arc.isArc = true;
            arc.x = circle.x;
            arc.y = circle.y;
            arc.radius = circle.radius;
            arc.startAngle = tangentAngle[i];
            arc.length = circle.radius * sweep;
            path.push_back(arc);
        }

        float perimeter = 0.0f;
        for (const PathSegment& segment : path)
            perimeter += segment.length;

        // Point on the path at the given distance from the start.
        auto pathPoint = [&](float distance) -> PS_AGONY3D::Vec3
            {
                for (size_t segmentIndex = 0; segmentIndex < path.size(); segmentIndex++)
                {
                    const PathSegment& segment = path[segmentIndex];
                    if (distance > segment.length && segmentIndex + 1 < path.size())
                    {
                        distance -= segment.length;
                        continue;
                    }
                    if (segment.isArc)
                    {
                        const float angle = segment.startAngle + distance / segment.radius;
                        return { segment.x + segment.radius * std::cos(angle), segment.y + segment.radius * std::sin(angle), 0.0f };
                    }
                    return { segment.x + segment.directionX * distance, segment.y + segment.directionY * distance, 0.0f };
                }
                return PS_AGONY3D::Vec3(0.0f);
            };

        const int linkCount = static_cast<int>(perimeter / linkPitch + 0.5f);

        const auto hull = objects.createBoxH({
            .base.position = position,
            .base.mass = hullMass,
            .base.materialIndex = hullMaterial,
            .size = { hullLength, hullHeight, hullDepth }
            });
        if (!hull) return;

        // Cylinder along z.
        auto createWheel = [&](const PS_AGONY3D::Vec3& localPosition, float radius) -> std::optional<PS_AGONY3D::Handle>
            {
                constexpr int sideCount = 16;
                PS_AGONY3D::Vec3 vertices[sideCount * 2];

                for (int i = 0; i < sideCount; i++)
                {
                    const float angle = TWO_PI * static_cast<float>(i) / static_cast<float>(sideCount);
                    const float x = radius * std::cos(angle);
                    const float y = radius * std::sin(angle);

                    vertices[2 * i] = { x, y, -wheelWidth * 0.5f };
                    vertices[2 * i + 1] = { x, y, wheelWidth * 0.5f };
                }

                const float ratio = radius / roadWheelRadius;

                return objects.createPolyhedronH({
                    .base.position = position + localPosition,
                    .base.mass = roadWheelMass * ratio * ratio,
                    .base.materialIndex = wheelMaterial,
                    .localVertices = vertices
                    });
            };

        auto createAxle = [&](PS_AGONY3D::Handle axleBody, PS_AGONY3D::Handle wheel,
            const PS_AGONY3D::Vec3& localAnchor)
            {
                constraints.createRevoluteJoint({
                    .bodyHandleA = axleBody,
                    .bodyHandleB = wheel,
                    .localAnchorA = localAnchor,
                    .localAnchorB = { 0.0f, 0.0f, 0.0f },
                    .localAxisA = spinAxis,
                    .stiffness = axleStiffness,
                    .damping = axleDamping
                    });
            };

        // Wheel on an axle which slides along a hull axis, held by a spring.
        auto createSlidingWheel = [&](const PS_AGONY3D::Vec3& localAnchor, const PS_AGONY3D::Vec3& axis,
            float length, float travel, float preload, float stiffness, float damping, float radius)
            {
                const PS_AGONY3D::Vec3 wheelPosition = localAnchor + axis * length;

                const auto carrier = objects.createBodyH({
                    .position = position + wheelPosition,
                    .mass = carrierMass,
                    .inertia = PS_AGONY3D::PhysicsGeometry::calculateSphereInertia(carrierMass, radius, PS_AGONY3D::Vec3(0.0f))
                    });
                const auto wheel = createWheel(wheelPosition, radius);
                if (!carrier || !wheel) return;

                constraints.createPrismaticJoint({
                    .bodyHandleA = *hull,
                    .bodyHandleB = *carrier,
                    .localAnchorA = localAnchor,
                    .localAnchorB = { 0.0f, 0.0f, 0.0f },
                    .localAxisA = axis,
                    .stiffness = prismaticStiffness,
                    .damping = prismaticDamping,
                    .lowerLimit = length - travel,
                    .upperLimit = length + travel,
                    .enableLimit = true
                    });
                constraints.createSpring({
                    .bodyHandleA = *hull,
                    .bodyHandleB = *carrier,
                    .localAnchorA = localAnchor,
                    .localAnchorB = { 0.0f, 0.0f, 0.0f },
                    .restLength = length + preload,
                    .stiffness = stiffness,
                    .damping = damping
                    });
                createAxle(*carrier, *wheel, { 0.0f, 0.0f, 0.0f });
            };

        auto createTrack = [&](float trackZ)
            {
                // Driven sprocket.
                const PS_AGONY3D::Vec3 sprocketPosition{ -endWheelX, endLocalY, trackZ };
                const auto sprocket = createWheel(sprocketPosition, endWheelRadius);
                if (!sprocket) return;

                createAxle(*hull, *sprocket, sprocketPosition);
                constraints.createMotor({
                    .bodyHandleA = *hull,
                    .bodyHandleB = *sprocket,
                    .localAxisA = spinAxis,
                    .targetSpeed = -driveSpeed / beltRadius(endWheelRadius),
                    .maxTorque = driveTorque
                    });

                // Idler tensioner.
                createSlidingWheel({ endWheelX - tensionerLength, endLocalY, trackZ }, { 1.0f, 0.0f, 0.0f },
                    tensionerLength, tensionerTravel, tensionerPreload, tensionerStiffness, tensionerDamping, endWheelRadius);

                // Road wheel suspension.
                for (int i = 0; i < roadWheelCount; i++)
                {
                    const float localX = firstRoadWheelX + roadWheelSpacing * static_cast<float>(i);

                    createSlidingWheel({ localX, -hullHeight * 0.5f, trackZ }, { 0.0f, -1.0f, 0.0f },
                        suspensionDrop, suspensionTravel, suspensionPreload, suspensionStiffness, suspensionDamping, roadWheelRadius);
                }

                // Return rollers.
                for (int i = 0; i < rollerCount; i++)
                {
                    const float localX = rollerSpacing * (static_cast<float>(i) - 0.5f * static_cast<float>(rollerCount - 1));
                    const PS_AGONY3D::Vec3 rollerPosition{ localX, rollerLocalY, trackZ };

                    const auto roller = createWheel(rollerPosition, rollerRadius);
                    if (!roller) return;

                    createAxle(*hull, *roller, rollerPosition);
                }

                std::vector<PS_AGONY3D::Handle> links(linkCount);
                std::vector<float> halfChords(linkCount);

                for (int i = 0; i < linkCount; i++)
                {
                    const PS_AGONY3D::Vec3 start = pathPoint(perimeter * static_cast<float>(i) / static_cast<float>(linkCount));
                    const PS_AGONY3D::Vec3 end = pathPoint(perimeter * static_cast<float>((i + 1) % linkCount) / static_cast<float>(linkCount));
                    const float deltaX = end.x - start.x;
                    const float deltaY = end.y - start.y;
                    const float chord = std::sqrt(deltaX * deltaX + deltaY * deltaY);
                    const float halfAngle = 0.5f * std::atan2(deltaY, deltaX);
                    halfChords[i] = 0.5f * chord;

                    const PS_AGONY3D::Vec3 plateSize{ chord - linkGap, linkHeight, linkWidth };

                    const auto link = objects.createBodyH({
                        .position = position + (start + end) * 0.5f + PS_AGONY3D::Vec3(0.0f, 0.0f, trackZ),
                        .rotation = PS_AGONY3D::Quat(std::cos(halfAngle), 0.0f, 0.0f, std::sin(halfAngle)),
                        .mass = linkMass,
                        .inertia = PS_AGONY3D::PhysicsGeometry::calculateBoxInertia(linkMass, plateSize.x, plateSize.y, plateSize.z, PS_AGONY3D::Vec3(0.0f))
                        });
                    if (!link) return;
                    links[i] = *link;

                    objects.createBoxCollider({
                        .base = { .bodyHandle = *link, .materialIndex = linkMaterial },
                        .size = plateSize
                        });

                    // Local +y points inside the loop.
                    for (const float side : { -hornOffset, hornOffset })
                    {
                        objects.createBoxCollider({
                            .base = {
                                .bodyHandle = *link,
                                .localOffset = { 0.0f, (linkHeight + hornHeight) * 0.5f, side },
                                .materialIndex = linkMaterial
                            },
                            .size = { plateSize.x * 0.25f, hornHeight, hornThickness }
                            });
                    }
                }

                for (int i = 0; i < linkCount; i++)
                {
                    const int next = (i + 1) % linkCount;
                    constraints.createRevoluteJoint({
                        .bodyHandleA = links[i],
                        .bodyHandleB = links[next],
                        .localAnchorA = { halfChords[i], 0.0f, 0.0f },
                        .localAnchorB = { -halfChords[next], 0.0f, 0.0f },
                        .localAxisA = spinAxis,
                        .stiffness = trackJointStiffness,
                        .damping = trackJointDamping
                        });
                }
            };

        createTrack(-trackOffset);
        createTrack(trackOffset);
    }
}
