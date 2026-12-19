#pragma once
#include "../Shared.h"

namespace Scenes::Prefabs
{
    // Hull center height above flat ground at rest for scale 1. Multiply by scale.
    // Sum of the road wheel axle height, half the hull height and the suspension drop.
    static constexpr float TANK_REST_HEIGHT = 0.725f + 0.6f + 1.6f;

    // Side view tracked vehicle. Forward is +x, the powered sprocket is at the rear and the idler (tensioner) at the front.
    // The bottom row holds sprung road wheels, the top row holds the end wheels and small return rollers.
    // All top row wheels share one top edge, so the upper track run is flat and rests on the rollers.
    // The end wheels sit outside the road wheels and higher, so the track nose slopes up to climb obstacles.
    void load_Tank(PS_AGONY2D::Simulation& simulation,
        float positionX,
        float positionY,
        float rotation,
        float scale = 1.0f)
    {
        auto& objects = simulation.objects();
        auto& constraints = simulation.constraints();

        // Lengths scale linearly, mass by scale squared, stiffness linearly and damping by scale^1.5.
        const float massScale = scale * scale;
        const float stiffnessScale = scale;
        const float dampingScale = scale * std::sqrt(scale);

        constexpr float PI = 3.14159265358979f;
        constexpr float TWO_PI = 2.0f * PI;

        const float hullWidth = 8.0f * scale;
        const float hullHeight = 1.2f * scale;
        const float hullMass = 300.0f * massScale;

        // Road wheels (bottom row).
        constexpr int roadWheelCount = 5;
        const float roadWheelRadius = 0.5f * scale;
        const float roadWheelSpacing = 1.1f * scale;          // Center to center, leaves a gap of 0.1 * scale.
        const float roadWheelMass = 10.0f * massScale;        // Other wheels scale with radius squared.

        // End wheels (top row), smaller than the road wheels.
        const float endWheelRadius = 0.4f * scale;
        const float endWheelX = 3.6f * scale;                 // Distance from the hull center, outside the outermost road wheel.
        const float endWheelRise = 0.9f * scale;              // Height of the end wheel centers above the road wheel axle line.

        // Return rollers (top row), the smallest wheels.
        constexpr int rollerCount = 3;
        const float rollerRadius = 0.2f * scale;
        const float rollerSpacing = 1.6f * scale;             // Stays inside the road wheels' x range.

        // Smaller top row wheels are offset up to share the same top edge.
        const float topEdgeRise = endWheelRise + endWheelRadius;
        const float rollerRise = topEdgeRise - rollerRadius;

        // Track.
        const float linkHeight = 0.2f * scale;
        const float linkGap = 0.05f * scale;                  // Gap between neighbouring links. Must exceed the inner corner overlap on the tightest arc.
        const float linkPitch = 0.24f * scale;                // Target link length.
        const float linkMass = 3.0f * massScale;
        const float beltClearance = 0.02f * scale;            // Gap between the wheel rims and the inner track face.
        const float trackJointStiffness = 3.0e6f * stiffnessScale;
        const float trackJointDamping = 1.0e3f * dampingScale;

        // Link centerline radius around a wheel of the given radius.
        auto beltRadius = [&](float wheelRadius) { return wheelRadius + linkHeight * 0.5f + beltClearance; };

        // Hull bottom edge sits just above the outer face of the upper run.
        const float hullClearance = 0.08f * scale;
        const float suspensionDrop = topEdgeRise + beltClearance + linkHeight + hullClearance;   // Hull bottom edge to road wheel axle.

        const float suspensionStiffness = 25000.0f * stiffnessScale;
        const float suspensionDamping = 900.0f * dampingScale;
        const float suspensionTravel = 0.3f * scale;          // Max travel in both directions. Road wheel tops stay below the rollers when fully compressed.
        const float sliderStiffness = 1.0e6f * stiffnessScale;
        const float sliderDamping = 1.0e3f * dampingScale;

        // Spring rest length exceeds the spawn length, so the road wheel springs carry the hull weight.
        const float suspensionPreload = 0.03f * scale;

        // Sprocket and roller axles are fixed to the hull.
        const float axleStiffness = 3.0e6f * stiffnessScale;
        const float axleDamping = 1.0e3f * dampingScale;

        // Forward is +x, which needs a negative (clockwise) spin.
        const float driveSpeed = 12.0f * std::sqrt(scale);    // Track speed in m/s.
        const float driveTorque = 30000.0f * scale * scale * scale; // Force scales with scale squared, radius with scale.

        // Idler tensioner slides along hull x and keeps the upper run level. The spring is pre-compressed, so it always pushes the idler forward.
        const float tensionerLength = 0.4f * scale;           // Anchor to idler distance at spawn.
        const float tensionerTravel = 0.15f * scale;
        const float tensionerPreload = 0.08f * scale;
        const float tensionerStiffness = 30000.0f * stiffnessScale;
        const float tensionerDamping = 600.0f * dampingScale;

        // Hull local frame with the origin at the hull center.
        const float axleLocalY = -(hullHeight * 0.5f + suspensionDrop);   // Road wheel centers.
        const float endLocalY = axleLocalY + endWheelRise;                // Sprocket and idler centers.
        const float rollerLocalY = axleLocalY + rollerRise;               // Return roller centers.

        // Elasticity is zero everywhere, nothing should bounce on a tank.
        const PS_AGONY2D::MaterialIndex linkMaterial = simulation.createMaterial({       // Rubber cleats, grip ground and wheels.
            .elasticity = 0.0f, .staticFriction = 1.2f, .dynamicFriction = 1.0f });
        const PS_AGONY2D::MaterialIndex wheelMaterial = simulation.createMaterial({      // Grips the track so it can drive it.
            .elasticity = 0.0f, .staticFriction = 0.8f, .dynamicFriction = 0.7f });
        const PS_AGONY2D::MaterialIndex hullMaterial = simulation.createMaterial({       // Slippery, the track slides under it on contact.
            .elasticity = 0.0f, .staticFriction = 0.05f, .dynamicFriction = 0.03f });

        const float cosRotation = std::cos(rotation);
        const float sinRotation = std::sin(rotation);
        auto hullToWorld = [&](float localX, float localY) -> PS_AGONY2D::Vec2 {
            return { positionX + localX * cosRotation - localY * sinRotation,
                     positionY + localX * sinRotation + localY * cosRotation };
            };

        const auto hullIndex = objects.createBox({
            .base.position = { positionX, positionY },
            .base.rotation = rotation,
            .base.mass = hullMass,
            .base.materialIndex = hullMaterial,
            .size = { hullWidth, hullHeight }
            });
        if (!hullIndex) return;
        const PS_AGONY2D::Handle hull = objects.getBodyHandle(*hullIndex);

        // Mass scales with the squared radius ratio to the road wheel.
        auto createWheel = [&](float localX, float localY, float radius) -> std::optional<PS_AGONY2D::Handle>
            {
                const float ratio = radius / roadWheelRadius;
                const auto wheelIndex = objects.createCircle({
                    .base.position = hullToWorld(localX, localY),
                    .base.rotation = rotation,
                    .base.mass = roadWheelMass * ratio * ratio,
                    .base.materialIndex = wheelMaterial,
                    .radius = radius
                    });
                if (!wheelIndex) return std::nullopt;
                return objects.getBodyHandle(*wheelIndex);
            };

        // Sprocket at the rear: fixed axle and driven by a motor.
        const float sprocketX = -endWheelX;
        {
            const auto wheel = createWheel(sprocketX, endLocalY, endWheelRadius);
            if (!wheel) return;

            constraints.createRevoluteJoint({
                .bodyHandleA = hull,
                .bodyHandleB = *wheel,
                .localAnchorA = { sprocketX, endLocalY },
                .localAnchorB = { 0.0f, 0.0f },
                .stiffness = axleStiffness,
                .damping = axleDamping
                });
            constraints.createMotor({
                .bodyHandle = *wheel,
                .targetSpeed = -driveSpeed / beltRadius(endWheelRadius),
                .maxTorque = driveTorque
                });
        }

        // Idler at the front: horizontal slider plus a pre-compressed spring as the track tensioner.
        const float idlerX = endWheelX;
        {
            const auto wheel = createWheel(idlerX, endLocalY, endWheelRadius);
            if (!wheel) return;

            const float tensionerX = idlerX - tensionerLength;
            constraints.createSpring({
                .bodyHandleA = hull,
                .bodyHandleB = *wheel,
                .localAnchorA = { tensionerX, endLocalY },
                .localAnchorB = { 0.0f, 0.0f },
                .restLength = tensionerLength + tensionerPreload,
                .stiffness = tensionerStiffness,
                .damping = tensionerDamping
                });
            constraints.createSliderJoint({
                .bodyHandleA = hull,
                .bodyHandleB = *wheel,
                .localAnchorA = { tensionerX, endLocalY },
                .localAnchorB = { 0.0f, 0.0f },
                .localAxisA = { 1.0f, 0.0f },
                .stiffness = sliderStiffness,
                .damping = sliderDamping,
                .lowerLimit = tensionerLength - tensionerTravel,
                .upperLimit = tensionerLength + tensionerTravel,
                .enableLimit = true
                });
        }

        // Road wheels in the bottom row with independent vertical suspension.
        const float firstRoadWheelX = -0.5f * roadWheelSpacing * static_cast<float>(roadWheelCount - 1);
        for (int i = 0; i < roadWheelCount; i++)
        {
            const float localX = firstRoadWheelX + roadWheelSpacing * static_cast<float>(i);
            const float anchorY = -hullHeight * 0.5f;

            const auto wheel = createWheel(localX, axleLocalY, roadWheelRadius);
            if (!wheel) return;

            constraints.createSpring({
                .bodyHandleA = hull,
                .bodyHandleB = *wheel,
                .localAnchorA = { localX, anchorY },
                .localAnchorB = { 0.0f, 0.0f },
                .restLength = suspensionDrop + suspensionPreload,
                .stiffness = suspensionStiffness,
                .damping = suspensionDamping
                });

            constraints.createSliderJoint({
                .bodyHandleA = hull,
                .bodyHandleB = *wheel,
                .localAnchorA = { localX, anchorY },
                .localAnchorB = { 0.0f, 0.0f },
                .localAxisA = { 0.0f, -1.0f },
                .stiffness = sliderStiffness,
                .damping = sliderDamping,
                .lowerLimit = suspensionDrop - suspensionTravel,
                .upperLimit = suspensionDrop + suspensionTravel,
                .enableLimit = true
                });
        }

        // Return rollers in the top row spin freely on fixed axles.
        for (int i = 0; i < rollerCount; i++)
        {
            const float localX = rollerSpacing * (static_cast<float>(i) - 0.5f * static_cast<float>(rollerCount - 1));

            const auto wheel = createWheel(localX, rollerLocalY, rollerRadius);
            if (!wheel) return;

            constraints.createRevoluteJoint({
                .bodyHandleA = hull,
                .bodyHandleB = *wheel,
                .localAnchorA = { localX, rollerLocalY },
                .localAnchorB = { 0.0f, 0.0f },
                .stiffness = axleStiffness,
                .damping = axleDamping
                });
        }

        // The track wraps only the outer road wheels and the two end wheels.
        // The middle road wheels and the rollers touch the straight runs.
        // The path is the convex loop around those four circles, counter-clockwise from the bottom run.
        struct BeltCircle { float x, y, radius; };

        // Rear road wheel, front road wheel, idler, sprocket.
        const BeltCircle beltCircles[4] = {
            { firstRoadWheelX,  axleLocalY, beltRadius(roadWheelRadius) },
            { -firstRoadWheelX, axleLocalY, beltRadius(roadWheelRadius) },
            { idlerX,           endLocalY,  beltRadius(endWheelRadius) },
            { sprocketX,        endLocalY,  beltRadius(endWheelRadius) }
        };

        // External tangent between circle i and circle i + 1 with the loop interior on the left of travel.
        // The tangent angle is the outward normal angle of that line, also the angle of its tangent points on both circles.
        // Derived from (centerTo - centerFrom) . normal = radiusFrom - radiusTo.
        float tangentAngle[4];
        float tangentLength[4];
        for (int i = 0; i < 4; i++)
        {
            const BeltCircle& from = beltCircles[i];
            const BeltCircle& to = beltCircles[(i + 1) % 4];
            const float dx = to.x - from.x;
            const float dy = to.y - from.y;
            const float distance = std::sqrt(dx * dx + dy * dy);
            const float radiusDifference = from.radius - to.radius;
            tangentAngle[i] = std::atan2(dy, dx) - std::acos(radiusDifference / distance);
            tangentLength[i] = std::sqrt(distance * distance - radiusDifference * radiusDifference);
        }

        // Path of alternating segments: line 0, arc 1, line 1, arc 2, line 2, arc 3, line 3, arc 0.
        struct PathSegment
        {
            bool isArc;
            float x, y;         // Line start point or arc center.
            float dirX, dirY;   // Line unit direction.
            float radius;       // Arc radius.
            float startAngle;   // Arc start angle, increasing is counter-clockwise.
            float length;
        };
        std::vector<PathSegment> path;
        path.reserve(8);

        auto addLine = [&](int i)
            {
                const BeltCircle& from = beltCircles[i];
                PathSegment segment{};
                segment.isArc = false;
                segment.x = from.x + from.radius * std::cos(tangentAngle[i]);
                segment.y = from.y + from.radius * std::sin(tangentAngle[i]);
                segment.dirX = -std::sin(tangentAngle[i]);
                segment.dirY = std::cos(tangentAngle[i]);
                segment.length = tangentLength[i];
                path.push_back(segment);
            };
        auto addArc = [&](int i)
            {
                const BeltCircle& circle = beltCircles[i];
                const float startAngle = tangentAngle[(i + 3) % 4];
                float sweep = tangentAngle[i] - startAngle;
                while (sweep < 0.0f) sweep += TWO_PI;
                while (sweep >= TWO_PI) sweep -= TWO_PI;

                PathSegment segment{};
                segment.isArc = true;
                segment.x = circle.x;
                segment.y = circle.y;
                segment.radius = circle.radius;
                segment.startAngle = startAngle;
                segment.length = circle.radius * sweep;
                path.push_back(segment);
            };

        addLine(0); addArc(1);
        addLine(1); addArc(2);
        addLine(2); addArc(3);
        addLine(3); addArc(0);

        float perimeter = 0.0f;
        for (const PathSegment& segment : path)
            perimeter += segment.length;

        // Point on the path at the given distance from the start.
        auto pathPoint = [&](float distance) -> PS_AGONY2D::Vec2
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
                        return { segment.x + segment.radius * std::cos(angle), segment.y + segment.radius * std::sin(angle) };
                    }
                    return { segment.x + segment.dirX * distance, segment.y + segment.dirY * distance };
                }
                return { 0.0f, 0.0f };
            };

        const int linkCount = static_cast<int>(perimeter / linkPitch + 0.5f);

        // Pivot i joins link i - 1 and link i. Link i spans pivot i to pivot i + 1.
        std::vector<PS_AGONY2D::Vec2> pivots(linkCount);
        for (int i = 0; i < linkCount; i++)
            pivots[i] = pathPoint(perimeter * static_cast<float>(i) / static_cast<float>(linkCount));

        std::vector<PS_AGONY2D::Handle> links(linkCount);
        std::vector<float> halfChord(linkCount);
        for (int i = 0; i < linkCount; i++)
        {
            const PS_AGONY2D::Vec2 start = pivots[i];
            const PS_AGONY2D::Vec2 end = pivots[(i + 1) % linkCount];
            const float dx = end.x - start.x;
            const float dy = end.y - start.y;
            const float chord = std::sqrt(dx * dx + dy * dy);
            halfChord[i] = 0.5f * chord;

            const auto linkIndex = objects.createBox({
                .base.position = hullToWorld(0.5f * (start.x + end.x), 0.5f * (start.y + end.y)),
                .base.rotation = rotation + std::atan2(dy, dx),
                .base.mass = linkMass,
                .base.materialIndex = linkMaterial,
                .size = { chord - linkGap, linkHeight }
                });
            if (!linkIndex) return;
            links[i] = objects.getBodyHandle(*linkIndex);
        }

        // Anchors sit at the chord ends, slightly outside the box edges (by half of 'linkGap').
        for (int i = 0; i < linkCount; i++)
        {
            const int next = (i + 1) % linkCount;
            constraints.createRevoluteJoint({
                .bodyHandleA = links[i],
                .bodyHandleB = links[next],
                .localAnchorA = { +halfChord[i], 0.0f },
                .localAnchorB = { -halfChord[next], 0.0f },
                .stiffness = trackJointStiffness,
                .damping = trackJointDamping
                });
        }
    }
}