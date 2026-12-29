#version 460 core

in vec3 viewRay;
in flat vec3 centerView;
in flat vec3 axisView;
in flat float radius;
in flat float halfLength;
in flat vec4 rotation;
in flat vec3 color;
in flat uint fragIdOut;

layout(location = 0) out vec4 fragColor;
layout(location = 1) out uint fragId;

// Reversed-Z: the surface is never closer than the rasterized quad, so early depth test stays valid.
layout(depth_less) out float gl_FragDepth;

uniform mat4 view;
uniform float nearPlane;
vec3 shadeBody(vec3 albedo, vec3 normal, int parity);

const float NO_HIT = 1e30;

float intersectSphere(vec3 center, float raySquared)
{
    vec3 miss = cross(viewRay, center);
    float discriminant = raySquared * radius * radius - dot(miss, miss);
    return discriminant < 0.0 ? NO_HIT : (dot(viewRay, center) - sqrt(discriminant)) / raySquared;
}

// Side of the cylinder between the two end spheres.
float intersectSide(float raySquared)
{
    vec3 toEye = -centerView;
    float rayAlong = dot(viewRay, axisView);
    float eyeAlong = dot(toEye, axisView);

    vec3 raySide = viewRay - axisView * rayAlong;
    vec3 eyeSide = toEye - axisView * eyeAlong;

    float a = dot(raySide, raySide);
    if (a <= 1e-8 * raySquared) return NO_HIT;

    float b = dot(raySide, eyeSide);
    float discriminant = b * b - a * (dot(eyeSide, eyeSide) - radius * radius);
    if (discriminant < 0.0) return NO_HIT;

    float depth = (-b - sqrt(discriminant)) / a;
    return abs(eyeAlong + rayAlong * depth) <= halfLength ? depth : NO_HIT;
}

void main()
{
    // The ray has a forward component of 1, so the hit parameter is the view depth.
    float raySquared = dot(viewRay, viewRay);
    float depth = min(intersectSide(raySquared), min(
        intersectSphere(centerView - axisView * halfLength, raySquared),
        intersectSphere(centerView + axisView * halfLength, raySquared)));
    if (depth >= NO_HIT || depth < nearPlane) discard;

    vec3 offset = depth * viewRay - centerView;
    float along = dot(offset, axisView);

    // Row vector multiplication applies the inverse rotation of the view matrix.
    vec3 normal = ((offset - axisView * clamp(along, -halfLength, halfLength)) / radius) * mat3(view);

    vec3 axis = -rotation.xyz;
    vec3 localNormal = normal + 2.0 * cross(axis, cross(axis, normal) + rotation.w * normal);

    // Alternate octants to show rotation.
    int parity = int(localNormal.x > 0.0) ^ int(along > 0.0) ^ int(localNormal.z > 0.0);

    fragColor = vec4(shadeBody(color, normal, parity), 1.0);
    fragId = fragIdOut;
    gl_FragDepth = nearPlane / depth;
}
