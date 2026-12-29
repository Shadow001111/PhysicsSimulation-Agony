#version 460 core

layout (location = 1) in vec4 instancePositionRadius;
layout (location = 2) in vec4 instanceRotation;
layout (location = 3) in float instanceHalfLength;
layout (location = 4) in uint instanceColor;
layout (location = 5) in uint instanceId;

out vec3 viewRay;
out flat vec3 centerView;
out flat vec3 axisView;
out flat float radius;
out flat float halfLength;
out flat vec4 rotation;
out flat vec3 color;
out flat uint fragIdOut;

uniform mat4 view;
uniform vec2 projectionScale;
uniform float nearPlane;

vec3 unpackColor(uint packed_)
{
    return vec3((packed_ >> 16) & 0xFFu, (packed_ >> 8) & 0xFFu, packed_ & 0xFFu) / 255.0;
}

// Slopes of the two tangents from the eye to a circle at (offset, depth). The circle must be in front.
vec2 tangentSlopes(float offset, float depth, float circleRadius)
{
    float tangent = sqrt(offset * offset + depth * depth - circleRadius * circleRadius);
    return vec2(
        (offset * tangent - circleRadius * depth) / (depth * tangent + circleRadius * offset),
        (offset * tangent + circleRadius * depth) / (depth * tangent - circleRadius * offset));
}

void main()
{
    centerView = (view * vec4(instancePositionRadius.xyz, 1.0)).xyz;
    radius = instancePositionRadius.w;
    halfLength = instanceHalfLength;
    rotation = instanceRotation;
    color = unpackColor(instanceColor);
    fragIdOut = instanceId;

    vec3 localAxis = vec3(0.0, 1.0, 0.0);
    vec3 worldAxis = localAxis + 2.0 * cross(rotation.xyz, cross(rotation.xyz, localAxis) + rotation.w * localAxis);
    axisView = mat3(view) * worldAxis;

    vec3 ends[2] = vec3[2](centerView - axisView * halfLength, centerView + axisView * halfLength);
    float nearest = min(-ends[0].z, -ends[1].z);
    float farthest = max(-ends[0].z, -ends[1].z);
    if (farthest + radius <= nearPlane)
    {
        viewRay = vec3(0.0);
        gl_Position = vec4(-2.0, -2.0, 0.0, 1.0);
        return;
    }

    // Full screen when the capsule crosses the near plane, otherwise the bounds of both end spheres.
    vec2 boundsMin = vec2(-1.0);
    vec2 boundsMax = vec2(1.0);
    float front = nearPlane;
    if (nearest - radius > nearPlane)
    {
        boundsMin = vec2(1e30);
        boundsMax = vec2(-1e30);
        for (int i = 0; i < 2; i++)
        {
            vec2 slopesX = tangentSlopes(ends[i].x, -ends[i].z, radius);
            vec2 slopesY = tangentSlopes(ends[i].y, -ends[i].z, radius);
            boundsMin = min(boundsMin, vec2(slopesX.x, slopesY.x) * projectionScale);
            boundsMax = max(boundsMax, vec2(slopesX.y, slopesY.y) * projectionScale);
        }
        front = nearest - radius;
    }

    vec2 corner = vec2(gl_VertexID & 1, gl_VertexID >> 1);
    vec2 screenPosition = mix(boundsMin, boundsMax, corner);
    viewRay = vec3(screenPosition / projectionScale, -1.0);
    gl_Position = vec4(screenPosition, nearPlane / front, 1.0);
}
