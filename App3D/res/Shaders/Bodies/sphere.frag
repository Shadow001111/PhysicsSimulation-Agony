#version 460 core

in vec3 viewRay;
in flat vec3 centerView;
in flat float radius;
in flat vec4 rotation;
in flat vec3 color;
in flat uint fragIdOut;

layout(location = 0) out vec4 fragColor;
layout(location = 1) out uint fragId;

// Reversed-Z: the surface is never closer than the rasterized quad, so early depth test stays valid.
layout(depth_less) out float gl_FragDepth;

uniform mat4 view;
uniform float nearPlane;
uniform vec3 lightDirection;

void main()
{
    float raySquared = dot(viewRay, viewRay);
    vec3 miss = cross(viewRay, centerView);
    float discriminant = raySquared * radius * radius - dot(miss, miss);
    if (discriminant < 0.0) discard;

    // The ray has a forward component of 1, so the hit parameter is the view depth.
    float depth = (dot(viewRay, centerView) - sqrt(discriminant)) / raySquared;
    if (depth < nearPlane) discard;

    // Row vector multiplication applies the inverse rotation of the view matrix.
    vec3 normal = ((depth * viewRay - centerView) / radius) * mat3(view);

    vec3 axis = -rotation.xyz;
    vec3 localNormal = normal + 2.0 * cross(axis, cross(axis, normal) + rotation.w * normal);

    // Alternate octants to show rotation.
    int parity = int(localNormal.x > 0.0) ^ int(localNormal.y > 0.0) ^ int(localNormal.z > 0.0);
    float shade = 0.8 + 0.2 * float(parity);
    float light = 0.2 + 0.8 * max(dot(normal, lightDirection), 0.0);

    fragColor = vec4(color * shade * light, 1.0);
    fragId = fragIdOut;
    gl_FragDepth = nearPlane / depth;
}
