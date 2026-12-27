#version 460 core

in vec3 localPosition;
in flat vec3 localNormal;
in flat vec3 normal;
in flat vec3 color;
in flat uint fragIdOut;

layout(location = 0) out vec4 fragColor;
layout(location = 1) out uint fragId;

uniform vec3 lightDirection;

const float TILING = 1.0;

void main()
{
    // Checkerboard on the two axes of the face.
    ivec3 cell = ivec3(floor(localPosition * TILING * (1.0 - abs(localNormal))));
    float shade = 0.8 + 0.2 * float((cell.x + cell.y + cell.z) & 1);
    float light = 0.5 + 0.5 * max(dot(normal, lightDirection), 0.0);

    fragColor = vec4(color * shade * light, 1.0);
    fragId = fragIdOut;
}
