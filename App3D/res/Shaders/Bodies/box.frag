#version 460 core

in vec3 localPosition;
in flat vec3 localNormal;
in flat vec3 normal;
in flat vec3 color;
in flat uint fragIdOut;

layout(location = 0) out vec4 fragColor;
layout(location = 1) out uint fragId;

vec3 shadeBody(vec3 albedo, vec3 normal, int parity);

const float TILING = 1.0;

void main()
{
    // Checkerboard on the two axes of the face.
    ivec3 cell = ivec3(floor(localPosition * TILING * (1.0 - abs(localNormal))));
    int parity = (cell.x + cell.y + cell.z) & 1;

    fragColor = vec4(shadeBody(color, normal, parity), 1.0);
    fragId = fragIdOut;
}
