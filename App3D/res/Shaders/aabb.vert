#version 460 core

layout (location = 1) in vec3 boundsMin;
layout (location = 2) in vec3 boundsMax;

uniform mat4 viewProjectionMatrix;

// Corner bits: x = 1, y = 2, z = 4.
const int EDGE_CORNERS[24] = int[24](0, 1, 2, 3, 4, 5, 6, 7, 0, 2, 1, 3, 4, 6, 5, 7, 0, 4, 1, 5, 2, 6, 3, 7);

void main()
{
    int corner = EDGE_CORNERS[gl_VertexID];
    vec3 select = vec3(corner & 1, (corner >> 1) & 1, (corner >> 2) & 1);
    gl_Position = viewProjectionMatrix * vec4(mix(boundsMin, boundsMax, select), 1.0);
}
