#version 460 core

layout (location = 1) in vec3 instancePosition;
layout (location = 2) in uint instanceColor;
layout (location = 3) in uint instanceIcon;

out vec2 uv;
out flat vec3 color;
out flat uint icon;

uniform mat4 viewProjectionMatrix;
uniform vec3 cameraRight;
uniform vec3 cameraUp;
uniform float iconHalfSize; // World units.

vec3 unpackColor(uint packed_)
{
    return vec3((packed_ >> 16) & 0xFFu, (packed_ >> 8) & 0xFFu, packed_ & 0xFFu) / 255.0;
}

void main()
{
    uv = vec2(gl_VertexID & 1, gl_VertexID >> 1) * 2.0 - 1.0;
    vec3 worldPosition = instancePosition + (cameraRight * uv.x + cameraUp * uv.y) * iconHalfSize;
    gl_Position = viewProjectionMatrix * vec4(worldPosition, 1.0);
    color = unpackColor(instanceColor);
    icon = instanceIcon;
}
