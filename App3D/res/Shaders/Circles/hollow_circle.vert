#version 460 core

layout (location = 1) in vec3 instancePosition;
layout (location = 2) in vec2 instanceRadiuses;
layout (location = 3) in uint instanceColor;

out vec2 uv;
out flat vec3 color;
out flat float innerRadius;

uniform mat4 viewProjectionMatrix;
uniform vec3 cameraRight;
uniform vec3 cameraUp;

vec3 unpackColor(uint packed_)
{
    return vec3((packed_ >> 16) & 0xFFu, (packed_ >> 8) & 0xFFu, packed_ & 0xFFu) / 255.0;
}

void main()
{
    uv = vec2(gl_VertexID & 1, gl_VertexID >> 1) * 2.0 - 1.0;
    vec3 worldPosition = instancePosition + (cameraRight * uv.x + cameraUp * uv.y) * instanceRadiuses.x;
    gl_Position = viewProjectionMatrix * vec4(worldPosition, 1.0);
    color = unpackColor(instanceColor);
    innerRadius = instanceRadiuses.y / instanceRadiuses.x;
}
