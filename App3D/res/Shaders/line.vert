#version 460 core

layout (location = 1) in vec3 inPosition;
layout (location = 2) in uint inColor; // Packed 0xRRGGBB.

uniform mat4 viewProjectionMatrix;

out vec4 passColor;

vec3 unpackColor(uint packed_)
{
    return vec3((packed_ >> 16) & 0xFFu, (packed_ >> 8) & 0xFFu, packed_ & 0xFFu) / 255.0;
}

void main()
{
    gl_Position = viewProjectionMatrix * vec4(inPosition, 1.0);
    passColor = vec4(unpackColor(inColor), 1.0);
}
