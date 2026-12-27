#version 460 core

in vec2 uv;
in flat vec3 color;
in flat float innerRadius;

out vec4 fragColor;

void main()
{
    float distanceSquared = dot(uv, uv);
    if (distanceSquared > 1.0 || distanceSquared < innerRadius * innerRadius) discard;
    fragColor = vec4(color, 1.0);
}
