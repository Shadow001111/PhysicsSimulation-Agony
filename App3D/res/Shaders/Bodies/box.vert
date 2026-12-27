#version 460 core

layout (location = 1) in vec3 instancePosition;
layout (location = 2) in vec3 instanceHalfSize;
layout (location = 3) in vec4 instanceRotation;
layout (location = 4) in uint instanceColor;
layout (location = 5) in uint instanceId;

out vec3 localPosition;
out flat vec3 localNormal;
out flat vec3 normal;
out flat vec3 color;
out flat uint fragIdOut;

uniform mat4 viewProjectionMatrix;

vec3 rotate(vec4 q, vec3 v)
{
    return v + 2.0 * cross(q.xyz, cross(q.xyz, v) + q.w * v);
}

void main()
{
    // 6 faces of 2 triangles, generated from the vertex id.
    const vec2 corners[6] = vec2[](vec2(-1, -1), vec2(1, -1), vec2(1, 1), vec2(-1, -1), vec2(1, 1), vec2(-1, 1));
    int face = gl_VertexID / 6;
    int axis = face >> 1;
    float side = (face & 1) == 0 ? 1.0 : -1.0;

    vec3 unit = vec3(0.0);
    unit[axis] = side;
    localNormal = unit;

    vec2 corner = corners[gl_VertexID % 6];
    if (side < 0.0)
    {
        corner.x = -corner.x;
    }
    unit[(axis + 1) % 3] = corner.x;
    unit[(axis + 2) % 3] = corner.y;

    localPosition = unit * instanceHalfSize;
    normal = rotate(instanceRotation, localNormal);
    gl_Position = viewProjectionMatrix * vec4(instancePosition + rotate(instanceRotation, localPosition), 1.0);

    color = vec3((instanceColor >> 16) & 0xFFu, (instanceColor >> 8) & 0xFFu, instanceColor & 0xFFu) / 255.0;
    fragIdOut = instanceId;
}
