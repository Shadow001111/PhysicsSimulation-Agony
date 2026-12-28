#version 460 core

in vec3 localPosition;
in flat vec4 rotation;
in flat vec3 color;
in flat uint fragIdOut;

layout(location = 0) out vec4 fragColor;
layout(location = 1) out uint fragId;

uniform vec3 lightDirection;

const float TILING = 1.0;

vec3 rotate(vec4 q, vec3 v)
{
    return v + 2.0 * cross(q.xyz, cross(q.xyz, v) + q.w * v);
}

void main()
{
    // Flat face normal from screen-space derivatives, so vertices are not duplicated per face.
    vec3 localNormal = normalize(cross(dFdx(localPosition), dFdy(localPosition)));

    // Checkerboard on the two axes closest to the face.
    vec3 absolute = abs(localNormal);
    vec3 mask = vec3(1.0);
    if (absolute.x >= absolute.y && absolute.x >= absolute.z) mask.x = 0.0;
    else if (absolute.y >= absolute.z) mask.y = 0.0;
    else mask.z = 0.0;

    ivec3 cell = ivec3(floor(localPosition * TILING * mask));
    float shade = 0.8 + 0.2 * float((cell.x + cell.y + cell.z) & 1);
    float light = 0.2 + 0.8 * max(dot(rotate(rotation, localNormal), lightDirection), 0.0);

    fragColor = vec4(color * shade * light, 1.0);
    fragId = fragIdOut;
}
