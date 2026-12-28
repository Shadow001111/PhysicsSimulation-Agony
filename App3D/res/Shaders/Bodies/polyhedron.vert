#version 460 core

layout (location = 1) in vec3 vertexPosition;

struct Instance
{
    float positionX, positionY, positionZ;
    float rotationX, rotationY, rotationZ, rotationW;
    uint color;
    uint id;
    uint firstTriangle;
};

layout (std430, binding = 0) readonly buffer Instances
{
    Instance instances[];
};

out vec3 localPosition;
out flat vec4 rotation;
out flat vec3 color;
out flat uint fragIdOut;
out flat uint firstTriangle;

uniform mat4 viewProjectionMatrix;

vec3 rotate(vec4 q, vec3 v)
{
    return v + 2.0 * cross(q.xyz, cross(q.xyz, v) + q.w * v);
}

void main()
{
    // One indirect draw per instance.
    Instance instance = instances[gl_DrawID];
    vec3 instancePosition = vec3(instance.positionX, instance.positionY, instance.positionZ);

    localPosition = vertexPosition;
    rotation = vec4(instance.rotationX, instance.rotationY, instance.rotationZ, instance.rotationW);
    gl_Position = viewProjectionMatrix * vec4(instancePosition + rotate(rotation, vertexPosition), 1.0);

    color = vec3((instance.color >> 16) & 0xFFu, (instance.color >> 8) & 0xFFu, instance.color & 0xFFu) / 255.0;
    fragIdOut = instance.id;
    firstTriangle = instance.firstTriangle;
}
