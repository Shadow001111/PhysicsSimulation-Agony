#version 460 core

uniform vec3 lightDirection;
uniform float lightingStrength;

// Normal is in world space, parity selects the checker cell.
vec3 shadeBody(vec3 albedo, vec3 normal, int parity)
{
    float shade = 0.8 + 0.2 * float(parity);
    float light = 1.0 - lightingStrength * (1.0 - max(dot(normal, lightDirection), 0.0));
    return albedo * shade * light;
}
