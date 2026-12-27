#version 460 core

// Indices match ConstraintType. p is in [-1, 1].
float springShape(vec2 p)
{
    float wave = abs(fract(p.x * 1.25) - 0.5) * 4.0 - 1.0;
    float d = abs(p.y - 0.5 * wave) * 0.371 - 0.1;
    return max(d, abs(p.x) - 0.8);
}

float iconDistance(uint index, vec2 p)
{
    switch (index)
    {
        case 0u: return springShape(p);
        default: return 1.0;
    }
}
