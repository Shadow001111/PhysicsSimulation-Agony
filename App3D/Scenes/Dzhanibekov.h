#pragma once
#include "Shared.h"

namespace Scenes
{
    void load_Dzhanibekov(PS_AGONY3D::SimulationAPIs simulation)
    {
        auto& objects = simulation.objects;
        auto& materials = simulation.materials;

        PS_AGONY3D::MaterialIndex materialIndex = materials.create({
            .elasticity = 0.5f, .staticFriction = 0.5f, .dynamicFriction = 0.4f });

        // Compound T-handle centered near the default camera target.
        auto bodyHandle = objects.createBodyH({
            .position = { 0.0f, 25.0f, 0.0f },
            .angularVelocity = { 0.25f, 18.0f, 0.0f },
            .mass = 3.0f,
            .inertia = { 1.0f, 1.0f, 1.0f },
            .materialIndex = materialIndex
            });

        if (!bodyHandle)
            return;

        // Crossbar along X (largest inertia around Z, smallest around X, intermediate around Y).
        objects.createBoxCollider({
            .base.bodyHandle = *bodyHandle,
            .base.localOffset = { 0.0f, 2.0f, 0.0f },
            .base.materialIndex = materialIndex,
            .size = { 14.0f, 2.0f, 2.0f }
            });

        // Stem along Y.
        objects.createBoxCollider({
            .base.bodyHandle = *bodyHandle,
            .base.localOffset = { 0.0f, -3.0f, 0.0f },
            .base.materialIndex = materialIndex,
            .size = { 2.0f, 8.0f, 2.0f }
            });

        objects.recomputeBodyInertia(*bodyHandle);
    }
}