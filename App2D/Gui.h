#pragma once

#include "PS_AGONY2D/Simulation.h"
#include "Common/MemoryUsageTracking.h"
#include "Render/FrameContext.h"

struct DebugData
{
    float smoothedDelta = 0.0f; // Seconds.
    float deltaTime = 0.0f; // Seconds.

    PS_AGONY2D::Simulation::DebugData simulationDebugData;
};

void renderGUI(
    PS_AGONY2D::Simulation& simulation,
    PS_AGONY_RENDER::RendererList& renderers,
    PS_AGONY_RENDER::RenderOptions& renderOptions,
    const DebugData& debugData,
    const PS_AGONY2D::MemoryUsageTracking& memoryTracking
);
