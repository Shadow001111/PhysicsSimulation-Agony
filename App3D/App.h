#pragma once
#include "LaunchConfig.h"

#include "Render/DebugOverlay.h"
#include "Render/DebugRenderer.h"

#include "PS_AGONY3D/Simulation.h"
#include "Render/DebugRenderer.h"

struct GLFWwindow;

// Mode specific logic of a windowed application.
class AppMode
{
public:
    virtual ~AppMode() = default;

    virtual void setup(PS_AGONY3D::Simulation& simulation, PS_AGONY3D::Camera3D& camera, PS_AGONY_RENDER::RenderOptions& renderOptions) = 0;
    virtual void update(GLFWwindow* window, PS_AGONY3D::Simulation& simulation, PS_AGONY3D::Camera3D& camera, PS_AGONY3D::Real deltaTime) = 0;
    virtual void drawUI(PS_AGONY3D::Simulation& simulation) = 0;
    virtual void renderPreview(PS_AGONY_RENDER::DebugOverlay& overlay) = 0;
};

int runApp(const LaunchConfig& launchConfig, AppMode& mode, const char* title);
