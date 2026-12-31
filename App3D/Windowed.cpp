#include "Windowed.h"
#include "App.h"
#include "Scenes.h"

#include "Editor/Editor.h"

namespace
{
    class EditorMode final : public AppMode
    {
    public:
        void setup(PS_AGONY3D::Simulation& simulation, PS_AGONY3D::Camera3D&, PS_AGONY_RENDER::RenderOptions&) override
        {
            loadScene(simulation.apis(), PICKED_SCENE);
        }

        void update(GLFWwindow* window, PS_AGONY3D::Simulation& simulation, PS_AGONY3D::Camera3D& camera, PS_AGONY3D::Real deltaTime) override
        {
            editor.update(window, simulation, camera, deltaTime);
        }

        void drawUI(PS_AGONY3D::Simulation& simulation) override
        {
            editor.drawUI(simulation);
        }

        void renderPreview(PS_AGONY_RENDER::DebugOverlay& overlay) override
        {
            editor.renderPreview(overlay);
        }

    private:
        PS_AGONY_EDITOR::Editor editor;
    };
}

int runWindowed(const LaunchConfig& launchConfig)
{
    EditorMode mode;
    return runApp(launchConfig, mode, "Physics simulation - AGONY");
}
