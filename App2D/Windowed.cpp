#include "Windowed.h"
#include "Gui.h"
#include "Scenes.h"
#include "Threading.h"

#include "Common/Profiling/Profiler.h"
#include "Common/Video/VideoRecorder.h"

#include "Editor/Editor.h"
#include "Render/DebugRenderer.h"

#include "Ecstasy/Graphics/WindowManager.h"

#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"

#include <chrono>
#include <cmath>
#include <iostream>
#include <thread>

static bool createFramebuffer(
    Ecstasy::Graphics::WindowManager& wnd,
    Ecstasy::OpenGL::FrameBuffer& framebuffer
)
{
    PROFILE_SCOPE_N("Create framebuffer");

    framebuffer.create(wnd.getWidth(), wnd.getHeight());

    const bool bindless = Ecstasy::OpenGL::Texture::getExtensions().bindless;

    const  Ecstasy::OpenGL::Texture::Parameters params
    {
        .minFilter = GL_NEAREST,
        .magFilter = GL_NEAREST,
        .wrapS = GL_CLAMP_TO_EDGE,
        .wrapT = GL_CLAMP_TO_EDGE
    };

    const Ecstasy::OpenGL::Texture::Parameters idParams
    {
        .minFilter = GL_NEAREST,
        .magFilter = GL_NEAREST,
        .wrapS = GL_CLAMP_TO_EDGE,
        .wrapT = GL_CLAMP_TO_EDGE
    };

    framebuffer.createColorAttachment("color", GL_RGBA8, params, bindless);
    //framebuffer.createDepthAttachment("depth", GL_DEPTH_COMPONENT32F, params, bindless);
    framebuffer.createColorAttachment("id", GL_R32UI, idParams, /*bindless*/ false);

    if (!framebuffer.isComplete())
    {
        std::cerr << "[main]: Failed to create framebuffer.\n";
        return false;
    }

    wnd.linkFramebuffer(&framebuffer);

    framebuffer.bind();
    return true;
}

static void handleKeyboardInput(
    Ecstasy::Graphics::WindowManager& wnd,
    Ecstasy::Graphics::Input::InputManager& windowInputManager,
    PS_AGONY2D::Simulation& simulation,
    auto& camera,
    double deltaTime
)
{
    const PS_AGONY2D::Real cameraSpeed = 1.0 * deltaTime * camera.viewRange;
    const PS_AGONY2D::Real zoomSpeed = 2.0 * deltaTime;

    if (windowInputManager.isKeyPressed(GLFW_KEY_W))
        camera.position.y += cameraSpeed;
    if (windowInputManager.isKeyPressed(GLFW_KEY_S))
        camera.position.y -= cameraSpeed;
    if (windowInputManager.isKeyPressed(GLFW_KEY_A))
        camera.position.x -= cameraSpeed;
    if (windowInputManager.isKeyPressed(GLFW_KEY_D))
        camera.position.x += cameraSpeed;
    if (windowInputManager.isKeyPressed(GLFW_KEY_Q))
        camera.setViewRangeH(camera.viewRange * (1.0 + zoomSpeed), wnd.getAspectRatio());
    if (windowInputManager.isKeyPressed(GLFW_KEY_E))
        camera.setViewRangeH(camera.viewRange / (1.0 + zoomSpeed), wnd.getAspectRatio());

    if (windowInputManager.isKeyJustPressed(GLFW_KEY_P))
        simulation.setPause(!simulation.isPaused());
}

static void updateSmoothedDelta(DebugData& debugData, double deltaTime)
{
    constexpr float targetAlpha = 0.8f;

    float oneMinusAlpha = std::pow<double>(1.0 - targetAlpha, deltaTime * 60.0);
    float alpha = 1.0 - oneMinusAlpha;
    debugData.smoothedDelta = alpha * debugData.deltaTime + oneMinusAlpha * debugData.smoothedDelta;
}

static void renderFrame(
    Ecstasy::Graphics::WindowManager& wnd,
    Ecstasy::OpenGL::FrameBuffer& framebuffer,
    PS_AGONY2D::Simulation& simulation,
    PS_AGONY2D::Camera2D& camera,
    PS_AGONY_RENDER::RendererList& renderers,
    PS_AGONY_RENDER::DebugOverlay& overlay,
    PS_AGONY_EDITOR::Editor& editor,
    PS_AGONY_RENDER::RenderOptions& renderOptions,
    const DebugData& debugData,
    PS_AGONY2D::MemoryUsageTracking& memoryTracking,
    PS_AGONY_COMMON::Video::VideoRecorder& videoRecorder,
    double deltaTime
)
{
    renderers.applyRequests();

    framebuffer.setDrawBuffers({ "color", "id" });

    glDisable(GL_BLEND);
    glColorMaski(PS_AGONY_RENDER::RenderAttachments::ID_INDEX, GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);

    // Clean screen and other buffers.
    const float bgColor[4] = { 0.0f, 0.0f, 0.1f, 0.0f };
    framebuffer.clearDrawBufferFloat("color", bgColor);

    const uint32_t idClear[4] = { 0, 0, 0, 0 };
    framebuffer.clearDrawBufferUint("id", idClear);

    // Build GUI window commands.
    memoryTracking.finalize();
    renderGUI(simulation, renderers, renderOptions, debugData, memoryTracking);
    editor.drawUI(simulation);
    videoRecorder.drawUI();

    // Render simulation to FBO.
    renderOptions.bodies.interpolation = deltaTime < simulation.getSimulationSettings().clockSettings.updateInterval;
    const GLuint idTex = framebuffer.getTexture("id").value()->getID();
    const PS_AGONY_RENDER::FrameContext frame{ simulation, camera, renderOptions, static_cast<PS_AGONY2D::Real>(simulation.getRenderAlpha()), idTex };
    renderers.getActive().render(frame);
    overlay.render(frame);

    editor.renderPreview(overlay);

    // Blit scene color attachment.
    framebuffer.blitToDefaultFramebuffer(wnd.getWidth(), wnd.getHeight());

    // Unbind offscreen FBO containing integer attachment before rendering UI.
    glBindFramebuffer(GL_FRAMEBUFFER, 0);

    videoRecorder.captureScene(wnd.getWidth(), wnd.getHeight());

    // Render ImGui draw data to default backbuffer
    ImGui::Render();
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

    videoRecorder.captureInterface(wnd.getWidth(), wnd.getHeight());

    // Rebind offscreen FBO for next frame initialization.
    framebuffer.bind();

    // Swap buffers.
    wnd.swapBuffers();
}

int runWindowed(const LaunchConfig& launchCfg)
{
    // Window.
    Ecstasy::Graphics::WindowManager wnd({
        .width = 1600,
        .height = 900,
        .title = "Physics simulation - AGONY",
        .nativeFullscreen = false,
        .bolderlessFullscreen = false,
        .resizable = true,
        .vsync = true,
        .openglDebug = true,
        .strictAspectRatio = false
        });

    Ecstasy::Graphics::Input::InputManager windowInputManager;
    wnd.linkInputManager(&windowInputManager);

    // ImGui context.
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    ImGui::StyleColorsDark();

    ImGui_ImplGlfw_InitForOpenGL(wnd.getWindow(), true);
    ImGui_ImplOpenGL3_Init("#version 460");

    // Textures.
    Ecstasy::OpenGL::Texture::initGlobalData();

    // Create framebuffer.
    Ecstasy::OpenGL::FrameBuffer framebuffer;
    if (!createFramebuffer(wnd, framebuffer)) return 1;

    PS_AGONY_COMMON::Video::VideoRecorder videoRecorder;
    videoRecorder.registerSettings();

    // Setup threading backend.
    createThreadingBackend(launchCfg);

    // Simulation.
    PS_AGONY2D::Simulation simulation{};
    //simulation.getSimulationSettings().clockSettings.updateInterval = 1.0 / 40.0;

    PS_AGONY_EDITOR::Editor editor;

    loadScene(simulation.apis(), PICKED_SCENE);

    // Renderers.
    PS_AGONY_RENDER::ShapeRenderer shapeRenderer;
    shapeRenderer.init();

    PS_AGONY_RENDER::RendererList renderers;
    renderers.add("Debug", [&shapeRenderer] { return std::make_unique<PS_AGONY_RENDER::DebugRenderer>(shapeRenderer); });
    renderers.applyRequests();

    PS_AGONY_RENDER::DebugOverlay overlay(shapeRenderer);

    PS_AGONY2D::Camera2D camera;
    camera.setViewRangeH(20.0f, wnd.getAspectRatio());

    PS_AGONY_RENDER::RenderOptions renderOptions{}; // Default.

    // OpenGL states.
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_DITHER);

    // Debug data.
    DebugData debugData;
    PS_AGONY2D::MemoryUsageTracking memoryTracking;

    // Main loop.
    double lastTime = glfwGetTime();
    while (!wnd.shouldClose())
    {
        // Poll events.
        wnd.pollEvents();
        windowInputManager.processInput();

        // Update camera aspect ratio.
        camera.aspectRatio = wnd.getAspectRatio();

        // Start the ImGui frame.
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        // Check if window is visible.
        const bool iconified = wnd.isZeroSize();

        // Reset debug data.
        memoryTracking.reset();

        // Time logic.
        const double time = glfwGetTime();
        const double deltaTime = time - lastTime;
        lastTime = time;

        debugData.deltaTime = deltaTime;

        // Handle input.
        if (!io.WantCaptureKeyboard)
            handleKeyboardInput(wnd, windowInputManager, simulation, camera, deltaTime);

        // Editor: picking, dragging, creation, camera pan/zoom.
        editor.update(simulation, camera, deltaTime);

        // Simulation.
        simulation.update(deltaTime, true);
        if (!simulation.isPaused())
            debugData.simulationDebugData = simulation.getDebugData();
        simulation.collectMemoryUsage(memoryTracking, 0);

        updateSmoothedDelta(debugData, deltaTime);

        // Render.
        if (iconified)
        {
            // Force app to 20 fps. Stop rendering and swapping buffers.
            std::this_thread::sleep_for(std::chrono::milliseconds(1000 / 20));
        }
        else if (framebuffer.isComplete()) [[likely]]
        {
            renderFrame(wnd, framebuffer, simulation, camera, renderers, overlay, editor, renderOptions, debugData, memoryTracking, videoRecorder, deltaTime);
        }
        else [[unlikely]]
        {
            std::cerr << "[main]: FBO is not complete!\n";
        }
    }

    // Cleanup ImGui contexts.
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();

    return 0;
}
