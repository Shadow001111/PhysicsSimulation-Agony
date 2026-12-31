#include "App.h"
#include "Gui.h"
#include "Threading.h"

#include "Common/Profiling/Profiler.h"
#include "Common/Video/VideoRecorder.h"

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
    Ecstasy::Graphics::WindowManager& window,
    Ecstasy::OpenGL::FrameBuffer& framebuffer
)
{
    PROFILE_SCOPE_N("Create framebuffer");

    framebuffer.create(window.getWidth(), window.getHeight());

    const bool bindless = Ecstasy::OpenGL::Texture::getExtensions().bindless;

    const Ecstasy::OpenGL::Texture::Parameters params
    {
        .minFilter = GL_NEAREST,
        .magFilter = GL_NEAREST,
        .wrapS = GL_CLAMP_TO_EDGE,
        .wrapT = GL_CLAMP_TO_EDGE
    };


    framebuffer.createColorAttachment("color", GL_RGBA8, params, bindless);
    framebuffer.createDepthAttachment("depth", GL_DEPTH_COMPONENT32F, params, bindless);
    framebuffer.createColorAttachment("id", GL_R32UI, params, /*bindless*/ false);

    if (!framebuffer.isComplete())
    {
        std::cerr << "[main]: Failed to create framebuffer.\n";
        return false;
    }

    window.linkFramebuffer(&framebuffer);

    framebuffer.bind();
    return true;
}

static void handleKeyboardInput(
    Ecstasy::Graphics::Input::InputManager& windowInputManager,
    PS_AGONY3D::Simulation& simulation,
    PS_AGONY3D::Camera3D& camera,
    double deltaTime
)
{
    constexpr double cameraSpeed = 15.0;
    constexpr double fastMultiplier = 4.0;

    const bool isFast = windowInputManager.isKeyPressed(GLFW_KEY_LEFT_SHIFT);
    const PS_AGONY3D::Real distance = static_cast<PS_AGONY3D::Real>(cameraSpeed * (isFast ? fastMultiplier : 1.0) * deltaTime);

    if (windowInputManager.isKeyPressed(GLFW_KEY_W))
    {
        camera.position += camera.getForward() * distance;
    }
    if (windowInputManager.isKeyPressed(GLFW_KEY_S))
    {
        camera.position -= camera.getForward() * distance;
    }
    if (windowInputManager.isKeyPressed(GLFW_KEY_A))
    {
        camera.position -= camera.getRight() * distance;
    }
    if (windowInputManager.isKeyPressed(GLFW_KEY_D))
    {
        camera.position += camera.getRight() * distance;
    }
    if (windowInputManager.isKeyPressed(GLFW_KEY_LEFT_CONTROL))
    {
        camera.position.y -= distance;
    }
    if (windowInputManager.isKeyPressed(GLFW_KEY_SPACE))
    {
        camera.position.y += distance;
    }

    if (windowInputManager.isKeyJustPressed(GLFW_KEY_P))
    {
        simulation.setPause(!simulation.isPaused());
    }
}

static void updateSmoothedDelta(DebugData& debugData, double deltaTime)
{
    constexpr float targetAlpha = 0.8f;

    float oneMinusAlpha = std::pow<double>(1.0 - targetAlpha, deltaTime * 60.0);
    float alpha = 1.0 - oneMinusAlpha;
    debugData.smoothedDelta = alpha * debugData.deltaTime + oneMinusAlpha * debugData.smoothedDelta;
}

static void renderFrame(
    Ecstasy::Graphics::WindowManager& window,
    Ecstasy::OpenGL::FrameBuffer& framebuffer,
    PS_AGONY3D::Simulation& simulation,
    PS_AGONY3D::Camera3D& camera,
    PS_AGONY_RENDER::RendererList& renderers,
    PS_AGONY_RENDER::DebugOverlay& overlay,
    AppMode& mode,
    PS_AGONY_RENDER::RenderOptions& renderOptions,
    const DebugData& debugData,
    PS_AGONY3D::MemoryUsageTracking& memoryTracking,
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

    // Reversed-Z: far is 0.
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    glClearDepth(0.0);
    glClear(GL_DEPTH_BUFFER_BIT);

    // Back-face culling.
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    glFrontFace(GL_CCW);

    // Build GUI window commands.
    memoryTracking.finalize();
    renderGUI(simulation, renderers, renderOptions, debugData, memoryTracking);
    mode.drawUI(simulation);
    videoRecorder.drawUI();

    // Render simulation to FBO.
    renderOptions.bodies.interpolation = deltaTime < simulation.getSimulationSettings().clockSettings.updateInterval;
    const GLuint idTex = framebuffer.getTexture("id").value()->getID();
    const PS_AGONY_RENDER::FrameContext frame{ simulation, camera, renderOptions, static_cast<PS_AGONY3D::Real>(simulation.getRenderAlpha()), idTex };
    renderers.getActive().render(frame);
    overlay.render(frame);

    mode.renderPreview(overlay);

    // Blit scene color attachment.
    framebuffer.blitToDefaultFramebuffer(window.getWidth(), window.getHeight());

    // Unbind offscreen FBO containing integer attachment before rendering UI.
    glBindFramebuffer(GL_FRAMEBUFFER, 0);

    videoRecorder.captureScene(window.getWidth(), window.getHeight());

    // Render ImGui draw data to default backbuffer
    ImGui::Render();
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

    videoRecorder.captureInterface(window.getWidth(), window.getHeight());

    // Rebind offscreen FBO for next frame initialization.
    framebuffer.bind();

    // Swap buffers.
    window.swapBuffers();
}

int runApp(const LaunchConfig& launchConfig, AppMode& mode, const char* title)
{
    // Window.
    Ecstasy::Graphics::WindowManager window({
        .width = 1920,//.width = 1600,
        .height = 1080,//.height = 900,
        .title = title,
        .nativeFullscreen = false,
        .bolderlessFullscreen = false,
        .resizable = true,
        .vsync = true,
        .openglDebug = true,
        .strictAspectRatio = false
        });

    {
        // Disable rasterezation warning.
        const GLuint id = 131140;
        window.setOpenGLDebugMessageFilter(
            GL_DEBUG_SOURCE_API,
            GL_DEBUG_TYPE_OTHER,
            GL_DONT_CARE,
            1,
            &id,
            GL_FALSE
        );
    }

    Ecstasy::Graphics::Input::InputManager windowInputManager;
    window.linkInputManager(&windowInputManager);

    // ImGui context.
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    ImGui::StyleColorsDark();

    ImGui_ImplGlfw_InitForOpenGL(window.getWindow(), true);
    ImGui_ImplOpenGL3_Init("#version 460");

    // Textures.
    Ecstasy::OpenGL::Texture::initGlobalData();

    // Create framebuffer.
    Ecstasy::OpenGL::FrameBuffer framebuffer;
    if (!createFramebuffer(window, framebuffer))
    {
        return 1;
    }

    PS_AGONY_COMMON::Video::VideoRecorder videoRecorder;
    videoRecorder.registerSettings();

    // Setup threading backend.
    createThreadingBackend(launchConfig);

    // Simulation.
    PS_AGONY3D::Simulation simulation{};
    simulation.getSimulationSettings().clockSettings.updateInterval = 1.0 / 120.0;

    // Renderers.
    PS_AGONY_RENDER::ShapeRenderer shapeRenderer;
    shapeRenderer.init();

    PS_AGONY_RENDER::RendererList renderers;
    renderers.add("Debug", [&shapeRenderer] { return std::make_unique<PS_AGONY_RENDER::DebugRenderer>(shapeRenderer); });
    renderers.applyRequests();

    PS_AGONY_RENDER::DebugOverlay overlay(shapeRenderer);

    PS_AGONY3D::Camera3D camera;
    camera.position = PS_AGONY3D::Vec3(0.0, 25.0, 70.0);
    camera.pitch = static_cast<PS_AGONY3D::Real>(-0.3);
    camera.aspectRatio = window.getAspectRatio();

    PS_AGONY_RENDER::RenderOptions renderOptions{}; // Default.

    mode.setup(simulation, camera, renderOptions);

    // OpenGL states.
    glClipControl(GL_LOWER_LEFT, GL_ZERO_TO_ONE);
    glDepthFunc(GL_GREATER);
    glDisable(GL_CULL_FACE);
    glDisable(GL_DITHER);

    // Debug data.
    DebugData debugData;
    PS_AGONY3D::MemoryUsageTracking memoryTracking;

    // Main loop.
    double lastTime = glfwGetTime();
    while (!window.shouldClose())
    {
        // Poll events.
        window.pollEvents();
        windowInputManager.processInput();

        // Update camera aspect ratio.
        camera.aspectRatio = window.getAspectRatio();

        // Start the ImGui frame.
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        // Check if window is visible.
        const bool iconified = window.isZeroSize();

        // Reset debug data.
        memoryTracking.reset();

        // Time logic.
        const double time = glfwGetTime();
        const double deltaTime = time - lastTime;
        lastTime = time;

        debugData.deltaTime = deltaTime;

        // Handle input.
        if (!io.WantCaptureKeyboard)
        {
            handleKeyboardInput(windowInputManager, simulation, camera, deltaTime);
        }

        mode.update(window.getWindow(), simulation, camera, static_cast<PS_AGONY3D::Real>(deltaTime));

        // Simulation.
        simulation.update(deltaTime, true);
        if (!simulation.isPaused())
        {
            debugData.simulationDebugData = simulation.getDebugData();
        }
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
            renderFrame(window, framebuffer, simulation, camera, renderers, overlay, mode, renderOptions, debugData, memoryTracking, videoRecorder, deltaTime);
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
