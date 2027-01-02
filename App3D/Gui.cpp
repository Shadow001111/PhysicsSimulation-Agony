#include "Gui.h"

#include "imgui.h"
#include "imgui_internal.h"

#include <cmath>
#include <cstdio>
#include <iomanip>
#include <sstream>
#include <string>
#include <string_view>

static std::string formatSizeBinary(size_t value)
{
    static const char* suffixes[] = { "B", "KiB", "MiB", "GiB", "TiB", "PiB", "EiB" };
    constexpr size_t suffixCount = sizeof(suffixes) / sizeof(suffixes[0]);
    double scaled = static_cast<double>(value);
    size_t suffixIndex = 0;

    while (scaled >= 1024.0 && suffixIndex < suffixCount - 1)
    {
        scaled /= 1024.0;
        ++suffixIndex;
    }

    std::ostringstream stream;
    stream << std::fixed << std::setprecision((scaled < 10.0 && suffixIndex > 0) ? 1 : 0);
    stream << scaled << suffixes[suffixIndex];
    return stream.str();
}

static void helpMarker(const char* text)
{
    ImGui::SameLine();
    ImGui::TextDisabled("(?)");
    if (ImGui::IsItemHovered())
    {
        ImGui::SetTooltip("%s", text);
    }
}

static bool sliderReal(const char* label, PS_AGONY3D::Real& value, float min, float max, const char* format)
{
    float component = static_cast<float>(value);
    if (ImGui::SliderFloat(label, &component, min, max, format))
    {
        value = static_cast<PS_AGONY3D::Real>(component);
        return true;
    }
    return false;
}

template<typename Enum, int Count>
static void enumCombo(const char* label, Enum& value, const char* const (&names)[Count])
{
    int index = static_cast<int>(value);
    if (ImGui::Combo(label, &index, names, Count))
    {
        value = static_cast<Enum>(index);
    }
}

template<typename Color>
static void colorToggle(const char* label, bool& value, const char* colorId, Color& color)
{
    ImGui::Checkbox(label, &value);
    if (value)
    {
        ImGui::SameLine(160.0f);
        ImGui::ColorEdit3(colorId, &color.x, ImGuiColorEditFlags_NoInputs | ImGuiColorEditFlags_NoTooltip);
    }
}

static void renderPerformancePanel(PS_AGONY3D::Simulation& simulation, const DebugData& debugData)
{
    const auto& simulationData = debugData.simulationDebugData;

    const float smoothedDelta = debugData.smoothedDelta;
    const float framesPerSecond = smoothedDelta > 0.0f ? 1.0f / smoothedDelta : 0.0f;
    ImGui::Text("FPS: %.1f (%.1f ms)", framesPerSecond, smoothedDelta * 1000.0f);

    float updateRatio = (simulationData.updatesSupposedToHappen > 0)
        ? (float)simulationData.updatesHappened / (float)simulationData.updatesSupposedToHappen
        : 0.0f;
    updateRatio = std::fmin(updateRatio, 1.0f);

    const bool lagging = updateRatio < 0.8f;
    if (lagging)
    {
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.4f, 0.4f, 1.0f));
    }
    ImGui::Text("UPS: %u / %u (%.1f%%)",
        simulationData.updatesHappened,
        simulationData.updatesSupposedToHappen,
        updateRatio * 100.0f);
    if (lagging)
    {
        ImGui::PopStyleColor();
    }

    bool paused = simulation.isPaused();
    if (ImGui::Checkbox("Pause Simulation (P)", &paused))
    {
        simulation.setPause(paused);
    }

    ImGui::SameLine();
    if (ImGui::Button("Step"))
    {
        simulation.requestStep();
    }
}

static void renderTimingSettings(PS_AGONY3D::Simulation::SimulationSettings& settings)
{
    sliderReal("Time scale", settings.clockSettings.timeScale, 0.0f, 1.0f, "%.3f");

    float updateRate = static_cast<float>(1.0 / settings.clockSettings.updateInterval);
    if (ImGui::SliderFloat("Update rate", &updateRate, 10.0f, 1000.0f, "%.0f Hz"))
    {
        settings.clockSettings.updateInterval = static_cast<PS_AGONY3D::Real>(1.0f / updateRate);
    }
}

static void renderCollisionSolverSettings(PS_AGONY3D::Simulation::SimulationSettings& settings)
{
    auto& solverSettings = settings.collisionSolverSettings;
    using SolverSettings = decltype(settings.collisionSolverSettings);

    int velocityIterations = static_cast<int>(solverSettings.velocitySolvingIterations);
    if (ImGui::SliderInt("Velocity iterations", &velocityIterations, 1, 50))
    {
        solverSettings.velocitySolvingIterations = static_cast<uint32_t>(velocityIterations);
    }

    int positionIterations = static_cast<int>(solverSettings.positionSolvingIterations);
    if (ImGui::SliderInt("Position iterations", &positionIterations, 1, 50))
    {
        solverSettings.positionSolvingIterations = static_cast<uint32_t>(positionIterations);
    }

    sliderReal("Position correction", solverSettings.positionCorrectionPercent, 0.0f, 1.0f, "%.2f");
    helpMarker("Baumgarte stabilization: fraction of penetration corrected.");
    sliderReal("Position slop", solverSettings.positionCorrectionSlop, 0.0f, 0.05f, "%.4f");
    helpMarker("Penetration allowed before correction.");
}

static void renderConstraintSolverSettings(PS_AGONY3D::Simulation& simulation)
{
    for (int index = 0; index < int(PS_AGONY3D::ConstraintType::COUNT); index++)
    {
        auto& system = simulation.getConstraintSystem(PS_AGONY3D::ConstraintType(index));
        int iterations = static_cast<int>(system.iterations);

        const std::string_view name(system.getName());
        char label[64];
        std::snprintf(label, sizeof(label), "%.*s iterations", static_cast<int>(name.size()), name.data());

        if (ImGui::SliderInt(label, &iterations, 1, 50))
        {
            system.iterations = static_cast<uint32_t>(iterations);
        }
    }
}

static void renderSolversSettings(PS_AGONY3D::Simulation& simulation, PS_AGONY3D::Simulation::SimulationSettings& settings)
{
    ImGui::SeparatorText("Collision");
    renderCollisionSolverSettings(settings);

    ImGui::SeparatorText("Constraints");
    renderConstraintSolverSettings(simulation);
}

template<typename CCDSettings>
static void renderCCDSettings(CCDSettings& ccdSettings)
{
    ImGui::Indent();

    sliderReal("Fast factor", ccdSettings.fastFactor, 0.0f, 10.0f, "%.2f");
    helpMarker("Body is 'fast' when displacement > factor * min extent.");

    ImGui::Checkbox("Cheap mode", &ccdSettings.cheapMode);

    ImGui::Unindent();
}

static void renderCollisionSettings(PS_AGONY3D::Simulation::SimulationSettings& settings)
{
    ImGui::Checkbox("Collision events", &settings.collisionEventsEnabled);
    ImGui::Checkbox("CCD", &settings.continuousCollisionEnabled);
    if (settings.continuousCollisionEnabled)
    {
        renderCCDSettings(settings.ccdSettings);
    }
}

static void renderIntegratorSettings(PS_AGONY3D::Simulation::SimulationSettings& settings)
{
    const auto current = settings.integratorType;
    if (ImGui::BeginCombo("Type", PS_AGONY3D::Integrator::integratorTypeToString(current)))
    {
        for (int index = 0; index < static_cast<int>(PS_AGONY3D::Integrator::IntegratorType::COUNT); index++)
        {
            const auto value = PS_AGONY3D::Integrator::IntegratorType(index);
            const bool isSelected = (current == value);

            if (ImGui::Selectable(PS_AGONY3D::Integrator::integratorTypeToString(value), isSelected))
            {
                settings.integratorType = value;
            }
            if (isSelected)
            {
                ImGui::SetItemDefaultFocus();
            }
        }
        ImGui::EndCombo();
    }
}

static void renderBroadPhaseSettings(PS_AGONY3D::Simulation::SimulationSettings& settings)
{
    ImGui::Checkbox("Adaptive tree refit", &settings.adaptiveTreeRefit);
    if (settings.adaptiveTreeRefit)
    {
        ImGui::SameLine(160.0f);
        sliderReal("Ratio", settings.adaptiveTreeRebuildRatio, 1.0f, 2.0f, "%.2f");
    }
}

static void renderSleepSettings(PS_AGONY3D::Simulation::SimulationSettings& settings)
{
    ImGui::Checkbox("Sleeping", &settings.sleepingEnabled);
    if (settings.sleepingEnabled)
    {
        sliderReal("Speed threshold", settings.sleepSpeedThreshold, 0.0f, 1.0f, "%.3f");
        helpMarker("Compared against linear speed + angular speed * body bound radius.");
        sliderReal("Time threshold", settings.sleepTimeThreshold, 0.0f, 2.0f, "%.2f s");
    }
}

template<typename RenderFn>
static void settingsTab(const char* name, RenderFn&& render)
{
    if (ImGui::BeginTabItem(name))
    {
        render();
        ImGui::EndTabItem();
    }
}

static void renderSimulationSettings(PS_AGONY3D::Simulation& simulation)
{
    if (!ImGui::BeginTabBar("##SimulationSettingsTabs"))
    {
        return;
    }

    auto& settings = simulation.getSimulationSettings();

    settingsTab("Timing", [&] { renderTimingSettings(settings); });
    settingsTab("Solvers", [&] { renderSolversSettings(simulation, settings); });
    settingsTab("Collision", [&] { renderCollisionSettings(settings); });
    settingsTab("Integrator", [&] { renderIntegratorSettings(settings); });
    settingsTab("Broad phase", [&] { renderBroadPhaseSettings(settings); });
    settingsTab("Sleep", [&] { renderSleepSettings(settings); });

    ImGui::EndTabBar();
}

static void renderThreading(PS_AGONY3D::Simulation& simulation)
{
    auto policies = simulation.getExecutionPolicies();

    std::vector<std::pair<const char*, PS_AGONY_COMMON::ExecutionPolicy*>> reg = {
        { "Broad phase", policies.broadPhase },
        { "Narrow phase", policies.narrowPhase },
        { "Collision solver", policies.collisionSolver },
        { "Constraint solvers", policies.constraintSolvers }
    };

    for (auto& [name, policy] : reg)
    {
        if (policy)
        {
            int v = std::min<uint32_t>(policy->maxWorkerCount, policies.maxWorkerCount);
            ImGui::SliderInt(name, &v, 1, policies.maxWorkerCount);
            policy->maxWorkerCount = v;
        }
    }
}

static void renderRendererList(PS_AGONY_RENDER::RendererList& renderers)
{
    for (size_t index = 0; index < renderers.getCount(); index++)
    {
        const bool isActive = index == renderers.getActiveIndex();

        ImGui::PushID(static_cast<int>(index));
        if (ImGui::RadioButton(renderers.getName(index), isActive))
        {
            renderers.requestActivate(index);
        }
        ImGui::SameLine();
        ImGui::BeginDisabled(isActive || !renderers.isCreated(index));
        if (ImGui::SmallButton("Destroy"))
        {
            renderers.requestDestroy(index);
        }
        ImGui::EndDisabled();
        ImGui::PopID();
    }
}

static void renderRenderOptions(PS_AGONY_RENDER::RenderOptions& renderOptions)
{
    if (ImGui::TreeNode("Bodies"))
    {
        auto& bodies = renderOptions.bodies;

        colorToggle("Bound radius", bodies.boundRadius, "##BoundRadiusColor", bodies.boundRadiusColor);
        ImGui::Checkbox("Quiet mask", &bodies.quietMask);
        ImGui::TreePop();
    }

    if (ImGui::TreeNode("Colliders"))
    {
        auto& colliders = renderOptions.colliders;

        ImGui::Checkbox("AABBs", &colliders.aabbs);
        colorToggle("Outline", colliders.outline, "##OutlineColor", colliders.outlineColor);
        colorToggle("Min extents", colliders.minExtent, "##MinExtentColor", colliders.minExtentColor);
        colorToggle("Max extents", colliders.maxExtent, "##MaxExtentColor", colliders.maxExtentColor);
        ImGui::TreePop();
    }

    if (ImGui::TreeNode("Broad-phase AABBs"))
    {
        auto& aabbs = renderOptions.broadphaseAABBs;

        using T = PS_AGONY3D::BvhTreeType;

        colorToggle("Dynamic", aabbs.enabled[size_t(T::Dynamic)], "##DynamicAABBColor", aabbs.colors[size_t(T::Dynamic)]);
        colorToggle("Static", aabbs.enabled[size_t(T::Static)], "##StaticAABBColor", aabbs.colors[size_t(T::Static)]);
        colorToggle("Sleeping", aabbs.enabled[size_t(T::Sleeping)], "##SleepingAABBColor", aabbs.colors[size_t(T::Sleeping)]);
        ImGui::TreePop();
    }

    if (ImGui::TreeNode("Constraints"))
    {
        auto& constraints = renderOptions.constraints;

        ImGui::Checkbox("Constraint icons", &constraints.icons);
        if (constraints.icons)
        {
            ImGui::SameLine(160.0f);
            ImGui::SliderFloat("Icon size", &constraints.iconSize, 0.1f, 10.0f);
        }
        ImGui::SliderFloat("Hidden line opacity", &constraints.hiddenLineOpacity, 0.0f, 1.0f, "%.2f");
        ImGui::TreePop();
    }

    if (ImGui::TreeNode("Other"))
    {
        ImGui::Checkbox("Contact points", &renderOptions.contactPoints);
        ImGui::TreePop();
    }

    if (ImGui::TreeNode("Lighting"))
    {
        auto& lighting = renderOptions.lighting;

        ImGui::DragFloat3("Light direction", &lighting.direction.x, 0.01f, -1.0f, 1.0f, "%.2f");
        helpMarker("World direction towards the light.");
        ImGui::SliderFloat("Strength", &lighting.strength, 0.0f, 1.0f, "%.2f");
        helpMarker("How much the surface normal affects body color.");
        ImGui::TreePop();
    }
}

static void renderMemory(const PS_AGONY3D::MemoryUsageTracking& tracking)
{
    constexpr float kDepthTintStrength = 0.12f;
    constexpr ImVec4 kDepthTintColor = ImVec4(0.25f, 0.45f, 0.85f, 1.0f);

    if (!ImGui::BeginTable("MemoryExperimentalTable", 4, ImGuiTableFlags_Borders | ImGuiTableFlags_Resizable))
    {
        return;
    }

    ImGui::TableSetupColumn("Component", ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableSetupColumn("Own", ImGuiTableColumnFlags_WidthFixed, 110.0f);
    ImGui::TableSetupColumn("Total", ImGuiTableColumnFlags_WidthFixed, 110.0f);
    ImGui::TableSetupColumn("% Total", ImGuiTableColumnFlags_WidthFixed, 60.0f);
    ImGui::TableHeadersRow();

    double percentScale = 0.0; // 100 / root total. First item is the root.
    bool isRoot = true;

    size_t openTreeDepth = 0;
    size_t collapsedDepth = 0;
    bool skipCollapsedChildren = false;

    size_t index = 0;
    auto next = tracking.begin();
    if (next != tracking.end())
    {
        ++next;
    }

    for (auto it = tracking.begin(); it != tracking.end(); ++it, ++next, ++index)
    {
        const auto& item = *it;

        if (skipCollapsedChildren)
        {
            if (item.depth > collapsedDepth)
            {
                continue;
            }

            skipCollapsedChildren = false;
        }

        // Close tree nodes when moving to a sibling or ancestor.
        while (openTreeDepth > static_cast<size_t>(item.depth))
        {
            ImGui::TreePop();
            ImGui::PopID();
            --openTreeDepth;
        }

        const auto& node = item.node;
        const size_t total = node.ownBytes + node.childrenSumBytes;

        if (isRoot)
        {
            percentScale = total > 0 ? 100.0 / static_cast<double>(total) : 0.0;
            isRoot = false;
        }

        const char* name = node.string ? node.string : "?";
        const bool hasChildren = next != tracking.end() && (*next).depth > item.depth;

        ImGui::TableNextRow();

        // Apply depth-based background tint.
        ImVec4 rowColor = ImGui::GetStyleColorVec4(ImGuiCol_WindowBg);
        const float tintStrength = 1.0f - std::pow(1.0f - kDepthTintStrength, static_cast<float>(item.depth));

        rowColor.x = ImLerp(rowColor.x, kDepthTintColor.x, tintStrength);
        rowColor.y = ImLerp(rowColor.y, kDepthTintColor.y, tintStrength);
        rowColor.z = ImLerp(rowColor.z, kDepthTintColor.z, tintStrength);
        rowColor.w = 1.0f;

        ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg0, ImGui::ColorConvertFloat4ToU32(rowColor));

        ImGui::TableSetColumnIndex(0);

        ImGui::PushID(static_cast<int>(index));

        ImGuiTreeNodeFlags flags =
            ImGuiTreeNodeFlags_SpanAvailWidth |
            ImGuiTreeNodeFlags_DrawLinesToNodes;

        if (hasChildren)
        {
            flags |= ImGuiTreeNodeFlags_DefaultOpen;

            if (ImGui::TreeNodeEx(name, flags))
            {
                ++openTreeDepth;
            }
            else
            {
                ImGui::PopID();

                collapsedDepth = static_cast<size_t>(item.depth);
                skipCollapsedChildren = true;
            }
        }
        else
        {
            flags |= ImGuiTreeNodeFlags_Leaf |
                ImGuiTreeNodeFlags_NoTreePushOnOpen;

            ImGui::TreeNodeEx(name, flags);

            ImGui::PopID();
        }

        ImGui::TableSetColumnIndex(1);
        ImGui::TextUnformatted(formatSizeBinary(node.ownBytes).c_str());

        ImGui::TableSetColumnIndex(2);
        ImGui::TextUnformatted(formatSizeBinary(total).c_str());

        ImGui::TableSetColumnIndex(3);
        ImGui::Text("%.1f%%", std::fmin(static_cast<double>(total) * percentScale, 100.0));
    }

    // Close remaining tree nodes.
    while (openTreeDepth > 0)
    {
        ImGui::TreePop();
        ImGui::PopID();
        --openTreeDepth;
    }

    ImGui::EndTable();
}

void renderGUI(
    PS_AGONY3D::Simulation& simulation,
    PS_AGONY_RENDER::RendererList& renderers,
    PS_AGONY_RENDER::RenderOptions& renderOptions,
    const DebugData& debugData,
    const PS_AGONY3D::MemoryUsageTracking& memoryTracking
)
{
    if (!ImGui::Begin("Simulation Diagnostics"))
    {
        ImGui::End();
        return;
    }

    renderPerformancePanel(simulation, debugData);
    ImGui::Spacing();

    if (ImGui::BeginTabBar("##MainTabs"))
    {
        if (ImGui::BeginTabItem("Simulation"))
        {
            renderSimulationSettings(simulation);
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Threading"))
        {
            renderThreading(simulation);
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Rendering"))
        {
            renderRendererList(renderers);
            ImGui::Separator();
            renderRenderOptions(renderOptions);
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Memory"))
        {
            renderMemory(memoryTracking);
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }

    ImGui::End();
}