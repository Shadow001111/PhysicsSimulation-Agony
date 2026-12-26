#include "Editor_Internal.h"

namespace PS_AGONY_EDITOR
{
	namespace
	{
		struct ToolButton
		{
			Editor::Tool tool;
			const char* label;
		};

		constexpr ToolButton TOOL_BUTTONS[] =
		{
			{ Editor::Tool::Select, "Select (1)" },
			{ Editor::Tool::Create, "Create (2)" },
			{ Editor::Tool::Constraint, "Constraint (3)" },
			{ Editor::Tool::Materials, "Materials (4)" }
		};
	}

	// Editor window (toolbar, panel of the active tool, status) and the world overlay.
	void Editor::drawUI(Simulation& sim, PS_AGONY_RENDER::SimulationRenderer&)
	{
		cacheConstraintInfo(sim);
		ImGui::SetNextWindowPos(ImVec2(10.0f, 10.0f), ImGuiCond_FirstUseEver);
		ImGui::SetNextWindowSize(ImVec2(340.0f, 600.0f), ImGuiCond_FirstUseEver);
		ImGui::Begin("Editor");

		drawToolbar(sim);
		ImGui::Separator();

		switch (tool)
		{
		case Tool::Select: drawInspector(sim); break;
		case Tool::Create: drawCreatePanel(sim); break;
		case Tool::Constraint: drawConstraintPanel(); break;
		case Tool::Materials: drawMaterials(sim); break;
		}

		if (statusTimer > 0.0f) ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.2f, 1.0f), "%s", status.c_str());
		if (previewError != nullptr) ImGui::TextColored(ImVec4(1.0f, 0.3f, 0.3f, 1.0f), "Polygon: %s", previewError);

		ImGui::End();
		drawOverlay(sim);
	}

	void Editor::drawToolbar(Simulation& sim)
	{
		for (size_t i = 0; i < std::size(TOOL_BUTTONS); i++)
		{
			if (i > 0) ImGui::SameLine();
			if (ImGui::RadioButton(TOOL_BUTTONS[i].label, tool == TOOL_BUTTONS[i].tool)) tool = TOOL_BUTTONS[i].tool;
		}

		ImGui::Checkbox("Snap (G)", &snapEnabled);
		ImGui::SameLine();
		ImGui::SetNextItemWidth(80.0f);
		ImGui::DragFloat("Grid", &gridSize, 0.01f, 0.01f, 100.0f, "%.2f");

		bool isPaused = Bridge::isPaused(sim);
		if (ImGui::Checkbox("Paused (P)", &isPaused)) Bridge::setPaused(sim, isPaused);
		ImGui::SameLine();
		ImGui::BeginDisabled(selected.empty());
		if (ImGui::Button("Delete")) deleteSelected(sim);
		ImGui::EndDisabled();

		hintRow("Pan: RMB/MMB | Zoom: wheel | Tools: 1/2/3/4 | Snap: G");
		if (tool == Tool::Select)
		{
			hintRow("Select: LMB, Shift+LMB toggles, drag on empty space = box select. Del = delete, Esc = clear.");
			hintRow("Grab: hold LMB on a body. All selected bodies are dragged together.");
			hintRow("Rotate grabbed body: wheel while holding LMB (the wheel does not zoom during a grab).");
		}
	}
}
