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
	void Editor::drawUI(Simulation& simulation, PS_AGONY_RENDER::SimulationRenderer&)
	{
		constraintName = Bridge::getConstraintName(simulation, ConstraintType::Spring);
		ImGui::SetNextWindowPos(ImVec2(10.0f, 10.0f), ImGuiCond_FirstUseEver);
		ImGui::SetNextWindowSize(ImVec2(340.0f, 600.0f), ImGuiCond_FirstUseEver);
		ImGui::Begin("Editor");

		drawToolbar(simulation);
		ImGui::Separator();

		switch (tool)
		{
		case Tool::Select: drawInspector(simulation); break;
		case Tool::Create: drawCreatePanel(simulation); break;
		case Tool::Constraint: drawConstraintPanel(); break;
		case Tool::Materials: drawMaterials(simulation); break;
		}

		if (statusTimer > 0.0f)
		{
			ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.2f, 1.0f), "%s", status.c_str());
		}

		ImGui::End();
		drawOverlay(simulation);
	}

	void Editor::drawToolbar(Simulation& simulation)
	{
		for (size_t index = 0; index < std::size(TOOL_BUTTONS); index++)
		{
			if (index > 0)
			{
				ImGui::SameLine();
			}
			if (ImGui::RadioButton(TOOL_BUTTONS[index].label, tool == TOOL_BUTTONS[index].tool))
			{
				tool = TOOL_BUTTONS[index].tool;
			}
		}

		ImGui::Checkbox("Snap (G)", &snapEnabled);
		ImGui::SameLine();
		ImGui::SetNextItemWidth(80.0f);
		ImGui::DragFloat("Grid", &gridSize, 0.01f, 0.01f, 100.0f, "%.2f");

		bool isPaused = Bridge::isPaused(simulation);
		if (ImGui::Checkbox("Paused (P)", &isPaused))
		{
			Bridge::setPaused(simulation, isPaused);
		}
		ImGui::SameLine();
		ImGui::BeginDisabled(selected.empty());
		if (ImGui::Button("Delete"))
		{
			deleteSelected(simulation);
		}
		ImGui::EndDisabled();

		int dragStyleIndex = static_cast<int>(dragStyle);
		ImGui::TextUnformatted("Drag mode (F)");
		ImGui::SameLine();
		bool isStyleChanged = ImGui::RadioButton("View plane", &dragStyleIndex, static_cast<int>(DragStyle::ViewPlane));
		ImGui::SameLine();
		isStyleChanged |= ImGui::RadioButton("Carry", &dragStyleIndex, static_cast<int>(DragStyle::Carry));
		if (isStyleChanged)
		{
			requestedDragStyle = static_cast<DragStyle>(dragStyleIndex);
		}

		hintRow("Move: WASD, Q/E down/up, Shift = fast | Look: RMB | Pan: MMB | Dolly: wheel");
		if (tool == Tool::Select)
		{
			hintRow("Select: LMB, Shift+LMB toggles, drag on empty space = box select. Del = delete, Esc = clear.");
			hintRow("Grab: hold LMB on a body. All selected bodies are dragged together.");
			hintRow("While grabbing: wheel = distance, Shift+wheel = yaw, Ctrl+wheel = pitch.");
		}
	}
}
