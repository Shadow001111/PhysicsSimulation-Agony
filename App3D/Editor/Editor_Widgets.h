#pragma once
#include "Editor.h"

#include "imgui.h"

namespace PS_AGONY_EDITOR::Internal
{
	// Wrapped, dimmed help row.
	inline void hintRow(const char* text)
	{
		ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
		ImGui::TextWrapped("%s", text);
		ImGui::PopStyleColor();
	}

	// Drag widgets. Return true and write `out` only when the user changed the value. Equal bounds mean unclamped.
	inline bool dragVec3(const char* label, const Vec3& value, Vec3& out, float speed = 0.01f, float minimum = 0.0f, float maximum = 0.0f)
	{
		float components[3] = { static_cast<float>(value.x), static_cast<float>(value.y), static_cast<float>(value.z) };
		if (!ImGui::DragFloat3(label, components, speed, minimum, maximum))
		{
			return false;
		}
		out = Vec3(components[0], components[1], components[2]);
		return true;
	}

	inline bool dragReal(const char* label, Real value, Real& out, float speed = 0.01f, float minimum = 0.0f, float maximum = 0.0f)
	{
		float component = static_cast<float>(value);
		if (!ImGui::DragFloat(label, &component, speed, minimum, maximum))
		{
			return false;
		}
		out = static_cast<Real>(component);
		return true;
	}

	// Combo over alive materials. Returns true when the selection changed.
	bool materialCombo(Simulation& simulation, const char* label, int& materialIndex);
}
