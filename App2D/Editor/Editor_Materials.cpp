#include "Editor_Internal.h"

#include <cstdio>

namespace PS_AGONY_EDITOR
{
	namespace Internal
	{
		// A dead current index is shown as such but stays selected until changed.
		bool materialCombo(Simulation& sim, const char* label, int& materialIndex)
		{
			char preview[32];
			const bool isAlive = Bridge::isMaterialAlive(sim, materialIndex);
			std::snprintf(preview, sizeof(preview), "#%d%s", materialIndex, isAlive ? "" : " (dead)");

			bool isChanged = false;
			if (ImGui::BeginCombo(label, preview))
			{
				const int materialCount = Bridge::getMaterialCount(sim);
				for (int i = 0; i < materialCount; i++)
				{
					if (!Bridge::isMaterialAlive(sim, i)) continue;

					char item[32];
					std::snprintf(item, sizeof(item), "#%d%s", i, i == 0 ? " (default)" : "");
					const bool isSelected = i == materialIndex;
					if (ImGui::Selectable(item, isSelected))
					{
						materialIndex = i;
						isChanged = true;
					}
					if (isSelected) ImGui::SetItemDefaultFocus();
				}
				ImGui::EndCombo();
			}
			return isChanged;
		}
	}

	// Edit values, create, delete. Edits wake the affected islands.
	void Editor::drawMaterials(Simulation& sim)
	{
		const int materialCount = Bridge::getMaterialCount(sim);
		int materialToDestroy = -1;

		for (int i = 0; i < materialCount; i++)
		{
			if (!Bridge::isMaterialAlive(sim, i)) continue;

			const Material current = *Bridge::getMaterial(sim, i);
			Material edited = current;

			ImGui::PushID(i);
			if (ImGui::TreeNodeEx("##material", ImGuiTreeNodeFlags_DefaultOpen, "Material #%d%s", i, i == 0 ? " (default)" : ""))
			{
				bool isChanged = false;
				isChanged |= dragReal("Elasticity", current.elasticity, edited.elasticity, 0.01f, 0.0f, 1.0f);
				isChanged |= dragReal("Static friction", current.staticFriction, edited.staticFriction, 0.01f, 0.0f, 10.0f);
				isChanged |= dragReal("Dynamic friction", current.dynamicFriction, edited.dynamicFriction, 0.01f, 0.0f, 10.0f);
				if (isChanged) Bridge::setMaterial(sim, i, edited);

				if (i != 0 && ImGui::Button("Delete")) materialToDestroy = i;
				ImGui::TreePop();
			}
			ImGui::PopID();
		}

		if (ImGui::Button("New material")) Bridge::createMaterial(sim);
		if (materialToDestroy >= 0) Bridge::destroyMaterial(sim, materialToDestroy);
	}
}
