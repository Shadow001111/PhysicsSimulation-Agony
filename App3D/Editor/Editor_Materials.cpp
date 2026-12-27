#include "Editor_Internal.h"

#include <cstdio>

namespace PS_AGONY_EDITOR
{
	namespace Internal
	{
		// A dead current index is shown as such but stays selected until changed.
		bool materialCombo(Simulation& simulation, const char* label, int& materialIndex)
		{
			char preview[32];
			const bool isAlive = Bridge::isMaterialAlive(simulation, materialIndex);
			std::snprintf(preview, sizeof(preview), "#%d%s", materialIndex, isAlive ? "" : " (dead)");

			bool isChanged = false;
			if (ImGui::BeginCombo(label, preview))
			{
				const int materialCount = Bridge::getMaterialCount(simulation);
				for (int index = 0; index < materialCount; index++)
				{
					if (!Bridge::isMaterialAlive(simulation, index))
					{
						continue;
					}

					char item[32];
					std::snprintf(item, sizeof(item), "#%d%s", index, index == 0 ? " (default)" : "");
					const bool isSelected = index == materialIndex;
					if (ImGui::Selectable(item, isSelected))
					{
						materialIndex = index;
						isChanged = true;
					}
					if (isSelected)
					{
						ImGui::SetItemDefaultFocus();
					}
				}
				ImGui::EndCombo();
			}
			return isChanged;
		}
	}

	// Edit values, create, delete. Edits wake the affected islands.
	void Editor::drawMaterials(Simulation& simulation)
	{
		const int materialCount = Bridge::getMaterialCount(simulation);
		int materialToDestroy = -1;

		for (int index = 0; index < materialCount; index++)
		{
			if (!Bridge::isMaterialAlive(simulation, index))
			{
				continue;
			}

			const Material current = *Bridge::getMaterial(simulation, index);
			Material edited = current;

			ImGui::PushID(index);
			if (ImGui::TreeNodeEx("##material", ImGuiTreeNodeFlags_DefaultOpen, "Material #%d%s", index, index == 0 ? " (default)" : ""))
			{
				bool isChanged = false;
				isChanged |= dragReal("Elasticity", current.elasticity, edited.elasticity, 0.01f, 0.0f, 1.0f);
				isChanged |= dragReal("Static friction", current.staticFriction, edited.staticFriction, 0.01f, 0.0f, 10.0f);
				isChanged |= dragReal("Dynamic friction", current.dynamicFriction, edited.dynamicFriction, 0.01f, 0.0f, 10.0f);
				if (isChanged)
				{
					Bridge::setMaterial(simulation, index, edited);
				}

				if (index != 0 && ImGui::Button("Delete"))
				{
					materialToDestroy = index;
				}
				ImGui::TreePop();
			}
			ImGui::PopID();
		}

		if (ImGui::Button("New material"))
		{
			Bridge::createMaterial(simulation);
		}
		if (materialToDestroy >= 0)
		{
			Bridge::destroyMaterial(simulation, materialToDestroy);
		}
	}
}
