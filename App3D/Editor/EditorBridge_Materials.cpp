#include "EditorBridge.h"

#include <algorithm>

namespace PS_AGONY_EDITOR::Bridge
{
	namespace
	{
		MaterialIndex toMaterialIndex(int materialIndex)
		{
			return static_cast<MaterialIndex>(std::max(materialIndex, 0));
		}
	}

	int getMaterialCount(Simulation& simulation)
	{
		return static_cast<int>(simulation.materials().count());
	}

	bool isMaterialAlive(Simulation& simulation, int materialIndex)
	{
		return simulation.materials().isAlive(toMaterialIndex(materialIndex));
	}

	std::optional<Material> getMaterial(Simulation& simulation, int materialIndex)
	{
		return simulation.materials().get(toMaterialIndex(materialIndex));
	}

	void setMaterial(Simulation& simulation, int materialIndex, const Material& material)
	{
		simulation.materials().set(toMaterialIndex(materialIndex), material);
	}

	void createMaterial(Simulation& simulation)
	{
		simulation.materials().create(Material{});
	}

	void destroyMaterial(Simulation& simulation, int materialIndex)
	{
		simulation.materials().destroy(toMaterialIndex(materialIndex));
	}
}
