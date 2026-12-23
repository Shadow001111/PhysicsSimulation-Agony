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

	int getMaterialCount(Simulation& sim)
	{
		return static_cast<int>(sim.materials().count());
	}

	bool isMaterialAlive(Simulation& sim, int materialIndex)
	{
		return sim.materials().isAlive(toMaterialIndex(materialIndex));
	}

	std::optional<Material> getMaterial(Simulation& sim, int materialIndex)
	{
		return sim.materials().get(toMaterialIndex(materialIndex));
	}

	void setMaterial(Simulation& sim, int materialIndex, const Material& material)
	{
		sim.materials().set(toMaterialIndex(materialIndex), material);
	}

	void createMaterial(Simulation& sim)
	{
		sim.materials().create(Material{});
	}

	void destroyMaterial(Simulation& sim, int materialIndex)
	{
		sim.materials().destroy(toMaterialIndex(materialIndex));
	}
}
