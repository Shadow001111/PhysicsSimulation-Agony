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
		return static_cast<int>(sim.getMaterialCount());
	}

	bool isMaterialAlive(Simulation& sim, int materialIndex)
	{
		return sim.isMaterialAlive(toMaterialIndex(materialIndex));
	}

	Material getMaterial(Simulation& sim, int materialIndex)
	{
		return sim.getMaterial(toMaterialIndex(materialIndex));
	}

	void setMaterial(Simulation& sim, int materialIndex, const Material& material)
	{
		sim.setMaterial(toMaterialIndex(materialIndex), material);
	}

	void createMaterial(Simulation& sim)
	{
		sim.createMaterial(Material{});
	}

	void destroyMaterial(Simulation& sim, int materialIndex)
	{
		sim.destroyMaterial(toMaterialIndex(materialIndex));
	}
}
