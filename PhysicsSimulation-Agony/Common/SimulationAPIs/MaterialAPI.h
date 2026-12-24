#pragma once
#include "Common/SimulationImpl/MaterialManager.h"

namespace PS_AGONY_COMMON
{
	class MaterialAPI
	{
		MaterialManager& materialManager;
	public:
		explicit MaterialAPI(MaterialManager& materialManager) noexcept :
			materialManager(materialManager)
		{
		}

		MaterialAPI(const MaterialAPI&) = delete;
		MaterialAPI& operator=(const MaterialAPI&) = delete;

		MaterialIndex create(const Material& material)
		{
			return materialManager.create(material);
		}

		// Colliders using this material fall back to the default material (0). Returns false if not destroyable.
		// Wakes the islands of all colliders using it.
		bool destroy(MaterialIndex materialIndex)
		{
			return materialManager.destroy(materialIndex);
		}

		// Values are clamped (elasticity [0, 1], frictions >= 0). Wakes the islands of all colliders using it.
		// Returns false for dead or out-of-range slots.
		bool set(MaterialIndex materialIndex, const Material& material)
		{
			return materialManager.set(materialIndex, material);
		}

		size_t count() const noexcept { return materialManager.getMaterials().size(); }
		bool isAlive(MaterialIndex materialIndex) const noexcept { return materialManager.isAlive(materialIndex); }
		std::optional<Material> get(MaterialIndex materialIndex) const noexcept { return materialManager.get(materialIndex); }
	};
}