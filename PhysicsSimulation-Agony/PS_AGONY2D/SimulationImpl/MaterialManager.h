#pragma once
#include "PS_AGONY2D/Types/Material.h"
#include "PS_AGONY2D/Types/Types.h"
#include "PS_AGONY2D/ContainerUtilities.h"

#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <algorithm>

namespace PS_AGONY2D
{
	// Owns materials. Indices are stable: destroyed slots are recycled after release, never erased.
	// Slot 0 is the default material and cannot be destroyed.
	// A destroyed slot is reset to Material{}, so stale indices behave like the default material.
	class MaterialManager
	{
		std::vector<Material> materials;
		CacheLineAlignedVector<MaterialIndex> freeList; // LIFO.
		CacheLineAlignedVector<uint8_t> alive;
	public:
		CacheLineAlignedVector<MaterialIndex> changedMaterials;
		CacheLineAlignedVector<MaterialIndex> destroyedMaterials;

		MaterialManager()
		{
			materials.reserve(16);
			alive.reserve(16);

			materials.emplace_back();
			alive.push_back(1);
		}

		MaterialIndex create(const Material& material)
		{
			const Material sanitizedMaterial = sanitize(material);

			if (!freeList.empty())
			{
				const MaterialIndex index = freeList.back();
				freeList.pop_back();
				materials[index] = sanitizedMaterial;
				alive[index] = 1;
				return index;
			}

			const MaterialIndex index = static_cast<MaterialIndex>(materials.size());
			materials.push_back(sanitizedMaterial);
			alive.push_back(1);
			return index;
		}

		// Returns false for out-of-range and dead slots.
		bool set(MaterialIndex index, const Material& material)
		{
			if (!isAlive(index)) return false;
			materials[index] = sanitize(material);
			changedMaterials.push_back(index);
			return true;
		}

		// Returns false for the default material, out-of-range and already dead slots.
		bool destroy(MaterialIndex index)
		{
			if (index == 0 || !isAlive(index)) return false;

			materials[index] = Material{};
			alive[index] = 0;
			destroyedMaterials.push_back(index);
			return true;
		}

		// Makes destroyed slots reusable. Call once no references to them remain.
		void releaseDestroyedMaterials()
		{
			freeList.insert(freeList.end(), destroyedMaterials.begin(), destroyedMaterials.end());
			destroyedMaterials.clear();
		}

		bool isAlive(MaterialIndex index) const noexcept
		{
			return static_cast<size_t>(index) < alive.size() && alive[index] != 0;
		}

		// Returns the input index if alive, otherwise 0 (default material).
		MaterialIndex validMaterialIndex(MaterialIndex materialIndex) const noexcept
		{
			return isAlive(materialIndex) ? materialIndex : MaterialIndex(0);
		}

		std::span<const Material> getMaterials() const noexcept { return materials; }

		// Returns std::nullopt for out-of-range and dead slots.
		std::optional<Material> get(MaterialIndex index) const noexcept
		{
			if (!isAlive(index)) return std::nullopt;
			return materials[index];
		}

		size_t getMemoryUsage() const noexcept
		{
			return
				getVectorMemoryUsage(materials) +
				getVectorMemoryUsage(freeList) +
				getVectorMemoryUsage(alive);
		}
	private:
		// Elasticity in [0, 1], frictions >= 0.
		static Material sanitize(Material material) noexcept
		{
			material.elasticity = std::clamp<Real>(material.elasticity, 0, 1);
			material.staticFriction = std::fmax<Real>(material.staticFriction, 0);
			material.dynamicFriction = std::fmax<Real>(material.dynamicFriction, 0);
			return material;
		}
	};
}