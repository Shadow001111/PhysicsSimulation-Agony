#include "ColliderSoA.h"

namespace PS_AGONY3D
{
	DenseIndex ColliderSoA::append(
		DenseIndex ownerBodyIndex,
		Vec3 offset,
		Quat rotation,
		MaterialIndex material,
		ColliderShapeType ownedShapeType,
		DenseIndex ownedShapeIndex
	)
	{
		const DenseIndex newIndex = getCount();

		appendBase(ownerBodyIndex, material, ColliderShapeTypeId(ownedShapeType), ownedShapeIndex);

		const Quat normalizedRotation = glm::normalize(rotation);

		localOffset.push_back(offset);
		comOffset.emplace_back(Vec3(0));
		localRotation.push_back(normalizedRotation);
		worldPosX.push_back(0);
		worldPosY.push_back(0);
		worldPosZ.push_back(0);
		worldRotation.push_back(normalizedRotation);
		aabbMinX.push_back(0);
		aabbMinY.push_back(0);
		aabbMinZ.push_back(0);
		aabbMaxX.push_back(0);
		aabbMaxY.push_back(0);
		aabbMaxZ.push_back(0);

		return newIndex;
	}

	void ColliderSoA::swap(DenseIndex indexA, DenseIndex indexB)
	{
		if (indexA == indexB || indexA >= getCount() || indexB >= getCount()) [[unlikely]]
		{
			return;
		}

		swapBase(indexA, indexB);

		#define SWAP_FIELD(name, type) std::swap(name[indexA], name[indexB]);
		PS_AGONY_COLLIDER_SOA_SCALAR_FIELDS(SWAP_FIELD)
		#undef SWAP_FIELD
	}

	void ColliderSoA::popBack()
	{
		if (bodyIndex.empty()) [[unlikely]]
		{
			return;
		}

		popBackBase();

		#define POP_FIELD(name, type) name.pop_back();
		PS_AGONY_COLLIDER_SOA_SCALAR_FIELDS(POP_FIELD)
		#undef POP_FIELD
	}

	size_t ColliderSoA::getMemoryUsage() const noexcept
	{
		size_t total = getBaseMemoryUsage();

		#define MEM_FIELD(name, type) total += getVectorMemoryUsage(name);
		PS_AGONY_COLLIDER_SOA_SCALAR_FIELDS(MEM_FIELD)
		#undef MEM_FIELD

		return total;
	}

	ColliderSoAViewer::ColliderSoAViewer(const ColliderSoA& data) noexcept :
		ColliderSoABaseViewer(data)
	{
		#define INIT_VIEWER_FIELD(name, type) name = data.name.data();
		PS_AGONY_COLLIDER_SOA_SCALAR_FIELDS(INIT_VIEWER_FIELD)
		#undef INIT_VIEWER_FIELD
	}

	AABBSoAViewer::AABBSoAViewer(const ColliderSoA& data) noexcept :
		count(data.getCount()),
		minX(data.aabbMinX.data()),
		minY(data.aabbMinY.data()),
		minZ(data.aabbMinZ.data()),
		maxX(data.aabbMaxX.data()),
		maxY(data.aabbMaxY.data()),
		maxZ(data.aabbMaxZ.data())
	{}
}
