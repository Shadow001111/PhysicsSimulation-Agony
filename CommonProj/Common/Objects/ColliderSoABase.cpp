#include "ColliderSoABase.h"

#include <utility>

namespace PS_AGONY_COMMON
{
	void ColliderSoABase::appendBase(DenseIndex ownerBodyIndex, MaterialIndex material, ColliderShapeTypeId ownedShapeType, DenseIndex ownedShapeIndex)
	{
		bodyIndex.push_back(ownerBodyIndex);
		materialIndex.push_back(material);
		shapeType.push_back(ownedShapeType);
		shapeIndex.push_back(ownedShapeIndex);
		minExtent.push_back(0);
		maxExtent.push_back(0);
		callbackId.push_back(0);
		eventThreshold.push_back(NO_COLLISION_EVENT_THRESHOLD);

		handles.push();
	}

	void ColliderSoABase::swapBase(DenseIndex indexA, DenseIndex indexB)
	{
		handles.swap(indexA, indexB);

		#define SWAP_FIELD(name, type) std::swap(name[indexA], name[indexB]);
		PS_AGONY_COLLIDER_SOA_BASE_SCALAR_FIELDS(SWAP_FIELD)
		#undef SWAP_FIELD
	}

	void ColliderSoABase::popBackBase()
	{
		handles.popBack();

		#define POP_FIELD(name, type) name.pop_back();
		PS_AGONY_COLLIDER_SOA_BASE_SCALAR_FIELDS(POP_FIELD)
		#undef POP_FIELD
	}

	size_t ColliderSoABase::getBaseMemoryUsage() const noexcept
	{
		size_t total = handles.getMemoryUsage();

		#define MEM_FIELD(name, type) total += getVectorMemoryUsage(name);
		PS_AGONY_COLLIDER_SOA_BASE_SCALAR_FIELDS(MEM_FIELD)
		#undef MEM_FIELD

		return total;
	}

	ColliderSoABaseViewer::ColliderSoABaseViewer(const ColliderSoABase& data) noexcept :
		count(data.getCount()),
		handles(&data.handles)
	{
		#define INIT_VIEWER_FIELD(name, type) name = data.name.data();
		PS_AGONY_COLLIDER_SOA_BASE_SCALAR_FIELDS(INIT_VIEWER_FIELD)
		#undef INIT_VIEWER_FIELD
	}
}
