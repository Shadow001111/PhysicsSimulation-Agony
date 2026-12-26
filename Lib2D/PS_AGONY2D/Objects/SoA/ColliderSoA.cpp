#include "ColliderSoA.h"

#include "Common/Constants.h"
#include "Common/FastCosSin.h"

#include <cmath>

namespace PS_AGONY2D
{
	DenseIndex ColliderSoA::append(
		DenseIndex bodyIndexIn,
		Vec2 localOffset,
		Real localRotationIn,
		MaterialIndex materialIndexIn,
		ColliderShapeType shapeTypeIn,
		DenseIndex shapeIndexIn
	)
	{
		const DenseIndex newIndex = getCount();

		appendBase(bodyIndexIn, materialIndexIn, ColliderShapeTypeId(shapeTypeIn), shapeIndexIn);

		this->localOffset.push_back(localOffset);
		this->comOffset.emplace_back();

		Real wrappedLocal = std::fmod(localRotationIn, Constants::TWO_PI);
		if (wrappedLocal < Real(0)) wrappedLocal += Constants::TWO_PI;
		const auto [cos, sin] = FastCosSin::scalar(wrappedLocal);

		this->localRotation.push_back(wrappedLocal);

		this->worldPosX.push_back(0);
		this->worldPosY.push_back(0);
		this->worldRotation.push_back(wrappedLocal);
		this->worldRotationCos.push_back(cos);
		this->worldRotationSin.push_back(sin);

		this->aabbMinX.push_back(0);
		this->aabbMinY.push_back(0);
		this->aabbMaxX.push_back(0);
		this->aabbMaxY.push_back(0);

		return newIndex;
	}

	void ColliderSoA::swap(DenseIndex a, DenseIndex b)
	{
		if (a == b || a >= getCount() || b >= getCount()) [[unlikely]]
		{
			return;
		}

		swapBase(a, b);

		#define SWAP_FIELD_AB(name, type) std::swap(name[a], name[b]);
		PS_AGONY_COLLIDER_SOA_SCALAR_FIELDS(SWAP_FIELD_AB)
		#undef SWAP_FIELD_AB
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
		maxX(data.aabbMaxX.data()),
		maxY(data.aabbMaxY.data())
	{}
}