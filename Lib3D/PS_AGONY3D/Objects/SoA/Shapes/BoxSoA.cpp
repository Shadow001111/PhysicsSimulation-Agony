#include "BoxSoA.h"

namespace PS_AGONY3D
{
	void BoxSoA::append(
		DenseIndex colliderIndex,
		Real halfWidth,
		Real halfHeight,
		Real halfDepth
	)
	{
		this->colliderIndices.push_back(colliderIndex);
		this->halfWidth.push_back(halfWidth);
		this->halfHeight.push_back(halfHeight);
		this->halfDepth.push_back(halfDepth);
	}

	void BoxSoA::popBack()
	{
		if (colliderIndices.empty()) [[unlikely]]
		{
			return;
		}

		#define POP_FIELD(name, type) name.pop_back();
		PS_AGONY_BOX_SOA_SCALAR_FIELDS(POP_FIELD)
		#undef POP_FIELD
	}

	size_t BoxSoA::getMemoryUsage() const noexcept
	{
		size_t total = 0;

		#define MEM_FIELD(name, type) total += getVectorMemoryUsage(name);
		PS_AGONY_BOX_SOA_SCALAR_FIELDS(MEM_FIELD)
		#undef MEM_FIELD

		return total;
	}

	BoxSoAViewer::BoxSoAViewer(const BoxSoA& data) noexcept :
		count(data.getCount()), groups(data.groups)
	{
		#define INIT_VIEWER_FIELD(name, type) name = data.name.data();
		PS_AGONY_BOX_SOA_SCALAR_FIELDS(INIT_VIEWER_FIELD)
		#undef INIT_VIEWER_FIELD
	}
}
