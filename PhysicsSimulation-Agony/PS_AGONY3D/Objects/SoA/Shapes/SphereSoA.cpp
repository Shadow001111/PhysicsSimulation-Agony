#include "SphereSoA.h"

namespace PS_AGONY3D
{
	void SphereSoA::append(
		DenseIndex colliderIndex,
		Real radius
	)
	{
		this->colliderIndices.push_back(colliderIndex);
		this->radius.push_back(radius);
	}

	void SphereSoA::popBack()
	{
		if (colliderIndices.empty()) [[unlikely]]
		{
			return;
		}

		#define POP_FIELD(name, type) name.pop_back();
		PS_AGONY_SPHERE_SOA_SCALAR_FIELDS(POP_FIELD)
		#undef POP_FIELD
	}

	size_t SphereSoA::getMemoryUsage() const noexcept
	{
		size_t total = 0;

		#define MEM_FIELD(name, type) total += getVectorMemoryUsage(name);
		PS_AGONY_SPHERE_SOA_SCALAR_FIELDS(MEM_FIELD)
		#undef MEM_FIELD

		return total;
	}

	SphereSoAViewer::SphereSoAViewer(const SphereSoA& data) noexcept :
		count(data.getCount()), groups(data.groups)
	{
		#define INIT_VIEWER_FIELD(name, type) name = data.name.data();
		PS_AGONY_SPHERE_SOA_SCALAR_FIELDS(INIT_VIEWER_FIELD)
		#undef INIT_VIEWER_FIELD
	}
}
