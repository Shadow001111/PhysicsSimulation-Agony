#include "SphericalJointSoA.h"

#include <utility>

namespace PS_AGONY3D
{
	DenseIndex SphericalJointSoA::append(DenseIndex bodyIndexA, DenseIndex bodyIndexB, const Vec3& anchorA, const Vec3& anchorB, Real jointStiffness, Real jointDamping)
	{
		const DenseIndex newIndex = getCount();

		bodyIndexPair.emplace_back(bodyIndexA, bodyIndexB);
		localAnchorA.push_back(anchorA);
		localAnchorB.push_back(anchorB);
		stiffness.push_back(jointStiffness);
		damping.push_back(jointDamping);

		handles.push();

		return newIndex;
	}

	void SphericalJointSoA::swap(DenseIndex indexA, DenseIndex indexB)
	{
		if (indexA == indexB || indexA >= getCount() || indexB >= getCount()) [[unlikely]]
		{
			return;
		}
		handles.swap(indexA, indexB);

		#define SWAP_FIELD(name, type) std::swap(name[indexA], name[indexB]);
		PS_AGONY_SPHERICAL_JOINT_SOA_SCALAR_FIELDS(SWAP_FIELD)
		#undef SWAP_FIELD
	}

	void SphericalJointSoA::popBack()
	{
		if (getCount() == 0) [[unlikely]]
		{
			return;
		}
		handles.popBack();

		#define POP_FIELD(name, type) name.pop_back();
		PS_AGONY_SPHERICAL_JOINT_SOA_SCALAR_FIELDS(POP_FIELD)
		#undef POP_FIELD
	}

	size_t SphericalJointSoA::getMemoryUsage() const noexcept
	{
		size_t total = handles.getMemoryUsage();

		#define MEM_FIELD(name, type) total += getVectorMemoryUsage(name);
		PS_AGONY_SPHERICAL_JOINT_SOA_SCALAR_FIELDS(MEM_FIELD)
		#undef MEM_FIELD

		return total;
	}

	SphericalJointSoAViewer::SphericalJointSoAViewer(const SphericalJointSoA& data) noexcept :
		SphericalJointSoAViewer(data, IndexRange{ 0, static_cast<DenseIndex>(data.getCount()) })
	{
	}

	SphericalJointSoAViewer::SphericalJointSoAViewer(const SphericalJointSoA& data, IndexRange range) noexcept :
		count(range.end - range.begin)
	{
		#define INIT_VIEWER_FIELD(name, type) name = data.name.data() + range.begin;
		PS_AGONY_SPHERICAL_JOINT_SOA_SCALAR_FIELDS(INIT_VIEWER_FIELD)
		#undef INIT_VIEWER_FIELD
	}
}
