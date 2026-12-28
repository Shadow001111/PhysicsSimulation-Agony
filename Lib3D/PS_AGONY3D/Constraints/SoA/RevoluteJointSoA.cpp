#include "RevoluteJointSoA.h"

#include <utility>

namespace PS_AGONY3D
{
	DenseIndex RevoluteJointSoA::append(DenseIndex bodyIndexA, DenseIndex bodyIndexB, const Vec3& anchorA, const Vec3& anchorB, const Vec3& axisA, const Vec3& axisB, Real jointStiffness, Real jointDamping)
	{
		const DenseIndex newIndex = getCount();

		bodyIndexPair.emplace_back(bodyIndexA, bodyIndexB);
		localAnchorA.push_back(anchorA);
		localAnchorB.push_back(anchorB);
		localAxisA.push_back(axisA);
		localAxisB.push_back(axisB);
		stiffness.push_back(jointStiffness);
		damping.push_back(jointDamping);

		handles.push();

		return newIndex;
	}

	void RevoluteJointSoA::swap(DenseIndex indexA, DenseIndex indexB)
	{
		if (indexA == indexB || indexA >= getCount() || indexB >= getCount()) [[unlikely]]
		{
			return;
		}
		handles.swap(indexA, indexB);

		#define SWAP_FIELD(name, type) std::swap(name[indexA], name[indexB]);
		PS_AGONY_REVOLUTE_JOINT_SOA_SCALAR_FIELDS(SWAP_FIELD)
		#undef SWAP_FIELD
	}

	void RevoluteJointSoA::popBack()
	{
		if (getCount() == 0) [[unlikely]]
		{
			return;
		}
		handles.popBack();

		#define POP_FIELD(name, type) name.pop_back();
		PS_AGONY_REVOLUTE_JOINT_SOA_SCALAR_FIELDS(POP_FIELD)
		#undef POP_FIELD
	}

	size_t RevoluteJointSoA::getMemoryUsage() const noexcept
	{
		size_t total = handles.getMemoryUsage();

		#define MEM_FIELD(name, type) total += getVectorMemoryUsage(name);
		PS_AGONY_REVOLUTE_JOINT_SOA_SCALAR_FIELDS(MEM_FIELD)
		#undef MEM_FIELD

		return total;
	}

	RevoluteJointSoAViewer::RevoluteJointSoAViewer(const RevoluteJointSoA& data) noexcept :
		RevoluteJointSoAViewer(data, IndexRange{ 0, static_cast<DenseIndex>(data.getCount()) })
	{
	}

	RevoluteJointSoAViewer::RevoluteJointSoAViewer(const RevoluteJointSoA& data, IndexRange range) noexcept :
		count(range.end - range.begin)
	{
		#define INIT_VIEWER_FIELD(name, type) name = data.name.data() + range.begin;
		PS_AGONY_REVOLUTE_JOINT_SOA_SCALAR_FIELDS(INIT_VIEWER_FIELD)
		#undef INIT_VIEWER_FIELD
	}
}
