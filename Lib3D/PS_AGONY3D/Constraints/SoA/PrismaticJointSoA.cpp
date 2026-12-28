#include "PrismaticJointSoA.h"

#include <utility>

namespace PS_AGONY3D
{
	DenseIndex PrismaticJointSoA::append(DenseIndex bodyIndexA, DenseIndex bodyIndexB, const Vec3& anchorA, const Vec3& anchorB, const Vec3& axisA, const Quat& reference, Real jointStiffness, Real jointDamping, Real lower, Real upper, bool isLimitEnabled)
	{
		const DenseIndex newIndex = getCount();

		bodyIndexPair.emplace_back(bodyIndexA, bodyIndexB);
		localAnchorA.push_back(anchorA);
		localAnchorB.push_back(anchorB);
		localAxisA.push_back(axisA);
		referenceRotation.push_back(reference);
		stiffness.push_back(jointStiffness);
		damping.push_back(jointDamping);
		lowerLimit.push_back(lower);
		upperLimit.push_back(upper);
		enableLimit.push_back(static_cast<uint8_t>(isLimitEnabled));

		handles.push();

		return newIndex;
	}

	void PrismaticJointSoA::swap(DenseIndex indexA, DenseIndex indexB)
	{
		if (indexA == indexB || indexA >= getCount() || indexB >= getCount()) [[unlikely]]
		{
			return;
		}
		handles.swap(indexA, indexB);

		#define SWAP_FIELD(name, type) std::swap(name[indexA], name[indexB]);
		PS_AGONY_PRISMATIC_JOINT_SOA_SCALAR_FIELDS(SWAP_FIELD)
		#undef SWAP_FIELD
	}

	void PrismaticJointSoA::popBack()
	{
		if (getCount() == 0) [[unlikely]]
		{
			return;
		}
		handles.popBack();

		#define POP_FIELD(name, type) name.pop_back();
		PS_AGONY_PRISMATIC_JOINT_SOA_SCALAR_FIELDS(POP_FIELD)
		#undef POP_FIELD
	}

	size_t PrismaticJointSoA::getMemoryUsage() const noexcept
	{
		size_t total = handles.getMemoryUsage();

		#define MEM_FIELD(name, type) total += getVectorMemoryUsage(name);
		PS_AGONY_PRISMATIC_JOINT_SOA_SCALAR_FIELDS(MEM_FIELD)
		#undef MEM_FIELD

		return total;
	}

	PrismaticJointSoAViewer::PrismaticJointSoAViewer(const PrismaticJointSoA& data) noexcept :
		PrismaticJointSoAViewer(data, IndexRange{ 0, static_cast<DenseIndex>(data.getCount()) })
	{
	}

	PrismaticJointSoAViewer::PrismaticJointSoAViewer(const PrismaticJointSoA& data, IndexRange range) noexcept :
		count(range.end - range.begin)
	{
		#define INIT_VIEWER_FIELD(name, type) name = data.name.data() + range.begin;
		PS_AGONY_PRISMATIC_JOINT_SOA_SCALAR_FIELDS(INIT_VIEWER_FIELD)
		#undef INIT_VIEWER_FIELD
	}
}
