#include "MotorSoA.h"

#include <utility>

namespace PS_AGONY3D
{
	DenseIndex MotorSoA::append(DenseIndex bodyIndexA, DenseIndex bodyIndexB, const Vec3& axisA, Real speed, Real torqueLimit)
	{
		const DenseIndex newIndex = getCount();

		bodyIndexPair.emplace_back(bodyIndexA, bodyIndexB);
		localAxisA.push_back(axisA);
		targetSpeed.push_back(speed);
		maxTorque.push_back(torqueLimit);
		accumulatedImpulse.push_back(Real(0));

		handles.push();

		return newIndex;
	}

	void MotorSoA::swap(DenseIndex indexA, DenseIndex indexB)
	{
		if (indexA == indexB || indexA >= getCount() || indexB >= getCount()) [[unlikely]]
		{
			return;
		}
		handles.swap(indexA, indexB);

		#define SWAP_FIELD(name, type) std::swap(name[indexA], name[indexB]);
		PS_AGONY_MOTOR_SOA_SCALAR_FIELDS(SWAP_FIELD)
		PS_AGONY_MOTOR_SOA_MUTABLE_FIELDS(SWAP_FIELD)
		#undef SWAP_FIELD
	}

	void MotorSoA::popBack()
	{
		if (getCount() == 0) [[unlikely]]
		{
			return;
		}
		handles.popBack();

		#define POP_FIELD(name, type) name.pop_back();
		PS_AGONY_MOTOR_SOA_SCALAR_FIELDS(POP_FIELD)
		PS_AGONY_MOTOR_SOA_MUTABLE_FIELDS(POP_FIELD)
		#undef POP_FIELD
	}

	size_t MotorSoA::getMemoryUsage() const noexcept
	{
		size_t total = handles.getMemoryUsage();

		#define MEM_FIELD(name, type) total += getVectorMemoryUsage(name);
		PS_AGONY_MOTOR_SOA_SCALAR_FIELDS(MEM_FIELD)
		PS_AGONY_MOTOR_SOA_MUTABLE_FIELDS(MEM_FIELD)
		#undef MEM_FIELD

		return total;
	}

	MotorSoAViewer::MotorSoAViewer(const MotorSoA& data) noexcept :
		MotorSoAViewer(data, IndexRange{ 0, static_cast<DenseIndex>(data.getCount()) })
	{
	}

	MotorSoAViewer::MotorSoAViewer(const MotorSoA& data, IndexRange range) noexcept :
		count(range.end - range.begin)
	{
		#define INIT_VIEWER_FIELD(name, type) name = data.name.data() + range.begin;
		PS_AGONY_MOTOR_SOA_SCALAR_FIELDS(INIT_VIEWER_FIELD)
		#undef INIT_VIEWER_FIELD

		#define INIT_VIEWER_MUTABLE_FIELD(name, type) name = const_cast<type*>(data.name.data()) + range.begin;
		PS_AGONY_MOTOR_SOA_MUTABLE_FIELDS(INIT_VIEWER_MUTABLE_FIELD)
		#undef INIT_VIEWER_MUTABLE_FIELD
	}
}
