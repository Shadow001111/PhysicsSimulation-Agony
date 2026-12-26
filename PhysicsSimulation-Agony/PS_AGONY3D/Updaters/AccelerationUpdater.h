#pragma once
#include "PS_AGONY3D/Updaters/RangeUpdaterBase.h"

#include "Ecstasy/Core/Portability.h"

#include <iostream>

namespace PS_AGONY3D
{
	class AccelerationUpdater final : public RangeUpdaterBase
	{
	public:
		Vec3 acceleration;

		explicit AccelerationUpdater(Vec3 acceleration) noexcept :
			acceleration(acceleration)
		{}

		void update(const RangeUpdaterContext& context) override
		{
			auto accelerationOpt = context.bodies.getAccelerationPtr();
			if (!accelerationOpt) [[unlikely]]
			{
				std::cerr << "[AccelerationUpdater][update]: 'acceleration' scratch is unavailable.\n";
				return;
			}

			Vec3* ECSTASY_RESTRICT accelerationPtr = accelerationOpt.get();

			for (DenseIndex bodyIndex = context.dynamicRange.begin; bodyIndex < context.dynamicRange.end; bodyIndex++)
			{
				accelerationPtr[bodyIndex] += acceleration;
			}
		}
	};
}
