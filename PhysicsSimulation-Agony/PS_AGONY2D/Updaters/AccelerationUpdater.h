#pragma once
#include "PS_AGONY2D/Updaters/RangeUpdaterBase.h"

#include "Ecstasy/Core/Portability.h"

#include <iostream>

namespace PS_AGONY2D
{
	class AccelerationUpdater final : public RangeUpdaterBase
	{
	public:
		Vec2 acceleration;

		explicit AccelerationUpdater(Vec2 acceleration) noexcept :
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

			Vec2* ECSTASY_RESTRICT accelerationPtr = accelerationOpt.get();

			for (ObjectDenseIndex i = context.dynamicRange.begin; i < context.dynamicRange.end; i++)
			{
				accelerationPtr[i] += acceleration;
			}
		}
	};
}