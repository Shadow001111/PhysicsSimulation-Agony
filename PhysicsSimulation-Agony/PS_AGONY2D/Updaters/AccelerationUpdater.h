#pragma once
#include "PS_AGONY2D/Updaters/RangeUpdaterBase.h"

#include "Ecstasy/Core/Portability.h"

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
			Vec2* ECSTASY_RESTRICT accelerationPtr = context.bodies.acceleration.data();

			for (ObjectDenseIndex i = context.dynamicRange.begin; i < context.dynamicRange.end; i++)
			{
				accelerationPtr[i] += acceleration;
			}
		}
	};
}