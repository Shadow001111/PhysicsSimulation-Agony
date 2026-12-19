#pragma once
#include "PS_AGONY2D/Updaters/RangeUpdaterBase.h"

#include "Ecstasy/Core/Portability.h"

#include <cmath>

namespace PS_AGONY2D
{
	// Exponential linear velocity decay. 'drag' is in 1/s and must be non-negative.
	class LinearDragUpdater final : public RangeUpdaterBase
	{
	public:
		Real drag;

		explicit LinearDragUpdater(Real drag) noexcept :
			drag(drag)
		{}

		void update(const RangeUpdaterContext& context) override
		{
			Vec2* ECSTASY_RESTRICT velocityPtr = context.bodies.velocity.data();

			const Real factor = std::exp(-drag * context.deltaTime);
			const ObjectDenseIndex end = context.dynamicRange.begin + context.dynamicRange.size();
			for (ObjectDenseIndex i = context.dynamicRange.begin; i < end; ++i)
			{
				velocityPtr[i] *= factor;
			}
		}
	};
}