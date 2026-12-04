#pragma once
#include "PS_AGONY2D/Updaters/BodyUpdater.h"
#include "Ecstasy/Core/Portablity.h"

#include <cmath>

namespace PS_AGONY2D
{
	// Exponential linear velocity decay. 'drag' is in 1/s and must be non-negative.
	class LinearDragUpdater final : public IBodyUpdater
	{
	public:
		Real drag;

		explicit LinearDragUpdater(Real drag) noexcept :
			drag(drag) {}

		void update(const UpdaterContext& context) override
		{
			Real* ECSTASY_RESTRICT velocityXPtr = context.bodies.velocityX.data();
			Real* ECSTASY_RESTRICT velocityYPtr = context.bodies.velocityY.data();

			const Real factor = std::exp(-drag * context.deltaTime);
			for (const ObjectDenseIndex i : context.targets)
			{
				velocityXPtr[i] *= factor;
				velocityYPtr[i] *= factor;
			}
		}
	};
}
