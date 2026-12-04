#pragma once
#include "PS_AGONY2D/Updaters/BodyUpdater.h"
#include "Ecstasy/Core/Portablity.h"

#include <algorithm>
#include <cmath>

namespace PS_AGONY2D
{
	// Constant deceleration against the velocity relative to a moving container wall.
	// 'deceleration' is in length/s^2 and must be non-negative. Independent of body mass.
	class WallFrictionUpdater final : public IBodyUpdater
	{
	public:
		Real deceleration;
		Handle container;

		WallFrictionUpdater(Handle container, Real deceleration) noexcept :
			deceleration(deceleration), container(container) {}

		void update(const UpdaterContext& context) override
		{
			const Real* ECSTASY_RESTRICT positionXPtr = context.bodies.comX.data();
			const Real* ECSTASY_RESTRICT positionYPtr = context.bodies.comY.data();
			Real* ECSTASY_RESTRICT velocityXPtr = context.bodies.velocityX.data();
			Real* ECSTASY_RESTRICT velocityYPtr = context.bodies.velocityY.data();

			const ObjectDenseIndex c = context.simulation.objects().getBodyIndex(container);
			const Real centerX = positionXPtr[c];
			const Real centerY = positionYPtr[c];
			const Real centerVelocityX = velocityXPtr[c];
			const Real centerVelocityY = velocityYPtr[c];
			const Real omega = context.bodies.angularVelocity.data()[c];

			const Real maxReduction = deceleration * context.deltaTime;
			constexpr Real tiny = Real(1e-12);

			for (const ObjectDenseIndex i : context.targets)
			{
				const Real rx = positionXPtr[i] - centerX;
				const Real ry = positionYPtr[i] - centerY;

				const Real relativeX = velocityXPtr[i] - (centerVelocityX - omega * ry);
				const Real relativeY = velocityYPtr[i] - (centerVelocityY + omega * rx);

				const Real speed = std::sqrt(relativeX * relativeX + relativeY * relativeY);
				const Real scale = std::fmin(maxReduction, speed) / std::fmax(speed, tiny);

				velocityXPtr[i] -= relativeX * scale;
				velocityYPtr[i] -= relativeY * scale;
			}
		}
	};
}
