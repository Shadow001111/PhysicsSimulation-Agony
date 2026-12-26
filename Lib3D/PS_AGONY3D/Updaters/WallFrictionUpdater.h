#pragma once
#include "PS_AGONY3D/Updaters/TargetUpdaterBase.h"

#include "Ecstasy/Core/Portability.h"

#include <cmath>

namespace PS_AGONY3D
{
	// Constant deceleration against the velocity relative to a moving container wall.
	// 'deceleration' is in length/s^2 and must be non-negative. Independent of body mass.
	class WallFrictionUpdater final : public TargetUpdaterBase
	{
	public:
		Real deceleration;
		Handle container;

		WallFrictionUpdater(Handle container, Real deceleration) noexcept :
			deceleration(deceleration), container(container)
		{}

		void update(const TargetUpdaterContext& context) override
		{
			const Vec3* ECSTASY_RESTRICT positionPtr = context.bodies.com.data();
			Vec3* ECSTASY_RESTRICT velocityPtr = context.bodies.velocity.data();

			const DenseIndex containerIndex = context.bodies.indexOf(container);
			if (containerIndex == Handle::NULL_DENSE_INDEX)
			{
				return;
			}

			const Vec3 center = positionPtr[containerIndex];
			const Vec3 centerVelocity = velocityPtr[containerIndex];
			const Vec3 centerAngularVelocity = context.bodies.angularVelocity[containerIndex];

			const Real maxReduction = deceleration * context.deltaTime;
			constexpr Real minSpeed = Real(1e-12);

			for (const DenseIndex bodyIndex : context.targets)
			{
				const Vec3 wallVelocity = centerVelocity + glm::cross(centerAngularVelocity, positionPtr[bodyIndex] - center);
				const Vec3 relativeVelocity = velocityPtr[bodyIndex] - wallVelocity;

				const Real speed = glm::length(relativeVelocity);
				const Real scale = std::fmin(maxReduction, speed) / std::fmax(speed, minSpeed);

				velocityPtr[bodyIndex] -= relativeVelocity * scale;
			}
		}
	};
}
