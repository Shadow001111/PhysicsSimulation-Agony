#pragma once
#include "PS_AGONY3D/Types/Types.h"
#include "Common/HandleTable.h"

#include <vector>

namespace PS_AGONY3D::Interactivity
{
	// A moving target that pulls any number of bodies. The holder has one position and one velocity,
	// each held body has its own anchor (localOffset) and its own offset from the holder (targetOffset).
	class BodyHolder
	{
		Vec3 holderPosition{ 0, 0, 0 };
		Vec3 holderVelocity{ 0, 0, 0 };
	public:
		struct HeldBody
		{
			Handle body;
			Vec3 localOffset;  // Anchor in body space, relative to the body origin.
			Vec3 targetOffset; // Anchor target = holder position + targetOffset.
		};

		std::vector<HeldBody> heldBodies;

		bool isHolding() const noexcept
		{
			return !heldBodies.empty();
		}

		// Moves the holder and derives its velocity. deltaTime <= 0 gives zero velocity.
		void setPosition(const Vec3& newPosition, Real deltaTime)
		{
			if (deltaTime <= 0) [[unlikely]]
			{
				holderVelocity = Vec3(0);
			}
			else
			{
				holderVelocity = (newPosition - holderPosition) / deltaTime;
			}
			holderPosition = newPosition;
		}

		// Moves the holder with zero velocity. Call before the first grab, otherwise the stale position
		// produces a huge velocity on the first step.
		void teleport(const Vec3& newPosition) noexcept
		{
			holderPosition = newPosition;
			holderVelocity = Vec3(0);
		}

		const Vec3& getPosition() const noexcept
		{
			return holderPosition;
		}

		const Vec3& getVelocity() const noexcept
		{
			return holderVelocity;
		}
	};
}
