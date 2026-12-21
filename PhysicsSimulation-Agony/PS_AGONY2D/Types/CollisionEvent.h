#pragma once
#include "Types.h"

#include "PS_AGONY2D/HandleTable.h"

#include <cstdint>
#include <limits>

namespace PS_AGONY2D
{
	// 0 is reserved: "no collision callback".
	using CollisionCallbackIndex = uint16_t;

	// Collider default: never fires.
	inline constexpr Real NO_COLLISION_EVENT_THRESHOLD = std::numeric_limits<Real>::max();

	// One event per opted-in collider side, from that side's perspective.
	struct CollisionEvent
	{
		Handle self, other;
		Handle selfBody, otherBody;
		Vec2 point;            // Average of the manifold's contact points.
		Vec2 normal;           // Points from self towards other.
		Real accumulatedImpulse;          // Impact impulse: max over contacts of (approach speed * normal effective mass), pre-solve.
		CollisionCallbackIndex callbackId;
	};

	// Handlers run at the end of the physics step.
	class Simulation; // Forward declaration.
	using CollisionCallback = void(*)(const CollisionEvent& event, Simulation& simulation, void* userData);
}
