#pragma once
#include "Common/HandleTable.h"
#include "Common/Types/CollisionCallback.h"

namespace PS_AGONY2D
{
	using namespace PS_AGONY_COMMON;

	// One event per opted-in collider side, from that side's perspective.
	struct CollisionEvent
	{
		Handle self, other;
		Handle selfBody, otherBody;
		Vec2 point;					// Average of the manifold's contact points.
		Vec2 normal;				// Points from self towards other.
		Real accumulatedImpulse;    // Impact impulse: max over contacts of (approach speed * normal effective mass), pre-solve.
		CollisionCallbackIndex callbackId;
	};

	// Handlers run at the end of the physics step.
	struct SimulationAPIs;
	using CollisionCallback = void(*)(const CollisionEvent& event, SimulationAPIs& simulation, void* userData);
}
