#pragma once
#include "Types.h"

#include "Common/HandleTable.h"
#include "Common/Types/CollisionCallback.h"

namespace PS_AGONY3D
{
	// One event per opted-in collider side, from that side's perspective.
	struct CollisionEvent
	{
		Handle self;
		Handle other;
		Handle selfBody;
		Handle otherBody;
		Vec3 point;               // Average of the manifold's contact points.
		Vec3 normal;              // Points from self towards other.
		Real accumulatedImpulse;  // Impact impulse: max over contacts of (approach speed * normal effective mass), pre-solve.
		CollisionCallbackIndex callbackId;
	};

	class Simulation;

	// Handlers run at the end of the physics step.
	using CollisionCallback = void(*)(const CollisionEvent& event, Simulation& simulation, void* userData);
}
