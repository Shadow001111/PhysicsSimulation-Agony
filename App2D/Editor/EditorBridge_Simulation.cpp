#include "EditorBridge.h"

namespace PS_AGONY_EDITOR::Bridge
{
	namespace
	{
		// Same math as Simulation::mainBodyHolderGrabAt. The holder stores anchors relative to the body origin.
		// The anchor target is the holder position + (anchorWorld - grabWorld), so held bodies keep their offset.
		bool holdBody(Simulation& sim, Handle body, Vec2 anchorWorld, Vec2 grabWorld)
		{
			const std::optional<BodyFrame> frame = getBodyFrame(sim, body);
			if (!frame || frame->isStatic) return false;

			const Vec2 localAnchor = worldToLocal(*frame, anchorWorld) + frame->localCenterOfMass;
			sim.getMainBodyHolder().heldBodies.push_back({ body, localAnchor, anchorWorld - grabWorld });
			return true;
		}
	}

	bool isPaused(Simulation& sim)
	{
		return sim.isPaused();
	}

	void setPaused(Simulation& sim, bool isPaused)
	{
		sim.setPause(isPaused);
	}

	bool beginHold(Simulation& sim, Handle primary, Vec2 grabWorld, bool anchorAtGrab, std::span<const Handle> bodies)
	{
		auto& holder = sim.getMainBodyHolder();
		if (holder.isHolding()) return false;

		holder.teleport(grabWorld);

		const std::optional<BodyFrame> primaryFrame = getBodyFrame(sim, primary);
		if (!primaryFrame) return false;

		const Vec2 primaryAnchor = anchorAtGrab ? grabWorld : primaryFrame->center;
		if (!holdBody(sim, primary, primaryAnchor, grabWorld)) return false;

		for (const Handle body : bodies)
		{
			if (slotEqual(body, primary)) continue;

			const std::optional<BodyFrame> frame = getBodyFrame(sim, body);
			if (frame) holdBody(sim, body, frame->center, grabWorld);
		}
		return true;
	}

	void removeInvalidHeldBodies(Simulation& sim)
	{
		ObjectAPI& objects = sim.objects();
		std::erase_if(sim.getMainBodyHolder().heldBodies, [&objects](const auto& held)
			{
				return !objects.isBodyValid(held.body);
			});
	}

	void moveHolder(Simulation& sim, Vec2 target, Real deltaTime)
	{
		sim.getMainBodyHolder().setPosition(target, deltaTime);
	}

	void rotateHolder(Simulation& sim, Real angle)
	{
		sim.mainBodyHolderRotateAroundPivot(angle);
	}

	void releaseHeld(Simulation& sim)
	{
		sim.getMainBodyHolder().heldBodies.clear();
	}
}
