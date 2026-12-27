#include "EditorBridge.h"

namespace PS_AGONY_EDITOR::Bridge
{
	namespace
	{
		// Same math as Simulation::mainBodyHolderGrabAt. The holder stores anchors relative to the body origin.
		// The anchor target is the holder position + (anchorWorld - grabWorld), so held bodies keep their offset.
		bool holdBody(Simulation& simulation, Handle body, Vec3 anchorWorld, Vec3 grabWorld)
		{
			const std::optional<BodyFrame> frame = getBodyFrame(simulation, body);
			if (!frame || frame->isStatic)
			{
				return false;
			}

			const Vec3 localAnchor = worldToLocal(*frame, anchorWorld) + frame->localCenterOfMass;
			simulation.getMainBodyHolder().heldBodies.push_back({ body, localAnchor, anchorWorld - grabWorld });
			return true;
		}
	}

	bool isPaused(Simulation& simulation)
	{
		return simulation.isPaused();
	}

	void setPaused(Simulation& simulation, bool isPaused)
	{
		simulation.setPause(isPaused);
	}

	bool beginHold(Simulation& simulation, Handle primary, Vec3 grabWorld, bool anchorAtGrab, std::span<const Handle> bodies)
	{
		auto& holder = simulation.getMainBodyHolder();
		if (holder.isHolding())
		{
			return false;
		}

		holder.teleport(grabWorld);

		const std::optional<BodyFrame> primaryFrame = getBodyFrame(simulation, primary);
		if (!primaryFrame)
		{
			return false;
		}

		const Vec3 primaryAnchor = anchorAtGrab ? grabWorld : primaryFrame->center;
		if (!holdBody(simulation, primary, primaryAnchor, grabWorld))
		{
			return false;
		}

		for (const Handle body : bodies)
		{
			if (slotEqual(body, primary))
			{
				continue;
			}

			const std::optional<BodyFrame> frame = getBodyFrame(simulation, body);
			if (frame)
			{
				holdBody(simulation, body, frame->center, grabWorld);
			}
		}
		return true;
	}

	void removeInvalidHeldBodies(Simulation& simulation)
	{
		ObjectAPI& objects = simulation.objects();
		std::erase_if(simulation.getMainBodyHolder().heldBodies, [&objects](const auto& held)
			{
				return !objects.isBodyValid(held.body);
			});
	}

	void moveHolder(Simulation& simulation, Vec3 target, Real deltaTime)
	{
		simulation.getMainBodyHolder().setPosition(target, deltaTime);
	}

	void rotateHolder(Simulation& simulation, const Quat& deltaRotation)
	{
		simulation.mainBodyHolderRotateAroundPivot(deltaRotation);
	}

	void releaseHeld(Simulation& simulation)
	{
		simulation.getMainBodyHolder().heldBodies.clear();
	}
}
