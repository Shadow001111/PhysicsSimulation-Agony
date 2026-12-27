#include "EditorBridge.h"

#include <algorithm>

namespace PS_AGONY_EDITOR::Bridge
{
	std::string getConstraintName(Simulation& simulation, ConstraintType type)
	{
		return simulation.getConstraintSystem(type).getName();
	}

	ConstraintCreateResult createConstraint(
		Simulation& simulation,
		Handle bodyA,
		Vec3 localAnchorA,
		Handle bodyB,
		Vec3 localAnchorB,
		const ConstraintSettings& settings)
	{
		const std::optional<BodyFrame> frameA = getBodyFrame(simulation, bodyA);
		const std::optional<BodyFrame> frameB = getBodyFrame(simulation, bodyB);
		if (!frameA || !frameB)
		{
			return ConstraintCreateResult::StaleBody;
		}
		if (slotEqual(bodyA, bodyB))
		{
			return ConstraintCreateResult::SameBody;
		}

		const auto handle = simulation.constraints().createSpring({
			.bodyHandleA = bodyA,
			.bodyHandleB = bodyB,
			.localAnchorA = localAnchorA,
			.localAnchorB = localAnchorB,
			.restLength = glm::distance(localToWorld(*frameA, localAnchorA), localToWorld(*frameB, localAnchorB)),
			.stiffness = static_cast<Real>(settings.stiffness),
			.damping = static_cast<Real>(settings.damping)
			});

		return handle ? ConstraintCreateResult::Created : ConstraintCreateResult::Failed;
	}

	void getBodyConstraints(Simulation& simulation, Handle body, std::vector<ConstraintRef>& out)
	{
		out.clear();
		ObjectAPI& objects = simulation.objects();
		const DenseIndex bodyIndex = objects.getBodyIndex(body);
		if (bodyIndex == Handle::NULL_DENSE_INDEX)
		{
			return;
		}

		for (const BodyAttachment& attachment : objects.getBodies().attachments[bodyIndex])
		{
			if (ConstraintType(attachment.type) == ConstraintType::Spring)
			{
				out.push_back(ConstraintRef{ ConstraintType::Spring, simulation.constraints().getSpringHandle(attachment.objectIndex) });
			}
		}

		std::sort(out.begin(), out.end(), [](const ConstraintRef& first, const ConstraintRef& second)
			{
				if (first.type != second.type)
				{
					return first.type < second.type;
				}
				return first.handle.slot < second.handle.slot;
			});
	}

	std::optional<ConstraintState> getConstraintState(Simulation& simulation, ConstraintRef constraint)
	{
		const auto data = simulation.constraints().getSpringDataH(constraint.handle);
		if (!data)
		{
			return std::nullopt;
		}
		return ConstraintState{
			data->bodyHandleA, data->bodyHandleB,
			data->localAnchorA, data->localAnchorB,
			data->restLength, data->stiffness, data->damping
		};
	}

	void setConstraintAnchorA(Simulation& simulation, ConstraintRef constraint, Vec3 anchor)
	{
		simulation.constraints().setSpringLocalAnchorA(constraint.handle, anchor);
	}

	void setConstraintAnchorB(Simulation& simulation, ConstraintRef constraint, Vec3 anchor)
	{
		simulation.constraints().setSpringLocalAnchorB(constraint.handle, anchor);
	}

	void setConstraintRestLength(Simulation& simulation, ConstraintRef constraint, Real restLength)
	{
		simulation.constraints().setSpringRestLength(constraint.handle, restLength);
	}

	void setConstraintStiffness(Simulation& simulation, ConstraintRef constraint, Real stiffness)
	{
		simulation.constraints().setSpringStiffness(constraint.handle, stiffness);
	}

	void setConstraintDamping(Simulation& simulation, ConstraintRef constraint, Real damping)
	{
		simulation.constraints().setSpringDamping(constraint.handle, damping);
	}

	void destroyConstraint(Simulation& simulation, ConstraintRef constraint)
	{
		simulation.constraints().destroySpring(constraint.handle);
	}
}
