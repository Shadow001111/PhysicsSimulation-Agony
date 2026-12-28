#include "EditorBridge.h"

#include <algorithm>
#include <cmath>

namespace PS_AGONY_EDITOR::Bridge
{
	namespace
	{
		constexpr Real MIN_AXIS_LENGTH = Real(1e-6);
	}

	std::string getConstraintName(Simulation& simulation, ConstraintType type)
	{
		return simulation.getConstraintSystem(type).getName();
	}

	uint32_t getConstraintTraits(ConstraintType type)
	{
		switch (type)
		{
		case ConstraintType::Spring:
			return TRAIT_ANCHORS | TRAIT_REST_LENGTH | TRAIT_STIFFNESS;
		case ConstraintType::RevoluteJoint:
			return TRAIT_ANCHORS | TRAIT_AXIS | TRAIT_AXIS_B | TRAIT_STIFFNESS;
		case ConstraintType::PrismaticJoint:
			return TRAIT_ANCHORS | TRAIT_AXIS | TRAIT_STIFFNESS | TRAIT_LIMITS | TRAIT_REFERENCE_ROTATION;
		case ConstraintType::Motor:
			return TRAIT_AXIS | TRAIT_MOTOR;
		case ConstraintType::SphericalJoint:
			return TRAIT_ANCHORS | TRAIT_STIFFNESS;
		default:
			return 0;
		}
	}

	ConstraintSettings getDefaultConstraintSettings(ConstraintType)
	{
		return ConstraintSettings{};
	}

	ConstraintCreateResult createConstraint(
		Simulation& simulation,
		ConstraintType type,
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

		ConstraintAPI& constraints = simulation.constraints();
		std::optional<Handle> result;

		const Vec3 anchorDelta = localToWorld(*frameB, localAnchorB) - localToWorld(*frameA, localAnchorA);
		const Real anchorDistance = glm::length(anchorDelta);

		Vec3 worldAxis(settings.axis[0], settings.axis[1], settings.axis[2]);
		if (type == ConstraintType::PrismaticJoint && anchorDistance > MIN_AXIS_LENGTH)
		{
			worldAxis = anchorDelta / anchorDistance;
		}
		// A zero axis is replaced by the constraint system.
		const Vec3 localAxisA = glm::conjugate(frameA->rotation) * worldAxis;

		const Real stiffness = static_cast<Real>(settings.stiffness);
		const Real damping = static_cast<Real>(settings.damping);

		switch (type)
		{
		case ConstraintType::Spring:
		{
			SpringConstraintSystem::CreateParams params{};
			params.bodyHandleA = bodyA;
			params.bodyHandleB = bodyB;
			params.localAnchorA = localAnchorA;
			params.localAnchorB = localAnchorB;
			params.restLength = anchorDistance;
			params.stiffness = stiffness;
			params.damping = damping;
			result = constraints.createSpring(params);
			break;
		}
		case ConstraintType::RevoluteJoint:
		{
			RevoluteJointConstraintSystem::CreateParams params{};
			params.bodyHandleA = bodyA;
			params.bodyHandleB = bodyB;
			params.localAnchorA = localAnchorA;
			params.localAnchorB = localAnchorB;
			params.localAxisA = localAxisA;
			params.stiffness = stiffness;
			params.damping = damping;
			result = constraints.createRevoluteJoint(params);
			break;
		}
		case ConstraintType::PrismaticJoint:
		{
			PrismaticJointConstraintSystem::CreateParams params{};
			params.bodyHandleA = bodyA;
			params.bodyHandleB = bodyB;
			params.localAnchorA = localAnchorA;
			params.localAnchorB = localAnchorB;
			params.localAxisA = localAxisA;
			params.stiffness = stiffness;
			params.damping = damping;
			params.lowerLimit = static_cast<Real>(settings.lowerLimit);
			params.upperLimit = static_cast<Real>(settings.upperLimit);
			params.enableLimit = settings.enableLimit;
			result = constraints.createPrismaticJoint(params);
			break;
		}
		case ConstraintType::Motor:
		{
			MotorConstraintSystem::CreateParams params{};
			params.bodyHandleA = bodyA;
			params.bodyHandleB = bodyB;
			params.localAxisA = localAxisA;
			params.targetSpeed = static_cast<Real>(settings.targetSpeed);
			params.maxTorque = static_cast<Real>(settings.maxTorque);
			result = constraints.createMotor(params);
			break;
		}
		case ConstraintType::SphericalJoint:
		{
			SphericalJointConstraintSystem::CreateParams params{};
			params.bodyHandleA = bodyA;
			params.bodyHandleB = bodyB;
			params.localAnchorA = localAnchorA;
			params.localAnchorB = localAnchorB;
			params.stiffness = stiffness;
			params.damping = damping;
			result = constraints.createSphericalJoint(params);
			break;
		}
		default:
			break;
		}
		return result ? ConstraintCreateResult::Created : ConstraintCreateResult::Failed;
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

		ConstraintAPI& constraints = simulation.constraints();
		for (const BodyAttachment& attachment : objects.getBodies().attachments[bodyIndex])
		{
			Handle handle{};
			switch (ConstraintType(attachment.type))
			{
			case ConstraintType::Spring: handle = constraints.getSpringHandle(attachment.objectIndex); break;
			case ConstraintType::RevoluteJoint: handle = constraints.getRevoluteJointHandle(attachment.objectIndex); break;
			case ConstraintType::PrismaticJoint: handle = constraints.getPrismaticJointHandle(attachment.objectIndex); break;
			case ConstraintType::Motor: handle = constraints.getMotorHandle(attachment.objectIndex); break;
			case ConstraintType::SphericalJoint: handle = constraints.getSphericalJointHandle(attachment.objectIndex); break;
			default: continue;
			}
			out.push_back(ConstraintRef{ ConstraintType(attachment.type), handle });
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
		ConstraintAPI& constraints = simulation.constraints();
		ConstraintState state;

		switch (constraint.type)
		{
		case ConstraintType::Spring:
		{
			const auto data = constraints.getSpringDataH(constraint.handle);
			if (!data)
			{
				return std::nullopt;
			}
			state.bodyA = data->bodyHandleA;
			state.bodyB = data->bodyHandleB;
			state.localAnchorA = data->localAnchorA;
			state.localAnchorB = data->localAnchorB;
			state.restLength = data->restLength;
			state.stiffness = data->stiffness;
			state.damping = data->damping;
			break;
		}
		case ConstraintType::RevoluteJoint:
		{
			const auto data = constraints.getRevoluteJointDataH(constraint.handle);
			if (!data)
			{
				return std::nullopt;
			}
			state.bodyA = data->bodyHandleA;
			state.bodyB = data->bodyHandleB;
			state.localAnchorA = data->localAnchorA;
			state.localAnchorB = data->localAnchorB;
			state.localAxisA = data->localAxisA;
			state.localAxisB = data->localAxisB;
			state.stiffness = data->stiffness;
			state.damping = data->damping;
			break;
		}
		case ConstraintType::PrismaticJoint:
		{
			const auto data = constraints.getPrismaticJointDataH(constraint.handle);
			if (!data)
			{
				return std::nullopt;
			}
			state.bodyA = data->bodyHandleA;
			state.bodyB = data->bodyHandleB;
			state.localAnchorA = data->localAnchorA;
			state.localAnchorB = data->localAnchorB;
			state.localAxisA = data->localAxisA;
			state.stiffness = data->stiffness;
			state.damping = data->damping;
			state.enableLimit = data->enableLimit;
			state.lowerLimit = data->lowerLimit;
			state.upperLimit = data->upperLimit;
			break;
		}
		case ConstraintType::Motor:
		{
			const auto data = constraints.getMotorDataH(constraint.handle);
			if (!data)
			{
				return std::nullopt;
			}
			state.bodyA = data->bodyHandleA;
			state.bodyB = data->bodyHandleB;
			state.localAxisA = data->localAxisA;
			state.targetSpeed = data->targetSpeed;
			state.maxTorque = data->maxTorque;
			state.accumulatedImpulse = data->accumulatedImpulse;
			break;
		}
		case ConstraintType::SphericalJoint:
		{
			const auto data = constraints.getSphericalJointDataH(constraint.handle);
			if (!data)
			{
				return std::nullopt;
			}
			state.bodyA = data->bodyHandleA;
			state.bodyB = data->bodyHandleB;
			state.localAnchorA = data->localAnchorA;
			state.localAnchorB = data->localAnchorB;
			state.stiffness = data->stiffness;
			state.damping = data->damping;
			break;
		}
		default:
			return std::nullopt;
		}
		return state;
	}

	void setConstraintAnchorA(Simulation& simulation, ConstraintRef constraint, Vec3 anchor)
	{
		ConstraintAPI& constraints = simulation.constraints();
		switch (constraint.type)
		{
		case ConstraintType::Spring: constraints.setSpringLocalAnchorA(constraint.handle, anchor); break;
		case ConstraintType::RevoluteJoint: constraints.setRevoluteJointLocalAnchorA(constraint.handle, anchor); break;
		case ConstraintType::PrismaticJoint: constraints.setPrismaticJointLocalAnchorA(constraint.handle, anchor); break;
		case ConstraintType::SphericalJoint: constraints.setSphericalJointLocalAnchorA(constraint.handle, anchor); break;
		default: break;
		}
	}

	void setConstraintAnchorB(Simulation& simulation, ConstraintRef constraint, Vec3 anchor)
	{
		ConstraintAPI& constraints = simulation.constraints();
		switch (constraint.type)
		{
		case ConstraintType::Spring: constraints.setSpringLocalAnchorB(constraint.handle, anchor); break;
		case ConstraintType::RevoluteJoint: constraints.setRevoluteJointLocalAnchorB(constraint.handle, anchor); break;
		case ConstraintType::PrismaticJoint: constraints.setPrismaticJointLocalAnchorB(constraint.handle, anchor); break;
		case ConstraintType::SphericalJoint: constraints.setSphericalJointLocalAnchorB(constraint.handle, anchor); break;
		default: break;
		}
	}

	void setConstraintAxisA(Simulation& simulation, ConstraintRef constraint, Vec3 axis)
	{
		ConstraintAPI& constraints = simulation.constraints();
		switch (constraint.type)
		{
		case ConstraintType::RevoluteJoint: constraints.setRevoluteJointLocalAxisA(constraint.handle, axis); break;
		case ConstraintType::PrismaticJoint: constraints.setPrismaticJointLocalAxisA(constraint.handle, axis); break;
		case ConstraintType::Motor: constraints.setMotorLocalAxisA(constraint.handle, axis); break;
		default: break;
		}
	}

	void setConstraintAxisB(Simulation& simulation, ConstraintRef constraint, Vec3 axis)
	{
		ConstraintAPI& constraints = simulation.constraints();
		switch (constraint.type)
		{
		case ConstraintType::RevoluteJoint: constraints.setRevoluteJointLocalAxisB(constraint.handle, axis); break;
		default: break;
		}
	}

	void setConstraintRestLength(Simulation& simulation, ConstraintRef constraint, Real restLength)
	{
		ConstraintAPI& constraints = simulation.constraints();
		switch (constraint.type)
		{
		case ConstraintType::Spring: constraints.setSpringRestLength(constraint.handle, restLength); break;
		default: break;
		}
	}

	void setConstraintStiffness(Simulation& simulation, ConstraintRef constraint, Real stiffness)
	{
		ConstraintAPI& constraints = simulation.constraints();
		switch (constraint.type)
		{
		case ConstraintType::Spring: constraints.setSpringStiffness(constraint.handle, stiffness); break;
		case ConstraintType::RevoluteJoint: constraints.setRevoluteJointStiffness(constraint.handle, stiffness); break;
		case ConstraintType::PrismaticJoint: constraints.setPrismaticJointStiffness(constraint.handle, stiffness); break;
		case ConstraintType::SphericalJoint: constraints.setSphericalJointStiffness(constraint.handle, stiffness); break;
		default: break;
		}
	}

	void setConstraintDamping(Simulation& simulation, ConstraintRef constraint, Real damping)
	{
		ConstraintAPI& constraints = simulation.constraints();
		switch (constraint.type)
		{
		case ConstraintType::Spring: constraints.setSpringDamping(constraint.handle, damping); break;
		case ConstraintType::RevoluteJoint: constraints.setRevoluteJointDamping(constraint.handle, damping); break;
		case ConstraintType::PrismaticJoint: constraints.setPrismaticJointDamping(constraint.handle, damping); break;
		case ConstraintType::SphericalJoint: constraints.setSphericalJointDamping(constraint.handle, damping); break;
		default: break;
		}
	}

	void setConstraintLimits(Simulation& simulation, ConstraintRef constraint, Real lowerLimit, Real upperLimit)
	{
		ConstraintAPI& constraints = simulation.constraints();
		switch (constraint.type)
		{
		case ConstraintType::PrismaticJoint: constraints.setPrismaticJointLimits(constraint.handle, lowerLimit, upperLimit); break;
		default: break;
		}
	}

	void setConstraintLimitEnabled(Simulation& simulation, ConstraintRef constraint, bool isEnabled)
	{
		ConstraintAPI& constraints = simulation.constraints();
		switch (constraint.type)
		{
		case ConstraintType::PrismaticJoint: constraints.setPrismaticJointEnableLimit(constraint.handle, isEnabled); break;
		default: break;
		}
	}

	void setConstraintTargetSpeed(Simulation& simulation, ConstraintRef constraint, Real targetSpeed)
	{
		ConstraintAPI& constraints = simulation.constraints();
		switch (constraint.type)
		{
		case ConstraintType::Motor: constraints.setMotorTargetSpeed(constraint.handle, targetSpeed); break;
		default: break;
		}
	}

	void setConstraintMaxTorque(Simulation& simulation, ConstraintRef constraint, Real maxTorque)
	{
		ConstraintAPI& constraints = simulation.constraints();
		switch (constraint.type)
		{
		case ConstraintType::Motor: constraints.setMotorMaxTorque(constraint.handle, maxTorque); break;
		default: break;
		}
	}

	void resetConstraintReferenceRotation(Simulation& simulation, ConstraintRef constraint)
	{
		ConstraintAPI& constraints = simulation.constraints();
		switch (constraint.type)
		{
		case ConstraintType::PrismaticJoint: constraints.resetPrismaticJointReferenceRotation(constraint.handle); break;
		default: break;
		}
	}

	void destroyConstraint(Simulation& simulation, ConstraintRef constraint)
	{
		ConstraintAPI& constraints = simulation.constraints();
		switch (constraint.type)
		{
		case ConstraintType::Spring: constraints.destroySpring(constraint.handle); break;
		case ConstraintType::RevoluteJoint: constraints.destroyRevoluteJoint(constraint.handle); break;
		case ConstraintType::PrismaticJoint: constraints.destroyPrismaticJoint(constraint.handle); break;
		case ConstraintType::Motor: constraints.destroyMotor(constraint.handle); break;
		case ConstraintType::SphericalJoint: constraints.destroySphericalJoint(constraint.handle); break;
		default: break;
		}
	}
}
