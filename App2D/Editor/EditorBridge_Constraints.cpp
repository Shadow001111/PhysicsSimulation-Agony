#include "EditorBridge.h"

#include <algorithm>
#include <cmath>

namespace PS_AGONY_EDITOR::Bridge
{
	namespace
	{
		constexpr Real MIN_AXIS_LENGTH = Real(1e-6);
	}

	std::string getConstraintName(Simulation& sim, ConstraintType type)
	{
		return std::string(sim.getConstraintSystem(type).getName());
	}

	uint32_t getConstraintTraits(ConstraintType type)
	{
		switch (type)
		{
		case ConstraintType::Spring:
			return TRAIT_TWO_BODIES | TRAIT_REST_LENGTH | TRAIT_STIFFNESS;
		case ConstraintType::RevoluteJoint:
			return TRAIT_TWO_BODIES | TRAIT_STIFFNESS;
		case ConstraintType::PrismaticJoint:
			return TRAIT_TWO_BODIES | TRAIT_AXIS | TRAIT_STIFFNESS | TRAIT_LIMITS | TRAIT_REFERENCE_ANGLE;
		case ConstraintType::SliderJoint:
			return TRAIT_TWO_BODIES | TRAIT_AXIS | TRAIT_STIFFNESS | TRAIT_LIMITS;
		case ConstraintType::Motor:
			return TRAIT_MOTOR;
		default:
			return 0;
		}
	}

	ConstraintSettings getDefaultConstraintSettings(ConstraintType type)
	{
		ConstraintSettings settings;
		if (type == ConstraintType::Spring)
		{
			settings.stiffness = 100.0f;
			settings.damping = 1.0f;
		}
		return settings;
	}

	ConstraintCreateResult createConstraint(
		Simulation& sim,
		ConstraintType type,
		Handle bodyA,
		Vec2 localAnchorA,
		Handle bodyB,
		Vec2 localAnchorB,
		const ConstraintSettings& settings)
	{
		ConstraintAPI& constraints = sim.constraints();
		std::optional<Handle> result;

		if (type == ConstraintType::Motor)
		{
			MotorConstraintSystem::CreateParams params{};
			params.bodyHandle = bodyA;
			params.targetSpeed = static_cast<Real>(settings.targetSpeed);
			params.maxTorque = static_cast<Real>(settings.maxTorque);
			result = constraints.createMotor(params);
			return result ? ConstraintCreateResult::Created : ConstraintCreateResult::Failed;
		}

		const std::optional<BodyFrame> frameA = getBodyFrame(sim, bodyA);
		const std::optional<BodyFrame> frameB = getBodyFrame(sim, bodyB);
		if (!frameA || !frameB) return ConstraintCreateResult::StaleBody;
		if (slotEqual(bodyA, bodyB)) return ConstraintCreateResult::SameBody;

		const Vec2 anchorDelta = localToWorld(*frameB, localAnchorB) - localToWorld(*frameA, localAnchorA);
		const Real anchorDistance = glm::length(anchorDelta);
		const Vec2 localAxisA = anchorDistance > MIN_AXIS_LENGTH ?
			worldDirectionToLocal(*frameA, anchorDelta / anchorDistance) :
			Vec2(1, 0);

		const Real stiffness = static_cast<Real>(settings.stiffness);
		const Real damping = static_cast<Real>(settings.damping);
		const Real lowerLimit = static_cast<Real>(std::fmin(settings.lowerLimit, settings.upperLimit));
		const Real upperLimit = static_cast<Real>(std::fmax(settings.lowerLimit, settings.upperLimit));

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
			params.lowerLimit = lowerLimit;
			params.upperLimit = upperLimit;
			params.enableLimit = settings.enableLimit;
			result = constraints.createPrismaticJoint(params);
			break;
		}
		case ConstraintType::SliderJoint:
		{
			SliderJointConstraintSystem::CreateParams params{};
			params.bodyHandleA = bodyA;
			params.bodyHandleB = bodyB;
			params.localAnchorA = localAnchorA;
			params.localAnchorB = localAnchorB;
			params.localAxisA = localAxisA;
			params.stiffness = stiffness;
			params.damping = damping;
			params.lowerLimit = lowerLimit;
			params.upperLimit = upperLimit;
			params.enableLimit = settings.enableLimit;
			result = constraints.createSliderJoint(params);
			break;
		}
		default:
			break;
		}
		return result ? ConstraintCreateResult::Created : ConstraintCreateResult::Failed;
	}

	void getBodyConstraints(Simulation& sim, Handle body, std::vector<ConstraintRef>& out)
	{
		out.clear();
		ObjectAPI& objects = sim.objects();
		const DenseIndex bodyIndex = objects.getBodyIndex(body);
		if (bodyIndex == Handle::NULL_DENSE_INDEX) return;

		ConstraintAPI& constraints = sim.constraints();
		for (const BodyAttachment& attachment : objects.getBodies().attachments[bodyIndex])
		{
			Handle handle{};
			switch (ConstraintType(attachment.type))
			{
			case ConstraintType::Spring: handle = constraints.getSpringHandle(attachment.objectIndex); break;
			case ConstraintType::RevoluteJoint: handle = constraints.getRevoluteJointHandle(attachment.objectIndex); break;
			case ConstraintType::PrismaticJoint: handle = constraints.getPrismaticJointHandle(attachment.objectIndex); break;
			case ConstraintType::SliderJoint: handle = constraints.getSliderJointHandle(attachment.objectIndex); break;
			case ConstraintType::Motor: handle = constraints.getMotorHandle(attachment.objectIndex); break;
			default: continue;
			}
			out.push_back(ConstraintRef{ ConstraintType(attachment.type), handle });
		}

		std::sort(out.begin(), out.end(), [](const ConstraintRef& first, const ConstraintRef& second)
			{
				if (first.type != second.type) return first.type < second.type;
				return first.handle.slot < second.handle.slot;
			});
	}

	std::optional<ConstraintState> getConstraintState(Simulation& sim, ConstraintRef constraint)
	{
		ConstraintAPI& constraints = sim.constraints();
		ConstraintState state;

		switch (constraint.type)
		{
		case ConstraintType::Spring:
		{
			const auto data = constraints.getSpringDataH(constraint.handle);
			if (!data) return std::nullopt;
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
			if (!data) return std::nullopt;
			state.bodyA = data->bodyHandleA;
			state.bodyB = data->bodyHandleB;
			state.localAnchorA = data->localAnchorA;
			state.localAnchorB = data->localAnchorB;
			state.stiffness = data->stiffness;
			state.damping = data->damping;
			break;
		}
		case ConstraintType::PrismaticJoint:
		{
			const auto data = constraints.getPrismaticJointDataH(constraint.handle);
			if (!data) return std::nullopt;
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
		case ConstraintType::SliderJoint:
		{
			const auto data = constraints.getSliderJointDataH(constraint.handle);
			if (!data) return std::nullopt;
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
			if (!data) return std::nullopt;
			state.targetSpeed = data->targetSpeed;
			state.maxTorque = data->maxTorque;
			state.accumulatedImpulse = data->accumulatedImpulse;
			break;
		}
		default:
			return std::nullopt;
		}
		return state;
	}

	std::optional<ConstraintLink> getConstraintLink(Simulation& sim, ConstraintRef constraint)
	{
		const std::optional<ConstraintState> state = getConstraintState(sim, constraint);
		if (!state || (getConstraintTraits(constraint.type) & TRAIT_TWO_BODIES) == 0) return std::nullopt;

		ConstraintLink link;
		link.bodyA = state->bodyA;
		link.bodyB = state->bodyB;
		link.localAnchorA = state->localAnchorA;
		link.localAnchorB = state->localAnchorB;
		return link;
	}

	void setConstraintAnchorA(Simulation& sim, ConstraintRef constraint, Vec2 anchor)
	{
		ConstraintAPI& constraints = sim.constraints();
		switch (constraint.type)
		{
		case ConstraintType::Spring: constraints.setSpringLocalAnchorA(constraint.handle, anchor); break;
		case ConstraintType::RevoluteJoint: constraints.setRevoluteJointLocalAnchorA(constraint.handle, anchor); break;
		case ConstraintType::PrismaticJoint: constraints.setPrismaticJointLocalAnchorA(constraint.handle, anchor); break;
		case ConstraintType::SliderJoint: constraints.setSliderJointLocalAnchorA(constraint.handle, anchor); break;
		default: break;
		}
	}

	void setConstraintAnchorB(Simulation& sim, ConstraintRef constraint, Vec2 anchor)
	{
		ConstraintAPI& constraints = sim.constraints();
		switch (constraint.type)
		{
		case ConstraintType::Spring: constraints.setSpringLocalAnchorB(constraint.handle, anchor); break;
		case ConstraintType::RevoluteJoint: constraints.setRevoluteJointLocalAnchorB(constraint.handle, anchor); break;
		case ConstraintType::PrismaticJoint: constraints.setPrismaticJointLocalAnchorB(constraint.handle, anchor); break;
		case ConstraintType::SliderJoint: constraints.setSliderJointLocalAnchorB(constraint.handle, anchor); break;
		default: break;
		}
	}

	void setConstraintAxisA(Simulation& sim, ConstraintRef constraint, Vec2 axis)
	{
		ConstraintAPI& constraints = sim.constraints();
		switch (constraint.type)
		{
		case ConstraintType::PrismaticJoint: constraints.setPrismaticJointLocalAxisA(constraint.handle, axis); break;
		case ConstraintType::SliderJoint: constraints.setSliderJointLocalAxisA(constraint.handle, axis); break;
		default: break;
		}
	}

	void setConstraintRestLength(Simulation& sim, ConstraintRef constraint, Real restLength)
	{
		if (constraint.type == ConstraintType::Spring)
		{
			sim.constraints().setSpringRestLength(constraint.handle, restLength);
		}
	}

	void setConstraintStiffness(Simulation& sim, ConstraintRef constraint, Real stiffness)
	{
		ConstraintAPI& constraints = sim.constraints();
		switch (constraint.type)
		{
		case ConstraintType::Spring: constraints.setSpringStiffness(constraint.handle, stiffness); break;
		case ConstraintType::RevoluteJoint: constraints.setRevoluteJointStiffness(constraint.handle, stiffness); break;
		case ConstraintType::PrismaticJoint: constraints.setPrismaticJointStiffness(constraint.handle, stiffness); break;
		case ConstraintType::SliderJoint: constraints.setSliderJointStiffness(constraint.handle, stiffness); break;
		default: break;
		}
	}

	void setConstraintDamping(Simulation& sim, ConstraintRef constraint, Real damping)
	{
		ConstraintAPI& constraints = sim.constraints();
		switch (constraint.type)
		{
		case ConstraintType::Spring: constraints.setSpringDamping(constraint.handle, damping); break;
		case ConstraintType::RevoluteJoint: constraints.setRevoluteJointDamping(constraint.handle, damping); break;
		case ConstraintType::PrismaticJoint: constraints.setPrismaticJointDamping(constraint.handle, damping); break;
		case ConstraintType::SliderJoint: constraints.setSliderJointDamping(constraint.handle, damping); break;
		default: break;
		}
	}

	void setConstraintLimits(Simulation& sim, ConstraintRef constraint, Real lowerLimit, Real upperLimit)
	{
		ConstraintAPI& constraints = sim.constraints();
		switch (constraint.type)
		{
		case ConstraintType::PrismaticJoint: constraints.setPrismaticJointLimits(constraint.handle, lowerLimit, upperLimit); break;
		case ConstraintType::SliderJoint: constraints.setSliderJointLimits(constraint.handle, lowerLimit, upperLimit); break;
		default: break;
		}
	}

	void setConstraintLimitEnabled(Simulation& sim, ConstraintRef constraint, bool isEnabled)
	{
		ConstraintAPI& constraints = sim.constraints();
		switch (constraint.type)
		{
		case ConstraintType::PrismaticJoint: constraints.setPrismaticJointEnableLimit(constraint.handle, isEnabled); break;
		case ConstraintType::SliderJoint: constraints.setSliderJointEnableLimit(constraint.handle, isEnabled); break;
		default: break;
		}
	}

	void setConstraintTargetSpeed(Simulation& sim, ConstraintRef constraint, Real targetSpeed)
	{
		if (constraint.type == ConstraintType::Motor)
		{
			sim.constraints().setMotorTargetSpeed(constraint.handle, targetSpeed);
		}
	}

	void setConstraintMaxTorque(Simulation& sim, ConstraintRef constraint, Real maxTorque)
	{
		if (constraint.type == ConstraintType::Motor)
		{
			sim.constraints().setMotorMaxTorque(constraint.handle, maxTorque);
		}
	}

	void resetConstraintReferenceAngle(Simulation& sim, ConstraintRef constraint)
	{
		if (constraint.type == ConstraintType::PrismaticJoint)
		{
			sim.constraints().resetPrismaticJointReferenceAngle(constraint.handle);
		}
	}

	void destroyConstraint(Simulation& sim, ConstraintRef constraint)
	{
		ConstraintAPI& constraints = sim.constraints();
		switch (constraint.type)
		{
		case ConstraintType::Spring: constraints.destroySpring(constraint.handle); break;
		case ConstraintType::RevoluteJoint: constraints.destroyRevoluteJoint(constraint.handle); break;
		case ConstraintType::PrismaticJoint: constraints.destroyPrismaticJoint(constraint.handle); break;
		case ConstraintType::SliderJoint: constraints.destroySliderJoint(constraint.handle); break;
		case ConstraintType::Motor: constraints.destroyMotor(constraint.handle); break;
		default: break;
		}
	}
}
