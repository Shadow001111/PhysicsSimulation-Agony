#include "SceneEditor.h"

namespace PS_AGONY3D
{
	template<class System, class Params>
	std::optional<Handle> SceneEditor::createConstraint(const Params& params)
	{
		if (!bodies.isValid(params.bodyHandleA) || !bodies.isValid(params.bodyHandleB))
		{
			return std::nullopt;
		}

		// Waking reorders bodies, so indices are read afterwards.
		sleepManager.wakeBody(bodies.indexOfUnchecked(params.bodyHandleA));
		sleepManager.wakeBody(bodies.indexOfUnchecked(params.bodyHandleB));

		return constraintStorage.create<System>(
			bodies, bodies.indexOfUnchecked(params.bodyHandleA), bodies.indexOfUnchecked(params.bodyHandleB), params
		);
	}

	std::optional<Handle> SceneEditor::createSpring(const SpringConstraintSystem::CreateParams& params)
	{
		return createConstraint<SpringConstraintSystem>(params);
	}

	std::optional<Handle> SceneEditor::createRevoluteJoint(const RevoluteJointConstraintSystem::CreateParams& params)
	{
		return createConstraint<RevoluteJointConstraintSystem>(params);
	}

	std::optional<Handle> SceneEditor::createPrismaticJoint(const PrismaticJointConstraintSystem::CreateParams& params)
	{
		return createConstraint<PrismaticJointConstraintSystem>(params);
	}

	std::optional<Handle> SceneEditor::createMotor(const MotorConstraintSystem::CreateParams& params)
	{
		return createConstraint<MotorConstraintSystem>(params);
	}

	std::optional<Handle> SceneEditor::createSphericalJoint(const SphericalJointConstraintSystem::CreateParams& params)
	{
		return createConstraint<SphericalJointConstraintSystem>(params);
	}

	void SceneEditor::destroyConstraintInternal(ConstraintType type, DenseIndex constraintIndex)
	{
		const IConstraintSystem& system = constraintStorage.getSystem(type);
		if (constraintIndex >= system.getCount())
		{
			return;
		}

		DenseIndex bodyIndexA, bodyIndexB;
		system.getBodyIndices(constraintIndex, bodyIndexA, bodyIndexB);

		// Waking reorders bodies, so they are tracked by handle.
		const Handle bodyHandleA = bodies.handleAtUnchecked(bodyIndexA);
		const Handle bodyHandleB = bodies.handleAtUnchecked(bodyIndexB);

		constraintStorage.destroy(bodies, type, constraintIndex);

		sleepManager.wakeBody(bodies.indexOfUnchecked(bodyHandleA));
		sleepManager.wakeBody(bodies.indexOfUnchecked(bodyHandleB));
	}
}
