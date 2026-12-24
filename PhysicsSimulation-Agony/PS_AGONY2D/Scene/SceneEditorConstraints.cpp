#include "SceneEditor.h"

namespace PS_AGONY2D
{
    template<class System, class Params>
    std::optional<Handle> SceneEditor::createConstraint(const Params& params)
    {
        Handle handleA;
        [[maybe_unused]] Handle handleB;
        if constexpr (System::IsSingleBody)
        {
            handleA = params.bodyHandle;
        }
        else
        {
            handleA = params.bodyHandleA;
            handleB = params.bodyHandleB;
            if (!bodies.isValid(handleB)) return std::nullopt;
        }
        if (!bodies.isValid(handleA)) return std::nullopt;

        // Waking reorders bodies, so indices are read afterwards.
        sleepManager.wakeBody(bodies.indexOfUnchecked(handleA));
        ObjectDenseIndex bodyIndexB = Handle::NULL_DENSE_INDEX;
        if constexpr (!System::IsSingleBody)
        {
            sleepManager.wakeBody(bodies.indexOfUnchecked(handleB));
            bodyIndexB = bodies.indexOfUnchecked(handleB);
        }

        return constraintStorage.create<System>(bodies, bodies.indexOfUnchecked(handleA), bodyIndexB, params);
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

    std::optional<Handle> SceneEditor::createSliderJoint(const SliderJointConstraintSystem::CreateParams& params)
    {
        return createConstraint<SliderJointConstraintSystem>(params);
    }

    std::optional<Handle> SceneEditor::createMotor(const MotorConstraintSystem::CreateParams& params)
    {
        return createConstraint<MotorConstraintSystem>(params);
    }

    void SceneEditor::destroyConstraintInternal(ConstraintType type, ObjectDenseIndex constraintIndex)
    {
        const IConstraintSystem& system = constraintStorage.getSystem(type);
        if (constraintIndex >= system.getCount()) return;

        ObjectDenseIndex bodyIndexA, bodyIndexB;
        system.getBodyIndices(constraintIndex, bodyIndexA, bodyIndexB);

        // Waking reorders bodies, so they are tracked by handle.
        const bool hasBodyB = bodyIndexB != Handle::NULL_DENSE_INDEX;
        const Handle bodyHandleA = bodies.handleAtUnchecked(bodyIndexA);
        const Handle bodyHandleB = hasBodyB ? bodies.handleAtUnchecked(bodyIndexB) : Handle{};

        constraintStorage.destroy(bodies, type, constraintIndex);

        sleepManager.wakeBody(bodies.indexOfUnchecked(bodyHandleA));
        if (hasBodyB) sleepManager.wakeBody(bodies.indexOfUnchecked(bodyHandleB));
    }
}
