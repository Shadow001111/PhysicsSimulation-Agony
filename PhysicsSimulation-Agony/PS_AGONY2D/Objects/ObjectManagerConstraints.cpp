#include "ObjectManager.h"

namespace PS_AGONY2D
{
    template<class System, class Params>
    std::optional<Handle> ObjectManager::createConstraint(const Params& params)
    {
        constexpr ConstraintType type = System::TYPE;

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
        }

        ObjectDenseIndex bodyIndexA = bodies.indexOf(handleA);
        [[maybe_unused]] ObjectDenseIndex bodyIndexB;

        if (bodyIndexA == Handle::NULL_DENSE_INDEX) return std::nullopt;
        if constexpr (!System::IsSingleBody)
        {
            bodyIndexB = bodies.indexOf(handleB);
            if (bodyIndexB == Handle::NULL_DENSE_INDEX) return std::nullopt;
        }

        // Waking will move bodies; refresh indices.
        wakeBody(bodyIndexA);
        if constexpr (!System::IsSingleBody)
        {
            bodyIndexB = bodies.indexOfUnchecked(handleB);
            wakeBody(bodyIndexB);
        }
        bodyIndexA = bodies.indexOfUnchecked(handleA);
        if constexpr (!System::IsSingleBody)
        {
            bodyIndexB = bodies.indexOfUnchecked(handleB);
        }

        auto& system = static_cast<System&>(*constraintSystems[size_t(type)]);
        const BodySoA& constBodies = bodies;
        ObjectDenseIndex constraintIndex;
        if constexpr (System::IsSingleBody)
        {
            constraintIndex = system.createAt(bodyIndexA, params);
        }
        else if constexpr (requires { system.createAt(bodyIndexA, bodyIndexB, params, constBodies); })
        {
            constraintIndex = system.createAt(bodyIndexA, bodyIndexB, params, constBodies);
        }
        else
        {
            constraintIndex = system.createAt(bodyIndexA, bodyIndexB, params);
        }

        bodies.addAttachment(bodyIndexA, type, constraintIndex);
        if constexpr (!System::IsSingleBody)
        {
            bodies.addAttachment(bodyIndexB, type, constraintIndex);
        }

        const Handle constraintHandle = system.handleAtUnchecked(constraintIndex);
        refreshConstraintGroup(type, constraintIndex);
        return constraintHandle;
    }

    std::optional<Handle> ObjectManager::createSpring(const SpringConstraintSystem::CreateParams& params)
    {
        return createConstraint<SpringConstraintSystem>(params);
    }

    std::optional<Handle> ObjectManager::createRevoluteJoint(const RevoluteJointConstraintSystem::CreateParams& params)
    {
        return createConstraint<RevoluteJointConstraintSystem>(params);
    }

    std::optional<Handle> ObjectManager::createPrismaticJoint(const PrismaticJointConstraintSystem::CreateParams& params)
    {
        return createConstraint<PrismaticJointConstraintSystem>(params);
    }

    std::optional<Handle> ObjectManager::createSliderJoint(const SliderJointConstraintSystem::CreateParams& params)
    {
        return createConstraint<SliderJointConstraintSystem>(params);
    }

    std::optional<Handle> ObjectManager::createMotor(const MotorConstraintSystem::CreateParams& params)
    {
        return createConstraint<MotorConstraintSystem>(params);
    }

    void ObjectManager::destroyConstraintInternal(ConstraintType type, ObjectDenseIndex constraintIndex)
    {
        IConstraintSystem& system = *constraintSystems[size_t(type)];
        if (constraintIndex >= system.getCount()) return;

        ObjectDenseIndex bodyIndexA, bodyIndexB;
        system.getBodyIndices(constraintIndex, bodyIndexA, bodyIndexB);

        bodies.removeAttachment(bodyIndexA, type, constraintIndex);
        bodies.removeAttachment(bodyIndexB, type, constraintIndex);

        moveConstraintToGroup(type, constraintIndex, ConstraintGroup::Unused);
        system.popBack();

        // Waking reorders bodies, so the second body is tracked by handle.
        const bool hasBodyB = bodyIndexB != Handle::NULL_DENSE_INDEX;
        const Handle bodyHandleB = hasBodyB ? bodies.handleAtUnchecked(bodyIndexB) : Handle{};

        wakeBody(bodyIndexA);
        if (hasBodyB) wakeBody(bodies.indexOfUnchecked(bodyHandleB));
    }

    void ObjectManager::swapConstraints(ConstraintType type, ObjectDenseIndex indexA, ObjectDenseIndex indexB)
    {
        if (indexA == indexB) return;

        IConstraintSystem& system = *constraintSystems[size_t(type)];

        ObjectDenseIndex firstBodyOfA, secondBodyOfA, firstBodyOfB, secondBodyOfB;
        system.getBodyIndices(indexA, firstBodyOfA, secondBodyOfA);
        system.getBodyIndices(indexB, firstBodyOfB, secondBodyOfB);
        system.swap(indexA, indexB);

        // Sentinel pass so constraints sharing a body are not relinked twice.
        const auto relink = [&](ObjectDenseIndex firstBody, ObjectDenseIndex secondBody, ObjectDenseIndex from, ObjectDenseIndex to)
            {
                bodies.replaceAttachment(firstBody, type, from, to);
                if (secondBody != Handle::NULL_DENSE_INDEX) bodies.replaceAttachment(secondBody, type, from, to);
            };
        relink(firstBodyOfA, secondBodyOfA, indexA, Handle::NULL_DENSE_INDEX);
        relink(firstBodyOfB, secondBodyOfB, indexB, indexA);
        relink(firstBodyOfA, secondBodyOfA, Handle::NULL_DENSE_INDEX, indexB);
    }

    ObjectDenseIndex ObjectManager::moveConstraintToGroup(ConstraintType type, ObjectDenseIndex constraintIndex, ConstraintGroup targetGroup)
    {
        IConstraintSystem& system = *constraintSystems[size_t(type)];

        const std::span<uint32_t> starts = system.groupStarts();
        ConstraintGroup currentGroup = system.groupOf(constraintIndex);

        while (currentGroup != targetGroup)
        {
            const ConstraintGroup previousGroup = currentGroup;
            if (currentGroup < targetGroup)
            {
                const ObjectDenseIndex last = system.range(currentGroup).end - 1;
                swapConstraints(type, constraintIndex, last);
                constraintIndex = last;
                starts[size_t(++currentGroup)]--;
            }
            else
            {
                const ObjectDenseIndex first = system.range(currentGroup).begin;
                swapConstraints(type, constraintIndex, first);
                constraintIndex = first;
                starts[size_t(currentGroup--)]++;
            }
            if (previousGroup == ConstraintGroup::Active || currentGroup == ConstraintGroup::Active) system.markSoAChanged();
        }
        return constraintIndex;
    }

    ObjectDenseIndex ObjectManager::refreshConstraintGroup(ConstraintType type, ObjectDenseIndex constraintIndex)
    {
        IConstraintSystem& system = *constraintSystems[size_t(type)];

        const ConstraintGroup currentGroup = system.groupOf(constraintIndex);
        if (currentGroup == ConstraintGroup::Sleeping) return constraintIndex;

        ObjectDenseIndex bodyIndexA, bodyIndexB;
        system.getBodyIndices(constraintIndex, bodyIndexA, bodyIndexB);

        const bool inactiveA = bodies.inGroup(bodyIndexA, BodyGroup::Static);
        const bool inactiveB = bodyIndexB == Handle::NULL_DENSE_INDEX || bodies.inGroup(bodyIndexB, BodyGroup::Static);

        const bool inactive = inactiveA && inactiveB;
        
        // Moves into or out of Active already mark; this covers staying in Active.
        if (!inactive && currentGroup == ConstraintGroup::Active) system.markSoAChanged();

        return moveConstraintToGroup(type, constraintIndex, inactive ? ConstraintGroup::Inactive : ConstraintGroup::Active);
    }

    void ObjectManager::refreshBodyConstraintGroups(ObjectDenseIndex bodyIndex)
    {
        // Moves relink attachments in place, so list positions stay valid; entries are re-read each step.
        for (size_t i = 0; i < bodies.attachments[bodyIndex].size(); i++)
        {
            const BodyAttachment attachment = bodies.attachments[bodyIndex][i];
            refreshConstraintGroup(attachment.type, attachment.objectIndex);
        }
    }
}
