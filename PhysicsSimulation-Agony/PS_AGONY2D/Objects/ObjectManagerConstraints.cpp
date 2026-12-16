#include "ObjectManager.h"

namespace PS_AGONY2D
{
    template<class System, class Params>
    std::optional<Handle> ObjectManager::createConstraint(const Params& params)
    {
        constexpr ConstraintType type = System::TYPE;
        constexpr size_t bodyCount = System::IsSingleBody ? 1 : 2;

        Handle handles[bodyCount];
        if constexpr (System::IsSingleBody)
        {
            handles[0] = params.bodyHandle;
        }
        else
        {
            handles[0] = params.bodyHandleA;
            handles[1] = params.bodyHandleB;
        }

        for (const Handle handle : handles)
        {
            if (bodies.indexOf(handle) == Handle::NULL_DENSE_INDEX) return std::nullopt;
        }
        for (const Handle handle : handles)
        {
            wakeBody(bodies.indexOfUnchecked(handle));
        }

        ObjectDenseIndex bodyIndices[bodyCount];
        for (size_t i = 0; i < bodyCount; i++)
        {
            bodyIndices[i] = bodies.indexOfUnchecked(handles[i]);
        }

        auto& system = static_cast<System&>(*constraintSystems[size_t(type)]);
        const BodySoA& constBodies = bodies;
        ObjectDenseIndex constraintIndex;
        if constexpr (System::IsSingleBody)
        {
            constraintIndex = system.createAt(bodyIndices[0], params);
        }
        else if constexpr (requires { system.createAt(bodyIndices[0], bodyIndices[1], params, constBodies); })
        {
            constraintIndex = system.createAt(bodyIndices[0], bodyIndices[1], params, constBodies);
        }
        else
        {
            constraintIndex = system.createAt(bodyIndices[0], bodyIndices[1], params);
        }

        for (const ObjectDenseIndex bodyIndex : bodyIndices)
        {
            bodies.addAttachment(bodyIndex, type, constraintIndex);
        }
        const Handle constraintHandle = system.handleAt(constraintIndex);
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

        constexpr ObjectDenseIndex NONE = Handle::NULL_DENSE_INDEX;
        ObjectDenseIndex bodyA, bodyB;
        system.getBodyIndices(constraintIndex, bodyA, bodyB);

        bodies.removeAttachment(bodyA, type, constraintIndex);
        bodies.removeAttachment(bodyB, type, constraintIndex);

        moveConstraintToGroup(type, constraintIndex, ConstraintGroup::Unused);
        system.popBack();

        const Handle handleB = bodyB != NONE ? bodies.handleAt(bodyB) : Handle{};
        wakeBody(bodyA);
        if (bodyB != NONE) wakeBody(bodies.indexOfUnchecked(handleB));
    }

    void ObjectManager::swapConstraints(ConstraintType type, ObjectDenseIndex indexA, ObjectDenseIndex indexB)
    {
        if (indexA == indexB) return;

        IConstraintSystem& system = *constraintSystems[size_t(type)];
        constexpr ObjectDenseIndex NONE = Handle::NULL_DENSE_INDEX;

        ObjectDenseIndex firstBodyOfA, secondBodyOfA, firstBodyOfB, secondBodyOfB;
        system.getBodyIndices(indexA, firstBodyOfA, secondBodyOfA);
        system.getBodyIndices(indexB, firstBodyOfB, secondBodyOfB);
        system.swap(indexA, indexB);

        // Sentinel pass so constraints sharing a body are not relinked twice.
        const auto relink = [&](ObjectDenseIndex firstBody, ObjectDenseIndex secondBody, ObjectDenseIndex from, ObjectDenseIndex to)
            {
                bodies.replaceAttachment(firstBody, type, from, to);
                if (secondBody != NONE) bodies.replaceAttachment(secondBody, type, from, to);
            };
        relink(firstBodyOfA, secondBodyOfA, indexA, NONE);
        relink(firstBodyOfB, secondBodyOfB, indexB, indexA);
        relink(firstBodyOfA, secondBodyOfA, NONE, indexB);
    }

    ObjectDenseIndex ObjectManager::moveConstraintToGroup(ConstraintType type, ObjectDenseIndex index, ConstraintGroup target)
    {
        IConstraintSystem& system = *constraintSystems[size_t(type)];
        const std::span<uint32_t> starts = system.groupStarts();
        constexpr uint32_t ACTIVE = static_cast<uint32_t>(ConstraintGroup::Active);

        uint32_t group = static_cast<uint32_t>(system.groupOf(index));
        const uint32_t targetGroup = static_cast<uint32_t>(target);

        while (group != targetGroup)
        {
            const uint32_t previousGroup = group;
            if (group < targetGroup)
            {
                const ObjectDenseIndex last = system.range(static_cast<ConstraintGroup>(group)).end - 1;
                swapConstraints(type, index, last);
                index = last;
                starts[group + 1]--;
                group++;
            }
            else
            {
                const ObjectDenseIndex first = system.range(static_cast<ConstraintGroup>(group)).begin;
                swapConstraints(type, index, first);
                index = first;
                starts[group]++;
                group--;
            }
            if (previousGroup == ACTIVE || group == ACTIVE) system.markSoAChanged();
        }

        return index;
    }

    ObjectDenseIndex ObjectManager::refreshConstraintGroup(ConstraintType type, ObjectDenseIndex index)
    {
        IConstraintSystem& system = *constraintSystems[size_t(type)];
        if (system.groupOf(index) == ConstraintGroup::Sleeping) return index;

        ObjectDenseIndex bodyA, bodyB;
        system.getBodyIndices(index, bodyA, bodyB);
        const bool inactive = bodies.invMass[bodyA] == Real(0) &&
            (bodyB == Handle::NULL_DENSE_INDEX || bodies.invMass[bodyB] == Real(0));

        // Static set of a plan may have changed even without a move.
        if (!inactive) system.markSoAChanged();
        return moveConstraintToGroup(type, index, inactive ? ConstraintGroup::Inactive : ConstraintGroup::Active);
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
