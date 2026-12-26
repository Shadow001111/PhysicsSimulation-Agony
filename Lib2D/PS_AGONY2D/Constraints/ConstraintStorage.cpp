#include "ConstraintStorage.h"

#include <algorithm>

namespace PS_AGONY2D
{
	ConstraintStorage::ConstraintStorage()
	{
		const auto registerSystem = [this](IConstraintSystem& system) { systems[size_t(system.getType())] = &system; };
		registerSystem(springs);
		registerSystem(revoluteJoints);
		registerSystem(prismaticJoints);
		registerSystem(sliderJoints);
		registerSystem(motors);
	}

	void ConstraintStorage::destroy(BodySoA& bodies, ConstraintType type, DenseIndex constraintIndex)
	{
		IConstraintSystem& system = getSystem(type);

		DenseIndex bodyIndexA, bodyIndexB;
		system.getBodyIndices(constraintIndex, bodyIndexA, bodyIndexB);

		bodies.removeAttachment(bodyIndexA, ConstraintTypeId(type), constraintIndex);
		bodies.removeAttachment(bodyIndexB, ConstraintTypeId(type), constraintIndex);

		moveToGroup(bodies, type, constraintIndex, ConstraintGroup::Unused);
		system.popBack();
	}

	void ConstraintStorage::moveBodyConstraints(BodySoA& bodies, DenseIndex bodyIndex, ConstraintGroup targetGroup)
	{
		// Moves relink attachments in place, so entries are re-read each step.
		for (size_t i = 0; i < bodies.attachments[bodyIndex].size(); i++)
		{
			const BodyAttachment attachment = bodies.attachments[bodyIndex][i];
			moveToGroup(bodies, ConstraintType(attachment.type), attachment.objectIndex, targetGroup);
		}
	}

	void ConstraintStorage::refreshBodyGroups(BodySoA& bodies, DenseIndex bodyIndex)
	{
		for (size_t i = 0; i < bodies.attachments[bodyIndex].size(); i++)
		{
			const BodyAttachment attachment = bodies.attachments[bodyIndex][i];
			refreshGroup(bodies, ConstraintType(attachment.type), attachment.objectIndex);
		}
	}

	void ConstraintStorage::remapBodies(const BodySoA& bodies, DenseIndex indexA, DenseIndex indexB)
	{
		// Attachments moved with their bodies: the list at indexB still refers to indexA, and vice versa.
		const auto& attachmentsFromA = bodies.attachments[indexB];
		const auto& attachmentsFromB = bodies.attachments[indexA];
		if (attachmentsFromA.empty() && attachmentsFromB.empty()) return;

		const auto remap = [this](const auto& attachments, DenseIndex from, DenseIndex to)
			{
				for (const BodyAttachment& attachment : attachments)
				{
					getSystem(ConstraintType(attachment.type)).remapBodyIndex(attachment.objectIndex, from, to);
				}
			};

		// Sentinel pass so constraints touching both bodies are not remapped twice.
		constexpr DenseIndex SENTINEL = Handle::NULL_DENSE_INDEX;
		remap(attachmentsFromA, indexA, SENTINEL);
		remap(attachmentsFromB, indexB, indexA);
		remap(attachmentsFromA, SENTINEL, indexB);
	}

	void ConstraintStorage::appendPartners(const BodySoA& bodies, DenseIndex bodyIndex, std::vector<Handle>& partners) const
	{
		for (const BodyAttachment& attachment : bodies.attachments[bodyIndex])
		{
			DenseIndex bodyIndexA, bodyIndexB;
			getSystem(ConstraintType(attachment.type)).getBodyIndices(attachment.objectIndex, bodyIndexA, bodyIndexB);

			const DenseIndex partnerIndex = bodyIndexA == bodyIndex ? bodyIndexB : bodyIndexA;
			if (partnerIndex != Handle::NULL_DENSE_INDEX)
			{
				partners.push_back(bodies.handleAtUnchecked(partnerIndex));
			}
		}
	}

	void ConstraintStorage::flushCommands(const BodySoA& bodies, std::vector<Handle>& bodiesToWake)
	{
		for (IConstraintSystem* system : systems)
		{
			system->flushCommands(bodies, bodiesToWake);
		}
	}

	void ConstraintStorage::swap(BodySoA& bodies, ConstraintType type, DenseIndex indexA, DenseIndex indexB)
	{
		if (indexA == indexB) return;

		IConstraintSystem& system = getSystem(type);

		DenseIndex firstBodyOfA, secondBodyOfA, firstBodyOfB, secondBodyOfB;
		system.getBodyIndices(indexA, firstBodyOfA, secondBodyOfA);
		system.getBodyIndices(indexB, firstBodyOfB, secondBodyOfB);
		system.swap(indexA, indexB);

		// Sentinel pass so constraints sharing a body are not relinked twice.
		const auto relink = [&](DenseIndex firstBody, DenseIndex secondBody, DenseIndex from, DenseIndex to)
			{
				bodies.replaceAttachment(firstBody, ConstraintTypeId(type), from, to);
				if (secondBody != Handle::NULL_DENSE_INDEX) bodies.replaceAttachment(secondBody, ConstraintTypeId(type), from, to);
			};
		relink(firstBodyOfA, secondBodyOfA, indexA, Handle::NULL_DENSE_INDEX);
		relink(firstBodyOfB, secondBodyOfB, indexB, indexA);
		relink(firstBodyOfA, secondBodyOfA, Handle::NULL_DENSE_INDEX, indexB);
	}

	DenseIndex ConstraintStorage::moveToGroup(BodySoA& bodies, ConstraintType type, DenseIndex constraintIndex, ConstraintGroup targetGroup)
	{
		IConstraintSystem& system = getSystem(type);

		const ConstraintGroup currentGroup = system.groupOf(constraintIndex);
		if (currentGroup == targetGroup) return constraintIndex;

		// Passing through Active reorders it too.
		const auto [lowerGroup, upperGroup] = std::minmax(currentGroup, targetGroup);
		if (lowerGroup <= ConstraintGroup::Active && ConstraintGroup::Active <= upperGroup) system.markSoAChanged();

		return moveInGroups(system.groups(), constraintIndex, targetGroup,
			[this, &bodies, type](DenseIndex indexA, DenseIndex indexB) { swap(bodies, type, indexA, indexB); });
	}

	void ConstraintStorage::refreshGroup(BodySoA& bodies, ConstraintType type, DenseIndex constraintIndex)
	{
		IConstraintSystem& system = getSystem(type);

		const ConstraintGroup currentGroup = system.groupOf(constraintIndex);
		if (currentGroup == ConstraintGroup::Sleeping) return;

		DenseIndex bodyIndexA, bodyIndexB;
		system.getBodyIndices(constraintIndex, bodyIndexA, bodyIndexB);

		const bool inactiveA = bodies.inGroup(bodyIndexA, BodyGroup::Static);
		const bool inactiveB = bodyIndexB == Handle::NULL_DENSE_INDEX || bodies.inGroup(bodyIndexB, BodyGroup::Static);
		const bool inactive = inactiveA && inactiveB;

		// Moves into or out of Active already mark; this covers staying in Active.
		if (!inactive && currentGroup == ConstraintGroup::Active) system.markSoAChanged();

		moveToGroup(bodies, type, constraintIndex, inactive ? ConstraintGroup::Inactive : ConstraintGroup::Active);
	}
}
