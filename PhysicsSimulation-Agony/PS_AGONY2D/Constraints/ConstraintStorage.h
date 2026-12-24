#pragma once
#include "PS_AGONY2D/Constraints/AllConstraintSystem.h"
#include "PS_AGONY2D/Objects/SoA/BodySoA.h"

#include <vector>

namespace PS_AGONY2D
{
	// Owns the constraint systems, their groups and the body attachments. Never wakes bodies: callers do.
	class ConstraintStorage
	{
		SpringConstraintSystem springs;
		RevoluteJointConstraintSystem revoluteJoints;
		PrismaticJointConstraintSystem prismaticJoints;
		SliderJointConstraintSystem sliderJoints;
		MotorConstraintSystem motors;

		ConstraintSystemArray systems{}; // Indexed by ConstraintType, which is also the solving order.
	public:
		ConstraintStorage();
		ConstraintStorage(const ConstraintStorage&) = delete;
		ConstraintStorage& operator=(const ConstraintStorage&) = delete;

		const ConstraintSystemArray& getSystems() const noexcept { return systems; }

		IConstraintSystem& getSystem(ConstraintType type) noexcept { return *systems[size_t(type)]; }
		const IConstraintSystem& getSystem(ConstraintType type) const noexcept { return *systems[size_t(type)]; }

		template<class System>
		System& getSystem() noexcept { return static_cast<System&>(getSystem(System::TYPE)); }
		template<class System>
		const System& getSystem() const noexcept { return static_cast<const System&>(getSystem(System::TYPE)); }

		// Bodies must be awake. bodyIndexB is NULL_DENSE_INDEX for single-body constraints.
		template<class System, class Params>
		Handle create(BodySoA& bodies, ObjectDenseIndex bodyIndexA, ObjectDenseIndex bodyIndexB, const Params& params)
		{
			System& system = getSystem<System>();

			ObjectDenseIndex constraintIndex;
			if constexpr (System::IsSingleBody)
			{
				constraintIndex = system.createAt(bodyIndexA, params);
			}
			else if constexpr (requires { system.createAt(bodyIndexA, bodyIndexB, params, bodies); })
			{
				constraintIndex = system.createAt(bodyIndexA, bodyIndexB, params, bodies);
			}
			else
			{
				constraintIndex = system.createAt(bodyIndexA, bodyIndexB, params);
			}

			bodies.addAttachment(bodyIndexA, System::TYPE, constraintIndex);
			if constexpr (!System::IsSingleBody)
			{
				bodies.addAttachment(bodyIndexB, System::TYPE, constraintIndex);
			}

			const Handle constraintHandle = system.handleAtUnchecked(constraintIndex);
			refreshGroup(bodies, System::TYPE, constraintIndex);
			return constraintHandle;
		}

		// constraintIndex must be in range.
		void destroy(BodySoA& bodies, ConstraintType type, ObjectDenseIndex constraintIndex);

		// Moves every constraint attached to the body to the group.
		void moveBodyConstraints(BodySoA& bodies, ObjectDenseIndex bodyIndex, ConstraintGroup targetGroup);

		// Call after the body switches between static and dynamic.
		void refreshBodyGroups(BodySoA& bodies, ObjectDenseIndex bodyIndex);

		// Call after two bodies are swapped in memory.
		void remapBodies(const BodySoA& bodies, ObjectDenseIndex indexA, ObjectDenseIndex indexB);

		// Appends the other body of every constraint attached to the body.
		void appendPartners(const BodySoA& bodies, ObjectDenseIndex bodyIndex, std::vector<Handle>& partners) const;

		// Applies queued edits. Appends the bodies of edited constraints to bodiesToWake.
		void flushCommands(const BodySoA& bodies, std::vector<Handle>& bodiesToWake);
	private:
		// Swaps two constraints of one system and relinks their body attachments.
		void swap(BodySoA& bodies, ConstraintType type, ObjectDenseIndex indexA, ObjectDenseIndex indexB);

		ObjectDenseIndex moveToGroup(BodySoA& bodies, ConstraintType type, ObjectDenseIndex constraintIndex, ConstraintGroup targetGroup);

		// Inactive if every body is static, else Active. Sleeping constraints are left alone.
		void refreshGroup(BodySoA& bodies, ConstraintType type, ObjectDenseIndex constraintIndex);
	};
}
