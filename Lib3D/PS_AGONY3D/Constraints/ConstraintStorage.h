#pragma once
#include "PS_AGONY3D/Constraints/AllConstraintSystem.h"
#include "PS_AGONY3D/Objects/SoA/BodySoA.h"

#include <vector>

namespace PS_AGONY3D
{
	// Owns the constraint systems, their groups and the body attachments. Never wakes bodies: callers do.
	class ConstraintStorage
	{
		SpringConstraintSystem springs;
		RevoluteJointConstraintSystem revoluteJoints;
		PrismaticJointConstraintSystem prismaticJoints;
		MotorConstraintSystem motors;
		SphericalJointConstraintSystem sphericalJoints;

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

		// Bodies must be awake.
		template<class System, class Params>
		Handle create(BodySoA& bodies, DenseIndex bodyIndexA, DenseIndex bodyIndexB, const Params& params)
		{
			System& system = getSystem<System>();

			// Some systems capture the bodies' current pose.
			DenseIndex constraintIndex;
			if constexpr (requires { system.createAt(bodyIndexA, bodyIndexB, params, bodies); })
			{
				constraintIndex = system.createAt(bodyIndexA, bodyIndexB, params, bodies);
			}
			else
			{
				constraintIndex = system.createAt(bodyIndexA, bodyIndexB, params);
			}

			bodies.addAttachment(bodyIndexA, ConstraintTypeId(System::TYPE), constraintIndex);
			bodies.addAttachment(bodyIndexB, ConstraintTypeId(System::TYPE), constraintIndex);

			const Handle constraintHandle = system.handleAtUnchecked(constraintIndex);
			refreshGroup(bodies, System::TYPE, constraintIndex);
			return constraintHandle;
		}

		// constraintIndex must be in range.
		void destroy(BodySoA& bodies, ConstraintType type, DenseIndex constraintIndex);

		// Moves every constraint attached to the body to the group.
		void moveBodyConstraints(BodySoA& bodies, DenseIndex bodyIndex, ConstraintGroup targetGroup);

		// Call after the body switches between static and dynamic.
		void refreshBodyGroups(BodySoA& bodies, DenseIndex bodyIndex);

		// Call after two bodies are swapped in memory.
		void remapBodies(const BodySoA& bodies, DenseIndex indexA, DenseIndex indexB);

		// Appends the other body of every constraint attached to the body.
		void appendPartners(const BodySoA& bodies, DenseIndex bodyIndex, std::vector<Handle>& partners) const;

		// Applies queued edits. Appends the bodies of edited constraints to bodiesToWake.
		void flushCommands(const BodySoA& bodies, std::vector<Handle>& bodiesToWake);
	private:
		// Swaps two constraints of one system and relinks their body attachments.
		void swap(BodySoA& bodies, ConstraintType type, DenseIndex indexA, DenseIndex indexB);

		DenseIndex moveToGroup(BodySoA& bodies, ConstraintType type, DenseIndex constraintIndex, ConstraintGroup targetGroup);

		// Inactive if every body is static, else Active. Sleeping constraints are left alone.
		void refreshGroup(BodySoA& bodies, ConstraintType type, DenseIndex constraintIndex);
	};
}
