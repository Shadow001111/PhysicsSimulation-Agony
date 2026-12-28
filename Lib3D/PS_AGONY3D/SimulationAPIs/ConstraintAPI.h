#pragma once
#include "PS_AGONY3D/Constraints/AllConstraintSystem.h"
#include "PS_AGONY3D/Scene/SceneEditor.h"

#include <optional>
#include <utility>

namespace PS_AGONY3D
{
	class ConstraintAPI
	{
		SceneEditor& sceneEditor;
		const ObjectStorage& objectStorage;
		ConstraintStorage& constraintStorage;
	public:
		ConstraintAPI(
			SceneEditor& sceneEditor,
			const ObjectStorage& objectStorage,
			ConstraintStorage& constraintStorage
		) noexcept :
			sceneEditor(sceneEditor),
			objectStorage(objectStorage),
			constraintStorage(constraintStorage)
		{
		}

		ConstraintAPI(const ConstraintAPI&) = delete;
		ConstraintAPI& operator=(const ConstraintAPI&) = delete;

		// Creation (body handles in params). nullopt if a body handle is stale.
		std::optional<Handle> createSpring(const SpringConstraintSystem::CreateParams& params) { return sceneEditor.createSpring(params); }
		std::optional<Handle> createRevoluteJoint(const RevoluteJointConstraintSystem::CreateParams& params) { return sceneEditor.createRevoluteJoint(params); }
		std::optional<Handle> createPrismaticJoint(const PrismaticJointConstraintSystem::CreateParams& params) { return sceneEditor.createPrismaticJoint(params); }
		std::optional<Handle> createMotor(const MotorConstraintSystem::CreateParams& params) { return sceneEditor.createMotor(params); }
		std::optional<Handle> createSphericalJoint(const SphericalJointConstraintSystem::CreateParams& params) { return sceneEditor.createSphericalJoint(params); }

		// Deferred destruction (applied by SceneEditor::flushCommands in call order). Stale handles are dropped.
		void destroySpring(Handle handle) { sceneEditor.destroyConstraint(ConstraintType::Spring, handle); }
		void destroyRevoluteJoint(Handle handle) { sceneEditor.destroyConstraint(ConstraintType::RevoluteJoint, handle); }
		void destroyPrismaticJoint(Handle handle) { sceneEditor.destroyConstraint(ConstraintType::PrismaticJoint, handle); }
		void destroyMotor(Handle handle) { sceneEditor.destroyConstraint(ConstraintType::Motor, handle); }
		void destroySphericalJoint(Handle handle) { sceneEditor.destroyConstraint(ConstraintType::SphericalJoint, handle); }

		// Handles.
		Handle getSpringHandle(DenseIndex index) const noexcept { return handleOf(springs(), index); }
		Handle getRevoluteJointHandle(DenseIndex index) const noexcept { return handleOf(revoluteJoints(), index); }
		Handle getPrismaticJointHandle(DenseIndex index) const noexcept { return handleOf(prismaticJoints(), index); }
		Handle getMotorHandle(DenseIndex index) const noexcept { return handleOf(motors(), index); }
		Handle getSphericalJointHandle(DenseIndex index) const noexcept { return handleOf(sphericalJoints(), index); }

		bool isSpringValid(Handle handle) const noexcept { return springs().isValid(handle); }
		bool isRevoluteJointValid(Handle handle) const noexcept { return revoluteJoints().isValid(handle); }
		bool isPrismaticJointValid(Handle handle) const noexcept { return prismaticJoints().isValid(handle); }
		bool isMotorValid(Handle handle) const noexcept { return motors().isValid(handle); }
		bool isSphericalJointValid(Handle handle) const noexcept { return sphericalJoints().isValid(handle); }

		DenseIndex getSpringIndex(Handle handle) const noexcept { return springs().indexOf(handle); }
		DenseIndex getRevoluteJointIndex(Handle handle) const noexcept { return revoluteJoints().indexOf(handle); }
		DenseIndex getPrismaticJointIndex(Handle handle) const noexcept { return prismaticJoints().indexOf(handle); }
		DenseIndex getMotorIndex(Handle handle) const noexcept { return motors().indexOf(handle); }
		DenseIndex getSphericalJointIndex(Handle handle) const noexcept { return sphericalJoints().indexOf(handle); }

		// Deferred modifications.
		void setSpringLocalAnchorA(Handle handle, const Vec3& anchor) { springs().queueLocalAnchorA(handle, anchor); }
		void setSpringLocalAnchorB(Handle handle, const Vec3& anchor) { springs().queueLocalAnchorB(handle, anchor); }
		void setSpringRestLength(Handle handle, Real restLength) { springs().queueRestLength(handle, restLength); }
		void setSpringStiffness(Handle handle, Real stiffness) { springs().queueStiffness(handle, stiffness); }
		void setSpringDamping(Handle handle, Real damping) { springs().queueDamping(handle, damping); }

		// Revolute joint:
		void setRevoluteJointLocalAnchorA(Handle handle, const Vec3& anchor) { revoluteJoints().queueLocalAnchorA(handle, anchor); }
		void setRevoluteJointLocalAnchorB(Handle handle, const Vec3& anchor) { revoluteJoints().queueLocalAnchorB(handle, anchor); }
		// Re-normalized on apply; a zero-length axis is dropped.
		void setRevoluteJointLocalAxisA(Handle handle, const Vec3& axis) { revoluteJoints().queueLocalAxisA(handle, axis); }
		void setRevoluteJointLocalAxisB(Handle handle, const Vec3& axis) { revoluteJoints().queueLocalAxisB(handle, axis); }
		void setRevoluteJointStiffness(Handle handle, Real stiffness) { revoluteJoints().queueStiffness(handle, stiffness); }
		void setRevoluteJointDamping(Handle handle, Real damping) { revoluteJoints().queueDamping(handle, damping); }

		// Prismatic joint:
		void setPrismaticJointLocalAnchorA(Handle handle, const Vec3& anchor) { prismaticJoints().queueLocalAnchorA(handle, anchor); }
		void setPrismaticJointLocalAnchorB(Handle handle, const Vec3& anchor) { prismaticJoints().queueLocalAnchorB(handle, anchor); }
		// Re-normalized on apply; a zero-length axis is dropped.
		void setPrismaticJointLocalAxisA(Handle handle, const Vec3& axis) { prismaticJoints().queueLocalAxisA(handle, axis); }
		void setPrismaticJointStiffness(Handle handle, Real stiffness) { prismaticJoints().queueStiffness(handle, stiffness); }
		void setPrismaticJointDamping(Handle handle, Real damping) { prismaticJoints().queueDamping(handle, damping); }
		// Order-insensitive.
		void setPrismaticJointLimits(Handle handle, Real lower, Real upper) { prismaticJoints().queueLimits(handle, lower, upper); }
		void setPrismaticJointEnableLimit(Handle handle, bool enable) { prismaticJoints().queueEnableLimit(handle, enable); }
		// Locks rotation at the bodies' current relative rotation.
		void resetPrismaticJointReferenceRotation(Handle handle) { prismaticJoints().queueResetReferenceRotation(handle); }

		// Motor:
		void setMotorLocalAxisA(Handle handle, const Vec3& axis) { motors().queueLocalAxisA(handle, axis); }
		void setMotorTargetSpeed(Handle handle, Real targetSpeed) { motors().queueTargetSpeed(handle, targetSpeed); }
		void setMotorMaxTorque(Handle handle, Real maxTorque) { motors().queueMaxTorque(handle, maxTorque); }

		// Spherical joint:
		void setSphericalJointLocalAnchorA(Handle handle, const Vec3& anchor) { sphericalJoints().queueLocalAnchorA(handle, anchor); }
		void setSphericalJointLocalAnchorB(Handle handle, const Vec3& anchor) { sphericalJoints().queueLocalAnchorB(handle, anchor); }
		void setSphericalJointStiffness(Handle handle, Real stiffness) { sphericalJoints().queueStiffness(handle, stiffness); }
		void setSphericalJointDamping(Handle handle, Real damping) { sphericalJoints().queueDamping(handle, damping); }

		// Instant reads of stored state (not the queue); nullopt if stale.
		std::optional<SpringConstraintSystem::Data> getSpringDataH(Handle handle) const noexcept
		{
			return springs().getData(handle, objectStorage.bodies);
		}
		std::optional<RevoluteJointConstraintSystem::Data> getRevoluteJointDataH(Handle handle) const noexcept
		{
			return revoluteJoints().getData(handle, objectStorage.bodies);
		}
		std::optional<PrismaticJointConstraintSystem::Data> getPrismaticJointDataH(Handle handle) const noexcept
		{
			return prismaticJoints().getData(handle, objectStorage.bodies);
		}
		std::optional<MotorConstraintSystem::Data> getMotorDataH(Handle handle) const noexcept
		{
			return motors().getData(handle, objectStorage.bodies);
		}
		std::optional<SphericalJointConstraintSystem::Data> getSphericalJointDataH(Handle handle) const noexcept
		{
			return sphericalJoints().getData(handle, objectStorage.bodies);
		}

		// Dense-index variant; nullopt if out of range.
		std::optional<SpringConstraintSystem::Data> getSpringData(DenseIndex index) const noexcept
		{
			return springs().getDataAt(index, objectStorage.bodies);
		}
		std::optional<RevoluteJointConstraintSystem::Data> getRevoluteJointData(DenseIndex index) const noexcept
		{
			return revoluteJoints().getDataAt(index, objectStorage.bodies);
		}
		std::optional<PrismaticJointConstraintSystem::Data> getPrismaticJointData(DenseIndex index) const noexcept
		{
			return prismaticJoints().getDataAt(index, objectStorage.bodies);
		}
		std::optional<MotorConstraintSystem::Data> getMotorData(DenseIndex index) const noexcept
		{
			return motors().getDataAt(index, objectStorage.bodies);
		}
		std::optional<SphericalJointConstraintSystem::Data> getSphericalJointData(DenseIndex index) const noexcept
		{
			return sphericalJoints().getDataAt(index, objectStorage.bodies);
		}

		// Viewers.
		SpringSoAViewer getSprings() const noexcept
		{
			return springs().getViewer();
		}
		RevoluteJointSoAViewer getRevoluteJoints() const noexcept
		{
			return revoluteJoints().getViewer();
		}
		PrismaticJointSoAViewer getPrismaticJoints() const noexcept
		{
			return prismaticJoints().getViewer();
		}
		MotorSoAViewer getMotors() const noexcept
		{
			return motors().getViewer();
		}
		SphericalJointSoAViewer getSphericalJoints() const noexcept
		{
			return sphericalJoints().getViewer();
		}
	private:
		template<class System>
		static Handle handleOf(const System& system, DenseIndex index) noexcept
		{
			return index < system.getCount() ? system.handleAtUnchecked(index) : Handle{};
		}

		template<class System>
		System& system() noexcept { return constraintStorage.getSystem<System>(); }
		template<class System>
		const System& system() const noexcept { return std::as_const(constraintStorage).getSystem<System>(); }

		SpringConstraintSystem& springs() noexcept { return system<SpringConstraintSystem>(); }
		const SpringConstraintSystem& springs() const noexcept { return system<SpringConstraintSystem>(); }
		RevoluteJointConstraintSystem& revoluteJoints() noexcept { return system<RevoluteJointConstraintSystem>(); }
		const RevoluteJointConstraintSystem& revoluteJoints() const noexcept { return system<RevoluteJointConstraintSystem>(); }
		PrismaticJointConstraintSystem& prismaticJoints() noexcept { return system<PrismaticJointConstraintSystem>(); }
		const PrismaticJointConstraintSystem& prismaticJoints() const noexcept { return system<PrismaticJointConstraintSystem>(); }
		MotorConstraintSystem& motors() noexcept { return system<MotorConstraintSystem>(); }
		const MotorConstraintSystem& motors() const noexcept { return system<MotorConstraintSystem>(); }
		SphericalJointConstraintSystem& sphericalJoints() noexcept { return system<SphericalJointConstraintSystem>(); }
		const SphericalJointConstraintSystem& sphericalJoints() const noexcept { return system<SphericalJointConstraintSystem>(); }
	};
}
