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

		// Deferred destruction (applied by SceneEditor::flushCommands in call order). Stale handles are dropped.
		void destroySpring(Handle handle) { sceneEditor.destroyConstraint(ConstraintType::Spring, handle); }

		// Handles.
		Handle getSpringHandle(DenseIndex index) const noexcept
		{
			return index < springs().getCount() ? springs().handleAtUnchecked(index) : Handle{};
		}

		bool isSpringValid(Handle handle) const noexcept { return springs().isValid(handle); }

		DenseIndex getSpringIndex(Handle handle) const noexcept { return springs().indexOf(handle); }

		// Deferred modifications.
		void setSpringLocalAnchorA(Handle handle, const Vec3& anchor) { springs().queueLocalAnchorA(handle, anchor); }
		void setSpringLocalAnchorB(Handle handle, const Vec3& anchor) { springs().queueLocalAnchorB(handle, anchor); }
		void setSpringRestLength(Handle handle, Real restLength) { springs().queueRestLength(handle, restLength); }
		void setSpringStiffness(Handle handle, Real stiffness) { springs().queueStiffness(handle, stiffness); }
		void setSpringDamping(Handle handle, Real damping) { springs().queueDamping(handle, damping); }

		// Instant reads of stored state (not the queue); nullopt if stale.
		std::optional<SpringConstraintSystem::Data> getSpringDataH(Handle handle) const noexcept
		{
			return springs().getData(handle, objectStorage.bodies);
		}

		// Dense-index variant; nullopt if out of range.
		std::optional<SpringConstraintSystem::Data> getSpringData(DenseIndex index) const noexcept
		{
			return springs().getDataAt(index, objectStorage.bodies);
		}

		// Viewers.
		SpringSoAViewer getSprings() const noexcept
		{
			return springs().getViewer();
		}
	private:
		SpringConstraintSystem& springs() noexcept { return constraintStorage.getSystem<SpringConstraintSystem>(); }
		const SpringConstraintSystem& springs() const noexcept { return std::as_const(constraintStorage).getSystem<SpringConstraintSystem>(); }
	};
}
