#include "Editor_Internal.h"

namespace PS_AGONY_EDITOR
{
	// Esc cancels the first anchor. A click picks a body and an anchor point (local to its center of mass).
	void Editor::updateConstraint(Simulation& simulation, bool isOverUI)
	{
		if (ImGui::IsKeyPressed(ImGuiKey_Escape, false))
		{
			hasFirstAnchor = false;
		}
		if (isOverUI || !ImGui::IsMouseClicked(0))
		{
			return;
		}

		const std::optional<Bridge::PickResult> pick = Bridge::pickCollider(simulation, mouseRay);
		if (!pick)
		{
			hasFirstAnchor = false;
			return;
		}

		const std::optional<Bridge::BodyFrame> frame = Bridge::getBodyFrame(simulation, pick->body);
		if (!frame)
		{
			return;
		}
		const Vec3 localAnchor = Bridge::worldToLocal(*frame, pick->point);

		if (!hasFirstAnchor)
		{
			hasFirstAnchor = true;
			firstBody = pick->body;
			firstLocalAnchor = localAnchor;
			return;
		}

		createConstraint(simulation, pick->body, localAnchor);
		hasFirstAnchor = false;
	}

	void Editor::createConstraint(Simulation& simulation, Handle bodyB, const Vec3& localAnchorB)
	{
		const Bridge::ConstraintCreateResult result = Bridge::createConstraint(
			simulation,
			firstBody,
			firstLocalAnchor,
			bodyB,
			localAnchorB,
			constraintSettings);

		switch (result)
		{
		case Bridge::ConstraintCreateResult::Created: setStatus("Constraint created."); break;
		case Bridge::ConstraintCreateResult::StaleBody: setStatus("Body no longer exists."); break;
		case Bridge::ConstraintCreateResult::SameBody: setStatus("Pick two different bodies."); break;
		case Bridge::ConstraintCreateResult::Failed: setStatus("Constraint creation failed."); break;
		}
	}

	// Edits one constraint. Reads the stored state every frame.
	void Editor::drawConstraintEditor(Simulation& simulation, Bridge::ConstraintRef constraint)
	{
		const std::optional<Bridge::ConstraintState> state = Bridge::getConstraintState(simulation, constraint);
		if (!state)
		{
			return;
		}

		Vec3 editedVector{};
		Real editedValue{};

		ImGui::Text("Bodies: #%u - #%u", static_cast<unsigned>(state->bodyA.slot), static_cast<unsigned>(state->bodyB.slot));
		if (dragVec3("Anchor A", state->localAnchorA, editedVector))
		{
			Bridge::setConstraintAnchorA(simulation, constraint, editedVector);
		}
		if (dragVec3("Anchor B", state->localAnchorB, editedVector))
		{
			Bridge::setConstraintAnchorB(simulation, constraint, editedVector);
		}
		if (dragReal("Rest length", state->restLength, editedValue, 0.01f, 0.0f, 1e4f))
		{
			Bridge::setConstraintRestLength(simulation, constraint, editedValue);
		}
		if (dragReal("Stiffness", state->stiffness, editedValue, 0.5f, 0.0f, 1e8f))
		{
			Bridge::setConstraintStiffness(simulation, constraint, editedValue);
		}
		if (dragReal("Damping", state->damping, editedValue, 0.05f, 0.0f, 1e6f))
		{
			Bridge::setConstraintDamping(simulation, constraint, editedValue);
		}
	}

	// Default settings for new constraints and a click hint.
	void Editor::drawConstraintPanel()
	{
		ImGui::Text("Type: %s", constraintName.c_str());
		ImGui::DragFloat("Stiffness", &constraintSettings.stiffness, 0.5f, 0.0f, 1e8f);
		ImGui::DragFloat("Damping", &constraintSettings.damping, 0.05f, 0.0f, 1e6f);
		ImGui::TextDisabled("Rest length = distance between the clicked points.");
		ImGui::TextUnformatted(hasFirstAnchor ? "Click the second body (Esc cancels)." : "Click the first body.");
	}
}
