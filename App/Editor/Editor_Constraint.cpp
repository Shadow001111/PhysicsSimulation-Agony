#include "Editor_Internal.h"

namespace PS_AGONY_EDITOR
{
	ConstraintType Editor::currentConstraintType() const
	{
		return static_cast<ConstraintType>(constraintTypeIndex);
	}

	// Builds constraint names, the combo item list and default settings once.
	void Editor::cacheConstraintInfo(Simulation& sim)
	{
		if (isConstraintInfoCached) return;
		isConstraintInfoCached = true;

		constraintCombo.clear();
		for (size_t i = 0; i < CONSTRAINT_TYPE_COUNT; i++)
		{
			const ConstraintType type = static_cast<ConstraintType>(i);
			constraintNames[i] = Bridge::getConstraintName(sim, type);
			constraintSettings[i] = Bridge::getDefaultConstraintSettings(type);
			constraintCombo += constraintNames[i];
			constraintCombo.push_back('\0');
		}
	}

	// Esc cancels the first anchor. A click picks a body and an anchor point (local to its center of mass).
	// Single-body types need one click, two-body types need two.
	void Editor::updateConstraint(Simulation& sim, bool isOverUI)
	{
		if (ImGui::IsKeyPressed(ImGuiKey_Escape, false)) hasFirstAnchor = false;
		if (isOverUI || !ImGui::IsMouseClicked(0)) return;

		const std::optional<Bridge::PickResult> pick = Bridge::pickCollider(sim, mouseWorld, worldPerPixel * PICK_TOLERANCE_PIXELS, queryScratch);
		if (!pick)
		{
			hasFirstAnchor = false;
			return;
		}

		const std::optional<Bridge::BodyFrame> frame = Bridge::getBodyFrame(sim, pick->body);
		if (!frame) return;
		const Vec2 localAnchor = Bridge::worldToLocal(*frame, mouseWorld);

		const bool isTwoBodies = (Bridge::getConstraintTraits(currentConstraintType()) & Bridge::TRAIT_TWO_BODIES) != 0;
		if (!isTwoBodies)
		{
			createConstraint(sim, pick->body, localAnchor, pick->body, localAnchor);
			hasFirstAnchor = false;
			return;
		}

		if (!hasFirstAnchor)
		{
			hasFirstAnchor = true;
			firstBody = pick->body;
			firstLocalAnchor = localAnchor;
			return;
		}

		createConstraint(sim, firstBody, firstLocalAnchor, pick->body, localAnchor);
		hasFirstAnchor = false;
	}

	void Editor::createConstraint(Simulation& sim, Handle bodyA, Vec2 localAnchorA, Handle bodyB, Vec2 localAnchorB)
	{
		const Bridge::ConstraintCreateResult result = Bridge::createConstraint(
			sim,
			currentConstraintType(),
			bodyA,
			localAnchorA,
			bodyB,
			localAnchorB,
			constraintSettings[constraintTypeIndex]);

		switch (result)
		{
		case Bridge::ConstraintCreateResult::Created: setStatus("Constraint created."); break;
		case Bridge::ConstraintCreateResult::StaleBody: setStatus("Body no longer exists."); break;
		case Bridge::ConstraintCreateResult::SameBody: setStatus("Pick two different bodies."); break;
		case Bridge::ConstraintCreateResult::Failed: setStatus("Constraint creation failed."); break;
		}
	}

	// Edits one constraint. Reads the stored state every frame.
	void Editor::drawConstraintEditor(Simulation& sim, Bridge::ConstraintRef constraint)
	{
		const std::optional<Bridge::ConstraintState> state = Bridge::getConstraintState(sim, constraint);
		if (!state) return;

		const uint32_t traits = Bridge::getConstraintTraits(constraint.type);
		Vec2 editedVector{};
		Real editedValue{};

		if (traits & Bridge::TRAIT_TWO_BODIES)
		{
			ImGui::Text("Bodies: #%u - #%u", static_cast<unsigned>(state->bodyA.slot), static_cast<unsigned>(state->bodyB.slot));
			if (dragVec2("Anchor A", state->localAnchorA, editedVector)) Bridge::setConstraintAnchorA(sim, constraint, editedVector);
			if (dragVec2("Anchor B", state->localAnchorB, editedVector)) Bridge::setConstraintAnchorB(sim, constraint, editedVector);
		}
		if (traits & Bridge::TRAIT_AXIS)
		{
			if (dragVec2("Axis A", state->localAxisA, editedVector, 0.005f)) Bridge::setConstraintAxisA(sim, constraint, editedVector);
		}
		if (traits & Bridge::TRAIT_REST_LENGTH)
		{
			if (dragReal("Rest length", state->restLength, editedValue, 0.01f, 0.0f, 1e4f)) Bridge::setConstraintRestLength(sim, constraint, editedValue);
		}
		if (traits & Bridge::TRAIT_STIFFNESS)
		{
			if (dragReal("Stiffness", state->stiffness, editedValue, 0.5f, 0.0f, 1e8f)) Bridge::setConstraintStiffness(sim, constraint, editedValue);
			if (dragReal("Damping", state->damping, editedValue, 0.05f, 0.0f, 1e6f)) Bridge::setConstraintDamping(sim, constraint, editedValue);
		}
		if (traits & Bridge::TRAIT_LIMITS)
		{
			bool isLimitEnabled = state->enableLimit;
			if (ImGui::Checkbox("Limit", &isLimitEnabled)) Bridge::setConstraintLimitEnabled(sim, constraint, isLimitEnabled);

			float limits[2] = { static_cast<float>(state->lowerLimit), static_cast<float>(state->upperLimit) };
			if (ImGui::DragFloat2("Lower / upper", limits, 0.01f))
			{
				Bridge::setConstraintLimits(sim, constraint, static_cast<Real>(limits[0]), static_cast<Real>(limits[1]));
			}
		}
		if (traits & Bridge::TRAIT_REFERENCE_ANGLE)
		{
			if (ImGui::Button("Reset reference angle")) Bridge::resetConstraintReferenceAngle(sim, constraint);
		}
		if (traits & Bridge::TRAIT_MOTOR)
		{
			if (dragReal("Target speed", state->targetSpeed, editedValue, 0.05f, -1e4f, 1e4f)) Bridge::setConstraintTargetSpeed(sim, constraint, editedValue);
			if (dragReal("Max torque", state->maxTorque, editedValue, 0.5f, 0.0f, 1e8f)) Bridge::setConstraintMaxTorque(sim, constraint, editedValue);
			ImGui::Text("Impulse: %.3f", static_cast<double>(state->accumulatedImpulse));
		}
	}

	// Constraint type selection, default settings for new constraints and a click hint.
	void Editor::drawConstraintPanel()
	{
		if (ImGui::Combo("Type", &constraintTypeIndex, constraintCombo.c_str())) hasFirstAnchor = false;

		const uint32_t traits = Bridge::getConstraintTraits(currentConstraintType());
		Bridge::ConstraintSettings& settings = constraintSettings[constraintTypeIndex];

		if (traits & Bridge::TRAIT_STIFFNESS)
		{
			ImGui::DragFloat("Stiffness", &settings.stiffness, 0.5f, 0.0f, 1e8f);
			ImGui::DragFloat("Damping", &settings.damping, 0.05f, 0.0f, 1e6f);
		}
		if (traits & Bridge::TRAIT_LIMITS)
		{
			ImGui::Checkbox("Limit", &settings.enableLimit);
			ImGui::BeginDisabled(!settings.enableLimit);
			ImGui::DragFloat("Lower", &settings.lowerLimit, 0.01f);
			ImGui::DragFloat("Upper", &settings.upperLimit, 0.01f);
			ImGui::EndDisabled();
		}
		if (traits & Bridge::TRAIT_MOTOR)
		{
			ImGui::DragFloat("Target speed", &settings.targetSpeed, 0.05f);
			ImGui::DragFloat("Max torque", &settings.maxTorque, 0.5f, 0.0f, 1e8f);
		}
		if (traits & Bridge::TRAIT_REST_LENGTH) ImGui::TextDisabled("Rest length = distance between the clicked points.");
		if (traits & Bridge::TRAIT_AXIS) ImGui::TextDisabled("Axis = direction from the first to the second point.");

		if ((traits & Bridge::TRAIT_TWO_BODIES) == 0) ImGui::TextUnformatted("Click the body.");
		else if (hasFirstAnchor) ImGui::TextUnformatted("Click the second body (Esc cancels).");
		else ImGui::TextUnformatted("Click the first body.");
	}
}
