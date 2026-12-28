#include "Editor_Internal.h"

namespace PS_AGONY_EDITOR
{
	ConstraintType Editor::currentConstraintType() const
	{
		return static_cast<ConstraintType>(constraintTypeIndex);
	}

	// Builds constraint names, the combo item list and default settings once.
	void Editor::cacheConstraintInfo(Simulation& simulation)
	{
		if (isConstraintInfoCached)
		{
			return;
		}
		isConstraintInfoCached = true;

		constraintCombo.clear();
		for (size_t i = 0; i < CONSTRAINT_TYPE_COUNT; i++)
		{
			const ConstraintType type = static_cast<ConstraintType>(i);
			constraintNames[i] = Bridge::getConstraintName(simulation, type);
			constraintSettings[i] = Bridge::getDefaultConstraintSettings(type);
			constraintCombo += constraintNames[i];
			constraintCombo.push_back('\0');
		}
	}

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
			currentConstraintType(),
			firstBody,
			firstLocalAnchor,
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
	void Editor::drawConstraintEditor(Simulation& simulation, Bridge::ConstraintRef constraint)
	{
		const std::optional<Bridge::ConstraintState> state = Bridge::getConstraintState(simulation, constraint);
		if (!state)
		{
			return;
		}

		const uint32_t traits = Bridge::getConstraintTraits(constraint.type);
		Vec3 editedVector{};
		Real editedValue{};

		ImGui::Text("Bodies: #%u - #%u", static_cast<unsigned>(state->bodyA.slot), static_cast<unsigned>(state->bodyB.slot));
		if (traits & Bridge::TRAIT_ANCHORS)
		{
			if (dragVec3("Anchor A", state->localAnchorA, editedVector))
			{
				Bridge::setConstraintAnchorA(simulation, constraint, editedVector);
			}
			if (dragVec3("Anchor B", state->localAnchorB, editedVector))
			{
				Bridge::setConstraintAnchorB(simulation, constraint, editedVector);
			}
		}
		if (traits & Bridge::TRAIT_AXIS)
		{
			if (dragVec3("Axis A", state->localAxisA, editedVector, 0.005f))
			{
				Bridge::setConstraintAxisA(simulation, constraint, editedVector);
			}
		}
		if (traits & Bridge::TRAIT_AXIS_B)
		{
			if (dragVec3("Axis B", state->localAxisB, editedVector, 0.005f))
			{
				Bridge::setConstraintAxisB(simulation, constraint, editedVector);
			}
		}
		if (traits & Bridge::TRAIT_REST_LENGTH)
		{
			if (dragReal("Rest length", state->restLength, editedValue, 0.01f, 0.0f, 1e4f))
			{
				Bridge::setConstraintRestLength(simulation, constraint, editedValue);
			}
		}
		if (traits & Bridge::TRAIT_STIFFNESS)
		{
			if (dragReal("Stiffness", state->stiffness, editedValue, 0.5f, 0.0f, 1e8f))
			{
				Bridge::setConstraintStiffness(simulation, constraint, editedValue);
			}
			if (dragReal("Damping", state->damping, editedValue, 0.05f, 0.0f, 1e6f))
			{
				Bridge::setConstraintDamping(simulation, constraint, editedValue);
			}
		}
		if (traits & Bridge::TRAIT_LIMITS)
		{
			bool isLimitEnabled = state->enableLimit;
			if (ImGui::Checkbox("Limit", &isLimitEnabled))
			{
				Bridge::setConstraintLimitEnabled(simulation, constraint, isLimitEnabled);
			}

			float limits[2] = { static_cast<float>(state->lowerLimit), static_cast<float>(state->upperLimit) };
			if (ImGui::DragFloat2("Lower / upper", limits, 0.01f))
			{
				Bridge::setConstraintLimits(simulation, constraint, static_cast<Real>(limits[0]), static_cast<Real>(limits[1]));
			}
		}
		if (traits & Bridge::TRAIT_REFERENCE_ROTATION)
		{
			if (ImGui::Button("Reset reference rotation"))
			{
				Bridge::resetConstraintReferenceRotation(simulation, constraint);
			}
		}
		if (traits & Bridge::TRAIT_MOTOR)
		{
			if (dragReal("Target speed", state->targetSpeed, editedValue, 0.05f, -1e4f, 1e4f))
			{
				Bridge::setConstraintTargetSpeed(simulation, constraint, editedValue);
			}
			if (dragReal("Max torque", state->maxTorque, editedValue, 0.5f, 0.0f, 1e8f))
			{
				Bridge::setConstraintMaxTorque(simulation, constraint, editedValue);
			}
			ImGui::Text("Impulse: %.3f", static_cast<double>(state->accumulatedImpulse));
		}
	}

	// Constraint type selection, default settings for new constraints and a click hint.
	void Editor::drawConstraintPanel()
	{
		if (ImGui::Combo("Type", &constraintTypeIndex, constraintCombo.c_str()))
		{
			hasFirstAnchor = false;
		}

		const uint32_t traits = Bridge::getConstraintTraits(currentConstraintType());
		Bridge::ConstraintSettings& settings = constraintSettings[constraintTypeIndex];

		if (traits & Bridge::TRAIT_STIFFNESS)
		{
			ImGui::DragFloat("Stiffness", &settings.stiffness, 0.5f, 0.0f, 1e8f);
			ImGui::DragFloat("Damping", &settings.damping, 0.05f, 0.0f, 1e6f);
		}
		if (traits & Bridge::TRAIT_AXIS)
		{
			ImGui::DragFloat3("World axis", settings.axis, 0.01f, -1.0f, 1.0f);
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
		if (traits & Bridge::TRAIT_REST_LENGTH)
		{
			ImGui::TextDisabled("Rest length = distance between the clicked points.");
		}
		if (currentConstraintType() == ConstraintType::PrismaticJoint)
		{
			ImGui::TextDisabled("Axis = first to second point (world axis if they coincide).");
		}
		if (traits & Bridge::TRAIT_MOTOR)
		{
			ImGui::TextDisabled("The second body is driven relative to the first.");
		}
		ImGui::TextUnformatted(hasFirstAnchor ? "Click the second body (Esc cancels)." : "Click the first body.");
	}
}
