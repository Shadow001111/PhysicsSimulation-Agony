#include "Editor_Internal.h"

namespace PS_AGONY_EDITOR
{
	namespace
	{
		const char* shapeName(ColliderShapeType type)
		{
			switch (type)
			{
			case ColliderShapeType::Circle: return "Circle";
			case ColliderShapeType::Box: return "Box";
			case ColliderShapeType::Polygon: return "Polygon";
			case ColliderShapeType::Capsule: return "Capsule";
			default: return "Unknown";
			}
		}
	}

	// Edits the single selected body: body properties, colliders, attachments.
	void Editor::drawInspector(Simulation& sim)
	{
		ImGui::Text("Selected: %zu", selected.size());
		if (selected.empty()) return;
		if (selected.size() > 1)
		{
			ImGui::TextDisabled("Inspector shows a single body only.");
			return;
		}

		const Handle body = selected.front();
		ImGui::Text("Body #%u", static_cast<unsigned>(body.slot));

		drawBodySection(sim, body);
		drawCollidersSection(sim, body);
		drawAttachmentsSection(sim, body);
	}

	void Editor::drawBodySection(Simulation& sim, Handle body)
	{
		const std::optional<Bridge::BodyInfo> info = Bridge::getBodyInfo(sim, body);
		if (!info) return;
		if (!ImGui::CollapsingHeader("Body", ImGuiTreeNodeFlags_DefaultOpen)) return;

		Vec2 editedVector{};
		Real editedValue{};

		if (dragVec2("Position", info->position, editedVector, 0.02f)) Bridge::setBodyPosition(sim, body, editedVector);
		if (dragReal("Rotation", info->rotation, editedValue, 0.01f)) Bridge::setBodyRotation(sim, body, editedValue);

		ImGui::BeginDisabled(info->isStatic);
		if (dragVec2("Velocity", info->velocity, editedVector, 0.05f)) Bridge::setBodyVelocity(sim, body, editedVector);
		if (dragReal("Angular velocity", info->angularVelocity, editedValue, 0.05f)) Bridge::setBodyAngularVelocity(sim, body, editedValue);
		ImGui::EndDisabled();

		bool isStaticChecked = info->isStatic;
		if (ImGui::Checkbox("Static", &isStaticChecked))
		{
			if (isStaticChecked)
			{
				lastDynamicMass = static_cast<float>(std::fmax(info->mass, MIN_MASS));
				Bridge::setBodyMass(sim, body, 0);
			}
			else
			{
				Bridge::setBodyMass(sim, body, static_cast<Real>(lastDynamicMass));
				Bridge::recomputeBodyInertia(sim, body);
			}
		}

		if (!isStaticChecked)
		{
			if (dragReal("Mass", info->mass, editedValue, 0.05f, static_cast<float>(MIN_MASS), 1e6f)) Bridge::setBodyMass(sim, body, editedValue);
			if (dragReal("Inertia", info->inertia, editedValue, 0.05f, 0.0f, 1e7f)) Bridge::setBodyInertia(sim, body, editedValue);

			ImGui::SetNextItemWidth(80.0f);
			ImGui::DragFloat("##density", &density, 0.05f, 0.0f, 1e5f);
			ImGui::SameLine();
			if (ImGui::Button("Mass from density"))
			{
				Bridge::setBodyMassFromDensity(sim, body, static_cast<Real>(density));
				Bridge::recomputeBodyInertia(sim, body);
			}
			if (ImGui::Button("Recompute inertia")) Bridge::recomputeBodyInertia(sim, body);
		}

		if (dragVec2("Local COM", info->localCenterOfMass, editedVector)) Bridge::setBodyLocalCenterOfMass(sim, body, editedVector);

		if (ImGui::Button("Stop"))
		{
			Bridge::setBodyVelocity(sim, body, Vec2(0, 0));
			Bridge::setBodyAngularVelocity(sim, body, 0);
		}
	}

	void Editor::drawColliderEditor(Simulation& sim, Handle collider, const Bridge::ColliderInfo& info)
	{
		Vec2 editedVector{};
		Real editedValue{};

		if (dragVec2("Offset", info.localOffset, editedVector)) Bridge::setColliderLocalOffset(sim, collider, editedVector);
		if (dragReal("Local rotation", info.localRotation, editedValue)) Bridge::setColliderLocalRotation(sim, collider, editedValue);

		int colliderMaterial = static_cast<int>(info.materialIndex);
		if (materialCombo(sim, "Material", colliderMaterial)) Bridge::setColliderMaterial(sim, collider, colliderMaterial);

		switch (info.shapeType)
		{
		case ColliderShapeType::Circle:
		{
			if (dragReal("Radius", info.radius, editedValue, 0.01f, 0.001f, 1000.0f)) Bridge::setCircleRadius(sim, collider, editedValue);
			break;
		}
		case ColliderShapeType::Box:
		{
			if (dragVec2("Size", info.halfExtents * Real(2), editedVector, 0.01f, 0.001f, 1000.0f)) Bridge::setBoxSize(sim, collider, editedVector);
			break;
		}
		case ColliderShapeType::Capsule:
		{
			Real length = info.halfLength * Real(2);
			Real radius = info.radius;
			const bool isLengthChanged = dragReal("Length", length, length, 0.01f, 0.001f, 1000.0f);
			const bool isRadiusChanged = dragReal("Radius", radius, radius, 0.01f, 0.001f, 1000.0f);
			if (isLengthChanged || isRadiusChanged) Bridge::setCapsuleShape(sim, collider, length, radius);
			break;
		}
		default:
		{
			ImGui::TextDisabled("Polygon vertex editing is not available.");
			break;
		}
		}

		int callbackId = static_cast<int>(info.callbackId);
		float threshold = static_cast<float>(info.eventThreshold);
		ImGui::SetNextItemWidth(60.0f);
		const bool isCallbackChanged = ImGui::InputInt("Callback", &callbackId, 0, 0, ImGuiInputTextFlags_EnterReturnsTrue);
		ImGui::SameLine();
		ImGui::SetNextItemWidth(80.0f);
		const bool isThresholdChanged = ImGui::DragFloat("Threshold", &threshold, 0.1f, 0.001f, 1e6f);
		if (isCallbackChanged || isThresholdChanged)
		{
			const CollisionCallbackIndex callbackIndex = static_cast<CollisionCallbackIndex>(std::max(callbackId, 0));
			if (!Bridge::setColliderCallback(sim, collider, callbackIndex, static_cast<Real>(threshold)))
			{
				setStatus("Callback rejected (dead id or non-positive threshold).");
			}
		}
	}

	void Editor::drawCollidersSection(Simulation& sim, Handle body)
	{
		if (!ImGui::CollapsingHeader("Colliders", ImGuiTreeNodeFlags_DefaultOpen)) return;

		Bridge::getBodyColliders(sim, body, colliderScratch);

		Handle colliderToDelete{};
		bool isDeleteRequested = false;

		for (const Handle collider : colliderScratch)
		{
			const std::optional<Bridge::ColliderInfo> info = Bridge::getColliderInfo(sim, collider);
			if (!info) continue;

			ImGuiTreeNodeFlags flags = ImGuiTreeNodeFlags_DefaultOpen;
			if (activeCollider && Bridge::slotEqual(*activeCollider, collider)) flags |= ImGuiTreeNodeFlags_Selected;

			ImGui::PushID(static_cast<int>(collider.slot));
			if (ImGui::TreeNodeEx("##collider", flags, "%s #%u", shapeName(info->shapeType), static_cast<unsigned>(collider.slot)))
			{
				drawColliderEditor(sim, collider, *info);
				if (ImGui::Button("Delete collider"))
				{
					colliderToDelete = collider;
					isDeleteRequested = true;
				}
				ImGui::TreePop();
			}
			ImGui::PopID();
		}

		bool isAddFailed = false;
		if (ImGui::Button("+ Circle")) isAddFailed |= !Bridge::addCircleCollider(sim, body, NEW_CIRCLE_RADIUS);
		ImGui::SameLine();
		if (ImGui::Button("+ Box")) isAddFailed |= !Bridge::addBoxCollider(sim, body, Vec2(NEW_BOX_SIDE, NEW_BOX_SIDE));
		ImGui::SameLine();
		if (ImGui::Button("+ Capsule")) isAddFailed |= !Bridge::addCapsuleCollider(sim, body, NEW_CAPSULE_LENGTH, NEW_CAPSULE_RADIUS);
		if (isAddFailed) setStatus("Collider creation failed.");
		ImGui::TextDisabled("Mass/inertia are not updated by collider edits.");

		if (isDeleteRequested) Bridge::destroyCollider(sim, colliderToDelete);
	}

	void Editor::drawAttachmentsSection(Simulation& sim, Handle body)
	{
		if (!ImGui::CollapsingHeader("Attachments")) return;

		// Snapshot as handles: destroying a constraint swaps dense indices.
		Bridge::getBodyConstraints(sim, body, constraintScratch);
		ImGui::Text("Constraints attached: %zu", constraintScratch.size());

		std::optional<Bridge::ConstraintRef> constraintToDestroy;
		for (const Bridge::ConstraintRef constraint : constraintScratch)
		{
			const std::string& name = constraintNames[static_cast<size_t>(constraint.type)];

			ImGui::PushID(static_cast<int>(constraint.type));
			ImGui::PushID(static_cast<int>(constraint.handle.slot));
			if (ImGui::TreeNodeEx("##constraint", ImGuiTreeNodeFlags_DefaultOpen, "%s #%u", name.c_str(), static_cast<unsigned>(constraint.handle.slot)))
			{
				drawConstraintEditor(sim, constraint);
				if (ImGui::Button("Destroy")) constraintToDestroy = constraint;
				ImGui::TreePop();
			}
			ImGui::PopID();
			ImGui::PopID();
		}

		if (constraintToDestroy) Bridge::destroyConstraint(sim, *constraintToDestroy);
	}
}
