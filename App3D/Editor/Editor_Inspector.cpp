#include "Editor_Internal.h"

namespace PS_AGONY_EDITOR
{
	// Edits the single selected body: body properties, colliders, attachments.
	void Editor::drawInspector(Simulation& simulation)
	{
		ImGui::Text("Selected: %zu", selected.size());
		if (selected.empty())
		{
			return;
		}
		if (selected.size() > 1)
		{
			ImGui::TextDisabled("Inspector shows a single body only.");
			return;
		}

		const Handle body = selected.front();
		ImGui::Text("Body #%u", static_cast<unsigned>(body.slot));
		drawBodySection(simulation, body);
		drawCollidersSection(simulation, body);
		drawAttachmentsSection(simulation, body);
	}

	void Editor::drawBodySection(Simulation& simulation, Handle body)
	{
		const std::optional<Bridge::BodyInfo> info = Bridge::getBodyInfo(simulation, body);
		if (!info)
		{
			return;
		}
		if (!ImGui::CollapsingHeader("Body", ImGuiTreeNodeFlags_DefaultOpen))
		{
			return;
		}

		const bool isStatic = info->invMass == 0;
		Vec3 editedVector{};
		Real editedValue{};

		if (dragVec3("Position", info->position, editedVector, 0.02f))
		{
			Bridge::setBodyPosition(simulation, body, editedVector);
		}
		ImGui::BeginDisabled(isStatic);
		if (dragVec3("Velocity", info->velocity, editedVector, 0.05f))
		{
			Bridge::setBodyVelocity(simulation, body, editedVector);
		}
		if (dragVec3("Angular velocity", info->angularVelocity, editedVector, 0.05f))
		{
			Bridge::setBodyAngularVelocity(simulation, body, editedVector);
		}
		ImGui::EndDisabled();

		bool isStaticChecked = isStatic;
		if (ImGui::Checkbox("Static", &isStaticChecked))
		{
			if (isStaticChecked)
			{
				lastDynamicMass = static_cast<float>(std::fmax(info->mass, MIN_MASS));
				Bridge::setBodyMass(simulation, body, 0);
			}
			else
			{
				Bridge::setBodyMass(simulation, body, static_cast<Real>(lastDynamicMass));
				Bridge::recomputeBodyInertia(simulation, body);
			}
		}

		if (!isStaticChecked)
		{
			if (dragReal("Mass", info->mass, editedValue, 0.05f, static_cast<float>(MIN_MASS), 1e6f))
			{
				Bridge::setBodyMass(simulation, body, editedValue);
				Bridge::recomputeBodyInertia(simulation, body);
			}

			ImGui::SetNextItemWidth(80.0f);
			ImGui::DragFloat("##density", &density, 0.05f, 0.0f, 1e5f);
			ImGui::SameLine();
			if (ImGui::Button("Mass from density"))
			{
				Bridge::setBodyMassFromDensity(simulation, body, static_cast<Real>(density));
				Bridge::recomputeBodyInertia(simulation, body);
			}
		}

		if (dragVec3("Local COM", info->localCenterOfMass, editedVector))
		{
			Bridge::setBodyLocalCenterOfMass(simulation, body, editedVector);
		}
		if (ImGui::Button("Stop"))
		{
			Bridge::setBodyVelocity(simulation, body, Vec3(0));
			Bridge::setBodyAngularVelocity(simulation, body, Vec3(0));
		}
	}

	// Returns true when the shape changed.
	bool Editor::drawColliderEditor(Simulation& simulation, Handle collider, const Bridge::ColliderInfo& info)
	{
		Vec3 editedVector{};
		Real editedValue{};
		bool isShapeChanged = false;

		if (dragVec3("Offset", info.localOffset, editedVector))
		{
			Bridge::setColliderLocalOffset(simulation, collider, editedVector);
			isShapeChanged = true;
		}

		int colliderMaterial = static_cast<int>(info.materialIndex);
		if (materialCombo(simulation, "Material", colliderMaterial))
		{
			Bridge::setColliderMaterial(simulation, collider, colliderMaterial);
		}
		switch (info.shapeType)
		{
		case ColliderShapeType::Sphere:
		{
			if (dragReal("Radius", info.radius, editedValue, 0.01f, 0.001f, 1000.0f))
			{
				Bridge::setSphereRadius(simulation, collider, editedValue);
				isShapeChanged = true;
			}
			break;
		}
		case ColliderShapeType::Capsule:
		{
			const Real length = info.halfLength * Real(2);
			if (dragReal("Radius", info.radius, editedValue, 0.01f, 0.001f, 1000.0f))
			{
				Bridge::setCapsuleShape(simulation, collider, length, editedValue);
				isShapeChanged = true;
			}
			if (dragReal("Length", length, editedValue, 0.01f, 0.0f, 1000.0f))
			{
				Bridge::setCapsuleShape(simulation, collider, editedValue, info.radius);
				isShapeChanged = true;
			}
			if (dragVec3("Local rotation", Vec3(0), editedVector))
			{
				Bridge::setColliderLocalRotation(simulation, collider, info.localRotation * Quat(editedVector));
				isShapeChanged = true;
			}
			break;
		}
		case ColliderShapeType::Polyhedron:
		{
			ImGui::TextDisabled("Polyhedron vertex editing is not available.");
			if (dragVec3("Local rotation", Vec3(0), editedVector))
			{
				Bridge::setColliderLocalRotation(simulation, collider, info.localRotation * Quat(editedVector));
				isShapeChanged = true;
			}
			break;
		}
		case ColliderShapeType::Box:
		{
			if (dragVec3("Size", info.halfExtents * Real(2), editedVector, 0.01f, 0.001f, 1000.0f))
			{
				Bridge::setBoxSize(simulation, collider, editedVector);
				isShapeChanged = true;
			}
			// Incremental: turns the collider around its own axes by the dragged amount.
			if (dragVec3("Local rotation", Vec3(0), editedVector))
			{
				Bridge::setColliderLocalRotation(simulation, collider, info.localRotation * Quat(editedVector));
				isShapeChanged = true;
			}
			break;
		}
		default:
			break;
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
			if (!Bridge::setColliderCallback(simulation, collider, callbackIndex, static_cast<Real>(threshold)))
			{
				setStatus("Callback rejected (dead id or non-positive threshold).");
			}
		}
		return isShapeChanged;
	}

	void Editor::drawCollidersSection(Simulation& simulation, Handle body)
	{
		if (!ImGui::CollapsingHeader("Colliders", ImGuiTreeNodeFlags_DefaultOpen))
		{
			return;
		}

		Bridge::getBodyColliders(simulation, body, colliderScratch);

		Handle colliderToDelete{};
		bool isDeleteRequested = false;
		bool isShapeChanged = false;

		for (const Handle collider : colliderScratch)
		{
			const std::optional<Bridge::ColliderInfo> info = Bridge::getColliderInfo(simulation, collider);
			if (!info)
			{
				continue;
			}

			ImGuiTreeNodeFlags flags = ImGuiTreeNodeFlags_DefaultOpen;
			if (activeCollider && Bridge::slotEqual(*activeCollider, collider))
			{
				flags |= ImGuiTreeNodeFlags_Selected;
			}

			ImGui::PushID(static_cast<int>(collider.slot));
			if (ImGui::TreeNodeEx("##collider", flags, "%s #%u", info->shapeType == ColliderShapeType::Box ? "Box" : info->shapeType == ColliderShapeType::Polyhedron ? "Polyhedron" : info->shapeType == ColliderShapeType::Capsule ? "Capsule" : "Sphere", static_cast<unsigned>(collider.slot)))
			{
				isShapeChanged |= drawColliderEditor(simulation, collider, *info);
				if (ImGui::Button("Delete collider"))
				{
					colliderToDelete = collider;
					isDeleteRequested = true;
				}
				ImGui::TreePop();
			}
			ImGui::PopID();
		}

		if (ImGui::Button("+ Sphere"))
		{
			if (Bridge::addSphereCollider(simulation, body, NEW_SPHERE_RADIUS))
			{
				isShapeChanged = true;
			}
			else
			{
				setStatus("Collider creation failed.");
			}
		}

		ImGui::SameLine();
		if (ImGui::Button("+ Box"))
		{
			if (Bridge::addBoxCollider(simulation, body, Vec3(NEW_BOX_SIDE)))
			{
				isShapeChanged = true;
			}
			else
			{
				setStatus("Collider creation failed.");
			}
		}

		ImGui::SameLine();
		if (ImGui::Button("+ Capsule"))
		{
			if (Bridge::addCapsuleCollider(simulation, body, NEW_CAPSULE_LENGTH, NEW_CAPSULE_RADIUS))
			{
				isShapeChanged = true;
			}
			else
			{
				setStatus("Collider creation failed.");
			}
		}

		if (isDeleteRequested)
		{
			Bridge::destroyCollider(simulation, colliderToDelete);
			isShapeChanged = true;
		}

		if (isShapeChanged)
		{
			const std::optional<Bridge::BodyInfo> bodyInfo = Bridge::getBodyInfo(simulation, body);
			if (bodyInfo && bodyInfo->invMass != 0)
			{
				Bridge::recomputeBodyInertia(simulation, body);
			}
		}
	}

	void Editor::drawAttachmentsSection(Simulation& simulation, Handle body)
	{
		if (!ImGui::CollapsingHeader("Attachments"))
		{
			return;
		}

		// Snapshot as handles: destroying a constraint swaps dense indices.
		Bridge::getBodyConstraints(simulation, body, constraintScratch);
		ImGui::Text("Constraints attached: %zu", constraintScratch.size());

		std::optional<Bridge::ConstraintRef> constraintToDestroy;
		for (const Bridge::ConstraintRef constraint : constraintScratch)
		{
			const std::string& name = constraintNames[static_cast<size_t>(constraint.type)];

			ImGui::PushID(static_cast<int>(constraint.type));
			ImGui::PushID(static_cast<int>(constraint.handle.slot));
			if (ImGui::TreeNodeEx("##constraint", ImGuiTreeNodeFlags_DefaultOpen, "%s #%u", name.c_str(), static_cast<unsigned>(constraint.handle.slot)))
			{
				drawConstraintEditor(simulation, constraint);
				if (ImGui::Button("Destroy"))
				{
					constraintToDestroy = constraint;
				}
				ImGui::TreePop();
			}
			ImGui::PopID();
			ImGui::PopID();
		}

		if (constraintToDestroy)
		{
			Bridge::destroyConstraint(simulation, *constraintToDestroy);
		}
	}
}
