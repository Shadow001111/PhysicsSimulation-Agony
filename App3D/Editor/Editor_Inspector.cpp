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
		// Incremental, degrees around the world axes.
		if (dragVec3("Rotate", Vec3(0), editedVector, 0.5f))
		{
			Bridge::setBodyRotation(simulation, body, fromEulerDegrees(editedVector) * info->rotation);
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
			}

			SymmetricMat3 inertia = info->inertia;
			const bool isDiagonalChanged = dragVec3("Inertia", Vec3(inertia.xx, inertia.yy, inertia.zz), editedVector, 0.05f, 0.0f, 1e7f);
			if (isDiagonalChanged)
			{
				inertia.xx = editedVector.x;
				inertia.yy = editedVector.y;
				inertia.zz = editedVector.z;
			}
			const bool isProductChanged = dragVec3("Inertia xy/xz/yz", Vec3(inertia.xy, inertia.xz, inertia.yz), editedVector, 0.01f);
			if (isProductChanged)
			{
				inertia.xy = editedVector.x;
				inertia.xz = editedVector.y;
				inertia.yz = editedVector.z;
			}
			if (isDiagonalChanged || isProductChanged)
			{
				Bridge::setBodyInertia(simulation, body, inertia);
			}

			ImGui::SetNextItemWidth(80.0f);
			ImGui::DragFloat("##density", &density, 0.05f, 0.0f, 1e5f);
			ImGui::SameLine();
			if (ImGui::Button("Mass from density"))
			{
				Bridge::setBodyMassFromDensity(simulation, body, static_cast<Real>(density));
				Bridge::recomputeBodyInertia(simulation, body);
			}
			if (ImGui::Button("Recompute inertia"))
			{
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

	void Editor::drawColliderEditor(Simulation& simulation, Handle collider, const Bridge::ColliderInfo& info)
	{
		Vec3 editedVector{};
		Real editedValue{};

		if (dragVec3("Offset", info.localOffset, editedVector))
		{
			Bridge::setColliderLocalOffset(simulation, collider, editedVector);
		}
		if (dragVec3("Rotate", Vec3(0), editedVector, 0.5f))
		{
			Bridge::setColliderLocalRotation(simulation, collider, fromEulerDegrees(editedVector) * info.localRotation);
		}

		int colliderMaterial = static_cast<int>(info.materialIndex);
		if (materialCombo(simulation, "Material", colliderMaterial))
		{
			Bridge::setColliderMaterial(simulation, collider, colliderMaterial);
		}
		if (dragReal("Radius", info.radius, editedValue, 0.01f, 0.001f, 1000.0f))
		{
			Bridge::setSphereRadius(simulation, collider, editedValue);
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
			if (ImGui::TreeNodeEx("##collider", flags, "Sphere #%u", static_cast<unsigned>(collider.slot)))
			{
				drawColliderEditor(simulation, collider, *info);
				if (ImGui::Button("Delete collider"))
				{
					colliderToDelete = collider;
					isDeleteRequested = true;
				}
				ImGui::TreePop();
			}
			ImGui::PopID();
		}

		if (ImGui::Button("+ Sphere") && !Bridge::addSphereCollider(simulation, body, NEW_SPHERE_RADIUS))
		{
			setStatus("Collider creation failed.");
		}
		ImGui::TextDisabled("Mass/inertia are not updated by collider edits.");

		if (isDeleteRequested)
		{
			Bridge::destroyCollider(simulation, colliderToDelete);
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
			ImGui::PushID(static_cast<int>(constraint.handle.slot));
			if (ImGui::TreeNodeEx("##constraint", ImGuiTreeNodeFlags_DefaultOpen, "%s #%u", constraintName.c_str(), static_cast<unsigned>(constraint.handle.slot)))
			{
				drawConstraintEditor(simulation, constraint);
				if (ImGui::Button("Destroy"))
				{
					constraintToDestroy = constraint;
				}
				ImGui::TreePop();
			}
			ImGui::PopID();
		}

		if (constraintToDestroy)
		{
			Bridge::destroyConstraint(simulation, *constraintToDestroy);
		}
	}
}
