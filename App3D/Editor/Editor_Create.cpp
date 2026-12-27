#include "Editor_Internal.h"

namespace PS_AGONY_EDITOR
{
	// Resting on the hit surface, otherwise on the y = 0 plane, otherwise in front of the camera.
	Vec3 Editor::findPlacement(Simulation& simulation)
	{
		// Distance from the center to the surface of the new shape, against 'direction'.
		const auto reach = [this](const Vec3& direction) -> Real
			{
				if (createShape == CreateShape::Sphere)
				{
					return static_cast<Real>(shapeRadius);
				}
				const Mat3 axes = glm::mat3_cast(Quat(Vec3(createRotation[0], createRotation[1], createRotation[2])));
				Real distance = 0;
				for (int axis = 0; axis < 3; axis++)
				{
					distance += std::fabs(glm::dot(axes[axis], direction)) * static_cast<Real>(boxSize[axis]) * Real(0.5);
				}
				return distance;
			};

		if (const auto pick = Bridge::pickCollider(simulation, mouseRay))
		{
			return snap(pick->point + pick->normal * reach(pick->normal));
		}

		if (mouseRay.direction.y < 0)
		{
			const Real distance = -mouseRay.origin.y / mouseRay.direction.y;
			if (distance > 0 && distance < MAX_GROUND_DISTANCE)
			{
				return snap(mouseRay.origin + mouseRay.direction * distance + Vec3(0, reach(Vec3(0, 1, 0)), 0));
			}
		}

		return snap(mouseRay.origin + mouseRay.direction * FREE_PLACE_DISTANCE);
	}

	// Fills the shape params from the create settings and the ghost transform.
	void Editor::rebuildGhost()
	{
		sphereParams.base.position = ghostPosition;
		sphereParams.base.velocity = ghostVelocity;
		sphereParams.base.rotation = Quat(Vec3(createRotation[0], createRotation[1], createRotation[2]));
		sphereParams.base.angularVelocity = Vec3(createAngularVelocity[0], createAngularVelocity[1], createAngularVelocity[2]);
		sphereParams.base.mass = createStatic ? Real(0) : static_cast<Real>(createMass);
		sphereParams.base.materialIndex = static_cast<MaterialIndex>(std::max(materialIndex, 0));
		sphereParams.radius = shapeRadius;

		boxParams.base = sphereParams.base;
		boxParams.size = Vec3(boxSize[0], boxSize[1], boxSize[2]);
	}

	// Creates a body from the ghost params and selects it.
	void Editor::spawn(Simulation& simulation)
	{
		std::optional<Handle> body;
		switch (createShape)
		{
		case CreateShape::Sphere: body = Bridge::createSphere(simulation, sphereParams); break;
		case CreateShape::Box: body = Bridge::createBox(simulation, boxParams); break;
		}
		if (!body)
		{
			setStatus("Creation failed.");
			return;
		}
		if (!isThrowMode || createStatic)
		{
			selected.clear();
			selected.push_back(*body);
		}
	}

	// A click spawns at the ghost, or in throw mode shoots from the camera towards the aim. Static bodies are not thrown.
	void Editor::updateCreate(Simulation& simulation, bool isOverUI)
	{
		const bool isThrowing = isThrowMode && !createStatic;

		isGhostVisible = !isOverUI && !isThrowing;
		if (isThrowing)
		{
			ghostPosition = viewCamera.position;
			ghostVelocity = mouseRay.direction * static_cast<Real>(throwSpeed);
		}
		else if (isGhostVisible)
		{
			ghostPosition = findPlacement(simulation);
			ghostVelocity = Vec3(0);
		}
		rebuildGhost();

		if (!isOverUI && ImGui::IsMouseClicked(0))
		{
			spawn(simulation);
		}
	}

	void Editor::renderPreview(PS_AGONY_RENDER::SimulationRenderer& renderer)
	{
		if (tool != Tool::Create || !isGhostVisible)
		{
			return;
		}
		switch (createShape)
		{
		case CreateShape::Sphere: renderer.renderObjectPreview(sphereParams); break;
		case CreateShape::Box: renderer.renderObjectPreview(boxParams); break;
		}
	}

	void Editor::drawCreatePanel(Simulation& simulation)
	{
		int shapeIndex = static_cast<int>(createShape);
		if (ImGui::Combo("Shape", &shapeIndex, "Sphere\0Box\0"))
		{
			createShape = static_cast<CreateShape>(shapeIndex);
		}

		switch (createShape)
		{
		case CreateShape::Sphere:
			ImGui::DragFloat("Radius", &shapeRadius, 0.02f, 0.01f, 100.0f);
			break;
		case CreateShape::Box:
			ImGui::DragFloat3("Size", boxSize, 0.02f, 0.01f, 100.0f);
			break;
		}

		ImGui::Checkbox("Static", &createStatic);
		ImGui::BeginDisabled(createStatic);
		ImGui::DragFloat("Mass", &createMass, 0.1f, 0.001f, 1e6f);
		ImGui::EndDisabled();
		ImGui::DragFloat3("Rotation", createRotation, 0.02f);
		ImGui::DragFloat3("Angular velocity", createAngularVelocity, 0.05f);
		materialCombo(simulation, "Material", materialIndex);
		ImGui::BeginDisabled(createStatic);
		ImGui::Checkbox("Throw", &isThrowMode);
		ImGui::DragFloat("Throw speed", &throwSpeed, 0.5f, 0.0f, 500.0f);
		ImGui::EndDisabled();
		ImGui::TextDisabled(isThrowMode && !createStatic ? "Click to throw." : "Click to place.");
	}
}
