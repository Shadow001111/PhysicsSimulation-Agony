#include "Editor_Internal.h"

namespace PS_AGONY_EDITOR
{
	// Resting on the hit surface, otherwise on the y = 0 plane, otherwise in front of the camera.
	Vec3 Editor::findPlacement(Simulation& simulation)
	{
		const Real radius = static_cast<Real>(shapeRadius);

		if (const auto pick = Bridge::pickCollider(simulation, mouseRay))
		{
			return snap(pick->point + pick->normal * radius);
		}

		if (mouseRay.direction.y < 0)
		{
			const Real distance = -mouseRay.origin.y / mouseRay.direction.y;
			if (distance > 0 && distance < MAX_GROUND_DISTANCE)
			{
				return snap(mouseRay.origin + mouseRay.direction * distance + Vec3(0, radius, 0));
			}
		}

		return snap(mouseRay.origin + mouseRay.direction * FREE_PLACE_DISTANCE);
	}

	// Fills the sphere params from the create settings and the ghost transform.
	void Editor::rebuildGhost()
	{
		sphereParams.base.position = ghostPosition;
		sphereParams.base.velocity = ghostVelocity;
		sphereParams.base.rotation = fromEulerDegrees(Vec3(createRotation[0], createRotation[1], createRotation[2]));
		sphereParams.base.angularVelocity = Vec3(createAngularVelocity[0], createAngularVelocity[1], createAngularVelocity[2]);
		sphereParams.base.mass = createStatic ? Real(0) : static_cast<Real>(createMass);
		sphereParams.base.materialIndex = static_cast<MaterialIndex>(std::max(materialIndex, 0));
		sphereParams.radius = shapeRadius;
	}

	// Creates a body from the ghost params and selects it.
	void Editor::spawn(Simulation& simulation)
	{
		const std::optional<Handle> body = Bridge::createSphere(simulation, sphereParams);
		if (!body)
		{
			setStatus("Creation failed.");
			return;
		}
		selected.clear();
		selected.push_back(*body);
	}

	// Ghost placement, Esc cancel, click-drag launch and spawn on release.
	// Launch velocity = pull back on a camera facing plane * launchScale, zero inside the dead zone and for static bodies.
	void Editor::updateCreate(GLFWwindow* window, Simulation& simulation, bool isOverUI)
	{
		const Vec3 forward = viewCamera.getForward();

		// Point under the cursor on the camera facing plane through the ghost.
		const auto pointOnPlane = [&](const Vec3& planePoint)
		{
			const Real distance = glm::dot(planePoint - mouseRay.origin, forward) / glm::dot(mouseRay.direction, forward);
			return mouseRay.origin + mouseRay.direction * distance;
		};

		isGhostVisible = !isOverUI || isCreating;
		if (isCreating)
		{
			const bool isLaunching = glm::distance(cursor, createCursor) >= MIN_DRAG_PIXELS;
			const Real launchFactor = (isLaunching && !createStatic) ? static_cast<Real>(launchScale) : Real(0);
			ghostPosition = createStart;
			ghostVelocity = (pullStart - pointOnPlane(createStart)) * launchFactor;
		}
		else if (isGhostVisible)
		{
			ghostPosition = findPlacement(simulation);
			ghostVelocity = Vec3(0);
		}
		rebuildGhost();

		if (ImGui::IsKeyPressed(ImGuiKey_Escape, false))
		{
			isCreating = false;
		}

		if (!isOverUI && ImGui::IsMouseClicked(0))
		{
			isCreating = true;
			createStart = ghostPosition;
			createCursor = cursor;
			pullStart = pointOnPlane(createStart);
		}
		if (isCreating && glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_RELEASE)
		{
			spawn(simulation);
			isCreating = false;
		}
	}

	void Editor::renderPreview(PS_AGONY_RENDER::SimulationRenderer& renderer)
	{
		if (tool != Tool::Create || !isGhostVisible)
		{
			return;
		}
		renderer.renderObjectPreview(sphereParams);
	}

	void Editor::drawCreatePanel(Simulation& simulation)
	{
		ImGui::DragFloat("Radius", &shapeRadius, 0.02f, 0.01f, 100.0f);

		ImGui::Checkbox("Static", &createStatic);
		ImGui::BeginDisabled(createStatic);
		ImGui::DragFloat("Mass", &createMass, 0.1f, 0.001f, 1e6f);
		ImGui::EndDisabled();
		ImGui::DragFloat3("Rotation", createRotation, 1.0f);
		ImGui::DragFloat3("Angular velocity", createAngularVelocity, 0.05f);
		materialCombo(simulation, "Material", materialIndex);
		ImGui::BeginDisabled(createStatic);
		ImGui::DragFloat("Launch scale", &launchScale, 0.05f, 0.0f, 50.0f);
		ImGui::EndDisabled();
		ImGui::TextDisabled("Click to place, hold and drag backwards to launch.");
	}
}
