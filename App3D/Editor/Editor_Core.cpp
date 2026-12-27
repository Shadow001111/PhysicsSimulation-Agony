#include "Editor_Internal.h"

namespace PS_AGONY_EDITOR
{
	// Rounds to the grid when snapping is enabled.
	Vec3 Editor::snap(const Vec3& point) const noexcept
	{
		if (!snapEnabled)
		{
			return point;
		}
		const Real cellSize = static_cast<Real>(gridSize);
		return glm::round(point / cellSize) * cellSize;
	}

	// Shows the text in the status line for a few seconds.
	void Editor::setStatus(const char* text)
	{
		status = text;
		statusTimer = 3.0f;
	}

	Vec2 Editor::screenToNdc(Vec2 pixel) const
	{
		const ImVec2 displaySize = ImGui::GetIO().DisplaySize;
		return Vec2(
			pixel.x / static_cast<Real>(displaySize.x) * Real(2) - Real(1),
			Real(1) - pixel.y / static_cast<Real>(displaySize.y) * Real(2));
	}

	Ray Editor::screenToRay(Vec2 pixel) const
	{
		Ray ray;
		ray.origin = viewCamera.position;
		ray.direction = glm::normalize(viewCamera.screenToWorldDirection(screenToNdc(pixel)));
		return ray;
	}

	// Empty when the point is behind the camera.
	std::optional<ImVec2> Editor::toScreen(const Vec3& world) const
	{
		const auto clip = viewProjection * Mat4::col_type(world.x, world.y, world.z, 1);
		if (clip.w <= 0)
		{
			return std::nullopt;
		}

		const ImVec2 displaySize = ImGui::GetIO().DisplaySize;
		const float ndcX = static_cast<float>(clip.x / clip.w);
		const float ndcY = static_cast<float>(clip.y / clip.w);
		return ImVec2((ndcX * 0.5f + 0.5f) * displaySize.x, (0.5f - ndcY * 0.5f) * displaySize.y);
	}

	// First position in `selected` whose slot is not less than the body's slot.
	std::vector<Handle>::const_iterator Editor::selectionPosition(Handle body) const
	{
		return std::lower_bound(selected.begin(), selected.end(), body, Bridge::slotLess);
	}

	// Additive: toggles the body. Otherwise replaces the selection, unless the body is already selected,
	// so a multi-selection stays intact for dragging.
	void Editor::select(Handle body, bool isAdditive)
	{
		const auto position = selectionPosition(body);
		const bool isFound = position != selected.end() && Bridge::slotEqual(*position, body);

		if (isAdditive)
		{
			if (isFound)
			{
				selected.erase(position);
			}
			else
			{
				selected.insert(position, body);
			}
			return;
		}
		if (!isFound)
		{
			selected.clear();
			selected.push_back(body);
		}
	}

	void Editor::deleteSelected(Simulation& simulation)
	{
		for (const Handle body : selected)
		{
			Bridge::destroyBody(simulation, body);
		}
		selected.clear();
		activeCollider.reset();
		hasFirstAnchor = false;
	}

	// Bodies and colliders can die outside the editor.
	void Editor::dropStaleHandles(Simulation& simulation)
	{
		std::erase_if(selected, [&simulation](Handle body)
			{
				return !Bridge::isBodyValid(simulation, body);
			});
		if (hasFirstAnchor && !Bridge::isBodyValid(simulation, firstBody))
		{
			hasFirstAnchor = false;
		}
		if (activeCollider && !Bridge::isColliderValid(simulation, *activeCollider))
		{
			activeCollider.reset();
		}
		Bridge::removeInvalidHeldBodies(simulation);
	}

	// A captured cursor is hidden and unbounded, ImGui ignores its position.
	void Editor::setCursorCaptured(GLFWwindow* window, bool isCaptured)
	{
		if (isCursorCaptured != isCaptured)
		{
			isCursorCaptured = isCaptured;
			glfwSetInputMode(window, GLFW_CURSOR, isCaptured ? GLFW_CURSOR_DISABLED : GLFW_CURSOR_NORMAL);
		}

		double cursorX = 0;
		double cursorY = 0;
		glfwGetCursorPos(window, &cursorX, &cursorY);
		previousCursor = Vec2(cursorX, cursorY);
		cursor = previousCursor;
	}

	// Free look: hidden cursor, mouse look, grabbing. Otherwise: visible cursor, camera on RMB and MMB.
	void Editor::setFreeLook(GLFWwindow* window, Simulation& simulation, bool isEnabled)
	{
		endDrag(simulation);
		isFreeLook = isEnabled;
		isLooking = false;
		isPanning = false;
		isBoxSelecting = false;
		setCursorCaptured(window, isEnabled);

		ImGuiIO& io = ImGui::GetIO();
		if (isEnabled)
		{
			io.ConfigFlags |= ImGuiConfigFlags_NoMouse;
			ImGui::SetWindowFocus(nullptr);
		}
		else
		{
			io.ConfigFlags &= ~ImGuiConfigFlags_NoMouse;
		}
	}

	// Rotates the camera by the mouse movement and moves the aim to the screen center.
	void Editor::updateFreeLook(Camera3D& camera)
	{
		const Vec2 delta = cursor - previousCursor;
		previousCursor = cursor;
		camera.rotate(-delta.x * LOOK_SENSITIVITY, -delta.y * LOOK_SENSITIVITY);

		const ImVec2 displaySize = ImGui::GetIO().DisplaySize;
		cursor = Vec2(displaySize.x * 0.5f, displaySize.y * 0.5f);
	}

	// RMB looks, MMB pans, wheel dollies towards the cursor. Only clicks outside the UI start a camera action.
	void Editor::updateCamera(GLFWwindow* window, Camera3D& camera)
	{
		const ImGuiIO& io = ImGui::GetIO();
		const bool canStart = !io.WantCaptureMouse && !isBoxSelecting;

		if (!isLooking && !isPanning)
		{
			if (canStart && ImGui::IsMouseClicked(1))
			{
				isLooking = true;
				setCursorCaptured(window, true);
			}
			else if (canStart && ImGui::IsMouseClicked(2))
			{
				isPanning = true;
				previousCursor = cursor;
			}
			else if (!io.WantCaptureMouse && io.MouseWheel != 0.0f)
			{
				camera.position += screenToRay(cursor).direction * (static_cast<Real>(io.MouseWheel) * DOLLY_PER_NOTCH);
			}
			return;
		}

		const Vec2 delta = cursor - previousCursor;
		previousCursor = cursor;

		if (isLooking)
		{
			camera.rotate(-delta.x * LOOK_SENSITIVITY, -delta.y * LOOK_SENSITIVITY);
			if (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_RELEASE)
			{
				isLooking = false;
				setCursorCaptured(window, false);
			}
		}
		else
		{
			const Real worldPerPixel = Real(2) * camera.getHalfExtentsAtUnitDistance().y * PAN_DISTANCE / static_cast<Real>(io.DisplaySize.y);
			camera.position += (camera.getUp() * delta.y - camera.getRight() * delta.x) * worldPerPixel;
			if (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_RELEASE)
			{
				isPanning = false;
			}
		}
	}

	void Editor::handleHotkeys(Simulation& simulation)
	{
		if (ImGui::IsKeyPressed(ImGuiKey_1, false))
		{
			tool = Tool::Select;
		}
		if (ImGui::IsKeyPressed(ImGuiKey_2, false))
		{
			tool = Tool::Create;
		}
		if (ImGui::IsKeyPressed(ImGuiKey_3, false))
		{
			tool = Tool::Constraint;
		}
		if (ImGui::IsKeyPressed(ImGuiKey_4, false))
		{
			tool = Tool::Materials;
		}
		if (ImGui::IsKeyPressed(ImGuiKey_G, false))
		{
			snapEnabled = !snapEnabled;
		}
		if (ImGui::IsKeyPressed(ImGuiKey_Delete, false) && dragMode == DragMode::None)
		{
			deleteSelected(simulation);
		}
		if (ImGui::IsKeyPressed(ImGuiKey_Escape, false) && tool == Tool::Select)
		{
			selected.clear();
		}
	}

	// Per-frame input pass: stale handles, hotkeys, mouse and camera cache, camera control, then the active tool.
	void Editor::update(GLFWwindow* window, Simulation& simulation, PS_AGONY_RENDER::SimulationRenderer& renderer, Real deltaTime)
	{
		const ImGuiIO& io = ImGui::GetIO();
		Camera3D& camera = renderer.getCamera();

		statusTimer -= static_cast<float>(deltaTime);
		dropStaleHandles(simulation);

		double cursorX = 0;
		double cursorY = 0;
		glfwGetCursorPos(window, &cursorX, &cursorY);
		cursor = Vec2(cursorX, cursorY);
		viewCamera = camera;

		if (!io.WantCaptureKeyboard)
		{
			if (ImGui::IsKeyPressed(ImGuiKey_Tab, false) && !io.KeyAlt)
			{
				setFreeLook(window, simulation, !isFreeLook);
			}
			handleHotkeys(simulation);
		}

		if (isFreeLook)
		{
			updateFreeLook(camera);
		}
		else
		{
			updateCamera(window, camera);
		}
		viewCamera = camera;
		mouseRay = screenToRay(cursor);

		const bool isBusy = dragMode != DragMode::None || isBoxSelecting;
		const bool isOverUI = (!isFreeLook && io.WantCaptureMouse && !isBusy) || isLooking || isPanning;

		if (tool != Tool::Create)
		{
			isGhostVisible = false;
		}
		if (tool != Tool::Constraint)
		{
			hasFirstAnchor = false;
		}
		if (tool != Tool::Select && dragMode != DragMode::None)
		{
			endDrag(simulation);
		}

		switch (tool)
		{
		case Tool::Select: updateSelect(window, simulation, camera, isOverUI, deltaTime); break;
		case Tool::Create: updateCreate(simulation, isOverUI); break;
		case Tool::Constraint: updateConstraint(simulation, isOverUI); break;
		case Tool::Materials: break;
		}

		viewCamera = camera;
		viewProjection = camera.getProjectionMatrix() * camera.getViewMatrix();
	}
}
