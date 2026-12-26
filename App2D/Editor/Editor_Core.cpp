#include "Editor_Internal.h"

namespace PS_AGONY_EDITOR
{
	// Rounds to the grid when snapping is enabled.
	Vec2 Editor::snap(Vec2 point) const noexcept
	{
		if (!snapEnabled) return point;
		const Real cellSize = static_cast<Real>(gridSize);
		return glm::round(point / cellSize) * cellSize;
	}

	// Shows the text in the status line for a few seconds.
	void Editor::setStatus(const char* text)
	{
		status = text;
		statusTimer = 3.0f;
	}

	Vec2 Editor::screenToWorld(PS_AGONY2D::Camera2D& camera, float pixelX, float pixelY) const
	{
		const ImVec2 displaySize = ImGui::GetIO().DisplaySize;
		const Vec2 ndc(
			static_cast<double>(pixelX) / displaySize.x * 2.0 - 1.0,
			-(static_cast<double>(pixelY) / displaySize.y * 2.0 - 1.0));
		return camera.screenToWorldSpace(ndc);
	}

	ImVec2 Editor::toScreen(Vec2 world) const
	{
		const ImVec2 displaySize = ImGui::GetIO().DisplaySize;
		const auto clip = viewProjection * Mat4::col_type(world.x, world.y, 0, 1);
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
			if (isFound) selected.erase(position);
			else selected.insert(position, body);
			return;
		}
		if (!isFound)
		{
			selected.clear();
			selected.push_back(body);
		}
	}

	void Editor::deleteSelected(Simulation& sim)
	{
		endDrag(sim);
		for (const Handle body : selected)
		{
			Bridge::destroyBody(sim, body);
		}
		selected.clear();
		activeCollider.reset();
		hasFirstAnchor = false;
	}

	// Bodies and colliders can die outside the editor.
	void Editor::dropStaleHandles(Simulation& sim)
	{
		std::erase_if(selected, [&sim](Handle body)
			{
				return !Bridge::isBodyValid(sim, body);
			});
		if (hasFirstAnchor && !Bridge::isBodyValid(sim, firstBody)) hasFirstAnchor = false;
		if (activeCollider && !Bridge::isColliderValid(sim, *activeCollider)) activeCollider.reset();
		Bridge::removeInvalidHeldBodies(sim);
	}

	// Wheel zooms at the cursor, RMB or MMB pans.
	void Editor::updateCamera(PS_AGONY2D::Camera2D& camera)
	{
		const ImGuiIO& io = ImGui::GetIO();

		if (io.MouseWheel != 0.0f)
		{
			camera.setViewRangeH(camera.viewRange * std::pow(ZOOM_FACTOR_PER_NOTCH, io.MouseWheel), camera.aspectRatio);
			const Vec2 afterZoom = screenToWorld(camera, io.MousePos.x, io.MousePos.y);
			camera.position.x += mouseWorld.x - afterZoom.x;
			camera.position.y += mouseWorld.y - afterZoom.y;
		}
		if (io.MouseDown[1] || io.MouseDown[2])
		{
			const Vec2 previous = screenToWorld(camera, io.MousePos.x - io.MouseDelta.x, io.MousePos.y - io.MouseDelta.y);
			camera.position.x -= mouseWorld.x - previous.x;
			camera.position.y -= mouseWorld.y - previous.y;
		}
	}

	void Editor::handleHotkeys(Simulation& sim)
	{
		if (ImGui::IsKeyPressed(ImGuiKey_1, false)) tool = Tool::Select;
		if (ImGui::IsKeyPressed(ImGuiKey_2, false)) tool = Tool::Create;
		if (ImGui::IsKeyPressed(ImGuiKey_3, false)) tool = Tool::Constraint;
		if (ImGui::IsKeyPressed(ImGuiKey_4, false)) tool = Tool::Materials;
		if (ImGui::IsKeyPressed(ImGuiKey_G, false)) snapEnabled = !snapEnabled;
		if (ImGui::IsKeyPressed(ImGuiKey_Delete, false) && dragMode == DragMode::None) deleteSelected(sim);
		if (ImGui::IsKeyPressed(ImGuiKey_Escape, false) && tool == Tool::Select) selected.clear();
	}

	// Per-frame input pass: stale handles, mouse and camera cache, camera control, hotkeys, then the active tool.
	void Editor::update(Simulation& sim, PS_AGONY_RENDER::SimulationRenderer& renderer, Real deltaTime)
	{
		const ImGuiIO& io = ImGui::GetIO();
		PS_AGONY2D::Camera2D& camera = renderer.getCamera();

		statusTimer -= static_cast<float>(deltaTime);
		dropStaleHandles(sim);

		mouseWorld = screenToWorld(camera, io.MousePos.x, io.MousePos.y);
		const Vec2 pixelOrigin = screenToWorld(camera, 0.0f, 0.0f);
		const Vec2 pixelNext = screenToWorld(camera, 1.0f, 0.0f);
		worldPerPixel = std::fabs(pixelNext.x - pixelOrigin.x);

		const bool isBusy = dragMode != DragMode::None || isBoxSelecting || isCreating;
		const bool isOverUI = io.WantCaptureMouse && !isBusy;

		if (!isOverUI && dragMode == DragMode::None) updateCamera(camera);
		viewProjection = camera.getProjectionMatrix() * camera.getViewMatrix();

		if (!io.WantCaptureKeyboard) handleHotkeys(sim);

		if (tool != Tool::Create)
		{
			isCreating = false;
			isGhostVisible = false;
		}
		if (tool != Tool::Constraint) hasFirstAnchor = false;
		if (tool != Tool::Select && dragMode != DragMode::None) endDrag(sim);

		switch (tool)
		{
		case Tool::Select: updateSelect(sim, isOverUI, deltaTime); break;
		case Tool::Create: updateCreate(sim, isOverUI); break;
		case Tool::Constraint: updateConstraint(sim, isOverUI); break;
		case Tool::Materials: break;
		}
	}
}
