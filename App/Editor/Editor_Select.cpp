#include "Editor_Internal.h"

namespace PS_AGONY_EDITOR
{
	// Holds the clicked body at the grab point and every other selected body at its center of mass.
	// A single body is held at the grab point so it can rotate. Does nothing for a static body or a busy holder.
	void Editor::beginDrag(Simulation& sim, Handle body, Vec2 grabWorld)
	{
		const bool anchorAtGrab = selected.size() == 1;
		if (!Bridge::beginHold(sim, body, grabWorld, anchorAtGrab, selected)) return;

		dragBody = body;
		dragMode = DragMode::Holder;
	}

	// Ends on mouse release or when the clicked body dies. The wheel rotates the held bodies.
	void Editor::updateDrag(Simulation& sim, Real deltaTime)
	{
		const ImGuiIO& io = ImGui::GetIO();

		if (!Bridge::isBodyValid(sim, dragBody) || !io.MouseDown[0])
		{
			endDrag(sim);
			return;
		}

		Bridge::moveHolder(sim, mouseWorld, deltaTime);
		if (io.MouseWheel != 0.0f) Bridge::rotateHolder(sim, io.MouseWheel * HOLDER_ROTATION_PER_NOTCH);
	}

	void Editor::endDrag(Simulation& sim)
	{
		if (dragMode == DragMode::Holder) Bridge::releaseHeld(sim);
		dragMode = DragMode::None;
		dragBody = Handle{};
	}

	// Selects every body overlapping the box. Boxes smaller than the dead zone are ignored.
	void Editor::finishBoxSelect(Simulation& sim, Vec2 end, bool isAdditive)
	{
		isBoxSelecting = false;

		const Real deadZone = worldPerPixel * MIN_DRAG_PIXELS;
		if (std::fabs(end.x - boxStart.x) < deadZone && std::fabs(end.y - boxStart.y) < deadZone) return;

		const AABB box{
			.minX = std::fmin(boxStart.x, end.x),
			.minY = std::fmin(boxStart.y, end.y),
			.maxX = std::fmax(boxStart.x, end.x),
			.maxY = std::fmax(boxStart.y, end.y)
		};
		Bridge::queryBodiesInBox(sim, box, queryScratch, bodyScratch);

		if (!isAdditive) selected.clear();
		selected.insert(selected.end(), bodyScratch.begin(), bodyScratch.end());
		std::sort(selected.begin(), selected.end(), Bridge::slotLess);
		selected.erase(std::unique(selected.begin(), selected.end(), Bridge::slotEqual), selected.end());
	}

	// Continues an active drag or box select, otherwise handles a click:
	// hit -> select and start dragging, miss -> clear the selection and start a box select.
	void Editor::updateSelect(Simulation& sim, bool isOverUI, Real deltaTime)
	{
		const ImGuiIO& io = ImGui::GetIO();

		if (dragMode != DragMode::None)
		{
			updateDrag(sim, deltaTime);
			return;
		}
		if (isBoxSelecting)
		{
			if (!io.MouseDown[0]) finishBoxSelect(sim, mouseWorld, io.KeyShift);
			return;
		}
		if (isOverUI || !ImGui::IsMouseClicked(0)) return;

		const std::optional<Bridge::PickResult> pick = Bridge::pickCollider(sim, mouseWorld, worldPerPixel * PICK_TOLERANCE_PIXELS, queryScratch);
		if (pick)
		{
			activeCollider = pick->collider;
			select(pick->body, io.KeyShift);
			if (!io.KeyShift) beginDrag(sim, pick->body, mouseWorld);
			return;
		}

		if (!io.KeyShift) selected.clear();
		isBoxSelecting = true;
		boxStart = mouseWorld;
	}
}
