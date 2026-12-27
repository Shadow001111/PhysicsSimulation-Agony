#include "Editor_Internal.h"

namespace PS_AGONY_EDITOR
{
	// Holds the clicked body at the grab point and every other selected body at its center of mass.
	// A single body is held at the grab point so it can swing. Does nothing for a static body or a busy holder.
	void Editor::beginDrag(Simulation& simulation, Handle body, const Vec3& grabWorld)
	{
		const bool anchorAtGrab = selected.size() == 1;
		if (!Bridge::beginHold(simulation, body, grabWorld, anchorAtGrab, selected))
		{
			return;
		}

		dragBody = body;
		dragMode = DragMode::Holder;
		holdDistance = std::fmax(glm::dot(grabWorld - viewCamera.position, viewCamera.getForward()), MIN_HOLD_DISTANCE);
	}

	// Keeps the grab point at the screen center. The wheel changes its distance.
	// Ends on mouse release or when the clicked body dies.
	void Editor::updateDrag(GLFWwindow* window, Simulation& simulation, const Camera3D& camera, Real deltaTime)
	{
		if (!Bridge::isBodyValid(simulation, dragBody) || glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_RELEASE)
		{
			endDrag(simulation);
			return;
		}

		const float wheel = ImGui::GetIO().MouseWheel;
		if (wheel != 0.0f)
		{
			const Real factor = std::pow(DISTANCE_FACTOR_PER_NOTCH, static_cast<Real>(wheel));
			holdDistance = std::fmax(holdDistance * factor, MIN_HOLD_DISTANCE);
		}

		Bridge::moveHolder(simulation, camera.position + camera.getForward() * holdDistance, deltaTime);
	}

	void Editor::endDrag(Simulation& simulation)
	{
		if (dragMode == DragMode::Holder)
		{
			Bridge::releaseHeld(simulation);
		}
		dragMode = DragMode::None;
		dragBody = Handle{};
	}

	// Selects every body overlapping the screen rectangle. Rectangles smaller than the dead zone are ignored.
	void Editor::finishBoxSelect(Simulation& simulation, bool isAdditive)
	{
		isBoxSelecting = false;

		if (std::fabs(cursor.x - boxStart.x) < MIN_DRAG_PIXELS || std::fabs(cursor.y - boxStart.y) < MIN_DRAG_PIXELS)
		{
			return;
		}

		const Vec2 first = screenToNdc(boxStart);
		const Vec2 second = screenToNdc(cursor);
		const auto planes = viewCamera.getFrustumPlanes(glm::min(first, second), glm::max(first, second), MAX_GROUND_DISTANCE);
		Bridge::queryBodiesInFrustum(simulation, planes, queryScratch, bodyScratch);

		if (!isAdditive)
		{
			selected.clear();
		}
		selected.insert(selected.end(), bodyScratch.begin(), bodyScratch.end());
		std::sort(selected.begin(), selected.end(), Bridge::slotLess);
		selected.erase(std::unique(selected.begin(), selected.end(), Bridge::slotEqual), selected.end());
	}

	// Continues an active drag or box select, otherwise handles a click:
	// hit -> select (and grab in free look), miss -> clear the selection (and box select with a cursor).
	void Editor::updateSelect(GLFWwindow* window, Simulation& simulation, Camera3D& camera, bool isOverUI, Real deltaTime)
	{
		const ImGuiIO& io = ImGui::GetIO();

		if (dragMode != DragMode::None)
		{
			updateDrag(window, simulation, camera, deltaTime);
			return;
		}
		if (isBoxSelecting)
		{
			if (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_RELEASE)
			{
				finishBoxSelect(simulation, io.KeyShift);
			}
			return;
		}
		if (isOverUI || !ImGui::IsMouseClicked(0))
		{
			return;
		}

		const std::optional<Bridge::PickResult> pick = Bridge::pickCollider(simulation, mouseRay);
		if (pick)
		{
			activeCollider = pick->collider;
			select(pick->body, io.KeyShift);
			if (isFreeLook && !io.KeyShift)
			{
				beginDrag(simulation, pick->body, pick->point);
			}
			return;
		}

		if (!io.KeyShift)
		{
			selected.clear();
		}
		if (!isFreeLook)
		{
			isBoxSelecting = true;
			boxStart = cursor;
		}
	}
}
