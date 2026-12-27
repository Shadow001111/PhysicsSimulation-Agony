#include "Editor_Internal.h"

namespace PS_AGONY_EDITOR
{
	// Holds the clicked body at the grab point and every other selected body at its center of mass.
	// A single body is held at the grab point so it can rotate. Does nothing for a static body or a busy holder.
	void Editor::beginDrag(GLFWwindow* window, Simulation& simulation, Handle body, const Vec3& grabWorld)
	{
		const bool anchorAtGrab = selected.size() == 1;
		if (!Bridge::beginHold(simulation, body, grabWorld, anchorAtGrab, selected))
		{
			return;
		}

		dragBody = body;
		dragMode = DragMode::Holder;
		holdLocal = viewCamera.worldToLocalDirection(grabWorld - viewCamera.position);
		holdOffset = Vec2(holdLocal) - screenToNdc(cursor) * viewCamera.getHalfExtentsAtUnitDistance() * holdLocal.z;

		if (dragStyle == DragStyle::Carry)
		{
			setCursorCaptured(window, true);
		}
	}

	// The grab target stays in place when the style changes during a drag.
	void Editor::applyDragStyle(GLFWwindow* window)
	{
		dragStyle = requestedDragStyle;
		if (dragMode == DragMode::None)
		{
			return;
		}

		if (dragStyle == DragStyle::Carry)
		{
			setCursorCaptured(window, true);
			return;
		}

		setCursorCaptured(window, false);
		holdLocal.z = std::fmax(holdLocal.z, MIN_HOLD_DISTANCE);

		// Move the cursor onto the target, the offset covers targets outside the screen.
		const Vec2 halfExtents = viewCamera.getHalfExtentsAtUnitDistance() * holdLocal.z;
		const Vec2 ndc = glm::clamp(Vec2(holdLocal) / halfExtents, Vec2(Real(-0.9)), Vec2(Real(0.9)));
		const ImVec2 displaySize = ImGui::GetIO().DisplaySize;

		cursor = Vec2((ndc.x + Real(1)) * Real(0.5) * displaySize.x, (Real(1) - ndc.y) * Real(0.5) * displaySize.y);
		glfwSetCursorPos(window, cursor.x, cursor.y);
		previousCursor = cursor;
		holdOffset = Vec2(holdLocal) - ndc * halfExtents;
	}

	// Ends on mouse release or when the clicked body dies. The wheel moves and rotates the held bodies.
	void Editor::updateDrag(GLFWwindow* window, Simulation& simulation, Camera3D& camera, Real deltaTime)
	{
		const ImGuiIO& io = ImGui::GetIO();

		if (!Bridge::isBodyValid(simulation, dragBody) || glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_RELEASE)
		{
			endDrag(window, simulation);
			return;
		}

		if (dragStyle == DragStyle::Carry)
		{
			const Vec2 delta = cursor - previousCursor;
			previousCursor = cursor;
			camera.rotate(-delta.x * LOOK_SENSITIVITY, -delta.y * LOOK_SENSITIVITY);
		}

		const bool isWheelFree = isCursorCaptured || !ImGui::IsWindowHovered(ImGuiHoveredFlags_AnyWindow | ImGuiHoveredFlags_AllowWhenBlockedByActiveItem);
		if (io.MouseWheel != 0.0f && isWheelFree)
		{
			const Real notches = static_cast<Real>(io.MouseWheel);
			if (io.KeyShift)
			{
				Bridge::rotateHolder(simulation, glm::angleAxis(notches * HOLDER_ROTATION_PER_NOTCH, camera.getUp()));
			}
			else if (io.KeyCtrl)
			{
				Bridge::rotateHolder(simulation, glm::angleAxis(notches * HOLDER_ROTATION_PER_NOTCH, camera.getRight()));
			}
			else
			{
				const Real factor = std::pow(DISTANCE_FACTOR_PER_NOTCH, notches);
				holdOffset *= factor;
				if (dragStyle == DragStyle::Carry)
				{
					holdLocal *= factor;
				}
				else
				{
					holdLocal.z *= factor;
				}
			}
		}

		if (dragStyle == DragStyle::ViewPlane)
		{
			const Vec2 planePoint = screenToNdc(cursor) * camera.getHalfExtentsAtUnitDistance() * holdLocal.z + holdOffset;
			holdLocal.x = planePoint.x;
			holdLocal.y = planePoint.y;
		}

		Bridge::moveHolder(simulation, camera.position + camera.localToWorldDirection(holdLocal), deltaTime);
	}

	void Editor::endDrag(GLFWwindow* window, Simulation& simulation)
	{
		if (dragMode == DragMode::Holder)
		{
			Bridge::releaseHeld(simulation);
			setCursorCaptured(window, false);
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
	// hit -> select and start dragging, miss -> clear the selection and start a box select.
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
			if (!io.KeyShift)
			{
				beginDrag(window, simulation, pick->body, pick->point);
			}
			return;
		}

		if (!io.KeyShift)
		{
			selected.clear();
		}
		isBoxSelecting = true;
		boxStart = cursor;
	}
}
