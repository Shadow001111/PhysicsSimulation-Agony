#include "Editor_Internal.h"

namespace PS_AGONY_EDITOR
{
	// Collider outlines and the center of mass of every selected body.
	void Editor::drawSelectionOverlay(Simulation& simulation, ImDrawList* drawList)
	{
		const Real pixelsAtUnitDistance = static_cast<Real>(ImGui::GetIO().DisplaySize.y) * Real(0.5) / viewCamera.getHalfExtentsAtUnitDistance().y;
		const Vec3 forward = viewCamera.getForward();

		for (const Handle body : selected)
		{
			Bridge::getBodyColliderBounds(simulation, body, boundsScratch);
			for (const Bridge::SphereBounds& bounds : boundsScratch)
			{
				if (const auto center = toScreen(bounds.center))
				{
					const Real depth = glm::dot(bounds.center - viewCamera.position, forward);
					drawList->AddCircle(*center, static_cast<float>(bounds.radius / depth * pixelsAtUnitDistance), SELECT_COLOR, 0, 1.5f);
				}
			}

			const std::optional<Bridge::BodyFrame> frame = Bridge::getBodyFrame(simulation, body);
			if (!frame)
			{
				continue;
			}
			if (const auto center = toScreen(frame->center))
			{
				drawList->AddLine(ImVec2(center->x - 5, center->y), ImVec2(center->x + 5, center->y), SELECT_COLOR, 1.5f);
				drawList->AddLine(ImVec2(center->x, center->y - 5), ImVec2(center->x, center->y + 5), SELECT_COLOR, 1.5f);
			}
		}
	}

	// Anchors and links of the constraints attached to selected bodies.
	void Editor::drawConstraintOverlay(Simulation& simulation, ImDrawList* drawList)
	{
		for (const Handle body : selected)
		{
			Bridge::getBodyConstraints(simulation, body, constraintScratch);
			for (const Bridge::ConstraintRef constraint : constraintScratch)
			{
				const std::optional<Bridge::ConstraintState> state = Bridge::getConstraintState(simulation, constraint);
				if (!state)
				{
					continue;
				}
				const std::optional<Bridge::BodyFrame> frameA = Bridge::getBodyFrame(simulation, state->bodyA);
				const std::optional<Bridge::BodyFrame> frameB = Bridge::getBodyFrame(simulation, state->bodyB);
				if (!frameA || !frameB)
				{
					continue;
				}

				const auto anchorA = toScreen(Bridge::localToWorld(*frameA, state->localAnchorA));
				const auto anchorB = toScreen(Bridge::localToWorld(*frameB, state->localAnchorB));
				if (anchorA && anchorB)
				{
					drawList->AddLine(*anchorA, *anchorB, CONSTRAINT_COLOR, 1.5f);
					drawList->AddCircleFilled(*anchorA, 3.5f, CONSTRAINT_COLOR);
					drawList->AddCircleFilled(*anchorB, 3.5f, CONSTRAINT_COLOR);
				}
			}
		}
	}

	void Editor::drawBoxSelectOverlay(ImDrawList* drawList)
	{
		if (!isBoxSelecting)
		{
			return;
		}
		const ImVec2 start(static_cast<float>(boxStart.x), static_cast<float>(boxStart.y));
		const ImVec2 end(static_cast<float>(cursor.x), static_cast<float>(cursor.y));
		drawList->AddRectFilled(start, end, SELECT_FILL_COLOR);
		drawList->AddRect(start, end, SELECT_COLOR);
	}

	// Launch vector.
	void Editor::drawCreateOverlay(ImDrawList* drawList)
	{
		if (!isCreating || createStatic || launchScale <= 0.0f)
		{
			return;
		}
		const auto start = toScreen(createStart);
		const auto tip = toScreen(createStart + ghostVelocity / static_cast<Real>(launchScale));
		if (start && tip)
		{
			drawList->AddLine(*start, *tip, GHOST_COLOR, 2.0f);
			drawList->AddCircleFilled(*tip, 4.0f, GHOST_COLOR);
		}
	}

	// First anchor of a constraint and a line to the cursor.
	void Editor::drawPendingAnchorOverlay(Simulation& simulation, ImDrawList* drawList)
	{
		if (!hasFirstAnchor)
		{
			return;
		}
		const std::optional<Bridge::BodyFrame> frame = Bridge::getBodyFrame(simulation, firstBody);
		if (!frame)
		{
			return;
		}
		if (const auto anchor = toScreen(Bridge::localToWorld(*frame, firstLocalAnchor)))
		{
			drawList->AddCircleFilled(*anchor, 4.0f, SELECT_COLOR);
			drawList->AddLine(*anchor, ImVec2(static_cast<float>(cursor.x), static_cast<float>(cursor.y)), HINT_COLOR, 1.5f);
		}
	}

	// Crosshair while carrying.
	void Editor::drawCarryOverlay(ImDrawList* drawList)
	{
		if (dragMode == DragMode::None || dragStyle != DragStyle::Carry)
		{
			return;
		}
		const ImVec2 displaySize = ImGui::GetIO().DisplaySize;
		drawList->AddCircle(ImVec2(displaySize.x * 0.5f, displaySize.y * 0.5f), 4.0f, HINT_COLOR, 12, 1.5f);
	}

	void Editor::drawOverlay(Simulation& simulation)
	{
		ImDrawList* drawList = ImGui::GetBackgroundDrawList();
		drawSelectionOverlay(simulation, drawList);
		drawConstraintOverlay(simulation, drawList);
		drawBoxSelectOverlay(drawList);
		drawCarryOverlay(drawList);
		if (tool == Tool::Create)
		{
			drawCreateOverlay(drawList);
		}
		if (tool == Tool::Constraint)
		{
			drawPendingAnchorOverlay(simulation, drawList);
		}
	}
}
