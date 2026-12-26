#include "Editor_Internal.h"

namespace PS_AGONY_EDITOR
{
	// Collider AABBs and the center of mass of every selected body.
	void Editor::drawSelectionOverlay(Simulation& sim, ImDrawList* drawList)
	{
		for (const Handle body : selected)
		{
			Bridge::getBodyColliderBounds(sim, body, boundsScratch);
			for (const AABB& bounds : boundsScratch)
			{
				drawList->AddRect(
					toScreen(Vec2(bounds.minX, bounds.maxY)),
					toScreen(Vec2(bounds.maxX, bounds.minY)),
					SELECT_COLOR, 0.0f, 0, 1.5f);
			}

			const std::optional<Bridge::BodyFrame> frame = Bridge::getBodyFrame(sim, body);
			if (!frame) continue;

			const ImVec2 center = toScreen(frame->center);
			drawList->AddLine(ImVec2(center.x - 5, center.y), ImVec2(center.x + 5, center.y), SELECT_COLOR, 1.5f);
			drawList->AddLine(ImVec2(center.x, center.y - 5), ImVec2(center.x, center.y + 5), SELECT_COLOR, 1.5f);
		}
	}

	// Anchors and links of the constraints attached to selected bodies.
	void Editor::drawConstraintOverlay(Simulation& sim, ImDrawList* drawList)
	{
		for (const Handle body : selected)
		{
			const std::optional<Bridge::BodyFrame> bodyFrame = Bridge::getBodyFrame(sim, body);
			if (!bodyFrame) continue;

			Bridge::getBodyConstraints(sim, body, constraintScratch);
			for (const Bridge::ConstraintRef constraint : constraintScratch)
			{
				const std::optional<Bridge::ConstraintLink> link = Bridge::getConstraintLink(sim, constraint);
				if (!link)
				{
					drawList->AddCircle(toScreen(bodyFrame->center), 9.0f, CONSTRAINT_COLOR, 16, 1.5f);
					continue;
				}

				const std::optional<Bridge::BodyFrame> frameA = Bridge::getBodyFrame(sim, link->bodyA);
				const std::optional<Bridge::BodyFrame> frameB = Bridge::getBodyFrame(sim, link->bodyB);
				if (!frameA || !frameB) continue;

				const ImVec2 anchorA = toScreen(Bridge::localToWorld(*frameA, link->localAnchorA));
				const ImVec2 anchorB = toScreen(Bridge::localToWorld(*frameB, link->localAnchorB));
				drawList->AddLine(anchorA, anchorB, CONSTRAINT_COLOR, 1.5f);
				drawList->AddCircleFilled(anchorA, 3.5f, CONSTRAINT_COLOR);
				drawList->AddCircleFilled(anchorB, 3.5f, CONSTRAINT_COLOR);
			}
		}
	}

	void Editor::drawBoxSelectOverlay(ImDrawList* drawList)
	{
		if (!isBoxSelecting) return;

		drawList->AddRectFilled(toScreen(boxStart), toScreen(mouseWorld), SELECT_FILL_COLOR);
		drawList->AddRect(toScreen(boxStart), toScreen(mouseWorld), SELECT_COLOR);
	}

	// Launch vector, capsule ghost and free polygon outline.
	void Editor::drawCreateOverlay(ImDrawList* drawList)
	{
		if (isCreating && !createStatic)
		{
			const Vec2 launchTip = createStart * Real(2) - mouseWorld;
			drawList->AddLine(toScreen(createStart), toScreen(launchTip), GHOST_COLOR, 2.0f);
			drawList->AddCircleFilled(toScreen(launchTip), 4.0f, GHOST_COLOR);
		}

		if (isGhostVisible && createShape == CreateShape::Capsule)
		{
			const Real rotationCos = std::cos(createRotation);
			const Real rotationSin = std::sin(createRotation);
			const Real halfLength = capsuleLength * Real(0.5);
			const Real radius = capsuleRadius;

			const Vec2 axisHalf(rotationCos * halfLength, rotationSin * halfLength);
			const Vec2 sideOffset(-rotationSin * radius, rotationCos * radius);
			const Vec2 capStart = ghostPosition - axisHalf;
			const Vec2 capEnd = ghostPosition + axisHalf;
			const float radiusPixels = static_cast<float>(radius / worldPerPixel);

			drawList->AddCircle(toScreen(capStart), radiusPixels, GHOST_COLOR, 24, 2.0f);
			drawList->AddCircle(toScreen(capEnd), radiusPixels, GHOST_COLOR, 24, 2.0f);
			drawList->AddLine(toScreen(capStart + sideOffset), toScreen(capEnd + sideOffset), GHOST_COLOR, 2.0f);
			drawList->AddLine(toScreen(capStart - sideOffset), toScreen(capEnd - sideOffset), GHOST_COLOR, 2.0f);
		}

		if (createShape != CreateShape::FreePolygon) return;

		for (size_t i = 0; i < freePoints.size(); i++)
		{
			const ImVec2 point = toScreen(freePoints[i]);
			drawList->AddCircleFilled(point, 4.0f, GHOST_COLOR);
			if (i > 0) drawList->AddLine(toScreen(freePoints[i - 1]), point, GHOST_COLOR, 2.0f);
		}
		if (!freePoints.empty() && !ImGui::GetIO().WantCaptureMouse)
		{
			drawList->AddLine(toScreen(freePoints.back()), toScreen(snap(mouseWorld)), HINT_COLOR, 1.0f);
		}
		if (freePoints.size() >= 3)
		{
			drawList->AddLine(toScreen(freePoints.back()), toScreen(freePoints.front()), GHOST_CLOSING_COLOR, 1.0f);
		}
	}

	// First anchor of a two-body constraint and a line to the cursor.
	void Editor::drawPendingAnchorOverlay(Simulation& sim, ImDrawList* drawList)
	{
		if (!hasFirstAnchor) return;

		const std::optional<Bridge::BodyFrame> frame = Bridge::getBodyFrame(sim, firstBody);
		if (!frame) return;

		const ImVec2 anchor = toScreen(Bridge::localToWorld(*frame, firstLocalAnchor));
		drawList->AddCircleFilled(anchor, 4.0f, SELECT_COLOR);
		drawList->AddLine(anchor, toScreen(mouseWorld), HINT_COLOR, 1.5f);
	}

	void Editor::drawOverlay(Simulation& sim)
	{
		ImDrawList* drawList = ImGui::GetBackgroundDrawList();

		drawSelectionOverlay(sim, drawList);
		drawConstraintOverlay(sim, drawList);
		drawBoxSelectOverlay(drawList);
		if (tool == Tool::Create) drawCreateOverlay(drawList);
		if (tool == Tool::Constraint) drawPendingAnchorOverlay(sim, drawList);
	}
}
