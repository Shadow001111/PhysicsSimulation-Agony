#include "Editor_Internal.h"

namespace PS_AGONY_EDITOR
{
	// Collider outlines and the center of mass of every selected body.
	void Editor::drawSelectionOverlay(Simulation& simulation, ImDrawList* drawList)
	{
		return;
		const Real pixelsAtUnitDistance = static_cast<Real>(ImGui::GetIO().DisplaySize.y) * Real(0.5) / viewCamera.getHalfExtentsAtUnitDistance().y;
		const Vec3 forward = viewCamera.getForward();

		for (const Handle body : selected)
		{
			Bridge::getBodyColliderBounds(simulation, body, boundsScratch);
			for (const Bridge::ColliderBounds& bounds : boundsScratch)
			{
				if (bounds.shapeType == ColliderShapeType::Box)
				{
					// 12 edges: corners differing in one bit.
					const auto corner = [&bounds](int bits)
						{
							const Vec3 signs((bits & 1) ? 1 : -1, (bits & 2) ? 1 : -1, (bits & 4) ? 1 : -1);
							return bounds.center + bounds.rotation * (bounds.halfExtents * signs);
						};
					for (int bits = 0; bits < 8; bits++)
					{
						for (int bit = 1; bit < 8; bit <<= 1)
						{
							if (bits & bit) continue;
							const auto start = toScreen(corner(bits));
							const auto end = toScreen(corner(bits | bit));
							if (start && end)
							{
								drawList->AddLine(*start, *end, SELECT_COLOR, 1.5f);
							}
						}
					}
					continue;
				}

				if (bounds.shapeType == ColliderShapeType::Polyhedron)
				{
					const HullView& hull = bounds.polyhedron->view();
					for (const HullEdge edge : hull.edges)
					{
						const auto start = toScreen(bounds.center + bounds.rotation * hull.vertices[edge.vertexA]);
						const auto end = toScreen(bounds.center + bounds.rotation * hull.vertices[edge.vertexB]);
						if (start && end)
						{
							drawList->AddLine(*start, *end, SELECT_COLOR, 1.5f);
						}
					}
					continue;
				}

				if (bounds.shapeType == ColliderShapeType::Capsule)
				{
					// Circles at both core ends, joined by their sides.
					const Vec3 halfAxis = bounds.rotation * Vec3(0, bounds.halfLength, 0);
					const Vec3 ends[2] = { bounds.center - halfAxis, bounds.center + halfAxis };

					ImVec2 screenEnds[2];
					float screenRadii[2]{};
					bool isVisible = true;
					for (int i = 0; i < 2; i++)
					{
						const auto screenEnd = toScreen(ends[i]);
						if (!screenEnd)
						{
							isVisible = false;
							continue;
						}
						const Real depth = glm::dot(ends[i] - viewCamera.position, forward);
						screenEnds[i] = *screenEnd;
						screenRadii[i] = static_cast<float>(bounds.radius / depth * pixelsAtUnitDistance);
						drawList->AddCircle(screenEnds[i], screenRadii[i], SELECT_COLOR, 0, 1.5f);
					}

					const float deltaX = screenEnds[1].x - screenEnds[0].x;
					const float deltaY = screenEnds[1].y - screenEnds[0].y;
					const float length = std::sqrt(deltaX * deltaX + deltaY * deltaY);
					if (!isVisible || length <= 0.0f) continue;

					for (const float side : { -1.0f, 1.0f })
					{
						const float normalX = -deltaY / length * side;
						const float normalY = deltaX / length * side;
						drawList->AddLine(
							ImVec2(screenEnds[0].x + normalX * screenRadii[0], screenEnds[0].y + normalY * screenRadii[0]),
							ImVec2(screenEnds[1].x + normalX * screenRadii[1], screenEnds[1].y + normalY * screenRadii[1]),
							SELECT_COLOR, 1.5f
						);
					}
					continue;
				}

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

				if (Bridge::getConstraintTraits(constraint.type) & Bridge::TRAIT_AXIS)
				{
					// Motors have no anchors: the axis is shown at the driven body.
					const Vec3 origin = constraint.type == ConstraintType::Motor ?
						frameB->center : Bridge::localToWorld(*frameA, state->localAnchorA);
					const Vec3 halfAxis = frameA->rotation * state->localAxisA;
					const auto axisStart = toScreen(origin - halfAxis);
					const auto axisEnd = toScreen(origin + halfAxis);
					if (axisStart && axisEnd)
					{
						drawList->AddLine(*axisStart, *axisEnd, HINT_COLOR, 1.5f);
					}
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

	// Aim point of free look.
	void Editor::drawCrosshair(ImDrawList* drawList)
	{
		if (!isFreeLook)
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
		drawCrosshair(drawList);
		if (tool == Tool::Constraint)
		{
			drawPendingAnchorOverlay(simulation, drawList);
		}
	}
}
