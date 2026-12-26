#include "Editor_Internal.h"

namespace PS_AGONY_EDITOR
{
	// Fills the shape params from the create settings and the ghost transform.
	// Regular polygon vertices are regenerated, free polygon vertices are taken from polygonScratch as is.
	void Editor::rebuildGhost()
	{
		CreateParams::Body base;
		base.position = ghostPosition;
		base.velocity = ghostVelocity;
		base.rotation = static_cast<Real>(createRotation);
		base.angularVelocity = static_cast<Real>(createAngularVelocity);
		base.mass = createStatic ? Real(0) : static_cast<Real>(createMass);
		base.materialIndex = static_cast<MaterialIndex>(std::max(materialIndex, 0));

		circleParams.base = base;
		circleParams.radius = shapeRadius;

		boxParams.base = base;
		boxParams.size = Vec2(boxSize[0], boxSize[1]);

		capsuleParams.base = base;
		capsuleParams.length = capsuleLength;
		capsuleParams.radius = capsuleRadius;

		polygonParams.base = base;
		if (createShape == CreateShape::RegularPolygon)
		{
			const size_t vertexCount = static_cast<size_t>(std::max(polygonSides, 3));
			const double angleStep = 2.0 * std::numbers::pi / static_cast<double>(vertexCount);
			polygonScratch.resize(vertexCount);
			for (size_t i = 0; i < vertexCount; i++)
			{
				const double angle = angleStep * static_cast<double>(i);
				polygonScratch[i] = Vec2(std::cos(angle) * shapeRadius, std::sin(angle) * shapeRadius);
			}
		}
		polygonParams.localVertices = std::span<Vec2>(polygonScratch);
	}

	// Creates a body from the ghost params (not for free polygons) and selects it.
	void Editor::spawn(Simulation& sim)
	{
		std::optional<Handle> body;

		switch (createShape)
		{
		case CreateShape::Circle: body = Bridge::createCircle(sim, circleParams); break;
		case CreateShape::Box: body = Bridge::createBox(sim, boxParams); break;
		case CreateShape::Capsule: body = Bridge::createCapsule(sim, capsuleParams); break;
		case CreateShape::RegularPolygon: body = Bridge::createPolygon(sim, polygonParams); break;
		case CreateShape::FreePolygon: break;
		}

		if (!body)
		{
			setStatus("Creation failed.");
			return;
		}
		selected.clear();
		selected.push_back(*body);
	}

	// Creates a polygon from freePoints, recentered on their mean, and selects it.
	void Editor::spawnFreePolygon(Simulation& sim)
	{
		if (freePoints.size() < 3)
		{
			setStatus("Need at least 3 points.");
			return;
		}

		Vec2 centroid{ 0, 0 };
		for (const Vec2& point : freePoints)
		{
			centroid += point;
		}
		centroid /= static_cast<Real>(freePoints.size());

		polygonScratch.clear();
		for (const Vec2& point : freePoints)
		{
			polygonScratch.push_back(point - centroid);
		}

		rebuildGhost();
		polygonParams.base.position = centroid;
		polygonParams.base.velocity = Vec2(0, 0);

		const std::optional<Handle> body = Bridge::createPolygon(sim, polygonParams);
		if (!body)
		{
			setStatus("Polygon rejected (degenerate or self-intersecting).");
			return;
		}

		freePoints.clear();
		selected.clear();
		selected.push_back(*body);
	}

	// Ghost placement, Esc cancel, click-drag launch and spawn on release.
	// Launch velocity = (start - mouse) * launchScale, zero inside the dead zone and for static bodies.
	// Free polygon: click adds a point, Backspace removes the last, Enter finishes.
	void Editor::updateCreate(Simulation& sim, bool isOverUI)
	{
		const ImGuiIO& io = ImGui::GetIO();
		const Vec2 snapped = snap(mouseWorld);

		isGhostVisible = !isOverUI || isCreating;
		if (isCreating)
		{
			const Vec2 pull = createStart - mouseWorld;
			const Real deadZone = worldPerPixel * MIN_DRAG_PIXELS;
			const bool isLaunching = glm::dot(pull, pull) >= deadZone * deadZone;
			const Real launchFactor = (isLaunching && !createStatic) ? static_cast<Real>(launchScale) : Real(0);
			ghostPosition = createStart;
			ghostVelocity = pull * launchFactor;
		}
		else
		{
			ghostPosition = snapped;
			ghostVelocity = Vec2(0, 0);
		}
		if (createShape != CreateShape::FreePolygon) rebuildGhost();

		if (ImGui::IsKeyPressed(ImGuiKey_Escape, false))
		{
			isCreating = false;
			freePoints.clear();
		}

		if (createShape == CreateShape::FreePolygon)
		{
			if (!isOverUI && ImGui::IsMouseClicked(0)) freePoints.push_back(snapped);
			if (!io.WantCaptureKeyboard)
			{
				if (ImGui::IsKeyPressed(ImGuiKey_Backspace) && !freePoints.empty()) freePoints.pop_back();
				if (ImGui::IsKeyPressed(ImGuiKey_Enter, false)) spawnFreePolygon(sim);
			}
			return;
		}

		if (!isOverUI && ImGui::IsMouseClicked(0))
		{
			isCreating = true;
			createStart = snapped;
		}
		if (isCreating && !io.MouseDown[0])
		{
			rebuildGhost();
			spawn(sim);
			isCreating = false;
		}
	}

	// Draws the ghost body. The renderer's error is shown by drawUI.
	void Editor::renderPreview(PS_AGONY_RENDER::SimulationRenderer& renderer)
	{
		previewError = nullptr;
		if (tool != Tool::Create || !isGhostVisible) return;

		switch (createShape)
		{
		case CreateShape::Circle: previewError = renderer.renderObjectPreview(&circleParams, ColliderShapeType::Circle); break;
		case CreateShape::Box: previewError = renderer.renderObjectPreview(&boxParams, ColliderShapeType::Box); break;
		case CreateShape::RegularPolygon: previewError = renderer.renderObjectPreview(&polygonParams, ColliderShapeType::Polygon); break;
		case CreateShape::Capsule: break; // Drawn in the overlay.
		case CreateShape::FreePolygon: break; // Drawn in the overlay.
		}
	}

	void Editor::drawCreatePanel(Simulation& sim)
	{
		int shapeIndex = static_cast<int>(createShape);
		if (ImGui::Combo("Shape", &shapeIndex, "Circle\0Box\0Capsule\0Regular polygon\0Free polygon\0"))
		{
			createShape = static_cast<CreateShape>(shapeIndex);
		}

		switch (createShape)
		{
		case CreateShape::Circle:
			ImGui::DragFloat("Radius", &shapeRadius, 0.02f, 0.01f, 100.0f);
			break;
		case CreateShape::Box:
			ImGui::DragFloat2("Size", boxSize, 0.02f, 0.01f, 100.0f);
			break;
		case CreateShape::Capsule:
			ImGui::DragFloat("Length", &capsuleLength, 0.02f, 0.01f, 100.0f);
			ImGui::DragFloat("Radius", &capsuleRadius, 0.02f, 0.01f, 100.0f);
			break;
		case CreateShape::RegularPolygon:
			ImGui::SliderInt("Sides", &polygonSides, 3, 16);
			ImGui::DragFloat("Radius", &shapeRadius, 0.02f, 0.01f, 100.0f);
			break;
		case CreateShape::FreePolygon:
			ImGui::Text("Points: %zu (click to add, Enter = finish, Backspace = undo)", freePoints.size());
			break;
		}

		ImGui::Checkbox("Static", &createStatic);
		ImGui::BeginDisabled(createStatic);
		ImGui::DragFloat("Mass", &createMass, 0.1f, 0.001f, 1e6f);
		ImGui::EndDisabled();
		ImGui::DragFloat("Rotation", &createRotation, 0.02f);
		ImGui::DragFloat("Angular velocity", &createAngularVelocity, 0.05f);
		materialCombo(sim, "Material", materialIndex);
		ImGui::BeginDisabled(createStatic);
		ImGui::DragFloat("Launch scale", &launchScale, 0.05f, 0.0f, 50.0f);
		ImGui::EndDisabled();
		ImGui::TextDisabled("Click to place, hold and drag backwards to launch.");
	}
}
