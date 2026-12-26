#pragma once
#include "PS_AGONY2D/Simulation.h"
#include "PS_AGONY2D/Types/Types.h"

#include "EditorBridge.h"
#include "Render/SimulationRenderer.h"

#include <optional>
#include <string>
#include <vector>

struct ImVec2;
struct ImDrawList;

namespace PS_AGONY_EDITOR
{
	using namespace PS_AGONY2D;

	// Sandbox editor. Talks to the simulation only through EditorBridge, selection is stored as handles sorted by slot.
	// Per frame: ImGui::NewFrame -> update() -> simulation.update() -> drawUI() -> renderSimulation() -> renderPreview().
	class Editor
	{
	public:
		enum class Tool : uint8_t { Select, Create, Constraint, Materials };
		enum class CreateShape : uint8_t { Circle, Box, Capsule, RegularPolygon, FreePolygon };
		enum class DragMode : uint8_t { None, Holder };

		void update(Simulation& sim, PS_AGONY_RENDER::SimulationRenderer& renderer, Real deltaTime);
		void drawUI(Simulation& sim, PS_AGONY_RENDER::SimulationRenderer& renderer);
		void renderPreview(PS_AGONY_RENDER::SimulationRenderer& renderer);
	private:
		static constexpr size_t CONSTRAINT_TYPE_COUNT = static_cast<size_t>(ConstraintType::COUNT);

		Tool tool = Tool::Select;

		// Frame cache.
		Vec2 mouseWorld{ 0, 0 };
		Real worldPerPixel = 0.01;
		Mat4 viewProjection{};
		Bridge::QueryScratch queryScratch;
		std::vector<Handle> bodyScratch;
		std::vector<Handle> colliderScratch;
		std::vector<AABB> boundsScratch;
		std::vector<Bridge::ConstraintRef> constraintScratch;

		// Snap.
		bool snapEnabled = false;
		float gridSize = 0.5f;

		// Selection, sorted by slot.
		std::vector<Handle> selected;
		std::optional<Handle> activeCollider;

		// Drag and box select.
		DragMode dragMode = DragMode::None;
		Handle dragBody{};
		bool isBoxSelecting = false;
		Vec2 boxStart{ 0, 0 };

		// Create tool.
		CreateShape createShape = CreateShape::Circle;
		float shapeRadius = 0.5f;
		float boxSize[2] = { 1.0f, 1.0f };
		float capsuleLength = 1.0f;
		float capsuleRadius = 0.25f;
		int polygonSides = 5;
		float createMass = 1.0f;
		bool createStatic = false;
		float createRotation = 0.0f;
		float createAngularVelocity = 0.0f;
		float launchScale = 3.0f;
		int materialIndex = 0;
		bool isCreating = false;
		bool isGhostVisible = false;
		Vec2 createStart{ 0, 0 };
		Vec2 ghostPosition{ 0, 0 };
		Vec2 ghostVelocity{ 0, 0 };
		std::vector<Vec2> freePoints;
		std::vector<Vec2> polygonScratch;
		CreateParams::Circle circleParams;
		CreateParams::Box boxParams;
		CreateParams::Capsule capsuleParams;
		CreateParams::Polygon polygonParams;
		const char* previewError = nullptr;

		// Constraint tool. Settings are kept per constraint type.
		int constraintTypeIndex = 0;
		bool hasFirstAnchor = false;
		Handle firstBody{};
		Vec2 firstLocalAnchor{ 0, 0 };
		Bridge::ConstraintSettings constraintSettings[CONSTRAINT_TYPE_COUNT];
		std::string constraintNames[CONSTRAINT_TYPE_COUNT];
		std::string constraintCombo; // Null-separated, for ImGui::Combo.
		bool isConstraintInfoCached = false;

		// Inspector.
		float lastDynamicMass = 1.0f;
		float density = 1.0f;

		// Feedback.
		std::string status;
		float statusTimer = 0.0f;

		// Core.
		Vec2 snap(Vec2 point) const noexcept;
		void setStatus(const char* text);
		Vec2 screenToWorld(PS_AGONY2D::Camera2D& camera, float pixelX, float pixelY) const;
		ImVec2 toScreen(Vec2 world) const;
		std::vector<Handle>::const_iterator selectionPosition(Handle body) const;
		void select(Handle body, bool isAdditive);
		void deleteSelected(Simulation& sim);
		void dropStaleHandles(Simulation& sim);
		void updateCamera(PS_AGONY2D::Camera2D& camera);
		void handleHotkeys(Simulation& sim);

		// Select tool.
		void updateSelect(Simulation& sim, bool isOverUI, Real deltaTime);
		void beginDrag(Simulation& sim, Handle body, Vec2 grabWorld);
		void updateDrag(Simulation& sim, Real deltaTime);
		void endDrag(Simulation& sim);
		void finishBoxSelect(Simulation& sim, Vec2 end, bool isAdditive);

		// Create tool.
		void updateCreate(Simulation& sim, bool isOverUI);
		void rebuildGhost();
		void spawn(Simulation& sim);
		void spawnFreePolygon(Simulation& sim);
		void drawCreatePanel(Simulation& sim);

		// Constraint tool.
		ConstraintType currentConstraintType() const;
		void cacheConstraintInfo(Simulation& sim);
		void updateConstraint(Simulation& sim, bool isOverUI);
		void createConstraint(Simulation& sim, Handle bodyA, Vec2 localAnchorA, Handle bodyB, Vec2 localAnchorB);
		void drawConstraintPanel();
		void drawConstraintEditor(Simulation& sim, Bridge::ConstraintRef constraint);

		// Inspector.
		void drawInspector(Simulation& sim);
		void drawBodySection(Simulation& sim, Handle body);
		void drawCollidersSection(Simulation& sim, Handle body);
		void drawColliderEditor(Simulation& sim, Handle collider, const Bridge::ColliderInfo& info);
		void drawAttachmentsSection(Simulation& sim, Handle body);

		// Materials.
		void drawMaterials(Simulation& sim);

		// UI and overlay.
		void drawToolbar(Simulation& sim);
		void drawOverlay(Simulation& sim);
		void drawSelectionOverlay(Simulation& sim, ImDrawList* drawList);
		void drawConstraintOverlay(Simulation& sim, ImDrawList* drawList);
		void drawBoxSelectOverlay(ImDrawList* drawList);
		void drawCreateOverlay(ImDrawList* drawList);
		void drawPendingAnchorOverlay(Simulation& sim, ImDrawList* drawList);
	};
}
