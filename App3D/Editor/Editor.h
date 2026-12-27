#pragma once
#include "PS_AGONY3D/Simulation.h"

#include "EditorBridge.h"
#include "Render/SimulationRenderer.h"

#include <optional>
#include <string>
#include <vector>

struct ImVec2;
struct ImDrawList;
struct GLFWwindow;

namespace PS_AGONY_EDITOR
{
	using namespace PS_AGONY3D;

	// Sandbox editor. Talks to the simulation only through EditorBridge, selection is stored as handles sorted by slot.
	// Per frame: ImGui::NewFrame -> update() -> simulation.update() -> drawUI() -> renderSimulation() -> renderPreview().
	class Editor
	{
	public:
		enum class Tool : uint8_t { Select, Create, Constraint, Materials };
		enum class DragMode : uint8_t { None, Holder };
		// ViewPlane: the cursor moves the grab along a camera facing plane. Carry: the grab stays in front of the camera.
		enum class DragStyle : uint8_t { ViewPlane, Carry };

		void update(GLFWwindow* window, Simulation& simulation, PS_AGONY_RENDER::SimulationRenderer& renderer, Real deltaTime);
		void drawUI(Simulation& simulation, PS_AGONY_RENDER::SimulationRenderer& renderer);
		void renderPreview(PS_AGONY_RENDER::SimulationRenderer& renderer);
	private:
		Tool tool = Tool::Select;

		// Frame cache.
		Camera3D viewCamera;
		Vec2 cursor{ 0, 0 }; // Pixels.
		Ray mouseRay;
		Mat4 viewProjection{};
		Bridge::QueryScratch queryScratch;
		std::vector<Handle> bodyScratch;
		std::vector<Handle> colliderScratch;
		std::vector<Bridge::SphereBounds> boundsScratch;
		std::vector<Bridge::ConstraintRef> constraintScratch;

		// Camera control.
		bool isLooking = false;
		bool isPanning = false;
		bool isCursorCaptured = false;
		Vec2 previousCursor{ 0, 0 };

		// Snap.
		bool snapEnabled = false;
		float gridSize = 0.5f;

		// Selection, sorted by slot.
		std::vector<Handle> selected;
		std::optional<Handle> activeCollider;

		// Drag and box select.
		DragMode dragMode = DragMode::None;
		DragStyle dragStyle = DragStyle::ViewPlane;
		DragStyle requestedDragStyle = DragStyle::ViewPlane;
		Handle dragBody{};
		Vec3 holdLocal{ 0, 0, 0 };  // Grab target in camera space (right, up, forward).
		Vec2 holdOffset{ 0, 0 };    // View plane offset of the target from the cursor.
		bool isBoxSelecting = false;
		Vec2 boxStart{ 0, 0 };      // Pixels.

		// Create tool.
		float shapeRadius = 0.5f;
		float createMass = 1.0f;
		bool createStatic = false;
		float createRotation[3] = { 0.0f, 0.0f, 0.0f };        // Degrees.
		float createAngularVelocity[3] = { 0.0f, 0.0f, 0.0f };
		float launchScale = 3.0f;
		int materialIndex = 0;
		bool isCreating = false;
		bool isGhostVisible = false;
		Vec3 createStart{ 0, 0, 0 };
		Vec3 pullStart{ 0, 0, 0 };
		Vec2 createCursor{ 0, 0 };
		Vec3 ghostPosition{ 0, 0, 0 };
		Vec3 ghostVelocity{ 0, 0, 0 };
		CreateParams::Sphere sphereParams;

		// Constraint tool.
		bool hasFirstAnchor = false;
		Handle firstBody{};
		Vec3 firstLocalAnchor{ 0, 0, 0 };
		Bridge::ConstraintSettings constraintSettings;
		std::string constraintName;

		// Inspector.
		float lastDynamicMass = 1.0f;
		float density = 1.0f;

		// Feedback.
		std::string status;
		float statusTimer = 0.0f;

		// Core.
		Vec3 snap(const Vec3& point) const noexcept;
		void setStatus(const char* text);
		Vec2 screenToNdc(Vec2 pixel) const;
		Ray screenToRay(Vec2 pixel) const;
		std::optional<ImVec2> toScreen(const Vec3& world) const;
		std::vector<Handle>::const_iterator selectionPosition(Handle body) const;
		void select(Handle body, bool isAdditive);
		void deleteSelected(Simulation& simulation);
		void dropStaleHandles(Simulation& simulation);
		void setCursorCaptured(GLFWwindow* window, bool isCaptured);
		void updateCamera(GLFWwindow* window, Camera3D& camera);
		void handleHotkeys(Simulation& simulation);

		// Select tool.
		void updateSelect(GLFWwindow* window, Simulation& simulation, Camera3D& camera, bool isOverUI, Real deltaTime);
		void beginDrag(GLFWwindow* window, Simulation& simulation, Handle body, const Vec3& grabWorld);
		void updateDrag(GLFWwindow* window, Simulation& simulation, Camera3D& camera, Real deltaTime);
		void endDrag(GLFWwindow* window, Simulation& simulation);
		void applyDragStyle(GLFWwindow* window);
		void finishBoxSelect(Simulation& simulation, bool isAdditive);

		// Create tool.
		void updateCreate(GLFWwindow* window, Simulation& simulation, bool isOverUI);
		Vec3 findPlacement(Simulation& simulation);
		void rebuildGhost();
		void spawn(Simulation& simulation);
		void drawCreatePanel(Simulation& simulation);

		// Constraint tool.
		void updateConstraint(Simulation& simulation, bool isOverUI);
		void createConstraint(Simulation& simulation, Handle bodyB, const Vec3& localAnchorB);
		void drawConstraintPanel();
		void drawConstraintEditor(Simulation& simulation, Bridge::ConstraintRef constraint);

		// Inspector.
		void drawInspector(Simulation& simulation);
		void drawBodySection(Simulation& simulation, Handle body);
		void drawCollidersSection(Simulation& simulation, Handle body);
		void drawColliderEditor(Simulation& simulation, Handle collider, const Bridge::ColliderInfo& info);
		void drawAttachmentsSection(Simulation& simulation, Handle body);

		// Materials.
		void drawMaterials(Simulation& simulation);

		// UI and overlay.
		void drawToolbar(Simulation& simulation);
		void drawOverlay(Simulation& simulation);
		void drawSelectionOverlay(Simulation& simulation, ImDrawList* drawList);
		void drawConstraintOverlay(Simulation& simulation, ImDrawList* drawList);
		void drawBoxSelectOverlay(ImDrawList* drawList);
		void drawCreateOverlay(ImDrawList* drawList);
		void drawPendingAnchorOverlay(Simulation& simulation, ImDrawList* drawList);
		void drawCarryOverlay(ImDrawList* drawList);
	};
}
