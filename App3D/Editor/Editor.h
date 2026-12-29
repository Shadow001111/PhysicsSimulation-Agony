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
		enum class CreateShape : uint8_t { Sphere, Box, Polyhedron, Capsule };
		enum class PolyhedronPreset : uint8_t { Tetrahedron, Octahedron, Dodecahedron, Icosahedron, Prism, RandomHull };
		enum class DragMode : uint8_t { None, Holder };

		void update(GLFWwindow* window, Simulation& simulation, PS_AGONY_RENDER::SimulationRenderer& renderer, Real deltaTime);
		void drawUI(Simulation& simulation, PS_AGONY_RENDER::SimulationRenderer& renderer);
		void renderPreview(PS_AGONY_RENDER::SimulationRenderer& renderer);
	private:
		static constexpr size_t CONSTRAINT_TYPE_COUNT = static_cast<size_t>(ConstraintType::COUNT);

		Tool tool = Tool::Select;

		// Frame cache.
		Camera3D viewCamera;
		Vec2 cursor{ 0, 0 }; // Pixels.
		Ray mouseRay;
		Mat4 viewProjection{};
		Bridge::QueryScratch queryScratch;
		std::vector<Handle> bodyScratch;
		std::vector<Handle> colliderScratch;
		std::vector<Bridge::ColliderBounds> boundsScratch;
		std::vector<Bridge::ConstraintRef> constraintScratch;

		// Camera control. Free look hides the cursor and aims with the screen center.
		bool isFreeLook = false;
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
		Handle dragBody{};
		Real holdDistance = 0;
		bool isBoxSelecting = false;
		Vec2 boxStart{ 0, 0 };      // Pixels.

		// Create tool.
		CreateShape createShape = CreateShape::Sphere;
		float shapeRadius = 0.5f;
		float boxSize[3] = { 1.0f, 1.0f, 1.0f };
		float capsuleLength = 1.0f;
		PolyhedronPreset polyhedronPreset = PolyhedronPreset::Icosahedron;
		int prismSides = 6;
		float prismHeight = 1.0f;
		int randomPointCount = 16;
		int randomSeed = 1;
		std::vector<Vec3> polyhedronVertices;
		float createRotation[3] = { 0.0f, 0.0f, 0.0f }; // Euler angles, radians.
		float createMass = 1.0f;
		bool createStatic = false;
		float createAngularVelocity[3] = { 0.0f, 0.0f, 0.0f };
		bool isThrowMode = false;
		float throwSpeed = 30.0f;
		int materialIndex = 0;
		bool isGhostVisible = false;
		Vec3 ghostPosition{ 0, 0, 0 };
		Vec3 ghostVelocity{ 0, 0, 0 };
		CreateParams::Sphere sphereParams;
		CreateParams::Box boxParams;
		CreateParams::Polyhedron polyhedronParams;
		CreateParams::Capsule capsuleParams;

		// Constraint tool. Settings are kept per constraint type.
		int constraintTypeIndex = 0;
		bool hasFirstAnchor = false;
		Handle firstBody{};
		Vec3 firstLocalAnchor{ 0, 0, 0 };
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
		void setFreeLook(GLFWwindow* window, Simulation& simulation, bool isEnabled);
		void updateFreeLook(Camera3D& camera);
		void updateCamera(GLFWwindow* window, Camera3D& camera);
		void handleHotkeys(Simulation& simulation);

		// Select tool.
		void updateSelect(GLFWwindow* window, Simulation& simulation, Camera3D& camera, bool isOverUI, Real deltaTime);
		void beginDrag(Simulation& simulation, Handle body, const Vec3& grabWorld);
		void updateDrag(GLFWwindow* window, Simulation& simulation, const Camera3D& camera, Real deltaTime);
		void endDrag(Simulation& simulation);
		void finishBoxSelect(Simulation& simulation, bool isAdditive);

		// Create tool.
		void updateCreate(Simulation& simulation, bool isOverUI);
		Vec3 findPlacement(Simulation& simulation);
		void rebuildGhost();
		void buildPolyhedronVertices();
		void spawn(Simulation& simulation);
		void drawCreatePanel(Simulation& simulation);

		// Constraint tool.
		ConstraintType currentConstraintType() const;
		void cacheConstraintInfo(Simulation& simulation);
		void updateConstraint(Simulation& simulation, bool isOverUI);
		void createConstraint(Simulation& simulation, Handle bodyB, const Vec3& localAnchorB);
		void drawConstraintPanel();
		void drawConstraintEditor(Simulation& simulation, Bridge::ConstraintRef constraint);

		// Inspector.
		void drawInspector(Simulation& simulation);
		void drawBodySection(Simulation& simulation, Handle body);
		void drawCollidersSection(Simulation& simulation, Handle body);
		bool drawColliderEditor(Simulation& simulation, Handle collider, const Bridge::ColliderInfo& info);
		void drawAttachmentsSection(Simulation& simulation, Handle body);

		// Materials.
		void drawMaterials(Simulation& simulation);

		// UI and overlay.
		void drawToolbar(Simulation& simulation);
		void drawOverlay(Simulation& simulation);
		void drawSelectionOverlay(Simulation& simulation, ImDrawList* drawList);
		void drawConstraintOverlay(Simulation& simulation, ImDrawList* drawList);
		void drawBoxSelectOverlay(ImDrawList* drawList);
		void drawPendingAnchorOverlay(Simulation& simulation, ImDrawList* drawList);
		void drawCrosshair(ImDrawList* drawList);
	};
}
