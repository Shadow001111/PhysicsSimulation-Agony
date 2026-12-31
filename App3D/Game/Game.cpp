#include "Game.h"
#include "BlueprintFile.h"
#include "Creation.h"

#include "../App.h"
#include "../Editor/EditorBridge.h"

#include "PS_AGONY3D/Updaters/AccelerationUpdater.h"
#include "Render/DebugOverlay.h"

#include "imgui.h"

#include <GLFW/glfw3.h>

#include <algorithm>
#include <string>

namespace Game
{
	namespace
	{
		using PS_AGONY3D::Camera3D;

		constexpr Real LOOK_SENSITIVITY = Real(0.003);
		constexpr Real REACH = Real(50);
		constexpr Real GROUND_SIZE = Real(200);

		constexpr Real MIN_HOLD_DISTANCE = Real(1);
		constexpr Real HOLD_SCROLL_STEP = Real(0.5);

		enum class Tool : uint8_t
		{
			Hand,
			Block,
			Bearing,
			MotorBearing,
			Count
		};

		constexpr int TOOL_COUNT = static_cast<int>(Tool::Count);
		constexpr const char* TOOL_NAMES[TOOL_COUNT] = { "Hand", "Block", "Bearing", "Motor bearing" };

		class GameMode final : public AppMode
		{
		public:
			void setup(Simulation& simulation, Camera3D& camera, PS_AGONY_RENDER::RenderOptions& renderOptions) override
			{
				const PS_AGONY3D::MaterialIndex materialIndex = simulation.apis().materials.create({
					.elasticity = 0.2f,
					.staticFriction = 0.7f,
					.dynamicFriction = 0.5f
					});
				creation.setMaterial(materialIndex);

				simulation.objects().createBoxH({
					.base = {.position = Vec3(0, -0.5, 0), .materialIndex = materialIndex },
					.size = Vec3(GROUND_SIZE, 1, GROUND_SIZE)
					});

				simulation.apis().updaters.create<PS_AGONY3D::AccelerationUpdater>(
					PS_AGONY3D::UpdaterPhase::Acceleration, 0, Vec3(0.0f, -9.81f, 0.0f));

				camera.position = Vec3(0, 3, 8);
				camera.pitch = Real(-0.3);
				renderOptions.constraints.icons = true;
			}

			void update(GLFWwindow* window, Simulation& simulation, Camera3D& camera, Real deltaTime) override
			{
				const ImGuiIO& io = ImGui::GetIO();
				if (!io.WantCaptureKeyboard && ImGui::IsKeyPressed(ImGuiKey_Tab, false) && !io.KeyAlt)
				{
					setLooking(window, !isLooking);
				}

				double cursorX = 0;
				double cursorY = 0;
				glfwGetCursorPos(window, &cursorX, &cursorY);

				Vec3 direction = camera.getForward();
				if (isLooking)
				{
					camera.rotate(
						-static_cast<Real>(cursorX - previousCursorX) * LOOK_SENSITIVITY,
						-static_cast<Real>(cursorY - previousCursorY) * LOOK_SENSITIVITY
					);
					direction = camera.getForward();
				}
				else
				{
					const PS_AGONY3D::Vec2 screenPoint(
						static_cast<Real>(cursorX) / io.DisplaySize.x * 2 - 1,
						1 - static_cast<Real>(cursorY) / io.DisplaySize.y * 2
					);
					direction = glm::normalize(camera.screenToWorldDirection(screenPoint));
				}
				previousCursorX = cursorX;
				previousCursorY = cursorY;

				const bool isPlacing = wasClicked(window, GLFW_MOUSE_BUTTON_LEFT, wasLeftDown);
				const bool isRemoving = wasClicked(window, GLFW_MOUSE_BUTTON_RIGHT, wasRightDown);

				Real driveInput = 0;
				if (!io.WantCaptureKeyboard)
				{
					driveInput = static_cast<Real>(ImGui::IsKeyDown(ImGuiKey_UpArrow))
						- static_cast<Real>(ImGui::IsKeyDown(ImGuiKey_DownArrow));
					handleHotkeys(simulation);
				}
				creation.drive(simulation, driveInput);

				if (!io.WantCaptureMouse || isLooking)
				{
					handleScroll(io.MouseWheel);
				}
				PS_AGONY_EDITOR::Bridge::removeInvalidHeldBodies(simulation);

				hasGhost = false;
				target.reset();
				if (isHolding)
				{
					if (tool == Tool::Hand && wasLeftDown)
					{
						PS_AGONY_EDITOR::Bridge::moveHolder(simulation, camera.position + direction * holdDistance, deltaTime);
						return;
					}
					release(simulation);
				}
				if (!isLooking && io.WantCaptureMouse)
				{
					return;
				}

				const auto hit = PS_AGONY_EDITOR::Bridge::pickCollider(
					simulation, { .origin = camera.position, .direction = direction, .maxDistance = REACH });
				if (!hit)
				{
					return;
				}
				target = creation.findBlock(simulation, hit->body, hit->point, hit->normal);

				if (tool == Tool::Hand)
				{
					if (isPlacing && target)
					{
						grab(simulation, target->body, hit->point, glm::length(hit->point - camera.position));
					}
					return;
				}
				if (isRemoving && target)
				{
					creation.removeBlock(simulation, target->body, target->cell);
					target.reset();
					return;
				}
				updatePlacement(simulation, hit->point, hit->normal, isPlacing);
			}

			void drawUI(Simulation& simulation) override
			{
				if (isLooking)
				{
					const ImVec2 size = ImGui::GetIO().DisplaySize;
					ImGui::GetForegroundDrawList()->AddCircleFilled({ size.x * 0.5f, size.y * 0.5f }, 3.0f, IM_COL32_WHITE);
				}

				drawHotbar();

				ImGui::Begin("Build");
				ImGui::Text("Simulation: %s", simulation.isPaused() ? "paused" : "running");

				ImGui::InputText("Name", saveName, sizeof(saveName));
				if (ImGui::Button("Save"))
				{
					save(simulation);
				}
				ImGui::SameLine();
				if (ImGui::Button("Load"))
				{
					load(simulation);
				}
				ImGui::SameLine();
				if (ImGui::Button("Clear"))
				{
					release(simulation);
					creation.clear(simulation);
				}
				ImGui::TextUnformatted(status.c_str());

				ImGui::Separator();
				ImGui::TextUnformatted(
					"Tab: mouse look\n"
					"LMB / RMB: place / remove\n"
					"Hand: hold LMB to grab, wheel for distance\n"
					"1 2 3 4 / wheel: select tool\n"
					"F: anchor part\n"
					"R: reverse motor\n"
					"Up / Down: drive motors\n"
					"P: pause\n"
					"F5 / F9: save / load");
				ImGui::End();
			}

			void renderPreview(PS_AGONY_RENDER::DebugOverlay& overlay) override
			{
				if (hasGhost)
				{
					overlay.renderObjectPreview(ghost);
				}
			}

		private:
			Creation creation;
			Tool tool = Tool::Hand;
			std::optional<BlockHit> target;

			PS_AGONY3D::CreateParams::Box ghost{};
			bool hasGhost = false;

			bool isHolding = false;
			Real holdDistance = 0;

			bool isLooking = false;
			bool wasLeftDown = false;
			bool wasRightDown = false;
			double previousCursorX = 0;
			double previousCursorY = 0;

			char saveName[64] = "creation";
			std::string status;

			static bool wasClicked(GLFWwindow* window, int button, bool& wasDown)
			{
				const bool isDown = glfwGetMouseButton(window, button) == GLFW_PRESS;
				const bool isClicked = isDown && !wasDown;
				wasDown = isDown;
				return isClicked;
			}

			void setLooking(GLFWwindow* window, bool isEnabled)
			{
				isLooking = isEnabled;
				glfwSetInputMode(window, GLFW_CURSOR, isEnabled ? GLFW_CURSOR_DISABLED : GLFW_CURSOR_NORMAL);
				glfwGetCursorPos(window, &previousCursorX, &previousCursorY);

				ImGuiIO& io = ImGui::GetIO();
				if (isEnabled)
				{
					io.ConfigFlags |= ImGuiConfigFlags_NoMouse;
					ImGui::SetWindowFocus(nullptr);
				}
				else
				{
					io.ConfigFlags &= ~ImGuiConfigFlags_NoMouse;
				}
			}

			void handleHotkeys(Simulation& simulation)
			{
				for (int index = 0; index < TOOL_COUNT; index++)
				{
					if (ImGui::IsKeyPressed(static_cast<ImGuiKey>(ImGuiKey_1 + index), false))
					{
						tool = static_cast<Tool>(index);
					}
				}
				if (ImGui::IsKeyPressed(ImGuiKey_F, false) && target)
				{
					release(simulation);
					creation.toggleAnchor(simulation, target->body);
				}
				if (ImGui::IsKeyPressed(ImGuiKey_R, false) && target)
				{
					creation.reverseMotors(simulation, target->body);
				}
				if (ImGui::IsKeyPressed(ImGuiKey_F5, false))
				{
					save(simulation);
				}
				if (ImGui::IsKeyPressed(ImGuiKey_F9, false))
				{
					load(simulation);
				}
			}

			void handleScroll(float wheel)
			{
				if (wheel == 0)
				{
					return;
				}
				if (isHolding)
				{
					holdDistance = std::clamp(holdDistance + static_cast<Real>(wheel) * HOLD_SCROLL_STEP, MIN_HOLD_DISTANCE, REACH);
					return;
				}
				const int step = wheel > 0 ? TOOL_COUNT - 1 : 1;
				tool = static_cast<Tool>((static_cast<int>(tool) + step) % TOOL_COUNT);
			}

			void grab(Simulation& simulation, Handle body, const Vec3& point, Real distance)
			{
				const std::vector<Handle> creationBodies = creation.getCreationBodies(body);
				if (creationBodies.empty())
				{
					return;
				}
				PS_AGONY_EDITOR::Bridge::beginHold(simulation, body, point, true, creationBodies);
				holdDistance = distance;
				isHolding = true;
			}

			void release(Simulation& simulation)
			{
				if (isHolding)
				{
					PS_AGONY_EDITOR::Bridge::releaseHeld(simulation);
					isHolding = false;
				}
			}

			void drawHotbar()
			{
				const ImVec2 display = ImGui::GetIO().DisplaySize;
				ImGui::SetNextWindowPos({ display.x * 0.5f, display.y - 10.0f }, ImGuiCond_Always, { 0.5f, 1.0f });
				ImGui::Begin("Hotbar", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize
					| ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoFocusOnAppearing);
				for (int index = 0; index < TOOL_COUNT; index++)
				{
					if (index > 0)
					{
						ImGui::SameLine();
					}
					ImGui::PushID(index);
					if (ImGui::Selectable(TOOL_NAMES[index], tool == static_cast<Tool>(index), 0, ImVec2(110, 30)))
					{
						tool = static_cast<Tool>(index);
					}
					ImGui::PopID();
				}
				ImGui::End();
			}

			// Bearings go only on blocks. Blocks on anything else start a new part.
			void updatePlacement(Simulation& simulation, const Vec3& point, const Vec3& normal, bool isPlacing)
			{
				Vec3 center;
				Quat rotation{ 1, 0, 0, 0 };

				if (target)
				{
					const auto data = simulation.objects().getBodyDataH(target->body);
					if (!data)
					{
						return;
					}
					rotation = data->rotation;
					center = data->position + rotation * (Vec3(target->cell + target->face) * BLOCK_SIZE);
				}
				else if (tool == Tool::Block)
				{
					center = glm::round((point + normal * (BLOCK_SIZE * Real(0.5))) / BLOCK_SIZE) * BLOCK_SIZE;
					center.y = point.y + BLOCK_SIZE * Real(0.5);
				}
				else
				{
					return;
				}

				if (center.y < BLOCK_SIZE * Real(0.25) || !creation.isSpaceFree(simulation, center))
				{
					return;
				}

				ghost = { .base = {.position = center, .rotation = rotation }, .size = Vec3(BLOCK_SIZE) };
				hasGhost = true;

				if (!isPlacing)
				{
					return;
				}
				hasGhost = false;

				if (!target)
				{
					creation.addPart(simulation, center);
				}
				else if (tool == Tool::Block)
				{
					creation.addBlock(simulation, target->body, target->cell + target->face);
				}
				else
				{
					creation.addBearing(simulation, *target, tool == Tool::MotorBearing);
				}
			}

			std::filesystem::path getSavePath() const
			{
				return std::filesystem::path("saves") / (std::string(saveName) + ".agb");
			}

			void save(const Simulation& simulation)
			{
				const bool isSaved = saveBlueprint(getSavePath(), creation.capture(simulation));
				status = isSaved ? "Saved." : "Save failed.";
			}

			void load(Simulation& simulation)
			{
				const std::optional<Blueprint> blueprint = loadBlueprint(getSavePath());
				if (!blueprint)
				{
					status = "Load failed.";
					return;
				}
				release(simulation);
				creation.clear(simulation);
				creation.spawn(simulation, *blueprint);
				target.reset();
				status = "Loaded.";
			}
		};
	}
}

int runGame(const LaunchConfig& launchConfig)
{
	Game::GameMode mode;
	return runApp(launchConfig, mode, "AGONY");
}