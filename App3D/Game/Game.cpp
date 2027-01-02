#include "Game.h"
#include "Creation.h"
#include "Prefabs/Prefabs.h"

#include "../App.h"
#include "../Editor/EditorBridge.h"

#include "PS_AGONY3D/Updaters/AccelerationUpdater.h"
#include "Render/DebugOverlay.h"

#include "imgui.h"

#include <GLFW/glfw3.h>

#include <algorithm>
#include <array>
#include <iterator>
#include <vector>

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
			Wheel,
			Bearing,
			MotorBearing,
			Prefab,
			Count
		};

		constexpr int TOOL_COUNT = static_cast<int>(Tool::Count);
		constexpr const char* TOOL_NAMES[TOOL_COUNT] = { "Hand", "Block", "Wheel", "Bearing", "Motor bearing", "Prefab" };

		class GameMode final : public AppMode
		{
		public:
			void setup(Simulation& simulation, Camera3D& camera, PS_AGONY_RENDER::RenderOptions& renderOptions) override
			{
				std::array<PS_AGONY3D::MaterialIndex, BLOCK_TYPE_COUNT> materialIndices{};
				for (size_t type = 0; type < BLOCK_TYPE_COUNT; type++)
				{
					materialIndices[type] = simulation.apis().materials.create(BLOCK_DEFINITIONS[type].material);
				}
				creation.setMaterials(materialIndices);

				simulation.objects().createBoxH({
					.base = {.position = Vec3(0, -0.5, 0), .materialIndex = materialIndices[static_cast<size_t>(BlockType::Cube)] },
					.size = Vec3(GROUND_SIZE, 1, GROUND_SIZE)
					});

				cubePreview.boxes.push_back({});
				for (int axis = 0; axis < 3; axis++)
				{
					wheelPreviews[axis].wheels.push_back({ .axis = axis });
				}
				for (const Prefabs::Prefab& prefab : Prefabs::PREFABS)
				{
					blueprints.push_back(prefab.create());
					prefabPreviews.push_back(makePreview(blueprints.back()));
				}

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

				ghost = nullptr;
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
				if (tool == Tool::Prefab)
				{
					updateSpawning(simulation, hit->point, isPlacing);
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

				if (ImGui::Button("Clear"))
				{
					release(simulation);
					creation.clear(simulation);
				}

				ImGui::Separator();
				ImGui::TextUnformatted("Prefabs");
				for (int index = 0; index < static_cast<int>(std::size(Prefabs::PREFABS)); index++)
				{
					if (ImGui::RadioButton(Prefabs::PREFABS[index].name, prefabIndex == index))
					{
						prefabIndex = index;
						tool = Tool::Prefab;
					}
				}

				ImGui::Separator();
				ImGui::TextUnformatted(
					"Tab: mouse look\n"
					"LMB / RMB: place / remove\n"
					"Hand: hold LMB to grab, wheel for distance\n"
					"1 - 6 / wheel: select tool\n"
					"Wheel on a bearing block: replace it\n"
					"F: anchor part\n"
					"R: reverse motor / turn prefab\n"
					"Up / Down: drive motors\n"
					"P: pause");
				ImGui::End();
			}

			void renderPreview(PS_AGONY_RENDER::DebugOverlay& overlay) override
			{
				if (!ghost)
				{
					return;
				}
				for (const Preview::Box& box : ghost->boxes)
				{
					overlay.renderObjectPreview(PS_AGONY3D::CreateParams::Box{
						.base = {.position = ghostPosition + ghostRotation * box.position, .rotation = ghostRotation * box.rotation },
						.size = box.size
						});
				}
				for (const Preview::Wheel& wheel : ghost->wheels)
				{
					overlay.renderObjectPreview(PS_AGONY3D::CreateParams::Polyhedron{
						.base = {.position = ghostPosition + ghostRotation * wheel.position, .rotation = ghostRotation * wheel.rotation },
						.localVertices = getWheelVertices(wheel.axis)
						});
				}
			}

		private:
			Creation creation;
			Tool tool = Tool::Hand;
			std::optional<BlockHit> target;

			const Preview* ghost = nullptr;
			Vec3 ghostPosition{ 0 };
			Quat ghostRotation{ 1, 0, 0, 0 };

			Preview cubePreview;
			std::array<Preview, 3> wheelPreviews;
			std::vector<Blueprint> blueprints;
			std::vector<Preview> prefabPreviews;
			int prefabIndex = 0;
			int prefabTurns = 0;

			bool isHolding = false;
			Real holdDistance = 0;

			bool isLooking = false;
			bool wasLeftDown = false;
			bool wasRightDown = false;
			double previousCursorX = 0;
			double previousCursorY = 0;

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
				if (ImGui::IsKeyPressed(ImGuiKey_R, false))
				{
					if (tool == Tool::Prefab)
					{
						prefabTurns = (prefabTurns + 1) % 4;
					}
					else if (target)
					{
						creation.reverseMotors(simulation, target->body);
					}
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

			bool isWheelSpaceFree(const Simulation& simulation, const glm::ivec3& center, int axis,
				const Vec3& position, const Quat& rotation, bool isCenterTaken) const
			{
				for (int index = 0; index < WHEEL_CELL_COUNT; index++)
				{
					const glm::ivec3 cell = getWheelCell(center, axis, index);
					if (isCenterTaken && cell == center)
					{
						continue;
					}
					const Vec3 world = position + rotation * (Vec3(cell) * BLOCK_SIZE);
					if (world.y < BLOCK_SIZE * Real(0.25) || !creation.isSpaceFree(simulation, world))
					{
						return false;
					}
				}
				return true;
			}

			// Bearings go only on blocks. Blocks and wheels on anything else start a new part.
			void updatePlacement(Simulation& simulation, const Vec3& point, const Vec3& normal, bool isPlacing)
			{
				const bool isWheel = tool == Tool::Wheel;
				const std::optional<int> rotorAxis = isWheel && target ? creation.getRotorAxis(target->body) : std::nullopt;
				if (target && !rotorAxis && !creation.canAttach(*target))
				{
					return;
				}
				if (!target && tool != Tool::Block && !isWheel)
				{
					return;
				}

				// Grid of the part the block joins, or of the new one.
				Vec3 origin{ 0 };
				Quat rotation{ 1, 0, 0, 0 };
				glm::ivec3 cell{ 0 };
				int axis = 1;

				if (target)
				{
					const auto data = simulation.objects().getBodyDataH(target->body);
					if (!data)
					{
						return;
					}
					origin = data->position;
					rotation = data->rotation;
					cell = rotorAxis ? target->cell : target->cell + target->face;
					axis = rotorAxis ? *rotorAxis : (target->face.x != 0 ? 0 : (target->face.y != 0 ? 1 : 2));
				}
				else
				{
					origin = glm::round((point + normal * (BLOCK_SIZE * Real(0.5))) / BLOCK_SIZE) * BLOCK_SIZE;
					origin.y = point.y + BLOCK_SIZE * Real(0.5);
				}

				const Vec3 center = origin + rotation * (Vec3(cell) * BLOCK_SIZE);
				const bool isFree = isWheel
					? isWheelSpaceFree(simulation, cell, axis, origin, rotation, rotorAxis.has_value())
					: center.y >= BLOCK_SIZE * Real(0.25) && creation.isSpaceFree(simulation, center);
				if (!isFree)
				{
					return;
				}

				if (!isPlacing)
				{
					ghost = isWheel ? &wheelPreviews[axis] : &cubePreview;
					ghostPosition = center;
					ghostRotation = rotation;
					return;
				}

				if (!target)
				{
					if (isWheel)
					{
						creation.addWheelPart(simulation, center, axis);
					}
					else
					{
						creation.addPart(simulation, center);
					}
				}
				else if (rotorAxis)
				{
					release(simulation);
					creation.replaceWithWheel(simulation, target->body, axis);
				}
				else if (isWheel)
				{
					creation.addWheel(simulation, target->body, cell, axis);
				}
				else if (tool == Tool::Block)
				{
					creation.addBlock(simulation, target->body, cell);
				}
				else
				{
					creation.addBearing(simulation, *target, tool == Tool::MotorBearing);
				}
			}

			void updateSpawning(Simulation& simulation, const Vec3& point, bool isPlacing)
			{
				constexpr Real QUARTER_TURN = Real(1.57079632679);

				Vec3 position = glm::round(point / BLOCK_SIZE) * BLOCK_SIZE;
				position.y = point.y;
				const Quat rotation = glm::angleAxis(QUARTER_TURN * static_cast<Real>(prefabTurns), Vec3(0, 1, 0));

				const Blueprint& blueprint = blueprints[prefabIndex];
				if (!creation.canSpawn(simulation, blueprint, position, rotation))
				{
					return;
				}
				if (isPlacing)
				{
					creation.spawn(simulation, blueprint, position, rotation);
					return;
				}
				ghost = &prefabPreviews[prefabIndex];
				ghostPosition = position;
				ghostRotation = rotation;
			}
		};
	}
}

int runGame(const LaunchConfig& launchConfig)
{
	Game::GameMode mode;
	return runApp(launchConfig, mode, "AGONY");
}