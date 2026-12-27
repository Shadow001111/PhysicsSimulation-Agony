#pragma once
#include "Editor.h"
#include "EditorBridge.h"
#include "Editor_Widgets.h"

#include "imgui.h"

#include <GLFW/glfw3.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>

namespace PS_AGONY_EDITOR
{
	namespace Internal
	{
		constexpr ImU32 SELECT_COLOR = IM_COL32(255, 220, 40, 255);
		constexpr ImU32 SELECT_FILL_COLOR = IM_COL32(255, 220, 40, 30);
		constexpr ImU32 GHOST_COLOR = IM_COL32(60, 255, 90, 255);
		constexpr ImU32 HINT_COLOR = IM_COL32(255, 255, 255, 200);
		constexpr ImU32 CONSTRAINT_COLOR = IM_COL32(80, 200, 255, 255);

		constexpr Real MIN_DRAG_PIXELS = 4; // Dead zone for box select and launch.

		constexpr Real LOOK_SENSITIVITY = Real(0.003);
		constexpr Real DOLLY_PER_NOTCH = Real(2);
		constexpr Real PAN_DISTANCE = Real(20);
		constexpr Real DISTANCE_FACTOR_PER_NOTCH = Real(1.1);
		constexpr Real HOLDER_ROTATION_PER_NOTCH = Real(0.15);
		constexpr Real MIN_HOLD_DISTANCE = Real(1);
		constexpr Real MAX_GROUND_DISTANCE = Real(500);
		constexpr Real FREE_PLACE_DISTANCE = Real(15);
		constexpr Real MIN_MASS = Real(0.001);

		constexpr Real NEW_SPHERE_RADIUS = Real(0.5);

		inline Quat fromEulerDegrees(const Vec3& degrees) noexcept
		{
			return Quat(glm::radians(degrees));
		}
	}

	using namespace Internal;
}
