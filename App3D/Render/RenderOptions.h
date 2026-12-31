#pragma once
#include "ShapeRenderer.h"

#include "PS_AGONY3D/Simulation.h"

#include <array>
#include <cmath>
#include <cstdint>

namespace PS_AGONY_RENDER
{
	using namespace PS_AGONY3D;

	template<class T>
	using ConstraintGroupArray = std::array<T, size_t(ConstraintGroup::Unused)>;

	// Must match the framebuffer color attachment order.
	namespace RenderAttachments
	{
		inline constexpr GLuint COLOR_INDEX = 0;
		inline constexpr GLuint ID_INDEX = 1;
		inline constexpr GLenum COLOR_DRAW_BUFFER = GL_COLOR_ATTACHMENT0 + COLOR_INDEX;
	}

	struct RenderOptions
	{
		struct Bodies
		{
			// When false, body transforms snap to the current simulation state
			// instead of blending from the previous one via simRenderAlpha.
			// Use when the render rate matches the sim rate.
			bool interpolation = true;

			// Tint per body group, indexed by BodyGroup.
			std::array<glm::vec3, size_t(BodyGroup::Unused)> groupColors = []
				{
					std::array<glm::vec3, size_t(BodyGroup::Unused)> colors;
					colors[size_t(BodyGroup::Dynamic)] = { 1.0f, 1.0f, 1.0f };
					colors[size_t(BodyGroup::Static)] = { 0.2f, 0.4f, 1.0f };
					colors[size_t(BodyGroup::Sleeping)] = { 0.2f, 0.2f, 0.2f };
					return colors;
				}();

			bool boundRadius = false;
			glm::vec3 boundRadiusColor = { 1.0f, 0.8f, 0.0f };

			bool quietMask = false;
			glm::vec3 quietColor = { 0.3f, 1.0f, 0.3f };
		};

		struct Colliders
		{
			bool aabbs = false;

			bool outline = true;
			glm::vec3 outlineColor = { 0.0f, 0.0f, 0.0f };

			bool minExtent = false;
			bool maxExtent = false;
			glm::vec3 minExtentColor = { 1.0f, 0.8f, 0.0f };
			glm::vec3 maxExtentColor = { 1.0f, 0.8f, 0.0f };
		};

		struct BroadPhaseAABBs
		{
			std::array<bool, size_t(BvhTreeType::COUNT)> enabled{ false };
			std::array<glm::vec3, size_t(BvhTreeType::COUNT)> colors = {
				glm::vec3{ 0.0f, 1.0f, 0.0f },
				glm::vec3{ 0.2f, 0.4f, 1.0f },
				glm::vec3{ 0.2f, 0.2f, 0.2f }
			};
		};

		struct Constraints
		{
			// Constraint line and icon tint per constraint group.
			ConstraintGroupArray<glm::vec3> groupColors = []
				{
					ConstraintGroupArray<glm::vec3> colors;
					colors[size_t(ConstraintGroup::Inactive)] = { 0.2f, 0.4f, 1.0f };
					colors[size_t(ConstraintGroup::Sleeping)] = { 0.4f, 0.4f, 0.4f };
					colors[size_t(ConstraintGroup::Active)] = { 0.0f, 1.0f, 1.0f };
					return colors;
				}();

			// Draws an icon at the midpoint of every constraint.
			bool icons = false;

			// Constraint icon side length in world units.
			float iconSize = 0.5f;

			// Opacity of constraint line parts behind bodies.
			float hiddenLineOpacity = 0.25f;
		};

		struct Lighting
		{
			// World direction towards the light.
			glm::vec3 direction = { 0.4f, 1.0f, 0.3f };

			// How much the surface normal affects body color. 0 is flat.
			float strength = 0.8f;
		};

		Bodies bodies;
		Colliders colliders;
		BroadPhaseAABBs broadphaseAABBs;
		Constraints constraints;
		Lighting lighting;

		bool contactPoints = false;
	};

	inline uint32_t packColor(const glm::vec3& color) noexcept
	{
		const auto toByte = [](float value) -> uint32_t
			{
				return static_cast<uint32_t>(std::fmax(0.0f, std::fmin(1.0f, value)) * 255.0f + 0.5f);
			};
		return (toByte(color.x) << 16) | (toByte(color.y) << 8) | toByte(color.z);
	}
}
