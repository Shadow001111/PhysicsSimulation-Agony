#pragma once
#include "Common/Types/FloatingPoint.h"

#include <glm/vec4.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <array>
#include <cmath>

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	using Plane = glm::vec<4, Real>; // Normal and offset.

	// Right handed, Y up. Projection is reversed-Z with an infinite far plane, depth range [0, 1].
	class Camera3D
	{
	public:
		static constexpr Real MAX_PITCH = Real(1.55);

		Vec3 position{ 0, 0, 0 };
		Real yaw{ 0 };
		Real pitch{ 0 };
		Real verticalFieldOfView{ Real(1.0) };
		Real aspectRatio{ 1 };
		Real nearPlane{ Real(0.1) };

		[[nodiscard]] Vec3 getForward() const noexcept
		{
			return Vec3(-std::sin(yaw) * std::cos(pitch), std::sin(pitch), -std::cos(yaw) * std::cos(pitch));
		}

		[[nodiscard]] Vec3 getRight() const noexcept
		{
			return Vec3(std::cos(yaw), Real(0), -std::sin(yaw));
		}

		[[nodiscard]] Vec3 getUp() const noexcept
		{
			return glm::cross(getRight(), getForward());
		}

		void rotate(Real deltaYaw, Real deltaPitch) noexcept
		{
			yaw += deltaYaw;
			pitch = std::clamp(pitch + deltaPitch, -MAX_PITCH, MAX_PITCH);
		}

		// Components are (right, up, forward).
		[[nodiscard]] Vec3 localToWorldDirection(const Vec3& local) const noexcept
		{
			return getRight() * local.x + getUp() * local.y + getForward() * local.z;
		}

		[[nodiscard]] Vec3 worldToLocalDirection(const Vec3& world) const noexcept
		{
			return Vec3(glm::dot(world, getRight()), glm::dot(world, getUp()), glm::dot(world, getForward()));
		}

		// Half size of the view plane at unit distance.
		[[nodiscard]] Vec2 getHalfExtentsAtUnitDistance() const noexcept
		{
			const Real halfHeight = std::tan(verticalFieldOfView * Real(0.5));
			return Vec2(halfHeight * aspectRatio, halfHeight);
		}

		// Direction through a point in NDC space. Its forward component is 1.
		[[nodiscard]] Vec3 screenToWorldDirection(const Vec2& screenPoint) const noexcept
		{
			const Vec2 halfExtents = getHalfExtentsAtUnitDistance();
			return localToWorldDirection(Vec3(screenPoint.x * halfExtents.x, screenPoint.y * halfExtents.y, Real(1)));
		}

		[[nodiscard]] Mat4 getViewMatrix() const noexcept
		{
			return glm::lookAt(position, position + getForward(), Vec3(0, 1, 0));
		}

		[[nodiscard]] Mat4 getProjectionMatrix() const noexcept
		{
			const Vec2 halfExtents = getHalfExtentsAtUnitDistance();

			Mat4 projection(Real(0));
			projection[0][0] = Real(1) / halfExtents.x;
			projection[1][1] = Real(1) / halfExtents.y;
			projection[2][3] = Real(-1);
			projection[3][2] = nearPlane;
			return projection;
		}

		// Inward planes (normal, offset) of the volume behind an NDC rectangle, up to maxDistance.
		[[nodiscard]] std::array<Plane, 6> getFrustumPlanes(const Vec2& screenMin, const Vec2& screenMax, Real maxDistance) const noexcept
		{
			const Vec3 forward = getForward();
			const Vec3 right = getRight();
			const Vec3 up = getUp();
			const Vec2 halfExtents = getHalfExtentsAtUnitDistance();

			const auto planeThrough = [](const Vec3& normal, const Vec3& point)
			{
				const Vec3 unitNormal = glm::normalize(normal);
				return Plane(unitNormal, -glm::dot(unitNormal, point));
			};

			return {
				planeThrough(glm::cross(forward + right * (screenMin.x * halfExtents.x), up), position),
				planeThrough(glm::cross(up, forward + right * (screenMax.x * halfExtents.x)), position),
				planeThrough(glm::cross(right, forward + up * (screenMin.y * halfExtents.y)), position),
				planeThrough(glm::cross(forward + up * (screenMax.y * halfExtents.y), right), position),
				planeThrough(forward, position + forward * nearPlane),
				planeThrough(-forward, position + forward * maxDistance)
			};
		}
	};
}
