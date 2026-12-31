#pragma once

// Private helpers shared by the renderer translation units.

#include "FrameContext.h"

#include "PS_AGONY3D/Objects/AllObjectSoA.h"
#include "Ecstasy/Core/Portability.h"

#include <array>
#include <cstdint>

namespace PS_AGONY_RENDER
{
	using namespace PS_AGONY3D;

	inline constexpr Real RENDER_DISTANCE = Real(5000);

	[[nodiscard]] inline ShapeRenderer::FrameUniforms makeFrameUniforms(Camera3D& camera, const RenderOptions::Lighting& lighting)
	{
		const Mat4 view = camera.getViewMatrix();
		const Mat4 projection = camera.getProjectionMatrix();

		ShapeRenderer::FrameUniforms uniforms{};
		uniforms.view = glm::mat4(view);
		uniforms.viewProjection = glm::mat4(projection * view);
		uniforms.projectionScale = glm::vec2(projection[0][0], projection[1][1]);
		uniforms.cameraRight = glm::vec3(camera.getRight());
		uniforms.cameraUp = glm::vec3(camera.getUp());
		uniforms.nearPlane = static_cast<float>(camera.nearPlane);
		uniforms.lighting = {
			glm::dot(lighting.direction, lighting.direction) > 0.0f ? glm::normalize(lighting.direction) : glm::vec3(0.0f, 1.0f, 0.0f),
			lighting.strength
		};
		return uniforms;
	}

	[[nodiscard]] inline uint32_t idToHexColor(uint32_t value) noexcept
	{
		value ^= value >> 16;
		value *= 0x7feb352dU;
		value ^= value >> 15;
		value *= 0x846ca68bU;
		value ^= value >> 16;
		return value & 0xFFFFFF;
	}

	struct CullFrustum
	{
		std::array<Plane, 6> planes;

		[[nodiscard]] bool overlapsSphere(const Vec3& center, Real radius) const noexcept
		{
			for (const Plane& plane : planes)
			{
				if (glm::dot(Vec3(plane), center) + plane.w < -radius)
				{
					return false;
				}
			}
			return true;
		}
	};

	struct BodyTransformSample
	{
		Vec3 position; // World center of mass.
		Quat rotation;
	};

	// Resolves a body's render transform. Built once per frame.
	// With interpolate == false the lerp is skipped.
	struct BodyTransformContext
	{
		const Vec3* ECSTASY_RESTRICT oldPosition;
		const Quat* ECSTASY_RESTRICT oldRotation;

		const Vec3* ECSTASY_RESTRICT position;
		const Quat* ECSTASY_RESTRICT rotation;

		Real alpha;
		bool interpolate;

		[[nodiscard]] static BodyTransformContext make(const BodySoAViewer& bodies, Real alpha, bool interpolate) noexcept
		{
			return BodyTransformContext{
				bodies.renderOldCom, bodies.renderOldRotation,
				bodies.com, bodies.rotation,
				alpha, interpolate
			};
		}

		[[nodiscard]] __forceinline BodyTransformSample sample(DenseIndex bodyIndex) const noexcept
		{
			if (!interpolate)
			{
				return { position[bodyIndex], rotation[bodyIndex] };
			}

			const Quat previous = oldRotation[bodyIndex];
			const Quat current = rotation[bodyIndex];
			// Shortest path.
			const Real sign = glm::dot(previous, current) < 0 ? Real(-1) : Real(1);

			return {
				glm::mix(oldPosition[bodyIndex], position[bodyIndex], alpha),
				glm::normalize(previous * (Real(1) - alpha) + current * (sign * alpha))
			};
		}
	};

	struct ColliderPlacement
	{
		Vec3 position;
		Quat rotation;
		DenseIndex shapeIndex;
	};

	// Resolves a collider's world transform from its body's render transform.
	struct ColliderPlacer
	{
		const BodyTransformContext& transform;

		const DenseIndex* ECSTASY_RESTRICT bodyIndex;
		const DenseIndex* ECSTASY_RESTRICT shapeIndex;
		const Vec3* ECSTASY_RESTRICT comOffset;
		const Quat* ECSTASY_RESTRICT localRotation;

		[[nodiscard]] static ColliderPlacer make(const ColliderSoAViewer& colliders, const BodyTransformContext& transform) noexcept
		{
			return ColliderPlacer{
				transform,
				colliders.bodyIndex, colliders.shapeIndex,
				colliders.comOffset, colliders.localRotation
			};
		}

		[[nodiscard]] __forceinline ColliderPlacement place(DenseIndex colliderIndex) const noexcept
		{
			const BodyTransformSample sample = transform.sample(bodyIndex[colliderIndex]);

			return {
				sample.position + sample.rotation * comOffset[colliderIndex],
				sample.rotation * localRotation[colliderIndex],
				shapeIndex[colliderIndex]
			};
		}
	};
}
