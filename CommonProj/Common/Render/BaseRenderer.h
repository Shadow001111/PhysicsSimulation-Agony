#pragma once

#include <cstddef>

namespace PS_AGONY_RENDER
{
	// Draws a scene into the framebuffer bound on entry, and leaves it bound.
	template<class FrameContext>
	class BaseRenderer
	{
	public:
		BaseRenderer() = default;
		virtual ~BaseRenderer() = default;
		BaseRenderer(const BaseRenderer&) = delete;
		BaseRenderer& operator=(const BaseRenderer&) = delete;

		virtual void init() = 0;
		virtual void render(const FrameContext& frame) = 0;

		[[nodiscard]] virtual size_t getMemoryUsage() const noexcept = 0;
	};
}
