#pragma once
#include "RenderOptions.h"

#include "Common/Render/RendererSlots.h"

#include "PS_AGONY2D/Types/Camera2D.h"

namespace PS_AGONY_RENDER
{
	struct FrameContext
	{
		const Simulation& simulation;
		Camera2D& camera;
		const RenderOptions& options;
		Real interpolationAlpha;
		GLuint idTexture;
	};

	using Renderer = BaseRenderer<FrameContext>;
	using RendererList = RendererSlots<FrameContext>;
}
