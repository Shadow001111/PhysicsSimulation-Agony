#pragma once
#include "RenderOptions.h"

#include "Common/Render/RendererSlots.h"

#include "PS_AGONY3D/Types/Camera3D.h"

namespace PS_AGONY_RENDER
{
	struct FrameContext
	{
		const Simulation& simulation;
		Camera3D& camera;
		const RenderOptions& options;
		Real interpolationAlpha;
		GLuint idTexture;
	};

	using Renderer = BaseRenderer<FrameContext>;
	using RendererList = RendererSlots<FrameContext>;
}
