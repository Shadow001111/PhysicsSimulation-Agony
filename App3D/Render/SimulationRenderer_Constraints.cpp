#include "SimulationRenderer.h"
#include "SimulationRenderer_Internal.h"

#include "Common/Profiling/TracyProfiler.h"

namespace PS_AGONY_RENDER
{
	void SimulationRenderer::renderConstraints(
		const Simulation& simulation,
		const BodyTransformContext& transformContext,
		const CullFrustum& cull,
		const ConstraintGroupColors& groupColors,
		float iconSize)
	{
		TRACY_SCOPE_N("Render constraints");

		const auto& springs = simulation.constraints().getSprings();
		if (springs.getCount() == 0)
		{
			return;
		}

		const IConstraintSystem& springSystem = simulation.getConstraintSystem(ConstraintType::Spring);
		const bool drawIcons = iconSize > 0.0f;

		lineVertexData.clear();
		constraintIconData.clear();

		for (size_t groupIndex = 0; groupIndex < groupColors.size(); groupIndex++)
		{
			const IndexRange range = springSystem.range(static_cast<ConstraintGroup>(groupIndex));
			const uint32_t color = groupColors[groupIndex];

			for (DenseIndex spring = range.begin; spring < range.end; spring++)
			{
				const DensePair pair = springs.bodyIndexPair[spring];

				const BodyTransformSample bodyA = transformContext.sample(pair.a);
				const BodyTransformSample bodyB = transformContext.sample(pair.b);

				const Vec3 worldA = bodyA.position + bodyA.rotation * springs.localAnchorA[spring];
				const Vec3 worldB = bodyB.position + bodyB.rotation * springs.localAnchorB[spring];
				const Vec3 middle = (worldA + worldB) * Real(0.5);

				if (!cull.overlapsSphere(middle, glm::distance(worldA, middle)))
				{
					continue;
				}

				lineVertexData.push_back({ static_cast<float>(worldA.x), static_cast<float>(worldA.y), static_cast<float>(worldA.z), color });
				lineVertexData.push_back({ static_cast<float>(worldB.x), static_cast<float>(worldB.y), static_cast<float>(worldB.z), color });

				if (drawIcons)
				{
					constraintIconData.push_back({
						static_cast<float>(middle.x), static_cast<float>(middle.y), static_cast<float>(middle.z),
						color, static_cast<uint32_t>(ConstraintType::Spring)
						});
				}
			}
		}

		shapeRenderer.renderLines(lineVertexData, frameUniforms);
		shapeRenderer.renderConstraintIcons(constraintIconData, frameUniforms, iconSize * 0.5f);
	}
}
