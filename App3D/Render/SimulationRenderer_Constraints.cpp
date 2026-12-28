#include "SimulationRenderer.h"
#include "SimulationRenderer_Internal.h"

#include "Common/Profiling/TracyProfiler.h"

namespace PS_AGONY_RENDER
{
	namespace
	{
		using LineVertices = std::vector<ShapeRenderer::LineVertex>;
		using IconInstances = std::vector<ShapeRenderer::ConstraintIconInstanceData>;

		// Half length of the drawn axis of hinges, sliders and motors, in world units.
		constexpr Real AXIS_HALF_LENGTH = Real(0.75);

		void pushLine(LineVertices& lines, const Vec3& first, const Vec3& second, uint32_t color)
		{
			lines.push_back({ static_cast<float>(first.x), static_cast<float>(first.y), static_cast<float>(first.z), color });
			lines.push_back({ static_cast<float>(second.x), static_cast<float>(second.y), static_cast<float>(second.z), color });
		}

		template<ConstraintType Type, class Viewer>
		void collect(
			const Viewer& viewer,
			IndexRange range,
			uint32_t color,
			const BodyTransformContext& transformContext,
			const CullFrustum& cull,
			LineVertices& lines,
			IconInstances* icons)
		{
			// Pivot joints are drawn from each body center to its anchor.
			constexpr bool isPivot = Type == ConstraintType::RevoluteJoint || Type == ConstraintType::SphericalJoint;
			constexpr bool hasAnchors = Type != ConstraintType::Motor;
			constexpr bool hasAxis = Type == ConstraintType::RevoluteJoint || Type == ConstraintType::PrismaticJoint || Type == ConstraintType::Motor;

			for (DenseIndex i = range.begin; i < range.end; i++)
			{
				const DensePair pair = viewer.bodyIndexPair[i];

				const BodyTransformSample bodyA = transformContext.sample(pair.a);
				const BodyTransformSample bodyB = transformContext.sample(pair.b);

				Vec3 worldA = bodyA.position;
				Vec3 worldB = bodyB.position;
				if constexpr (hasAnchors)
				{
					worldA += bodyA.rotation * viewer.localAnchorA[i];
					worldB += bodyB.rotation * viewer.localAnchorB[i];
				}
				const Vec3 middle = (worldA + worldB) * Real(0.5);

				Real radius = glm::distance(worldA, middle);
				if constexpr (isPivot)
				{
					radius = std::fmax(radius, std::fmax(glm::distance(bodyA.position, middle), glm::distance(bodyB.position, middle)));
				}
				if constexpr (hasAxis)
				{
					radius += AXIS_HALF_LENGTH;
				}
				if (!cull.overlapsSphere(middle, radius))
				{
					continue;
				}

				if constexpr (isPivot)
				{
					pushLine(lines, bodyA.position, worldA, color);
					pushLine(lines, bodyB.position, worldB, color);
				}
				pushLine(lines, worldA, worldB, color);

				if constexpr (hasAxis)
				{
					// Motors have no anchors: the axis is drawn through the driven body.
					const Vec3 origin = Type == ConstraintType::Motor ? worldB : worldA;
					const Vec3 halfAxis = bodyA.rotation * viewer.localAxisA[i] * AXIS_HALF_LENGTH;
					pushLine(lines, origin - halfAxis, origin + halfAxis, color);
				}

				if (icons)
				{
					icons->push_back({
						static_cast<float>(middle.x), static_cast<float>(middle.y), static_cast<float>(middle.z),
						color, static_cast<uint32_t>(Type)
						});
				}
			}
		}
	}

	void SimulationRenderer::renderConstraints(
		const Simulation& simulation,
		const BodyTransformContext& transformContext,
		const CullFrustum& cull,
		const ConstraintGroupColors& groupColors,
		float iconSize,
		float hiddenLineOpacity)
	{
		TRACY_SCOPE_N("Render constraints");

		const auto& springs = simulation.constraints().getSprings();
		const auto& revoluteJoints = simulation.constraints().getRevoluteJoints();
		const auto& prismaticJoints = simulation.constraints().getPrismaticJoints();
		const auto& motors = simulation.constraints().getMotors();
		const auto& sphericalJoints = simulation.constraints().getSphericalJoints();

		const size_t totalCount = springs.getCount() + revoluteJoints.getCount()
			+ prismaticJoints.getCount() + motors.getCount() + sphericalJoints.getCount();
		if (totalCount == 0)
		{
			return;
		}

		const IConstraintSystem& springSystem = simulation.getConstraintSystem(ConstraintType::Spring);
		const IConstraintSystem& revoluteSystem = simulation.getConstraintSystem(ConstraintType::RevoluteJoint);
		const IConstraintSystem& prismaticSystem = simulation.getConstraintSystem(ConstraintType::PrismaticJoint);
		const IConstraintSystem& motorSystem = simulation.getConstraintSystem(ConstraintType::Motor);
		const IConstraintSystem& sphericalSystem = simulation.getConstraintSystem(ConstraintType::SphericalJoint);

		lineVertexData.clear();
		constraintIconData.clear();

		IconInstances* icons = iconSize > 0.0f ? &constraintIconData : nullptr;

		for (size_t groupIndex = 0; groupIndex < groupColors.size(); groupIndex++)
		{
			const ConstraintGroup group = static_cast<ConstraintGroup>(groupIndex);
			const uint32_t color = groupColors[groupIndex];

			collect<ConstraintType::Spring>(springs, springSystem.range(group), color, transformContext, cull, lineVertexData, icons);
			collect<ConstraintType::RevoluteJoint>(revoluteJoints, revoluteSystem.range(group), color, transformContext, cull, lineVertexData, icons);
			collect<ConstraintType::PrismaticJoint>(prismaticJoints, prismaticSystem.range(group), color, transformContext, cull, lineVertexData, icons);
			collect<ConstraintType::Motor>(motors, motorSystem.range(group), color, transformContext, cull, lineVertexData, icons);
			collect<ConstraintType::SphericalJoint>(sphericalJoints, sphericalSystem.range(group), color, transformContext, cull, lineVertexData, icons);
		}

		shapeRenderer.renderLines(lineVertexData, frameUniforms, hiddenLineOpacity);
		shapeRenderer.renderConstraintIcons(constraintIconData, frameUniforms, iconSize * 0.5f);
	}
}
