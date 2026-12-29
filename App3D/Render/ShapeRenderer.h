#pragma once
#include "Ecstasy/OpenGL/Shader.h"
#include "Ecstasy/OpenGL/ImmutableBuffer.h"
#include "Ecstasy/OpenGL/VertexArray.h"

#include <glm/glm.hpp>

#include <initializer_list>
#include <span>
#include <cstdint>

namespace PS_AGONY_RENDER
{
	using namespace Ecstasy::OpenGL;

	class ShapeRenderer
	{
	public:
		struct LightingUniforms
		{
			glm::vec3 direction{ 0.0f, 1.0f, 0.0f };
			float strength = 0.0f;
		};

		struct FrameUniforms
		{
			glm::mat4 view;
			glm::mat4 viewProjection;
			glm::vec2 projectionScale;
			glm::vec3 cameraRight;
			glm::vec3 cameraUp;
			LightingUniforms lighting;
			float nearPlane;
		};

		struct SphereInstanceData
		{
			float positionX, positionY, positionZ;
			float radius;
			float rotationX, rotationY, rotationZ, rotationW;
			uint32_t color;
			uint32_t id;
		};

		struct BoxInstanceData
		{
			float positionX, positionY, positionZ;
			float halfWidth, halfHeight, halfDepth;
			float rotationX, rotationY, rotationZ, rotationW;
			uint32_t color;
			uint32_t id;
		};

		struct CapsuleInstanceData
		{
			float positionX, positionY, positionZ;
			float radius;
			float rotationX, rotationY, rotationZ, rotationW;
			float halfLength;
			uint32_t color;
			uint32_t id;
		};

		struct PolyhedronVertex
		{
			float x, y, z;
		};

		// std430 layout in polyhedron.vert.
		struct PolyhedronInstanceData
		{
			float positionX, positionY, positionZ;
			float rotationX, rotationY, rotationZ, rotationW;
			uint32_t color;
			uint32_t id;
			uint32_t firstTriangle;
		};

		// std430 layout in polyhedron.frag.
		struct PolyhedronNormal
		{
			float x, y, z, w;
		};

		// Layout of glMultiDrawElementsIndirect.
		struct DrawElementsCommand
		{
			uint32_t count;
			uint32_t instanceCount;
			uint32_t firstIndex;
			int32_t baseVertex;
			uint32_t baseInstance;
		};

		struct SimplePointInstanceData
		{
			float positionX, positionY, positionZ;
			float radius;
			uint32_t color;
		};

		struct HollowCircleInstanceData
		{
			float positionX, positionY, positionZ;
			float outerRadius, innerRadius;
			uint32_t color;
		};

		struct LineVertex
		{
			float x, y, z;
			uint32_t color;
		};

		struct ConstraintIconInstanceData
		{
			float x, y, z;
			uint32_t color;     // Packed 0xRRGGBB.
			uint32_t iconIndex; // Constraint type.
		};

		struct FloatAABB
		{
			float minX, minY, minZ;
			float maxX, maxY, maxZ;
		};

		struct ShapeRenderResources
		{
			VertexArray vao;
			ImmutableBuffer instanceVbo;
			Shader shader;
		};

		struct OutlineRenderResources
		{
			VertexArray vao; // Empty.
			Shader shader;
		};
	public:
		// Render resources (GPU-side only; CPU-side instance data is owned by the caller).
		ShapeRenderResources sphereResources;
		ShapeRenderResources boxResources;
		ShapeRenderResources capsuleResources;
		ShapeRenderResources polyhedronResources; // instanceVbo holds the vertices.
		ImmutableBuffer polyhedronIndexBuffer;
		ImmutableBuffer polyhedronInstanceBuffer;
		ImmutableBuffer polyhedronCommandBuffer;
		ImmutableBuffer polyhedronNormalBuffer;
		ShapeRenderResources simplePointCircleResources;
		ShapeRenderResources hollowCircleResources;
		ShapeRenderResources lineResources;
		ShapeRenderResources constraintIconResources;
		ShapeRenderResources aabbResources;
		OutlineRenderResources outlineResources;
	public:
		void init();
		void initShaders();
		void initBuffers();

		void renderSphereShapes(std::span<const SphereInstanceData> instances, const FrameUniforms& frame);
		void renderBoxShapes(std::span<const BoxInstanceData> instances, const FrameUniforms& frame);
		void renderCapsuleShapes(std::span<const CapsuleInstanceData> instances, const FrameUniforms& frame);
		// One command and one instance per polyhedron.
		void renderPolyhedronShapes(
			std::span<const PolyhedronVertex> vertices,
			std::span<const uint16_t> indices,
			std::span<const PolyhedronInstanceData> instances,
			std::span<const DrawElementsCommand> commands,
			std::span<const PolyhedronNormal> normals,
			const FrameUniforms& frame
		);
		void renderSimplePointCircles(std::span<const SimplePointInstanceData> instances, const FrameUniforms& frame);
		void renderHollowCircleShapes(std::span<const HollowCircleInstanceData> instances, const FrameUniforms& frame);
		void renderAABBShapes(std::span<const FloatAABB> instances, const glm::vec3& color, const FrameUniforms& frame);
		// hiddenOpacity: opacity of the parts behind geometry.
		void renderLines(std::span<const LineVertex> vertices, const FrameUniforms& frame, float hiddenOpacity);
		// iconHalfSize: half of the icon side, in world units.
		void renderConstraintIcons(std::span<const ConstraintIconInstanceData> instances, const FrameUniforms& frame, float iconHalfSize);

		void renderOutlines(GLuint idTextureID, const glm::vec3& outlineColor);
	private:
		struct Attribute
		{
			int components;
			size_t offset;
			bool isInteger;
		};

		static void writeBuffer(ImmutableBuffer& buffer, const void* data, size_t size);

		// Attributes start at location 1. divisor 0 means per vertex data.
		static void upload(
			ShapeRenderResources& resources,
			const void* data,
			size_t count,
			size_t stride,
			uint32_t divisor,
			std::initializer_list<Attribute> attributes
		);
	};
}
