#include "ShapeRenderer.h"

#include "Common/Profiling/Profiler.h"

#include <cstddef>
#include <vector>

namespace PS_AGONY_RENDER
{
	namespace
	{
		void createBodyShader(Shader& shader, const char* vertexPath, const char* fragmentPath)
		{
			std::vector<Shader::ShaderSource> sources = {
				{ GL_VERTEX_SHADER, vertexPath },
				{ GL_FRAGMENT_SHADER, fragmentPath },
				{ GL_FRAGMENT_SHADER, "res/Shaders/Bodies/lighting.frag" }
			};
			shader.create(sources);
		}

		void setLightingUniforms(Shader& shader, const ShapeRenderer::LightingUniforms& lighting)
		{
			shader.setVec3("lightDirection", lighting.direction.x, lighting.direction.y, lighting.direction.z);
			shader.setFloat("lightingStrength", lighting.strength);
		}

		void createShader(Shader& shader, const char* vertexPath, const char* fragmentPath)
		{
			std::vector<Shader::ShaderSource> sources = {
				{ GL_VERTEX_SHADER, vertexPath },
				{ GL_FRAGMENT_SHADER, fragmentPath }
			};
			shader.create(sources);
		}

		void useBillboardShader(Shader& shader, const ShapeRenderer::FrameUniforms& frame)
		{
			shader.use();
			shader.setMat4("viewProjectionMatrix", frame.viewProjection);
			shader.setVec3("cameraRight", frame.cameraRight.x, frame.cameraRight.y, frame.cameraRight.z);
			shader.setVec3("cameraUp", frame.cameraUp.x, frame.cameraUp.y, frame.cameraUp.z);
		}
	}

	void ShapeRenderer::init()
	{
		PROFILE_SCOPE_N("ShapeRenderer init");

		initShaders();
		initBuffers();
	}

	void ShapeRenderer::initShaders()
	{
		createBodyShader(sphereResources.shader, "res/Shaders/Bodies/sphere.vert", "res/Shaders/Bodies/sphere.frag");
		createBodyShader(boxResources.shader, "res/Shaders/Bodies/box.vert", "res/Shaders/Bodies/box.frag");
		createBodyShader(capsuleResources.shader, "res/Shaders/Bodies/capsule.vert", "res/Shaders/Bodies/capsule.frag");
		createBodyShader(polyhedronResources.shader, "res/Shaders/Bodies/polyhedron.vert", "res/Shaders/Bodies/polyhedron.frag");
		createShader(simplePointCircleResources.shader, "res/Shaders/Circles/circle_simple.vert", "res/Shaders/Circles/circle.frag");
		createShader(hollowCircleResources.shader, "res/Shaders/Circles/hollow_circle.vert", "res/Shaders/Circles/hollow_circle.frag");
		createShader(aabbResources.shader, "res/Shaders/aabb.vert", "res/Shaders/aabb.frag");
		createShader(lineResources.shader, "res/Shaders/line.vert", "res/Shaders/line.frag");
		createShader(outlineResources.shader, "res/Shaders/outline.vert", "res/Shaders/outline.frag");

		std::vector<Shader::ShaderSource> iconSources = {
			{ GL_VERTEX_SHADER, "res/Shaders/constraint_icon.vert" },
			{ GL_FRAGMENT_SHADER, "res/Shaders/constraint_icon.frag" },
			{ GL_FRAGMENT_SHADER, "res/Shaders/constraint_icon_shapes.frag" }
		};
		constraintIconResources.shader.create(iconSources);
	}

	// Quads are generated from gl_VertexID, instance buffers are grown on first use.
	void ShapeRenderer::initBuffers()
	{
		sphereResources.vao.create();
		boxResources.vao.create();
		capsuleResources.vao.create();
		polyhedronResources.vao.create();
		simplePointCircleResources.vao.create();
		hollowCircleResources.vao.create();
		lineResources.vao.create();
		constraintIconResources.vao.create();
		aabbResources.vao.create();
		outlineResources.vao.create();
	}

	void ShapeRenderer::upload(
		ShapeRenderResources& resources,
		const void* data,
		size_t count,
		size_t stride,
		uint32_t divisor,
		std::initializer_list<Attribute> attributes
	)
	{
		auto& vao = resources.vao;
		auto& instanceVbo = resources.instanceVbo;

		const size_t neededCapacity = count * stride;
		if (neededCapacity > instanceVbo.getCapacity())
		{
			instanceVbo.create();
			instanceVbo.allocateStorage(neededCapacity + (neededCapacity >> 1), GL_DYNAMIC_STORAGE_BIT);

			vao.bindVertexBuffer(1, instanceVbo.getID(), 0, stride);

			uint32_t location = 1;
			for (const Attribute& attribute : attributes)
			{
				vao.enableAttribute(location);
				if (attribute.isInteger)
				{
					vao.setIntAttribute(location, attribute.components, attribute.offset, 1);
				}
				else
				{
					vao.setFloatAttribute(location, attribute.components, attribute.offset, 1);
				}
				vao.setAttributeDivisor(location, divisor);
				location++;
			}
		}

		instanceVbo.write(data, neededCapacity);
	}

	void ShapeRenderer::renderSphereShapes(std::span<const SphereInstanceData> instances, const FrameUniforms& frame)
	{
		PROFILE_SCOPE_N("Render sphere shapes");

		if (instances.empty())
		{
			return;
		}

		upload(sphereResources, instances.data(), instances.size(), sizeof(SphereInstanceData), 1, {
			{ 4, offsetof(SphereInstanceData, positionX), false },
			{ 4, offsetof(SphereInstanceData, rotationX), false },
			{ 1, offsetof(SphereInstanceData, color), true },
			{ 1, offsetof(SphereInstanceData, id), true }
			});

		Shader& shader = sphereResources.shader;
		shader.use();
		shader.setMat4("view", frame.view);
		shader.setVec2("projectionScale", frame.projectionScale.x, frame.projectionScale.y);
		shader.setFloat("nearPlane", frame.nearPlane);
		setLightingUniforms(shader, frame.lighting);

		sphereResources.vao.bind();
		glDrawArraysInstanced(GL_TRIANGLE_STRIP, 0, 4, static_cast<GLsizei>(instances.size()));
	}

	void ShapeRenderer::renderBoxShapes(std::span<const BoxInstanceData> instances, const FrameUniforms& frame)
	{
		PROFILE_SCOPE_N("Render box shapes");

		if (instances.empty())
		{
			return;
		}

		upload(boxResources, instances.data(), instances.size(), sizeof(BoxInstanceData), 1, {
			{ 3, offsetof(BoxInstanceData, positionX), false },
			{ 3, offsetof(BoxInstanceData, halfWidth), false },
			{ 4, offsetof(BoxInstanceData, rotationX), false },
			{ 1, offsetof(BoxInstanceData, color), true },
			{ 1, offsetof(BoxInstanceData, id), true }
			});

		Shader& shader = boxResources.shader;
		shader.use();
		shader.setMat4("viewProjectionMatrix", frame.viewProjection);
		setLightingUniforms(shader, frame.lighting);

		boxResources.vao.bind();
		glDrawArraysInstanced(GL_TRIANGLES, 0, 36, static_cast<GLsizei>(instances.size()));
	}

	void ShapeRenderer::renderCapsuleShapes(std::span<const CapsuleInstanceData> instances, const FrameUniforms& frame)
	{
		PROFILE_SCOPE_N("Render capsule shapes");

		if (instances.empty())
		{
			return;
		}

		upload(capsuleResources, instances.data(), instances.size(), sizeof(CapsuleInstanceData), 1, {
			{ 4, offsetof(CapsuleInstanceData, positionX), false },
			{ 4, offsetof(CapsuleInstanceData, rotationX), false },
			{ 1, offsetof(CapsuleInstanceData, halfLength), false },
			{ 1, offsetof(CapsuleInstanceData, color), true },
			{ 1, offsetof(CapsuleInstanceData, id), true }
			});

		Shader& shader = capsuleResources.shader;
		shader.use();
		shader.setMat4("view", frame.view);
		shader.setVec2("projectionScale", frame.projectionScale.x, frame.projectionScale.y);
		shader.setFloat("nearPlane", frame.nearPlane);
		setLightingUniforms(shader, frame.lighting);

		capsuleResources.vao.bind();
		glDrawArraysInstanced(GL_TRIANGLE_STRIP, 0, 4, static_cast<GLsizei>(instances.size()));
	}

	void ShapeRenderer::writeBuffer(ImmutableBuffer& buffer, const void* data, size_t size)
	{
		if (size > buffer.getCapacity())
		{
			buffer.create();
			buffer.allocateStorage(size + (size >> 1), GL_DYNAMIC_STORAGE_BIT);
		}
		buffer.write(data, size);
	}

	void ShapeRenderer::renderPolyhedronShapes(
		std::span<const PolyhedronVertex> vertices,
		std::span<const uint16_t> indices,
		std::span<const PolyhedronInstanceData> instances,
		std::span<const DrawElementsCommand> commands,
		std::span<const PolyhedronNormal> normals,
		const FrameUniforms& frame
	)
	{
		PROFILE_SCOPE_N("Render polyhedron shapes");

		if (commands.empty())
		{
			return;
		}

		upload(polyhedronResources, vertices.data(), vertices.size(), sizeof(PolyhedronVertex), 0, {
			{ 3, offsetof(PolyhedronVertex, x), false }
			});
		writeBuffer(polyhedronIndexBuffer, indices.data(), indices.size_bytes());
		writeBuffer(polyhedronInstanceBuffer, instances.data(), instances.size_bytes());
		writeBuffer(polyhedronCommandBuffer, commands.data(), commands.size_bytes());
		writeBuffer(polyhedronNormalBuffer, normals.data(), normals.size_bytes());

		Shader& shader = polyhedronResources.shader;
		shader.use();
		shader.setMat4("viewProjectionMatrix", frame.viewProjection);
		setLightingUniforms(shader, frame.lighting);

		polyhedronResources.vao.bind();
		glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, polyhedronIndexBuffer.getID());
		glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, polyhedronInstanceBuffer.getID());
		glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, polyhedronNormalBuffer.getID());
		glBindBuffer(GL_DRAW_INDIRECT_BUFFER, polyhedronCommandBuffer.getID());
		glMultiDrawElementsIndirect(GL_TRIANGLES, GL_UNSIGNED_SHORT, nullptr, static_cast<GLsizei>(commands.size()), 0);
		glBindBuffer(GL_DRAW_INDIRECT_BUFFER, 0);
	}

	void ShapeRenderer::renderSimplePointCircles(std::span<const SimplePointInstanceData> instances, const FrameUniforms& frame)
	{
		PROFILE_SCOPE_N("Render simple point circles");

		if (instances.empty())
		{
			return;
		}

		upload(simplePointCircleResources, instances.data(), instances.size(), sizeof(SimplePointInstanceData), 1, {
			{ 3, offsetof(SimplePointInstanceData, positionX), false },
			{ 1, offsetof(SimplePointInstanceData, radius), false },
			{ 1, offsetof(SimplePointInstanceData, color), true }
			});

		useBillboardShader(simplePointCircleResources.shader, frame);
		simplePointCircleResources.vao.bind();
		glDrawArraysInstanced(GL_TRIANGLE_STRIP, 0, 4, static_cast<GLsizei>(instances.size()));
	}

	void ShapeRenderer::renderHollowCircleShapes(std::span<const HollowCircleInstanceData> instances, const FrameUniforms& frame)
	{
		PROFILE_SCOPE_N("Render hollow circles");

		if (instances.empty())
		{
			return;
		}

		upload(hollowCircleResources, instances.data(), instances.size(), sizeof(HollowCircleInstanceData), 1, {
			{ 3, offsetof(HollowCircleInstanceData, positionX), false },
			{ 2, offsetof(HollowCircleInstanceData, outerRadius), false },
			{ 1, offsetof(HollowCircleInstanceData, color), true }
			});

		useBillboardShader(hollowCircleResources.shader, frame);
		hollowCircleResources.vao.bind();
		glDrawArraysInstanced(GL_TRIANGLE_STRIP, 0, 4, static_cast<GLsizei>(instances.size()));
	}

	void ShapeRenderer::renderAABBShapes(std::span<const FloatAABB> instances, const glm::vec3& color, const FrameUniforms& frame)
	{
		PROFILE_SCOPE_N("Render AABB shapes");

		if (instances.empty())
		{
			return;
		}

		upload(aabbResources, instances.data(), instances.size(), sizeof(FloatAABB), 1, {
			{ 3, offsetof(FloatAABB, minX), false },
			{ 3, offsetof(FloatAABB, maxX), false }
			});

		aabbResources.shader.use();
		aabbResources.shader.setMat4("viewProjectionMatrix", frame.viewProjection);
		aabbResources.shader.setVec3("color", color.x, color.y, color.z);

		aabbResources.vao.bind();
		glDrawArraysInstanced(GL_LINES, 0, 24, static_cast<GLsizei>(instances.size()));
	}

	void ShapeRenderer::renderLines(std::span<const LineVertex> vertices, const FrameUniforms& frame, float hiddenOpacity)
	{
		PROFILE_SCOPE_N("Render lines");

		if (vertices.empty())
		{
			return;
		}

		upload(lineResources, vertices.data(), vertices.size(), sizeof(LineVertex), 0, {
			{ 3, offsetof(LineVertex, x), false },
			{ 1, offsetof(LineVertex, color), true }
			});

		lineResources.shader.use();
		lineResources.shader.setMat4("viewProjectionMatrix", frame.viewProjection);

		lineResources.vao.bind();
		const GLsizei vertexCount = static_cast<GLsizei>(vertices.size());

		// Whole lines faded first, then the visible parts opaque on top.
		if (hiddenOpacity > 0.0f)
		{
			// Color attachment only, integer attachments cannot blend.
			constexpr GLuint colorBuffer = 0;
			const GLboolean wasBlending = glIsEnabledi(GL_BLEND, colorBuffer);
			GLint sourceColor, destinationColor, sourceAlpha, destinationAlpha;
			glGetIntegerv(GL_BLEND_SRC_RGB, &sourceColor);
			glGetIntegerv(GL_BLEND_DST_RGB, &destinationColor);
			glGetIntegerv(GL_BLEND_SRC_ALPHA, &sourceAlpha);
			glGetIntegerv(GL_BLEND_DST_ALPHA, &destinationAlpha);

			glEnablei(GL_BLEND, colorBuffer);
			glBlendColor(0.0f, 0.0f, 0.0f, hiddenOpacity);
			glBlendFunc(GL_CONSTANT_ALPHA, GL_ONE_MINUS_CONSTANT_ALPHA);
			glDrawArrays(GL_LINES, 0, vertexCount);

			glBlendFuncSeparate(sourceColor, destinationColor, sourceAlpha, destinationAlpha);
			if (!wasBlending)
			{
				glDisablei(GL_BLEND, colorBuffer);
			}
		}

		glEnable(GL_DEPTH_TEST);
		glDrawArrays(GL_LINES, 0, vertexCount);
		glDisable(GL_DEPTH_TEST);
	}

	void ShapeRenderer::renderConstraintIcons(std::span<const ConstraintIconInstanceData> instances, const FrameUniforms& frame, float iconHalfSize)
	{
		PROFILE_SCOPE_N("Render constraint icons");

		if (instances.empty())
		{
			return;
		}

		upload(constraintIconResources, instances.data(), instances.size(), sizeof(ConstraintIconInstanceData), 1, {
			{ 3, offsetof(ConstraintIconInstanceData, x), false },
			{ 1, offsetof(ConstraintIconInstanceData, color), true },
			{ 1, offsetof(ConstraintIconInstanceData, iconIndex), true }
			});

		useBillboardShader(constraintIconResources.shader, frame);
		constraintIconResources.shader.setFloat("iconHalfSize", iconHalfSize);

		constraintIconResources.vao.bind();
		glDrawArraysInstanced(GL_TRIANGLE_STRIP, 0, 4, static_cast<GLsizei>(instances.size()));
	}

	void ShapeRenderer::renderOutlines(GLuint idTextureID, const glm::vec3& outlineColor)
	{
		PROFILE_SCOPE_N("Render outlines");

		outlineResources.shader.use();
		outlineResources.shader.setVec3("outlineColor", outlineColor.x, outlineColor.y, outlineColor.z);
		outlineResources.shader.setInt("idTexture", 0);

		glActiveTexture(GL_TEXTURE0);
		glBindTexture(GL_TEXTURE_2D, idTextureID);

		outlineResources.vao.bind();
		glDrawArrays(GL_TRIANGLES, 0, 3);
	}
}
