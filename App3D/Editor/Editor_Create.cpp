#include "Editor_Internal.h"

#include <random>

namespace PS_AGONY_EDITOR
{
	// Points of the selected preset, 'shapeRadius' from the center.
	void Editor::buildPolyhedronVertices()
	{
		const Real radius = static_cast<Real>(shapeRadius);
		const Real golden = std::numbers::phi_v<Real>;
		std::vector<Vec3>& vertices = polyhedronVertices;
		vertices.clear();

		// All cyclic permutations of (0, +-a, +-b).
		const auto addRectangles = [&vertices](Real a, Real b)
			{
				for (const Real first : { -a, a })
				{
					for (const Real second : { -b, b })
					{
						vertices.emplace_back(Real(0), first, second);
						vertices.emplace_back(first, second, Real(0));
						vertices.emplace_back(second, Real(0), first);
					}
				}
			};

		switch (polyhedronPreset)
		{
		case PolyhedronPreset::Tetrahedron:
			vertices = { Vec3(1, 1, 1), Vec3(1, -1, -1), Vec3(-1, 1, -1), Vec3(-1, -1, 1) };
			break;
		case PolyhedronPreset::Octahedron:
			vertices = { Vec3(1, 0, 0), Vec3(-1, 0, 0), Vec3(0, 1, 0), Vec3(0, -1, 0), Vec3(0, 0, 1), Vec3(0, 0, -1) };
			break;
		case PolyhedronPreset::Dodecahedron:
			for (int i = 0; i < 8; i++)
			{
				vertices.emplace_back(Real((i & 1) ? 1 : -1), Real((i & 2) ? 1 : -1), Real((i & 4) ? 1 : -1));
			}
			addRectangles(Real(1) / golden, golden);
			break;
		case PolyhedronPreset::Icosahedron:
			addRectangles(Real(1), golden);
			break;
		case PolyhedronPreset::Prism:
			for (int i = 0; i < prismSides; i++)
			{
				const Real angle = Real(2) * std::numbers::pi_v<Real> * Real(i) / Real(prismSides);
				const Real x = radius * std::cos(angle);
				const Real z = radius * std::sin(angle);
				const Real halfHeight = static_cast<Real>(prismHeight) * Real(0.5);
				vertices.emplace_back(x, -halfHeight, z);
				vertices.emplace_back(x, halfHeight, z);
			}
			return;
		case PolyhedronPreset::RandomHull:
		{
			std::mt19937 generator(static_cast<uint32_t>(randomSeed));
			std::normal_distribution<float> distribution;
			for (int i = 0; i < randomPointCount; i++)
			{
				const float x = distribution(generator);
				const float y = distribution(generator);
				const float z = distribution(generator);
				vertices.emplace_back(x, y, z);
			}
			break;
		}
		}

		for (Vec3& vertex : vertices)
		{
			vertex = glm::normalize(vertex) * radius;
		}
	}

	// Resting on the hit surface, otherwise on the y = 0 plane, otherwise in front of the camera.
	Vec3 Editor::findPlacement(Simulation& simulation)
	{
		// Distance from the center to the surface of the new shape, against 'direction'.
		const auto reach = [this](const Vec3& direction) -> Real
			{
				if (createShape == CreateShape::Sphere)
				{
					return static_cast<Real>(shapeRadius);
				}
				const Mat3 axes = glm::mat3_cast(Quat(Vec3(createRotation[0], createRotation[1], createRotation[2])));
				if (createShape == CreateShape::Polyhedron)
				{
					Real distance = 0;
					for (const Vec3& vertex : polyhedronVertices)
					{
						distance = std::fmax(distance, -glm::dot(axes * vertex, direction));
					}
					return distance;
				}
				if (createShape == CreateShape::Capsule)
				{
					const Real halfLength = static_cast<Real>(capsuleLength) * Real(0.5);
					return std::fabs(glm::dot(axes[1], direction)) * halfLength + static_cast<Real>(shapeRadius);
				}
				Real distance = 0;
				for (int axis = 0; axis < 3; axis++)
				{
					distance += std::fabs(glm::dot(axes[axis], direction)) * static_cast<Real>(boxSize[axis]) * Real(0.5);
				}
				return distance;
			};

		if (const auto pick = Bridge::pickCollider(simulation, mouseRay))
		{
			return snap(pick->point + pick->normal * reach(pick->normal));
		}

		if (mouseRay.direction.y < 0)
		{
			const Real distance = -mouseRay.origin.y / mouseRay.direction.y;
			if (distance > 0 && distance < MAX_GROUND_DISTANCE)
			{
				return snap(mouseRay.origin + mouseRay.direction * distance + Vec3(0, reach(Vec3(0, 1, 0)), 0));
			}
		}

		return snap(mouseRay.origin + mouseRay.direction * FREE_PLACE_DISTANCE);
	}

	// Fills the shape params from the create settings and the ghost transform.
	void Editor::rebuildGhost()
	{
		sphereParams.base.position = ghostPosition;
		sphereParams.base.velocity = ghostVelocity;
		sphereParams.base.rotation = Quat(Vec3(createRotation[0], createRotation[1], createRotation[2]));
		sphereParams.base.angularVelocity = Vec3(createAngularVelocity[0], createAngularVelocity[1], createAngularVelocity[2]);
		sphereParams.base.mass = createStatic ? Real(0) : static_cast<Real>(createMass);
		sphereParams.base.materialIndex = static_cast<MaterialIndex>(std::max(materialIndex, 0));
		sphereParams.radius = shapeRadius;

		boxParams.base = sphereParams.base;
		boxParams.size = Vec3(boxSize[0], boxSize[1], boxSize[2]);

		polyhedronParams.base = sphereParams.base;
		polyhedronParams.localVertices = polyhedronVertices;

		capsuleParams.base = sphereParams.base;
		capsuleParams.length = capsuleLength;
		capsuleParams.radius = shapeRadius;
	}

	// Creates a body from the ghost params and selects it.
	void Editor::spawn(Simulation& simulation)
	{
		std::optional<Handle> body;
		switch (createShape)
		{
		case CreateShape::Sphere: body = Bridge::createSphere(simulation, sphereParams); break;
		case CreateShape::Box: body = Bridge::createBox(simulation, boxParams); break;
		case CreateShape::Polyhedron: body = Bridge::createPolyhedron(simulation, polyhedronParams); break;
		case CreateShape::Capsule: body = Bridge::createCapsule(simulation, capsuleParams); break;
		}
		if (!body)
		{
			setStatus("Creation failed.");
			return;
		}
		if (!isThrowMode || createStatic)
		{
			selected.clear();
			selected.push_back(*body);
		}
	}

	// A click spawns at the ghost, or in throw mode shoots from the camera towards the aim. Static bodies are not thrown.
	void Editor::updateCreate(Simulation& simulation, bool isOverUI)
	{
		const bool isThrowing = isThrowMode && !createStatic;

		isGhostVisible = !isOverUI && !isThrowing;

		buildPolyhedronVertices();
		if (isThrowing)
		{
			ghostPosition = viewCamera.position;
			ghostVelocity = mouseRay.direction * static_cast<Real>(throwSpeed);
		}
		else if (isGhostVisible)
		{
			ghostPosition = findPlacement(simulation);
			ghostVelocity = Vec3(0);
		}
		rebuildGhost();

		if (!isOverUI && ImGui::IsMouseClicked(0))
		{
			spawn(simulation);
		}
	}

	void Editor::renderPreview(PS_AGONY_RENDER::SimulationRenderer& renderer)
	{
		if (tool != Tool::Create || !isGhostVisible)
		{
			return;
		}
		switch (createShape)
		{
		case CreateShape::Sphere: renderer.renderObjectPreview(sphereParams); break;
		case CreateShape::Box: renderer.renderObjectPreview(boxParams); break;
		case CreateShape::Polyhedron: renderer.renderObjectPreview(polyhedronParams); break;
		case CreateShape::Capsule: renderer.renderObjectPreview(capsuleParams); break;
		}
	}

	void Editor::drawCreatePanel(Simulation& simulation)
	{
		int shapeIndex = static_cast<int>(createShape);
		if (ImGui::Combo("Shape", &shapeIndex, "Sphere\0Box\0Polyhedron\0Capsule\0"))
		{
			createShape = static_cast<CreateShape>(shapeIndex);
		}

		switch (createShape)
		{
		case CreateShape::Sphere:
			ImGui::DragFloat("Radius", &shapeRadius, 0.02f, 0.01f, 100.0f);
			break;
		case CreateShape::Box:
			ImGui::DragFloat3("Size", boxSize, 0.02f, 0.01f, 100.0f);
			break;
		case CreateShape::Capsule:
			ImGui::DragFloat("Radius", &shapeRadius, 0.02f, 0.01f, 100.0f);
			ImGui::DragFloat("Length", &capsuleLength, 0.02f, 0.0f, 100.0f);
			break;
		case CreateShape::Polyhedron:
		{
			int presetIndex = static_cast<int>(polyhedronPreset);
			if (ImGui::Combo("Preset", &presetIndex, "Tetrahedron\0Octahedron\0Dodecahedron\0Icosahedron\0Prism\0Random hull\0"))
			{
				polyhedronPreset = static_cast<PolyhedronPreset>(presetIndex);
			}
			ImGui::DragFloat("Radius", &shapeRadius, 0.02f, 0.01f, 100.0f);
			if (polyhedronPreset == PolyhedronPreset::Prism)
			{
				ImGui::SliderInt("Sides", &prismSides, 3, 32);
				ImGui::DragFloat("Height", &prismHeight, 0.02f, 0.01f, 100.0f);
			}
			else if (polyhedronPreset == PolyhedronPreset::RandomHull)
			{
				ImGui::SliderInt("Points", &randomPointCount, 4, 128);
				ImGui::InputInt("Seed", &randomSeed);
			}
			break;
		}
		}

		ImGui::Checkbox("Static", &createStatic);
		ImGui::BeginDisabled(createStatic);
		ImGui::DragFloat("Mass", &createMass, 0.1f, 0.001f, 1e6f);
		ImGui::EndDisabled();
		ImGui::DragFloat3("Rotation", createRotation, 0.02f);
		ImGui::DragFloat3("Angular velocity", createAngularVelocity, 0.05f);
		materialCombo(simulation, "Material", materialIndex);
		ImGui::BeginDisabled(createStatic);
		ImGui::Checkbox("Throw", &isThrowMode);
		ImGui::DragFloat("Throw speed", &throwSpeed, 0.5f, 0.0f, 500.0f);
		ImGui::EndDisabled();
		ImGui::TextDisabled(isThrowMode && !createStatic ? "Click to throw." : "Click to place.");
	}
}
