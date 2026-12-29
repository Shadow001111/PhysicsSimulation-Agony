#include "EditorBridge.h"

namespace PS_AGONY_EDITOR::Bridge
{
	bool isBodyValid(Simulation& simulation, Handle body)
	{
		return simulation.objects().isBodyValid(body);
	}

	std::optional<BodyData> getBodyInfo(Simulation& simulation, Handle body)
	{
		return simulation.objects().getBodyDataH(body);
	}

	std::optional<BodyFrame> getBodyFrame(Simulation& simulation, Handle body)
	{
		ObjectAPI& objects = simulation.objects();
		const DenseIndex index = objects.getBodyIndex(body);
		if (index == Handle::NULL_DENSE_INDEX)
		{
			return std::nullopt;
		}

		const BodySoAViewer bodies = objects.getBodies();
		BodyFrame frame;
		frame.center = bodies.com[index];
		frame.rotation = bodies.rotation[index];
		frame.localCenterOfMass = bodies.localCenterOfMass[index];
		frame.isStatic = bodies.invMass[index] == 0;
		return frame;
	}

	void setBodyPosition(Simulation& simulation, Handle body, Vec3 position)
	{
		simulation.objects().setBodyPosition(body, position);
	}

	void setBodyVelocity(Simulation& simulation, Handle body, Vec3 velocity)
	{
		simulation.objects().setBodyVelocity(body, velocity);
	}

	void setBodyAngularVelocity(Simulation& simulation, Handle body, Vec3 angularVelocity)
	{
		simulation.objects().setBodyAngularVelocity(body, angularVelocity);
	}

	void setBodyMass(Simulation& simulation, Handle body, Real mass)
	{
		simulation.objects().setBodyMass(body, mass);
	}

	void setBodyMassFromDensity(Simulation& simulation, Handle body, Real density)
	{
		simulation.objects().setBodyMassFromDensity(body, density);
	}

	void setBodyLocalCenterOfMass(Simulation& simulation, Handle body, Vec3 localCenterOfMass)
	{
		simulation.objects().setBodyLocalCenterOfMass(body, localCenterOfMass);
	}

	void recomputeBodyInertia(Simulation& simulation, Handle body)
	{
		simulation.objects().recomputeBodyInertia(body);
	}

	void destroyBody(Simulation& simulation, Handle body)
	{
		simulation.objects().destroyBody(body);
	}

	std::optional<Handle> createSphere(Simulation& simulation, const CreateParams::Sphere& params)
	{
		return simulation.objects().createSphereH(params);
	}

	std::optional<Handle> createBox(Simulation& simulation, const CreateParams::Box& params)
	{
		return simulation.objects().createBoxH(params);
	}

	std::optional<Handle> createPolyhedron(Simulation& simulation, const CreateParams::Polyhedron& params)
	{
		return simulation.objects().createPolyhedronH(params);
	}

	std::optional<Handle> createCapsule(Simulation& simulation, const CreateParams::Capsule& params)
	{
		return simulation.objects().createCapsuleH(params);
	}
}
