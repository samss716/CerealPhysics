
#include <iostream>
#include <iomanip>
#include "collision/AABB.h"

#include "physics/PhysicsWorld.h"

int main()
{

    // Simulation settings
    const double fixedTimeStep = 1.0 / 120.0; // fixed physics timestep
    const double simulationDuration = 1.0;    // const double simulationDuration = 1.0;

    // create physics world
    PhysicsWorld world(Vector3(0.0, -9.81, 0.0));

    // Create a cereal piece
    world.addBody(0.02, Vector3(0.0, 5.0, 0.0)); // mass = 0.02 kg , start pos : 5 meters above origin
    world.addBody(0.02, Vector3(0.015, 5.0, 0.0));
    world.addBody(0.02, Vector3(0.10, 5.0, 0.0));

    // Give Body 0 an initial impulse toward Body 1
    world.getBody(0).applyImpulse(Vector3(0.02, 0.0, 0.0));

    // torque test: apply force away from center of mass
    Vector3 testForce(0.0, 0.0, 0.001);

    std::cout << "CerealPhysics initialized!\n";

    // run sim
    double elapsedTime = 0.0;

    while (elapsedTime < simulationDuration)
    {
        // apply force at a point away from the center of mass
        RigidBody &body = world.getBody(0);

        Vector3 applicationPoint = body.getPosition() + Vector3(0.01, 0.0, 0.0);
        body.applyForceAtPoint(testForce, applicationPoint);

        // advance physics simulation
        world.step(fixedTimeStep);
        elapsedTime += fixedTimeStep;
    }

    auto potentialCollisions = world.detectCollisions();
    auto confirmedCollisions = world.detectNarrowPhaseCollisions();

    // simulate one physics step
    //   world.step(fixedTimeStep);

    // detect overlapping bounding boxes broad phase
    //  auto potentialCollisions = world.detectCollisions();

    // narrow phase
    // auto confirmedCollisions = world.detectNarrowPhaseCollisions();

    std::cout << "\nNumber of bodies: " << world.getBodyCount() << "\n";
    std::cout << "Number of potential collisions: " << potentialCollisions.size() << "\n";
    std::cout << "Number of confirmed collisions: " << confirmedCollisions.size() << "\n";

    // print linear velocities of all bodies
    std::cout << "\nLinear velocities of all bodies:\n";
    for (std::size_t i = 0; i < world.getBodyCount(); ++i)
    {
        const Vector3 &velocity = world.getBody(i).getVelocity();

        std::cout << "Body " << i << ": "
                  << velocity.x << ", "
                  << velocity.y << ", "
                  << velocity.z << "\n";
    }

    // print angular velocity and orientation of all bodies
    const RigidBody &body = world.getBody(0);

    std::cout << "\nAngular velocity of all bodies:\n"
              << body.getAngularVelocity().x << ", "
              << body.getAngularVelocity().y << ", "
              << body.getAngularVelocity().z << "\n";

    std::cout << "Orientation quaternion of all bodies:\n"
              << body.getOrientation().w << ", "
              << body.getOrientation().x << ", "
              << body.getOrientation().y << ", "
              << body.getOrientation().z << "\n";

    return 0;
}