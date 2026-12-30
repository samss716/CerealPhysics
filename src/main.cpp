
#include <iostream>
#include <iomanip>
#include "collision/AABB.h"

#include "physics/PhysicsWorld.h"

int main()
{

    // Simulation settings
    const double fixedTimeStep = 1.0 / 120.0; // fixed physics timestep

    // create physics world
    PhysicsWorld world(Vector3(0.0, 0.0, 0.0));

    // Create a cereal piece
    world.addBody(1.0, Vector3(-0.018, 0.0, 0.0));
    world.addBody(1.0, Vector3(0.000, 0.0, 0.0));
    world.addBody(1.0, Vector3(0.018, 0.0, 0.0));

    world.getBody(0).applyImpulse(Vector3(0.01, 0.000, 0.0));

    std::cout << "CerealPhysics initialized!\n";

    // Check collisions before simulation.
    auto initialPotential = world.detectCollisions();
    auto initialConfirmed = world.detectNarrowPhaseCollisions();

    std::cout << "\nInitial potential collisions: "
              << initialPotential.size() << '\n';

    std::cout << "Initial confirmed collisions: "
              << initialConfirmed.size() << '\n';

    // run sim
    world.step(fixedTimeStep);

    // Check collisions after simulation.
    auto potentialCollisions = world.detectCollisions();
    auto confirmedCollisions = world.detectNarrowPhaseCollisions();

    std::cout << "\nFinal potential collisions: "
              << potentialCollisions.size() << '\n';

    std::cout << "Final confirmed collisions: "
              << confirmedCollisions.size() << '\n';

    // print velocities and angular velocities of all bodies
    for (std::size_t i = 0; i < world.getBodyCount(); ++i)
    {
        const RigidBody &body = world.getBody(i);

        std::cout << "Body " << i << '\n';
        std::cout << "Position: "
                  << body.getPosition().x << ", "
                  << body.getPosition().y << ", "
                  << body.getPosition().z << '\n';

        std::cout << "Velocity: "
                  << body.getVelocity().x << ","
                  << body.getVelocity().y << ","
                  << body.getVelocity().z << '\n';

        std::cout << "Angular velocity: "
                  << body.getAngularVelocity().x << ", "
                  << body.getAngularVelocity().y << ", "
                  << body.getAngularVelocity().z << '\n';
    }
    return 0;
}