# UAMC

UAMC is an autonomous RC car for marked, controlled courses. It targets the
full urban driving competition, from lane following and controlled stopping
through route following, parking and interactions with moving traffic.
Practice, simulation and replay support the same driving system. The target
platform is ROS 2 Jazzy, C++17 and Gazebo Harmonic.

Start with the [rewrite plan](docs/rewrite/README.md) for the intended vehicle,
cumulative delivery and evidence needed at each checkpoint. The
[ROS 2 workspace](ros2_ws/src/README.md) covers setup, and
[practice bringup](ros2_ws/src/uamc_bringup/README.md) gives the simulation and
replay commands. Increment implementation records live in
[docs/development](docs/development/): the
[Increment 2 architecture plan](docs/development/increment-2-architecture-plan.md),
the [operator Q&A decisions](docs/development/increment-2-qa.md) and the
[provisional target-architecture overview](docs/development/target-architecture-overview.md)
are the design inputs for the next delivery.

See the [development handoffs](docs/development/handoffs/README.md) for the
delivery history and the prompt for the next maintenance task.
