# Rover geometry and physical planning

The authored SDF is in ros2_ws/src/rrt_description/models/rrt_rover/model.sdf.
The model has a 0.30 × 0.22 × 0.08 m chassis, two 0.05 m radius driven wheels
at y = ±0.125 m, and a passive 0.025 m radius caster with swivel and rolling
joints. Total link mass is 2 kg. Each inertia tensor follows its box or
solid-cylinder dimensions and mass. The model frame is the driven axle's
ground projection, with positive X forward and positive Y left.

The chassis centre is x = -0.04 m, z = 0.105 m, giving 0.065 m chassis
clearance. Its farthest horizontal corner is (-0.19, ±0.11), giving
sqrt(0.19² + 0.11²) = 0.219544984 m. The footprint calculator also includes
each drive cylinder's enclosing sphere and the passive caster's full swivel
sweep. The chassis corner dominates the resulting conservative circle.

Physical planning adds the selected safety margin to that radius and converts
metres to logical units using 0.01 m per unit. Every C planner edge, endpoint,
and map boundary uses the resulting clearance. Polygon distance checks use
all boundary segments and interior containment, so concave footprints are
preserved. Gazebo receives the original obstacle geometry.

Robot motion tests verified stationarity, forward, reverse, both turn
directions, curved motion and stopping. Generated worlds add contact sensors
to copies of the authored robot description. Its geometry, joints and masses
remain those of the validated source model.

The initial package metadata still requires the project's actual maintainer
email and license before distribution.
