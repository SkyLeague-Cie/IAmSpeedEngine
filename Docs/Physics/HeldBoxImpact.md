# A sphere that strikes a box lying on the static world

`p.IAmSpeed.Box.WorldHoldsDuringSphereImpact` (0: off, 1: on). It must have the same value on every
machine that simulates the same bodies.

- **0.** The box is free during the impact. It takes speed from the sphere, sinks, and the static
  world stops it in a later answer. The sphere has already lost that speed.
- **1.** The static world holds the box while the sphere strikes it. The two contacts are solved
  together, so the sphere does not lose the speed of a box that cannot move away.

`Speed::Collision` in `HeldBodyImpact.h` holds the calculation, and `HeldBodyImpactTests.cpp` its unit
tests. The rule applies only to a box that rests on an exact flat face of the static world.

Not proven yet: a box carried by wheels, and why the sphere keeps about 5 cm/s too much after an
impact on an overturned box.
