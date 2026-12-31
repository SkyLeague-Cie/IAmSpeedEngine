# A box that touches a wall slowly

`p.IAmSpeed.Box.FreeAfterWallTouch`, off by default. It must match on every simulating peer.

| Value | After a slow touch |
| --- | --- |
| 0 (default) | The box gets its push, and the wall also holds it until the forces of the next step are in. Any turn that presses the touching corner towards the wall is cancelled in that step. |
| 1 | The box gets its push and is free at once, as after a fast impact. |

## Why

The forces of a step are gathered before the contacts of the step before are dropped. A turn that
presses the corner towards the wall is then cancelled, but the wall does not give the push that goes
with it: the corner drifts off, and the next pushes never come. A box that turns against a wall loses
speed away from it each time a slow touch falls between two impacts. Fast impacts do not hold the
box, so a touch just under the impact threshold and one just over it had different results.

## Limits

- Only surfaces whose normal leans at most 0.3 from the horizontal (about 17 degrees) are walls here.
  Gravity presses a box on a floor or a ramp: those contacts are held as before.
- Where `p.IAmSpeed.Box.OlderAnswerOnBulges` keeps the older answer, nothing changes.
- A box that a constant force presses against a wall touches it again at each step.
