# How far a vehicle moves in a step

`p.IAmSpeed.Body.AdvanceAtEndOfStepVelocity`, off by default. It must match on every
simulating peer. Only vehicles use it; other bodies keep 0.

| Value | Movement in one step |
| --- | --- |
| 0 (default) | The mean of the velocities at the start and at the end of the step. This is the exact path under a constant force. |
| 1 | The velocity that the forces of the step give at its end, before the speed limit. A vehicle at its limit that still accelerates moves a little further than the limit allows, and keeps the limited velocity for the next step. |
| 2 | The same, and the vehicle turns at the angular velocity of the end of the step. |
| 3 | The same as 2, and a box that is already leaving what it touched no longer counts as resting on it. |

Some engines add the forces to the velocity first and move the body with the result. 1, 2 and 3
reproduce where such an engine puts the body.

## Method

The step has two parts, each under its own constant acceleration (`Speed::FStepArcs`). Without a
limit, the first fifth of the step gets six times the acceleration of the step, and the rest
gets a quarter of its opposite. The body ends the step where the end velocity would have
carried it, with the same end velocity as with 0.

- The velocity has no jump, inside the step or where one step ends and the next one starts,
  even when the forces change. A contact found just before or just after a boundary reads
  nearly the same velocity. A straight line at the end velocity, or one acceleration with a
  shifted velocity, reaches the same place but jumps at the boundary.
- The path stays on the side of the start velocity, at most about 8 % of (acceleration x step squared)
  from that straight line. A body that a strong push stops just above a surface can still touch it
  where the straight line would not. A shorter first part makes this rarer and the push stronger.
- Each part is a plain arc, so movement and continuous detection need no new equation. The
  place where the parts meet is one more place where the solver cuts the step.
- Within the step the velocity can pass its end value by a fifth of the change that the
  forces gave. The speed limit applies to the end value.

A vehicle whose box rests on something that does not move takes part only as far as its forces
lift it off: not at all when they press it down, fully from its own weight upward. A vehicle
that comes to rest in the first part keeps the plain acceleration for the rest.

A slow touch leaves a support that the next step still knows. With 1 and 2, a box that has
already bounced off and that a torque presses back is then taken for a resting one: this step
turns at the mean angular velocity, and the box can miss the touch it would have made. 3 also
reads the speed at which the point leaves. The box is free once this speed passes what the
push of the first part of the step can take back, and in proportion below it.

## Not covered

- An impact followed by the rest of the step gets the acceleration of that part, not of the
  step. Contact rules that compare a speed with the push of the step see a push six times
  larger in the first part, and a quarter of it, reversed, in the rest.
- With 2 and 3, the spin where the parts meet stays within the angular speed limit, so a body
  near that limit turns a little less.
- The prepared interval route ignores the setting.
