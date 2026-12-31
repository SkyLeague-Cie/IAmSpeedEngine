# How far a vehicle moves in a step

`p.IAmSpeed.Body.AdvanceAtEndOfStepVelocity`, off by default. It must match on every
simulating peer. 1 and 2 move vehicles only, 3 also moves
spheres; other bodies keep 0.

| Value | Movement in one step |
| --- | --- |
| 0 (default) | The mean of the velocities at the start and at the end of the step. This is the exact path under a constant force. |
| 1 | The velocity that the forces of the step give at its end, before the speed limit. A vehicle at its limit that still accelerates moves a little further than the limit allows, and keeps the limited velocity for the next step. |
| 2 | The same, and the vehicle turns at the angular velocity of the end of the step. |
| 3 | The same as 2, and a body made of spheres moves the same way until it touches something. |

Some engines add the forces to the velocity first and move the body with the result. 1 and 2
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
- Two bodies that meet within the step read the velocity and the push that a step in one part
  has at that time. What the parts add is set aside for the contact, then given back.

A vehicle whose box touches something that does not move takes part only as far as its forces take
it off: not at all when they press it down, fully from the push of its own weight upward. This
includes a face that lies on the floor without any impact, which the exact support law holds.
There the speed at which the face leaves the floor counts as well. After an impact it does not:
a vehicle that drags one end on the floor while a strong torque presses it down bounces at each
step, and recorded motions are closer with one acceleration there. A step that no vehicle takes
part in is the same as with 0, to the last bit. A vehicle that comes to rest in the first part
keeps the plain acceleration for the rest.

## Spheres

With 1 and 2 a sphere keeps 0. In free flight a vehicle then moves away from a sphere by half of
(gravity x step squared) in each step, compared with an engine that moves both the other way.
This adds up to about a centimetre in a third of a second at 120 steps a second, enough for the
wheels of a vehicle to miss a sphere, or to touch it for one step instead of two. 3 removes this drift.

The choice reads only the state of the step, not the contact of the step before, which a replay
after a network correction does not have. A support has already taken its share out of the
acceleration, so a sphere that rests has nothing to share out. A sphere that meets something leaves the two parts before the contact is answered: the response and the rest of the
step have the plain velocity and the plain acceleration. It then ends the step at most half of
(gravity x step squared) away from where the end velocity would have carried it.

## Not covered

- An impact with the static world gets the velocity and the acceleration of its part, not of the
  step. Contact rules that compare a speed with the push of the step see a push six times
  larger in the first part, and a quarter of it, reversed, in the rest.
- A vehicle that lands in the first part keeps the velocity that this part added along the
  surface, and is pressed on it by up to one more push of the step. That happens once per landing.
- With 2 and 3, the spin where the parts meet stays within the angular speed limit, so a body
  near that limit turns a little less.
- The prepared interval route ignores the setting.
