# A box that hits a curved static surface

`p.IAmSpeed.Box.ImpactOnCurves` chooses the answer of a box to an impact on a curved
static surface, such as the ramp between a floor and a wall. It must match on every
simulating peer.

| Value | Answer |
| --- | --- |
| 0 (default) | The push is limited to a small value. The correction at the end of the step then removes the speed towards the surface, without bounce or friction. The result depends on when the impact falls in the step. |
| 1 | The box keeps its ordinary bounce and friction, solved on the plane that touches the surface at the point of impact. |
| 2 | As 1, but without bounce. Friction also acts while the box keeps sliding along the surface. |
| 3 | As 2, but a real impact keeps its bounce. A box that slides along the curve does not bounce. |

With 1, 2 or 3:

- Corners that would land within `p.IAmSpeed.Box.ContactResponseTime` answer together. The
  speed asked of each goes in a straight line from its bounce to its own approach speed.
- The bounce grows from zero at the impact threshold of the body to its full value at twice
  that threshold. A slower contact keeps the older answer and slides along the surface.
- With 3, that threshold rises to the speed of the contacts that a box makes while it slides.
  In one step the surface turns towards the box by some speed, measured one step ahead of the
  contact and one step behind it. Part of the answer goes into the spin of the box. A box at its
  spin limit loses that part at the end of the step, and the next contact has to give it again.
  The threshold is therefore the speed of the turn times `1 + m d^2 / I`, with `m` the mass, `d`
  the distance from the centre of mass to the contact along the slide, and `I` the inertia about
  the axis of the turn. Only the speed beyond it is an impact. A box that hits the curve head on
  has almost no sliding speed and keeps its full bounce.
- With 2 or 3, `p.IAmSpeed.GutterSlideDamping` and its companions no longer act: they stood in
  for the friction that the box now has.
- Wheels do not hold the box. Contacts of other parts that do not move still do, and send
  the impact to the older answer.
- The speed limits of the owner are applied after the push.
- With 2 or 3 the push is the whole answer. The contact is not held afterwards, so forces that
  press the body towards the surface keep acting on it. A contact slower than the threshold is still
  held, unless [the box is free after it](BoxFreeAfterWallTouch.md).
- A box that has not reached the surface yet gets no push. The next sweep of the step finds the
  real contact.

## A face that lands almost flat

With corners almost at the same distance from the surface, the calculation settles very slowly
and may end before its strict limit. The box then took the older answer, which can differ by
hundreds of cm/s. With `p.IAmSpeed.Box.CurveAnswerTolerance` above 0, the last answer is kept if
it still changed, and misses the conditions of the contact, by no more than that many cm/s. The
calculation takes no more turns. The default, 0, changes nothing. It must match on every
simulating peer.

## Surfaces that bulge

The answer takes the corners near the tangent plane for the points that touch. A box touches a
surface that bulges, such as a round post, between its corners. With
`p.IAmSpeed.Box.OlderAnswerOnBulges=1`, such a contact, its timing, the slide that follows and
the gutter damping are those of value 0. The surface bulges where it falls at least 0.1 cm away
from its tangent plane in total, 2 cm to each side of the contact in two directions. The default,
0, changes nothing. It must match on every simulating peer.

The same holds where no surface lies under the centre of the body, down to 1 cm below the tangent
plane. Beside a post, an edge of the box touches the flat wall while its centre faces the opening:
the plane does not carry the box there.

## The spin that a contact gives

A body can limit its spin once per step, after it has turned. A contact found late in a step
would then turn the body for almost no time, and the same contact found just after the step
boundary would turn it for a whole step. After each contact, the solver calls
`ObserveContactSpin` on the body that answered it, with its spin before and after and the part
of the step already gone. The default does nothing. A body can use it to carry the missing turn
to its next step. A value carried from one step to the next must be saved, restored and sent
with the rest of the state of the body.

Flat walls have their own setting for hard hits: see [a box that hits a flat wall hard](BoxWallSqueeze.md).

## Known gaps

- With `OlderAnswerOnBulges`, the answer changes at once where a surface goes from bulging to
  hollow, at the foot of a post or around an opening, and where the centre of the body passes the edge
  of a wall.
- The correction at the end of the step has no friction.
- The gap of a neighbouring corner is measured to the tangent plane, not to the surface.
