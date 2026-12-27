# A box that hits a curved static surface

`p.IAmSpeed.Box.ImpactOnCurves` chooses the answer of a box to an impact on a curved
static surface, such as the ramp between a floor and a wall. It must match on every
simulating peer.

| Value | Answer |
| --- | --- |
| 0 (default) | The push is limited to a small value. The correction at the end of the step then removes the speed towards the surface, without bounce or friction. The result depends on when the impact falls in the step. |
| 1 | The box keeps its ordinary bounce and friction, solved on the plane that touches the surface at the point of impact. |

With 1:

- Corners that would land within `p.IAmSpeed.Box.ContactResponseTime` answer together. The
  speed asked of each goes in a straight line from its bounce to its own approach speed.
- The bounce grows from zero at the impact threshold of the body to its full value at twice
  that threshold. A slower contact keeps the older answer and slides along the surface.
- Wheels do not hold the box. Contacts of other parts that do not move still do, and send
  the impact to the older answer.
- The speed limits of the owner are applied after the push.

## Known gaps

- The correction at the end of the step has no friction.
- The gap of a neighbouring corner is measured to the tangent plane, not to the surface.
