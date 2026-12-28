# A box that hits a flat floor while wheels touch it

A vehicle that lands nose down touches the floor with its lower front corners. Its front
wheels often count as touching too, even when their suspension carries nothing.

Two settings change the answer. Both are off by default and must match on every
simulating peer.

## `p.IAmSpeed.Box.ImpactWithWheelsDown`

| Value | Answer to an impact on a flat static face |
| --- | --- |
| 0 (default) | Any wheel on a surface that does not move sends the impact to an older answer. With two corners and a centre of mass more than 1 cm above the face, that answer gives up: the box is held at the surface and keeps its falling speed. |
| 1 | The exact answer is kept. A wheel pushes through its suspension and does not hold the box. Contacts of other parts that do not move still stop the exact answer. |

With 1, the corners that would land within `p.IAmSpeed.Box.ContactResponseTime` answer
together, whether a wheel touches or not. The speed asked of each corner goes in a
straight line from its full bounce, when it touches, to its own approach speed, when it is
too far to matter. A small change of attitude therefore gives a small change of the answer.

The same holds on a flat wall. Where a ramp meets a flat wall, 0 makes the answer change at
the seam as soon as a wheel touches, and two starts that are close together can end apart.

This applies to impacts that bounce. Slower contacts and the correction at the end of the
step are unchanged.

## `p.IAmSpeed.Box.FloorFrictionOnImpact`

A vehicle body can ask that its floor friction waits for a lasting contact
(`bPersistentFloorFrictionOnly`). Its first contact then slides without friction.

| Value | First contact with a flat floor |
| --- | --- |
| 0 (default) | No friction. |
| 1 | The ordinary friction of the body. |

It also changes a body that lands on its roof.

## `p.IAmSpeed.Box.ImpactPushAhead`

A trial value, in seconds. 0 (default) is off. It acts on the impacts answered by
`ImpactWithWheelsDown` 1 and by `ImpactOnCurves` 2 or 3.

An impact stops the box at the surface at its exact time. The suspension may already be
turning the box away from the surface, so a part of that answer is needless a moment later.
With a value above 0, the impact is also solved with the velocity that the forces will have
given after that time. The box still stops at the surface, and the difference between the two
answers is taken back at the end of the step.

On a hollow curve the surface also comes towards the box during that time. Its direction is read
where the corner will be, so the box is asked to follow the curve. On a flat face this adds nothing.

The time counts from the impact, not to the end of the step. The same impact just before or
just after a step boundary therefore gives nearly the same result.

Two settings limit it to hard impacts. The push counts for nothing below `p.IAmSpeed.Box.ImpactPushAheadFromSpeed` (closing speed in
cm/s), then grows in a straight line up to `p.IAmSpeed.Box.ImpactPushAheadFullSpeed`. With both at 0 (default) it counts at every speed.

A body whose forces grow quickly while it is pressed can override `ISpeedComponent::TryGetPushDuringImpact` and return the push read
from the pose of the impact. Without it, the acceleration of the step is used.

## Known gaps

- Curved surfaces have their own setting: see [a box that hits a curved static surface](BoxImpactOnCurves.md).
- A wheel at the end of its suspension travel gives its own answer after the box.
