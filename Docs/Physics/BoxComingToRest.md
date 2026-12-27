# A box that comes to rest on static scenery

An overturned car that lies down on a flat surface touches it with one corner, then
the next one, many times in the same step. Each answer pushes another corner down. The
contacts come closer and closer and can use the whole iteration budget of the step.

Two settings change this. Both are on by default and must match on every simulating
peer. Use them together: the first one alone can still reach the iteration limit when a
ball touches the overturned car.

## `p.IAmSpeed.Box.RestTogetherAfterContacts`

| Value | Answer |
| --- | --- |
| 0 | One contact after another. |
| N | After N contacts of the same box with static scenery in one step, the next one answers for the rest of the step. 4 is the default. |

The shared answer puts the push of the rest of the step (gravity, for example) into the
velocity. It then solves the four lowest corners above the same face together, so that
none of them crosses the face before the end of the step. It keeps the drag of the
support that it replaces. The step then applies no acceleration, because the velocity
already holds it.

It does not apply when the contact bounces or starts with an overlap. When the solver
finds no answer, the ordinary contact answers.

## `p.IAmSpeed.Box.ExactAnswerWithMovingContacts`

A box answers a flat static face exactly only when nothing else holds its owner.

| Value | What stops the exact answer |
| --- | --- |
| 0 | Any contact of another sub-body, a ball on a wheel included. |
| 1 (default) | Only a contact with a surface that does not move. |

When the exact answer is stopped, an older one takes over, one corner at a time. It
removes most of the rocking of the box, whatever causes it.

With 1, nothing hides a force that the owner applies to itself while a ball rests on it.
Check that a vehicle does not right itself on the ball: it would keep turning, and can
flip over.

## Known gaps

- A corner whose gap is only a rounding error can be missed for one step. The car then
  falls freely for that step and is put back slightly high.
- Another vehicle touching the overturned one has not been tested.
