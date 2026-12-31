# A box that hits a flat wall hard

`p.IAmSpeed.Box.WallSqueeze=1` answers a hard hit of a box on a flat wall with all its corners
together. The default, 0, changes nothing. With 2, the box keeps the usual answers while it still has much spin to give
itself, as a car during a dodge. The settings below must match on every simulating peer.

## Why

With a choice between one corner and the whole face, a nearly frontal hit changes a lot between two
neighbouring attitudes: the box pivots on one corner, or bounces straight back.

## The answer

At the moment of contact, a short virtual squeeze is calculated. The box itself does not move: only
the speed and spin at the end of the squeeze are used.

- Each corner behind the wall pushes like a damped spring. It never pulls. `WallSqueezeTime`
  (0.016 s) is the half period of the spring of one corner.
- A corner that hits alone keeps the restitution of the box. The more evenly the corners share the
  push, the less the box keeps, down to `WallSqueezeFaceBounce` (0.05).
- Friction follows the slip of each corner. It is whole up and down the wall. Sideways it grows with the slide of the
  whole box before the hit: `r*r / (1 + r*r)`, where `r` is that slide over `WallSqueezeSlideFade` (0.4) times the
  speed into the wall. A frontal hit turns the box left or right for a tiny change of attitude, and a whole friction
  sideways would follow that choice.
- A corner that already slides fast when the box arrives, on a glancing hit or because the box turns, keeps the friction
  along that first slip. It can stop the corner along that line, but does not turn with it: a solver that chooses the line of friction
  before the push gives the same. The share is `s^4 / (1 + s^4)`, where `s` is the slip of the corner over `WallSqueezeSlipLine`
  (1) times its speed into the wall: 97 percent at 2.5, less than 1 percent on a nearly frontal hit. With 0, there is none.
- The spin above the limit of the owner fades with a time of 1/120 s. The owner then applies its own limit.
  That limit is the one from one step to the next, `GetPhysKeptAngularSpeed`. An owner that lets its body turn faster
  within a step must override it, or the squeeze runs with the higher limit.
- The push is whole for 0.03 s after the first touch, then fades to nothing at 0.2 s. A box at an angle can touch
  with one corner, leave, then touch with the next one: the answer counts that second corner less and less as it
  comes later. A squeeze that ended with the first corner jumped by about 270 cm/s for a quarter of a degree. With 0.09 s
  instead of 0.2, a second corner that the answer had partly counted came back slowly between 13 and 21 degrees: the speed of
  that touch starts at zero and grows like a square root of the angle, up to 140 cm/s for a quarter of a degree.
- That second corner is a forecast for a box that turns freely. When the box goes on turning itself, as a car during a dodge,
  the corner may never come. The owner tells with `GetPhysOwnTurnWithin` how much spin it can still give itself within 0.2 s. The push then ends at
  `0.05 + 0.15 / (1 + (spin / 20)^4)` seconds: 0.2 s with nothing, 0.125 s with 20 rad/s, 0.056 s with 45. It is the spin that is left which counts,
  so a hit just before the end of the manoeuvre is answered as one just after.
- The squeeze is cut into 400 parts of 1/2000 s. Each part is solved implicitly.

## Where it acts

The result is a mix of this answer and the usual one. The share of this answer goes smoothly to zero:

- between 0.3 and 0.7 of `abs(N.Z)`: floors, ceilings and slopes keep the usual answer;
- from 300 down to 100 cm/s of closing speed;
- when the wall rises by 1 cm at 60 down to 25 cm from the centre of mass, seen along the normal: the
  start of a hollow curve, or another face;
- when the wall ends at 30 down to 0 cm from that point: an opening or a post. There the rest comes from
  the older answer of [`OlderAnswerOnBulges`](BoxImpactOnCurves.md#surfaces-that-bulge);
- with `WallSqueeze=2` only, when the spin that the box can still give itself within 0.2 s goes from 10 to 40 rad/s. Above, the
  result is exactly the one of `WallSqueeze=0`. Below, exactly the one of `WallSqueeze=1`.

A box held by another part that does not move, or that does not touch with a corner, keeps the usual answer.

## Tests

`IAmSpeed.PhysicalLaws.NormalResponse.PlanarSqueeze` compares twelve hits with a separate calculation, two of them with a spin, and
checks symmetry and neighbouring attitudes from 500 to 2300 cm/s, up to 45 degrees from the wall's normal, and
neighbouring slides up to 600 cm/s. Between 5 and 25 degrees, no corner may come back to the wall in the 0.15 s that follow.

## Known gaps

- During a manoeuvre, value 1 is closer to a solver with one corner for each step than the usual answers, but the box can then stay against the wall
  for twenty steps, and the end of that slide can go further from it. Value 2 leaves this case as it was, with its jumps between neighbouring
  attitudes.
- In the separate calculation, for 63 pairs of speed and slide, watched for 0.75 s, a quarter of a degree changes the speed by
  at most 40 cm/s from 5 to 30 degrees, second touches included.
- From 30 to 45 degrees, 48 of the 63 pairs pass 50 cm/s somewhere, and the worst reaches 230. A second corner touches there up to 0.75 s
  after the first, later than the squeeze can count. An earlier version of this page said 63 cm/s: it watched only the first 0.3 s.
- Below 5 degrees, 9 of the 63 pairs pass 50 cm/s, up to 114, all with a slide of 300 or 600 cm/s. This is in the first answer.
- A box close to a post touches it between two corners and keeps the older answer.
- Between about 5 and 20 degrees, the push of the second corner comes with the first one, up to 0.2 s early.
- The squeeze ignores the forces that act on the box meanwhile, except that a manoeuvre shortens it. The bounce also counts the speed that the forces of the same
  step have just given.
