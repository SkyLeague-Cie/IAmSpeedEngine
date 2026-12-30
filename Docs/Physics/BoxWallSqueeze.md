# A box that hits a flat wall hard

`p.IAmSpeed.Box.WallSqueeze=1` answers a hard hit of a box on a flat wall with all its corners
together. The default, 0, changes nothing. The settings below must match on every simulating peer.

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
- Friction acts along the slide of the whole box before the hit. It fades when that slide is slower
  than `WallSqueezeSlideFade` (100 cm/s), because the direction then means little.
- The spin above the limit of the owner fades with a time of 1/120 s. The owner then applies its own limit.
  That limit is the one from one step to the next, `GetPhysKeptAngularSpeed`. An owner that lets its body turn faster
  within a step must override it, or the squeeze runs with the higher limit.
- The push is whole for 0.03 s after the first touch, then fades to nothing at 0.09 s. A box at an angle can touch
  with one corner, leave, then touch with the next one: the answer counts that second corner less and less as it
  comes later. A squeeze that ended with the first corner jumped by about 270 cm/s for a quarter of a degree.
- The squeeze is cut into 180 parts of 1/2000 s. Each part is solved implicitly.

## Where it acts

The result is a mix of this answer and the usual one. The share of this answer goes smoothly to zero:

- between 0.3 and 0.7 of `abs(N.Z)`: floors, ceilings and slopes keep the usual answer;
- from 300 down to 100 cm/s of closing speed;
- when the wall rises by 1 cm at 60 down to 25 cm from the centre of mass, seen along the normal: the
  start of a hollow curve, or another face;
- when the wall ends at 30 down to 0 cm from that point: an opening or a post. There the rest comes from
  the older answer of [`OlderAnswerOnBulges`](BoxImpactOnCurves.md#surfaces-that-bulge).

A box held by another part that does not move, or that does not touch with a corner, keeps the usual answer.

## Tests

`IAmSpeed.PhysicalLaws.NormalResponse.PlanarSqueeze` compares seven hits with a separate calculation, and
checks symmetry and neighbouring attitudes from 500 to 2300 cm/s, up to 45 degrees from the wall's normal.

## Known gaps

- With almost no slide, a small change of the slide before a very fast hit still changes the direction of
  the friction: up to about 160 cm/s for 10 cm/s at 1800 cm/s in the separate calculation.
- A box close to a post touches it between two corners and keeps the older answer.
- Between about 5 and 20 degrees, the push of the second corner comes with the first one, up to 0.09 s early.
- The squeeze ignores the forces that act on the box meanwhile.
