# Box contacts with curved static scenery

When a swept box first meets a curved patch, the triangle sweep names one support
corner of the box. If the box touches with a face or an edge, several corners are
equally close and rounding picks one of them. The surface normal used to be read at
that corner, so a tiny change of heading could turn the contact normal by several
degrees and give a very different exit velocity.

`p.IAmSpeed.Analytic.BoxSurfaceClosestPairNormal` selects the rule:

| Value | Contact normal |
| --- | --- |
| 0 | The surface normal at the support corner. Kept for comparison. |
| 1 (default) | The direction fixed by the box face or edge, where the smooth surface can have it. Every other contact keeps the rule above. |

With 1, the closest pair between the box and the triangle is read. The direction is
kept only when both conditions hold:

- the pair does not lie on a concave seam;
- the direction is no further from the surface normal at that pair than the facet is.

A concave seam, or the free border of a joined patch, fails one of them. Flat parts,
where many facets tie, skip the closest pair.

The setting exists in every build configuration. The time of impact and the sweep are
unchanged: only the normal, the contact point and the named features can differ.

`p.IAmSpeed.Analytic.BoxCellCandidateTrace` logs every candidate cell of a swept box.
It is a diagnostic for development builds only.

Known gap: impacts moved sideways across a narrow convex shape can still change
abruptly from one side to the other.
