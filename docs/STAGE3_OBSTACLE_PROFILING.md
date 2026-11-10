# Stage 3: obstacle location and conditional acoustic width

Use **`firmware/robocar_full_system.uf2`**, rebuilt from this checkout, and reopen
**`telemetry_gui/run_dashboard.cmd`**. The sequence is now:

**Line following → obstacle stop → five coarse medians → five local fine
medians → Stage 3 profiling, with an optional stopped edge follow-up →
return to 90° and remain stopped.**

If the fine window leaves a boundary unresolved and an unused bearing could
supply evidence, the servo samples the six remaining 10° grid positions. It
keeps the five fine medians and skips bearings already measured. Navigation
holds the motors stopped during acquisition and applies a 16-second mission
scan watchdog. Each acquired angle uses three valid echoes with up to five
attempts. GP21 cancels acquisition and
the final ownership check prevents publishing a cancelled scan as a new profile.

## Location

The firmware chooses the nearest valid fine median within the selected region,
with ties favouring the selected coarse direction. If the fine window has no
valid return it retains the coarse location and leaves width unresolved.
Location is a **sampled surface**, not the centre of the whole object.

The GUI displays bearing, slant distance and projected coordinates, in centimetres:

`x = range × cos(angle)`, `y = range × sin(angle)`.

The robot is at (0,0); x is positive to the right and y is forward, with 90°
straight ahead. Commanded servo angle is not measured shaft feedback. When both
edge transitions support a flat front-face model, the GUI also shows that
model's front-face centre. It cannot determine unseen object depth or the centre
of the complete object.

## Width

Stage 3 uses the actual coarse and fine observations in angular order. A newer
fine measurement replaces an older coarse measurement at the same angle,
including an invalid fine measurement. Missing echoes stay unknown; no points
or background returns are interpolated into the unsampled gaps.

The selected foreground group grows from the nearest fine observation using
forward-depth agreement with that seed: tolerance is the greater of 6 cm or
15% of the seed depth. This is a grouping heuristic, not a physical accuracy
tolerance. Anchoring to one depth avoids chaining gradually changing clutter
into a supposed single flat face. At least two valid fine observations must
belong to the selected group to offer a width estimate.

Both sides need edge evidence. A measured farther background return can
bracket an edge. The revision-3 open-space path can also infer a tentative
edge from repeated clean no-return results at two adjacent sampled bearings
outside the foreground. A generic invalid echo, scan limit, closer clutter or
inconsistent flat-face model keeps width unresolved. The GUI names the
affected boundary and suggests moving or centring the target or exposing a
reflecting background. See [open-space acquisition](NO_BACKGROUND_WIDTH.md).

For two bracketed edges, a provisional edge direction is the midpoint of each
pair of foreground/background sample angles. The group's median forward depth
defines a flat-face model. Width is the lateral separation of the projected
midpoint directions. The estimate must contain the observed span and stay
within the outer angular bracket. Firmware publishes whole centimetres; the GUI
adds the edge intervals, observed span and sampling bracket from the same data.

For example, foreground at 85°, 90°, 95° around 40 cm and farther background at
80°/100° gives approximately **10 cm estimated width**, with an angular sampling
bracket of approximately **7–14 cm**. These are synthetic example values, not a
hardware measurement. If the edges instead lie in 60°–80° and 100°–120° gaps,
the reported bracket becomes much wider.

**The bracket is not a calibrated accuracy/confidence interval.** Ultrasonic
beam spread, acoustic reflectivity, shaft error, mounting and the flat-face
assumption can put the true width outside it. `width_valid` remains false and
the GUI keeps calibrated physical width unavailable. No free-space clearance or
bypass permission is derived from this local profile.

## Dashboard and logs

Open **Ultrasonic**. The top of the right-hand scroll panel contains
**Stage 3 · obstacle profiling**: status, nearest surface, x/y position, optional
front-face centre, acoustic width estimate, angular bracket, observed span and
limits. The plot highlights the sampled group, observed edge brackets and a
labelled width dimension when supported. Purple squares are actual fine
medians. Dashed segments across wider angular gaps are sampled associations,
not a precise object outline. Expired or invalid data cannot establish a current
profile, and PWM faults suppress geometry validity.

A PWM register fault on the final return-to-centre command is also latched into
the completed profile. It becomes partial and width/navigation validity is
cleared; later register recovery does not validate the affected scan.

The same summary also displays the existing detailed stopped diagnostic profile
after **Scan while stopped**, so location/width can be inspected without starting
line following. If one grid bearing between the foreground and a measured
farther return is unknown, the diagnostic fine window prioritizes resampling
that bearing. Each angle still needs three valid echoes. The **Left edge angles**
and **Right edge angles** rows report each side separately. If the gap persists,
the dashboard can show a dashed **Possible** bracket across that single miss
when the measured endpoints are at most 20° apart. This bracket is excluded from
the width calculation. Soft or uneven targets can leave either side unresolved.

**Debug logs → sonar → DEBUG** shows raw echoes and filtered medians. Stage 3
publication also produces profile-decision and desktop-geometry records. The
diagnostic field is now labelled `acoustic_width_cm`/`acoustic_width_available`
to cover a targeted estimate or a detailed scan's sampled span. Binary field
widths and packet sizes do not change; older exported text retains its old names.

## Software and hardware verification

Tests exercise the real acquisition task, Stage 3 function, C encoder and Python
decoder, including a bracketed-width case and a missing-edge case. An independent
floating-point reference on the host checks fixed-point firmware widths at 60
synthetic distances. Unit tests replay the user's 25/23/23/24/83 cm coarse case;
the original samples leave width unresolved. Synthetic follow-up returns
bracket both edges in one case, and an invalid adjacent echo keeps the other
case unresolved. A cancellation case checks that GP21 prevents publication.

For a manual hardware test, flash the new full-system image and reconnect the
matching dashboard. Start with a broad flat target and clear background visible
on both sides. Perform the existing raised-wheel obstacle-stop test, observe
coarse and fine movement, then inspect Stage 3. Compare displayed position and
width against a ruler at several distances and repeat scans. Confirm GP21
cancellation and the final stopped state before floor tests. No tool flashes or
actuates the robot. Physical position/width accuracy and task stack high-water
remain unverified.
