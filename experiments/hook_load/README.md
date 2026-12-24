# Hook, sling and block

**Static suspension geometry only.** In a previous test of this design with OpenUSD 26.5,
the aggregate articulation listed world and Block but omitted Hook. Newton 1.6.1
on CPU with SchemaResolverPhysx stopped at the fixed Support before returning
a model. The imported bodies, pins and limit remain unverified. No simulation,
force, equilibrium or physical fit is claimed.

[Inspect the placement bay](#inspect-the-placement-bay) to see the suspended
block above the guides. [Check clearance at the guide tops](#check-clearance-at-the-guide-tops)
to see when the rivets matter or [turn the block](#which-lower-rivet-overlaps-when-the-block-turns)
to identify the leading rivet. For the seated block, see the
[static receiver](#static-receiver-reference),
[compare two casting depths](#compare-two-casting-depths),
[draw a measured section](#draw-a-measured-section) or
[check a casting finish](#check-a-casting-finish).

## Build and check

From the checkout root on Linux x86-64 with uv and Python 3.12, use a fresh
directory. The experiment needs only usd-core. It refuses to overwrite a file.

```bash
work=$(mktemp -d /tmp/brics-hook-XXXXXXXX)
uv venv --python 3.12 "$work/env"
python="$work/env/bin/python"
uv pip install --python "$python" usd-core==26.5
"$python" -m experiments.hook_load.build "$work/lift.usda"
"$python" -m experiments.hook_load.check "$work/lift.usda"
```

The second process opens the saved layer. Exit 0 covers only the composed
default pose, mesh landmarks and USD declarations. It checks the named bodies,
proxy ownership, joint targets, local frames, world points and both distance
bounds. It does not run a physics parser or establish articulation membership.
A mismatch exits non-zero. For example, change `physics:maxDistance` to `-1`
on a copy and check it again. Expect a `Sling maximum` error.

To run the adjacent tests in the same shell, add pytest. The ordinary host
suite exercises the numerical reference without OpenUSD. Setting the flag
makes missing bindings a failure.

```bash
uv pip install --python "$python" pytest==9.1.1
BRICS_RUN_USD_TESTS=1 "$python" -m pytest -q experiments/hook_load
```

## Inspect the placement bay

Use the shell from [Build and check](#build-and-check) and choose a new directory.
The first command writes a standalone layer and a measured front elevation.
The second reopens the layer in a separate process.

```bash
"$python" -m experiments.hook_load.bay "$work/bay"
"$python" -m experiments.hook_load.check_bay "$work/bay/bay.usda"
```

Open `$work/bay/bay.svg` in a browser. Expect a **vertical gap of 80.000 mm**.
The bottom of the two bands is at world Z = 647 mm. The highest guide reaches
567 mm. The gap compares these levels. The load projects inside the opening,
so the gap is not the shortest distance between surfaces. Both commands
check the saved geometry. A mismatch exits non-zero. The builder refuses
an existing directory.

The [elevation](elevation.py) projects the saved mesh faces along +Y, with +X
right and +Z up. Read the scale on the post in 100 mm steps. The circles
locate Mount and the two pin centres. Diagram colours separate overlapping
parts. The drawing shows the revision, pose and first 12 digits of the layer
SHA-256. Its SVG description includes the full digest.

### Where the parts meet

The [bay](bay.py) retains the [suspension](#design) and lowers the complete
receiver by 500 mm from the [seated sample](#static-receiver-reference).
This keeps the fixed world anchor and the 750 mm sling span unchanged.
The seat top is now at (430, 0, 147) mm. The 740 × 504 mm opening stays
centred below the casting. Only the hook and block have rigid bodies.
The frame, floor, scale and receiver add no physics or collision shapes.

All parts are revision 1. The original procedural assembly
`brics.placement.bay`, instance `placement.01`, uses pose `suspended`.
Like the suspension, it uses invented dimensions under the project's
Apache-2.0 contribution terms. The experiment author maintains the
[writer](bay.py) and [independent checks](check_bay.py).

| Part and instance | Path | World dimensions and datum in mm |
| --- | --- | --- |
| floor.slab · floor.01 | `/Lift/Floor` | 1600 × 1000 × 50. Top centre (200, 0, 127) supports the post and receiver base. |
| frame.post · frame.01 | `/Lift/Frame` | Post 160 × 200 × 1853 from its base centre (−420, 0, 127). Beam 740 × 200 × 120. Its underside meets the hook cap at Mount (0, 0, 1980). |

The checker compares world vertices with independent design values,
checks the ordered joint targets, attachments, mass properties and hidden
boxes, and rejects overlaps with the new context using bounding boxes.
The [coordinate budget](#design) is 5 µm, giving 10 µm for level differences.
Only the absent parent of the fixed Support denotes world. The sling
must still connect Hook to Block with just the upper limit enabled.

**Check seating separately.** Follow [Compare two casting depths](#compare-two-casting-depths)
for a seated r1 block and a deliberately invalid r2 fit. The front and rear
gaps change from +4 and +9 mm to −4 and +1 mm. These are separate placements.
Neither a clear elevation nor a seated fit establishes reach, insertion,
motion or a successful physics import.

## Check clearance at the guide tops

Looking down on the block hides a useful distinction. A rivet can project
4 mm over the front guide while the part of the block inside the opening
still clears it. Check how much of the trim reaches the guide at each height.

Use the shell from [Build and check](#build-and-check). The [writer](approach.py)
needs a new directory. It saves six separate r1 block and receiver layers
without a hook or sling. The [checker](check_approach.py) reads one file at a time.

```bash
"$python" -m experiments.hook_load.approach "$work/poses"
for pose in aligned-500 aligned-400 aligned-320 offset-500 offset-400; do
    "$python" -m experiments.hook_load.check_approach "$work/poses/$pose.usda"
done
"$python" -m experiments.hook_load.check_approach "$work/poses/offset-320.usda"
```

The first five checks pass. **The last check exits 1** and reports
`Front: Rivet0_0, Rivet1_0 -4.000 mm (proxy +4.000 mm) overlap`.
The rear still clears by 17 mm. Each report includes all four guides,
the seat and the lowest points of the bands and both pairs of rivets
relative to the front rim.

| Band height above seat (mm) | Lowest rivet relative to rim (mm) | Limiting front feature | Aligned gap (mm) | Offset gap (mm) |
| ---: | ---: | --- | ---: | ---: |
| 500 | +117 | No coverage | — | — |
| 400 | +17 | Both bands | +9 | +1 |
| 320 | −63 | Lower rivets | +4 | −4 |

The [receiver](#dimensions-and-checks) stays at home. The seat is at
Z = 647 mm and the guides reach 1067 mm. Each file places the whole block
at the stated height above its seated pose, keeping the +π/2 yaw. The
offset cases also move it 8 mm along home −Y, towards the front plane at
Y = −252 mm. At 500 mm the bands are 80 mm above the guides. At 400 mm
they extend 20 mm into the opening. At 320 mm the upper rivets still start
145 mm above the rim. The box proxy clears the front by 12 mm aligned and
4 mm offset at both engaged heights. It sits 3 mm higher than the bands.

The checker verifies the saved pose, Eye, mass properties, proxy and all
solids before measuring. The [calculation](clearance.py) keeps vertices
inside each guide's vertical span and adds edge crossings at its ends.
For a convex solid these include every possible extreme after the two
parallel cuts. Each guide must span the solid horizontally. A partial
width, skewed guide or uncertain vertical engagement fails the check.

A gap measures distance along the inward face normal. Positive means
clearance and negative means overlap. The [5 µm coordinate budget](#design)
gives 10 µm per difference. Within ±10 µm the checker reports touch.
It groups features within 10 µm of the minimum and checks before rounding.
Touch and overlap fail. No coverage means the solid misses the finite face.

These are six static comparisons on the same original procedural parts.
Use the [seated check](#reopen-a-fit-sample) separately. The samples
establish no continuous clearance, first contact, reach, force or physical
tolerance. They leave the [suspension](#design) and [bay](#inspect-the-placement-bay)
unchanged.

### Which lower rivet overlaps when the block turns?

Moving both parts with `--moved` preserves their relative alignment.
Use `--yaw` with a new directory to turn just the block. The receiver
stays fixed and the bands remain 320 mm above the seat. Each turn adds
to the original +π/2 yaw about home +Z through the casting centre at
(0.430, 0, 1.120) m.

```bash
"$python" -m experiments.hook_load.approach --yaw "$work/turns"
"$python" -m experiments.hook_load.check_approach "$work/turns/yaw-positive-320.usda"
"$python" -m experiments.hook_load.check_approach "$work/turns/yaw-negative-320.usda"
```

**Both checks exit 1.** Run them separately if your shell stops on error.
At +0.020 rad, `Rivet1_0` (original X = 160 mm) overlaps the front guide.
At −0.020 rad, `Rivet0_0` (original X = 700 mm) does. Each report shows
−1.590 mm at the leading rivet, +9.209 mm at the other and +4.848 mm
at the rectangular proxy. The rear and both ends still clear.

At this same height both lower rivets clear by 4 mm when aligned and
both overlap by 4 mm with the 8 mm forward offset. Turning the block
separates their gaps. The checker uses the actual bevels and polygonal
caps. Rotating the casting's bounding box would add corners that the
casting lacks. These are separate static placements without a suspension
or a path between them.

## Inspect the solids

Open `$work/lift.usda` in a USD viewer. Frame `/Lift` from the front and
orbit to see the amber hook, red line and teal casting. Expand each body's
`Visual` group for the individual solids. The dark pins have radius 0.024 m.
The 0.012 m radius line under `/Lift/Visual` runs into the solids to meet
their centres. It illustrates the initial pose without modelling rope routing.
The invisible collision boxes bridge the hook opening and omit the block's
lug and trim. The trim adds no mass. Both bodies start awake at rest with
gravity set to −9.81 m/s² along Z.

## Design

Original BRICS procedural design `brics.suspension.offset`, revision 1, pose
`inclined.001`. All dimensions are invented. The experiment author maintains
the source and reference together under the project's Apache-2.0 contribution
terms. No third-party designs, measurements or textures are used.

Use metres, kilograms and seconds in a right-handed world. Look along +Y with
+X right and +Z up. Rotations are local to world in **wxyz** order. The parents
`/Lift` and `/Lift/Rig` have identity transforms.

| Part and instance | Path | Design |
| --- | --- | --- |
| hook.pin · hook.01 | `/Lift/Rig/Hook` | Shank datum (0, 0, 1.8), identity. Mount (0, 0, 0.18) fixes to world at (0, 0, 1.98). |
| block.lug · block.01 | `/Lift/Block` | Casting centre (0.43, 0, 0.8), yaw +π/2 about Z, quaternion (√½, 0, 0, √½). |
| sling.single · line.01 | `/Lift/Sling` | Massless distance joint authored with articulation exclusion enabled. Negative minimum disables the lower bound. Maximum 0.75 m. |

The local frames share their body's axes. Add the rotated offset to each datum.

| Pin | Body offset (m) | World point (m) |
| --- | --- | --- |
| A · Seat | (0.04, 0, −0.20) | (0.04, 0, 1.60) |
| B · Eye | (0, −0.06, 0.20) | (0.49, 0, 1.00) |

The quarter turn maps (x, y, z) to (−y, x, z). The line runs 0.45 m right
and 0.60 m down, giving a 0.75 m span. Moving Eye by 1 mm along local X
changes the span by only 0.67 µm. Check both points independently.

The mass surrogates are uniform boxes. Hook is 2 kg, 0.36 × 0.12 × 0.42 m,
centred at (0.04, 0, −0.03) locally. Block is 12 kg, 0.48 × 0.72 × 0.30 m,
centred at its datum. With local sides a, b, c, the principal moments about
the centre of mass start at m(b² + c²)/12 and cycle through the axes. See
[the independent values](reference.py) in kg m². Use an absolute 5 × 10⁻⁶
per scalar in its SI unit or quaternion component. Near 2 m this covers about
20 float32 spacings for casts and short transforms. It measures representation
error only.

## Static receiver reference

The [independent fit calculation](fit.py) uses the seated r1 block at the design
pose above. A flat seat at Z = 0.647 m meets the undersides of both bands.
The casting and its proxy still have 3 mm below them. The 0.740 × 0.504 m
opening is centred at (0.430, 0) in plan. The front guide at Y = −0.252 m
leaves 12 mm to the proxy but only 4 mm to the rivets.

Each gap is measured along the inward normal from the finite face to the
nearest solid. Positive means clear, zero means touch and negative means
overlap. Each face must cover the solid's projection. Partial coverage
needs a different calculation. Two coordinates at 5 µm each give a 10 µm
error budget for their difference. Require more than that at every guide.
Only the band bases may meet the seat and both must be within ±10 µm.
These are numerical checks on invented dimensions, without manufacturing
or placement tolerances.

### Reopen a fit sample

Use the same shell and OpenUSD environment as [Build and check](#build-and-check).
The separate layer reuses the r1 block and its hidden proxy. It contains no
hook or sling. The result covers one static pose, without an insertion sweep,
suspension reach, contact forces or a physics import.

```bash
"$python" -m experiments.hook_load.receiver "$work/fit.usda"
"$python" -m experiments.hook_load.check_receiver "$work/fit.usda"
"$python" -m experiments.hook_load.receiver --moved "$work/moved.usda"
"$python" -m experiments.hook_load.check_receiver "$work/moved.usda"
```

Expect the same five gaps from both files. To see why the box alone is
insufficient, move only the front guide 8 mm inwards.

```bash
"$python" -m experiments.hook_load.receiver --obstructed "$work/clash.usda"
"$python" -m experiments.hook_load.check_receiver "$work/clash.usda"
```

The last command exits 1. The front rivets overlap by 4 mm while the proxy
clears by 4 mm. A negative result here is intentional.

### Dimensions and checks

The drawing and gaps below show the original 480 mm block (r1).

![Plan of the 740 by 504 mm opening, section through the front rivet and one band touching the seat 3 mm below the casting.](receiver.svg)

Open the [editable drawing](receiver.svg) in a browser to enlarge it.
It uses millimetres and the home axes. The details use different scales.
The four guides span Z = 647 to 1067 mm. The front and rear cover X = 60
to 800 mm, the sides cover Y = −272 to 272 mm. All are 20 mm thick.
The 780 × 544 × 20 mm seat meets both bands at Z = 647 mm.
Insertion would be along −Z. The receiver has no lifting point.

| Face | Inner plane (mm) | Limiting feature | Gap (mm) | Proxy gap (mm) |
| --- | --- | --- | ---: | ---: |
| Front | Y = −252 | Four rivets | +4 | +12 |
| Rear | Y = 252 | Both bands | +9 | +12 |
| Left | X = 60 | Casting | +10 | +10 |
| Right | X = 800 | Casting | +10 | +10 |
| Seat | Z = 647 | Both bands | 0 | +3 |

At X = 700 and Z = 696 mm the front of `Rivet0_0` reaches Y = −248 mm.
Subtract the guide coordinate to get the gap. With the shifted guide at
−244 mm this gives −4 mm. The proxy starts at −240 mm and gives +4 mm.
The guide covers the entire rivet cap. The [numerical tests](test_fit.py)
also cover guides that miss the cap and a 488 mm opening. At this yaw the
solids need 491 mm between front and rear even before allowing clearance.

The [writer](receiver.py) places `receiver.box` revision 1, instance `bay.01`,
at `/Lift/Receiver`. Its axes match `/Lift` and its origin is the centre of
the seat top at (0.430, 0, 0.647) m. The block keeps its r1 instance, yaw,
Eye and proxy. At home `/Lift` is the world frame. With `--moved` it rotates
both parts by +π/6 about Z then translates by (0.30, −0.20, 0.10) m.
Eye moves to approximately (0.724352, 0.045, 1.100) m.

The [checker](check_receiver.py) verifies the composed pose and lifting
point and expresses world vertices in the home axes. It checks closed
meshes, their outward faces and the attached box proxy. Each inner plane
covers every solid at this sample, so the extreme vertex along its normal
gives the gap even for clipped corners and polygonal rivets. Features within
10 µm of the minimum are listed together. The existing 5 µm coordinate
budget also covers the short common transform and its inverse at this scale.
The dimensionless basis entries use the same absolute 5 × 10⁻⁶ limit.

The receiver and drawing are original BRICS designs under the same
contribution terms as the block. No surveyed dimensions or external assets
are used. The experiment author maintains the design and its reference.

### Compare two casting depths

Use the environment from [Build and check](#build-and-check). These commands
change only the casting depth along block X, which points along home +Y.
Both samples use the same seat and the same 740 × 504 mm opening.

```bash
"$python" -m experiments.hook_load.receiver --depth-m 0.480 "$work/shallow.usda"
"$python" -m experiments.hook_load.check_receiver "$work/shallow.usda"
"$python" -m experiments.hook_load.receiver --depth-m 0.496 "$work/deep.usda"
"$python" -m experiments.hook_load.check_receiver "$work/deep.usda"
```

Both builds succeed. The first check passes. **The last check exits 1**
with `Insufficient guide clearance` and all five gaps. The deeper block
matches its design but the rivets overlap the front guide by 4 mm.
Adding `--moved` to either build preserves its gaps. The separate
`--obstructed` example moves the front guide and accepts only r1.

| Home measurement (mm) | r1 · 480 | r2 · 496 |
| --- | ---: | ---: |
| Casting and proxy, Y | −240 to +240 | −248 to +248 |
| Rivet fronts, Y | −248 | −256 |
| Band backs, Y | +243 | +251 |
| Span including trim | 491 | 507 |
| Proxy gap at each end | +12 | +4 |
| Front gap at rivets | +4 | −4 |
| Rear gap at bands | +9 | +1 |

At this yaw the rivets add 8 mm at the front and the bands add 3 mm at
the rear. Sliding r2 along Y trades one gap for the other. Their sum
stays at 504 − 507 = −3 mm, so no such shift fits it between the guides.
The r2 plate touches the front guide and the marks overlap by 2 mm.
Both sizes retain 10 mm on each side and meet the seat only on the bands.

The [writer](build.py) moves each end out by 8 mm for r2. It extends the
casting, bands and hidden box together. The four rivets, plate and marks
follow the front face. Their thicknesses and the bevels stay fixed.
The foot, lug and pin stay centred at local X = 0, Y = −0.060 m. Eye
keeps its local frame at (0, −0.060, 0.200) m. The uniform box still
represents 12 kg. Its r2 local principal moments are (0.6084, 0.336016,
0.764416) kg m². This is a design assumption about the mass.

Only these two depths are available. The default and the suspension
example retain r1. The receiver example records the integer revision on
`block.lug` at `block.01`. The bay stays `receiver.box` r1 at `bay.01`.
Before reporting r2 clearance, the checker compares the saved vertices,
proxy corners, inertia and frames with the [independent design](fit.py).
A stale feature or a wider opening fails that check even if the rivets
still overlap. See the [edited examples](test_receiver.py).

### Draw a measured section

Use the saved layers from [Compare two casting depths](#compare-two-casting-depths)
in the same shell. Both drawings should succeed, including the one for r2.

```bash
"$python" -m experiments.hook_load.section "$work/shallow.usda" "$work/shallow.svg"
"$python" -m experiments.hook_load.section "$work/deep.usda" "$work/deep.svg"
```

Open the SVGs in a browser. The layer revision, pose and first 12 digits of
its SHA-256 identify each input. The overview has a 100 mm scale bar. Both
details enlarge it eight times. At the lower rivet, r1 leaves 4 mm of space.
In r2 the hatching shows 4 mm of overlap while the dashed proxy still clears
by 4 mm. At the rear, the gap between Band0 and the guide falls from 9 to
1 mm. The proxy outline coincides with the casting in this cut.

The [section command](section.py) checks the complete saved design, then cuts
the polygon edges and the transformed proxy box at home X = 700 mm. Look
along −X with +Y right and +Z up. The cut bisects both rivets on Band0 at
Z = 696 and 904 mm. Each measures 24 mm vertically. The band meets the seat
at Z = 647 mm, 3 mm below the casting. The same cut applies to `--moved`
after undoing the common transform. The SVG description lists the measured
Y and Z limits in millimetres. The 5 µm coordinate and 10 µm gap budgets
apply before rounding.

**Use `check_receiver` for whole-block fit.** The section misses the other
band, plate, marks, lifting hardware and side guides. Writing the SVG only
confirms that the section could be drawn. The command rejects the shifted
guide, a stale part or the suspension layer. It leaves the input unchanged
and requires a new `.svg` path.

### Check a casting finish

A display colour alone cannot tell you which surface a mesh uses or how rough
it is. Use the unpainted `fit.usda` from [Reopen a fit sample](#reopen-a-fit-sample)
and the same shell to make two copies. Only the paint roughness differs
between them. Each `--check` reads the original and one copy without editing either.

```bash
"$python" -m experiments.hook_load.finish "$work/fit.usda" "$work/a.usda" --roughness 0.25
"$python" -m experiments.hook_load.finish "$work/fit.usda" "$work/b.usda" --roughness 0.75
"$python" -m experiments.hook_load.finish "$work/fit.usda" "$work/a.usda" --roughness 0.25 --check
"$python" -m experiments.hook_load.finish "$work/fit.usda" "$work/b.usda" --roughness 0.75 --check
```

Expect both checks to print `/Lift/Block/Visual/Casting`, its preview material
`/Lift/Paint` and the requested roughness. Repeat the last command with
`0.25` to see a roughness error and exit 1. Writing needs a new `.usda` path.

In either copy, inspect `material:binding:preview` on the casting. The material
connects to `/Lift/Paint/Surface.outputs:surface` on a `UsdPreviewSurface`
shader. The linear RGB input `diffuseColor` is (0.025, 0.335, 0.395), matching
the casting's teal. Metallic is zero. The two dimensionless roughness values
are exact single-precision floats. These are original synthetic inputs under
the same terms as the block. No textures or measured paint data are used.

The [finish command](finish.py) resolves the preview binding and checks the
shader output and literal inputs. It compares the complete layer as written
back by OpenUSD with the original plus just that finish. A stronger binding
on a parent, paint on a band or proxy, a physics material or an unrelated
edit fails the comparison. Use only the standalone, unpainted receiver
exports at either depth and pose. The shifted wall and suspension are excluded.

A finish can pass on r2 even though the front rivets still overlap by 4 mm.
Use `check_receiver` for fit. The section keeps its dimensions and identifies
the new file by its changed digest. Neither the SVG nor the finish check
shows how the paint would look under lighting.
