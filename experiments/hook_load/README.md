# Hook, sling and block

**Static geometry only.** In a previous test of this design with OpenUSD 26.5,
the aggregate articulation listed world and Block but omitted Hook. Newton 1.6.1
on CPU with SchemaResolverPhysx stopped at the fixed Support before returning
a model. The imported bodies, pins and limit remain unverified. No simulation,
force, equilibrium or physical fit is claimed.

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

The [independent fit calculation](fit.py) uses the seated block at the design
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
