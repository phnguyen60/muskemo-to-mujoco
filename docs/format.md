# Transfer contract

## Scope and input

The converter targets global construction-pose component tables from [MuSkeMo](https://github.com/PashavanBijlert/MuSkeMo) 0.9.86. The reference runtime is Python 3.12 and [MuJoCo 3.4](https://mujoco.readthedocs.io/en/3.4.0/XMLreference.html). Run `muskemo-to-mujoco --help` in an environment with mujoco and numpy installed. The runnable [fixture](../examples/hinge/tables/) gives exact headers.

Stage one export revision in one directory. The first column identifies each UTF-8 CSV, TSV or delimited TXT. Comma, tab and semicolon delimiters are recognized. Use CSV quoting for embedded delimiters. Names are unique, case-sensitive identifiers without whitespace. Use metres, kg, seconds, N, and kg m². Do not mix evaluated animation frames with rest transforms.

| First column | Transfer |
|---|---|
| BODY_name | Required. Global COM, mass and six components of the symmetric inertia about COM in global axes. The off-diagonals are tensor entries. Verify the source convention. |
| JOINT_name | Required. Each child has one incoming joint or an explicit fixed base. The root parent token is ground. Global position sets the pivot. A unit wxyz quaternion rotates the coordinate axes into global rest space. |
| MUSCLE_point_name | Optional. Each muscle must follow the sequence NAME_or, zero or more NAME_via1, NAME_via2 and so on, then NAME_ins. Each point follows its parent_body_name. Parameters must agree on all rows. |
| WRAP_name | Optional. One-based pre_wrap_muscle_points aligns with target_muscles, each a semicolon list. One sphere or cylinder per segment. dimension1 gives radius. Cylinders use dimension2 for full visual height, local Z for the axis and infinite length for analytic routing. |
| CONTACT_name | Markers attached to parent_body. No collision forces. |
| FRAME_name | Retained in source provenance. The converter uses global fields directly. |

Every MJCF body has world-aligned axes at rest and its origin at its incoming pivot. Subtract the parent's origin for body translation and the owning body's origin for local points and COM. Empty coordinate slots are fixed. Named Tx Ty Tz Rx Ry Rz slots become ordered slides and hinges. Multiple hinges are sequential local rotations. Validate combined poses separately. Closed chains, moving or conditional path points, compliant tendons, joint couplers, ellipsoid wraps, free joints and skin deformation require dedicated modeling outside this converter. Check the original rig for features omitted by the tables.

Positive mass and positive principal moments satisfying triangle inequalities are mandatory by default. An explicit proxy run replaces each defective body's **entire** inertia record with 1 kg, COM at its origin and diagonal moments of 0.01 kg m². Only geometry checks are allowed with replacements. Numeric NaN placeholders in source inertial columns are recognized. Missing columns require fixing the export. Global OBJ visuals must be under the tables folder, with positive indices and triangles or quads. The script recenters vertices and discards material data. All geoms are noncolliding.

## Experiment spec

Use JSON. Unknown or repeated fields fail. Include a nonempty `assumptions` string in every nonempty spec. Use it to identify all synthetic quantities, omitted systems and evidence. Use `name` for a model label.

| Field | Format and meaning |
|---|---|
| fixed_bases | List exactly those bodies with no incoming joint that should be welded to world. |
| axes | Map coordinate to a three-number unit vector in neutral global axes. Use for independently measured axes. |
| lock | List named coordinates removed at zero. |
| limits, damping | Separate maps keyed by live coordinate. Bounds include zero, in rad or m. Damping is nonnegative, in N m s/rad or N s/m. Defaults are unlimited and undamped. |
| gravity, timestep | World vector in m/s² and seconds per step. Defaults are zero gravity, 0.001 s, implicitfast integration. |
| expect_owners | Map path to the full ordered list of bodies including all via points. Check against independent anatomy. |
| wrap_sides | Map WRAP/PATH to a vector **from the wrap center** in global rest metres. Keep the side site outside the radius. Without it MuJoCo chooses the shortest path. |
| actuators | Map selected path names to muscle parameters. Omitted paths remain passive geometric measurements with no spring or force. |
| pulses | Map each actuator name to [coordinate, expected sign]. Use 1 or -1 from the hypothesis. |

Example for source-table parameters, assuming the export defines that muscle and coordinate.

```json
{
  "assumptions": "Single unloaded hinge. Independently verify the rest pose and slack length.",
  "actuators": {"flexor": {"source":"table", "range":[0.75,1.05], "evidence":"Illustrative values for this example"}},
  "pulses": {"flexor":["flexion",1]}
}
```

Follow the [MuJoCo muscle model](https://mujoco.readthedocs.io/en/3.4.0/modeling.html#muscle-actuators). The normalized interval `range` and path interval `lengthrange_m` satisfy L = LT + r L0 at both endpoints. LT is an inelastic tendon length. L0 is the optimal fiber length. Table mode uses F_max(N), optimal_fiber_length(m), tendon_slack_length(m) and requires zero pennation_angle(deg). Explicit mode takes force_N and lengthrange_m with range and evidence. It solves for L0 and LT. A measured total excursion alone cannot determine them. Never assume a table mapping preserves a different muscle model's force curve.

Check normalized lengths throughout the intended excursion. The calibration interval differs from the active force bounds. Inspect `rest_normalized_length`, `active_bounds` and signed `rest_isometric_gain_N` in the audit. High absolute force can be passive. A zero gain needs a pose and parameter review even if the geometric path passes.

## Read the tests

- The compiler checks body and coordinate counts, parentage, rest transforms, masses, tensors, axes and attachment positions. Probes independently move each coordinate by up to ±0.01 rad or ±0.001 m, clipped to limits. A finite difference at rest checks the tendon Jacobian. Hinge moment arm equals −dL/dq, in metres. Slide derivatives are dimensionless.
- Supply ascending sweep CSVs with angle_rad, length_m and moment_arm_m, at least three rows, and optionally angle_deg. Match sign, pose, joint slot, motion and side. The direct Jacobian comparison uses a default 0.0002 m maximum absolute error and the length test uses 0.0001 m. Any opposite sign with reference magnitude above the arm tolerance fails. Choose and document scale-appropriate `--arm-tol` and `--length-tol` values before testing. The extra same-grid gradient helps diagnose coarse endpoints. Re-sample more finely where needed.
- Every model steps 80 times from rest with zero control. Each actuator is also excited alone at 0.25 for 40 steps followed by 40 steps off. The coordinate change relative to the zero-input trial at step 40 must have the expected sign with magnitude over 1e-10 rad or m. Warnings, resets or nonfinite states fail. Peak absolute force includes passive force. This short test checks the initial direction of motion. A longer experiment is needed to assess stability, operating range or suitability under load.
- A successful run writes model.xml with status tested_geometry, proxy_kinematics or tested_actuation. Check the number of comparisons and their coverage. No reference means only internal checks ran. Failure returns nonzero, records the error and renames any generated XML to rejected.xml. Keep mesh folders with XML files. Before reuse recompile with `mujoco.MjModel.from_xml_path` and compare the audit against the intended source.

## Custom controllers and simultaneous poses

Use `--poses poses.json` for rigs driven by custom properties, multi-axis sweeps and paired limb motion. Capture evaluated transforms in a read-only copy of the source at each frame. Use the same global rest axes, zero offsets, signs and scale as the tables. Generate the expected targets independently of the MJCF. Use this structure.

```json
[
  {"frame":1,"q":{"bend":0},
   "lengths":{"pull":0.1}}
]
```

Each frame needs a unique label, all active coordinates in radians or metres under q, and the same nonempty set of targets. The optional dictionaries are `sites` for point names to global XYZ triples, `origins` for body names to global XYZ triples at the body's incoming pivot, and `lengths` for path names to metres. For body transform M at frame t, map a global neutral point by M(t) times inverse(M(rest)) times the homogeneous point. A body's Blender object origin may differ from its pivot. Check off-axis landmarks to detect rotation errors. Review pose-errors.csv. All distances must meet --length-tol. This checks prescribed poses, separate from free simulation.
