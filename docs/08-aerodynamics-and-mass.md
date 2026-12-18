# Aerodynamics and mass properties

Every aircraft model gets its aerodynamics and its center of mass **precalculated from its actual geometry**. We call this step the **bake**. The flight loop does no heavy computation: it only reads the baked result.

```mermaid
flowchart LR
  SKIN["skin mesh<br/>(Blender)"] --> MB["mass bake"]
  PRINT["print settings<br/>material, walls, infill"] --> MB
  SKIN --> AB["aero bake"]
  SKEL["skeleton"] --> AB
  MB --> MC["structure mass, CG, inertia"]
  AB --> AC["force + moment tables"]
  PARTS["parts + mounts"] --> SUM["total mass, CG, inertia"]
  MC --> SUM
  SUM --> FLY["flight loop"]
  AC --> FLY
```

## Center of mass

Computed in two halves:

1. **Printed structure, baked.** From the watertight skin mesh and the print settings (material density, wall count and thickness, infill) we compute the structure's mass, center of mass and inertia tensor.
2. **Parts, summed live.** Battery, motors, electronics have a known mass and a mount position. They are added on top of the baked structure, so dragging the battery still moves the CG instantly, with no new bake.

A mesh that is not watertight fails the bake with a message pointing at the holes. After printing, the weighed mass of a section can override the computed one.

## Aerodynamics

The bake produces lookup tables of the six coefficients (lift, drag, side force, roll, pitch and yaw moment) over angle of attack, sideslip and airspeed. A tailsitter needs these all the way from cruise to past 90 degrees.

There are two bake levels, producing the same table format:

| | Quick bake | Full bake |
|---|---|---|
| Input | skeleton + airfoils | the actual skin mesh |
| Method | airfoil polars (XFOIL) + vortex lattice (AVL or VSPAERO), with a post-stall model for high angles | CFD (OpenFOAM) over a grid of angles and speeds |
| Sees the body shape and fillets? | No: the fuselage only as a cylinder (a named body model) | Yes |
| Duration | seconds to a minute | likely hours |
| For | iterating on a design | the check before printing |

The UI always shows which level a flight is using.

### Quick bake: solvers and method ([#14](https://github.com/LukasReindlGit/drone-simulator/issues/14))

**Status: built and run against the real solvers** (XFOIL and AVL in `docker/aero`). One command
bakes an aircraft and draws its coefficients:

```bash
scripts/aero-bake.sh examples/x-tail-tailsitter docs/img   # tables → examples/x-tail-tailsitter/baked/
scripts/aero-bake.sh                                       # the tests that run the real solvers
```

The bake of the example takes about 17 s. Results are not in git (`baked/` is ignored): they are
regenerated from the aircraft file. Since [#15](https://github.com/LukasReindlGit/drone-simulator/issues/15)
the flight loop uses them (see "In flight" below); `scripts/fly.sh` and `scripts/sitl-hover.sh` bake
the example first.

![Coefficients of the x-tail example over α at β = 0, one line per airspeed](img/x-tail-tailsitter-aero-alpha.svg)

![The same at 15 m/s for β = 0, 10 and 30°](img/x-tail-tailsitter-aero-beta.svg)

**Solvers: XFOIL 6.99 and AVL 3.52** (Mark Drela, MIT; GPL), compiled from their pinned source
releases (SHA-256 checked) on top of the project's pinned Node image, so the bake runs them as local
processes in one container (`docker/aero/Dockerfile`, the same pattern as `docker/browser`). Why
these two:
- Both are small Fortran programs, scripted over stdin and well established for small aircraft.
  XFOIL gives viscous airfoil polars up to stall at the Reynolds number of each airspeed (about
  5·10⁴ to 2·10⁵ at this size).
- AVL takes each panel as its own surface at any angle around the body, so the four panels of each X
  (dihedral and anhedral at 45°) and the tail X behind the main X need no special case. It reports
  the forces per surface, which the method below needs.
- VSPAERO would need OpenVSP (a large C++ build with GUI dependencies) and its own geometry model
  for the same linear answer. OpenFOAM is the full bake.

**One interface: geometry in, tables out** (`AeroSolver` in `packages/bake/src/tables.ts`).
`aeroGeometry(skeleton)` turns the skeleton into straight tapered panels (`wing_*` → component
`main`, `tail_*` → `tail`). The airfoil is the named placeholder `NACA 0012` until the aircraft file
has a field for it. The tables hold CL, CD, CY (wind axes) and Cl, Cm, Cn (body axes) over α
(-180..180°), β (-90..90°) and airspeed, with the reference values they are normalised by.

**Moments about a fixed reference point:** on the centreline at the quarter point of the main X's
mean aerodynamic chord (Raymer's trapezoid formulas). It depends only on the skeleton, so moving
the CG never invalidates the tables. The flight loop shifts the moments to the current CG.

**Cache:** `bakeAero` writes `baked/aero-<hash>.json`, where the hash is a SHA-256 over the
geometry, the grid and the solver's id and version (canonical JSON, so key order does not matter).
Equal inputs are read back, never baked twice. Changed inputs give a new file.

**Method** (`QuickSolver` in `packages/bake/src/quick.ts`; every step names its source in the code
and has unit tests against hand calculations):
1. *Sections (XFOIL, `xfoil.ts`).* One viscous polar per airfoil and Reynolds number
   (Re = V·c̄/ν of each panel at each airspeed, ISA sea level), swept from 0 to ±20°. The attached
   part ends at the first maximum of |C_L| that is at least half the sweep's largest (a named rule:
   it skips the laminar-bubble wiggle near 0 at Re ≈ 4·10⁴; XFOIL past the first maximum is not
   trusted). A symmetric NACA 00xx section uses its positive sweep mirrored, so XFOIL's convergence
   differences between the two sweeps do not make a symmetric aircraft asymmetric.
2. *Finite span (AVL, `avl.ts`, and Prandtl's lifting line, `strips.ts`).* AVL flies each X alone at
   α = 2° and at β = 2°. Per panel, k = AVL's normal force over the strip model's with thin-airfoil
   sections (c_l = 2πα). In the panel's polar the section then sees α_eff = α - α_i with the induced
   angle α_i = c_l·(1/k - 1)/(2π), and its force is tilted back by α_i (Anderson, *Fundamentals of
   Aerodynamics*, §5.3). In the AVL model each panel is carried through to the body axis by one more
   surface whose force is not used, so the panel roots at the body surface are not free edges. For
   the example: k = 0.64 for the main X (Helmbold's formula gives 0.62 for its aspect ratio of 4),
   k = 0.50 for the tail X.
3. *Beyond stall (`poststall.ts`).* Viterna and Corrigan (NASA CP-2230, 1982) from each panel's 3D
   stall point up to 90°, with C_D,max = 1.11 + 0.018·AR. Beyond 90° the flow comes from the
   trailing edge: named approximation, the mirror image of forward flow (exact for a flat plate's
   normal-force model). Centre of pressure: the quarter chord in attached flow, moving linearly to
   mid-chord at 90° (named approximation), mirrored beyond.
4. *Any direction by strips (`strips.ts`).* Each panel is split into 24 spanwise strips. At every
   (α, β, V) a strip takes the part of the air-relative velocity that lies in its section plane;
   the spanwise part is dropped (independence principle, named approximation). That gives the
   strip's own angle of attack, whatever the panel's angle around the body. Forces and their
   moments about the reference point are summed, and the forces turned into wind axes.
5. *Interference between the X's.* AVL also flies the whole aircraft. Per panel,
   f = normal force in the whole aircraft over that with its own X alone: 1.01 for the main X and
   0.25 for the tail X, which sits in the main X's downwash and sidewash. The other X turns away
   (1 - f) of the panel's angle of attack, scaled by g, that X's current lift over its linear value
   (clamped to 0..1). So the downwash follows the lift that makes it (Etkin and Reid, *Dynamics of
   Flight*, §2.4) and fades as the main X stalls, and **beyond the main X's stall the tail X sees
   the free stream** (named approximation: the separated wake is not modelled). Only components
   upstream get counted: with the flow from behind, the main X's wake misses the tail X. f is
   measured in forward flow and also used in reverse flow, a small error since the main X's f is
   close to 1.
6. *Body (`body.ts`).* The fuselage as a cylinder: normal force by Allen and Perkins (NACA Report
   1048, 1951), the slender-body term (S_b/S)·sin 2α·cos(α/2) at the leading end plus the viscous
   crossflow term η·c_dc·(A_p/S)·sin²α at mid-length. c_dc = 1.2 (subcritical circular cylinder,
   Hoerner) and η by l/d from the drag of finite cylinders (Wieselsberger's data as tabulated in
   White, *Fluid Mechanics*); for the example, l/d = 3.75 gives η = 0.715. Axial force: turbulent
   flat-plate friction with Raymer's fuselage form factor, on the axial dynamic pressure. With the
   flow from behind, the cylinder is the same from the other end. **This is a named approximation;
   the full (CFD) bake supersedes it.** It does not see the nose shape. The interference between
   body and panels (carry-over lift) is covered only by the carry-through surfaces in AVL.

**What the bake shows for the example** (see the plots): about the reference point, C_m rises with α
(+0.016 per degree at 15 m/s, C_Lα 0.058 per degree). The neutral point is about 0.27·c̄ ahead of
the reference point. The body's nose force is the main cause, and the tail X is small and sits in
the main X's downwash. By the X's symmetry, C_n falls with β the same way. The neutral point moves
aft with the Reynolds number: x ≈ -0.194 m at 15 m/s, -0.205 m at 20 and 25 m/s (`neutralPointX`,
"Plane flight" below). The example's CG was at x = -0.259 m, 5 to 6 cm behind it, and the aircraft
departed in pitch within seconds of reaching plane flight (#36). Since #36 its battery, flight
controller and electronics sit in the front of the fuselage and the CG is at x = -0.220 m: still
1.4 cm behind the neutral point at the airspeeds it flies (static margin -15 % of c̄), statically
unstable in pitch and yaw, but within what the firmware holds. That is a property of the example
design under this model, not something the bake tunes; the compiler warns about it.

**Not in the quick bake:** the flaps (they join as one more table axis with the control surfaces
issue); the propellers and their wash (see below); cambered or other airfoils (the aircraft file has
no airfoil field yet, so every panel is the placeholder NACA 0012).

**Sources still to be checked against the originals:** the table of η by l/d and c_dc = 1.2 are
standard textbook values. Allen and Perkins' report and Jorgensen's restatement (NASA TR R-474) were
only available as scans and could not be read, so the numbers in `body.ts` have not been checked
against them.

### What cannot be fully precalculated
- **Prop wash.** How much air the props blow over the wings depends on throttle at that instant, and in hover it is most of the airflow. The bake provides the coefficients; the flight loop computes the local airflow from a propeller model and applies them to it.
- **Control surfaces** are not an axis of the tables yet: the tail flaps of [#35](https://github.com/LukasReindlGit/drone-simulator/issues/35) add their own increment from thin-airfoil theory on top of them ("Flaps" below).

### In flight ([#15](https://github.com/LukasReindlGit/drone-simulator/issues/15))

**Which bake.** The host reads the aircraft's `baked/aero-*.json` (`findAeroBake` in
`packages/host/src/aero-bake.ts`). A file is **current** when its input hash equals the hash of the
aircraft's skeleton geometry with the file's own grid and solver, and that solver is today's quick
method (or a full bake). A current full bake wins over a current quick one. With no current bake the
newest **stale** one is flown anyway (the nearest thing there is), and with none the aircraft flies
without aerodynamics. The browser's HUD shows "quick bake", "quick bake, stale" or "none (not
baked)" (the `aero` field of the `aircraft` message). `scripts/fly.sh` bakes the example before it
starts (read back from `baked/` when nothing changed); if the bake fails it warns and flies what is
there.

**The force source** (`aeroSource` in `packages/physics/src/aero.ts`; every equation names its
source in the code and has a unit test against a hand calculation):
1. *Air data.* The velocity of the tables' reference point through still air, in body axes, gives
   V, α = atan2(w, u) and β = asin(v/V) (Stevens and Lewis, eq. 2.3-6, the tables' convention).
2. *Interpolation.* Trilinear in (α, β, V) between the eight surrounding grid points. α and β cover
   every direction; outside the airspeed grid the nearest baked airspeed holds (named approximation;
   below the slowest one q makes the force small anyway).
3. *Forces and moments.* F = q·S·C turned from wind to body axes (the inverse of the bake's
   conversion), M = q·S·(b·C_l, c·C_m, b·C_n) about the reference point, and **shifted to the current
   CG**: M_cg = M_ref + (r_ref − r_cg) × F. So moving the battery never needs a new bake.
4. *Prop wash.* When the SimModel is compiled, `washedAreas` (`packages/design/src/prop-wash.ts`)
   finds for each rotor the wing area inside its slipstream: behind the disc along the thrust axis
   and within the slipstream radius R_s(x) = R/√(w(x)/vᵢ), with w(x)/vᵢ = 1 + x/√(x² + R²), the axial
   velocity of a semi-infinite vortex cylinder (Branlard and Gaunaa 2015; 1 at the disc, 2 far
   behind, as momentum theory says). For the example each tail motor washes 25.4 cm² of the outer
   end of its own tail arm; the main X is upstream of the props and gets none. At every step the
   induced velocity vᵢ comes from the rotor's thrust by Glauert's momentum theory,
   T = 2ρA·vᵢ·√(V_e² + (V_a + vᵢ)²), and the washed area's force is that of the same area in the
   local flow (its own velocity plus vᵢ·w(x)/vᵢ along the thrust axis) instead of the free stream,
   acting at the area's centroid.

Named approximations of the flight model, besides those of the bake:
- **The washed area feels the whole aircraft's force per unit of wing area**: the tables' force
  times the washed area over the planform area of all panels (exact if the whole aircraft were in
  the slipstream). The tables have no per-panel breakdown; a full bake or per-component tables
  would replace this.
- The slipstream has the shape of a hovering propeller's whatever the thrust and airspeed, stays
  on the thrust axis (a cross flow does not bend it), and its velocity on the axis holds across it.
  In descent through its own wake (vortex ring state) momentum theory does not hold.
- The propellers' thrust falls with the inflow along their axes (momentum theory, "Plane flight"
  below, since #36), but the prop wash over the wings and the flaps (`aero.ts`, `flap.ts`) is
  still worked out from the **static** thrust at the same command: a named approximation, which
  over-states the wash in fast forward flight. For the example it only touches the tail arms and
  their flaps behind the motors.
- No wind; the tables have no rate derivatives, so rotation enters only through the velocity of the
  reference point and of each washed area.
- ISA sea-level air density, 1.225 kg/m³ (`Environment.airDensityKgPerM3`).

**Seen in the closed-loop hover** (`scripts/sitl-hover.sh`, with the current quick bake): in hover
the free stream is close to zero, so the wash over the tail X is nearly all of the aerodynamics. In
one run the aircraft held 3.00–3.33 m with 0.2–0.3° of tilt, the stick checks moved it the right way, and it
landed without a crash. With the flaps of #35 in the loop it held 3.00–3.32 m with 0.2° of tilt, the
stick checks again moved it the right way, and the flaps moved at most 4.3° (one run). With the CG
moved forward and the plane-flight parameters of #36 it held 3.00–3.24 m with 0.2–0.3° of tilt and
the flaps moved at most 6.5° (one run).

### Flaps ([#35](https://github.com/LukasReindlGit/drone-simulator/issues/35))

The tables are baked with the flaps at neutral. A deflected flap adds a lift and a pitching moment
to its wing panel on top of them (`flapSource` in `packages/physics/src/flap.ts`; each equation is
cited there and has a unit test against a hand calculation):

1. *Section.* Thin-airfoil theory for a plain flap of chord fraction E (Glauert, ARC R&M 1095,
   1927): with cos θ_h = 2E − 1 the flap effectiveness is τ = 1 − (θ_h − sin θ_h)/π, so
   ΔC_l = 2π·τ·δ, and the pitching moment about the quarter chord changes by
   ΔC_m = −½·sin θ_h·(1 − cos θ_h)·δ. For the example's E = 0.35, τ = 0.707.
2. *Panel.* The finite panel's lift slope from Helmbold's equation, a = 2πA/(2 + √(A² + 4))
   (Raymer eq. 12.6, unswept, incompressible), times τ: ΔC_L = a·τ·δ (DATCOM's method for a
   full-span plain flap with its 2-D-to-3-D chord correction taken as 1). The panel sits on the
   fuselage, which is taken as a reflection plane: A = 2b²/S. For the example's tail arm
   (b = 7 cm, S = 42 cm²), A = 2.33 and a·τ = 2.0 per radian.
3. *Local flow.* q̄S = Σ ½ρ·V_c²·A over the panel's parts: the part in each rotor's slipstream (the
   same `washedAreas` as the wings, for this panel alone) with the slipstream added to its velocity
   (momentum theory, as for the wings' prop wash), and the rest in its own flow. V_c is the flow
   along the chord, from leading to trailing edge; air from behind gives nothing.
4. *Force and moment.* ΔF = q̄S·a·τ·δ along the panel's normal ĉ × ĥ (ĉ the chord axis, ĥ the
   hinge axis from root to tip), acting at the panel's quarter chord at its area centroid's span
   station, plus the couple q̄S·c̄·ΔC_m along ĥ.
5. *Servo.* Each flap follows its command (−1..1 to the mount's `deflection_deg` travel, linear on
   each side of neutral) at the servo's rated speed, 60° per `speed_s_per_60deg`, and stops there.

Named approximations: only the chordwise component of the flow counts (simple sweep theory); the
force acts along the panel's normal, not across the local flow (small angles of attack); the
increment is linear and does not stall; the 2-D pitching moment applies to the whole panel; the
washed parts' force acts at the panel's force point; overlapping slipstreams leave no negative
free area; the servo has no load, no acceleration and no dead band, draws no current from the
flight battery, and its new position holds over each physics step. With the flaps at neutral the
force is exactly zero, so the hover and every flight without flap commands are unchanged
(`flap.test.ts`).

### Plane flight ([#36](https://github.com/LukasReindlGit/drone-simulator/issues/36))

The example tips over from hover into level flight on its wings, flies, tips back up and lands, on
unmodified ArduPlane SITL (`scripts/sitl-transition.sh`). What the tables say about plane flight,
and the firmware parameters that come from them:

1. *Neutral point* (`neutralPointX`, `packages/design/src/aero-analysis.ts`). With the moments
   shifted to a CG at x, C_m,cg = C_m,ref + C_L·(x_ref − x)/c̄, so the pitching moment stops
   changing with the lift at x_np = x_ref + c̄·(dC_m/dα)/(dC_L/dα) (the stick-fixed neutral point,
   Nelson, *Flight Stability and Automatic Control*, ch. 2), with the slopes by central differences
   at α = 0, β = 0. The static margin is K_n = (x_cg − x_np)/c̄, positive with the CG ahead.
   For the example's quick bake: x_np = -0.039, -0.173, -0.194, -0.205, -0.206 m at 5, 10, 15, 20
   and 25 m/s (the slow ones are distorted by the laminar bubble of the sections' polars at low
   Reynolds numbers, where C_L barely rises at 2°).
2. *Design warning* `cg-behind-neutral-point`: the CG behind the neutral point at any baked
   airspeed from the stall speed up (`smallestStaticMargin`). The example gets it: "the CG
   (x -0.220 m) is 1.4 cm behind the neutral point (x -0.205 m at 20 m/s), static margin -15 % of
   the mean chord".
3. *Stall speed* (`stallSpeedMps`): V_s = √(2W/(ρ·S·C_L,max)) (Anderson, *Introduction to
   Flight*, ch. 6), with C_L,max the largest C_L at β = 0 from 0 to 90° at each baked airspeed,
   linear between them, solved by fixed-point iteration because C_L,max depends on V. Example:
   C_L,max 0.85 at 15 m/s and 0.89 at 20 m/s, W = 9.98 N, S = 0.0722 m²: **V_s = 16.2 m/s**.
4. *Level flight* (`levelFlight`, `packages/firmware-ardupilot/src/fixed-wing.ts`): with the thrust
   along the body axis, T·cos α = D and L + T·sin α = W (Anderson, *Aircraft Performance and
   Design*, ch. 4), solved for α by bisection. Named approximations: the tables have the flaps at
   neutral, so the flap deflection that trims the pitching moment and its drag are left out.
5. *Propellers in axial flow* (`thrustInAxialFlowN`, `packages/physics/src/forces.ts`): an ideal
   actuator disc (Leishman, *Principles of Helicopter Aerodynamics*, ch. 2) at the power it
   absorbs statically at the same command, P₀ = T₀·√(T₀/(2ρA)), so T solves T·(V + vᵢ(T)) = P₀.
   The thrust falls as the aircraft speeds up along its axis; the physics flies the same model.
   Named approximation: the same power at every inflow, no edgewise flow. Before #36 the static
   thrust held at every airspeed: even at the lowest motor command the aircraft had more thrust
   than drag, ran past 50 m/s and TECS drove the collective to the floor, which took away the
   motors' differential control.
6. *Fixed-wing parameters* (`fixedWing`, written by the profile only for a model with tables):
   - `AIRSPEED_MIN` = ⌈1.2·V_s⌉ = **20 m/s** ("20% higher than level flight stall speed", the
     parameter's own description in Plane-4.7.3).
   - `AIRSPEED_MAX` = ⌈1.5·AIRSPEED_MIN⌉ = **30 m/s** ("at least 50% above AIRSPEED_MIN",
     same source), checked to be below the level speed at full throttle (67 m/s with the
     momentum-theory thrust).
   - `AIRSPEED_CRUISE` = the speed of maximum L/D, where level flight needs the least thrust, the
     longest range of a propeller aircraft (Breguet; Anderson, *Aircraft Performance and Design*,
     ch. 5), kept within MIN..MAX and rounded: 23.6 → **24 m/s** (α 7.7°, D = 1.71 N).
   - `TRIM_THROTTLE`: in a tailsitter's plane modes ArduPlane hands its throttle to the copter
     motors as a thrust demand (`QuadPlane::hold_stabilize`), which the motor model turns into a
     command. The four rotors give T = D/cos α = 1.72 N at 24 m/s at command 0.237, which the
     profile's motor model (SPIN_MIN 0.091, THST_EXPO 0.65) maps to a thrust demand of 0.08:
     **8 %**.
   - `ARSPD_USE 1` (TECS flies on SITL's simulated airspeed sensor) and `Q_TAILSIT_RAT_FW 50`
     (the declared default, written out because an unset value is replaced by
     Q_TAILSIT_ANGLE / (Q_TRANSITION_MS/2) = 18 °/s, a slow tip-over that sinks the aircraft).

**Tuning steps, in the order they were taken** (every flight free-run on real SITL):

1. CRUISE on FLTMODE2 with `Q_TAILSIT_ENABLE 2`: the firmware's tailsitter logic tips the aircraft
   over ("Transition FW done") and back up ("Transition VTOL done") reliably from the first run.
   The copter rate controller keeps flying in the plane modes, on motors and flaps.
2. Hand-set airspeeds (18/21/25 and 22/26/30 m/s) and TRIM_THROTTLE 10 on the example as it was
   (CG x = -0.259 m): every run departed in pitch 2–3 s into plane flight, then in yaw, and
   crashed, with the flaps at their ±25° stops and the motor pairs at their limits. The bake
   explained it: the aero pitch-up moment at 20 m/s and α = 10° about that CG (+0.42 N·m) used up
   nearly all the flap authority (about 0.52 N·m), and the divergence time was about 45 ms.
3. The propellers' thrust in axial flow (item 5 above). Necessary, not sufficient: the departure
   stayed.
4. The CG moved forward in experiments: at -0.240 m it flew but used 21° of the 25° flap travel;
   at -0.220 and -0.198 m it flew with 5–6°, at -0.177 m (ahead of the neutral point) with 18°
   (one run each, #36, issue comment). The owner chose to move the mass
   layout: battery to the nose, the flight controller and the "ESC, receiver, wiring" box right
   behind it (`examples/x-tail-tailsitter/aircraft.yaml`), CG -0.220 m. Pitch inertia grew from
   0.0144 to 0.0196 kg·m², and the profile's rate gains for the copter roll and pitch axes with it.
5. The airspeeds and the trim throttle derived from the tables (item 6) instead of set by hand.

**Seen in flight** (`scripts/sitl-transition.sh`, quick bake, the parameter file above; per
phase, as the test prints it, from the first of two consecutive runs; the second agreed to within
0.1 m and 0.1 m/s, and in pitch and bank to within 0.5°; α at the start of the tip-over, at almost
no airspeed, reached 87° instead of 83°):

| phase | duration s | height m | airspeed m/s | pitch ° | bank ° | α ° |
|---|---|---|---|---|---|---|
| hover at 40 m | 5.0 | 40.0 .. 40.4 | 0.1 .. 0.9 | 89.8 .. 89.9 | -0.1 | (no flow) |
| tip-over (CRUISE until the nose is 60° from up) | 2.1 | 40.4 .. 41.5 | 0.1 .. 12.2 | 30 .. 90 | -0.3 .. -0.1 | 14 .. 83 |
| settling at cruise speed | 5.0 | 38.2 .. 43.3 | 12.3 .. 28.4 | -0.8 .. 29.9 | -0.8 .. -0.1 | -0.9 .. 14.0 |
| straight and level | 20.0 | 38.1 .. 39.4 | 25.8 .. 28.4 | 4.6 .. 6.3 | -0.5 .. 0.1 | 5.1 .. 6.2 |
| tip back (QHOVER until 20° from up) | 2.2 | 39.4 .. 52.3 | 18.3 .. 26.4 | 6 .. 70 | -0.1 .. 0.0 | 6 .. 26 |
| hover again | 5.0 | 52.4 .. 63.9 | 1.8 .. 18.3 | 70 .. 90 | -0.2 .. -0.1 | |
| QLAND to touchdown, disarmed | 52.5 | 0 .. 61.6 | 0 .. 1.8 | 86 .. 90 | -0.2 .. 0.2 | |

The flaps moved at most 5.4°; in level flight the motors' differential (0.21 / 0.30 command on the
two pairs) holds the unstable pitch more than the flaps do. The tip back up is a zoom climb of
about 24 m as the speed bleeds off. In level flight the aircraft settles at 26 m/s, faster than
AIRSPEED_CRUISE 24 m/s; why was not investigated (SITL's airspeed sensor, its density at the
584 m home altitude against the physics' sea-level air, and TECS's own trim are candidates).

"Real" here means computed from the real geometry with established solvers. At this size, stall and transition remain the least trustworthy region even with CFD, so the comparison against a printed aircraft still matters.

## When a bake becomes stale

| You change | Mass bake | Aero bake |
|---|---|---|
| Battery or any part position | still valid | still valid |
| Print material or infill | rerun | still valid |
| Skin in Blender | rerun | rerun |
| Skeleton (e.g. wing span) | rerun once the skin follows | rerun |

Aero moments are stored about a fixed reference point and shifted to the current CG at runtime. That is why moving the CG never invalidates an aero bake.

## Architecture impact

- New module **`bake`**, running on the host as a background job with progress shown in the browser. Solvers (XFOIL, AVL/VSPAERO, OpenFOAM) run in Docker behind one interface: geometry in, tables out. A solver can be replaced without touching the physics.
- Results are stored in the aircraft directory under `baked/`, keyed by a hash of their inputs. Staleness is a hash mismatch.
- `SimModel` carries the structure mass properties and the coefficient tables (`SimModel.aero`, since #15). In `physics`, a table-based aero `ForceSource` adds the aerodynamics (there was no drag term before).
- The flight loop, firmware link and Blender addon do not change.

## To validate early
- Run one X-wing through both bake levels and compare them. This tells us how much to trust the quick bake and what a full bake really costs in time and hardware.
- Check how reliably meshes coming out of Blender are watertight and can be meshed for CFD without manual cleanup.
- Check that the computed structure mass matches a sliced and weighed test print.
