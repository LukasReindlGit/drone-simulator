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
| Sees the body shape and fillets? | No | Yes |
| Duration | seconds to a minute | likely hours |
| For | iterating on a design | the check before printing |

The UI always shows which level a flight is using.

### Quick bake: solvers and method ([#14](https://github.com/LukasReindlGit/drone-simulator/issues/14), in progress)

**Status: partly built, and nothing here has run against a solver yet.** The solver image
(`docker/aero`) is written but has not been built. Built and unit-tested in `packages/bake`: the
geometry, the post-stall section model, the table format with the solver interface, and the cache.
The solver adapters, the strip build-up and the example bake are still to come.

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

**Method (planned; not yet verified against the solvers):**
1. *Sections.* XFOIL polar per airfoil and Reynolds number, from zero up to stall in both
   directions. Beyond stall up to 90°: Viterna and Corrigan (NASA CP-2230, 1982), with
   C_D,max = 1.11 + 0.018·AR (`packages/bake/src/poststall.ts`). Beyond 90°, the flow comes from the
   trailing edge. Named approximation: the mirror image of forward flow, exact for a flat plate's
   normal-force model.
2. *Full envelope by strips.* Each panel is split into spanwise strips. At every (α, β, V) a strip
   takes the part of the air-relative velocity that lies in its section plane: the spanwise part is
   dropped (independence principle). That gives the strip's own angle of attack, whatever the
   panel's angle around the body. The section coefficients come from step 1. The forces are summed
   about the reference point. This is what makes α beyond 90° and any β possible.
3. *3D effects and interference from AVL.* AVL flies the whole aircraft, both X's as eight surfaces,
   at small α and β. For each panel, the ratio of AVL's normal-force slope to the strip model's
   two-dimensional slope scales that panel's attached-flow lift. This carries the finite span and
   the main X's downwash and sidewash on the tail X into the attached range. **Beyond stall the
   interference between the X's is ignored** (named approximation): the tail X sees the free
   stream, not the main X's separated wake.
4. *Not in the quick bake:* the fuselage (its axial and crossflow drag), as the table above says
   (the quick bake does not see the body shape). The flaps are also left out; they join as one more
   table axis with the control surfaces issue.

### What cannot be fully precalculated
- **Prop wash.** How much air the props blow over the wings depends on throttle at that instant, and in hover it is most of the airflow. The bake provides the coefficients; the flight loop computes the local airflow from a propeller model and applies them to it.
- **Control surfaces**, if we add them, become one more axis of the tables.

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
- `SimModel` carries the structure mass properties and the coefficient tables. In `physics`, a table-based aero `ForceSource` replaces the single drag term.
- The flight loop, firmware link and Blender addon do not change.

## To validate early
- Run one X-wing through both bake levels and compare them. This tells us how much to trust the quick bake and what a full bake really costs in time and hardware.
- Check how reliably meshes coming out of Blender are watertight and can be meshed for CFD without manual cleanup.
- Check that the computed structure mass matches a sliced and weighed test print.
