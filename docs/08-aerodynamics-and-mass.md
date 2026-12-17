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
