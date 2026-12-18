# Solver output fixtures

Real output of the programs in `docker/aero` (image `drone-sim-aero:xfoil6.99-avl3.52`), kept so the
parsers are tested against what the solvers really write, without the solvers.

- `xfoil-naca0012-re1e5.txt`, `xfoil-naca0012-re4e4.txt`: XFOIL 6.99 polars (`PWRT`) of the script
  `xfoilScript("NACA 0012", 1e5 | 4e4, ...)` writes: 0 to 20° and, from a fresh boundary layer,
  0 to -20°, in 0.5° steps.
- `avl-fin.avl` with `avl-fin-sideslip.txt`: AVL 3.52, a lone vertical fin at α = 0, β = 10°: the
  output of `FN` (surface forces), then of `FT` (total forces).
- `avl-wing.avl` with `avl-wing-a4-b3.txt`: AVL 3.52, a flat wing of two surfaces at α = 4°,
  β = 3°: `FN`, then `FT`.
