// Bake jobs: mass properties and aero coefficient tables. See docs/08-aerodynamics-and-mass.md.

export { type AvlCase, type AvlSurfaceForce, runAvl } from "./avl.js";
export { bodyForce } from "./body.js";
export { aeroInputHash, aeroTablesPath, bakeAero, canonicalJson } from "./cache.js";
export {
  type AeroBody,
  type AeroGeometry,
  type AeroPanel,
  type AeroReference,
  aeroGeometry,
  PLACEHOLDER_AIRFOIL,
  panelAreaM2,
  panelMac,
  panelSpanM,
} from "./geometry.js";
export { coefficientPlot, type Series } from "./plot.js";
export {
  fullRangeSection,
  type PolarPoint,
  type SectionCoefficients,
  viterna,
  viternaCdMax,
} from "./poststall.js";
export {
  aircraftCoefficients,
  type PanelModel,
  QUICK_GRID,
  type QuickBakeReport,
  QuickSolver,
  type QuickSolverPrograms,
} from "./quick.js";
export {
  type AeroGrid,
  type AeroSolver,
  type AeroTables,
  COEFFICIENTS,
  type CoefficientName,
  checkTables,
} from "./tables.js";
export { runXfoil } from "./xfoil.js";
