// Bake jobs: mass properties and aero coefficient tables. See docs/08-aerodynamics-and-mass.md.

export { aeroInputHash, aeroTablesPath, bakeAero, canonicalJson } from "./cache.js";
export {
  type AeroGeometry,
  type AeroPanel,
  type AeroReference,
  aeroGeometry,
  PLACEHOLDER_AIRFOIL,
  panelAreaM2,
  panelMac,
  panelSpanM,
} from "./geometry.js";
export {
  fullRangeSection,
  type PolarPoint,
  type SectionCoefficients,
  viterna,
  viternaCdMax,
} from "./poststall.js";
export {
  type AeroGrid,
  type AeroSolver,
  type AeroTables,
  COEFFICIENTS,
  type CoefficientName,
  checkTables,
} from "./tables.js";
