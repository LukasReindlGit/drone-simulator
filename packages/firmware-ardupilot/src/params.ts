// ArduPilot parameter sets and the parameter file format SITL reads with --defaults.

/** Parameter name → value, in the order they should be written. */
export type ParamSet = ReadonlyMap<string, number>;

const NAME = /^[A-Z][A-Z0-9_]{0,15}$/;

/**
 * Writes a parameter file: one `NAME value` per line, `#` comments. ArduPilot reads this format
 * with `--defaults` (AP_Param::load_defaults_file). Names are at most 16 characters
 * (AP_MAX_NAME_SIZE). Throws for a bad name or a non-finite value instead of writing a file SITL
 * would reject or misread.
 */
export function formatParamFile(params: ParamSet, header: readonly string[] = []): string {
  const lines = header.map((h) => (h === "" ? "#" : `# ${h}`));
  for (const [name, value] of params) {
    if (!NAME.test(name)) throw new RangeError(`bad parameter name: ${name}`);
    if (!Number.isFinite(value)) throw new RangeError(`${name}: value ${value} is not finite`);
    lines.push(`${name} ${value}`);
  }
  return `${lines.join("\n")}\n`;
}
