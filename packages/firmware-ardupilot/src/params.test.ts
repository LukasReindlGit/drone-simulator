import { expect, test } from "vitest";
import { formatParamFile } from "./params.js";

test("one NAME value per line, in order, header as comments", () => {
  const text = formatParamFile(
    new Map([
      ["Q_ENABLE", 1],
      ["Q_M_THST_HOVER", 0.284],
    ]),
    ["made by a test", ""],
  );
  expect(text).toBe("# made by a test\n#\nQ_ENABLE 1\nQ_M_THST_HOVER 0.284\n");
});

test("rejects names ArduPilot would not accept and non-finite values", () => {
  expect(() => formatParamFile(new Map([["q_enable", 1]]))).toThrow("bad parameter name");
  expect(() => formatParamFile(new Map([["A_NAME_LONGER_THAN_16", 1]]))).toThrow(
    "bad parameter name",
  );
  expect(() => formatParamFile(new Map([["Q ENABLE", 1]]))).toThrow("bad parameter name");
  expect(() => formatParamFile(new Map([["Q_ENABLE", Number.NaN]]))).toThrow("not finite");
  expect(() => formatParamFile(new Map([["Q_ENABLE", Number.POSITIVE_INFINITY]]))).toThrow(
    "not finite",
  );
  // 16 characters is the limit (AP_MAX_NAME_SIZE), not over it.
  expect(() => formatParamFile(new Map([["ABCDEFGHIJKLMNOP", 1]]))).not.toThrow();
});
