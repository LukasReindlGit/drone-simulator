import { expect, test } from "vitest";

test("package loads", async () => {
  await expect(import("./index.js")).resolves.toBeDefined();
});
