// The migration mechanism against a fixture file. It lives here because `aircraft` does no I/O.
import { readFile } from "node:fs/promises";
import { aircraftSchema, type Migration, migrateDocument } from "@drone-sim/aircraft";
import { expect, test } from "vitest";
import { parse } from "yaml";

const fixture = async (): Promise<unknown> =>
  parse(await readFile(new URL("../../aircraft/fixtures/test-v0.yaml", import.meta.url), "utf8"));

const renameTitle: Migration = {
  from: 0,
  migrate({ title, ...rest }) {
    return { ...rest, name: title };
  },
};

test("the v0 fixture is not a valid v1 file as it is", async () => {
  expect(aircraftSchema.safeParse(await fixture()).success).toBe(false);
});

test("the v0 fixture migrates to a valid v1 aircraft", async () => {
  const migrated = aircraftSchema.parse(migrateDocument(await fixture(), [renameTitle], 1));
  expect(migrated.version).toBe(1);
  expect(migrated.name).toBe("from-v0");
});
