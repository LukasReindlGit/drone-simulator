import { fileURLToPath } from "node:url";
import { expect, test } from "vitest";
import { loadAircraftDirectory, loadCatalogDirectory } from "./aircraft-store.js";

const fromRoot = (path: string) => fileURLToPath(new URL(`../../../${path}`, import.meta.url));
const catalog = () => loadCatalogDirectory(fromRoot("packages/catalog/data"));

test("the catalog has 3-5 batteries and a propulsion set, each with a source", async () => {
  const parts = await catalog();
  expect(parts.list("battery").length).toBeGreaterThanOrEqual(3);
  expect(parts.list("battery").length).toBeLessThanOrEqual(5);
  expect(parts.list("propulsion").length).toBeGreaterThanOrEqual(1);
  for (const entry of parts.list()) expect(entry.sources.length).toBeGreaterThan(0);
});

test("the example aircraft loads", async () => {
  const { aircraft, skeleton } = await loadAircraftDirectory(
    fromRoot("examples/x-wing-tailsitter"),
  );
  expect(aircraft.name).toBe("x-wing-tailsitter");
  expect(skeleton.wings).toHaveLength(4);
  expect(skeleton.slots).toHaveLength(4);
});

test("the example's catalog snapshots match the catalog", async () => {
  const parts = await catalog();
  const { aircraft } = await loadAircraftDirectory(fromRoot("examples/x-wing-tailsitter"));
  const snapshots = Object.values(aircraft.parts).filter((p) => p.catalog !== undefined);
  expect(snapshots).toHaveLength(2);
  for (const part of snapshots) expect(part).toEqual(parts.snapshot(part.catalog ?? ""));
});
