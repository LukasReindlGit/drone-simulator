import { expect, test } from "vitest";
import { Catalog } from "./index.js";

const FC = `
parts:
  - id: fc
    name: A flight controller
    kind: component
    mass_kg: 0.01
    sources:
      - { url: "https://example.com/fc", retrieved: "2026-12-17" }
`;

test("a snapshot holds the values and the catalog id, without name and sources", () => {
  expect(Catalog.parse([FC]).snapshot("fc")).toEqual({
    catalog: "fc",
    kind: "component",
    mass_kg: 0.01,
  });
});

test("lists by kind", () => {
  expect(Catalog.parse([FC]).list("battery")).toEqual([]);
  expect(Catalog.parse([FC]).list("component")).toHaveLength(1);
});

test("a servo part has its speed, positive", () => {
  const servo = FC.replace("kind: component", "kind: servo\n    speed_s_per_60deg: 0.08");
  expect(Catalog.parse([servo]).snapshot("fc")).toEqual({
    catalog: "fc",
    kind: "servo",
    mass_kg: 0.01,
    speed_s_per_60deg: 0.08,
  });
  expect(() => Catalog.parse([FC.replace("kind: component", "kind: servo")])).toThrow();
  expect(() =>
    Catalog.parse([FC.replace("kind: component", "kind: servo\n    speed_s_per_60deg: 0")]),
  ).toThrow();
});

test("rejects duplicate ids, unknown ids, unknown keys and entries without a source", () => {
  expect(() => Catalog.parse([FC, FC])).toThrow('duplicate catalog id "fc"');
  expect(() => Catalog.parse([FC]).get("gps")).toThrow('no catalog part "gps"');
  expect(() => Catalog.parse([FC.replace("mass_kg", "mass_g")])).toThrow();
  expect(() => Catalog.parse([FC.replace(/sources:[\s\S]*$/, "sources: []\n")])).toThrow(
    "every catalog entry needs a source",
  );
});
