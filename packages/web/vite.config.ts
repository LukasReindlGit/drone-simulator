import { defineConfig } from "vite";

// The host serves the build output (packages/web/site) as static files. `base: "./"`: every URL in
// the build is relative, so the page also works under a path prefix such as /sim/ (#28).
export default defineConfig({
  root: import.meta.dirname,
  base: "./",
  build: { outDir: "site", emptyOutDir: true },
});
