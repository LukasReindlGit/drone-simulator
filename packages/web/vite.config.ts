import { defineConfig } from "vite";

// The host serves the build output (packages/web/site) as static files.
export default defineConfig({
  root: import.meta.dirname,
  build: { outDir: "site", emptyOutDir: true },
});
