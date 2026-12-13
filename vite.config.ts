import { defineConfig } from "vitest/config";

export default defineConfig({
  // Relative asset paths, so the built app works from any folder or host path.
  base: "./",
  // three.js alone is about 700 kB minified; one bundle is fine for a desktop tool.
  build: { chunkSizeWarningLimit: 1000 },
  oxc: { jsx: { runtime: "automatic", importSource: "preact" } },
  test: { environment: "node", include: ["test/**/*.test.ts"] },
});
