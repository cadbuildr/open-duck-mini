import react from "@vitejs/plugin-react";
import { defineConfig, type Plugin } from "vite";

// site/index.html must open straight from disk (file://): Chrome refuses ES-module scripts there, so the app is one
// classic IIFE bundle loaded with `defer`, all paths relative (base "./").
const classicScript = (): Plugin => ({
  name: "classic-script",
  enforce: "post",
  transformIndexHtml: (html) => html.replace(/<script type="module" crossorigin/g, "<script defer").replace(/ crossorigin/g, ""),
});

export default defineConfig({
  base: "./",
  plugins: [react(), classicScript()],
  server: { host: "0.0.0.0", port: 3012 },
  build: {
    outDir: "../site",
    emptyOutDir: true,
    assetsDir: "static",
    modulePreload: false,
    rollupOptions: { output: { format: "iife", inlineDynamicImports: true, entryFileNames: "static/app.js" } },
  },
});
