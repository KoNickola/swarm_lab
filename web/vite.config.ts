import { defineConfig, loadEnv } from "vite";
import react from "@vitejs/plugin-react";

export default defineConfig(({ mode }) => ({
  plugins: [react()],
  server: {
    proxy: { "/api": `http://127.0.0.1:${loadEnv(mode, ".", "SWARM_WEB_").SWARM_WEB_BRIDGE_PORT ?? 8765}` },
  },
  build: {
    rollupOptions: {
      output: {
        manualChunks(id) {
          if (id.includes("/node_modules/three/")) return "three";
          if (
            id.includes("/node_modules/react/") ||
            id.includes("/node_modules/react-dom/")
          )
            return "react";
        },
      },
    },
  },
}));
