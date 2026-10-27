import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';

export default defineConfig({
  plugins: [react()],
  server: {
    host: true,
    port: 5173,
    // Control server (server/control-server.mjs): starts robots and RMF. xfwd lets it see who is asking.
    proxy: { '/api': { target: 'http://127.0.0.1:8787', xfwd: true } },
  },
});
