import { defineConfig } from 'vite';

export default defineConfig({
  base: '/Gemini-12-26/',
  server: {
    host: '0.0.0.0',
    port: 5173,
    strictPort: true,
  },
  build: {
    target: 'es2022',
    sourcemap: true,
  },
});
