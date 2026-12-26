import { defineConfig } from 'vite';

export default defineConfig({
  worker: { format: 'es' },
  // Passes /robot on to the robot's router, so another device (the Deck) needs only this address.
  server: { proxy: { '/robot': { target: 'ws://kiwi:7582', ws: true, rewrite: () => '/' } } },
  // The library starts module Workers next to its own files; pre-bundling would break those paths.
  optimizeDeps: { exclude: ['zenoh-ros-web'], include: ['three'] },
});
