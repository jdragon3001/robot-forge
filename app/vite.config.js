import {defineConfig} from 'vite';
export default defineConfig({base: './', build: {target: 'es2023', chunkSizeWarningLimit: 4000, assetsInlineLimit: 0}});
