const { defineConfig } = require("@playwright/test");
const path = require("path");
const evidence = path.resolve(__dirname, "../test-results/upperbody-preparation");
module.exports = defineConfig({
  testDir: __dirname, testMatch: "preview.spec.cjs", workers: 1,
  reporter: [["list"], ["junit", { outputFile: path.join(evidence, "browser-junit.xml") }]],
  outputDir: path.join(evidence, "browser-results"),
  use: { baseURL: "http://127.0.0.1:4186", launchOptions: process.env.PW_CHROMIUM_PATH ? { executablePath: process.env.PW_CHROMIUM_PATH } : {} },
  projects: [
    { name: "1280x800", use: { viewport: { width: 1280, height: 800 } } },
    { name: "1920x1200", use: { viewport: { width: 1920, height: 1200 } } },
  ],
  webServer: { command: "node preparation/serve-preview.cjs", cwd: path.resolve(__dirname, ".."), url: "http://127.0.0.1:4186", reuseExistingServer: false },
});
