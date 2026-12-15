// Uses the existing project's webpack/Babel/React dependencies, no new packages.
const path = require("path");
const fs = require("fs");
process.env.NODE_ENV = "development";
const webpack = require("webpack");
const output = path.resolve(__dirname, "../test-results/upperbody-preparation");
fs.mkdirSync(output, { recursive: true });
fs.writeFileSync(path.join(output, "index.html"), '<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Fixture-only upperbody UI preparation</title><style>body{margin:0;background:#f4f6fa}section{background:white;border:1px solid #c9d3e2;border-radius:8px;padding:16px;margin:16px 0}button,select{padding:8px;margin:4px}button:disabled{opacity:.5}td,th{text-align:left;padding:6px 16px 6px 0}p{line-height:1.5}</style><div id="root"></div><script src="/bundle.js"></script></html>');
webpack({ mode: "development", devtool: false,
  entry: path.join(__dirname, "preview-entry.jsx"), output: { path: output, filename: "bundle.js" },
  resolve: { extensions: [".js", ".jsx"] },
  module: { rules: [{ test: /\.jsx?$/, exclude: /node_modules/,
    use: { loader: require.resolve("babel-loader"), options: { presets: [require.resolve("babel-preset-react-app")] } } }] },
}, (err, stats) => {
  if (err || stats.hasErrors()) { process.stderr.write(String(err || stats.toString({ all: false, errors: true }))); process.exitCode = 1; }
  else console.log("Fixture preview built at " + output);
});
