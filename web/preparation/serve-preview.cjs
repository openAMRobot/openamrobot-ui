// Loopback static fixture server. No command API and no network proxy.
const http = require("http"), fs = require("fs"), path = require("path");
const root = path.resolve(__dirname, "../test-results/upperbody-preparation");
http.createServer((req, res) => {
  const pathname = new URL(req.url, "http://127.0.0.1").pathname;
  const name = pathname === "/" ? "index.html" : pathname === "/bundle.js" ? "bundle.js" : null;
  if (!name) { res.writeHead(404); res.end(); return; }
  const file = path.join(root, name);
  if (!fs.existsSync(file)) { res.writeHead(503); res.end("Build the fixture preview first"); return; }
  res.writeHead(200, { "Content-Type": name.endsWith(".js") ? "application/javascript" : "text/html" });
  fs.createReadStream(file).pipe(res);
}).listen(4186, "127.0.0.1", () => console.log("Fixture preview: http://127.0.0.1:4186"));
