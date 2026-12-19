/**
 * The classic scripts in web/public/ros/ (loaded by index.html, before the React bundle) share one global scope with
 * every later script. A top-level `const navigator` there hid the browser's window.navigator from the whole app: the
 * gamepad was never found, `npm run dev` stayed blank, the support package had no user agent (#122).
 *
 * This test loads the scripts the way the page does, in the order of index.html, then checks from a later script that
 * every browser global name still resolves to the browser's own value. It covers any top-level binding (const, let,
 * class, var, function), not only `navigator`, and any script added to index.html later.
 */
import fs from "fs";
import path from "path";

const { JSDOM, VirtualConsole } = require("jsdom");
const acorn = require("acorn");

const PUBLIC_DIR = path.join(__dirname, "..", "..", "public");

// easeljs asks for a canvas context, which jsdom does not implement. Those
// "Not implemented" messages are expected here, so the page console is muted.
const quietConsole = () => new VirtualConsole();

function classicScripts() {
  const html = fs.readFileSync(path.join(PUBLIC_DIR, "index.html"), "utf8");
  return [...html.matchAll(/<script\b[^>]*\bsrc="([^"]+)"/g)]
    .map((m) => m[1])
    .filter((src) => !/^(https?:)?\/\//.test(src))
    .map((src) => src.replace(/^\.?\//, ""));
}

// Browser global names: everything on a jsdom window and its prototypes, plus the
// browser list ESLint uses (it knows names jsdom does not implement, such as
// requestIdleCallback or speechSynthesis).
function browserGlobalNames(window) {
  const names = new Set();
  for (let o = window; o; o = Object.getPrototypeOf(o)) {
    Object.getOwnPropertyNames(o).forEach((n) => names.add(n));
  }
  Object.keys(require("globals").browser).forEach((n) => names.add(n));
  return [...names].filter((n) => /^[A-Za-z_$][\w$]*$/.test(n));
}

// Two scripts run in the page. SNAPSHOT runs first and records, for each name,
// whether the window has it and its value. PROBE runs after the classic scripts
// and reads each bare name from global scope (indirect eval sees global lexical
// bindings). A clash is:
//  - a name the window had, now resolving to another value: a const/let/class
//    hiding it, or a top-level function or var replacing window[name] itself;
//  - a name the window did not have (a browser API jsdom lacks, from the ESLint
//    list), now resolving at all: a script declared it;
//  - a ReferenceError: a binding declared but never initialised.
const SNAPSHOT = `
  window.__before = {};
  window.__names.forEach(function (name) {
    var entry = { has: false, value: undefined };
    try {
      entry.has = name in window;
      if (entry.has) entry.value = window[name];
    } catch (e) {
      entry.has = "throws"; // a getter jsdom cannot serve (e.g. an API it does not support)
    }
    window.__before[name] = entry;
  });
`;

const PROBE = `
  window.__shadowed = window.__names.filter(function (name) {
    var before = window.__before[name];
    if (before.has === "throws") return false;
    try {
      var now = (0, eval)(name);
      return before.has ? !Object.is(now, before.value) : true;
    } catch (e) {
      return before.has ? e instanceof ReferenceError : false;
    }
  });
`;

function shadowedNames(scriptSources) {
  const dom = new JSDOM(
    "<!DOCTYPE html><html><head></head><body></body></html>",
    {
      url: "http://localhost/",
      runScripts: "dangerously",
      pretendToBeVisual: true,
      virtualConsole: quietConsole(),
    },
  );
  const { window } = dom;
  // A library that throws part-way (no canvas in jsdom) still declares its
  // top-level names, which is what this test is about.
  window.addEventListener("error", (event) => event.preventDefault());
  window.__names = browserGlobalNames(window);
  // Guard: an empty or tiny list would make every check pass.
  expect(window.__names.length).toBeGreaterThan(600);
  expect(window.__names).toEqual(
    expect.arrayContaining(["navigator", "location", "history", "performance"]),
  );
  const run = (code) => {
    const script = window.document.createElement("script");
    script.textContent = code;
    window.document.head.appendChild(script);
  };
  run(SNAPSHOT);
  scriptSources.forEach(run);
  run(PROBE);
  const found = [...window.__shadowed];
  window.close();
  return found;
}

// Static side: the names each script declares at its top level. jsdom does not
// model a top-level function or var replacing an existing window property (a
// browser does), so this catches those by name, for every script of index.html.
function topLevelNames(code) {
  const ast = acorn.parse(code, {
    ecmaVersion: "latest",
    sourceType: "script",
  });
  const names = [];
  for (const node of ast.body) {
    if (node.type === "VariableDeclaration") {
      node.declarations.forEach(
        (d) =>
          d.id.type === "Identifier" && names.push(`${node.kind} ${d.id.name}`),
      );
    } else if (node.type === "FunctionDeclaration") {
      names.push(`function ${node.id.name}`);
    } else if (node.type === "ClassDeclaration") {
      names.push(`class ${node.id.name}`);
    }
  }
  return names;
}

function clashingTopLevelNames(code, browserNames) {
  return topLevelNames(code).filter((entry) =>
    browserNames.has(entry.split(" ")[1]),
  );
}

const loadedSources = () =>
  classicScripts().map((rel) =>
    fs.readFileSync(path.join(PUBLIC_DIR, rel), "utf8"),
  );

describe("classic scripts in web/public do not hide browser globals (#122)", () => {
  it("index.html loads the ROS map scripts, nav2d.js included", () => {
    expect(classicScripts()).toEqual(
      expect.arrayContaining(["ros/nav2d.js", "ros/ros2d.js", "ros/roslib.js"]),
    );
  });

  it("after every script of index.html, each browser global still resolves to the browser's own value", () => {
    expect(shadowedNames(loadedSources())).toEqual([]);
  });

  // jsdom has no Gamepad API, so the Joystick's getGamepads is checked by hand in a
  // real browser (#122); here: the bare name is the browser's object, with a userAgent.
  it("navigator in particular is the browser's object, as the Joystick and the support package read it", () => {
    const dom = new JSDOM("", {
      url: "http://localhost/",
      runScripts: "dangerously",
      virtualConsole: quietConsole(),
    });
    const { window } = dom;
    window.addEventListener("error", (event) => event.preventDefault());
    for (const code of loadedSources()) {
      const script = window.document.createElement("script");
      script.textContent = code;
      window.document.head.appendChild(script);
    }
    const probe = window.document.createElement("script");
    probe.textContent =
      "window.__nav = navigator; window.__ua = typeof navigator.userAgent;";
    window.document.head.appendChild(probe);
    expect(window.__nav).toBe(window.navigator);
    expect(window.__ua).toBe("string");
    window.close();
  });

  it("no script of index.html declares a browser global name at its top level (const, let, var, function, class)", () => {
    const browserNames = new Set(browserGlobalNames(new JSDOM("").window));
    const found = classicScripts().flatMap((rel) =>
      clashingTopLevelNames(
        fs.readFileSync(path.join(PUBLIC_DIR, rel), "utf8"),
        browserNames,
      ).map((e) => `${rel}: ${e}`),
    );
    expect(found).toEqual([]);
  });

  it("the static check itself finds each kind of declaration (guards against a check that always passes)", () => {
    const browserNames = new Set(browserGlobalNames(new JSDOM("").window));
    const code = [
      "const navigator = () => {};",
      "let location = 1;",
      "var requestIdleCallback = 1;",
      "function screen() {}",
      "class History {}",
      "const startNavigator = () => {};",
    ].join("\n");
    expect(clashingTopLevelNames(code, browserNames)).toEqual([
      "const navigator",
      "let location",
      "var requestIdleCallback",
      "function screen",
      "class History",
    ]);
  });

  it("the probe itself finds a shadowing binding (guards against a probe that always passes)", () => {
    expect(
      shadowedNames([
        "const navigator = () => {};",
        "let location = 1;",
        "class History {}",
        "var requestIdleCallback = 1;",
      ]),
      // A top-level function replacing window[name] is left to the static check: jsdom does not model it.
    ).toEqual(
      expect.arrayContaining([
        "navigator",
        "location",
        "History",
        "requestIdleCallback",
      ]),
    );
  });
});
