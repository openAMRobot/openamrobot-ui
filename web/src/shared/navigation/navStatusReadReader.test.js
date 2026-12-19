/**
 * #107: /navigation/status is display-only for the Navigation card. No mission,
 * waypoint queue, Blockly or dock standby source may name the topic: they stay
 * on the action status topic.
 */
import fs from "fs";
import path from "path";

const SRC = path.resolve(__dirname, "../..");

const listSources = (dir) =>
  fs.readdirSync(dir, { withFileTypes: true }).flatMap((entry) => {
    const full = path.join(dir, entry.name);
    if (entry.isDirectory()) return listSources(full);
    if (!/\.(js|jsx)$/.test(entry.name) || /\.test\.(js|jsx)$/.test(entry.name)) return [];
    return [full];
  });

it("only the Navigation card and its helpers name /navigation/status", () => {
  const naming = listSources(SRC)
    .filter((file) => {
      const text = fs.readFileSync(file, "utf8");
      return /NAVIGATION_STATUS_TOPIC|"\/navigation\/status"/.test(text);
    })
    .map((file) => path.relative(SRC, file).split(path.sep).join("/"))
    .sort();
  expect(naming).toEqual([
    "components/NavStatus.jsx",
    "shared/constants/index.js",
  ]);
});
