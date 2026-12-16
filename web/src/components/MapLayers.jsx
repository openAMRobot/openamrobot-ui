import React, { useEffect, useState } from "react";

const DEFAULT_VISIBLE = {
  map: true,
  costmap: false,
  costmapLocal: false,
  scan: false,
  path: true,
  goal: true,
  waypoints: true,
  zones: true,
  robotTrail: false,
};

const DEFAULT_OPACITY = {
  costmap: 0.35,
  costmapLocal: 0.35,
  scan: 0.32,
  path: 0.95,
  robotTrail: 0.65,
};

const COSTMAP_GLOBAL_TITLE =
  "Global costmap — obstacle map covering the whole area";
const COSTMAP_LOCAL_TITLE =
  "Local costmap — obstacle map covering the area right around the robot";

const TOGGLES = [
  ["map", "Map"],
  ["costmap", "Obstacles (wide)", COSTMAP_GLOBAL_TITLE],
  ["costmapLocal", "Obstacles (near)", COSTMAP_LOCAL_TITLE],
  ["scan", "Laser"],
  ["path", "Path"],
  ["goal", "Goal"],
  ["waypoints", "Waypoints"],
  ["zones", "Zones"],
  ["robotTrail", "Trail"],
];

const OPACITY = [
  ["costmap", "Obstacles (wide)", COSTMAP_GLOBAL_TITLE],
  ["costmapLocal", "Obstacles (near)", COSTMAP_LOCAL_TITLE],
  ["scan", "Laser"],
  ["path", "Path"],
  ["robotTrail", "Trail"],
];

const MapLayers = () => {
  const [visible, setVisible] = useState(DEFAULT_VISIBLE);
  const [opacity, setOpacity] = useState(DEFAULT_OPACITY);
  const [hasLaserData, setHasLaserData] = useState(false);

  useEffect(() => {
    if (!visible.scan) return;
    const update = () => {
      const lastDrawn = window.NAV2D?.scanLastDrawnAt;
      const fresh = lastDrawn != null && performance.now() - lastDrawn <= 2000;
      setHasLaserData(fresh);
      if (!fresh) window.NAV2D?.scanShape?.graphics.clear();
    };
    update();
    const timer = setInterval(update, 500);
    return () => clearInterval(timer);
  }, [visible.scan]);

  useEffect(() => {
    if (!window.NAV2D) return;
    Object.entries(visible).forEach(([layer, enabled]) => {
      window.NAV2D.setLayerVisible?.(layer, enabled);
    });
    Object.entries(opacity).forEach(([layer, value]) => {
      window.NAV2D.setLayerOpacity?.(layer, value);
    });
  }, [visible, opacity]);

  return (
    <div className="dashboard-card px-3 py-2 font-[RobotoMono]" data-tour="map-layers">
      <div className="mb-1.5 flex items-center gap-3">
        <p className="shrink-0 text-xs uppercase tracking-wider text-themeTextGray">
          Layers
        </p>
        <div className="grid min-w-0 flex-1 grid-cols-3 gap-1.5 sm:grid-cols-5 xl:grid-cols-9">
          {TOGGLES.map(([key, label, title]) => (
            <label
              key={key}
              title={title}
              className={`flex min-h-[24px] items-center gap-1.5 rounded-md px-2 py-0.5 text-xs ${
                visible[key]
                  ? "bg-themeBlue/10 text-themeBlue"
                  : "bg-bgSurface text-themeTextGray"
              }`}
            >
              <input
                type="checkbox"
                checked={visible[key]}
                onChange={(e) =>
                  setVisible((prev) => ({ ...prev, [key]: e.target.checked }))
                }
                className="accent-themeBlue"
              />
              {label}
            </label>
          ))}
        </div>
        <button
          onClick={() => {
            setVisible(DEFAULT_VISIBLE);
            setOpacity(DEFAULT_OPACITY);
          }}
          className="shrink-0 text-[10px] font-semibold text-themeBlue hover:underline"
        >
          Reset
        </button>
      </div>

      {visible.scan && !hasLaserData && (
        <p role="status" className="mb-1 text-[10px] text-themeTextGray">
          No scan data in the map frame
        </p>
      )}
      <div className="grid grid-cols-2 gap-x-3 gap-y-1 xl:grid-cols-4">
        {OPACITY.map(([key, label, title]) => (
          <label
            key={key}
            title={title}
            className="text-[10px] uppercase text-themeTextGray"
          >
            <div className="flex justify-between">
              <span>{label}</span>
              <span>{Math.round(opacity[key] * 100)}%</span>
            </div>
            <input
              type="range"
              min="0.05"
              max="1"
              step="0.05"
              value={opacity[key]}
              onChange={(e) =>
                setOpacity((prev) => ({
                  ...prev,
                  [key]: parseFloat(e.target.value),
                }))
              }
              className="w-full accent-themeBlue"
            />
          </label>
        ))}
      </div>
    </div>
  );
};

export default MapLayers;
