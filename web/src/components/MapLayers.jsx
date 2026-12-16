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
      <div className="mb-2 flex items-center justify-between gap-3">
        <h2 id="map-layers-heading" className="text-xs uppercase tracking-wider text-themeTextGray">
          Layers
        </h2>
        <button
          type="button"
          onClick={() => {
            setVisible(DEFAULT_VISIBLE);
            setOpacity(DEFAULT_OPACITY);
          }}
          className="text-xs font-semibold text-themeBlue hover:underline"
        >
          Reset layers
        </button>
      </div>

      <div role="group" aria-labelledby="map-layers-heading" className="grid grid-cols-2 gap-2 sm:grid-cols-3 xl:grid-cols-5">
        {TOGGLES.map(([key, label, title]) => (
          <div
            key={key}
            title={title}
            className={`min-w-0 rounded-lg px-2 py-1.5 ${visible[key] ? "bg-themeBlue/10" : "bg-bgSurface"}`}
          >
            <label className="flex min-h-[24px] items-center gap-1.5 text-xs text-textWhiteHover">
              <input
                type="checkbox"
                checked={visible[key]}
                onChange={(e) => {
                  const checked = e.target.checked;
                  setVisible((prev) => ({ ...prev, [key]: checked }));
                }}
                className="accent-themeBlue"
              />
              {label}
            </label>
            {key in opacity && (
              <div className="flex items-center gap-2">
                <input
                  aria-label={`${label} opacity`}
                  type="range"
                  min="5"
                  max="100"
                  step="1"
                  value={Math.round(opacity[key] * 100)}
                  onChange={(e) => {
                    const value = Number(e.target.value) / 100;
                    setOpacity((prev) => ({ ...prev, [key]: value }));
                  }}
                  className="min-w-0 flex-1 accent-themeBlue"
                />
                <span className="w-9 text-right text-[10px] tabular-nums text-themeTextGray">
                  {Math.round(opacity[key] * 100)}%
                </span>
              </div>
            )}
            {key === "scan" && visible.scan && !hasLaserData && (
              <p role="status" className="mt-1 text-[10px] text-themeTextGray">
                No scan data in the map frame
              </p>
            )}
          </div>
        ))}
      </div>
    </div>
  );
};

export default MapLayers;
