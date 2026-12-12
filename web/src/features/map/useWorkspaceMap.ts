import { useControlConnected } from "../devices/useVehicleView";
import { useEffect, useMemo, useRef, useState, useSyncExternalStore } from "react";
import { mapInvalidation, subscribeMapInvalidation } from "../../api/mapping";

import type { RobotLink } from "../../api/client";
import type { MapRef, RobotSnapshot } from "../../api/protocol";
import { getMapManifest, getMapTile, listWaypoints, type MapManifest, type WorkspaceWaypoint } from "../../api/workspace";
import type { OccupancySnapshot } from "./MapCanvas";

interface MapResult {
  availability?: "loading" | "missing_reference" | "disconnected" | "raster_unavailable" | "display_only" | "waypoints_unavailable" | "ready";
  map?: OccupancySnapshot;
  gridId?: string;
  displayOnly?: boolean;
  waypointWrites?: boolean;
  navigationReady?: boolean;
  waypoints?: WorkspaceWaypoint[];
  //Compatible: independent callers retain the existing local description.
  message?: string;
}

interface LoadOptions {
  enabled: boolean;
  catalog: boolean;
  refresh: number;
}

interface MapRead {
  dataGeneration: string | undefined;
  catalog: boolean;
}

interface CompleteRaster {
  manifest: MapManifest;
  map: OccupancySnapshot;
  values: Int8Array;
  hashes: string[];
}

const loading: MapResult = { availability: "loading", message: "正在读取当前地图…" };

export async function listCurrentWaypoints(
  link: RobotLink, robotId: string, ref: MapRef, gridId: string, signal: AbortSignal,
): Promise<WorkspaceWaypoint[]> {
  const waypoints: WorkspaceWaypoint[] = [];
  const cursors = new Set<string>();
  let cursor: string | null = null;
  do {
    signal.throwIfAborted();
    const page = await listWaypoints(link, robotId, ref, cursor);
    signal.throwIfAborted();
    if (page.grid_id !== gridId || (page.next_cursor !== null && cursors.has(page.next_cursor))) {
      throw new Error("航点目录已变化");
    }
    waypoints.push(...page.waypoints);
    cursor = page.next_cursor;
    if (cursor !== null) cursors.add(cursor);
  } while (cursor !== null);
  return waypoints;
}

function sameLayout(a: MapManifest, b: MapManifest): boolean {
  //Compatible: omitted raster_version has the same occupancy semantics as v1.
  return (a.raster_version ?? 1) === (b.raster_version ?? 1) &&
    a.width === b.width && a.height === b.height && a.tile_size === b.tile_size &&
    a.resolution === b.resolution && a.origin.x === b.origin.x &&
    a.origin.y === b.origin.y && a.origin.yaw === b.origin.yaw;
}

function preview(value: MapResult | undefined): MapResult {
  if (value?.map === undefined) return {};
  return {
    map: value.map,
    ...(value.gridId === undefined ? {} : { gridId: value.gridId }),
    ...(value.displayOnly === undefined ? {} : { displayOnly: value.displayOnly }),
  };
}

export function useWorkspaceMap(link: RobotLink, snapshot: RobotSnapshot, { enabled, catalog, refresh }: LoadOptions): MapResult {
  const { robot_id: robotId, map_ref: ref, map_generation: generation, map_grid_id: dataGeneration } = snapshot;
  const connected = useControlConnected(link.vehicle, snapshot.connected);
  const mapId = ref?.map_id;
  const revision = ref?.reference_revision;
  const invalidation = useSyncExternalStore(subscribeMapInvalidation, () => mapInvalidation(link, mapId), () => 0);
  //Compatible: a snapshot without a reference nonce can only scope a known raster by its ID.
  const referenceScope = generation ?? dataGeneration;
  const scope = useMemo(() => ({}), [link, robotId, mapId, revision, referenceScope, invalidation, snapshot.display_order?.client, snapshot.display_order?.generation, snapshot.display_order?.epoch, connected]);
  const request = useMemo<MapRead>(() => ({ dataGeneration, catalog }), [dataGeneration, catalog, refresh]);
  const queueRead = useRef<((read: MapRead) => void) | null>(null);
  // A retired scope can still have a request or a release on the workspace lane.
  const readTail = useRef<Promise<void>>(Promise.resolve());
  const [result, setResult] = useState<{ scope: object; read: MapRead; value: MapResult } | null>(null);

  useEffect(() => {
    if (!connected || !enabled || mapId === undefined || revision === undefined) return;
    const mapRef = { map_id: mapId, reference_revision: revision };
    const reads = new AbortController();
    const { signal } = reads;
    let cached: CompleteRaster | undefined;
    let supportsRaster: boolean | undefined;
    let pending: MapRead | undefined;
    let running = false;

    function publish(read: MapRead, value: MapResult): void {
      if (!signal.aborted) setResult({ scope, read, value });
    }

    async function load(read: MapRead): Promise<void> {
      let completed: MapResult | undefined;
      let readId: string | undefined;
      try {
        let manifest: MapManifest | undefined;
        //Compatible: first discover support using an unextended manifest; legacy
        // vehicles continue to use one unextended manifest per load.
        if (supportsRaster !== true) {
          manifest = await getMapManifest(link, robotId, mapRef);
          supportsRaster = manifest.raster_version !== undefined;
          signal.throwIfAborted();
        }
        if (supportsRaster) {
          manifest = await getMapManifest(link, robotId, mapRef, {});
          readId = manifest.raster_page?.read_id;
          if (readId === undefined) throw new Error("缺少地图读取标识");
        }
        signal.throwIfAborted();
        if (manifest === undefined) throw new Error("地图清单不可用");
        const { width, height, resolution, origin, tile_size: size, grid_id: gridId } = manifest;
        //Compatible: legacy display-only exports are independent of the reference nonce.
        const expectedGrid = read.dataGeneration ?? (manifest.display_only === true ? undefined : generation);
        const pinnedGeneration = manifest.raster_page?.map_generation;
        if ((pinnedGeneration != null && generation !== undefined && pinnedGeneration !== generation) ||
            (expectedGrid !== undefined && gridId !== expectedGrid &&
              !(read.dataGeneration !== undefined && pinnedGeneration != null && pinnedGeneration === generation))) {
          throw new Error("地图代次已变化");
        }

        const columns = Math.ceil(width / size);
        const rows = Math.ceil(height / size);
        const hashes: string[] = [];
        if (readId !== undefined) {
          let page = manifest.raster_page;
          while (true) {
            if (page?.read_id !== readId || page.map_generation !== pinnedGeneration || page.offset !== hashes.length) {
              throw new Error("地图图块索引已变化");
            }
            const bytes = atob(page.hashes);
            if (bytes.length === 0 || bytes.length % 32 !== 0 || hashes.length + bytes.length / 32 > columns * rows) {
              throw new Error("地图图块索引长度不正确");
            }
            for (let i = 0; i < bytes.length; i += 32) hashes.push(bytes.slice(i, i + 32));
            if (page.next_offset === null) {
              if (hashes.length !== columns * rows) throw new Error("地图图块索引不完整");
              break;
            }
            if (page.next_offset !== hashes.length) throw new Error("地图图块索引页不连续");
            signal.throwIfAborted();
            const next = await getMapManifest(link, robotId, mapRef, { read_id: readId, offset: page.next_offset });
            if (next.grid_id !== gridId || !sameLayout(manifest, next)) throw new Error("地图清单已变化");
            page = next.raster_page;
          }
        }
        const base = cached !== undefined && hashes.length > 0 && sameLayout(cached.manifest, manifest) ? cached : undefined;
        let values = base?.values ?? new Int8Array(width * height);
        for (let tileY = 0; tileY < rows; tileY += 1) {
          for (let tileX = 0; tileX < columns; tileX += 1) {
            const index = tileY * columns + tileX;
            if (base !== undefined && base.hashes[index] === hashes[index]) continue;
            signal.throwIfAborted();
            const tile = await getMapTile(link, robotId, mapRef, gridId, tileX, tileY, readId, manifest.raster_version);
            const x = tileX * size;
            const y = tileY * size;
            if (tile.width !== Math.min(size, width - x) || tile.height !== Math.min(size, height - y)) {
              throw new Error("地图图块尺寸与清单不一致");
            }
            if (values === base?.values) values = values.slice();
            for (let row = 0; row < tile.height; row += 1) {
              values.set(tile.cells.slice(row * tile.width, (row + 1) * tile.width), (y + row) * width + x);
            }
          }
        }
        signal.throwIfAborted();
        const map = values === base?.values ? base.map :
          { map_ref: mapRef, resolution, origin, cells: [], grid: {
            width, height, values, rasterVersion: manifest.raster_version ?? 1,
            ...(readId === undefined ? {} : { tiles: { size, hashes, scope } }),
          } };
        cached = { manifest, map, values, hashes };

        if (manifest.display_only === true) {
          completed = { availability: "display_only", map, gridId, displayOnly: true, message: "地图导出副本 · 仅供查看" };
        } else {
          completed = { availability: "ready", map, gridId, waypointWrites: manifest.waypoint_writes === true,
            navigationReady: manifest.navigation_ready === true };
        }
        publish(read, completed);
      } catch {
        const fallback: MapResult = cached === undefined ? {} : {
          map: cached.map, gridId: cached.manifest.grid_id, displayOnly: cached.manifest.display_only === true,
        };
        publish(read, { ...fallback, availability: "raster_unavailable", message: "地图更新未完成 · 无法读取车端栅格" });
      } finally {
        if (readId !== undefined) {
          try {
            await getMapManifest(link, robotId, mapRef, { read_id: readId, release: true });
          } catch {
            // The next read or the relay's connection scope can retire this cut.
          }
        }
      }
      if (!read.catalog || pending !== undefined || signal.aborted || completed?.availability !== "ready" ||
          completed.gridId === undefined || (read.dataGeneration !== undefined && completed.gridId !== read.dataGeneration)) return;
      try {
        const waypoints = await listCurrentWaypoints(link, robotId, mapRef, completed.gridId, signal);
        publish(read, { ...completed, waypoints });
      } catch {
        publish(read, { ...preview(completed), availability: "waypoints_unavailable",
          message: "航点目录不可用 · 请重新打开任务场景" });
      }
    }

    async function drain(): Promise<void> {
      try {
        while (pending !== undefined && !signal.aborted) {
          const read = pending;
          pending = undefined;
          await load(read);
        }
      } finally {
        running = false;
      }
    }

    queueRead.current = (read) => {
      pending = read;
      if (running) return;
      running = true;
      readTail.current = readTail.current.then(drain, drain);
    };
    return () => {
      queueRead.current = null;
      reads.abort();
    };
  }, [link, robotId, mapId, revision, generation, scope, connected, enabled]);

  useEffect(() => {
    queueRead.current?.(request);
  }, [scope, enabled, request]);

  if (!connected) return { availability: "disconnected", message: "地图不可用 · 车辆未实时连接" };
  if (ref === null) return { availability: "missing_reference", message: "地图不可用 · 当前没有地图引用" };
  if (result?.scope !== scope) return loading;
  if (result.read !== request ||
      (result.value.availability === "ready" && dataGeneration !== undefined && result.value.gridId !== dataGeneration)) {
    return { ...loading, ...preview(result.value) };
  }
  return result.value;
}
