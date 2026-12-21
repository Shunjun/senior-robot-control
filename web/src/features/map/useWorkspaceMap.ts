import { useControlConnected } from "../devices/useVehicleView";
import { useEffect, useMemo, useRef, useState, useSyncExternalStore } from "react";
import { mapInvalidation, subscribeMapInvalidation } from "../../api/mapping";

import type { RobotLink } from "../../api/client";
import type { MapRef, RobotSnapshot } from "../../api/protocol";
import { displayCell, getMapManifest, listWaypoints, type MapManifest, type WorkspaceWaypoint } from "../../api/workspace";
import type { GridPage, GridTile, OccupancySnapshot } from "./MapCanvas";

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
  return a.raster_version === b.raster_version &&
    a.width === b.width && a.height === b.height && a.tile_size === b.tile_size &&
    a.resolution === b.resolution && a.origin.x === b.origin.x &&
    a.origin.y === b.origin.y && a.origin.yaw === b.origin.yaw;
}

// Pages cover strictly increasing, disjoint tile ranges. No prior snapshot is mutated.
function decodeBatch(manifest: MapManifest, previous: GridPage | undefined): GridPage {
  const tiles: GridTile[] = [];
  const { width, height, tile_size: size, batchBytes: bytes, batchEnd: end, raster_batch: batch } = manifest;
  if (!batch || !bytes || end === undefined) throw new Error("缺少地图数据");
  const columns = Math.ceil(width / size);
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  let expected = batch.offset;
  let pos = 0;
  while (pos < bytes.length) {
    const index = view.getUint32(pos);
    pos += 4;
    if (index < expected || index >= end || (batch.base_grid_id === null && index !== expected))
      throw new Error("地图图块顺序错误");
    const x = (index % columns) * size;
    const y = Math.floor(index / columns) * size;
    const w = Math.min(size, width - x);
    const h = Math.min(size, height - y);
    const limit = pos + w * h;
    if (limit > bytes.length) throw new Error("地图图块不完整");
    const values = new Int8Array(w * h);
    for (let i = 0; i < values.length; i++)
      values[i] = displayCell(bytes[pos++]!, manifest.raster_version!);
    tiles.push({ index, x, y, width: w, height: h, values });
    expected = index + 1;
  }
  if (batch.base_grid_id === null && expected !== end) throw new Error("地图缺少图块");
  return { previous, tiles, readId: batch.read_id };
}

// Materialize once after the entire read has validated.
function mergePages(page: GridPage, width: number, values: Int8Array, hashes: string[]): void {
  for (let part: GridPage | undefined = page; part; part = part.previous) {
    for (const tile of part.tiles) {
      for (let row = 0; row < tile.height; row++) {
        const start = row * tile.width;
        values.set(tile.values.subarray(start, start + tile.width), (tile.y + row) * width + tile.x);
      }
      hashes[tile.index] = part.readId;
    }
  }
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
    let pending: MapRead | undefined;
    let running = false;

    function publish(read: MapRead, value: MapResult): void {
      if (!signal.aborted) setResult({ scope, read, value });
    }

    async function load(read: MapRead): Promise<void> {
      let completed: MapResult | undefined;
      let readId: string | undefined;
      try {
        const manifest = await getMapManifest(link, robotId, mapRef, {
          base_grid_id: cached?.manifest.grid_id ?? null,
        });
        const batch = manifest.raster_batch;
        if (!batch) throw new Error("缺少地图批次");
        readId = batch.read_id;
        signal.throwIfAborted();
        const { width, height, resolution, origin, tile_size: size, grid_id: gridId } = manifest;
        if (batch.map_generation !== generation && generation !== undefined)
          throw new Error("地图代次已变化");
        const base = batch.base_grid_id === null ? undefined : cached;
        if (batch.base_grid_id !== null &&
            (!base || base.manifest.grid_id !== batch.base_grid_id || !sameLayout(base.manifest, manifest)))
          throw new Error("地图增量基准不匹配");
        const total = Math.ceil(width / size) * Math.ceil(height / size);
        const displayVersion = manifest.raster_version === 1 ? 1 : 2;
        let values = base?.values ?? new Int8Array(width * height).fill(displayVersion === 2 ? 0 : -1);
        let hashes = base?.hashes ?? Array<string>(total).fill("");
        let page = manifest;
        let offset = 0;
        let map = base?.map;
        let pages: GridPage | undefined;
        while (true) {
          const part = page.raster_batch;
          if (!part || part.read_id !== readId || part.offset !== offset ||
              part.map_generation !== batch.map_generation || part.base_grid_id !== batch.base_grid_id ||
              page.grid_id !== gridId || !sameLayout(manifest, page)) throw new Error("地图读取版本已变化");
          const decoded = decodeBatch(page, pages);
          offset = page.batchEnd!;
          if (decoded.tiles.length) pages = decoded;
          if (offset === total && pages) {
            // A cached base or a published preview still owns the original arrays.
            if (map) {
              values = values.slice();
              hashes = hashes.slice();
            }
            mergePages(pages, width, values, hashes);
          }
          if (!map || pages) {
            map = { map_ref: mapRef, resolution, origin, cells: [], grid: {
              width, height, values, rasterVersion: displayVersion,
              tiles: { size, hashes, scope, pages: offset === total ? undefined : pages },
            } };
          }
          if (offset === total) break;
          publish(read, { availability: "loading", map, displayOnly: manifest.display_only === true });
          signal.throwIfAborted();
          page = await getMapManifest(link, robotId, mapRef, {
            read_id: readId, offset, base_grid_id: batch.base_grid_id,
          });
          signal.throwIfAborted();
        }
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
