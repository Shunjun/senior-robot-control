import { CommandError, type RobotLink } from "./client";
import type { MapRef, ResponsePayload } from "./protocol";
import { workspaceRequest } from "./workspace";
import type { RequestPayloads, RequestResults } from "./generated/messages";

export type MapCommand = "map.create" | "map.activate" | "map.delete" | "map.calibrate" | "map.home" | "map.clear";

const invalidations = new WeakMap<RobotLink, Map<string, number>>();
const invalidationListeners = new Set<() => void>();
export function mapInvalidation(link: RobotLink, mapId: string | undefined): number {
  return mapId === undefined ? 0 : invalidations.get(link)?.get(mapId) ?? 0;
}
export function subscribeMapInvalidation(listener: () => void): () => void {
  invalidationListeners.add(listener);
  return () => { invalidationListeners.delete(listener); };
}
export function invalidateMap(link: RobotLink, mapId: string): void {
  let maps = invalidations.get(link);
  if (maps === undefined) { maps = new Map(); invalidations.set(link, maps); }
  maps.set(mapId, (maps.get(mapId) ?? 0) + 1);
  for (const listener of invalidationListeners) listener();
}
export type MappingCatalog = RequestResults['map.catalog']['data'];
export type MapPhase = MappingCatalog['phase'];
export type SavedMap = MappingCatalog['entries'][number];
const PHASES = ["idle", "loading", "mapping", "saving", "matching", "pending_calibration", "unavailable", "failed"] as const;
const STATES = ["none", "matching", "ready", "pending_calibration"] as const;
const record = (value: unknown): value is Record<string, unknown> => typeof value === "object" && value !== null && !Array.isArray(value);
const count = (value: unknown): value is number => typeof value === "number" && Number.isSafeInteger(value) && value >= 0;
const text = (value: unknown, limit: number): value is string => typeof value === "string" && value.trim().length > 0 && value.length <= limit;
function valid(value: unknown): asserts value {
  if (!value) throw new CommandError("validation", "地图目录响应无效");
}
function reference(value: unknown): MapRef {
  valid(record(value) && text(value["map_id"], 128) && count(value["reference_revision"]));
  return { map_id: value["map_id"], reference_revision: value["reference_revision"] };
}
export async function readMappingCatalog(link: RobotLink, robotId: string): Promise<MappingCatalog> {
  const response = await workspaceRequest(link, "map.catalog", {});
  if (!response.ok) throw new CommandError(response.error ?? "unavailable", "地图目录不可用");
  const data = decodeMappingCatalog(response.data);
  if (data.robot_id !== robotId) throw new CommandError("conflict", "地图目录来自另一台设备");
  return data;
}
export function decodeMappingCatalog(data: unknown): MappingCatalog {
  valid(record(data) && text(data["robot_id"], 128));
  const robotId = data["robot_id"];
  const rows = data["entries"], selected = data["selection"];
  valid(Array.isArray(rows) && rows.length <= 64 && record(selected));
  const phase = PHASES.find(item => item === data["phase"]);
  const state = STATES.find(item => item === selected["state"]);
  valid(typeof data["runtime_available"] === "boolean" && phase !== undefined);
  valid(count(selected["generation"]) && state !== undefined);
  const ids = new Set<string>();
  const entries = rows.map((row: unknown): SavedMap => {
    valid(record(row));
    const ref = reference(row["map_ref"]);
    valid(!ids.has(ref.map_id)); ids.add(ref.map_id);
    valid(text(row["name"], 64) && count(row["version"]));
    valid(row["saved_at"] === null || typeof row["saved_at"] === "number" && Number.isFinite(row["saved_at"]));
    valid(row["checkpoint_id"] === null || text(row["checkpoint_id"], 128));
    valid(row["home_id"] === null || text(row["home_id"], 128));
    return { map_ref: ref, name: row["name"], checkpoint_id: row["checkpoint_id"], home_id: row["home_id"], version: row["version"], saved_at: row["saved_at"] };
  });
  return { robot_id: robotId, entries, selection: {
    map_ref: selected["map_ref"] === null ? null : reference(selected["map_ref"]),
    generation: selected["generation"], state,
  }, runtime_available: data["runtime_available"], phase };
}
export type MapCommandArgs = { [K in MapCommand]: [kind: K, operationId: string, body: RequestPayloads[K]['body']] }[MapCommand];
export async function sendMapCommand(link: RobotLink, ...args: MapCommandArgs): Promise<ResponsePayload> {
  const [kind, operationId, body] = args;
  if (kind === "map.clear") {
    const vehicle = link.vehicle?.getSnapshot();
    if (!vehicle?.connected || !vehicle.available || !vehicle.frame?.capabilities.includes("map.clear.v1")) {
      throw new CommandError("unavailable", "车端不支持清空当前地图");
    }
    try {
      const response = await link.request(kind, { operation_id: operationId, body });
      if (!response.ok) throw new CommandError(response.error ?? "operation_unknown", "地图操作未确认");
      if (response.operation_id !== operationId || response.status == null) throw new CommandError("operation_unknown", "地图操作回执身份不符");
      return response;
    } finally {
      // A timeout/failure may follow the committed generation boundary too.
      invalidateMap(link, body.map_id);
    }
  }
  const response = kind === 'map.create' ? await link.request(kind, { operation_id: operationId, body })
    : kind === 'map.home' ? await link.request(kind, { operation_id: operationId, body })
    : kind === 'map.calibrate' ? await link.request(kind, { operation_id: operationId, body })
    : await link.request(kind, { operation_id: operationId, body });
  if (!response.ok) throw new CommandError(response.error ?? "operation_unknown", "地图操作未确认");
  if (response.operation_id !== operationId || response.status == null) throw new CommandError("operation_unknown", "地图操作回执身份不符");
  return response;
}
