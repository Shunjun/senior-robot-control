import { isTaskName } from "./vehicleState";
import { CommandError, type RobotLink } from "./client";
import { MAX_MESSAGE_BYTES, parseInbound, type MapRef } from "./protocol";
import type { InputRasterRead, RequestArgs, RequestResults } from "./generated/messages";
import type { RequestReplies } from "./client";

const TILE_SIZE = 32;
const MAX_GRID_SIDE = 65_536;
const MAX_GRID_CELLS = 16_777_216;

interface WorkspaceIdentity {
  robot_id: string;
  map_ref: MapRef;
  grid_id: string;
}

interface MapPose {
  x: number;
  y: number;
  yaw: number;
}

export type MapManifest = NonNullable<RequestResults["map.manifest"]["data"]> & {
  batchBytes?: Int8Array;
  batchEnd?: number;
};

export function decodeRasterFrame(raw: ArrayBuffer) {
  if (raw.byteLength < 12 || raw.byteLength > MAX_MESSAGE_BYTES) return null;
  const view = new DataView(raw);
  if (view.getUint32(0) !== 0x4d564731) return null; // MVG1
  const length = view.getUint32(4);
  if (length > raw.byteLength - 12) return null;
  const envelope = parseInbound(new TextDecoder().decode(new Uint8Array(raw, 12, length)));
  if (envelope?.type !== "response" || envelope.payload.request_type !== "map.manifest" ||
      !envelope.payload.ok || !envelope.payload.data?.raster_batch) return null;
  envelope.payload.data.batchBytes = new Int8Array(raw, 12 + length);
  envelope.payload.data.batchEnd = view.getUint32(8);
  return envelope;
}
export type MapTile = NonNullable<RequestResults["map.tile"]["data"]>;
export type WorkspaceWaypoint = NonNullable<RequestResults["waypoint.list"]["data"]>["waypoints"][number] & { kind: "waypoint" | "home" };
export type WaypointPage = Omit<NonNullable<RequestResults["waypoint.list"]["data"]>, "waypoints"> & { waypoints: WorkspaceWaypoint[] };
export type TaskSchedule = NonNullable<RequestResults["task.get"]["data"]>["schedule"];
//Compatible: older task replies omit the display name.
export type TaskDetails = Omit<NonNullable<RequestResults["task.get"]["data"]>, "name"> & { name?: string };

const queuedReads = new WeakMap<RobotLink, Promise<void>>();

function valid(condition: unknown): asserts condition {
  if (!condition) throw new CommandError("validation", "workspace data is invalid");
}

function isObject(value: unknown): value is Record<string, unknown> {
  return typeof value === "object" && value !== null && !Array.isArray(value);
}

function isText(value: unknown): value is string {
  return typeof value === "string" && value.trim().length > 0;
}

function isNumber(value: unknown): value is number {
  return typeof value === "number" && Number.isFinite(value);
}

function isInteger(value: unknown, min: number, max = Number.MAX_SAFE_INTEGER): value is number {
  return isNumber(value) && Number.isSafeInteger(value) && value >= min && value <= max;
}

function isPose(value: unknown): value is MapPose {
  return isObject(value) && isNumber(value["x"]) && isNumber(value["y"]) && isNumber(value["yaw"]);
}

/** Share the cloud's single workspace-read lane with catalog and raster requests. */
type WorkspaceArgs = Extract<RequestArgs, [type: "task.get" | "waypoint.list" | "map.manifest" | "map.tile" | "map.catalog", ...rest: unknown[]]>;
export function workspaceRequest<A extends WorkspaceArgs>(link: RobotLink, ...args: A): Promise<RequestReplies[A[0]]> {
  const next = (queuedReads.get(link) ?? Promise.resolve()).then(() => link.request<A>(...args));
  queuedReads.set(link, next.then(() => undefined, () => undefined));
  return next;
}

export function decodeWorkspaceIdentity(value: unknown): WorkspaceIdentity & Record<string, unknown> {
  valid(isObject(value));
  const ref = value["map_ref"];
  valid(isText(value["robot_id"]) && isObject(ref) && isText(ref["map_id"]) && isInteger(ref["reference_revision"], 0));
  valid(isText(value["grid_id"]) && value["grid_id"].length <= 128);
  return { ...value, robot_id: value["robot_id"], map_ref: { map_id: ref["map_id"], reference_revision: ref["reference_revision"] }, grid_id: value["grid_id"] };
}

async function read(link: RobotLink, robotId: string, ...args: Exclude<WorkspaceArgs, [type: "map.catalog", ...rest: unknown[]]>): Promise<WorkspaceIdentity & Record<string, unknown>> {
  const response = await workspaceRequest(link, ...args);
  const data = decodeWorkspaceIdentity(response.data);
  const mapRef = args[1].map_ref;
  if (data.robot_id !== robotId || data.map_ref.map_id !== mapRef.map_id || data.map_ref.reference_revision !== mapRef.reference_revision) {
    throw new CommandError("conflict", "workspace response is from another map or vehicle");
  }
  return data;
}

export async function getMapManifest(
  link: RobotLink, robotId: string, mapRef: MapRef, rasterRead?: InputRasterRead,
): Promise<MapManifest> {
  return decodeMapManifest(await read(link, robotId, "map.manifest", {
    map_ref: mapRef, ...(rasterRead === undefined ? {} : { raster_read: rasterRead }),
  }));
}

export function decodeMapManifest(value: unknown): MapManifest {
  const data = decodeWorkspaceIdentity(value);
  const { width, height, resolution, origin, tile_size, display_only, waypoint_writes, navigation_ready,
    raster_version } = data;
  valid(isInteger(width, 1, MAX_GRID_SIDE) && isInteger(height, 1, MAX_GRID_SIDE) &&
    width * height <= MAX_GRID_CELLS && isNumber(resolution) && resolution > 0 &&
    isPose(origin) && tile_size === TILE_SIZE &&
    (display_only === undefined || typeof display_only === "boolean") &&
    (waypoint_writes === undefined || typeof waypoint_writes === "boolean") &&
    (navigation_ready === undefined || typeof navigation_ready === "boolean"));
  valid(raster_version === undefined || raster_version === 1 || raster_version === 2 ||
    (raster_version === 3 && resolution === .03));
  const batch = data.raster_batch;
  let packed: Pick<MapManifest, "raster_batch" | "batchBytes" | "batchEnd"> = {};
  if (batch !== undefined) {
    valid(isObject(batch) && raster_version !== undefined &&
      isText(batch.read_id) && batch.read_id.length <= 128 &&
      (batch.map_generation === null || isText(batch.map_generation)) &&
      (batch.base_grid_id === null || isText(batch.base_grid_id)) &&
      isInteger(batch.offset, 0) && data.batchBytes instanceof Int8Array &&
      isInteger(data.batchEnd, batch.offset + 1, Math.ceil(width / TILE_SIZE) * Math.ceil(height / TILE_SIZE)));
    packed = {
      raster_batch: { read_id: batch.read_id, map_generation: batch.map_generation,
        base_grid_id: batch.base_grid_id, offset: batch.offset },
      batchBytes: data.batchBytes, batchEnd: data.batchEnd,
    };
  }
  return {
    ...data, width, height, resolution, origin, tile_size, display_only: display_only ?? false,
    waypoint_writes: waypoint_writes ?? false, navigation_ready: navigation_ready ?? false,
    ...(raster_version === undefined ? {} : { raster_version }),
    ...packed,
  };
}

// Display projection only. Leave both evidence layers untouched on the wire.
export function displayCell(cell: number, version: 1 | 2 | 3): number {
  if (version === 3) {
    valid(isInteger(cell, 0, 0x34) && (cell & 15) <= 4);
    const lidar = cell & 15;
    const depth = cell >> 4;
    if (depth >= 2) return 4;
    return depth === 1 && lidar < 3 ? 1 : lidar;
  }
  valid(version === 2 ? isInteger(cell, 0, 4) : isInteger(cell, -1, 100));
  return cell;
}

//Compatible: absent/v1 metadata retains occupancy probabilities, never five-state classes.
export function decodeMapTile(value: unknown, rasterVersion: 1 | 2 | 3 = 1): MapTile {
  const data = decodeWorkspaceIdentity(value);
  const tileX = data["tile_x"], tileY = data["tile_y"];
  valid(isInteger(tileX, 0) && isInteger(tileY, 0));
  const { width, height, cells } = data;
  valid(isInteger(width, 1, TILE_SIZE) && isInteger(height, 1, TILE_SIZE) &&
    Array.isArray(cells) && cells.length === width * height);
  return { ...data, tile_x: tileX, tile_y: tileY, width, height, cells: cells.map(cell => displayCell(cell, rasterVersion)) };
}

function isWaypoint(value: unknown): value is WorkspaceWaypoint {
  return isObject(value) && isPose(value) && isText(value["waypoint_id"]) &&
    (value["kind"] === "home" || value["kind"] === "waypoint") && isText(value["status"]);
}

export async function listWaypoints(
  link: RobotLink, robotId: string, mapRef: MapRef, cursor: string | null = null,
): Promise<WaypointPage> {
  const data = await read(link, robotId, "waypoint.list", { map_ref: mapRef, cursor });
  const page = decodeWaypointPage(data);
  valid(page.next_cursor === null || page.next_cursor !== cursor);
  return page;
}

export function decodeWaypointPage(value: unknown): WaypointPage {
  const data = decodeWorkspaceIdentity(value);
  const { waypoints, next_cursor } = data;
  valid(Array.isArray(waypoints) && waypoints.length <= 32 && waypoints.every(isWaypoint) &&
    (next_cursor === null || (isText(next_cursor))));
  return { ...data, waypoints, next_cursor };
}

function isSchedule(value: unknown): value is TaskSchedule {
  if (!isObject(value)) return false;
  if (value["kind"] === "interval") return isInteger(value["every_seconds"], 1);
  return value["kind"] === "cron" && isText(value["expression"]);
}

export async function getTaskDetails(
  link: RobotLink, robotId: string, mapRef: MapRef, taskId: string,
): Promise<TaskDetails> {
  const data = await read(link, robotId, "task.get", { map_ref: mapRef, task_id: taskId });
  const task = decodeTaskDetails(data);
  valid(task.task_id === taskId);
  return task;
}

export function decodeTaskDetails(value: unknown): TaskDetails {
  const data = decodeWorkspaceIdentity(value);
  const taskId = data["task_id"];
  valid(isText(taskId));
  const { waypoint_ids, schedule, timezone, enabled, revision, created_at } = data;
  //Compatible: legacy task.get omits name; an explicitly malformed value is never accepted.
  valid((!("name" in data) || isTaskName(data["name"])) && data["task_id"] === taskId && Array.isArray(waypoint_ids) && waypoint_ids.length > 0 &&
    waypoint_ids.every(isText) && isSchedule(schedule) && isText(timezone) &&
    typeof enabled === "boolean" && isInteger(revision, 0) && isText(created_at) &&
    Number.isFinite(Date.parse(created_at)));
  return { ...data, ...(isTaskName(data["name"]) ? { name: data["name"] } : {}), task_id: taskId, waypoint_ids, schedule, timezone, enabled, revision, created_at };
}
