import { isTaskName } from "./vehicleState";
import { CommandError, type RobotLink } from "./client";
import type { MapRef } from "./protocol";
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

export type MapManifest = NonNullable<RequestResults["map.manifest"]["data"]>;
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
  //Compatible: vehicles without the manifest advertisement receive the legacy request.
  return decodeMapManifest(await read(link, robotId, "map.manifest", {
    map_ref: mapRef, ...(rasterRead === undefined ? {} : { raster_read: rasterRead }),
  }));
}

export function decodeMapManifest(value: unknown): MapManifest {
  const data = decodeWorkspaceIdentity(value);
  const { width, height, resolution, origin, tile_size, display_only, waypoint_writes, navigation_ready,
    raster_version, raster_page } = data;
  valid(isInteger(width, 1, MAX_GRID_SIDE) && isInteger(height, 1, MAX_GRID_SIDE) &&
    width * height <= MAX_GRID_CELLS && isNumber(resolution) && resolution > 0 &&
    isPose(origin) && tile_size === TILE_SIZE &&
    (display_only === undefined || typeof display_only === "boolean") &&
    (waypoint_writes === undefined || typeof waypoint_writes === "boolean") &&
    (navigation_ready === undefined || typeof navigation_ready === "boolean"));
  valid(raster_version === undefined || raster_version === 1 || raster_version === 2);
  let page: MapManifest["raster_page"];
  if (raster_page !== undefined) {
    valid(isObject(raster_page) && raster_version !== undefined &&
      isText(raster_page.read_id) && raster_page.read_id.length <= 128 &&
      (raster_page.map_generation === null || isText(raster_page.map_generation)) &&
      isInteger(raster_page.offset, 0) &&
      isText(raster_page.hashes) && raster_page.hashes.length <= 5464 &&
      (raster_page.next_offset === null || isInteger(raster_page.next_offset, raster_page.offset + 1)));
    page = {
      read_id: raster_page.read_id,
      map_generation: raster_page.map_generation,
      offset: raster_page.offset,
      hashes: raster_page.hashes,
      next_offset: raster_page.next_offset,
    };
  }
  return {
    ...data, width, height, resolution, origin, tile_size, display_only: display_only ?? false,
    waypoint_writes: waypoint_writes ?? false, navigation_ready: navigation_ready ?? false,
    ...(raster_version === undefined ? {} : { raster_version }),
    ...(page === undefined ? {} : { raster_page: page }),
  };
}

export async function getMapTile(
  link: RobotLink, robotId: string, mapRef: MapRef, gridId: string, tileX: number, tileY: number, readId?: string,
  rasterVersion: 1 | 2 = 1,
): Promise<MapTile> {
  //Compatible: without a fixed read, tiles use the existing live-grid request.
  const data = await read(link, robotId, "map.tile", {
    map_ref: mapRef, grid_id: gridId, tile_x: tileX, tile_y: tileY,
    ...(readId === undefined ? {} : { read_id: readId }),
  });
  if (data.grid_id !== gridId || data["tile_x"] !== tileX || data["tile_y"] !== tileY) {
    throw new CommandError("conflict", "map grid changed");
  }
  return decodeMapTile(data, rasterVersion);
}

//Compatible: absent/v1 metadata retains occupancy probabilities, never five-state classes.
export function decodeMapTile(value: unknown, rasterVersion: 1 | 2 = 1): MapTile {
  const data = decodeWorkspaceIdentity(value);
  const tileX = data["tile_x"], tileY = data["tile_y"];
  valid(isInteger(tileX, 0) && isInteger(tileY, 0));
  const { width, height, cells } = data;
  valid(isInteger(width, 1, TILE_SIZE) && isInteger(height, 1, TILE_SIZE) &&
    Array.isArray(cells) && cells.length === width * height &&
    cells.every((cell: unknown) => rasterVersion === 2 ? isInteger(cell, 0, 4) : isInteger(cell, -1, 100)));
  return { ...data, tile_x: tileX, tile_y: tileY, width, height, cells };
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
