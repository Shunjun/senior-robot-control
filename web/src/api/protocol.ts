import { isTaskName, decodeLearningStart, decodeLearningStatus, decodeVehicleFrame, VEHICLE_REQUEST_TYPES, type VehicleFrame, type VehicleRequestType } from "./vehicleState";
// Mirror of src/senior_control/protocol.py and src/senior_control/errors.py (wire format v1).
// The lists below are hand-mirrored; devices.test.tsx parses the Python sources and fails when
// a request type, error code, envelope field or snapshot field drifts apart.

export const PROTOCOL_VERSION = 1;
export const MAX_MESSAGE_BYTES = 65536;

export const ERROR_CODES = [
  "validation",
  "conflict",
  "offline",
  "unavailable",
  "localization_unavailable",
  "safety_rejected",
  "timeout",
  "operation_unknown",
] as const;
export type ErrorCode = (typeof ERROR_CODES)[number];

export const RECOVERY_MODULES = ["chassis_driver", "lidar_driver", "camera_capture", "camera_jpeg", "camera_depth_compressed", "motion_receiver", "sensor_receiver", "motion_stack", "adapter", "mapping_runtime"] as const;
export type RecoveryModuleId = (typeof RECOVERY_MODULES)[number];
export const RECOVERY_PHASES = ["idle", "starting", "healthy", "waiting", "backoff", "failed", "exhausted", "cleanup_blocked"] as const;
export type RecoveryPhase = (typeof RECOVERY_PHASES)[number];
export const RECOVERY_BLOCKS = ["not_failed", "in_progress", "cleanup_unproven", "provider_unavailable", "permanent_failure", "ledger_unavailable"] as const;
export type RecoveryBlockReason = (typeof RECOVERY_BLOCKS)[number];
export const RECOVERY_REQUEST_TYPES = ["module.status", "module.restart", "module.restart.status"] as const;
export interface ModuleRecoveryState {
  module_id: RecoveryModuleId;
  phase: RecoveryPhase;
  retries_used: number;
  retry_limit: 3;
  owner_epoch: number;
  state_revision: number;
  failure_id: string | null;
  root_cause_module: RecoveryModuleId | null;
  last_error_at: number | null;
  reason: string;
  can_restart: boolean;
  restart_block_reason: RecoveryBlockReason | null;
}
export interface ModuleRecoverySnapshot {
  service_run_id: string;
  capability: "module.recovery.v1";
  modules: ModuleRecoveryState[];
}
export interface ModuleRestartBody {
  module_id: RecoveryModuleId;
  restart_id: string;
  expected_service_run_id: string;
  expected_owner_epoch: number;
  expected_state_revision: number;
}
export interface ModuleRestartReceipt {
  restart_id: string;
  module_id: RecoveryModuleId;
  service_run_id: string;
  status: "accepted";
  state_revision: number;
}
export interface ModuleRestartResult {
  receipt: ModuleRestartReceipt;
  status: "pending" | "recovered" | "exhausted" | "cleanup_blocked" | "canceled";
  state: ModuleRecoveryState;
}
function recoveryChoice<T extends string>(value: unknown, choices: readonly T[]): T {
  const found = choices.find(choice => choice === value);
  if (found === undefined) throw new Error("invalid recovery enum");
  return found;
}
function recoveryRecord(value: unknown): Json {
  if (!isRecord(value)) throw new Error("invalid recovery object");
  return value;
}
function recoveryCount(value: unknown): number {
  if (!isCount(value) || !Number.isSafeInteger(value)) throw new Error("invalid recovery counter");
  return value;
}
export function recoveryId(value: unknown): string {
  if (typeof value !== "string" || !/^[a-zA-Z0-9_-]{1,32}$/.test(value)) throw new Error("invalid recovery identity");
  return value;
}
export function decodeModuleRecoveryState(value: unknown): ModuleRecoveryState {
  const row = recoveryRecord(value);
  const retries = recoveryCount(row.retries_used);
  const errorAt = row.last_error_at;
  if (retries > 3 || row.retry_limit !== 3 || typeof row.reason !== "string" || [...row.reason].length > 24 ||
      typeof row.can_restart !== "boolean" || (errorAt !== null && !isFiniteNumber(errorAt))) throw new Error("invalid recovery state");
  //Compatible: extensions are ignored; only canonical fields leave the decoder.
  return { module_id: recoveryChoice(row.module_id, RECOVERY_MODULES), phase: recoveryChoice(row.phase, RECOVERY_PHASES),
    retries_used: retries, retry_limit: 3, owner_epoch: recoveryCount(row.owner_epoch), state_revision: recoveryCount(row.state_revision),
    failure_id: row.failure_id === null ? null : recoveryId(row.failure_id),
    root_cause_module: row.root_cause_module === null ? null : recoveryChoice(row.root_cause_module, RECOVERY_MODULES),
    last_error_at: errorAt, reason: row.reason, can_restart: row.can_restart,
    restart_block_reason: row.restart_block_reason === null ? null : recoveryChoice(row.restart_block_reason, RECOVERY_BLOCKS) };
}
export function decodeModuleRecoverySnapshot(value: unknown): ModuleRecoverySnapshot {
  const row = recoveryRecord(value);
  if (row.capability !== "module.recovery.v1" || !Array.isArray(row.modules) || row.modules.length > 10) throw new Error("invalid recovery snapshot");
  const modules = row.modules.map(decodeModuleRecoveryState);
  if (new Set(modules.map(module => module.module_id)).size !== modules.length) throw new Error("duplicate recovery module");
  return { service_run_id: recoveryId(row.service_run_id), capability: row.capability, modules };
}
export function decodeModuleRestartReceipt(value: unknown): ModuleRestartReceipt {
  const row = recoveryRecord(value);
  if (row.status !== "accepted") throw new Error("invalid recovery receipt");
  return { restart_id: recoveryId(row.restart_id), module_id: recoveryChoice(row.module_id, RECOVERY_MODULES),
    service_run_id: recoveryId(row.service_run_id), status: row.status, state_revision: recoveryCount(row.state_revision) };
}
export function decodeModuleRestartResult(value: unknown): ModuleRestartResult {
  const row = recoveryRecord(value);
  const receipt = decodeModuleRestartReceipt(row.receipt), state = decodeModuleRecoveryState(row.state);
  if (receipt.module_id !== state.module_id || state.state_revision < receipt.state_revision) throw new Error("uncorrelated recovery result");
  return { receipt, state, status: recoveryChoice(row.status, ["pending", "recovered", "exhausted", "cleanup_blocked", "canceled"] as const) };
}

export const SIMPLE_REQUEST_TYPES = [
  "control.acquire",
  "control.release",
  "drive.stop",
  "safety.estop",
] as const;

export const OPERATION_REQUEST_TYPES = [
  "task.create",
  "task.update",
  "task.delete",
  "task.enable",
  "home.set",
  "navigation.goal",
  "navigation.return_home",
  "waypoint.create",
  "map.export",
  "map.import",
  "map.clear",
  "map.create",
  "map.activate",
  "map.delete",
  "map.calibrate",
  "map.home",
  "operation.query",
] as const;

export const WORKSPACE_REQUEST_TYPES = [
  "task.get",
  "waypoint.list",
  "map.manifest",
  "map.tile",
  "map.catalog",
] as const;
export type WorkspaceRequestType = (typeof WORKSPACE_REQUEST_TYPES)[number];

export function isWorkspaceRequestType(type: string): type is WorkspaceRequestType {
  return (WORKSPACE_REQUEST_TYPES as readonly string[]).includes(type);
}

/** Frames a browser may originate for the agent, excluding video signaling. */
export const REQUEST_TYPES = [
  ...SIMPLE_REQUEST_TYPES,
  ...RECOVERY_REQUEST_TYPES,
  ...OPERATION_REQUEST_TYPES,
  ...WORKSPACE_REQUEST_TYPES,
] as const;
export type RequestType = (typeof REQUEST_TYPES)[number];

export const RESPONSE_REQUEST_TYPES = [
  "task.execution.command",
  ...RECOVERY_REQUEST_TYPES,
  ...OPERATION_REQUEST_TYPES,
  "control.acquire",
  "control.release",
  "drive.stop",
  "safety.estop",
  "video.offer",
  "video.answer",
  "video.candidate",
  "video.close",
  ...WORKSPACE_REQUEST_TYPES,
] as const;

export const ENVELOPE_FIELDS = [
  "v",
  "robot_id",
  "session_id",
  "connection_epoch",
  "request_id",
  "seq",
  "expires_at",
] as const;

export const SNAPSHOT_FIELDS = [
  "performance",
  "module_recovery",
  "mapping_protocol_version",
  "connected",
  "localized",
  "map_ref",
  "home",
  "task_revision",
  "runnable_task_ids",
  "execution_status",
  "collected_at",
  "stale",
  "last_synced_at",
  "tasks",
  "home_revision",
  "map_generation",
  "map_grid_id",
  "route_progress",
  "navigation_ready",
  "robot_pose",
  "navigation_block_reason",
  "scan_points",
  "scan_layer",
] as const;

export const RESPONSE_STATUSES = [
  "accepted",
  "dispatching",
  "running",
  "succeeded",
  "failed",
  "needs_review",
] as const;
export type ResponseStatus = (typeof RESPONSE_STATUSES)[number];

export const VIDEO_SIGNAL_TYPES = [
  "video.offer",
  "video.answer",
  "video.candidate",
  "video.close",
] as const;
export type VideoSignalType = (typeof VIDEO_SIGNAL_TYPES)[number];
export type VideoSignalEnvelope = EnvelopeBase &
  (
    | {
      type: "video.offer" | "video.answer";
      payload: {
        sdp: string;
      };
    }
    | {
      type: "video.candidate";
      payload: {
        candidate: string;
      };
    }
    | {
      type: "video.close";
      payload: Record<string, never>;
    }
  );

export interface EnvelopeBase {
  v: 1;
  robot_id: string;
  session_id: string;
  connection_epoch: number;
  request_id: string;
  seq: number;
  expires_at: number;
}

export interface MapRef {
  map_id: string;
  reference_revision: number;
}

export interface HomeSummary {
  waypoint_id: string;
  map_ref: MapRef;
  status: string;
}

/**
 * SnapshotPayload: the robot's own view of itself. On the control socket the cloud always adds
 * `stale` and `last_synced_at` from its cache; the console never substitutes its own clock.
 */
export interface TaskSummary {
  name?: string;
  task_id: string;
  revision: number;
  enabled: boolean;
}

const ROUTE_STATUSES = [
  "starting", "running", "succeeded", "failed", "cancel_pending", "canceled",
] as const;

export interface RouteProgress {
  execution_id: string;
  task_id: string | null;
  map_generation: string;
  status: (typeof ROUTE_STATUSES)[number];
  active_waypoint_index: number | null;
}

export interface MapPoint {
  x: number;
  y: number;
}

export interface RobotPose extends MapPoint {
  yaw: number;
}

export interface ModulePerformance {
  name: "video" | "navigation" | "mapping";
  status: "running" | "inactive" | "unavailable";
  cpu_percent: number | null;
  rss_bytes: number | null;
  process_count: number;
}

export interface PerformanceReading {
  sequence: number;
  sampled_at: number;
  interval_s: number | null;
  scope: "procfs_visible";
  cpu_count: number;
  cpu_percent: number | null;
  memory_total_bytes: number | null;
  memory_used_bytes: number | null;
  modules: ModulePerformance[];
}

export interface SnapshotPayload {
  //Compatible: missing recovery projection means unsupported, never healthy.
  module_recovery?: ModuleRecoverySnapshot;
  //Compatible: older vehicles omit resource telemetry.
  performance?: PerformanceReading;
  //Compatible: absence means the manager cannot accept new catalog/lifecycle frames.
  mapping_protocol_version?: 1 | 2;

  //Compatible: legacy map/video snapshots omit the UI extension and never enable intent driving.
  vehicle_ui?: VehicleFrame;
  connected: boolean;
  localized: boolean;
  map_ref: MapRef | null;
  home: HomeSummary | null;
  task_revision: number;
  runnable_task_ids: string[];
  execution_status: string;
  collected_at: number;
  stale: boolean;
  last_synced_at: number;
  /** Missing on older frames. The parser fills an empty list. */
  tasks?: TaskSummary[];
  /**
   * `home_edit.revision`. Missing on an older frame means 0, the same answer as a store
   * with no row.
   */
  home_revision: number;
  //Compatible: legacy snapshots omit the live reference generation.
  map_generation?: string;
  //Compatible: legacy snapshots use map_generation for both reference and raster.
  map_grid_id?: string;
  route_progress?: RouteProgress;
  navigation_ready?: boolean;
  //Compatible: older snapshots omit live map telemetry.
  robot_pose?: RobotPose | null;
  //Compatible: older vehicles do not report the navigation blocker.
  navigation_block_reason?: string | null;
  scan_points?: MapPoint[];
  //Compatible: legacy points alone cannot establish a qualified current scan.
  scan_layer?: ScanLayer;
}

export interface ScanLayer {
  map_ref: MapRef;
  map_generation: string;
  backend_boot: string;
  source_id: string;
  sequence: number;
  sampled_at: number;
  expires_at: number;
  remaining_s: number;
  hit_count: number;
  preview_count: number;
  display_mode: "preview";
  valid: boolean;
}

export interface ResponsePayload {
  request_type: (typeof RESPONSE_REQUEST_TYPES)[number] | VehicleRequestType;
  ok: boolean;
  error?: ErrorCode | null;
  operation_id?: string | null;
  status?: ResponseStatus | null;
  data?: Record<string, unknown>;
}

export interface SnapshotEnvelope extends EnvelopeBase {
  type: "snapshot";
  payload: SnapshotPayload;
}

export interface ResponseEnvelope extends EnvelopeBase {
  type: "response";
  payload: ResponsePayload;
}

export type InboundEnvelope = SnapshotEnvelope | ResponseEnvelope;

/**
 * A snapshot as the console shows it. It mirrors the cloud's CloudSnapshot: the robot's
 * snapshot plus `last_synced_at` and `stale`. A stale snapshot is a cached copy, never live
 * state, and `connected` is already false there.
 */
export interface RobotSnapshot extends SnapshotPayload {
  robot_id: string;
  /** Client-owned transport evidence; never decoded from a wire payload. */
  display_order?: { client: object; generation: number; epoch: number; sequence: number };
}

/** One row of `GET /api/robots`. */
export interface RobotSummary {
  id: string;
  name: string;
  online: boolean;
  reconnecting?: boolean;
}

export interface LinkStatus {
  state: "idle" | "connecting" | "open" | "closed";
  robotId: string | null;
  closeCode: number | null;
}

// ---------------------------------------------------------------- parsing

type Json = Record<string, unknown>;

function isRecord(value: unknown): value is Json {
  return typeof value === "object" && value !== null && !Array.isArray(value);
}

function isText(value: unknown, max: number): value is string {
  return typeof value === "string" && value.length >= 1 && value.length <= max;
}

function isCount(value: unknown): value is number {
  return typeof value === "number" && Number.isInteger(value) && value >= 0;
}

function isFiniteNumber(value: unknown): value is number {
  return typeof value === "number" && Number.isFinite(value);
}

function parseMapRef(value: unknown): MapRef | null | undefined {
  if (value === null) return null;
  if (!isRecord(value) || !isText(value["map_id"], 128) || !isCount(value["reference_revision"])) {
    return undefined;
  }
  return { map_id: value["map_id"], reference_revision: value["reference_revision"] };
}

function parseHome(value: unknown): HomeSummary | null | undefined {
  if (value === null) return null;
  if (!isRecord(value) || !isText(value["waypoint_id"], 128) || !isText(value["status"], 128)) {
    return undefined;
  }
  const mapRef = parseMapRef(value["map_ref"]);
  if (mapRef === undefined || mapRef === null) return undefined;
  return { waypoint_id: value["waypoint_id"], map_ref: mapRef, status: value["status"] };
}

function parseRouteProgress(value: unknown): RouteProgress | null {
  if (!isRecord(value) || !isText(value["execution_id"], 128) ||
    !isText(value["map_generation"], 128)) return null;
  const task = value["task_id"];
  const status = ROUTE_STATUSES.find((candidate) => candidate === value["status"]);
  const index = value["active_waypoint_index"];
  if ((task !== null && !isText(task, 128)) || status === undefined ||
    (index !== null && (!isCount(index) || index >= 64))) return null;
  return {
    execution_id: value["execution_id"],
    task_id: task,
    map_generation: value["map_generation"],
    status,
    active_waypoint_index: index,
  };
}

function parseRobotPose(value: unknown): RobotPose | null | undefined {
  //Compatible: missing or null telemetry means there is no qualified live pose.
  if (value === undefined || value === null) return null;
  if (!isRecord(value) || !isFiniteNumber(value["x"]) || !isFiniteNumber(value["y"]) ||
    !isFiniteNumber(value["yaw"])) return undefined;
  return { x: value["x"], y: value["y"], yaw: value["yaw"] };
}

function parseScanPoints(value: unknown): MapPoint[] | null {
  //Compatible: legacy snapshots may omit or null the scan overlay.
  if (value === undefined || value === null) return [];
  if (!Array.isArray(value) || value.length > 96) return null;
  const points: MapPoint[] = [];
  for (const point of value) {
    if (!isRecord(point) || !isFiniteNumber(point["x"]) || !isFiniteNumber(point["y"])) return null;
    points.push({ x: point["x"], y: point["y"] });
  }
  return points;
}

function parseScanLayer(value: unknown, pointCount: number): ScanLayer | null | undefined {
  //Compatible: older producers omit the qualified display observation.
  if (value === undefined || value === null) return undefined;
  if (!isRecord(value)) return null;
  const ref = parseMapRef(value["map_ref"]);
  const sample = value["sampled_at"], expiry = value["expires_at"], remaining = value["remaining_s"];
  const sequence = value["sequence"], hits = value["hit_count"], preview = value["preview_count"];
  if (ref == null ||
      !Number.isSafeInteger(ref.reference_revision) ||
      !isText(value["map_generation"], 128) || !isText(value["backend_boot"], 128) ||
      typeof value["source_id"] !== "string" || !/^[0-9a-f]{64}$/.test(value["source_id"]) ||
      !isCount(sequence) || !Number.isSafeInteger(sequence) ||
      !isFiniteNumber(sample) || sample < 0 || !isFiniteNumber(expiry) ||
      expiry < sample || expiry - sample > .5 ||
      !isFiniteNumber(remaining) || remaining < 0 || remaining > .5 ||
      !isCount(hits) || !Number.isSafeInteger(hits) || !isCount(preview) || preview > 96 ||
      preview > hits || preview !== pointCount || value["display_mode"] !== "preview" ||
      typeof value["valid"] !== "boolean" || (!value["valid"] && preview !== 0)) return null;
  //Compatible: ignore extensions and retain only validated scan metadata.
  return {
    map_ref: ref, map_generation: value["map_generation"], backend_boot: value["backend_boot"],
    source_id: value["source_id"], sequence, sampled_at: sample, expires_at: expiry,
    remaining_s: remaining, hit_count: hits, preview_count: preview,
    display_mode: "preview", valid: value["valid"],
  };
}

function parseSnapshotPayload(value: unknown): SnapshotPayload | null {
  if (!isRecord(value)) return null;
  const mapRef = parseMapRef(value["map_ref"]);
  const home = parseHome(value["home"]);
  const runnable = value["runnable_task_ids"];
  if (
    typeof value["connected"] !== "boolean" ||
    typeof value["localized"] !== "boolean" ||
    mapRef === undefined ||
    home === undefined ||
    !isCount(value["task_revision"]) ||
    !Array.isArray(runnable) ||
    runnable.length > 200 ||
    !runnable.every((id) => isText(id, 128)) ||
    !isText(value["execution_status"], 64) ||
    !isFiniteNumber(value["collected_at"]) ||
    typeof value["stale"] !== "boolean" ||
    !isFiniteNumber(value["last_synced_at"])
  ) {
    return null;
  }
  const robotPose = parseRobotPose(value["robot_pose"]);
  const scanPoints = parseScanPoints(value["scan_points"]);
  if (robotPose === undefined || scanPoints === null) return null;
  const scanLayer = parseScanLayer(value["scan_layer"], scanPoints.length);
  if (scanLayer === null) return null;
  const tasks = parseTasks(value["tasks"]);
  if (tasks === null) return null;
  const homeRevision = value["home_revision"] === undefined ? 0 : value["home_revision"];
  if (!isCount(homeRevision)) return null;
  const navigationBlockReason = value["navigation_block_reason"] ?? null;
  if (navigationBlockReason !== null && !isText(navigationBlockReason, 256)) return null;
  const navigationReady = value["navigation_ready"];
  if (navigationReady !== undefined && typeof navigationReady !== "boolean") return null;
  const mapGeneration = value["map_generation"];
  const mapGridId = value["map_grid_id"];
  if (mapGridId !== undefined && !isText(mapGridId, 128)) return null;
  const route = value["route_progress"] === undefined ? undefined :
    parseRouteProgress(value["route_progress"]);
  if (route === null) return null;
  if (mapGeneration !== undefined && !isText(mapGeneration, 128)) return null;
  let recovery: ModuleRecoverySnapshot | undefined;
  if (value["module_recovery"] != null) {
    try { recovery = decodeModuleRecoverySnapshot(value["module_recovery"]); } catch { return null; }
  }
  const performance = parsePerformance(value["performance"]);
  let vehicle: VehicleFrame | undefined;
  if (value["vehicle_ui"] !== undefined) {
    try {
      vehicle = decodeVehicleFrame(value["vehicle_ui"]);
    } catch {
      return null;
    }
  }
  return {
    ...(performance === undefined ? {} : { performance }),
    ...(recovery === undefined ? {} : { module_recovery: recovery }),
    ...((value["mapping_protocol_version"] === 1 || value["mapping_protocol_version"] === 2)
      ? { mapping_protocol_version: value["mapping_protocol_version"] as 1 | 2 } : {}),
    ...(vehicle === undefined ? {} : { vehicle_ui: vehicle }),
    ...(mapGeneration === undefined ? {} : { map_generation: mapGeneration }),
    ...(mapGridId === undefined ? {} : { map_grid_id: mapGridId }),
    ...(navigationReady === undefined ? {} : { navigation_ready: navigationReady }),
    ...(route === undefined || route.map_generation !== mapGeneration ? {} : { route_progress: route }),
    connected: value["connected"],
    localized: value["localized"],
    map_ref: mapRef,
    home,
    task_revision: value["task_revision"],
    runnable_task_ids: runnable as string[],
    execution_status: value["execution_status"],
    collected_at: value["collected_at"],
    stale: value["stale"],
    last_synced_at: value["last_synced_at"],
    tasks,
    home_revision: homeRevision,
    robot_pose: robotPose,
    navigation_block_reason: navigationBlockReason,
    scan_points: scanPoints,
    ...(scanLayer === undefined ? {} : { scan_layer: scanLayer }),
  };
}

function parseTasks(value: unknown): TaskSummary[] | null {
  if (value === undefined) return [];
  if (!Array.isArray(value) || value.length > 200) return null;
  const tasks: TaskSummary[] = [];
  for (const item of value) {
    if (!isRecord(item) || !isText(item["task_id"], 128) || !isCount(item["revision"])) return null;
    if (typeof item["enabled"] !== "boolean") return null;
    //Compatible: legacy summaries omit name and display their stable ID.
    if ('name' in item && !isTaskName(item['name'])) return null;
    tasks.push({ ...('name' in item ? { name: item['name'] as string } : {}), task_id: item["task_id"], revision: item["revision"], enabled: item["enabled"] });
  }
  return tasks;
}

/** Matches the car's TaskNavigationState, including unique action identities. */
function parseTaskNavigationState(value: unknown): Json | null {
  if (!isRecord(value)) return null;
  const keys = ["execution_id", "phase", "epoch", "completed", "remaining"];
  if (keys.some(key => !(key in value))) return null;
  if (!isText(value["execution_id"], 128)) return null;
  const phase = value["phase"];
  if (typeof phase !== "string" || !["starting", "running", "revoking", "paused", "succeeded", "canceled", "failed"].includes(phase)) return null;
  if (!isCount(value["epoch"]) || !Number.isSafeInteger(value["epoch"])) return null;
  const completed = value["completed"], remaining = value["remaining"];
  if (!Array.isArray(completed) || !Array.isArray(remaining)) return null;
  const actions: unknown[] = [...completed, ...remaining];
  if (!actions.every(id => isText(id, 256)) || new Set(actions).size !== actions.length) return null;
  //Compatible: lifecycle extensions do not become part of the defined response state.
  return { execution_id: value["execution_id"], phase, epoch: value["epoch"], completed, remaining };
}

function parseResponsePayload(value: unknown): ResponsePayload | null {
  if (!isRecord(value) || typeof value["ok"] !== "boolean") return null;
  const requestType = value["request_type"];
  if (!(RESPONSE_REQUEST_TYPES as readonly unknown[]).includes(requestType) && !(VEHICLE_REQUEST_TYPES as readonly unknown[]).includes(requestType)) return null;
  const error = value["error"] ?? null;
  if (error !== null && !(ERROR_CODES as readonly unknown[]).includes(error)) return null;
  // Same rule as ResponsePayload.consistent_result: success and error cannot agree.
  if (value["ok"] === (error !== null)) return null;
  const status = value["status"] ?? null;
  if (status !== null && !(RESPONSE_STATUSES as readonly unknown[]).includes(status)) return null;
  const operationId = value["operation_id"] ?? null;
  if (operationId !== null && typeof operationId !== "string") return null;
  let data = value["data"];
  if (typeof requestType !== "string") return null;
  if (value["ok"] && requestType.startsWith("learning.")) {
    try {
      if (requestType === "learning.start") decodeLearningStart(value["data"]);
      else decodeLearningStatus(value["data"]);
    } catch { return null; }
  }
  const recovery = RECOVERY_REQUEST_TYPES.some(type => type === requestType);
  if (recovery) {
    if (!value["ok"] && data !== undefined && data !== null) return null;
    if (value["ok"]) {
      try {
        if (requestType === "module.status") decodeModuleRecoverySnapshot(data);
        else if (requestType === "module.restart") decodeModuleRestartReceipt(data);
        else decodeModuleRestartResult(data);
      } catch { return null; }
    }
  }
  const typed = recovery || VEHICLE_REQUEST_TYPES.includes(requestType) || requestType === "control.acquire" || requestType === "control.release";
  const expectsData = (recovery || isWorkspaceRequestType(requestType) || (requestType.startsWith("settings.") || requestType.startsWith("learning.")) || requestType === "control.acquire") && value["ok"];
  //Compatible: older navigation and non-task operation.query replies omit lifecycle data.
  const optionalTask = requestType === "navigation.goal" || requestType === "navigation.return_home" || requestType === "operation.query";
  if (optionalTask) {
    if (data !== undefined && data !== null) {
      if (!value["ok"]) return null;
      data = parseTaskNavigationState(data);
      if (data === null) return null;
    }
  } else if (expectsData ? (!isRecord(data) && !(requestType === "settings.result" && data === null)) : data !== undefined && data !== null && (!typed || !isRecord(data))) return null;
  return {
    ...(isRecord(data) ? { data } : {}),
    request_type: requestType as ResponsePayload["request_type"],
    ok: value["ok"],
    error: error as ErrorCode | null,
    operation_id: operationId,
    status: status as ResponseStatus | null,
  };
}

/** Validate one inbound text frame. Anything malformed, oversized or of another type is null. */
export function parseInbound(raw: unknown): InboundEnvelope | null {
  if (typeof raw !== "string" || raw.length > MAX_MESSAGE_BYTES) return null;
  let data: unknown;
  try {
    data = JSON.parse(raw);
  } catch {
    return null;
  }
  if (!isRecord(data) || data["v"] !== PROTOCOL_VERSION) return null;
  if (
    !isText(data["robot_id"], 128) ||
    !isText(data["session_id"], 128) ||
    !isCount(data["connection_epoch"]) ||
    !isText(data["request_id"], 128) ||
    !isCount(data["seq"]) ||
    !isFiniteNumber(data["expires_at"])
  ) {
    return null;
  }
  const base: EnvelopeBase = {
    v: PROTOCOL_VERSION,
    robot_id: data["robot_id"],
    session_id: data["session_id"],
    connection_epoch: data["connection_epoch"],
    request_id: data["request_id"],
    seq: data["seq"],
    expires_at: data["expires_at"],
  };
  if (data["type"] === "snapshot") {
    if (!Number.isSafeInteger(base.seq)) return null;
    const payload = parseSnapshotPayload(data["payload"]);
    return payload === null ? null : { ...base, type: "snapshot", payload };
  }
  if (data["type"] === "response") {
    const payload = parseResponsePayload(data["payload"]);
    return payload === null ? null : { ...base, type: "response", payload };
  }
  return null;
}

/** Parse only the four existing signaling frame shapes; command parsing remains unchanged. */
export function parseVideoInbound(raw: unknown): VideoSignalEnvelope | null {
  if (typeof raw !== "string" || raw.length > MAX_MESSAGE_BYTES) return null;
  let data: unknown;
  try {
    data = JSON.parse(raw);
  } catch {
    return null;
  }
  if (!isRecord(data) || data["v"] !== PROTOCOL_VERSION || !isRecord(data["payload"])) return null;
  if (
    !isText(data["robot_id"], 128) ||
    !isText(data["session_id"], 128) ||
    !isCount(data["connection_epoch"]) ||
    !isText(data["request_id"], 128) ||
    !isCount(data["seq"]) ||
    !isFiniteNumber(data["expires_at"])
  ) return null;
  const base: EnvelopeBase = {
    v: PROTOCOL_VERSION,
    robot_id: data["robot_id"],
    session_id: data["session_id"],
    connection_epoch: data["connection_epoch"],
    request_id: data["request_id"],
    seq: data["seq"],
    expires_at: data["expires_at"],
  };
  const payload = data["payload"];
  if ((data["type"] === "video.offer" || data["type"] === "video.answer") && isText(payload["sdp"], 16_384)) {
    return { ...base, type: data["type"], payload: { sdp: payload["sdp"] } };
  }
  if (
    data["type"] === "video.candidate" &&
    isText(payload["candidate"], 512) &&
    payload["candidate"].startsWith("candidate:")
  ) {
    return { ...base, type: data["type"], payload: { candidate: payload["candidate"] } };
  }
  //Compatible: close has no defined payload fields; ignore producer extensions.
  if (data["type"] === "video.close") {
    return { ...base, type: data["type"], payload: {} };
  }
  return null;
}

export function isRequestType(value: string): value is RequestType {
  return (REQUEST_TYPES as readonly string[]).includes(value);
}

/** Relay-owned transport identity, independent of runtime report delivery. */
export function parseControlConnection(raw: unknown): { robot_id: string; connection_epoch: number } | null {
  if (typeof raw !== 'string' || new TextEncoder().encode(raw).length > MAX_MESSAGE_BYTES) return null;
  try {
    const value: unknown = JSON.parse(raw);
    //Compatible: transport announcements may include additional relay metadata.
    if (!isRecord(value)
      || value.v !== PROTOCOL_VERSION || value.type !== 'control.connection'
      || !isText(value.robot_id, 128) || !Number.isSafeInteger(value.connection_epoch)
      || (value.connection_epoch as number) < 0) return null;
    return { robot_id: value.robot_id as string, connection_epoch: value.connection_epoch as number };
  } catch {
    return null;
  }
}

/** Malformed diagnostics never replace a valid control observation. */
function parsePerformance(value: unknown): PerformanceReading | undefined {
  if (!isRecord(value) || !isCount(value["sequence"]) || value["sequence"] < 1 ||
      !isFiniteNumber(value["sampled_at"]) || value["scope"] !== "procfs_visible" ||
      !isCount(value["cpu_count"])) return undefined;
  const nullable = (v: unknown, max = Number.MAX_SAFE_INTEGER): boolean =>
    v === null || isFiniteNumber(v) && v >= 0 && v <= max;
  if (!nullable(value["cpu_percent"], 100) || !nullable(value["memory_total_bytes"]) ||
      !nullable(value["memory_used_bytes"]) || !(value["interval_s"] === null ||
      isFiniteNumber(value["interval_s"]) && value["interval_s"] > 0)) return undefined;
  const modules = value["modules"];
  if (!Array.isArray(modules) || modules.length > 3) return undefined;
  const names = new Set<string>();
  for (const row of modules) {
    if (!isRecord(row) || typeof row["name"] !== "string" ||
        !["video", "navigation", "mapping"].includes(row["name"]) || names.has(row["name"]) ||
        typeof row["status"] !== "string" || !["running", "inactive", "unavailable"].includes(row["status"]) ||
        !nullable(row["cpu_percent"], 100) || !nullable(row["rss_bytes"]) ||
        !isCount(row["process_count"]) || row["process_count"] > 128) return undefined;
    names.add(row["name"]);
  }
  return value as unknown as PerformanceReading;
}
