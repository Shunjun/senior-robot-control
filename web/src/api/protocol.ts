import { RECOVERY_MODULES, RECOVERY_PHASES, RECOVERY_BLOCKS, RECOVERY_REQUEST_TYPES } from './generated/messages';
export { RECOVERY_MODULES, RECOVERY_PHASES, RECOVERY_BLOCKS, RECOVERY_REQUEST_TYPES };
import type { OutputLocalObservations, RequestPayloads, RequestResults } from './generated/messages';
//Compatible: preserve existing imports while wire structures come from the canonical registry.
import { ERROR_CODES, SIMPLE_REQUEST_TYPES, OPERATION_REQUEST_TYPES, WORKSPACE_REQUEST_TYPES, REQUEST_TYPES, RESPONSE_REQUEST_TYPES, ENVELOPE_FIELDS, SNAPSHOT_FIELDS, RESPONSE_STATUSES, VIDEO_SIGNAL_TYPES } from "./generated/messages";
export { ERROR_CODES, SIMPLE_REQUEST_TYPES, OPERATION_REQUEST_TYPES, WORKSPACE_REQUEST_TYPES, REQUEST_TYPES, RESPONSE_REQUEST_TYPES, ENVELOPE_FIELDS, SNAPSHOT_FIELDS, RESPONSE_STATUSES, VIDEO_SIGNAL_TYPES };
import { isTaskName, decodeLearningStart, decodeLearningStatus, decodeVehicleFrame, VEHICLE_REQUEST_TYPES, type VehicleFrame } from "./vehicleState";
import type { InputControlAcquireRequest, InputFor, OutputMapRefPayload, OutputHomePayload, OutputTaskSummaryPayload, OutputRouteProgress, OutputScanPointPayload, OutputRobotPosePayload, OutputModulePerformance, OutputPerformancePayload, OutputSnapshotPayload, OutputScanLayerPayload, OutputRobotSummary, OutputTaskNavigationState, RequestKind } from "./generated/messages";
// Wire DTOs are generated; the browser keeps only its normalized state projections.

export const PROTOCOL_VERSION = 1;
export const MAX_MESSAGE_BYTES = 65536;
const MAX_LIDAR_PREVIEW_POINTS = 180;

export type ErrorCode = (typeof ERROR_CODES)[number];

//Compatible: preserve public recovery imports using canonical generated DTOs.
export type ModuleRecoverySnapshot = NonNullable<RequestResults['module.status']['data']>;
export type ModuleRecoveryState = ModuleRecoverySnapshot['modules'][number];
export type RecoveryModuleId = ModuleRecoveryState['module_id'];
export type RecoveryPhase = ModuleRecoveryState['phase'];
export type RecoveryBlockReason = NonNullable<ModuleRecoveryState['restart_block_reason']>;
export type ModuleRestartBody = RequestPayloads['module.restart'];
export type ModuleRestartReceipt = NonNullable<RequestResults['module.restart']['data']>;
export type ModuleRestartResult = NonNullable<RequestResults['module.restart.status']['data']>;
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

export type WorkspaceRequestType = (typeof WORKSPACE_REQUEST_TYPES)[number];

export function isWorkspaceRequestType(type: string): type is WorkspaceRequestType {
  return (WORKSPACE_REQUEST_TYPES as readonly string[]).includes(type);
}

/** Requests with correlated responses; streaming intent stays separate. */

export type RequestType = (typeof REQUEST_TYPES)[number];

export type ResponseStatus = (typeof RESPONSE_STATUSES)[number];

export type VideoSignalType = (typeof VIDEO_SIGNAL_TYPES)[number];
export type VideoSignalEnvelope = InputFor<VideoSignalType>;
export type VideoSignalArgs = { [K in VideoSignalType]: [type: K, payload: InputFor<K>['payload']] }[VideoSignalType];

export type EnvelopeBase = Omit<InputControlAcquireRequest, "type" | "payload" | "controller_generation">;

export type MapRef = OutputMapRefPayload;

//Compatible: earlier snapshots omit Home geometry.
export type HomeSummary = Omit<OutputHomePayload, "pose"> & { pose?: OutputHomePayload["pose"] };

/**
 * SnapshotPayload: the robot's own view of itself. On the control socket the cloud always adds
 * `stale` and `last_synced_at` from its cache; the console never substitutes its own clock.
 */
export type TaskSummary = Omit<OutputTaskSummaryPayload, "name"> & { name?: string };

const ROUTE_STATUSES = [
  "starting", "running", "succeeded", "failed", "cancel_pending", "canceled",
] as const;

export type RouteProgress = Pick<OutputRouteProgress, "execution_id" | "task_id" | "map_generation" | "status" | "active_waypoint_index">;

export type MapPoint = OutputScanPointPayload;

export type RobotPose = OutputRobotPosePayload;

export type ModulePerformance = OutputModulePerformance;

export type PerformanceReading = OutputPerformancePayload;

//Compatible: normalized browser state fills legacy defaults and keeps explicit null telemetry.
export type SnapshotPayload = Omit<OutputSnapshotPayload, "home" | "vehicle_ui" | "tasks" | "robot_pose" | "vehicle_dimensions" | "navigation_block_reason" | "last_synced_at" | "route_progress"> & {
  home: HomeSummary | null;
  vehicle_ui?: VehicleFrame;
  tasks?: TaskSummary[];
  robot_pose?: RobotPose | null;
  vehicle_dimensions?: NonNullable<OutputSnapshotPayload["vehicle_dimensions"]>;
  navigation_block_reason?: string | null;
  last_synced_at: number;
  route_progress?: RouteProgress;
};

export type ScanLayer = OutputScanLayerPayload;

export interface ResponsePayload {
  request_type: RequestKind;
  ok: boolean;
  error?: ErrorCode | null;
  operation_id?: string | null;
  status?: ResponseStatus | null;
  data?: Record<string, unknown> | null;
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
//Compatible: older cloud summaries omit reconnecting.
export type RobotSummary = Omit<OutputRobotSummary, "reconnecting"> & { reconnecting?: boolean };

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
  //Compatible: missing coordinates in old snapshots must never create a marker.
  const pose = value["pose"] == null ? null : parseRobotPose(value["pose"]);
  if (pose === undefined) return undefined;
  return { waypoint_id: value["waypoint_id"], map_ref: mapRef, status: value["status"], pose };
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

function parseVehicleDimensions(value: unknown) {
  if (!isRecord(value)) return undefined;
  const length = value["length_m"];
  const width = value["width_m"];
  if (!isFiniteNumber(length) || !isFiniteNumber(width) || length <= 0 || width <= 0) return undefined;
  return { length_m: length, width_m: width };
}

type ScanPoints = NonNullable<OutputSnapshotPayload["scan_points"]>;

function parseScanPoints(value: unknown): ScanPoints | null {
  //Compatible: legacy snapshots may omit or null the scan overlay.
  if (value === undefined || value === null) return [];
  if (!Array.isArray(value)) return null;
  if (typeof value[0] === "number") {
    return value.length % 2 === 0 && value.length <= 2 * MAX_LIDAR_PREVIEW_POINTS &&
      value.every(isFiniteNumber) ? value : null;
  }
  //Compatible: older vehicles publish a list of {x,y} objects.
  if (value.length > MAX_LIDAR_PREVIEW_POINTS) return null;
  const points: MapPoint[] = [];
  for (const point of value) {
    if (!isRecord(point) || !isFiniteNumber(point["x"]) || !isFiniteNumber(point["y"])) return null;
    points.push({ x: point["x"], y: point["y"] });
  }
  return points;
}

function parseLocalSample(value: Json) {
  const { frame, source_id, sequence, stamp_ns, sampled_at, expires_at, remaining_s } = value;
  if (!isText(frame, 128) || typeof source_id !== "string" || !/^[a-f0-9]{64}$/.test(source_id) ||
      !isCount(sequence) || sequence === 0 || typeof stamp_ns !== "string" ||
      !/^(0|[1-9][0-9]{0,18})$/.test(stamp_ns) ||
      !isFiniteNumber(sampled_at) || sampled_at < 0 || !isFiniteNumber(expires_at) ||
      !isFiniteNumber(remaining_s) || remaining_s <= 0 || remaining_s > expires_at - sampled_at) return undefined;
  return { frame, source_id, sequence, stamp_ns, sampled_at, expires_at, remaining_s };
}

function parseLocalObservations(value: unknown): OutputLocalObservations | undefined {
  //Compatible: only project the optional sensor lanes reported by newer vehicles.
  if (!isRecord(value)) return undefined;
  const { odometry, lidar } = value;
  const result: OutputLocalObservations = {};
  if (isRecord(odometry)) {
    const sample = parseLocalSample(odometry);
    const pose = parseRobotPose(odometry.pose);
    if (sample && pose && isText(odometry.child_frame, 128)) {
      result.odometry = { ...sample, pose, child_frame: odometry.child_frame };
    }
  }
  if (isRecord(lidar)) {
    const sample = parseLocalSample(lidar);
    const points = Array.isArray(lidar.points) ? parseScanPoints(lidar.points) : null;
    if (sample && points) result.lidar = { ...sample, points };
  }
  return result.odometry || result.lidar ? result : undefined;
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
      !isCount(hits) || !Number.isSafeInteger(hits) || !isCount(preview) || preview > MAX_LIDAR_PREVIEW_POINTS ||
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
    !runnable.every((id: unknown): id is string => isText(id, 128)) ||
    !isText(value["execution_status"], 64) ||
    !isFiniteNumber(value["collected_at"]) ||
    typeof value["stale"] !== "boolean" ||
    !isFiniteNumber(value["last_synced_at"])
  ) {
    return null;
  }
  const robotPose = parseRobotPose(value["robot_pose"]);
  const scanPoints = parseScanPoints(value["scan_points"]);
  const vehicleDimensions = parseVehicleDimensions(value["vehicle_dimensions"]);
  if (robotPose === undefined || scanPoints === null) return null;
  const pointCount = typeof scanPoints[0] === "number" ? scanPoints.length / 2 : scanPoints.length;
  const scanLayer = parseScanLayer(value["scan_layer"], pointCount);
  if (scanLayer === null) return null;
  const localObservations = parseLocalObservations(value["local_observations"]);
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
    runnable_task_ids: runnable,
    execution_status: value["execution_status"],
    collected_at: value["collected_at"],
    stale: value["stale"],
    last_synced_at: value["last_synced_at"],
    tasks,
    home_revision: homeRevision,
    robot_pose: robotPose,
    ...(vehicleDimensions === undefined ? {} : { vehicle_dimensions: vehicleDimensions }),
    navigation_block_reason: navigationBlockReason,
    scan_points: scanPoints,
    ...(scanLayer === undefined ? {} : { scan_layer: scanLayer }),
    ...(localObservations === undefined ? {} : { local_observations: localObservations }),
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
    tasks.push({ ...(isTaskName(item['name']) ? { name: item['name'] } : {}), task_id: item["task_id"], revision: item["revision"], enabled: item["enabled"] });
  }
  return tasks;
}

/** Matches the car's TaskNavigationState, including unique action identities. */
export function parseTaskNavigationState(value: unknown): OutputTaskNavigationState | null {
  if (!isRecord(value)) return null;
  const keys = ["execution_id", "phase", "epoch", "completed", "remaining"];
  if (keys.some(key => !(key in value))) return null;
  if (!isText(value["execution_id"], 128)) return null;
  const phase = (["starting", "running", "revoking", "paused", "succeeded", "canceled", "failed"] as const).find(item => item === value["phase"]);
  if (phase === undefined) return null;
  if (!isCount(value["epoch"]) || !Number.isSafeInteger(value["epoch"])) return null;
  const completed = value["completed"], remaining = value["remaining"];
  if (!Array.isArray(completed) || !Array.isArray(remaining)) return null;
  const actions: unknown[] = [...completed, ...remaining];
  if (!completed.every((id: unknown): id is string => isText(id, 256)) || !remaining.every((id: unknown): id is string => isText(id, 256)) || new Set(actions).size !== actions.length) return null;
  //Compatible: lifecycle extensions do not become part of the defined response state.
  return { execution_id: value["execution_id"], phase, epoch: value["epoch"], completed, remaining };
}

function parseResponsePayload(value: unknown): ResponsePayload | null {
  if (!isRecord(value) || typeof value["ok"] !== "boolean") return null;
  const requestType = RESPONSE_REQUEST_TYPES.find(item => item === value["request_type"]);
  if (requestType === undefined) return null;
  const rawError = value["error"] ?? null;
  const error = rawError === null ? null : ERROR_CODES.find(item => item === rawError);
  if (error === undefined) return null;
  // Same rule as ResponsePayload.consistent_result: success and error cannot agree.
  if (value["ok"] === (error !== null)) return null;
  const rawStatus = value["status"] ?? null;
  const status = rawStatus === null ? null : RESPONSE_STATUSES.find(item => item === rawStatus);
  if (status === undefined) return null;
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
  if (requestType.startsWith("imu.calibration.") && !value["ok"] && data !== undefined && data !== null) return null;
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
  const expectsData = (recovery || isWorkspaceRequestType(requestType) || requestType.startsWith("imu.calibration.") || (requestType.startsWith("settings.") || requestType.startsWith("learning.")) || requestType === "control.acquire") && value["ok"];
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
    ...(isRecord(data) || (requestType === "settings.result" && data === null) ? { data } : {}),
    request_type: requestType,
    ok: value["ok"],
    error,
    operation_id: operationId,
    status,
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
  if ((data["type"] === "video.offer" || data["type"] === "video.answer") && isText(payload["sdp"], 16_180)) {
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
      || !isText(value.robot_id, 128) || !isCount(value.connection_epoch) || !Number.isSafeInteger(value.connection_epoch)) return null;
    return { robot_id: value.robot_id, connection_epoch: value.connection_epoch };
  } catch {
    return null;
  }
}

/** Malformed diagnostics never replace a valid control observation. */
function parsePerformance(value: unknown): PerformanceReading | undefined {
  if (!isRecord(value) || !isCount(value["sequence"]) || value["sequence"] < 1 ||
      !isFiniteNumber(value["sampled_at"]) || value["scope"] !== "procfs_visible" ||
      !isCount(value["cpu_count"])) return undefined;
  const nullable = (v: unknown, max = Number.MAX_SAFE_INTEGER): v is number | null =>
    v === null || isFiniteNumber(v) && v >= 0 && v <= max;
  if (!nullable(value["cpu_percent"], 100) || !nullable(value["memory_total_bytes"]) ||
      !nullable(value["memory_used_bytes"]) || !(value["interval_s"] === null ||
      isFiniteNumber(value["interval_s"]) && value["interval_s"] > 0)) return undefined;
  const modules = value["modules"];
  if (!Array.isArray(modules) || modules.length > 3) return undefined;
  const names = new Set<string>();
  const decoded: ModulePerformance[] = [];
  for (const row of modules) {
    const name = (["video", "navigation", "mapping"] as const).find(item => item === row?.name);
    const status = (["running", "inactive", "unavailable"] as const).find(item => item === row?.status);
    if (!isRecord(row) || typeof row["name"] !== "string" ||
        !["video", "navigation", "mapping"].includes(row["name"]) || names.has(row["name"]) ||
        typeof row["status"] !== "string" || !["running", "inactive", "unavailable"].includes(row["status"]) ||
        !nullable(row["cpu_percent"], 100) || !nullable(row["rss_bytes"]) ||
        !isCount(row["process_count"]) || row["process_count"] > 128) return undefined;
    names.add(row["name"]);
    if (name === undefined || status === undefined) return undefined;
    decoded.push({ ...row, name, status, cpu_percent: row["cpu_percent"], rss_bytes: row["rss_bytes"], process_count: row["process_count"] });
  }
  return { ...value, sequence: value["sequence"], sampled_at: value["sampled_at"], scope: value["scope"], cpu_count: value["cpu_count"], cpu_percent: value["cpu_percent"], memory_total_bytes: value["memory_total_bytes"], memory_used_bytes: value["memory_used_bytes"], interval_s: value["interval_s"], modules: decoded };
}
