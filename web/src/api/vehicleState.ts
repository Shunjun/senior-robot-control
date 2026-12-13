import type { OutputBodyReference, OutputDrivingValues, OutputLoggingValues, OutputSettingsSnapshot, OutputSettingsCapabilities, OutputSettingsGetData, OutputSettingsResultData, OutputLogGap, OutputLogEntry, OutputLogPage, OutputLogQuery, OutputLogDownloadData, OutputLearningStartReceipt, OutputLearningStatus, OutputVehicleUI, OutputTaskExecutionView, OutputRuntimeObservation, OutputUIManualAuthority, OutputTaskNavigationState, OutputPreparedAuthorityPayload } from "./generated/messages";
import { newId } from "../ids";
import type { InputFor, RequestPayloads, RequestResults } from "./generated/messages";
import type { OutputImuCalibrationStatus } from "./generated/messages";
/** Versioned vehicle UI contract. New routes require an explicit car capability. */
export type Mode = 'unknown' | 'idle' | 'manual' | 'task' | 'braking' | 'obstacle_hold' | 'feedback_stop' | 'execution_fault' | 'estop';
export type Capability = 'runtime.v1' | 'motion.intent.v1' | 'settings.v1' | 'task.execution.v1' | 'logs.v1' | 'learning.v1' | 'task.names.v1' | 'imu.calibration.v1' | 'map.home.v1' | 'map.clear.v1';
export type Action = 'acquire' | 'estop_reset' | 'fault_recover';
export type TaskAction = RequestPayloads['task.execution.command']['action'];
export type Level = OutputLogEntry['level'];
export type BodyReference = OutputBodyReference;
export type VehicleTelemetry = NonNullable<OutputVehicleUI['vehicle_telemetry']>;
//Compatible: legacy execution reports omit display metadata; known nulls are rejected.
export type TaskExecution = Pick<OutputTaskExecutionView, 'task_id' | 'version' | 'completed' | 'total' | 'stopped_for'> & {
  name?: string;
  definition_task_id?: string;
  phase: OutputTaskNavigationState['phase'];
  allowed_actions: readonly TaskAction[];
};
export type ManualAuthorityView = Pick<OutputUIManualAuthority, 'authority_id' | 'state'>;
export type RuntimeObservation = Pick<OutputRuntimeObservation, 'status' | 'last_sampled_steady' | 'age_seconds'>;
/** Known control projection after runtime enum checks and extension filtering. */
export type VehicleFrame = Pick<OutputVehicleUI, 'schema' | 'sequence' | 'reason' | 'estop_revision' | 'fault_revision' | 'wheel_linear_mps'> & {
  //Compatible: previous agents omit observation metadata.
  observation?: RuntimeObservation;
  manual_authority: ManualAuthorityView | null;
  mode: Mode;
  confirmed_estop_status: 'unknown' | 'clear' | 'software_latched';
  body_reference: BodyReference | null;
  //Compatible: older Agents have no native display telemetry extension.
  vehicle_telemetry?: VehicleTelemetry | null;
  task: TaskExecution | null;
  allowed_actions: readonly Action[];
  capabilities: readonly Capability[];
};
export interface VehicleView {
  manual_connected: boolean;
  available: boolean;
  received_at_ms: number | null;
  frame: VehicleFrame | null;
  connected: boolean;
  rtt_ms: number | null;
}
export type Authority = Pick<OutputPreparedAuthorityPayload, 'authority_id'> & {
  state: 'prepared';
};
export type Intent = InputFor<'drive.intent'>['payload'];
export type DrivingSettings = OutputDrivingValues;
export type LoggingSettings = OutputLoggingValues;
export type SettingsSnapshot = OutputSettingsSnapshot;
export type SettingsCapabilities = OutputSettingsCapabilities;
export type SettingsData = OutputSettingsGetData;
export type SettingsGroup = OutputSettingsResultData['group'];
/** The settings form submits complete values, matching its existing local validator. */
export type SettingsRequest = Pick<RequestPayloads['settings.apply'], 'request_id' | 'expected_version'> &
  ({ group: 'driving'; values: DrivingSettings } | { group: 'logging'; values: LoggingSettings }) & { restore_defaults: boolean };
export type SettingsReceipt = Omit<OutputSettingsResultData, 'reason'> & {
  reason: 'applied' | 'version_conflict' | 'stop_required' | 'invalid_values' | 'request_conflict';
};
export type LogGap = OutputLogGap;
//Compatible: existing browser logs display unknown future loss reasons verbatim.
export type LogEntry = Omit<OutputLogEntry, 'loss_reason'> & { loss_reason: string | null };
export type LogPage = Omit<OutputLogPage, 'entries' | 'gaps'> & { entries: readonly LogEntry[]; gaps: readonly LogGap[] };
export type LogQuery = Omit<OutputLogQuery, 'levels'> & { levels: readonly Level[] };
export type LogDownload = Omit<OutputLogDownloadData, 'gaps'> & { gaps: readonly LogGap[] };
/** Independent authenticated log route: never multiplex its outbox onto control. */
export interface VehicleLogPort {
  query(query: LogQuery): Promise<LogPage>;
  follow(query: LogQuery, onPage: (page: LogPage) => void, onError: (error: Error) => void): () => void;
  download(query: LogQuery): Promise<LogDownload>;
}
/** Local transport backpressure: no sample was sent and the held input may retry fresh. */
export class IntentBackpressureError extends Error {
  override name = 'IntentBackpressureError';
  constructor() {
    super('motion socket is buffered');
  }
}
export type LearningStart = OutputLearningStartReceipt;
export type LearningStatus = OutputLearningStatus;
function learningId(value: unknown): string {
  const id = text(value, 32);
  if (!/^[0-9a-f]{32}$/.test(id)) throw new VehicleDecodeError();
  return id;
}
export function decodeLearningStart(value: unknown): LearningStart {
  const r = record(value, ['start_request_id', 'attempt_id', 'state']);
  const id = text(r.start_request_id);
  if (!id) throw new VehicleDecodeError();
  return { start_request_id: id, attempt_id: learningId(r.attempt_id), state: oneOf(r.state, ['accepted', 'busy']) };
}
export function decodeLearningStatus(value: unknown): LearningStatus {
  const r = record(value, ['run_id', 'active_revision', 'active_model', 'attempt_id', 'phase', 'reason', 'motion_complete', 'capture_complete', 'compute_complete', 'durable', 'can_start', 'cannot_start_reason']);
  return {
    run_id: learningId(r.run_id), active_revision: count(r.active_revision),
    active_model: nullable(r.active_model, value => {
      const model = record(value, ['attempt_id', 'model_id', 'point_count']);
      return { attempt_id: learningId(model.attempt_id), model_id: learningId(model.model_id), point_count: count(model.point_count, 2048) };
    }),
    attempt_id: learningId(r.attempt_id), phase: text(r.phase, 64), reason: text(r.reason, 256),
    motion_complete: boolean(r.motion_complete), capture_complete: boolean(r.capture_complete),
    compute_complete: boolean(r.compute_complete), durable: boolean(r.durable),
    can_start: boolean(r.can_start), cannot_start_reason: nullable(r.cannot_start_reason, v => text(v, 256))
  };
}
export interface VehiclePort {
  getRobotId(): string | null;
  imuCalibrationStart(jobId: string): Promise<ImuCalibrationStatus>;
  imuCalibrationStatus(jobId?: string): Promise<ImuCalibrationStatus>;
  getSnapshot(): VehicleView;
  subscribe(listener: () => void): () => void;
  fenceManual(): void;
  onManualFenced(listener: () => void): () => void;
  acquire(): Promise<Authority>;
  release(authorityId: string): Promise<void>;
  stop(authorityId: string, gesture: number): Promise<void>;
  /** Resolves after local send; vehicle status arrives independently. */
  intent(value: Intent): Promise<void>;
  recover(kind: 'estop_reset' | 'fault_recover'): Promise<void>;
  taskCommand(action: TaskAction): Promise<void>;
  learningStart(requestId: string, activeRevision: number): Promise<LearningStart>;
  learningStatus(query?: { attempt_id?: string; start_request_id?: string }): Promise<LearningStatus>;
  settingsRead(): Promise<SettingsData>;
  settingsApply(request: SettingsRequest): Promise<SettingsReceipt>;
  settingsResult(id: string): Promise<SettingsReceipt | null>;
  readonly logs: VehicleLogPort | null;
}
export const EMPTY_VIEW: VehicleView = Object.freeze({
  manual_connected: false,
  available: false,
  received_at_ms: null,
  frame: null,
  connected: false,
  rtt_ms: null
});
const MODES: readonly Mode[] = ['unknown', 'idle', 'manual', 'task', 'braking', 'obstacle_hold', 'feedback_stop', 'execution_fault', 'estop'];
const CAPS: readonly Capability[] = ['runtime.v1', 'motion.intent.v1', 'settings.v1', 'task.execution.v1', 'logs.v1', 'learning.v1', 'task.names.v1', 'imu.calibration.v1', 'map.home.v1', 'map.clear.v1'];
const LEVELS: readonly Level[] = ['DEBUG', 'INFO', 'WARNING', 'ERROR', 'CRITICAL'];
const ACTIONS: readonly Action[] = ['acquire', 'estop_reset', 'fault_recover'];
const TASK_ACTIONS: readonly TaskAction[] = ['pause', 'resume', 'cancel', 'takeover'];
const DRIVING = ['low_linear_mps', 'high_linear_mps', 'low_angular_rps', 'high_angular_rps', 'reverse_linear_mps', 'degraded_linear_mps'] as const;
export class VehicleDecodeError extends Error {
  constructor() {
    super('车端数据格式不合法');
  }
}
export type ImuCalibrationStatus = OutputImuCalibrationStatus;
function imuJobId(value: unknown): string {
  const id = text(value, 512);
  if (!id || Array.from(id).length > 128) throw new VehicleDecodeError();
  return id;
}
export function decodeImuCalibrationStatus(value: unknown): ImuCalibrationStatus {
  const keys = ['job_id', 'state', 'duration_seconds', 'reason', 'summary', 'applied'];
  const r = record(value, keys);
  //Compatible: accept old false-only responses and confirmed publications from new agents.
  if (Object.keys(r).some(key => !keys.includes(key)) || r.duration_seconds !== 10 || typeof r.applied !== 'boolean') throw new VehicleDecodeError();
  const state = oneOf(r.state, ['idle', 'waiting', 'sampling', 'saved', 'failed', 'interrupted', 'unknown']);
  const job_id = nullable(r.job_id, imuJobId);
  const reason = nullable(r.reason, value => oneOf(value, ['busy', 'sampling_failed', 'storage_failed', 'worker_failed', 'service_interrupted'] as const));
  const summary = nullable(r.summary, value => {
    const row = record(value, ['sample_count', 'bias_z_rad_s']);
    const sample_count = count(row.sample_count);
    if (Object.keys(row).length !== 2 || sample_count < 100) throw new VehicleDecodeError();
    return { sample_count, bias_z_rad_s: number(row.bias_z_rad_s) };
  });
  if ((r.applied && state !== 'saved') || (state === 'idle') !== (job_id === null) || (state === 'saved') !== (summary !== null) ||
      ((state === 'idle' || state === 'saved') && reason !== null) ||
      ((state === 'failed' || state === 'interrupted') && (reason === null || reason === 'busy')) ||
      (['waiting', 'sampling', 'unknown'].includes(state) && reason !== null && reason !== 'busy')) throw new VehicleDecodeError();
  return { job_id, state, duration_seconds: 10, reason, summary, applied: r.applied };
}
export function record(value: unknown, keys?: readonly string[]): Record<string, unknown> {
  if (typeof value !== 'object' || value === null || Array.isArray(value)) throw new VehicleDecodeError();
  const r = value as Record<string, unknown>;
  //Compatible: producers may add fields; required fields and decoded values remain validated.
  if (keys && keys.some(k => !(k in r))) throw new VehicleDecodeError();
  return r;
}
export function text(value: unknown, bytes = 128): string {
  if (typeof value !== 'string' || new TextEncoder().encode(value).length > bytes) throw new VehicleDecodeError();
  return value;
}
export function number(value: unknown, min = -Infinity, max = Infinity): number {
  if (typeof value !== 'number' || !Number.isFinite(value) || value < min || value > max) throw new VehicleDecodeError();
  return value;
}
export function count(value: unknown, max = Number.MAX_SAFE_INTEGER): number {
  const n = number(value, 0, max);
  if (!Number.isSafeInteger(n)) throw new VehicleDecodeError();
  return n;
}
export function boolean(value: unknown): boolean {
  if (typeof value !== 'boolean') throw new VehicleDecodeError();
  return value;
}
export function oneOf<T extends string>(value: unknown, values: readonly T[]): T {
  if (typeof value !== 'string' || !values.includes(value as T)) throw new VehicleDecodeError();
  return value as T;
}
export function array<T>(value: unknown, parse: (item: unknown) => T, max: number): T[] {
  if (!Array.isArray(value) || value.length > max) throw new VehicleDecodeError();
  return value.map(parse);
}
function nullable<T>(value: unknown, parse: (item: unknown) => T): T | null {
  return value === null ? null : parse(value);
}
function body(value: unknown): BodyReference {
  const r = record(value, ['kind', 'average', 'source', 'age_seconds', 'stale']);
  const a = record(r.average, ['vx', 'vy', 'wz']);
  return {
    kind: oneOf(r.kind, ['independent_body']),
    average: { vx: number(a.vx), vy: number(a.vy), wz: number(a.wz) },
    source: text(r.source),
    age_seconds: number(r.age_seconds, 0),
    stale: boolean(r.stale)
  };
}
/** Explicit boundary whitespace shared with the task model and wire contract. */
export function normalizeTaskName(value: string): string {
  return value.replace(
    /^[\u0009-\u000D\u001C-\u0020\u0085\u00A0\u1680\u2000-\u200A\u2028\u2029\u202F\u205F\u3000\uFEFF]+|[\u0009-\u000D\u001C-\u0020\u0085\u00A0\u1680\u2000-\u200A\u2028\u2029\u202F\u205F\u3000\uFEFF]+$/gu,
    '',
  );
}

/** Count Unicode code points after the same normalization used by task submits. */
export function isTaskName(value: unknown): value is string {
  if (typeof value !== 'string') return false;
  const length = Array.from(normalizeTaskName(value)).length;
  return length >= 1 && length <= 128;
}
function nonemptyId(value: unknown): string {
  const id = text(value);
  if (!id.trim()) throw new VehicleDecodeError();
  return id;
}
function taskName(value: unknown): string {
  if (!isTaskName(value)) throw new VehicleDecodeError();
  return value;
}
function task(value: unknown): TaskExecution {
  const raw = record(value);
  //Compatible: metadata is optional on prior agents and direct navigation executions.
  const keys = ['task_id', 'version', 'phase', 'completed', 'total', 'stopped_for', 'allowed_actions'];
  const r = record(raw, [...keys, ...['name', 'definition_task_id'].filter(key => key in raw)]);
  const total = count(r.total);
  const completed = count(r.completed, total);
  return {
    ...('name' in r ? { name: taskName(r.name) } : {}),
    ...('definition_task_id' in r ? { definition_task_id: nonemptyId(r.definition_task_id) } : {}),
    task_id: text(r.task_id),
    version: count(r.version),
    phase: oneOf(r.phase, ['starting', 'running', 'revoking', 'paused', 'succeeded', 'canceled', 'failed']),
    completed,
    total,
    stopped_for: nullable(r.stopped_for, text),
    allowed_actions: array(r.allowed_actions, v => oneOf(v, TASK_ACTIONS), 4)
  };
}
export function decodeVehicleFrame(value: unknown): VehicleFrame {
  const keys = ['manual_authority', 'schema', 'sequence', 'mode', 'reason', 'estop_revision', 'fault_revision', 'confirmed_estop_status', 'body_reference', 'wheel_linear_mps', 'task', 'allowed_actions', 'capabilities'];
  const raw = record(value);
  //Compatible: observation remains optional during agent rollout.
  const r = record(raw, 'observation' in raw ? [...keys, 'observation'] : keys);
  if (r.schema !== 1) throw new VehicleDecodeError();
  const authority = nullable(r.manual_authority, value => {
    const a = record(value, ['authority_id', 'state']);
    return { authority_id: text(a.authority_id), state: oneOf(a.state, ['prepared', 'active', 'closed'] as const) };
  });
  const result: VehicleFrame = {
    manual_authority: authority,
    schema: 1,
    sequence: count(r.sequence),
    mode: oneOf(r.mode, MODES),
    reason: text(r.reason, 512),
    estop_revision: count(r.estop_revision),
    fault_revision: count(r.fault_revision),
    confirmed_estop_status: oneOf(r.confirmed_estop_status, ['unknown', 'clear', 'software_latched']),
    body_reference: nullable(r.body_reference, body),
    wheel_linear_mps: nullable(r.wheel_linear_mps, number),
    task: nullable(r.task, task),
    allowed_actions: array(r.allowed_actions, v => oneOf(v, ACTIONS), 3),
    capabilities: array(r.capabilities, v => oneOf(v, CAPS), CAPS.length)
  };
  if ('vehicle_telemetry' in r) {
    result.vehicle_telemetry = nullable(r.vehicle_telemetry, decodeVehicleTelemetry);
  }
  if ('observation' in r) {
    const o = record(r.observation, ['status', 'last_sampled_steady', 'age_seconds']);
    result.observation = {
      status: oneOf(o.status, ['current', 'missing', 'revoked', 'ipc_unavailable']),
      last_sampled_steady: nullable(o.last_sampled_steady, number),
      age_seconds: nullable(o.age_seconds, v => number(v, 0))
    };
  }
  if (result.mode === 'unknown') {
    const claimsCurrentState = result.confirmed_estop_status !== 'unknown'
      || result.allowed_actions.length > 0 || result.manual_authority !== null
      || result.body_reference !== null || result.wheel_linear_mps !== null;
    if (!result.observation || result.observation.status === 'current' || claimsCurrentState) {
      throw new VehicleDecodeError();
    }
    return result;
  }
  if (result.confirmed_estop_status === 'unknown' || (result.observation && result.observation.status !== 'current')) throw new VehicleDecodeError();
  if ((result.mode === 'estop') !== (result.confirmed_estop_status !== 'clear')) throw new VehicleDecodeError();
  return result;
}
export function decodeVehicleTelemetry(value: unknown): VehicleTelemetry {
  const r = record(value, ['schema', 'source_id', 'sequence', 'body_frame', 'linear_unit', 'angular_unit', 'attitude_unit', 'interval_start_ns', 'interval_end_ns', 'valid', 'reason', 'vx_mps', 'vy_mps', 'wz_rad_s', 'imu_stamp_ns', 'imu_frame', 'pitch_rad', 'roll_rad']);
  if (r.schema !== 1) throw new VehicleDecodeError();
  const result: VehicleTelemetry = {
    schema: 1, source_id: text(r.source_id), sequence: count(r.sequence), body_frame: text(r.body_frame),
    linear_unit: oneOf(r.linear_unit, ['m/s']), angular_unit: oneOf(r.angular_unit, ['rad/s']), attitude_unit: oneOf(r.attitude_unit, ['rad']),
    interval_start_ns: nullable(r.interval_start_ns, text), interval_end_ns: text(r.interval_end_ns),
    valid: boolean(r.valid), reason: text(r.reason, 512),
    vx_mps: nullable(r.vx_mps, number), vy_mps: nullable(r.vy_mps, number), wz_rad_s: nullable(r.wz_rad_s, number),
    imu_stamp_ns: nullable(r.imu_stamp_ns, text), imu_frame: nullable(r.imu_frame, text),
    pitch_rad: nullable(r.pitch_rad, number), roll_rad: nullable(r.roll_rad, number)
  };
  //Compatible: earlier telemetry carries only the quaternion-derived pitch and roll.
  if ('imu_yaw' in r) {
    result.imu_yaw = nullable(r.imu_yaw, value => {
      const yaw = record(value, ['stamp_ns', 'rad']);
      const stamp_ns = text(yaw.stamp_ns);
      if (!/^[1-9][0-9]{0,18}$/.test(stamp_ns)) throw new VehicleDecodeError();
      return { stamp_ns, rad: number(yaw.rad) };
    });
  }
  return result;
}
export function decodeDriving(value: unknown): DrivingSettings {
  const r = record(value, DRIVING);
  const d: DrivingSettings = {
    low_linear_mps: number(r.low_linear_mps, 0), high_linear_mps: number(r.high_linear_mps, 0),
    low_angular_rps: number(r.low_angular_rps, 0), high_angular_rps: number(r.high_angular_rps, 0),
    reverse_linear_mps: number(r.reverse_linear_mps, 0), degraded_linear_mps: number(r.degraded_linear_mps, 0),
  };
  if (d.low_linear_mps > d.high_linear_mps) throw new VehicleDecodeError();
  return d;
}
function logging(value: unknown): LoggingSettings {
  const r = record(value, ['level', 'retention_seconds', 'debug_enabled', 'debug_restore_seconds']);
  return {
    level: oneOf(r.level, LEVELS),
    retention_seconds: count(number(r.retention_seconds, 3600, 2592000)),
    debug_enabled: boolean(r.debug_enabled),
    debug_restore_seconds: count(number(r.debug_restore_seconds, 60, 3600))
  };
}
export function decodeSettingsSnapshot(value: unknown): SettingsSnapshot {
  const r = record(value, ['driving', 'logging', 'driving_version', 'logging_version', 'debug_original_level', 'debug_deadline_utc']);
  const s = {
    driving: decodeDriving(r.driving),
    logging: logging(r.logging),
    driving_version: count(r.driving_version),
    logging_version: count(r.logging_version),
    debug_original_level: nullable(r.debug_original_level, v => oneOf(v, LEVELS)),
    debug_deadline_utc: nullable(r.debug_deadline_utc, number)
  };
  if (s.logging.debug_enabled !== (s.debug_original_level !== null && s.debug_deadline_utc !== null) || (!s.logging.debug_enabled && (s.debug_original_level !== null || s.debug_deadline_utc !== null))) throw new VehicleDecodeError();
  return s;
}
function capabilities(value: unknown): SettingsCapabilities {
  const r = record(value, ['driving_defaults', 'driving_minimum', 'driving_maximum', 'logging_defaults', 'retention_min_seconds', 'retention_max_seconds', 'debug_restore_min_seconds', 'debug_restore_max_seconds']);
  return {
    driving_defaults: decodeDriving(r.driving_defaults),
    driving_minimum: decodeDriving(r.driving_minimum),
    driving_maximum: decodeDriving(r.driving_maximum),
    logging_defaults: logging(r.logging_defaults),
    retention_min_seconds: count(r.retention_min_seconds),
    retention_max_seconds: count(r.retention_max_seconds),
    debug_restore_min_seconds: count(r.debug_restore_min_seconds),
    debug_restore_max_seconds: count(r.debug_restore_max_seconds)
  };
}
export function settingsData(value: unknown): SettingsData {
  const r = record(value, ['snapshot', 'capabilities', 'can_apply_driving']);
  return { snapshot: decodeSettingsSnapshot(r.snapshot), capabilities: capabilities(r.capabilities), can_apply_driving: boolean(r.can_apply_driving) };
}
export function settingsReceipt(value: unknown): SettingsReceipt {
  const r = record(value, ['request_id', 'group', 'reason', 'snapshot', 'capabilities']);
  return {
    request_id: text(r.request_id),
    group: oneOf(r.group, ['driving', 'logging']),
    reason: oneOf(r.reason, ['applied', 'version_conflict', 'stop_required', 'invalid_values', 'request_conflict']),
    snapshot: decodeSettingsSnapshot(r.snapshot),
    capabilities: capabilities(r.capabilities)
  };
}
export function decodeLogGap(value: unknown): LogGap {
  const r = record(value, ['reason', 'count', 'after', 'through', 'durable']);
  return {
    reason: text(r.reason),
    count: nullable(r.count, count),
    after: nullable(r.after, count),
    through: nullable(r.through, count),
    durable: boolean(r.durable)
  };
}
function logEntry(value: unknown): LogEntry {
  const r = record(value, ['sequence', 'kind', 'level', 'module', 'summary', 'detail', 'fields_json', 'source_utc', 'received_utc', 'request_id', 'task_id', 'loss_reason', 'loss_count']);
  const fields = text(r.fields_json, 4096);
  JSON.parse(fields);
  return {
    sequence: count(r.sequence),
    kind: oneOf(r.kind, ['event', 'gap']),
    level: oneOf(r.level, LEVELS),
    module: text(r.module),
    summary: text(r.summary, 512),
    detail: text(r.detail, 4096),
    fields_json: fields,
    source_utc: number(r.source_utc),
    received_utc: number(r.received_utc),
    request_id: nullable(r.request_id, text),
    task_id: nullable(r.task_id, text),
    loss_reason: nullable(r.loss_reason, text),
    loss_count: nullable(r.loss_count, count)
  };
}
export function decodeLogPage(value: unknown): LogPage {
  if (new TextEncoder().encode(JSON.stringify(value)).length > 256 * 1024) throw new VehicleDecodeError();
  const r = record(value, ['entries', 'gaps', 'next_cursor', 'high_water', 'has_more', 'scanned']);
  const p = {
    entries: array(r.entries, logEntry, 200),
    gaps: array(r.gaps, decodeLogGap, 16),
    next_cursor: count(r.next_cursor),
    high_water: count(r.high_water),
    has_more: boolean(r.has_more),
    scanned: count(r.scanned, 200)
  };
  if (p.next_cursor > p.high_water || p.entries.some((e, i) => e.sequence > p.next_cursor || (i > 0 && e.sequence <= p.entries[i - 1]!.sequence))) throw new VehicleDecodeError();
  return p;
}
export type VehicleRequestType = 'control.acquire' | 'control.release' | 'drive.stop' | 'safety.estop.reset' | 'safety.fault.recover' | 'task.execution.command' | 'settings.get' | 'settings.apply' | 'settings.result' | 'learning.start' | 'learning.status' | 'imu.calibration.start' | 'imu.calibration.status';
export const VEHICLE_REQUEST_TYPES: readonly string[] = ['safety.estop.reset', 'safety.fault.recover', 'task.execution.command', 'settings.get', 'settings.apply', 'settings.result', 'learning.start', 'learning.status', 'imu.calibration.start', 'imu.calibration.status'];
type VehicleSendArgs = { [K in VehicleRequestType]: [type: K, payload: RequestPayloads[K], requestId: string | undefined] }[VehicleRequestType] | [type: 'drive.intent', payload: InputFor<'drive.intent'>['payload'], requestId: string | undefined];

export function decodeAuthority(value: unknown): NonNullable<RequestResults['control.acquire']['data']> {
  const r = record(value, ['authority_id', 'state']);
  return { authority_id: text(r.authority_id), state: oneOf(r.state, ['prepared', 'active', 'closed']) };
}

export function decodeTaskCommandReceipt(value: unknown): RequestResults['task.execution.command']['data'] {
  const r = record(value, ['request_id', 'task_id', 'accepted', 'reason', 'version']);
  return { request_id: text(r.request_id), task_id: text(r.task_id), accepted: boolean(r.accepted), reason: text(r.reason, 512), version: count(r.version) };
}
/** Validate locally before marking a request as possibly submitted. */
export function validateSettingsRequest(value: unknown): void {
  const request = record(value, ['request_id', 'expected_version', 'group', 'values', 'restore_defaults']);
  if (!text(request.request_id)) throw new VehicleDecodeError();
  count(request.expected_version);
  boolean(request.restore_defaults);
  oneOf(request.group, ['driving', 'logging']);
  // Keep outbound settings values exact even though inbound decoders accept extensions.
  const keys = request.group === 'driving' ? DRIVING : ['level', 'retention_seconds', 'debug_enabled', 'debug_restore_seconds'];
  const values = record(request.values, keys);
  if (Object.keys(values).length !== keys.length) throw new VehicleDecodeError();
  if (request.group === 'driving') decodeDriving(request.values);
  else logging(request.values);
}
export class VehicleTransport implements VehiclePort {
  private robotId: string | null = null;
  getRobotId = (): string | null => this.robotId;
  setRobotId(robotId: string | null): void {
    this.robotId = robotId;
    this.view = { ...EMPTY_VIEW };
    this.publish();
  }
  private view: VehicleView = EMPTY_VIEW;
  private readonly listeners = new Set<() => void>();
  private readonly manualListeners = new Set<() => void>();
  fenceManual(): void {
    this.manualListeners.forEach(listener => listener());
  }
  onManualFenced(listener: () => void): () => void {
    this.manualListeners.add(listener);
    return () => this.manualListeners.delete(listener);
  }
  constructor(private readonly send: (...args: VehicleSendArgs) => Promise<unknown>, readonly logs: VehicleLogPort | null = null) {
  }
  getSnapshot = (): VehicleView => this.view;
  subscribe = (listener: () => void): (() => void) => {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  };
  update(value: unknown, connected: boolean): void {
    const frame = decodeVehicleFrame(value), old = this.view.frame;
    if (old && (frame.sequence <= old.sequence || frame.estop_revision < old.estop_revision || frame.fault_revision < old.fault_revision)) {
      this.view = { ...this.view, connected, available: this.view.available && connected };
      this.publish();
      return;
    }
    this.view = {
      ...this.view,
      frame,
      connected,
      available: connected,
      received_at_ms: performance.now()
    };
    this.publish();
  }
  reset(): void {
    this.view = EMPTY_VIEW;
    this.publish();
  }
  setConnection(connected: boolean, rtt = this.view.rtt_ms): void {
    this.view = {
      ...this.view,
      connected,
      manual_connected: connected && this.view.manual_connected,
      available: connected && this.view.available,
      rtt_ms: rtt
    };
    if (!connected) this.fenceManual();
    this.publish();
  }
  setUnsupportedConnection(connected: boolean): void {
    this.view = { ...this.view, connected, available: false };
    this.publish();
  }
  setRtt(rtt: number): void {
    this.view = { ...this.view, rtt_ms: rtt };
    this.publish();
  }
  setManualConnection(connected: boolean): void {
    this.view = { ...this.view, manual_connected: connected };
    if (!connected) this.fenceManual();
    this.publish();
  }
  markReportStale(): void {
    this.view = { ...this.view, connected: false, available: false };
    this.publish();
  }
  private publish(): void {
    this.listeners.forEach(l => l());
  }
  private require(cap: Capability): VehicleFrame {
    const frame = this.view.frame;
    if (!this.view.connected || !this.view.available || !frame?.capabilities.includes(cap)) throw new Error('车端能力未接通或车辆离线');
    return frame;
  }
  async acquire(): Promise<Authority> {
    const r = record(await this.send('control.acquire', {}, undefined));
    if (r.state !== 'prepared') throw new VehicleDecodeError();
    const id = text(r.authority_id);
    if (!id) throw new VehicleDecodeError();
    return { authority_id: id, state: 'prepared' };
  }
  async release(id: string): Promise<void> {
    await this.send('control.release', { authority_id: id }, undefined);
  }
  async stop(authorityId: string, gesture: number): Promise<void> {
    if (!text(authorityId) || count(gesture) < 1) throw new VehicleDecodeError();
    await this.send('drive.stop', { authority_id: authorityId, gesture }, undefined);
  }
  async intent(value: Intent): Promise<void> {
    number(value.linear, -1, 1);
    number(value.turn, -1, 1);
    count(value.gesture);
    count(value.sequence);
    oneOf(value.gear, ['low', 'high']);
    if (!text(value.authority_id)) throw new VehicleDecodeError();
    await this.send('drive.intent', value, undefined);
  }
  async recover(kind: 'estop_reset' | 'fault_recover'): Promise<void> {
    const f = this.require('runtime.v1');
    if (!f.allowed_actions.includes(kind)) throw new Error('车端未允许恢复');
    await this.send(kind === 'estop_reset' ? 'safety.estop.reset' : 'safety.fault.recover', { revision: kind === 'estop_reset' ? f.estop_revision : f.fault_revision }, undefined);
  }
  async taskCommand(action: TaskAction): Promise<void> {
    const frame = this.require('task.execution.v1');
    const task = frame.task;
    if (!task?.allowed_actions.includes(action)) throw new Error('车端未允许该任务动作');
    const requestId = newId();
    const response = record(await this.send('task.execution.command', {
      request_id: requestId,
      expected_version: task.version,
      task_id: task.task_id,
      action
    }, undefined), ['request_id', 'task_id', 'accepted', 'reason', 'version']);
    if (text(response.request_id) !== requestId || text(response.task_id) !== task.task_id) throw new VehicleDecodeError();
    count(response.version);
    const accepted = boolean(response.accepted), reason = text(response.reason, 512);
    if (!accepted) throw new Error(`车端未受理：${reason}`);
  }
  async learningStart(requestId: string, activeRevision: number): Promise<LearningStart> {
    const frame = this.require('learning.v1');
    if (!text(requestId)) throw new VehicleDecodeError();
    count(activeRevision);
    const response = decodeLearningStart(await this.send('learning.start', {
      expected_active_revision: activeRevision,
      expected_authority_id: frame.manual_authority?.state === 'prepared' ? frame.manual_authority.authority_id : null
    }, requestId));
    if (response.start_request_id !== requestId) throw new VehicleDecodeError();
    return response;
  }
  async learningStatus(query: { attempt_id?: string; start_request_id?: string } = {}): Promise<LearningStatus> {
    this.require('learning.v1');
    if (query.attempt_id !== undefined) learningId(query.attempt_id);
    if (query.start_request_id !== undefined && !text(query.start_request_id)) throw new VehicleDecodeError();
    if (query.attempt_id !== undefined && query.start_request_id !== undefined) throw new VehicleDecodeError();
    return decodeLearningStatus(await this.send('learning.status', query, undefined));
  }
  async settingsRead(): Promise<SettingsData> {
    this.require('settings.v1');
    return settingsData(await this.send('settings.get', {}, undefined));
  }
  async imuCalibrationStart(jobId: string): Promise<ImuCalibrationStatus> {
    this.require('imu.calibration.v1');
    imuJobId(jobId);
    const result = decodeImuCalibrationStatus(await this.send('imu.calibration.start', { job_id: jobId }, undefined));
    if (result.job_id !== jobId && result.reason !== 'busy') throw new VehicleDecodeError();
    return result;
  }
  async imuCalibrationStatus(jobId?: string): Promise<ImuCalibrationStatus> {
    this.require('imu.calibration.v1');
    if (jobId !== undefined) imuJobId(jobId);
    const result = decodeImuCalibrationStatus(await this.send('imu.calibration.status', jobId === undefined ? {} : { job_id: jobId }, undefined));
    if (jobId !== undefined && result.job_id !== jobId) throw new VehicleDecodeError();
    return result;
  }
  async settingsApply(request: SettingsRequest): Promise<SettingsReceipt> {
    this.require('settings.v1');
    validateSettingsRequest(request);
    const r = settingsReceipt(await this.send('settings.apply', request, undefined));
    if (r.request_id !== request.request_id || r.group !== request.group) throw new VehicleDecodeError();
    return r;
  }
  async settingsResult(id: string): Promise<SettingsReceipt | null> {
    this.require('settings.v1');
    const data = await this.send('settings.result', { request_id: id }, undefined);
    if (data === null) return null;
    const r = settingsReceipt(data);
    if (r.request_id !== id) throw new VehicleDecodeError();
    return r;
  }
}
export function decodeLogDownload(value: unknown): LogDownload {
  const r = record(value, ['data', 'next_cursor', 'has_more', 'gaps']);
  return {
    data: text(r.data, 2 * 1024 * 1024),
    next_cursor: count(r.next_cursor),
    has_more: boolean(r.has_more),
    gaps: array(r.gaps, decodeLogGap, 16)
  };
}
