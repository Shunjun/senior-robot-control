import { newId } from "../ids";
import { BrowserVehicleLogs } from "./logs";
import { IntentBackpressureError, VehicleTransport, VEHICLE_REQUEST_TYPES, decodeLearningStart, decodeLearningStatus, decodeImuCalibrationStatus, settingsData, settingsReceipt, decodeAuthority, decodeTaskCommandReceipt, type VehiclePort, type VehicleLogPort } from "./vehicleState";
import type { RequestArgs, RequestKind, RequestResults, RequestFailures, HttpContracts, InputFor } from "./generated/messages";
import { decodeRasterFrame, decodeMapManifest, decodeMapTile, decodeTaskDetails, decodeWaypointPage, type TaskDetails } from "./workspace";
import { decodeMappingCatalog } from "./mapping";
import {
  RECOVERY_REQUEST_TYPES, decodeModuleRecoverySnapshot, decodeModuleRestartReceipt, decodeModuleRestartResult, recoveryId,
  type ModuleRecoverySnapshot, type ModuleRestartBody, type ModuleRestartReceipt, type ModuleRestartResult,
  MAX_MESSAGE_BYTES,
  PROTOCOL_VERSION,
  isRequestType,
  isWorkspaceRequestType,
  parseInbound,
  parseControlConnection,
  parseVideoInbound,
  parseTaskNavigationState,
  type EnvelopeBase,
  type ErrorCode,
  type LinkStatus,
  type ResponsePayload,
  type RobotSnapshot,
  type RobotSummary,
  type SnapshotEnvelope,
  type VideoSignalEnvelope,
  type VideoSignalArgs,
} from "./protocol";

// ---------------------------------------------------------------- errors

/** HTTP 401: the session is missing or expired. The console returns to login. */
export class UnauthorizedError extends Error {
  override name = "UnauthorizedError";
}

/** `POST /api/session` answered 401: the password is wrong. */
export class InvalidCredentialsError extends Error {
  override name = "InvalidCredentialsError";
}

/** HTTP 429 with `Retry-After`. */
export class RateLimitedError extends Error {
  override name = "RateLimitedError";
  constructor(
    message: string,
    readonly retryAfterSeconds: number | null,
  ) {
    super(message);
  }
}

export class ApiError extends Error {
  override name = "ApiError";
  constructor(
    message: string,
    readonly status: number,
  ) {
    super(message);
  }
}

/** A command that did not succeed. A resolved `request` always means the robot said ok. */
export class CommandError extends Error {
  override name = "CommandError";
  constructor(
    readonly code: ErrorCode,
    message: string,
  ) {
    super(message);
  }
}

const COMMAND_ERROR_TEXT: Record<ErrorCode, string> = {
  validation: "指令不合法或不属于这台设备",
  conflict: "指令与当前状态冲突，或设备通道已满",
  offline: "车辆离线或控制通道未连接",
  unavailable: "车端能力暂不可用",
  localization_unavailable: "定位不可用",
  safety_rejected: "安全保护拒绝了该指令",
  timeout: "指令已过期或车端未在时限内应答",
  operation_unknown: "操作结果未知，需人工核查",
};

export function describeCommandError(code: ErrorCode): string {
  return COMMAND_ERROR_TEXT[code];
}

// ---------------------------------------------------------------- HTTP

export type PairingCode = HttpContracts["http.pairing_codes.create"]["output"];

export interface ControlApi {
  login(password: string): Promise<void>;
  logout(): Promise<void>;
  listRobots(): Promise<RobotSummary[]>;
  revokeRobot(robotId: string): Promise<void>;
  createPairingCode(signal?: AbortSignal): Promise<PairingCode>;
}

const CSRF_HEADER = "X-CSRF-Token";
const CSRF_STORAGE_KEY = "senior-control.csrf";

async function detail(response: Response): Promise<string> {
  try {
    const body: unknown = await response.json();
    if (typeof body === "object" && body !== null && "detail" in body) {
      const value = (body as {
        detail: unknown;
      }).detail;
      if (typeof value === "string") return value;
    }
  } catch {
    // The body is not JSON; the status line is all there is.
  }
  return response.statusText || `HTTP ${response.status}`;
}

function parseRobots(body: unknown): RobotSummary[] {
  const list = typeof body === "object" && body !== null && "robots" in body ? body.robots : null;
  if (!Array.isArray(list)) throw new ApiError("unexpected robot list", 200);
  return list.map((row: unknown) => {
    const item = row;
    if (
      item === null ||
      typeof item !== "object" ||
      !("id" in item) || typeof item.id !== "string" ||
      !("name" in item) || typeof item.name !== "string" ||
      !("online" in item) || typeof item.online !== "boolean"
    ) {
      throw new ApiError("unexpected robot list", 200);
    }
    const robot = { id: item.id, name: item.name, online: item.online };
    //Compatible: Older relays omit reconnecting.
    return "reconnecting" in item && typeof item.reconnecting === "boolean" ? { ...robot, reconnecting: item.reconnecting } : robot;
  });
}

type SessionStorageLike = Pick<Storage, "getItem" | "setItem" | "removeItem">;

function defaultStorage(): SessionStorageLike | null {
  return typeof sessionStorage === "undefined" ? null : sessionStorage;
}

/**
 * The cloud's single-admin session API. The session cookie is HttpOnly and never visible here;
 * the CSRF token comes back in the login body and rides on every write.
 */
export class HttpControlApi implements ControlApi {
  private csrf: string | null;

  constructor(
    private readonly fetchImpl: typeof fetch = (input, init) => fetch(input, init),
    private readonly storage: SessionStorageLike | null = defaultStorage(),
  ) {
    this.csrf = storage?.getItem(CSRF_STORAGE_KEY) ?? null;
  }

  async login(password: string): Promise<void> {
    const credentials: HttpContracts['http.session.create']['input'] = { password };
    const response = await this.fetchImpl("/api/session", {
      method: "POST",
      credentials: "same-origin",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(credentials),
    });
    if (response.status === 401) throw new InvalidCredentialsError("invalid credentials");
    if (response.status === 429) {
      const wait = Number(response.headers.get("Retry-After"));
      throw new RateLimitedError("too many attempts", Number.isFinite(wait) && wait > 0 ? wait : null);
    }
    if (!response.ok) throw new ApiError(await detail(response), response.status);
    const body: unknown = await response.json();
    if (typeof body !== 'object' || body === null || !('csrf_token' in body) || typeof body.csrf_token !== "string" || body.csrf_token === "") {
      throw new ApiError("login response has no csrf token", response.status);
    }
    this.setCsrf(body.csrf_token);
  }

  async logout(): Promise<void> {
    const headers: Record<string, string> = {};
    if (this.csrf !== null) headers[CSRF_HEADER] = this.csrf;
    const response = await this.fetchImpl("/api/session", {
      method: "DELETE",
      credentials: "same-origin",
      headers,
    });
    if (response.status === 401) {
      this.setCsrf(null);
      throw new UnauthorizedError("login required");
    }
    if (!response.ok) throw new ApiError(await detail(response), response.status);
    this.setCsrf(null);
  }

  async listRobots(): Promise<RobotSummary[]> {
    const csrf = this.csrf;
    const response = await this.fetchImpl("/api/robots", { credentials: "same-origin" });
    if (response.status === 401) {
      if (this.csrf === csrf) this.setCsrf(null);
      throw new UnauthorizedError("login required");
    }
    if (!response.ok) throw new ApiError(await detail(response), response.status);
    return parseRobots(await response.json());
  }

  async revokeRobot(robotId: string): Promise<void> {
    const csrf = this.csrf;
    const response = await this.fetchImpl(`/api/robots/${encodeURIComponent(robotId)}`, {
      method: "DELETE",
      credentials: "same-origin",
      headers: csrf === null ? {} : { [CSRF_HEADER]: csrf },
    });
    if (response.status === 401) {
      if (this.csrf === csrf) this.setCsrf(null);
      throw new UnauthorizedError("login required");
    }
    if (!response.ok) throw new ApiError(await detail(response), response.status);
  }

  async createPairingCode(signal?: AbortSignal): Promise<PairingCode> {
    const csrf = this.csrf;
    const response = await this.fetchImpl("/api/pairing-codes", {
      method: "POST",
      credentials: "same-origin",
      headers: csrf === null ? {} : { [CSRF_HEADER]: csrf },
      signal: signal ?? null,
    });
    if (response.status === 401) {
      if (!signal?.aborted && this.csrf === csrf) this.setCsrf(null);
      throw new UnauthorizedError("login required");
    }
    if (response.status === 429) {
      const wait = Number(response.headers.get("Retry-After"));
      throw new RateLimitedError("too many pairing codes", Number.isFinite(wait) && wait > 0 ? wait : null);
    }
    if (!response.ok) throw new ApiError("pairing request failed", response.status);

    let body: unknown;
    try {
      body = await response.json();
    } catch {
      throw new ApiError("unexpected pairing response", response.status);
    }
    const item = body;
    if (
      item === null || typeof item !== "object" ||
      !("code" in item) || typeof item.code !== "string" || item.code.trim() === "" ||
      !("expires_in" in item) || typeof item.expires_in !== "number" || !Number.isSafeInteger(item.expires_in) ||
      item.expires_in <= 0
    ) {
      throw new ApiError("unexpected pairing response", response.status);
    }
    return { code: item.code, expires_in: item.expires_in };
  }

  private setCsrf(value: string | null): void {
    this.csrf = value;
    if (value === null) this.storage?.removeItem(CSRF_STORAGE_KEY);
    else this.storage?.setItem(CSRF_STORAGE_KEY, value);
  }
}

// ---------------------------------------------------------------- control socket

export interface RecoveryView {
  scope: string;
  connected: boolean;
  snapshot: ModuleRecoverySnapshot | null;
  unavailableReason: string | null;
}
export interface ModuleRecoveryPort {
  status(): Promise<ModuleRecoverySnapshot>;
  restart(body: ModuleRestartBody): Promise<ModuleRestartReceipt>;
  result(restartId: string): Promise<ModuleRestartResult>;
  getSnapshot(): RecoveryView;
  subscribe(listener: () => void): () => void;
}
export function newRecoveryId(): string { return newId().replace(/-/g, "").slice(0, 32); }

export interface RobotLink {
  readonly vehicle?: VehiclePort;
  readonly recovery?: ModuleRecoveryPort;
  connect(robotId: string): Promise<void>;
  disconnect(): void;
  request<A extends RequestArgs>(...args: A): Promise<RequestReplies[A[0]]>;
  beginVideoSession?(): void;
  sendVideoSignal?(...args: VideoSignalArgs): void;
  subscribeVideo?(listener: (frame: VideoSignalEnvelope) => void): () => void;
  subscribe(listener: (snapshot: RobotSnapshot) => void): () => void;
  subscribeStatus(listener: (status: LinkStatus) => void): () => void;
}
//Compatible: the existing task decoder accepts legacy replies without a name.
type NormalizedSuccess = Omit<RequestResults, "task.get"> & {
  "task.get": Omit<RequestResults["task.get"], "data"> & { data: TaskDetails };
};
export type RequestReplies = {
  [K in RequestKind]: NormalizedSuccess[K] | RequestFailures[K];
};
type DecodedReply = RequestReplies[RequestKind];

/** Reuse the consumer decoders at the unknown network boundary. */
function decodeReply(value: ResponsePayload): DecodedReply {
  const base = { operation_id: value.operation_id ?? null, status: value.status ?? null, ok: true, error: null } as const;
  const kind = value.request_type;
  switch (kind) {
    case "module.status": return { ...base, request_type: kind, data: decodeModuleRecoverySnapshot(value.data) };
    case "module.restart": return { ...base, request_type: kind, data: decodeModuleRestartReceipt(value.data) };
    case "module.restart.status": return { ...base, request_type: kind, data: decodeModuleRestartResult(value.data) };
    case "map.manifest": return { ...base, request_type: kind, data: decodeMapManifest(value.data) };
    case "map.tile": return { ...base, request_type: kind, data: decodeMapTile(value.data) };
    case "task.get": return { ...base, request_type: kind, data: decodeTaskDetails(value.data) };
    case "waypoint.list": return { ...base, request_type: kind, data: decodeWaypointPage(value.data) };
    case "map.catalog": return { ...base, request_type: kind, data: decodeMappingCatalog(value.data) };
    case "settings.get": return { ...base, request_type: kind, data: settingsData(value.data) };
    case "settings.apply": return { ...base, request_type: kind, data: settingsReceipt(value.data) };
    case "settings.result": return { ...base, request_type: kind, data: value.data == null ? null : settingsReceipt(value.data) };
    case "imu.calibration.start": case "imu.calibration.status": return { ...base, request_type: kind, data: decodeImuCalibrationStatus(value.data) };
    case "learning.start": return { ...base, request_type: kind, data: decodeLearningStart(value.data) };
    case "learning.status": return { ...base, request_type: kind, data: decodeLearningStatus(value.data) };
    case "task.execution.command": return { ...base, request_type: kind, data: decodeTaskCommandReceipt(value.data) };
    case "control.acquire": return { ...base, request_type: kind, ...(value.data == null ? {} : { data: decodeAuthority(value.data) }) };
    case "navigation.goal": case "navigation.return_home": case "operation.query": {
      const data = value.data == null ? undefined : parseTaskNavigationState(value.data);
      if (data === null) throw new CommandError("validation", "invalid navigation reply");
      return { ...base, request_type: kind, ...(data === undefined ? {} : { data }) };
    }
    default: return { ...base, request_type: kind };
  }
}
export interface SocketLike {
  binaryType?: BinaryType;
  readyState: number;
  bufferedAmount: number;
  send(data: string): void;
  close(code?: number): void;
  onopen: (() => void) | null;
  onmessage: ((event: {
    data: unknown;
  }) => void) | null;
  onclose: ((event: {
    code: number;
  }) => void) | null;
  onerror: (() => void) | null;
}
export interface RobotClientOptions {
  socketFactory?: (url: string) => SocketLike;
  staleAfterMs?: number;
  requestTimeoutMs?: number;
  /** Inject only the separately authenticated log connection once its route exists. */
  logs?: VehicleLogPort;
}
interface Pending {
  type: RequestKind;
  sessionId: string;
  epoch: number;
  seq: number;
  sentAt: number;
  resolve: (value: ResponsePayload) => void;
  reject: (error: CommandError) => void;
  timer: ReturnType<typeof setTimeout>;
}
const SOCKET_OPEN = 1;
const CLOSE_NORMAL = 1000;
const COMMAND_TTL_SECONDS = 5;
function controlUrl(robotId: string): string {
  return `${location.protocol === "https:" ? "wss:" : "ws:"}//${location.host}/ws/control?robot_id=${encodeURIComponent(robotId)}`;
}
function openBrowserSocket(url: string): SocketLike {
  return new WebSocket(url) as unknown as SocketLike;
}
export class RobotClient implements RobotLink {
  readonly vehicle: VehicleTransport;
  readonly recovery: ModuleRecoveryPort;
  private recoveryView: RecoveryView = { scope: "", connected: false, snapshot: null, unavailableReason: "管理通道未连接" };
  private readonly recoveryListeners = new Set<() => void>();
  private readonly recoveryFlights = new Map<string, { body: ModuleRestartBody; scope: string }>();
  private readonly browserLogs: BrowserVehicleLogs;
  private readonly socketFactory: (url: string) => SocketLike;
  private readonly staleAfterMs: number;
  private readonly requestTimeoutMs: number;
  private readonly snapshotListeners = new Set<(snapshot: RobotSnapshot) => void>();
  private readonly statusListeners = new Set<(status: LinkStatus) => void>();
  private readonly videoListeners = new Set<(frame: VideoSignalEnvelope) => void>();
  private readonly pending = new Map<string, Pending>();
  private readonly displayClient = {};
  private snapshotSequence = 0;
  private snapshotFromRelayCache = false;
  private videoSessionId: string | null = null;
  private videoOffer: { sessionId: string; requestId: string } | null = null;
  private generation = 0;
  private socket: SocketLike | null = null;
  private robotId: string | null = null;
  private sessionId = "";
  private epoch = 0;
  private epochFrontier = 0;
  private retiredEpoch = 0;
  private seq = 0;
  private latest: RobotSnapshot | null = null;
  private staleTimer: ReturnType<typeof setTimeout> | null = null;
  private abortConnect: (() => void) | null = null;
  constructor(options: RobotClientOptions = {}) {
    this.recovery = {
      getSnapshot: () => this.recoveryView,
      subscribe: listener => { this.recoveryListeners.add(listener); return () => this.recoveryListeners.delete(listener); },
      status: async () => {
        const scope = this.recoveryView.scope;
        const response = await this.request("module.status", {});
        const snapshot = decodeModuleRecoverySnapshot(response.data);
        if (scope !== this.recoveryView.scope) throw new CommandError("offline", "恢复状态代次已变化");
        this.publishRecovery(snapshot);
        return this.recoveryView.snapshot ?? snapshot;
      },
      restart: async body => {
        const current = this.recoveryView, row = current.snapshot?.modules.find(module => module.module_id === body.module_id);
        recoveryId(body.restart_id);
        if (!current.connected || !row?.can_restart || current.snapshot?.service_run_id !== body.expected_service_run_id ||
            row.owner_epoch !== body.expected_owner_epoch || row.state_revision !== body.expected_state_revision || this.recoveryFlights.has(body.restart_id)) {
          throw new CommandError("conflict", "模块状态或连接已变化，请刷新状态");
        }
        if ([...this.recoveryFlights.values()].some(flight => flight.body.module_id === body.module_id && flight.scope === current.scope)) throw new CommandError("conflict", "模块重启结果尚未确认");
        this.recoveryFlights.set(body.restart_id, { body: { ...body }, scope: current.scope });
        try {
          const response = await this.request("module.restart", body);
          try {
            const receipt = decodeModuleRestartReceipt(response.data);
            this.checkRecoveryReceipt(receipt, body.restart_id);
            return receipt;
          } catch {
            throw new CommandError("timeout", "重启回执未确认，只能查询原请求");
          }
        } catch (error) {
          // A timeout retains the original flight: only result(original id) can resolve it.
          if (error instanceof CommandError && error.code !== "timeout") this.recoveryFlights.delete(body.restart_id);
          throw error;
        }
      },
      result: async restartId => {
        recoveryId(restartId);
        const known = this.recoveryFlights.get(restartId);
        if (!known || known.scope !== this.recoveryView.scope || !this.recoveryView.connected) throw new CommandError("offline", "重启请求不属于当前连接");
        const response = await this.request("module.restart.status", { restart_id: restartId });
        const result = decodeModuleRestartResult(response.data);
        this.checkRecoveryReceipt(result.receipt, restartId);
        const flight = this.recoveryFlights.get(restartId)!;
        if (result.state.owner_epoch < flight.body.expected_owner_epoch) throw new CommandError("conflict", "旧模块结果");
        const current = this.recoveryView.snapshot?.modules.find(module => module.module_id === result.state.module_id);
        if (current && (current.owner_epoch > result.state.owner_epoch || current.state_revision > result.state.state_revision)) throw new CommandError("conflict", "旧模块状态");
        if (result.status !== "pending") this.recoveryFlights.delete(restartId);
        const snapshot = this.recoveryView.snapshot;
        if (snapshot) this.publishRecovery({ ...snapshot, modules: snapshot.modules.map(module => module.module_id === result.state.module_id ? result.state : module) });
        return result;
      },
    };
    this.socketFactory = options.socketFactory ?? openBrowserSocket;
    this.staleAfterMs = options.staleAfterMs ?? 5000;
    this.requestTimeoutMs = options.requestTimeoutMs ?? 5000;
    this.browserLogs = new BrowserVehicleLogs(() => this.robotId, this.socketFactory);
    this.vehicle = new VehicleTransport(async (...args) => {
      if (args[0] === "drive.intent") return this.sendIntent(args[1]);
      const response = await this.request(...args);
      return response.data ?? null;
    }, options.logs ?? this.browserLogs);
  }
  private checkRecoveryReceipt(receipt: ModuleRestartReceipt, restartId: string): void {
    const flight = this.recoveryFlights.get(restartId), current = this.recoveryView;
    if (!flight || !current.connected || flight.scope !== current.scope || receipt.restart_id !== restartId ||
        receipt.module_id !== flight.body.module_id || receipt.service_run_id !== flight.body.expected_service_run_id ||
        current.snapshot?.service_run_id !== receipt.service_run_id || receipt.state_revision <= flight.body.expected_state_revision) {
      throw new CommandError("conflict", "恢复回执不属于当前模块代次");
    }
  }
  private publishRecovery(snapshot: ModuleRecoverySnapshot | null, connected = this.epoch > 0 && this.robotId !== null && this.socket?.readyState === SOCKET_OPEN): void {
    const scope = `${this.robotId ?? ""}:${this.generation}:${this.epoch}:${snapshot?.service_run_id ?? ""}`;
    if (scope !== this.recoveryView.scope) this.recoveryFlights.clear();
    else if (snapshot && this.recoveryView.snapshot) {
      const previous = this.recoveryView.snapshot;
      snapshot = { ...snapshot, modules: snapshot.modules.map(row => {
        const old = previous.modules.find(module => module.module_id === row.module_id);
        return old && (old.owner_epoch > row.owner_epoch || old.state_revision > row.state_revision) ? old : row;
      }) };
    }
    this.recoveryView = { scope, connected, snapshot,
      unavailableReason: !connected ? "车辆离线或管理权限已撤销" : snapshot === null ? "车端不支持模块恢复" : null };
    this.recoveryListeners.forEach(listener => listener());
  }
  connect(robotId: string): Promise<void> {
    this.teardown();
    const generation = ++this.generation;
    this.robotId = robotId;
    this.vehicle.setRobotId(robotId);
    this.sessionId = `web-${newId()}`;
    this.epoch = 0;
    this.snapshotSequence = 0;
    this.epochFrontier = 0;
    this.retiredEpoch = 0;
    this.seq = 0;
    this.setStatus({ state: "connecting", robotId, closeCode: null });

    return new Promise<void>((resolve, reject) => {
      let settled = false;
      const fail = (message: string) => {
        if (!settled) {
          settled = true;
          reject(new CommandError("offline", message));
        }
      };
      this.abortConnect = () => fail("connection replaced");
      let socket: SocketLike;
      try {
        socket = this.socketFactory(controlUrl(robotId));
      } catch {
        this.setStatus({ state: "closed", robotId, closeCode: null });
        fail("control socket could not be opened");
        return;
      }
      socket.binaryType = "arraybuffer";
      this.socket = socket;
      socket.onopen = () => {
        if (generation !== this.generation) return;
        settled = true;
        this.abortConnect = null;
        this.setStatus({ state: "open", robotId, closeCode: null });
        resolve();
      };
      socket.onmessage = (event) => {
        if (generation === this.generation) this.receive(event.data);
      };
      socket.onerror = () => {
        // A close always follows; it carries the code.
      };
      socket.onclose = (event) => {
        if (generation !== this.generation) return;
        this.socket = null;
        this.onClosed(event.code);
        fail("control socket closed before opening");
      };
    });
  }

  disconnect(): void {
    this.teardown();
    this.robotId = null;
    this.vehicle.setRobotId(null);
    this.latest = null;
    this.setStatus({ state: "idle", robotId: null, closeCode: null });
  }


  request<A extends RequestArgs>(...args: A): Promise<RequestReplies[A[0]]>;
  request(...args: RequestArgs): Promise<unknown> {
    const [type, payload, requestId = newId()] = args;
    if (!isRequestType(type) && !VEHICLE_REQUEST_TYPES.includes(type)) return Promise.reject(new CommandError("validation", "unsupported request type"));
    const recovery = RECOVERY_REQUEST_TYPES.some(kind => kind === type);
    const urgent = type === "safety.estop" || type === "drive.stop";
    const socket = this.socket, robotId = this.robotId;
    if (socket === null || robotId === null || socket.readyState !== SOCKET_OPEN) return Promise.reject(new CommandError("offline", "control socket is not open"));
    const authenticated = this.epoch > 0;
    if (!urgent && !authenticated) return Promise.reject(new CommandError("offline", "control connection is not authenticated"));
    if (recovery && type !== "module.status" && (!this.recoveryView.connected || this.recoveryView.snapshot?.capability !== "module.recovery.v1")) return Promise.reject(new CommandError("offline", "恢复管理通道未连接"));
    const required = type.startsWith("imu.calibration.") ? "imu.calibration.v1" : type.startsWith("learning.") ? "learning.v1" : type.startsWith("settings.") ? "settings.v1" : type === "task.execution.command" ? "task.execution.v1" : type === "safety.estop.reset" || type === "safety.fault.recover" ? "runtime.v1" : null;
    const vehicle = this.vehicle.getSnapshot();
    if (required && (!vehicle.connected || !vehicle.available || !vehicle.frame?.capabilities.includes(required))) return Promise.reject(new CommandError("unavailable", "vehicle capability is not connected"));
    const envelope = {
      v: PROTOCOL_VERSION,
      robot_id: robotId,
      session_id: this.sessionId,
      connection_epoch: this.epoch,
      request_id: requestId,
      seq: ++this.seq,
      expires_at: Date.now() / 1000 + COMMAND_TTL_SECONDS,
      type,
      payload
    };
    const text = JSON.stringify(envelope);
    if (new TextEncoder().encode(text).length > MAX_MESSAGE_BYTES) return Promise.reject(new CommandError("validation", "request is too large"));
    return new Promise<DecodedReply>((resolve, reject) => {
      const timer = setTimeout(() => {
        this.pending.delete(requestId);
        reject(new CommandError("timeout", "request result unconfirmed"));
      }, this.requestTimeoutMs);
      this.pending.set(requestId, {
        type,
        sessionId: this.sessionId,
        epoch: this.epoch,
        seq: envelope.seq,
        sentAt: performance.now(),
        resolve: value => {
          try { resolve(decodeReply(value)); }
          catch { reject(new CommandError("validation", "invalid response data")); }
        },
        reject,
        timer
      });
      try {
        socket.send(text);
      } catch {
        clearTimeout(timer);
        this.pending.delete(requestId);
        reject(new CommandError("offline", "socket rejected frame"));
      } finally {
        if (type === "safety.estop") this.vehicle.fenceManual();
      }
    });
  }
  private sendIntent(payload: InputFor<'drive.intent'>['payload']): void {
    const socket = this.socket, robotId = this.robotId;
    if (!socket || !robotId || socket.readyState !== SOCKET_OPEN || this.epoch < 1) {
      throw new CommandError("offline", "control stream is not connected");
    }
    // A held gesture produces a fresh sample on the next 100ms tick.
    if (socket.bufferedAmount > 0) throw new IntentBackpressureError();
    const frame = JSON.stringify({
      v: PROTOCOL_VERSION, robot_id: robotId, session_id: this.sessionId,
      connection_epoch: this.epoch, request_id: newId(), seq: ++this.seq,
      expires_at: Date.now() / 1000 + COMMAND_TTL_SECONDS, type: "drive.intent", payload
    });
    if (new TextEncoder().encode(frame).length > MAX_MESSAGE_BYTES) throw new CommandError("validation", "intent is too large");
    socket.send(frame);
  }
  private videoOfferPayload(payload: InputFor<'video.offer'>['payload'], robotId: string): InputFor<'video.offer'>['payload'] {
    if (!("sdp" in payload) || typeof payload.sdp !== "string") throw new CommandError("validation", "video offer requires SDP");
    const recovery = this.recoveryView;
    const snapshot = recovery.snapshot;
    const run = snapshot && recovery.connected && recovery.scope === `${robotId}:${this.generation}:${this.epoch}:${snapshot.service_run_id}`
      ? snapshot.service_run_id : null;
    //Compatible: a current managed service verifies its own run ID; independent vehicles use the socket epoch.
    return run === null ? { sdp: payload.sdp } : { sdp: payload.sdp, service_run_id: run };
  }
  beginVideoSession(): void {
    this.videoSessionId = `video-${newId()}`;
  }

  sendVideoSignal(...args: VideoSignalArgs): void {
    const socket = this.socket;
    const robotId = this.robotId;
    if (socket === null || robotId === null || socket.readyState !== SOCKET_OPEN || this.epoch < 1) {
      throw new CommandError("offline", "control socket is not open for video signaling");
    }
    const [type, payload] = args;
    const offer = type === "video.offer"
      ? { sessionId: this.videoSessionId ??= `video-${newId()}`, requestId: newId() }
      : this.videoOffer;
    if (offer === null && (type === "video.candidate" || type === "video.close")) return;
    const signal = type === 'video.offer' ? { type, payload: this.videoOfferPayload(payload, robotId) }
      : type === 'video.answer' ? { type, payload }
      : type === 'video.candidate' ? { type, payload }
      : { type, payload };
    const base: EnvelopeBase = {
      v: PROTOCOL_VERSION,
      robot_id: robotId,
      session_id: offer?.sessionId ?? this.sessionId,
      connection_epoch: this.epoch,
      request_id: offer?.requestId ?? newId(),
      seq: ++this.seq,
      expires_at: Date.now() / 1000 + COMMAND_TTL_SECONDS,
    };
    const envelope: VideoSignalEnvelope = { ...base, ...signal };
    const text = JSON.stringify(envelope);
    if (text.length > MAX_MESSAGE_BYTES) {
      throw new CommandError("validation", "video signaling frame is too large");
    }
    if (type === "video.offer") this.videoOffer = offer;
    if (type === "video.close") this.videoOffer = null;
    try {
      socket.send(text);
    } catch {
      this.videoOffer = null;
      // A media signaling failure must not tear down the control socket or its drive slot.
      throw new CommandError("offline", "control socket rejected the video signaling frame");
    }
  }


  subscribe(listener: (snapshot: RobotSnapshot) => void): () => void {
    this.snapshotListeners.add(listener);
    return () => this.snapshotListeners.delete(listener);
  }
  subscribeVideo(listener: (frame: VideoSignalEnvelope) => void): () => void {
    this.videoListeners.add(listener);
    return () => this.videoListeners.delete(listener);
  }
  subscribeStatus(listener: (status: LinkStatus) => void): () => void {
    this.statusListeners.add(listener);
    return () => this.statusListeners.delete(listener);
  }
  private teardown(): void {
    this.videoOffer = null;
    this.videoSessionId = null;
    this.browserLogs.close();
    this.generation++;
    this.vehicle.fenceManual();
    this.vehicle.reset();
    this.publishRecovery(null, false);
    const socket = this.socket;
    this.socket = null;
    if (socket) {
      socket.onopen = socket.onmessage = socket.onclose = socket.onerror = null;
      socket.close(CLOSE_NORMAL);
    }
    this.clearStaleTimer();
    this.latest = null;
    this.abortConnect?.();
    this.abortConnect = null;
    this.failPending();
  }
  private failPending(replacedEpoch = false): void {
    for (const [id, entry] of this.pending) {
      // Urgent stops may have been sent through the relay before agent authentication.
      if (replacedEpoch && (entry.type === "safety.estop" || entry.type === "drive.stop")) continue;
      clearTimeout(entry.timer);
      this.pending.delete(id);
      entry.reject(new CommandError("offline", replacedEpoch ? "connection replaced" : "control socket closed"));
    }
  }
  private onClosed(code: number): void {
    this.videoOffer = null;
    this.publishRecovery(null, false);
    this.vehicle.fenceManual();
    this.vehicle.reset();
    this.failPending();
    this.markStale();
    this.setStatus({ state: "closed", robotId: this.robotId, closeCode: code });
  }
  private receive(raw: unknown): void {
    const connection = parseControlConnection(raw);
    if (connection) {
      if (connection.robot_id === this.robotId) this.onConnection(connection.connection_epoch);
      return;
    }
    const envelope = raw instanceof ArrayBuffer ? decodeRasterFrame(raw) : parseInbound(raw);
    if (envelope === null) {
      const video = parseVideoInbound(raw);
      if (video && this.matchesVideoOffer(video)) this.receiveVideo(video);
      return;
    }
    if (envelope.robot_id !== this.robotId) return;
    if (envelope.type === "snapshot") {
      this.onSnapshot(envelope);
      return;
    }
    if (envelope.payload.request_type === "video.offer" && !envelope.payload.ok &&
        envelope.payload.error === "unavailable" && this.matchesVideoOffer(envelope)) {
      // A denial from the relay ends the viewing attempt even if the socket stays open.
      this.receiveVideo({ ...envelope, type: "video.close", seq: 0, payload: {} });
      return;
    }
    const entry = this.pending.get(envelope.request_id);
    if (!entry || entry.type !== envelope.payload.request_type) return;
    const strict = RECOVERY_REQUEST_TYPES.some(type => type === entry.type) || isWorkspaceRequestType(entry.type) || VEHICLE_REQUEST_TYPES.includes(entry.type) || entry.type === "control.acquire" || entry.type === "control.release";
    if (strict && (entry.sessionId !== envelope.session_id || entry.epoch !== envelope.connection_epoch || entry.seq !== envelope.seq)) return;
    this.pending.delete(envelope.request_id);
    clearTimeout(entry.timer);
    this.vehicle.setRtt(Math.max(0, performance.now() - entry.sentAt));
    if (strict && entry.epoch !== this.epoch) {
      entry.reject(new CommandError("offline", "connection replaced"));
      return;
    }
    if (envelope.payload.ok) entry.resolve(envelope.payload);
    else entry.reject(new CommandError(envelope.payload.error ?? "validation", describeCommandError(envelope.payload.error ?? "validation")));
  }
  private matchesVideoOffer(frame: EnvelopeBase): boolean {
    const offer = this.videoOffer;
    return offer !== null && frame.robot_id === this.robotId && frame.connection_epoch === this.epoch &&
      frame.session_id === offer.sessionId && frame.request_id === offer.requestId;
  }

  private receiveVideo(frame: VideoSignalEnvelope): void {
    if (frame.type === "video.close") this.videoOffer = null;
    this.videoListeners.forEach(listener => listener(frame));
  }

  private onConnection(incomingEpoch: number): void {
    if (incomingEpoch > 0 && (incomingEpoch < this.epochFrontier || incomingEpoch <= this.retiredEpoch)) return;
    if (incomingEpoch === 0) this.retiredEpoch = Math.max(this.retiredEpoch, this.epochFrontier);
    else this.epochFrontier = Math.max(this.epochFrontier, incomingEpoch);
    const changed = incomingEpoch !== this.epoch;
    if (changed) {
      this.videoOffer = null;
      this.vehicle.fenceManual();
      this.failPending(true);
      this.vehicle.reset();
      this.snapshotSequence = 0;
    }
    this.epoch = incomingEpoch;
    // Management identity belongs to the authenticated control scope, independently of motion reports.
    if (changed) {
      this.publishRecovery(null);
      this.clearStaleTimer();
      const previous = this.latest;
      if (previous !== null) {
        this.latest = {
          ...previous,
          connected: false,
          stale: true,
          navigation_ready: false,
          scan_points: [],
          ...(previous.scan_layer === undefined ? {} : {
            scan_layer: { ...previous.scan_layer, valid: false, remaining_s: 0, preview_count: 0 },
          }),
          display_order: { client: this.displayClient, generation: this.generation, epoch: this.epoch, sequence: 0 },
        };
        const cached = this.latest;
        this.snapshotListeners.forEach(listener => listener(cached));
      }
    }
    this.vehicle.setManualConnection(incomingEpoch > 0);
  }
  private onSnapshot(envelope: SnapshotEnvelope): void {
    // Runtime report timing cannot grant or retire the transport's manual identity.
    if (envelope.connection_epoch !== this.epoch) return;
    if (envelope.seq < this.snapshotSequence) return;
    //Compatible: unordered legacy scalar reports cannot establish or replace Q.
    if (envelope.seq === 0 && (this.snapshotSequence > 0 || envelope.payload.scan_layer?.valid)) return;
    const previous = this.latest;
    const sameReport = envelope.seq > 0 && envelope.seq === this.snapshotSequence && previous !== null;
    if (sameReport) {
      const identity = (value: SnapshotEnvelope["payload"]) => JSON.stringify([
        value.map_ref, value.map_generation, value.scan_layer?.backend_boot,
        value.scan_layer?.source_id, value.scan_layer?.sequence,
        value.scan_layer?.sampled_at, value.scan_layer?.expires_at,
      ]);
      if (identity(envelope.payload) !== identity(previous)) return;
    }
    // The relay does not replace a stored positive sequence. Only its stale view
    // of that exact report can mask a previously confirmed true.
    const fromRelayCache = envelope.session_id === "cloud-cache" && envelope.request_id === "cloud-cache";
    const keepReadiness = sameReport && fromRelayCache && this.snapshotFromRelayCache &&
      envelope.payload.stale && envelope.payload.navigation_ready === false &&
      previous.navigation_ready === true &&
      envelope.payload.map_grid_id === previous.map_grid_id &&
      envelope.payload.last_synced_at === previous.last_synced_at &&
      envelope.payload.collected_at === previous.collected_at;
    this.snapshotSequence = envelope.seq;
    this.snapshotFromRelayCache = fromRelayCache;
    // The relay sends the previous session's cache with sequence zero when attaching an agent.
    const scopeConfirmed = envelope.connection_epoch > 0 && envelope.seq > 0;
    const payload = !scopeConfirmed
      ? {
          ...envelope.payload, stale: true, connected: false,
          //Compatible: legacy snapshots with no readiness field use manifest eligibility.
          ...(envelope.payload.navigation_ready === undefined ? {} : { navigation_ready: false }),
        }
      : keepReadiness ? { ...envelope.payload, navigation_ready: true } : envelope.payload;
    this.latest = { robot_id: envelope.robot_id, ...payload, display_order: {
      client: this.displayClient, generation: this.generation,
      epoch: this.epoch, sequence: envelope.seq,
    } };
    //Compatible: a confirmed status-only capability survives snapshots without its optional projection.
    // Connection/epoch retirement already clears this independent store.
    if (scopeConfirmed) this.publishRecovery(this.latest.module_recovery ?? this.recoveryView.snapshot);
    this.clearStaleTimer();
    if (!this.latest.stale) {
      this.staleTimer = setTimeout(() => this.markStale(), this.staleAfterMs);
    }
    const connected = this.epoch > 0 && this.socket?.readyState === SOCKET_OPEN;
    if (scopeConfirmed && this.latest.vehicle_ui !== undefined) this.vehicle.update(this.latest.vehicle_ui, connected);
    //Compatible: a stale cache may omit the optional projection without revoking a confirmed capability.
    else if ((scopeConfirmed && !this.latest.stale) || this.vehicle.getSnapshot().frame === null) this.vehicle.setUnsupportedConnection(connected);
    this.snapshotListeners.forEach((listener) => listener(this.latest as RobotSnapshot));
  }

  /** A cached copy never claims the robot is connected (same rule as the cloud SnapshotCache). */
  private markStale(): void {
    this.clearStaleTimer();
    const current = this.latest;
    if (current === null || current.stale) return;
    this.latest = { ...current, connected: false, stale: true };
    this.snapshotListeners.forEach((listener) => listener(this.latest as RobotSnapshot));
  }


  private clearStaleTimer(): void {
    if (this.staleTimer !== null) clearTimeout(this.staleTimer);
    this.staleTimer = null;
  }
  private setStatus(status: LinkStatus): void {
    this.statusListeners.forEach(l => l(status));
  }
}
