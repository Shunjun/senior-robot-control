import { useEffect, useRef, useState } from "react";
import { newId } from "../../ids";
import type { ImuCalibrationStatus, VehiclePort } from "../../api/vehicleState";
import { useVehicleView } from "../devices/useVehicleView";

const storageKey = (robotId: string) => `imu-calibration.pending.v1:${encodeURIComponent(robotId)}`;
function pendingId(robotId: string): string | undefined {
  try {
    const id = sessionStorage.getItem(storageKey(robotId));
    return id && id.length <= 128 ? id : undefined;
  } catch { return undefined; }
}
interface Result {
  port: VehiclePort;
  robotId: string;
  status: ImuCalibrationStatus | null;
  error: string | null;
  querying: boolean;
  requestedId: string | undefined;
}
interface Scope {
  port: VehiclePort;
  robotId: string;
  active: boolean;
  inFlight: boolean;
  timer: ReturnType<typeof setTimeout> | undefined;
  status: ImuCalibrationStatus | null;
  confirmations: number;
  query: (jobId?: string) => Promise<void>;
}
const activeJob = (status: ImuCalibrationStatus | null) => status?.state === "waiting" || status?.state === "sampling";

/** Only server status advances the display. Transport loss never resubmits a start. */
export function useImuCalibration(port: VehiclePort | undefined) {
  const view = useVehicleView(port);
  const robotId = port?.getRobotId() ?? null;
  const connected = view.connected && view.available;
  const supported = view.frame?.capabilities.includes("imu.calibration.v1") === true;
  const [result, setResult] = useState<Result | null>(null);
  const context = useRef<Scope | null>(null);
  function current(scope: Scope): boolean {
    const snapshot = scope.port.getSnapshot();
    return scope.active && context.current === scope && scope.port.getRobotId() === scope.robotId &&
      snapshot.connected && snapshot.available && snapshot.frame?.capabilities.includes("imu.calibration.v1") === true;
  }
  function publish(scope: Scope, status: ImuCalibrationStatus | null, error: string | null, querying: boolean): void {
    if (!current(scope)) return;
    setResult({ port: scope.port, robotId: scope.robotId, status, error, querying, requestedId: pendingId(scope.robotId) });
  }
  function schedule(scope: Scope): void {
    const awaitingApplication = scope.status?.state === "saved" && !scope.status.applied && scope.confirmations++ < 30;
    if (current(scope) && (activeJob(scope.status) || awaitingApplication)) {
      scope.timer = setTimeout(() => { void scope.query(scope.status?.job_id ?? undefined); }, 1000);
    }
  }
  useEffect(() => {
    if (!port || !robotId || !connected || !supported) return;
    const scope: Scope = { port, robotId, active: true, inFlight: false, timer: undefined, status: null, confirmations: 0, query: async () => {} };
    context.current = scope;
    scope.query = async (jobId?: string) => {
      if (!current(scope) || scope.inFlight) return;
      clearTimeout(scope.timer);
      scope.inFlight = true;
      if (jobId !== undefined && scope.status?.job_id !== jobId) scope.status = null;
      publish(scope, scope.status, null, true);
      try {
        const status = await port.imuCalibrationStatus(jobId);
        if (!current(scope)) return;
        if (jobId !== undefined && status.job_id !== jobId && status.reason !== "busy") throw new Error("IMU job identity mismatch");
        scope.status = status;
        publish(scope, status, null, false);
      } catch {
        publish(scope, scope.status, "结果待确认，请查询原任务；不会自动重新采样。", false);
      } finally {
        scope.inFlight = false;
        schedule(scope);
      }
    };
    void scope.query(pendingId(robotId));
    return () => { scope.active = false; clearTimeout(scope.timer); };
    // The scope follows authenticated transport identity and its existing availability signals.
  }, [port, robotId, connected, supported]);

  const visible = result !== null && result.port === port && result.robotId === robotId ? result : null;
  const status = visible?.status ?? null;
  const busy = activeJob(status);
  function query(latest = false): void {
    const scope = context.current;
    if (scope && current(scope)) {
      scope.confirmations = 0;
      void scope.query(latest ? undefined : pendingId(scope.robotId) ?? scope.status?.job_id ?? undefined);
    }
  }
  function start(): void {
    const scope = context.current;
    if (!scope || !current(scope) || scope.inFlight || activeJob(scope.status)) return;
    scope.inFlight = true; // Synchronous fence, before React can render a disabled button.
    clearTimeout(scope.timer);
    const jobId = newId();
    try {
      sessionStorage.setItem(storageKey(scope.robotId), jobId);
    } catch {
      scope.inFlight = false;
      publish(scope, scope.status, "无法保存待查询任务标识，请允许浏览器会话存储后再开始。", false);
      return;
    }
    scope.status = null; // The new intent has no confirmed result, regardless of the previous job.
    scope.confirmations = 0;
    publish(scope, null, null, true);
    void scope.port.imuCalibrationStart(jobId).then(
      status => {
        if (!current(scope)) return;
        if (status.job_id !== jobId && status.reason !== "busy") {
          publish(scope, null, "任务标识不匹配，请查询原任务。", false);
          return;
        }
        scope.status = status;
        publish(scope, status, null, false);
      },
      () => publish(scope, scope.status, "开始请求结果待确认，请查询原任务；不会自动重新采样。", false),
    ).finally(() => { scope.inFlight = false; schedule(scope); });
  }
  return {
    status, busy, start, query,
    querying: visible?.querying ?? false,
    error: visible?.error ?? null,
    unavailable: !robotId || !connected ? "offline" as const : !supported ? "unsupported" as const : null,
    ready: connected && supported && robotId !== null && visible !== null && status !== null,
    otherJob: status?.job_id != null && visible?.requestedId !== undefined && status.job_id !== visible.requestedId,
    hasPending: robotId !== null && pendingId(robotId) !== undefined,
  };
}
