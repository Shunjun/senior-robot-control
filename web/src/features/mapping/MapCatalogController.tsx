import type { RequestPayloads } from "../../api/generated/messages";
import { newId } from "../../ids";
import { useEffect, useLayoutEffect, useRef, useState, type ReactElement } from "react";
import { CommandError, describeCommandError, type RobotLink } from "../../api/client";
import { invalidateMap, readMappingCatalog, sendMapCommand, type MappingCatalog, type MapCommand } from "../../api/mapping";
import type { ResponseStatus } from "../../api/protocol";
import { ControlStatusRegion, useControlFeedback, useControlStatusSource, useControlStatusOwner } from "../devices/ControlStatusRegion";
import { MAP_CAUSE, LOCALIZATION_CAUSE, operationFeedback, type ControlStatusItem } from "../devices/controlStatus";
import { MapCatalog } from "./MapCatalog";
import { useVehicleView } from "../devices/useVehicleView";

// Complete utility strings keep the finite presentation states visible to Tailwind.
const ui = {
  panel: [
    "mapping-panel pt-0 pr-0 pb-0 pl-0 bg-none bg-transparent border-0",
    "border-none border-current [&_h3]:text-base [&_h3]:font-medium [&_h3]:mt-0 [&_h3]:mr-0 [&_h3]:mb-[5px] [&_h3]:ml-0",
    "[&_label]:block [&_label]:text-xs [&_label]:text-field [&_label]:mt-[15px] [&_input]:w-full [&_input]:min-w-0 [&_input]:mt-[7px] [&_input]:pt-2.5",
    "[&_input]:pr-2.5 [&_input]:pb-2.5 [&_input]:pl-2.5 [&_input]:text-input-ink [&_input]:bg-none [&_input]:bg-input [&_input]:border",
    "[&_input]:border-solid [&_input]:border-login-input-border-color [&_input]:rounded-input [&_button:not([aria-busy])]:text-xs [&_button:not([aria-busy])]:pt-[7px] [&_button:not([aria-busy])]:pr-[9px] [&_button:not([aria-busy])]:pb-[7px]",
    "[&_button:not([aria-busy])]:pl-[9px] [&_button:not([aria-busy])]:border [&_button:not([aria-busy])]:border-solid [&_button:not([aria-busy])]:border-devices-item-border-color [&_button:not([aria-busy])]:rounded-control [&_button:not([aria-busy])]:text-inherit [&_button:not([aria-busy])]:bg-none [&_button:not([aria-busy])]:bg-control",
    "[&_button:not([aria-busy])]:cursor-pointer [&_.mapping-actions_button]:text-xs [&_button:disabled]:opacity-[0.36] [&_button:disabled]:cursor-not-allowed [&_.mapping-danger]:text-mapping-panel-color [&_.mapping-danger]:border-mapping-panel-border-color [&>details]:mt-2.5 [&>details]:text-xs",
    "[&>details]:text-muted [&>details_summary]:cursor-pointer max-[460.001px]:[&_h3]:text-sm"
  ].join(" "),
  details: [
    "mapping-details [&_button:not([aria-busy])]:text-xs [&_button:not([aria-busy])]:pt-[7px] [&_button:not([aria-busy])]:pr-[9px] [&_button:not([aria-busy])]:pb-[7px] [&_button:not([aria-busy])]:pl-[9px] [&_button:not([aria-busy])]:border",
    "[&_button:not([aria-busy])]:border-solid [&_button:not([aria-busy])]:border-devices-item-border-color [&_button:not([aria-busy])]:rounded-control [&_button:not([aria-busy])]:text-inherit [&_button:not([aria-busy])]:bg-none [&_button:not([aria-busy])]:bg-control [&_button:not([aria-busy])]:cursor-pointer [&_button:disabled]:opacity-[0.36]",
    "[&_button:disabled]:cursor-not-allowed mt-2.5 text-xs text-muted [&_summary]:cursor-pointer [&_p]:[overflow-wrap:anywhere]"
  ].join(" "),
  actions: [
    "mapping-actions flex flex-wrap gap-1.5 mt-3 [&_button]:text-xs"
  ].join(" "),
  warning: [
    "mapping-warning pt-2 pr-2 pb-2 pl-2 mt-2 mr-0 mb-2",
    "ml-0 bg-none bg-mapping-warning-background-color rounded-md text-xs leading-[1.8]"
  ].join(" "),
} as const;

interface MapCatalogControllerProps { robotId: string; link: RobotLink; live: boolean; onExport?: (() => void) | undefined; onImport?: (() => void) | undefined; overlayTarget?: Element | null | undefined; }
interface CatalogResult { robotId: string; link: RobotLink; data: MappingCatalog; revision: number; }
interface PendingOperation { id: string; status: ResponseStatus; kind: MapCommand; errorCode?: string; }
const FINISHED = new Set<ResponseStatus>(["succeeded", "failed", "needs_review"]);
const dateFormat = new Intl.DateTimeFormat(undefined, { dateStyle: "short", timeStyle: "medium" });
const explain = (error: unknown) => error instanceof CommandError ? describeCommandError(error.code) : "操作结果未确认";

export function MapCatalogController({ robotId, link, live, onExport, onImport, overlayTarget }: MapCatalogControllerProps): ReactElement {
  const vehicle = useVehicleView(link.vehicle);
  const canClear = vehicle.connected && vehicle.available && vehicle.frame?.capabilities.includes("map.clear.v1") === true;
  const [result, setResult] = useState<CatalogResult | null>(null);
  const statusOwner = useControlStatusOwner();
  const [readFailure, updateReadFailure] = useState<string | null>(null);
  const [readError, publishReadError] = useControlFeedback<string | null>(null, [robotId, link, live]);
  function setReadError(value: string | null): void { updateReadFailure(value); publishReadError(value); }
  const [operation, updateOperation] = useState<PendingOperation | null>(null);
  const [feedbackOperations, publishOperations] = useControlFeedback<Record<string, PendingOperation> | null>(null, [robotId, link, live]);
  function setOperation(value: PendingOperation | null): void {
    updateOperation(value);
    publishOperations(previous => value === null ? null : { ...previous, [value.kind]: value });
  }
  const [refresh, setRefresh] = useState(0);
  const scope = useRef(0);
  const readRevision = useRef(0);
  const inFlight = useRef<symbol | null>(null);
  const lastCatalog = useRef<CatalogResult | null>(null);
  useLayoutEffect(() => {
    scope.current += 1;
    readRevision.current += 1;
    inFlight.current = null;
    setOperation(null); setReadError(null); setResult(null);
    return () => { scope.current += 1; };
  }, [robotId, link, live]);
  useEffect(() => {
    if (!live) return;
    let disposed = false;
    const revision = readRevision.current;
    let timer: ReturnType<typeof setTimeout> | undefined;
    async function load(): Promise<void> {
      try {
        const data = await readMappingCatalog(link, robotId);
        if (!disposed && revision === readRevision.current) {
          const previous = lastCatalog.current;
          if (previous?.link === link && previous.robotId === robotId && previous.data.selection.generation !== data.selection.generation) {
            const oldId = previous.data.selection.map_ref?.map_id;
            if (oldId !== undefined) invalidateMap(link, oldId);
          }
          lastCatalog.current = { robotId, link, data, revision };
          setResult(lastCatalog.current); setReadError(null);
        }
      } catch (reason) {
        if (!disposed && revision === readRevision.current) setReadError(explain(reason));
      } finally {
        if (!disposed && revision === readRevision.current) timer = setTimeout(() => void load(), 2000);
      }
    }
    void load();
    return () => { disposed = true; clearTimeout(timer); };
  }, [link, robotId, live, refresh, statusOwner]);
  const data = live && result?.robotId === robotId && result.link === link ? result.data : null;
  const fresh = result?.revision === readRevision.current && readFailure === null;
  function reload(): void { readRevision.current += 1; setRefresh(value => value + 1); }
  const pending = operation !== null && !FINISHED.has(operation.status);
  const switchBlocked = !live || !fresh || data === null || !data.runtime_available || pending || data.phase === "loading";
  const busy = switchBlocked || data.phase === "matching";

  async function mutate(...args:
    | [kind: "map.create", fields: Pick<RequestPayloads['map.create']['body'], 'name'>]
    | [kind: "map.activate" | "map.delete" | "map.clear", fields: Pick<RequestPayloads['map.activate']['body'], 'map_id' | 'reference_revision'>]
  ): Promise<boolean> {
    const [kind, fields] = args;
    if ((kind === "map.activate" ? switchBlocked : busy) || data === null || inFlight.current !== null || (kind === "map.clear" && !canClear)) return false;
    const token = Symbol(), owner = scope.current, id = newId();
    inFlight.current = token;
    setOperation({ id, kind, status: "accepted" });
    let status: ResponseStatus = "running";
    let rejected = false;
    try {
      try {
        const reply = kind === "map.clear"
          ? await sendMapCommand(link, kind, id, { ...fields, expected_generation: data.selection.generation })
          : kind === "map.create"
          ? await sendMapCommand(link, kind, id, { ...fields, expected_generation: data.selection.generation })
          : kind === "map.activate"
            ? await sendMapCommand(link, kind, id, { ...fields, expected_generation: data.selection.generation })
            : await sendMapCommand(link, kind, id, { ...fields, expected_generation: data.selection.generation });
        status = reply.status!;
      } catch (reason) {
        if (reason instanceof CommandError && reason.code !== "timeout" && reason.code !== "operation_unknown") { rejected = true; throw reason; }
        // An unconfirmed acknowledgement never triggers a second mutation.
      }
      while (owner === scope.current && !FINISHED.has(status)) {
        setOperation({ id, kind, status });
        await new Promise(resolve => setTimeout(resolve, 1000));
        if (owner !== scope.current) return false;
        const reply = await link.request("operation.query", { operation_id: id, body: {} });
        if (!reply.ok || reply.operation_id !== id || reply.status == null) throw new CommandError("operation_unknown", "操作未确认");
        status = reply.status;
      }
      if (owner !== scope.current) return false;
      setOperation({ id, kind, status });
      if (kind === "map.clear") invalidateMap(link, fields.map_id);
      if (status !== "succeeded") return false;
      reload();
      return true;
    } catch (reason) {
      if (owner === scope.current) {
        const code = reason instanceof CommandError ? reason.code : undefined;
        const status = rejected ? "failed" : "needs_review";
        setOperation({ id, kind, status, ...(code ? { errorCode: code } : {}) });
      }
      return false;
    } finally {
      if (inFlight.current === token) inFlight.current = null;
    }
  }
  function target(kind: "map.activate" | "map.delete", id: string): void {
    const entry = data?.entries.find(row => row.map_ref.map_id === id);
    if (entry !== undefined) void mutate(kind, { ...entry.map_ref });
  }
  const labels: Record<MapCommand, string> = { "map.clear": "清空当前地图", "map.create": "新建地图", "map.activate": "切换地图", "map.delete": "删除地图", "map.calibrate": "车辆局部匹配", "map.home": "Home 坐标更新" };
  const phaseTitles: Record<string, string> = { idle: "尚无活动地图", loading: "正在切换地图，请等待…", matching: "正在自动匹配车辆位置", pending_calibration: "等待校准车辆位置", failed: "建图状态异常", unavailable: "车端建图运行时未就绪" };
  const items: ControlStatusItem[] = [];
  if (!data && !readError) items.push({ id: "catalog-loading", source: "mapping", causeKey: live ? "mapping:catalog-loading" : MAP_CAUSE, severity: live ? "progress" : "warning", title: live ? "正在读取地图目录…" : "车辆未实时连接" });
  if (readError) items.push({ id: "catalog-read", source: "mapping", causeKey: "mapping:catalog-read", severity: "error", title: `目录更新失败：${readError}` });
  else if (data && data.phase !== "mapping" && data.phase !== "saving") {
    const { phase } = data;
    const calibration = phase === "pending_calibration";
    items.push({
      id: "catalog-phase", source: "mapping",
      causeKey: phase === "idle" ? MAP_CAUSE : phase === "matching" || calibration ? LOCALIZATION_CAUSE : "mapping:phase",
      severity: phase === "failed" || phase === "unavailable" ? "error" : phase === "idle" || calibration ? "warning" : "progress",
      title: phaseTitles[phase]!,
      ...(calibration ? { suggestion: "自动匹配失败，请在「导航定位」中选择「校准车辆位置」，点选地图位置并拖动设置车头朝向。" } : {}),
    });
  }
  for (const item of Object.values(feedbackOperations ?? {})) items.push({ id: item.id, source: "mapping", causeKey: `${item.kind}:${item.id}`, ...operationFeedback(item.kind, labels[item.kind], item.id, item.status, item.errorCode) });
  const aggregated = useControlStatusSource("mapping", items, live);
  return (
    <>
      {data !== null ? (
        <MapCatalog
          statusManaged
          entries={data.entries.map((row) => ({
            map_id: row.map_ref.map_id,
            name: row.name,
            saved_at:
              row.saved_at === null
                ? null
                : dateFormat.format(new Date(row.saved_at * 1000)),
          }))}
          onExport={onExport}
          onImport={onImport}
          overlayTarget={overlayTarget}
          activeId={data.selection.map_ref?.map_id ?? null}
          status={readError === null ? data.phase : "unavailable"}
          busy={busy}
          switchBlocked={switchBlocked}
          onCreate={(name) => mutate("map.create", { name })}
          onActivate={(id) => target("map.activate", id)}
          onDelete={(id) => target("map.delete", id)}
          onClear={canClear ? async (id) => {
            const entry = data.entries.find(row => row.map_ref.map_id === id);
            if (id !== data.selection.map_ref?.map_id || entry === undefined) return false;
            return mutate("map.clear", { ...entry.map_ref });
          } : undefined}
        />
      ) : (
        <section className={ui.panel} aria-label="活动地图管理">
          <h3>地图管理</h3>
        </section>
      )}
      <details className={ui.details}>
        <summary>地图目录状态</summary>
        <div className={ui.actions}>
          <button disabled={!live} onClick={reload}>
            刷新地图目录
          </button>
        </div>
        {Object.values(feedbackOperations ?? {}).map(item => <p key={item.id}>操作 {item.id}：{item.status}</p>)}
      </details>
      {/* //Compatible: standalone map management retains one local feedback outlet. */}
      {!aggregated && <ControlStatusRegion items={items} announce />}
    </>
  );
}
