import { useControlConnected } from "./useVehicleView";
import { useCurrentScan } from "../map/useCurrentScan";
import { newId } from "../../ids";
import {
  useEffect,
  useLayoutEffect,
  useMemo,
  useRef,
  useState,
  type ReactElement,
} from "react";

import {
  CommandError,
  describeCommandError,
  type RobotLink,
} from "../../api/client";
import type { ResponsePayload, RobotSnapshot } from "../../api/protocol";
import type { OutputLocalLidar, OutputLocalObservations, OutputLocalOdometry } from "../../api/generated/messages";
import { readMappingCatalog, sendMapCommand } from "../../api/mapping";
import { DriveView } from "../drive/DriveView";
import { HomeControls } from "../map/HomeControls";
import { FIVE_STATE_PALETTE, type OccupancySnapshot, type Pose } from "../map/MapCanvas";
import { useWorkspaceMap } from "../map/useWorkspaceMap";
import { PosePicker, type MapGoal, type PoseHint } from "../map/PosePicker";
import { StatusOverlay } from "./StatusOverlay";
import { TaskExecutionControls } from "./VehicleStateView";
import { Switch } from "../../components/ui/Switch";

import { IconButton } from "../../components/ui/IconButton";
import {
  ArrowLeftRight,
  Gamepad2,
  Navigation,
  ListOrdered,
  Map as MapIcon,
} from "lucide-react";
import { MapManager } from "../mapping/MapManager";
import { TaskList } from "../tasks/TaskList";
import { VideoPanel } from "../video/VideoPanel";
import { ControlStatusProvider, ControlStatusOutlet, useControlFeedback } from "./ControlStatusRegion";
import { MAP_CAUSE, LOCALIZATION_CAUSE, operationFeedback, recoveryStatusItems, type RecoveryTarget, type ControlStatusItem, type ControlFeedback } from "./controlStatus";

// Complete utility strings keep the finite presentation states visible to Tailwind.
const ui = {
  workspace: [
    "workspace-workspace [--edge:16px] [--bottom:84px] relative w-full h-full min-h-full overflow-hidden [--status-top:65px] [--map-info-width:240px] [--notice-details-height:136px] [--right-rail-top:calc(var(--status-top)_+_var(--notice-details-height)_+_16px)] max-[760.001px]:[--status-top:60px] max-[760.001px]:[--map-info-width:132px] max-[760.001px]:[--notice-details-height:108px]",
    "isolate bg-none bg-map-unknown [&[data-primary=video]_.workspace-map-viewport]:absolute [&[data-primary=video]_.workspace-map-viewport]:inset-auto [&[data-primary=video]_.workspace-map-viewport]:left-[var(--edge)] [&[data-primary=video]_.workspace-map-viewport]:bottom-[var(--bottom)] [&[data-primary=video]_.workspace-map-viewport]:w-[250px]",
    "[&[data-primary=video]_.workspace-map-viewport]:h-[155px] [&[data-primary=video]_.workspace-map-viewport]:border [&[data-primary=video]_.workspace-map-viewport]:border-solid [&[data-primary=video]_.workspace-map-viewport]:border-workspace-video-viewport-border-color [&[data-primary=video]_.workspace-map-viewport]:rounded-preview [&[data-primary=video]_.workspace-map-viewport]:overflow-hidden [&[data-primary=video]_.workspace-map-viewport]:z-[3] [&[data-primary=video]_.workspace-map-viewport]:bg-none",
    "[&[data-primary=video]_.workspace-map-viewport]:bg-graphite-900 [&[data-primary=video]_.workspace-map-viewport]:shadow-workspace-video-viewport [&[data-primary=video]_.workspace-video-viewport]:inset-0 [&[data-primary=video]_.workspace-video-viewport]:w-auto [&[data-primary=video]_.workspace-video-viewport]:h-auto [&[data-primary=video]_.workspace-video-viewport]:border-0 [&[data-primary=video]_.workspace-video-viewport]:border-none [&[data-primary=video]_.workspace-video-viewport]:border-current",
    "[&[data-primary=video]_.workspace-video-viewport]:[border-radius:0] [&[data-primary=video]_.workspace-video-viewport]:z-[0] [&[data-mode=tasks]_.workspace-operations:has([data-task-stage=editor])]:w-[315px] [&[data-mode=tasks]_.workspace-operations:has([data-task-stage=editor])]:p-[19px] [&[data-mode=tasks]_.workspace-operations:has([data-task-stage=editor])]:z-[11] [&[data-task-picking=true]_.workspace-operations]:hidden [&[data-nav-picking=true]_.workspace-operations]:hidden min-[1500px]:[&[data-primary=video]_.workspace-map-viewport]:w-[300px] min-[1500px]:[&[data-primary=video]_.workspace-map-viewport]:h-[180px]",
    "max-[760.001px]:[--edge:12px] max-[760.001px]:[--bottom:80px] max-[760.001px]:[&[data-primary=video]_.workspace-map-viewport]:w-[180px] max-[760.001px]:[&[data-primary=video]_.workspace-map-viewport]:h-[125px] max-[460.001px]:[&[data-mode=tasks]_.workspace-operations:has([data-task-stage=editor])]:left-[var(--edge)] max-[460.001px]:[&[data-mode=tasks]_.workspace-operations:has([data-task-stage=editor])]:w-auto max-[460.001px]:[&[data-mode=tasks]_.workspace-operations:has([data-task-stage=editor])]:max-h-[calc(100%_-_var(--bottom)_-_var(--right-rail-top))] max-[460.001px]:[&[data-primary=video]_.workspace-map-viewport]:w-[127px]",
    "max-[460.001px]:[&[data-primary=video]_.workspace-map-viewport]:h-[90px] max-[460.001px]:[&[data-primary=video]_.workspace-map-viewport]:top-[65px] max-[460.001px]:[&[data-primary=video]_.workspace-map-viewport]:bottom-auto max-[460.001px]:[&[data-mode=manual]_.workspace-video-viewport]:top-auto max-[460.001px]:[&[data-mode=manual]_.workspace-video-viewport]:bottom-[calc(var(--bottom)_+_var(--drive-card-height,_250px)_+_12px)] max-[460.001px]:[&[data-mode=manual][data-primary=video]_.workspace-map-viewport]:top-auto max-[460.001px]:[&[data-mode=manual][data-primary=video]_.workspace-map-viewport]:bottom-[calc(var(--bottom)_+_var(--drive-card-height,_250px)_+_12px)] max-[460.001px]:[&[data-primary=video]_.workspace-video-viewport]:inset-0",
    "max-[460.001px]:[&[data-primary=video]_.workspace-video-viewport]:w-auto max-[460.001px]:[&[data-primary=video]_.workspace-video-viewport]:h-auto",
    "max-[460.001px]:[--bottom:7rem]",
    "[&_:is(.map-pose-banner,.tasks-picking)]:top-[var(--status-top)] [&_:is(.map-pose-banner,.tasks-picking)]:pointer-events-auto",
    "max-[460.001px]:[&:not([data-mode=manual])_.workspace-operations]:max-h-[min(58%,calc(100%_-_var(--bottom)_-_var(--right-rail-top)))]",
    "max-[460.001px]:[&:not([data-mode=manual])_.workspace-video-viewport]:top-[var(--status-top)] max-[460.001px]:[&:not([data-mode=manual])[data-primary=video]_.workspace-map-viewport]:top-[var(--status-top)]"
  ].join(" "),
  previewHead: [
    "workspace-preview-head absolute top-[var(--edge)] left-[var(--edge)] right-[var(--edge)] flex items-center gap-3",
    "z-[6] pointer-events-none [&_button]:pointer-events-auto max-[760.001px]:gap-[5px] [&_summary]:pointer-events-auto"
  ].join(" "),
  viewName: [
    "workspace-view-name text-xs text-workspace-view-name-color bg-none bg-workspace-view-name-background-color pt-2 pr-3 pb-2",
    "pl-3 border border-solid border-devices-pairing-receipt-border-color rounded-md max-[760.001px]:text-xs max-[760.001px]:pt-[7px] max-[760.001px]:pr-[7px]",
    "max-[760.001px]:pb-[7px] max-[760.001px]:pl-[7px] max-[460.001px]:whitespace-nowrap max-[460.001px]:text-xs max-[460.001px]:pt-[7px] max-[460.001px]:pr-2 max-[460.001px]:pb-[7px] max-[460.001px]:pl-2",
    "max-[460.001px]:max-w-[112px] max-[460.001px]:overflow-hidden max-[460.001px]:text-ellipsis"
  ].join(" "),
  badge: [
    "workspace-badge pt-1 pr-[7px] pb-1 pl-[7px] rounded-xs bg-none bg-workspace-badge-background-color",
    "text-workspace-badge-color text-xs max-[460.001px]:hidden"
  ].join(" "),
  notice: "min-w-0 w-[min(33vw,360px)] max-[460.001px]:flex-1",
  hud: "absolute inset-0 z-[13] pointer-events-none",
  grow: [
    "workspace-grow flex-1 max-[460.001px]:hidden"
  ].join(" "),
  mapViewport: [
    "workspace-map-viewport absolute inset-0 [&>div]:h-full [&>div>section]:h-full"
  ].join(" "),
  localObservations: "break-words rounded-input border border-line bg-graphite-900 px-3 py-2 text-xs text-white",
  localInformation: "absolute right-[var(--edge)] top-[calc(var(--status-top)_+_var(--notice-details-height)_+_8px)] z-[13] w-[var(--map-info-width)] min-w-0 max-h-[calc(100%_-_var(--status-top)_-_var(--notice-details-height)_-_var(--bottom)_-_var(--drive-card-height,250px)_-_16px)] overflow-auto pointer-events-auto",
  swap: [
    "workspace-swap absolute right-2 top-2 z-[8] [&_button]:w-[32px] [&_button]:h-[30px] [&_button]:pt-[5px]",
    "[&_button]:pr-[5px] [&_button]:pb-[5px] [&_button]:pl-[5px] [&_button]:bg-none [&_button]:bg-map-tool [&_button]:border [&_button]:border-solid [&_button]:border-workspace-swap-border-color",
    "[&_button]:rounded-input [&_button_svg]:w-full [&_button_svg]:h-full max-[460.001px]:right-1.5 max-[460.001px]:top-1.5 max-[460.001px]:[&_button]:w-[29px] max-[460.001px]:[&_button]:h-[27px]"
  ].join(" "),
  videoViewport: [
    "workspace-video-viewport absolute inset-auto left-[var(--edge)] bottom-[var(--bottom)] w-[250px] h-[155px] border",
    "border-solid border-workspace-video-viewport-border-color rounded-preview overflow-hidden z-[3] bg-none bg-graphite-900 shadow-workspace-video-viewport",
    "min-[1500px]:w-[300px] min-[1500px]:h-[180px] max-[760.001px]:w-[180px] max-[760.001px]:h-[125px] max-[460.001px]:w-[127px] max-[460.001px]:h-[90px] max-[460.001px]:top-[65px] max-[460.001px]:bottom-auto"
  ].join(" "),
  statusRail: "absolute left-[var(--edge)] top-[var(--status-top)] bottom-[var(--bottom)] z-[13] w-[310px] max-w-[calc(100%_-_var(--map-info-width)_-_3*var(--edge))] overflow-auto pointer-events-none max-[760.001px]:w-[280px] [[data-camera=true]_&]:bottom-[calc(var(--bottom)_+_163px)] min-[1500px]:[[data-camera=true]_&]:bottom-[calc(var(--bottom)_+_188px)] max-[760.001px]:[[data-camera=true]_&]:bottom-[calc(var(--bottom)_+_133px)] max-[460.001px]:bottom-[calc(var(--bottom)_+_var(--drive-card-height,250px)_+_8px)] max-[460.001px]:[[data-camera=true]_&]:top-[calc(var(--status-top)_+_98px)]",
  status: "workspace-status min-h-0 self-start max-h-full overflow-auto pointer-events-auto",
  operations: [
    "workspace-operations absolute right-[var(--edge)] bottom-[var(--bottom)] w-[286px] max-h-[calc(100%_-_var(--bottom)_-_var(--right-rail-top))] overflow-auto z-[7]",
    "rounded-card bg-none bg-card border border-solid border-line shadow-ui-card pointer-events-auto [scrollbar-width:thin]",
    "[scrollbar-color:#63675c_transparent] pt-[19px] pr-[19px] pb-[19px] pl-[19px] backdrop-blur-[15px] [&>div[hidden]]:hidden min-[1500px]:w-[310px]",
    "max-[760.001px]:w-[235px] max-[760.001px]:pt-3.5 max-[760.001px]:pr-3.5 max-[760.001px]:pb-3.5 max-[760.001px]:pl-3.5 max-[460.001px]:w-[202px] max-[460.001px]:pt-3 max-[460.001px]:pr-3",
    "max-[460.001px]:pb-3 max-[460.001px]:pl-3 max-[460.001px]:max-h-[58%] max-[460.001px]:[&[data-manual=true]]:left-[var(--edge)] max-[460.001px]:[&[data-manual=true]]:w-auto max-[460.001px]:[&[data-manual=true]]:overflow-visible max-[460.001px]:[&[data-manual=true]]:max-h-[calc(100%_-_var(--bottom)_-_var(--right-rail-top))]"
  ].join(" "),
  bottomBar: [
    "workspace-bottom-bar absolute left-[var(--edge)] right-[var(--edge)] bottom-3 grid grid-cols-[minmax(0,_1fr)_auto_minmax(0,_1fr)] items-end",
    "gap-3 z-[15] pointer-events-none [&>*]:pointer-events-auto max-[760.001px]:bottom-2.5 max-[760.001px]:gap-1.5 max-[460.001px]:gap-1"
  ].join(" "),
  mapTools: [
    "workspace-map-tools min-w-0"
  ].join(" "),
  dock: [
    "workspace-dock flex gap-[3px] pt-1.5 pr-1.5 pb-1.5 pl-1.5 border",
    "border-solid border-workspace-dock-border-color rounded-dock bg-none bg-devices-connection-notice-background-color shadow-workspace-dock [&_button]:flex [&_button]:items-center",
    "[&_button]:justify-center [&_button]:border-0 [&_button]:border-none [&_button]:border-current [&_button]:rounded-dock-item [&_button]:bg-none [&_button]:bg-transparent [&_button]:text-workspace-dock-color",
    "[&_button]:pt-3 [&_button]:pr-4 [&_button]:pb-3 [&_button]:pl-4 [&_button]:cursor-pointer [&_button]:whitespace-nowrap [&_button]:text-xs",
    "[&_button_svg]:hidden [&_button[aria-pressed=true]]:bg-none [&_button[aria-pressed=true]]:bg-amber [&_button[aria-pressed=true]]:text-white max-[1050.001px]:pt-1 max-[1050.001px]:pr-1 max-[1050.001px]:pb-1 max-[1050.001px]:pl-1",
    "max-[1050.001px]:gap-px max-[1050.001px]:[&_button]:text-xs max-[1050.001px]:[&_button]:pt-2.5 max-[1050.001px]:[&_button]:pr-[11px] max-[1050.001px]:[&_button]:pb-2.5 max-[1050.001px]:[&_button]:pl-[11px] max-[760.001px]:[&_button]:pt-2.5 max-[760.001px]:[&_button]:pr-2",
    "max-[760.001px]:[&_button]:pb-2.5 max-[760.001px]:[&_button]:pl-2 max-[760.001px]:[&_button]:text-xs max-[460.001px]:w-[140px] max-[460.001px]:justify-center max-[460.001px]:pt-[3px] max-[460.001px]:pr-[3px] max-[460.001px]:pb-[3px]",
    "max-[460.001px]:pl-[3px] max-[460.001px]:gap-px max-[460.001px]:rounded-panel max-[460.001px]:[&_button]:w-[32px] max-[460.001px]:[&_button]:min-w-0 max-[460.001px]:[&_button]:pt-2 max-[460.001px]:[&_button]:pr-[3px] max-[460.001px]:[&_button]:pb-2",
    "max-[460.001px]:[&_button]:pl-[3px] max-[460.001px]:[&_button]:text-xs max-[460.001px]:[&_button]:leading-[1.5] max-[460.001px]:[&_button]:whitespace-normal max-[460.001px]:[&_button]:rounded-md max-[460.001px]:[&_button]:flex-none"
  ].join(" "),
  legend: [
    "workspace-legend relative justify-self-end text-xs rounded-input bg-none bg-workspace-legend-background-color border",
    "border-solid border-workspace-legend-border-color text-workspace-legend-color [&_span]:flex [&_span]:gap-[5px] [&_span]:items-center [&_span]:whitespace-nowrap [&_i]:w-[7px]",
    "[&_i]:h-[7px] [&_i]:bg-none [&_i]:bg-map-structure [&_i]:rounded-2xs [&_i[data-kind=stable]]:outline [&_i[data-kind=stable]]:outline-1 [&_i[data-kind=stable]]:outline-[#747982] [&_i[data-kind=free]]:bg-none [&_i[data-kind=free]]:bg-map-free [&_i[data-kind=unknown]]:bg-none [&_i[data-kind=unknown]]:bg-map-unknown",
    "[&_i[data-kind=scan]]:bg-none [&_i[data-kind=scan]]:bg-amber [&_i[data-kind=scan]]:rounded-full [&_button]:pt-0 [&_button]:pr-0 [&_button]:pb-0 [&_button]:pl-0 [&_button]:bg-none",
    "[&_button]:bg-transparent [&_button]:border-0 [&_button]:border-none [&_button]:border-current [&_button]:text-inherit [&_button]:cursor-pointer [&_.workspace-legend-toggle]:hidden",
    "max-[460.001px]:w-[65px] max-[460.001px]:[&_span]:gap-[3px] max-[460.001px]:[&_i]:w-[5px] max-[460.001px]:[&_i]:h-[5px]"
  ].join(" "),
  legendItems: [
    "workspace-legend-items flex flex-wrap gap-2 items-center justify-end pt-2 pr-2.5",
    "pb-2 pl-2.5 [&>button]:w-[14px] [&>button]:h-[14px] [&>button]:text-xs [&>button]:leading-[1] max-[1050.001px]:gap-[5px_7px] max-[1050.001px]:text-xs",
    "max-[760.001px]:text-xs max-[760.001px]:pt-1.5 max-[760.001px]:pr-1.5 max-[760.001px]:pb-1.5 max-[760.001px]:pl-1.5 max-[760.001px]:gap-1 max-[460.001px]:flex-col max-[460.001px]:items-start",
    "max-[460.001px]:justify-start max-[460.001px]:text-xs max-[460.001px]:pt-[5px] max-[460.001px]:pr-[5px] max-[460.001px]:pb-[5px] max-[460.001px]:pl-[5px] max-[460.001px]:gap-[3px] max-[460.001px]:[&>button]:[align-self:flex-end]",
    "max-[460.001px]:[&>button]:h-[8px] max-[460.001px]:[&>button]:text-xs"
  ].join(" "),
} as const;

export interface ControlSurfaceProps {
  robotId: string;
  recoveryScope?: string;
  onRecoveryLogs?: (target: RecoveryTarget) => void;
  link: RobotLink;
  snapshot: RobotSnapshot;
  active?: boolean;
  statusOpen?: boolean;
  onStatusChange?: ((open: boolean) => void) | undefined;
  controlConnected?: boolean;
  cameraOn?: boolean;
  onCameraChange?: (enabled: boolean) => void;
}

interface WorkspaceFeedback extends Partial<ControlFeedback> { refKey: string; note: string }

type LocalSample = OutputLocalOdometry | OutputLocalLidar;

interface LocalLease {
  source: string;
  sequence: number;
  sampledAt: number;
  deadline: number;
}

interface LocalLeases {
  scope: object;
  odometry: LocalLease | undefined;
  lidar: LocalLease | undefined;
}

function updateLocalLease(previous: LocalLease | undefined, sample: LocalSample | undefined, now: number): LocalLease | undefined {
  if (sample === undefined) return previous && { ...previous, deadline: Math.min(now, previous.deadline) };
  const sameSource = sample.source_id === previous?.source;
  const sameSample = sameSource && sample.sequence === previous?.sequence;
  if (previous && (sameSample ? sample.sampled_at !== previous.sampledAt :
      sample.sampled_at <= previous.sampledAt || (sameSource && sample.sequence < previous.sequence))) return previous;
  const deadline = now + sample.remaining_s * 1000;
  return {
    source: sample.source_id, sequence: sample.sequence, sampledAt: sample.sampled_at,
    deadline: sameSample ? Math.min(deadline, previous.deadline) : deadline,
  };
}

function useLocalObservations(snapshot: RobotSnapshot, connected: boolean): OutputLocalObservations | undefined {
  const order = snapshot.display_order;
  const scope = useMemo(() => ({}), [snapshot.robot_id, order?.client, order?.generation, order?.epoch]);
  const incoming = connected && snapshot.connected && !snapshot.stale &&
    order !== undefined && order.epoch > 0 && order.sequence > 0 ? snapshot.local_observations : undefined;
  const [leases, setLeases] = useState<LocalLeases | null>(null);
  const [, tick] = useState(0);
  useEffect(() => {
    const now = performance.now();
    setLeases(previous => {
      const current = previous?.scope === scope ? previous : undefined;
      return {
        scope,
        odometry: updateLocalLease(current?.odometry, incoming?.odometry, now),
        lidar: updateLocalLease(current?.lidar, incoming?.lidar, now),
      };
    });
  }, [incoming, scope]);
  const now = performance.now();
  const current = leases?.scope === scope ? leases : null;
  const nextExpiry = Math.min(...[current?.odometry?.deadline, current?.lidar?.deadline]
    .filter((deadline): deadline is number => deadline !== undefined && deadline > now));
  useEffect(() => {
    if (!Number.isFinite(nextExpiry)) return;
    const alarm = setTimeout(() => tick(value => value + 1), Math.ceil(nextExpiry - performance.now()));
    return () => clearTimeout(alarm);
  }, [nextExpiry]);
  function visible<T extends LocalSample>(sample: T | undefined, lease: LocalLease | undefined): T | undefined {
    return lease && lease.deadline > now && sample?.source_id === lease.source &&
      sample.sequence === lease.sequence && sample.sampled_at === lease.sampledAt ? sample : undefined;
  }
  const odometry = visible(incoming?.odometry, current?.odometry);
  const lidar = visible(incoming?.lidar, current?.lidar);
  return odometry || lidar ? { ...(odometry && { odometry }), ...(lidar && { lidar }) } : undefined;
}

function LocalOdometryPanel({ odometry }: { odometry: OutputLocalOdometry }): ReactElement {
  return (
    <section aria-label="局部传感器" className={ui.localObservations}>
      <div aria-label="里程计位姿">
        <div>{odometry.frame} → {odometry.child_frame}</div>
        <div className="font-mono tabular-nums">
          X {odometry.pose.x.toFixed(2)} m · Y {odometry.pose.y.toFixed(2)} m · {Math.round(odometry.pose.yaw * 180 / Math.PI)}°
        </div>
      </div>
    </section>
  );
}

export type WorkspaceMode = "manual" | "navigation" | "tasks" | "mapping";
export type PrimaryView = "video" | "map";

const MODES: ReadonlyArray<[WorkspaceMode, string]> = [
  ["manual", "手动驾驶"],
  ["navigation", "导航与定位"],
  ["tasks", "任务管理"],
  ["mapping", "地图管理"],
];

/** Metres per cell for the empty grid shown until a map layer reaches the browser. */
const ORIGIN_POSE: Pose = { x: 0, y: 0, yaw: 0 };
const PLACEHOLDER_RESOLUTION = 0.05;

function describePose(pose: Pose | null): string {
  if (pose === null) return "无位姿";
  return `X ${pose.x.toFixed(2)} m, Y ${pose.y.toFixed(2)} m, 朝向 ${((pose.yaw * 180) / Math.PI).toFixed(1)}°`;
}

function navigationUnavailableMessage(
  reason: string | null | undefined,
): string {
  //Compatible: legacy snapshots have no concrete navigation diagnostic.
  if (reason == null)
    return "车端未报告已验证的导航能力，无法开始、继续或返航。";
  const explanations: Record<string, string> = {
    "map or localization generation changed":
      "地图或定位代次已变化，请等待重新定位。",
    "map or localization unavailable": "当前地图或定位尚未就绪。",
    "planner state unavailable": "路径规划器或运动控制器尚未就绪。",
    "heartbeat or control authority unavailable":
      "车辆心跳或控制权限尚未就绪。",
    "navigation unavailable": "车端导航尚未就绪。",
    chassis_serial_disconnected: "底盘串口异常，正在重连。",
    current_map_localization_unavailable: "当前地图或定位尚未就绪。",
    localization_matching: "车辆正在重新定位。",
    localization_pending_calibration: "车辆需要校准位置。",
    software_latched: "软件急停已锁存。",
    navigation_cleanup_unconfirmed: "等待确认旧导航已停止。",
  };
  const sensorPrefix = "safety status unavailable (";
  const explanation =
    reason.startsWith(sensorPrefix) && reason.endsWith(")")
      ? reason === "safety status unavailable (scan stale)" ? "传感器安全检查尚未通过：scan stale。" : "传感器安全检查尚未通过。"
      : (explanations[reason] ?? `车端导航尚未就绪（${reason}）。`);
  return `无法导航：${explanation}`;
}

/** Drive and map controls for the selected vehicle and its current map reference. */
export function ControlSurface({
  robotId,
  link,
  snapshot,
  active = true,
  statusOpen = false,
  onStatusChange,
  controlConnected: panelConnected,
  cameraOn: controlledCamera,
  onCameraChange, recoveryScope, onRecoveryLogs,
}: ControlSurfaceProps): ReactElement {
  const workspaceElement = useRef<HTMLDivElement>(null);
  const operationsElement = useRef<HTMLDivElement>(null);
  useLayoutEffect(() => {
    const element = operationsElement.current;
    if (!element || !active || element.clientWidth === 0) return;
    const update = () =>
      workspaceElement.current?.style.setProperty(
        "--drive-card-height",
        `${element.getBoundingClientRect().height}px`,
      );
    const observer = new ResizeObserver(update);
    observer.observe(element);
    update();
    return () => observer.disconnect();
  }, [active]);
  const [mapLoad, setMapLoad] = useState(0);
  const [hintGeneration, setHintGeneration] = useState<number | null>(null);
  const [navPick, setNavPick] = useState<"goal" | "hint" | "home" | null>(null);
  const [mode, setMode] = useState<WorkspaceMode>("manual");
  const [view, setView] = useState<PrimaryView>("map");
  const [performanceExpired, setPerformanceExpired] = useState(false);
  useEffect(() => {
    setPerformanceExpired(false);
    const timer = setTimeout(() => setPerformanceExpired(true), 3500);
    return () => clearTimeout(timer);
  }, [snapshot.performance?.sequence]);
  const [statusTab, setStatusTab] = useState<"motion" | "performance">(
    "motion",
  );
  const linkConnected = useControlConnected(link.vehicle, snapshot.connected);
  const connected = panelConnected ?? linkConnected;
  const live = connected && snapshot.connected && !snapshot.stale;
  const chassisPaused = snapshot.chassis_paused === true;
  const chassisNotice = !live ? null
    : snapshot.chassis_link === "disconnected" ? "底盘串口异常，正在重连"
    : snapshot.chassis_link === "awaiting_status" ? "等待底盘串口连接状态"
    : null;
  const resumeBlocked = !live || snapshot.navigation_ready !== true;
  const localObservations = useLocalObservations(snapshot, connected);
  const [localCamera, setLocalCamera] = useState(false);
  useEffect(() => { setLocalCamera(false); }, [robotId, snapshot.display_order?.epoch, snapshot.module_recovery?.service_run_id]);
  useEffect(() => { if (!connected || !active) setLocalCamera(false); }, [connected, active]);
  const cameraOn = controlledCamera ?? localCamera;
  const setCameraOn = onCameraChange ?? setLocalCamera;
  const {
    map: occupancy,
    gridId,
    waypoints,
    message,
    availability,
    displayOnly,
    waypointWrites,
    navigationReady,
  } = useWorkspaceMap(link, snapshot, {
    enabled: true,
    catalog: mode === "tasks",
    refresh: mapLoad,
  });
  //Compatible: legacy interactions keep their original per-grid scope.
  const referenceVersion =
    snapshot.map_grid_id === undefined ? gridId : snapshot.map_generation;
  const refKey = JSON.stringify([snapshot.map_ref, referenceVersion]);
  const [selection, setSelection] = useState<{
    refKey: string;
    pose: Pose | null;
    headingReady: boolean;
  }>({ refKey, pose: null, headingReady: false });
  const statusScope = useMemo(() => ({ mode, active }), [robotId, link, connected, snapshot.display_order?.client, snapshot.display_order?.epoch, snapshot.display_order?.generation, snapshot.map_ref?.map_id, snapshot.map_ref?.reference_revision, snapshot.map_generation, active, mode]);
  const [feedbacks, publishFeedbacks] = useControlFeedback<Record<string, WorkspaceFeedback> | null>(null, [statusScope]);
  function setFeedback(value: WorkspaceFeedback | null): void {
    publishFeedbacks(previous => value === null ? null : { ...previous, [value.details?.operationKind ?? "workspace"]: value });
  }
  useLayoutEffect(() => {
    setSelection({ refKey, pose: null, headingReady: false });
    setNavPick(null);
  }, [refKey]);
  useEffect(() => {
    setNavPick(null);
  }, [mode, active]);
  const draft = selection.refKey === refKey ? selection.pose : null;
  const workspace =
    occupancy !== undefined && gridId !== undefined && waypoints !== undefined
      ? {
          map: occupancy,
          grid_id: gridId,
          waypoints,
          waypointWrites: waypointWrites === true,
        }
      : undefined;

  function setDraft(pose: Pose | null, headingReady = true): void {
    setSelection({ refKey, pose, headingReady });
  }

  // Keep an empty preview until the current occupancy map has loaded.
  const placeholder: OccupancySnapshot = useMemo(
    () => ({
      map_ref: snapshot.map_ref,
      origin: { x: 0, y: 0, yaw: 0 },
      resolution: PLACEHOLDER_RESOLUTION,
      cells: [],
    }),
    [snapshot.map_ref],
  );

  const map = occupancy ?? placeholder;
  const activeMap = occupancy !== undefined && displayOnly !== true;
  const reportedGrid = snapshot.map_grid_id ?? gridId;
  const updatingRaster = activeMap && availability === "loading";
  const mappingEdits = snapshot.mapping_protocol_version === 2;
  const matching = snapshot.navigation_block_reason === "localization_matching";
  const needsHint = snapshot.navigation_block_reason === "localization_pending_calibration";
  const [hintAccepted, setHintAccepted] = useControlFeedback(false, [
    robotId, link, live, refKey, recoveryScope, snapshot.display_order?.generation, snapshot.display_order?.epoch,
  ]);
  //Compatible: injected links without a transport sequence deliver a new object per snapshot.
  const snapshotSequence = snapshot.display_order?.sequence ?? snapshot;
  useLayoutEffect(() => {
    // A receipt cannot promote the snapshot already on screen, even if the panel rerenders.
    if (hintAccepted && (matching || needsHint || (snapshot.localized && snapshot.robot_pose != null))) {
      setHintAccepted(false);
    }
  }, [snapshotSequence]);
  const locating = matching || needsHint || hintAccepted;
  const homeEdits = mappingEdits && snapshot.vehicle_ui?.capabilities.includes("map.home.v1") === true;
  const pickMap = activeMap || mappingEdits ? map : { ...map, map_ref: null };
  const currentScan = useCurrentScan(snapshot);
  const liveMapTelemetry =
    activeMap &&
    live &&
    !locating &&
    snapshot.localized &&
    snapshot.map_generation !== undefined &&
    snapshot.map_generation === referenceVersion &&
    snapshot.map_ref !== null &&
    map.map_ref !== null &&
    snapshot.map_ref.map_id === map.map_ref.map_id &&
    snapshot.map_ref.reference_revision === map.map_ref.reference_revision;
  const mappedRobot = liveMapTelemetry ? (snapshot.robot_pose ?? null) : null;
  const localScan = localObservations?.lidar;
  const originPreview = occupancy === undefined && live && !locating &&
    (snapshot.map_ref === null || availability === "raster_unavailable");
  const displayedRobot = mappedRobot ?? (originPreview ? ORIGIN_POSE : null);
  const displayedHome = activeMap && snapshot.home && snapshot.map_ref &&
    snapshot.home.map_ref.map_id === snapshot.map_ref.map_id &&
    snapshot.home.map_ref.reference_revision === snapshot.map_ref.reference_revision
    ? snapshot.home.pose ?? null : null;
  const displayedScan = mappedRobot !== null ? currentScan : originPreview ? (localScan?.points ?? []) : [];
  const localOdometry = mappedRobot === null ? localObservations?.odometry : undefined;

  //Compatible: older vehicles advertise navigation eligibility only in the map manifest.
  const readyToNavigate = snapshot.navigation_ready ?? navigationReady;
  //Compatible: pre-v2 vehicles can report navigation eligibility without a display pose.
  const positionReady = mappingEdits ? mappedRobot !== null : !locating && snapshot.localized;
  const goalAvailable = activeMap && positionReady && readyToNavigate !== false && reportedGrid !== undefined;
  const directNavigation = goalAvailable && readyToNavigate === true;
  const route = snapshot.route_progress;
  const routeActive =
    activeMap &&
    route !== undefined &&
    route.map_generation === referenceVersion &&
    (route.status === "starting" ||
      route.status === "running" ||
      route.status === "cancel_pending");
  const [navigationBusy, setNavigationBusy] = useState(false);
  const canCalibrate = !matching && !hintAccepted && !navigationBusy && !routeActive &&
    (!mappingEdits || (live && activeMap));
  const navigationScope = useRef(0);
  useLayoutEffect(() => {
    navigationScope.current += 1;
    setNavigationBusy(false);
    setFeedback(null);
    setHintGeneration(null);
    if (navPick === "hint") {
      setNavPick(null);
      setDraft(null);
    }
    return () => {
      navigationScope.current += 1;
    };
  }, [statusScope, refKey, recoveryScope, live, matching, needsHint, mappingEdits]);

  async function runNavigation(
    action: "goal" | "return_home",
    pose?: Pose,
  ): Promise<void> {
    if (
      !connected ||
      !directNavigation ||
      reportedGrid === undefined ||
      !snapshot.localized ||
      snapshot.map_ref === null ||
      navigationBusy ||
      routeActive
    )
      return;
    const scope = navigationScope.current;
    const label = action === "goal" ? "目标" : "返航";
    const details = { operationKind: `navigation.${action}`, operationId: newId() };
    setNavigationBusy(true);
    setFeedback({ refKey, note: `等待车端确认${label}…`, severity: "progress", details });
    try {
      if (action === "goal" && pose === undefined) return;
      const body = {
        ...snapshot.map_ref, grid_id: reportedGrid,
        ...(snapshot.map_generation === undefined ? {} : { map_generation: snapshot.map_generation }),
      };
      const response = action === "goal" && pose !== undefined
        ? await link.request("navigation.goal", { operation_id: details.operationId, body: { ...body, ...pose } })
        : await link.request("navigation.return_home", { operation_id: details.operationId, body });
      if (scope === navigationScope.current) {
        //Compatible: a legacy navigation reply acknowledges receipt without lifecycle status.
        setFeedback({
          refKey,
          note: !response.ok || response.status === "failed" ? `${label}失败，车端未完成指令。` : response.status === "needs_review" ? `${label}结果未确认，需要核查。` : response.status === "succeeded" ? `${label}已完成。` : `车端已受理${label}。`,
          severity: !response.ok || response.status === "failed" ? "error" : response.status === "needs_review" ? "warning" : response.status === "succeeded" ? "info" : "progress",
          details,
        });
        if (response.ok) setNavPick(null);
      }
    } catch (error) {
      if (scope === navigationScope.current) {
        const reason =
          error instanceof CommandError
            ? describeCommandError(error.code)
            : "无法发送";
        setFeedback({ refKey, note: `${label}未确认：${reason}。`, severity: "warning", details });
      }
    } finally {
      if (scope === navigationScope.current) setNavigationBusy(false);
    }
  }

  function onGoal(goal: MapGoal): void {
    if (!connected || !goalAvailable) return;
    if (directNavigation) {
      void runNavigation("goal", goal.pose);
    } else {
      //Compatible: older vehicles only support a local goal preview.
      setFeedback({
        refKey,
        note: `目标已设定（${describePose(goal.pose)}），未发送：车端未开放目标指令。`,
      });
    }
  }

  async function readPoseGeneration(ref: MapGoal["map_ref"], calibrating: boolean): Promise<number> {
    const { selection, phase, runtime_available } = await readMappingCatalog(link, robotId);
    if (!runtime_available) throw new CommandError("unavailable", "地图服务不可用");
    if (selection.map_ref?.map_id !== ref.map_id ||
        selection.map_ref.reference_revision !== ref.reference_revision ||
        (calibrating && (phase === "matching" || selection.state === "matching" ||
          (needsHint && selection.state !== "pending_calibration")))) {
      throw new CommandError("conflict", "地图或定位状态已变化");
    }
    return selection.generation;
  }

  async function startHint(): Promise<void> {
    if (!canCalibrate) return;
    if (mappingEdits) {
      if (!snapshot.map_ref) return;
      // Pin the selection before picking. A map can be reactivated with the same reference.
      const owner = navigationScope.current;
      setNavigationBusy(true);
      try {
        const generation = await readPoseGeneration(snapshot.map_ref, true);
        if (owner !== navigationScope.current) return;
        setHintGeneration(generation);
      } catch (error) {
        if (owner === navigationScope.current) {
          const note = error instanceof CommandError && error.code === "conflict"
            ? "地图或定位状态已变化，请等待最新快照。" : "无法确认当前地图，请重试。";
          setFeedback({ refKey, severity: "warning", note });
        }
        return;
      } finally {
        if (owner === navigationScope.current) setNavigationBusy(false);
      }
    }
    setView("map");
    setDraft(null);
    setNavPick("hint");
    onStatusChange?.(false);
  }

  async function editMappingPose(
    kind: "map.calibrate" | "map.home",
    hint: MapGoal,
  ): Promise<void> {
    if (
      !(kind === "map.home" ? homeEdits : mappingEdits && canCalibrate) ||
      hint.pose === null ||
      snapshot.map_ref === null ||
      !connected ||
      navigationBusy ||
      routeActive
    )
      return;
    const owner = navigationScope.current;
    const id = newId();
    const label = kind === "map.home" ? "Home 坐标更新" : "定位提示";
    setNavigationBusy(true);
    setFeedback({ refKey, note: `正在提交${label}…`, severity: "progress", details: { operationKind: kind, operationId: id } });
    try {
      const generation = await readPoseGeneration(hint.map_ref, kind === "map.calibrate");
      if (owner !== navigationScope.current) return;
      if (kind === "map.calibrate" && generation !== hintGeneration)
        throw new CommandError("conflict", "地图选择已变化");
      let status: ResponsePayload["status"] = null;
      try {
        const body = { ...hint.map_ref, ...hint.pose, expected_generation: generation };
        const reply = kind === "map.home"
          ? await sendMapCommand(link, kind, id, { ...body, expected_home_revision: snapshot.home_revision })
          : await sendMapCommand(link, kind, id, body);
        status = reply.status;
      } catch (reason) {
        if (
          !(reason instanceof CommandError) ||
          (reason.code !== "timeout" && reason.code !== "operation_unknown")
        )
          throw reason;
      }
      while (
        owner === navigationScope.current &&
        (kind === "map.home" || status == null) &&
        !["succeeded", "failed", "needs_review"].includes(status ?? "")
      ) {
        await new Promise((resolve) => setTimeout(resolve, 1000));
        if (owner !== navigationScope.current) return;
        const reply = await link.request("operation.query", {
          operation_id: id,
          body: {},
        });
        if (!reply.ok || reply.operation_id !== id || reply.status == null)
          throw new CommandError("operation_unknown", "匹配结果未确认");
        status = reply.status;
      }
      if (owner === navigationScope.current) {
        if (kind === "map.calibrate" && status && status !== "failed" && status !== "needs_review") {
          setHintAccepted(true);
          setNavPick(null);
          setDraft(null);
          publishFeedbacks(previous => {
            const { [kind]: _submitted, ...rest } = previous ?? {};
            return rest;
          });
          return;
        }
        const result = operationFeedback(kind, label, id, status ?? null);
        setFeedback({ refKey, ...result, note: kind === "map.home" && status === "succeeded"
          ? "车端已保存 Home，坐标以新快照为准。" : result.title });
        if (status === "succeeded") setNavPick(null);
        setMapLoad((value) => value + 1);
      }
    } catch (reason) {
      if (owner === navigationScope.current) {
        const code = reason instanceof CommandError ? reason.code : undefined;
        const result = operationFeedback(kind, label, id, code && code !== "timeout" && code !== "operation_unknown" ? "failed" : "needs_review", code);
        if (kind === "map.calibrate" && code === "conflict") {
          setNavPick(null);
          setDraft(null);
          setFeedback({ refKey, ...result, note: "定位提示已失效，请在当前地图重新选择位置和朝向。" });
        } else setFeedback({ refKey, ...result, note: result.title });
      }
    } finally {
      if (owner === navigationScope.current) setNavigationBusy(false);
    }
  }

  function onHint(hint: PoseHint): void {
    if (mappingEdits && hint.pose !== null) {
      void editMappingPose("map.calibrate", {
        map_ref: hint.map_ref,
        pose: hint.pose,
      });
      return;
    }
    //Compatible: original mapping protocol has no manual calibration operation.
    setFeedback({
      refKey,
      note: `定位提示已设定（${describePose(hint.pose)}），未发送：车端未开放定位提示指令。`,
    });
    setNavPick(null);
  }

  const [mapDetailsTarget, setMapDetailsTarget] = useState<HTMLDivElement | null>(null);
  const [toolbarTarget, setToolbarTarget] = useState<HTMLDivElement | null>(
    null,
  );
  const icons = {
    manual: Gamepad2,
    navigation: Navigation,
    tasks: ListOrdered,
    mapping: MapIcon,
  };
  const cameraRecovery = snapshot.module_recovery?.modules.find(row => row.module_id.startsWith("camera_") && row.failure_id && row.phase !== "healthy" && row.phase !== "idle");
  const cameraFailure = snapshot.module_recovery?.modules.find(row => row.module_id.startsWith("camera_") && (row.phase === "exhausted" || row.phase === "cleanup_blocked"));
  const recoveryScopeKey = recoveryScope ?? `${robotId}:${snapshot.display_order?.epoch ?? 0}:${snapshot.module_recovery?.service_run_id ?? ""}`;
  const statusItems: ControlStatusItem[] = recoveryStatusItems(snapshot.module_recovery, recoveryScopeKey, onRecoveryLogs);
  if (availability !== "ready" && !updatingRaster && message) statusItems.push({ id: "map", source: "map", causeKey: availability === "waypoints_unavailable" ? "map:waypoints" : MAP_CAUSE, severity: availability === "loading" ? "progress" : availability === "raster_unavailable" || availability === "waypoints_unavailable" ? "error" : "warning", title: message, ...(availability === "missing_reference" ? { suggestion: "到地图管理新建或切换地图。" } : {}) });
  const promptForHint = needsHint && !hintAccepted;
  const localizationNotice = hintAccepted ? "定位提示已受理，等待车辆确认位置"
    : matching ? "正在自动匹配车辆位置"
    : promptForHint ? "自动匹配失败，请选择「校准车辆位置」，在地图上点选车辆位置，拖动设置车头朝向。"
    : null;
  if (localizationNotice) {
    statusItems.push({
      id: "localization", source: "navigation", causeKey: LOCALIZATION_CAUSE,
      severity: promptForHint ? "warning" : "progress",
      title: promptForHint ? "自动匹配失败，请到导航定位校准车辆位置" : localizationNotice,
      ...(promptForHint ? { suggestion: localizationNotice } : {}),
    });
  } else if (activeMap && (!snapshot.localized || snapshot.robot_pose == null)) {
    statusItems.push({ id: "localization", source: "navigation", causeKey: LOCALIZATION_CAUSE, severity: "warning", title: "等待车辆定位，可校准车辆位置" });
  }
  if (mode === "navigation" && !locating && !directNavigation && !(activeMap && readyToNavigate === true)) {
    const reason = snapshot.navigation_block_reason;
    const fromMap = reason === "map or localization unavailable" || reason === "map or localization generation changed";
    const mapQualification = fromMap || (!activeMap && reason == null && snapshot.navigation_ready !== false);
    statusItems.push({ id: "navigation-ready", source: "navigation", causeKey: fromMap ? LOCALIZATION_CAUSE : "navigation:ready", ...(mapQualification && !activeMap ? { derivedFrom: MAP_CAUSE } : {}), severity: "warning", title: navigationUnavailableMessage(reason) });
  }
  const mapFailure = snapshot.module_recovery?.modules.find(row => row.module_id === "mapping_runtime" && row.failure_id && row.phase !== "healthy" && row.phase !== "idle");
  if (mapFailure) {
    const root = `recovery:${mapFailure.root_cause_module ?? mapFailure.module_id}:${mapFailure.failure_id}`;
    for (const item of statusItems) if (item.id === "map" && availability === "raster_unavailable") item.derivedFrom = root;
  }
  for (const [kind, item] of Object.entries(feedbacks ?? {})) {
    if (item.refKey === refKey) statusItems.push({ id: kind, source: "navigation", causeKey: `${kind}:${item.details?.operationId ?? "feedback"}`, severity: item.severity ?? "info", title: item.note, ...(item.details ? { details: item.details } : {}), ...(item.suggestion ? { suggestion: item.suggestion } : {}) });
  }
  return (
    <ControlStatusProvider scope={statusScope} items={statusItems}>
    <TaskList
      snapshot={snapshot}
      link={link}
      showTaskExecution={!chassisPaused}
      onPickStart={() => { setView("map"); onStatusChange?.(false); }}
      workspace={workspace}
      map={map}
      unavailable={message}
      mapIssue={updatingRaster ? "updating_raster" : availability}
      mapCanvasProps={
        mode === "tasks"
          ? {
              mini: cameraOn && view === "video",
              toolbarTarget:
                cameraOn && view === "video" ? null : toolbarTarget,
              robot: displayedRobot,
              followPose: mappedRobot,
              home: displayedHome,
              robotDimensions: snapshot.vehicle_dimensions,
              showDetails: false,
              scanPoints: displayedScan,
            }
          : {
              toolbarTarget:
                cameraOn && view === "video" ? null : toolbarTarget,
              mini: cameraOn && view === "video",
              map,
              robot: displayedRobot,
              followPose: mappedRobot,
              home: displayedHome,
              robotDimensions: snapshot.vehicle_dimensions,
              detailsTarget: mapDetailsTarget,
              showDetails: mode === "mapping",
              scanPoints: displayedScan,
              interactionsEnabled: connected && activeMap,
              pickEnabled:
                mode === "navigation" && navPick !== null && activeMap &&
                (navPick !== "goal" || goalAvailable) && (navPick !== "hint" || canCalibrate),
              draft: mode === "navigation" && navPick !== null ? draft : null,
              onPick: (pose) => setDraft(pose, false),
              onPickHeading: (pose) => setDraft(pose),
              taskRoute: [],
              waypointMarkers: [],
              onAddWaypoint: () => {},
            }
      }
      renderWorkspace={(mapView, taskPanel, pickingBanner) => (
        <div
          ref={workspaceElement}
          className={ui.workspace}
          data-task-picking={mode === "tasks" && pickingBanner != null}
          data-mode={mode}
          data-nav-picking={mode === "navigation" && navPick !== null}
          data-primary={cameraOn ? view : "map"}
          data-camera={cameraOn}
        >
          <div className={ui.mapViewport}>
            {mapView}
            {cameraOn && view === "video" && (
              <div className={ui.swap}>
                <IconButton label="交换主次画面" onClick={() => setView("map")}>
                  <ArrowLeftRight />
                </IconButton>
              </div>
            )}
          </div>
          {cameraOn && (
            <div className={ui.videoViewport}>
              <VideoPanel
                link={link}
                live={active && connected}
                compact
                enabled
                scopeKey={recoveryScopeKey}
                blocked={!!cameraFailure}
                {...(cameraRecovery?.failure_id ? { recoveryCause: `recovery:${cameraRecovery.root_cause_module ?? cameraRecovery.module_id}:${cameraRecovery.failure_id}` } : {})}
              />
              {view === "map" && (
                <div className={ui.swap}>
                  <IconButton
                    label="交换主次画面"
                    onClick={() => setView("video")}
                  >
                    <ArrowLeftRight />
                  </IconButton>
                </div>
              )}
            </div>
          )}
          <div data-control-hud className={ui.hud}>
          <div className={ui.previewHead}>
            <span className={ui.viewName}>
              {view === "video" && cameraOn
                ? "前视摄像头"
                : occupancy ? "当前地图" : originPreview ? "雷达预览 · 车辆为原点" : "等待地图"}
            </span>
            {view !== "video" && occupancy && (
              <span className={ui.badge}>
                {snapshot.stale ? "非实时" : (snapshot.mapping_protocol_version ?? 0) >= 1 ? "自动保存" : "实时地图"}
              </span>
            )}
            <div className={ui.notice}>
              <ControlStatusOutlet workspaceRef={workspaceElement} compact />
            </div>
            {chassisNotice && (
              <span role="status" className="rounded-md bg-amber-wash px-2 py-1 text-xs">
                {chassisNotice}
              </span>
            )}
            <div className={ui.grow} />
            <Switch
              label="状态"
              checked={statusOpen}
              onChange={(open) => onStatusChange?.(open)}
            />
            <Switch
              label="摄像头"
              checked={cameraOn}
              disabled={!!cameraFailure || !connected}
              onChange={(next) => {
                setCameraOn(next);
                if (!next) setView("map");
              }}
            />
          </div>
          <div data-control-status-rail className={ui.statusRail}>
            <div
              className={ui.status}
              hidden={
                !statusOpen ||
                navPick !== null ||
                (mode === "tasks" && pickingBanner != null)
              }
            >
              <StatusOverlay
                onClose={() => onStatusChange?.(false)}
                snapshot={snapshot}
                port={link.vehicle}
                tab={statusTab}
                onTabChange={setStatusTab}
                performanceExpired={performanceExpired}
                visible={active && statusOpen}
              />
            </div>
          </div>
          {(!cameraOn || view === "map") && localOdometry && (
            <div className={ui.localInformation}>
              <LocalOdometryPanel odometry={localOdometry} />
            </div>
          )}
          {mode === "tasks" && pickingBanner}
          {mode === "navigation" && navPick !== null && (
            <PosePicker
              key={`pose:${refKey}:${navPick}`}
              snapshot={snapshot}
              map={pickMap}
              connected={connected}
              draft={
                snapshot.map_grid_id === undefined && !activeMap ? null : draft
              }
              onDraftChange={setDraft}
              orientationReady={selection.headingReady}
              pending={navigationBusy || routeActive || (navPick === "goal" && !goalAvailable) || (navPick === "hint" && !canCalibrate)}
              onRefresh={() => setMapLoad((n) => n + 1)}
              onGoal={onGoal}
              onHint={onHint}
              selectionMode={navPick}
              onCancel={() => {
                setNavPick(null);
                setDraft(null);
              }}
              {...(mappingEdits
                ? {
                    onHome: (goal: MapGoal) =>
                      void editMappingPose("map.home", goal),
                  }
                : {})}
            />
          )}
          <div
            ref={operationsElement}
            className={ui.operations}
            data-manual={mode === "manual"}
          >
            {chassisPaused && (
              <>
                <p className="mb-2 text-xs">
                  {!live ? "最后已知状态：导航任务因底盘串口异常暂停"
                    : snapshot.execution_status === "revoking" ? "正在暂停导航任务，目标已保留"
                    : snapshot.navigation_block_reason === "chassis_serial_disconnected" ? "导航任务已暂停，目标已保留"
                    : resumeBlocked ? navigationUnavailableMessage(snapshot.navigation_block_reason)
                    : "导航已就绪，等待手动继续任务"}
                </p>
                <TaskExecutionControls port={link.vehicle} compact resumeBlocked={resumeBlocked} />
              </>
            )}
            <div hidden={mode !== "manual"}>
              <DriveView
                robotId={robotId}
                link={link}
                snapshot={snapshot}
                active={active && mode === "manual"}
                compact
              />
            </div>
            <div hidden={mode !== "tasks"}>{taskPanel}</div>
            {mode === "navigation" && (
              <>
                <HomeControls
                  key={`home:${refKey}`}
                  snapshot={snapshot}
                  link={link}
                  homeMapAvailable={activeMap && homeEdits}
                  goalAvailable={goalAvailable && !routeActive && !navigationBusy}
                  localizationNotice={localizationNotice}
                  canCalibrate={canCalibrate}
                  onPickGoal={() => {
                    setView("map");
                    setDraft(null);
                    setNavPick("goal");
                    onStatusChange?.(false);
                  }}
                  onCalibrate={() => void startHint()}
                  {...(homeEdits
                    ? {
                        onEditHome: () => {
                          setView("map");
                          setDraft(null);
                          setNavPick("home");
                          onStatusChange?.(false);
                        },
                      }
                    : {})}
                  onRefresh={() => setMapLoad((n) => n + 1)}
                  {...(directNavigation
                    ? {
                        directNavigation: {
                          onReturnHome: () => void runNavigation("return_home"),
                          pending: navigationBusy || routeActive,
                        },
                      }
                    : {
                        navigationUnavailable: navigationUnavailableMessage(
                          snapshot.navigation_block_reason,
                        ),
                      })}
                />
              </>
            )}
            {mode === "mapping" && (
              <>
              <div ref={setMapDetailsTarget} className="mb-3 min-w-0" />
              <MapManager
                key={recoveryScopeKey}
                compact
                overlayTarget={workspaceElement.current}
                robotId={robotId}
                snapshot={snapshot}
                link={link}
              />
              </>
            )}
          </div>
          <section className={ui.bottomBar} aria-label="视图底部工具">
            <div className={ui.mapTools} ref={setToolbarTarget} />
            <nav className={ui.dock} aria-label="车辆场景">
              {MODES.map(([value, label]) => {
                const Icon = icons[value];
                return (
                  <button
                    type="button"
                    key={value}
                    aria-label={label}
                    aria-pressed={mode === value}
                    onClick={() => setMode(value)}
                  >
                    <Icon size={18} />
                    <span>{value === "navigation" ? "导航定位" : label}</span>
                  </button>
                );
              })}
            </nav>
            <div className={ui.legend} aria-label="地图图例">
              <div className={ui.legendItems}>
                {occupancy?.grid?.rasterVersion === 2 ? FIVE_STATE_PALETTE.map(({ kind, label, color }) => (
                  <span key={kind}><i data-kind={kind} style={{ backgroundColor: `rgb(${color.join(",")})` }} />{label}</span>
                )) : (
                  <>
                    {/* //Compatible: occupancy probabilities do not identify evidence classes. */}
                    <span><i style={{ backgroundColor: "#424449" }} />未知</span>
                    <span><i style={{ backgroundColor: "#d8d3cb" }} />空闲</span>
                    <span><i style={{ backgroundColor: "#aeaaa6" }} />占用概率</span>
                    <span><i style={{ backgroundColor: "#55575b" }} />占用</span>
                  </>
                )}
                <span className="border-t border-line pt-[3px]"><i data-kind="scan" />实时点·覆盖</span>
                <button
                  type="button"
                  aria-label="更多图层"
                  title="更多图层"
                  onClick={() =>
                    setFeedback({
                      refKey,
                      note: "暂未实现：线段拟合",
                    })
                  }
                >
                  ···
                </button>
              </div>
            </div>
          </section>
          </div>
        </div>
      )}
    />
    </ControlStatusProvider>
  );
}
