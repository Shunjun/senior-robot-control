import type { ModuleRecoverySnapshot, RecoveryModuleId, RecoveryPhase } from "../../api/protocol";

/** Display facts only; command eligibility and operation lifecycles stay with their owners. */
export interface ControlStatusItem {
  id: string;
  onActivate?: () => void;
  source: "recovery" | "map" | "navigation" | "task" | "video" | "mapping";
  severity: "error" | "warning" | "progress" | "info";
  causeKey: string;
  derivedFrom?: string;
  title: string;
  suggestion?: string;
  foreground?: boolean;
  related?: readonly ControlStatusItem[];
  details?: {
    errorCode?: string;
    status?: string;
    operationKind?: string;
    operationId?: string;
  };
}

const priority = { error: 0, warning: 1, progress: 2, info: 3 };
const sourceOrder = { recovery: -1, map: 0, navigation: 1, task: 2, video: 3, mapping: 4 };

/** Merge only explicit cause identities, never matching error text or error codes. */
export function selectControlStatus(items: readonly ControlStatusItem[]): ControlStatusItem[] {
  const roots = new Set(items.filter(item => !item.derivedFrom).map(item => item.causeKey));
  const groups = new Map<string, ControlStatusItem>();
  for (const item of [...items].sort((a, b) => priority[a.severity] - priority[b.severity] || Number(Boolean(b.foreground)) - Number(Boolean(a.foreground)) || Number(Boolean(b.details?.operationKind)) - Number(Boolean(a.details?.operationKind)) || sourceOrder[a.source] - sourceOrder[b.source] || a.causeKey.localeCompare(b.causeKey) || a.id.localeCompare(b.id))) {
    if (item.derivedFrom && roots.has(item.derivedFrom)) continue;
    const existing = groups.get(item.causeKey);
    if (!existing) groups.set(item.causeKey, item);
    else if (item.title !== existing.title || JSON.stringify(item.details) !== JSON.stringify(existing.details)) {
      groups.set(item.causeKey, { ...existing, related: [...(existing.related ?? []), item] });
    }
  }
  return [...groups.values()];
}

export const MAP_CAUSE = "map:availability";
export const LOCALIZATION_CAUSE = "map:localization";
export type ControlFeedback = Pick<ControlStatusItem, "title" | "severity" | "details" | "suggestion">;

/** Only known protocol codes are projected; unknown exceptions are never stringified. */
export function operationFeedback(kind: string, label: string, id: string, status: string | null, errorCode?: string): ControlFeedback {
  const uncertain = status === null || status === "needs_review" || errorCode === "timeout" || errorCode === "operation_unknown";
  const failed = !uncertain && (status === "failed" || errorCode !== undefined);
  const known: Record<string, string> = { unavailable: kind === "map.create" ? "车端建图暂不可用" : "车端服务暂不可用", forbidden: "权限不足", conflict: "车端版本已变化", validation: "请求未通过校验" };
  return {
    severity: failed ? "error" : uncertain ? "warning" : status === "succeeded" ? "info" : "progress",
    title: failed ? `${label}失败${errorCode && known[errorCode] ? `：${known[errorCode]}` : "。"}` : uncertain ? `${label}结果未确认，需要核查。` : status === "succeeded" ? `${label}已完成。` : `${label}${status === "accepted" ? "已受理，等待车端处理…" : "正在处理…"}`,
    ...(uncertain ? { suggestion: "请查询已有操作结果，控制台不会自动重新发送变更指令。" } : {}),
    details: { operationKind: kind, operationId: id, ...(status ? { status } : {}), ...(errorCode && Object.hasOwn(known, errorCode) || errorCode === "timeout" || errorCode === "operation_unknown" ? { errorCode } : {}) },
  };
}

export const moduleLabel: Record<RecoveryModuleId, string> = {
  chassis_driver:'底盘驱动', lidar_driver:'雷达驱动', camera_capture:'相机采集', camera_jpeg:'相机JPEG', camera_depth_compressed:'相机深度压缩', motion_receiver:'运动接收桥', sensor_receiver:'传感接收桥', motion_stack:'运动服务', adapter:'适配器', mapping_runtime:'地图运行时',
};
export const phaseLabel: Record<RecoveryPhase, string> = {
  idle:'待机', starting:'正在启动', healthy:'正常', waiting:'等待依赖', backoff:'退避重试', failed:'失败', exhausted:'重试已耗尽', cleanup_blocked:'清理阻塞',
};
export interface RecoveryTarget { scope: string; moduleId: RecoveryModuleId; failureId: string | null }
export function recoveryStatusItems(snapshot: ModuleRecoverySnapshot | undefined, scope: string, navigate: ((target: RecoveryTarget) => void) | undefined): ControlStatusItem[] {
  return (snapshot?.modules ?? []).filter(row => row.phase !== 'healthy' && row.phase !== 'idle').map(row => ({
    id:`recovery-${row.module_id}`, source:'recovery', severity:row.phase === 'exhausted' || row.phase === 'failed' || row.phase === 'cleanup_blocked' ? 'error' : 'warning',
    causeKey:`recovery:${row.root_cause_module ?? row.module_id}:${row.failure_id ?? row.module_id}`,
    ...(row.root_cause_module && row.root_cause_module !== row.module_id && row.failure_id ? {derivedFrom:`recovery:${row.root_cause_module}:${row.failure_id}`} : {}),
    title:`${moduleLabel[row.root_cause_module ?? row.module_id]}：${phaseLabel[row.phase]} · 查看日志`,
    ...(navigate ? {onActivate:() => navigate({scope, moduleId:row.root_cause_module ?? row.module_id, failureId:row.failure_id})} : {}),
  }));
}
