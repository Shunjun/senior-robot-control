import { act, cleanup, fireEvent, render, screen, waitFor } from "@testing-library/react";
import { createRef, StrictMode, useRef } from "react";
import { afterEach, expect, it } from "vitest";
import { ControlStatusOutlet, ControlStatusProvider, useControlFeedback, useControlStatusSource } from "./ControlStatusRegion";
import { selectControlStatus, type ControlStatusItem } from "./controlStatus";

afterEach(cleanup);
const failure: ControlStatusItem = { id: "create", source: "mapping", causeKey: "map.create:one", severity: "error", title: "新建地图失败", details: { errorCode: "unavailable", operationId: "one" } };
const missing: ControlStatusItem = { id: "missing", source: "map", causeKey: "map:availability", severity: "warning", title: "没有当前地图" };
function Source({ items }: { items: readonly ControlStatusItem[] }) { useControlStatusSource("mapping", items); return null; }
function DeferredFeedback({ pending }: { pending: Promise<string> }) {
  const [title, setTitle] = useControlFeedback<string | null>(null, []);
  useControlStatusSource("task", title ? [{ id: "task", source: "task", causeKey: "task:save", severity: "error", title }] : []);
  return <button onClick={() => void pending.then(setTitle)}>开始保存</button>;
}
interface HarnessProps { scope: { mode: string; active: boolean }; items?: readonly ControlStatusItem[]; pending?: Promise<string> }
function Harness({ scope, items = [], pending }: HarnessProps) {
  const workspace = useRef<HTMLDivElement>(null);
  return <ControlStatusProvider scope={scope} items={[]}><div ref={workspace}><ControlStatusOutlet workspaceRef={workspace} /><Source items={items} />{pending && <DeferredFeedback pending={pending} />}</div></ControlStatusProvider>;
}

it("merges only explicit causes and preserves independent actions with the same error code", () => {
  const items = selectControlStatus([missing, { ...missing, id: "pose", causeKey: "position", derivedFrom: "map:availability", title: "派生位置" }, failure, { ...failure, id: "activate", causeKey: "map.activate:two", title: "切换地图失败" }, { ...missing, id: "duplicate", title: "地图编辑锁定" }]);
  expect(items.map(item => item.title)).toEqual(["切换地图失败", "新建地图失败", "地图编辑锁定"]);
  expect(items[2]?.related?.map(item => item.title)).toEqual(["没有当前地图"]);
});

it("keeps one announcement unchanged through polling, expansion, and lower priority updates", async () => {
  const scope = { mode: "mapping", active: true };
  const { rerender } = render(<Harness scope={scope} items={[missing]} />);
  await screen.findByRole("status");
  rerender(<Harness scope={scope} items={[failure, missing]} />);
  const live = await screen.findByRole("alert");
  const spoken = live.firstChild;
  fireEvent.click(screen.getByRole("region", { name: "控制页状态" }).querySelector("summary")!);
  rerender(<Harness scope={scope} items={[{ ...failure }, missing, { ...missing, id: "other", causeKey: "other", title: "其他提示" }]} />);
  await waitFor(() => expect(screen.getByRole("region", { name: "控制页状态" }).querySelector("summary")?.textContent).toContain("另 2 项"));
  expect(screen.getAllByRole("alert")).toHaveLength(1);
  expect(live.firstChild).toBe(spoken);
  expect(live.textContent).toBe("新建地图失败");
  expect(screen.getByRole("region", { name: "控制页状态" }).querySelectorAll('[role="alert"], [role="status"]')).toHaveLength(0);
  rerender(<Harness scope={scope} items={[missing]} />);
  expect(document.body.textContent).not.toContain("新建地图失败");
});

it("retires old feedback and refuses a late save result after owner change without remounting controls", async () => {
  let finish!: (value: string) => void;
  const pending = new Promise<string>(resolve => { finish = resolve; });
  const { rerender } = render(<Harness scope={{ mode: "tasks", active: true }} pending={pending} />);
  const control = screen.getByRole("button", { name: "开始保存" });
  fireEvent.click(control);
  rerender(<Harness scope={{ mode: "tasks", active: true }} pending={pending} />);
  await act(async () => finish("旧车辆保存失败"));
  expect(screen.queryByText("旧车辆保存失败")).toBeNull();
  expect(screen.getByRole("button", { name: "开始保存" })).toBe(control);
});

it("projects only whitelisted details and clears the live text on scope deactivation", async () => {
  const item = { ...failure, details: { ...failure.details, raw: "Authorization secret SDP" } };
  const root = createRef<HTMLDivElement>();
  const view = (active: boolean) => <StrictMode><ControlStatusProvider scope={{ mode: "mapping", active }} items={[item]}><div ref={root}><ControlStatusOutlet workspaceRef={root} /></div></ControlStatusProvider></StrictMode>;
  const { rerender } = render(view(true));
  await screen.findByRole("alert");
  fireEvent.click(screen.getByRole("region", { name: "控制页状态" }).querySelector("summary")!);
  expect(document.body.textContent).toContain("unavailable");
  expect(document.body.textContent).not.toContain("Authorization");
  rerender(view(false));
  expect(screen.queryByRole("region", { name: "控制页状态" })).toBeNull();
  expect(document.querySelector('[data-control-status-outlet] [role="status"]')?.textContent).toBe("");
});

it('uses only explicit recovery identities and control errors only open scoped logs', async () => {
  const { recoveryStatusItems } = await import('./controlStatus');
  const { ControlStatusRegion } = await import('./ControlStatusRegion');
  const row: import('../../api/protocol').ModuleRecoveryState = {module_id:'lidar_driver',phase:'exhausted',retries_used:3,retry_limit:3,owner_epoch:1,state_revision:4,failure_id:'f1',root_cause_module:'lidar_driver',last_error_at:1,reason:'missing',can_restart:true,restart_block_reason:null};
  const targets: import('./controlStatus').RecoveryTarget[] = [];
  const items = recoveryStatusItems({service_run_id:'r1',capability:'module.recovery.v1',modules:[row,{...row,module_id:'mapping_runtime',root_cause_module:'lidar_driver'}]}, 'robot:3:r1', target=>targets.push(target));
  const derived: ControlStatusItem = {id:'video',source:'video',severity:'error',title:'derived video',causeKey:'video:stream',derivedFrom:'recovery:lidar_driver:f1'};
  const otherFailure = {...derived,id:'other-video',title:'different failure',causeKey:'video:other',derivedFrom:'recovery:lidar_driver:f2'};
  const selected = selectControlStatus([...items, derived, otherFailure, {...missing,title:'missing'}]);
  expect(selected).toHaveLength(3);
  expect(selected.some(item=>item.id==='video')).toBe(false);
  expect(selected.some(item=>item.id==='other-video')).toBe(true);
  render(<ControlStatusRegion items={selected}/>);
  fireEvent.click(screen.getByRole('button',{name:/雷达驱动.*查看日志/}));
  expect(targets).toEqual([{scope:'robot:3:r1',moduleId:'lidar_driver',failureId:'f1'}]);
  expect(screen.queryByRole('button',{name:/重启/})).toBeNull();
  expect(screen.getAllByText('missing').length).toBeGreaterThan(0);
});
