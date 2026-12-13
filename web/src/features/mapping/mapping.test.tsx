import { runtime, testPort, testRequest } from "../../api/vehicleState.testUtils";
import { act, cleanup, fireEvent, render, screen, waitFor, within } from "@testing-library/react";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";

import type { RobotLink } from "../../api/client";
import type { LinkStatus, RobotSnapshot } from "../../api/protocol";
import { MapManager } from "./MapManager";
import { MapCatalogController } from "./MapCatalogController";
import { sendMapCommand } from "../../api/mapping";
import { ControlStatusOutlet, ControlStatusProvider } from "../devices/ControlStatusRegion";
import { createRef } from "react";

afterEach(cleanup);
beforeEach(() => vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockReturnValue(null));

it("refuses the new clear request when the connected car has not declared its capability", async () => {
  const { link, requests } = fakeLink();
  await expect(sendMapCommand({ ...link, vehicle: testPort() }, "map.clear", "clear", {
    map_id: "same-id", reference_revision: 0, expected_generation: 7,
  })).rejects.toMatchObject({ code: "unavailable" });
  expect(requests).not.toHaveBeenCalled();
});

it("clears only the current map through its real callback, preserves identity, and cancels without writes", async () => {
  const { link } = fakeLink();
  const port = testPort();
  port.update(runtime({ sequence: 2, capabilities: ["runtime.v1", "map.clear.v1"] }), true);
  const ref = { map_id: "same-id", reference_revision: 0 };
  let data = { robot_id: "robot-alpha", entries: [{ map_ref: ref, name: "保留名称", saved_at: 1000 as number | null,
    checkpoint_id: "old" as string | null, home_id: null, version: 1 }], selection: { map_ref: ref, generation: 7, state: "ready" }, runtime_available: true, phase: "saving" };
  const request = vi.fn(async (type: string, payload: unknown) => {
    if (type === "map.catalog") return { ok: true, data };
    const operation = payload as { operation_id: string; body: unknown };
    expect(type).toBe("map.clear");
    expect(operation.body).toEqual({ ...ref, expected_generation: 7 });
    data = { ...data, entries: [{ ...data.entries[0]!, checkpoint_id: null, saved_at: null, version: 2 }],
      selection: { ...data.selection, generation: 8, state: "matching" } };
    return { ok: true, operation_id: operation.operation_id, status: "succeeded" };
  });
  link.request = testRequest(request);
  const currentLink = { ...link, vehicle: port };
  const { rerender } = render(<MapCatalogController robotId="robot-alpha" link={currentLink} live />);
  const clear = await screen.findByRole("button", { name: "清空当前地图" });
  expect(screen.queryByText("正在保存最新地图")).toBeNull();
  fireEvent.click(clear);
  expect(screen.getByRole("alertdialog", { name: "清空当前地图确认" })).toBeTruthy();
  fireEvent.click(screen.getByRole("button", { name: "取消" }));
  expect(request.mock.calls.filter(([type]) => type === "map.clear")).toHaveLength(0);
  fireEvent.click(screen.getByRole("button", { name: "清空当前地图" }));
  fireEvent.click(screen.getByRole("button", { name: "确认清空并重新建图" }));
  await waitFor(() => expect(screen.queryByRole("alertdialog")).toBeNull());
  expect(request.mock.calls.filter(([type]) => type === "map.clear")).toHaveLength(1);
  expect(screen.getByRole("group", { name: "保留名称地图" })).toBeTruthy();
  expect(screen.getByText(/same-id/)).toBeTruthy();
  rerender(<MapCatalogController robotId="robot-alpha" link={currentLink} live={false} />);
  expect(screen.queryByRole("button", { name: "清空当前地图" })).toBeNull();
});

it("hides new clear on an old car and disables it using existing busy state", async () => {
  const { link } = fakeLink();
  const port = testPort();
  link.request = testRequest(async () => ({ ok: true, data: { robot_id: "robot-alpha", entries: [{
    map_ref: { map_id: "a", reference_revision: 0 }, name: "A", saved_at: null, checkpoint_id: null, home_id: null, version: 1,
  }], selection: { map_ref: { map_id: "a", reference_revision: 0 }, generation: 1, state: "matching" }, runtime_available: true, phase: "loading" } }));
  render(<MapCatalogController robotId="robot-alpha" link={{ ...link, vehicle: port }} live />);
  await screen.findByRole("group", { name: "A地图" });
  expect(screen.queryByRole("button", { name: "清空当前地图" })).toBeNull();
  act(() => port.update(runtime({ sequence: 2, capabilities: ["map.clear.v1"] }), true));
  expect(screen.getByRole("button", { name: "清空当前地图" })).toHaveProperty("disabled", true);
});

it("retains failures from distinct catalog actions even when their error code is the same", async () => {
  const { link } = fakeLink();
  link.request = testRequest(vi.fn(async (type: string) => type === "map.catalog" ? { ok: true, data: { robot_id: "robot-alpha", entries: [{ map_ref: { map_id: "saved", reference_revision: 1 }, name: "已保存地图", saved_at: 1000, checkpoint_id: null, home_id: null, version: 1 }], selection: { map_ref: null, generation: 0, state: "none" }, runtime_available: true, phase: "mapping" } } : { ok: false, error: "unavailable", status: null }));
  render(<MapCatalogController robotId="robot-alpha" link={link} live />);
  fireEvent.click(await screen.findByRole("button", { name: "＋ 新建地图" }));
  fireEvent.change(screen.getByLabelText("新地图名称"), { target: { value: "地图" } });
  fireEvent.click(screen.getByRole("button", { name: "新建并开始建图" }));
  await waitFor(() => expect(screen.getByRole("alert").textContent).toContain("新建地图失败"));
  fireEvent.click(screen.getByRole("button", { name: "取消" }));
  fireEvent.click(screen.getByRole("button", { name: "切换" }));
  await waitFor(() => expect(screen.getByRole("region", { name: "控制页状态" }).querySelectorAll("article")).toHaveLength(2));
  expect(screen.getByRole("region", { name: "控制页状态" }).textContent).toContain("新建地图失败");
  expect(screen.getByRole("region", { name: "控制页状态" }).textContent).toContain("切换地图失败");
});

it("keeps catalog-read failure separate from create failure and restores only catalog eligibility", async () => {
  const { link } = fakeLink();
  let readFails = false;
  link.request = testRequest(vi.fn(async (type: string) => {
    if (type === "map.catalog") return readFails ? { ok: false, error: "unavailable" } : { ok: true, data: { robot_id: "robot-alpha", entries: [], selection: { map_ref: null, generation: 0, state: "none" }, runtime_available: true, phase: "mapping" } };
    return { ok: false, error: "unavailable", status: null };
  }));
  render(<MapCatalogController robotId="robot-alpha" link={link} live />);
  fireEvent.click(await screen.findByRole("button", { name: "＋ 新建地图" }));
  fireEvent.change(screen.getByLabelText("新地图名称"), { target: { value: "地图" } });
  fireEvent.click(screen.getByRole("button", { name: "新建并开始建图" }));
  await waitFor(() => expect(screen.getByRole("alert").textContent).toContain("新建地图失败"));
  fireEvent.click(screen.getByRole("button", { name: "取消" }));
  readFails = true;
  fireEvent.click(screen.getByRole("button", { name: "刷新地图目录" }));
  await waitFor(() => expect(screen.getByRole("region", { name: "控制页状态" }).querySelectorAll("article")).toHaveLength(2));
  expect(screen.getByRole("button", { name: "＋ 新建地图" })).toHaveProperty("disabled", true);
  readFails = false;
  fireEvent.click(screen.getByRole("button", { name: "刷新地图目录" }));
  await waitFor(() => expect(screen.getByRole("region", { name: "控制页状态" }).querySelectorAll("article")).toHaveLength(1));
  expect(screen.getByRole("button", { name: "＋ 新建地图" })).toHaveProperty("disabled", false);
  expect(screen.getByRole("alert").textContent).toContain("新建地图失败");
});

it("recovers the existing map-package operation by query under a new connection owner", async () => {
  const { link, requests } = fakeLink();
  requests.mockResolvedValueOnce({ request_type: "map.export", ok: true, operation_id: "pending-export", status: "running" })
    .mockResolvedValueOnce({ request_type: "operation.query", ok: true, operation_id: "pending-export", status: "succeeded" });
  const root = createRef<HTMLDivElement>();
  const view = (scope: { mode: string; active: boolean }) => <ControlStatusProvider scope={scope} items={[]}><div ref={root}><ControlStatusOutlet workspaceRef={root} /><MapManager robotId="robot-alpha" snapshot={snapshot()} link={link} /></div></ControlStatusProvider>;
  const { rerender } = render(view({ mode: "mapping", active: true }));
  fireEvent.click(screen.getByRole("button", { name: "导出地图包" }));
  fireEvent.change(screen.getByLabelText("地图包名称"), { target: { value: "backup.zip" } });
  fireEvent.click(within(screen.getByRole("dialog")).getByRole("button", { name: "导出地图包" }));
  await waitFor(() => expect(requests).toHaveBeenCalledTimes(1));
  rerender(view({ mode: "mapping", active: true }));
  await waitFor(() => expect(screen.getByRole("region", { name: "控制页状态" }).textContent).toContain("导出地图包已完成"));
  expect(requests.mock.calls.map(([type]) => type)).toEqual(["map.export", "operation.query"]);
});

it("keeps one failed-create outlet inside a short-screen native map dialog and returns it on close", async () => {
  const media = { matches: true, addEventListener() {}, removeEventListener() {} };
  vi.stubGlobal("matchMedia", () => media);
  try {
    const { ControlSurface } = await import("../devices/ControlSurface");
    const { link } = fakeLink();
    const request = vi.fn(async (type: string) => type === "map.catalog" ? { ok: true, data: { robot_id: "robot-alpha", entries: [{ map_ref: { map_id: "saved", reference_revision: 1 }, name: "已保存地图", saved_at: 1000, checkpoint_id: null, home_id: null, version: 1 }], selection: { map_ref: null, generation: 0, state: "none" }, runtime_available: true, phase: "mapping" } } : { ok: false, error: "unavailable", status: null });
    link.request = testRequest(request);
    render(<ControlSurface robotId="robot-alpha" link={link} snapshot={snapshot({ mapping_protocol_version: 1 })} />);
    fireEvent.click(screen.getByRole("button", { name: "地图管理" }));
    fireEvent.click(await screen.findByRole("button", { name: "切换" }));
    await waitFor(() => expect(screen.getByRole("alert").textContent).toContain("切换地图失败"));
    fireEvent.click(screen.getByRole("button", { name: "＋ 新建地图" }));
    const dialog = screen.getByRole("dialog", { name: "新建地图" });
    fireEvent.change(within(dialog).getByLabelText("新地图名称"), { target: { value: "保留名称" } });
    fireEvent.click(within(dialog).getByRole("button", { name: "新建并开始建图" }));
    await waitFor(() => expect(within(dialog).getByRole("region", { name: "控制页状态" }).querySelector("summary")?.textContent).toContain("新建地图失败"));
    expect(document.querySelectorAll('[aria-label="控制页状态"]')).toHaveLength(1);
    const description = document.getElementById(dialog.getAttribute("aria-describedby")!);
    expect(description?.textContent?.match(/新建地图失败/g)).toHaveLength(1);
    expect(within(dialog).getByLabelText("新地图名称")).toHaveProperty("value", "保留名称");
    expect(request.mock.calls.filter(([type]) => type === "map.create")).toHaveLength(1);
    fireEvent.click(within(dialog).getByRole("button", { name: "取消" }));
    await waitFor(() => expect(document.querySelector(".workspace-workspace [data-control-hud] .workspace-preview-head [data-control-status-outlet]")).not.toBeNull());
  } finally { vi.unstubAllGlobals(); }
});

it.each(["succeeded", "needs_review"])("keeps accepted/running distinct from %s without replaying create", async (terminal) => {
  const { link } = fakeLink();
  let queries = 0;
  const request = vi.fn(async (type: string, payload: unknown) => {
    if (type === "map.catalog") return { ok: true, data: { robot_id: "robot-alpha", entries: [], selection: { map_ref: null, generation: 0, state: "none" }, runtime_available: true, phase: "mapping" } };
    const { operation_id } = payload as { operation_id: string };
    return { ok: true, operation_id, status: type === "map.create" ? "accepted" : ++queries === 1 ? "running" : terminal };
  });
  link.request = testRequest(request);
  render(<MapCatalogController robotId="robot-alpha" link={link} live />);
  fireEvent.click(await screen.findByRole("button", { name: "＋ 新建地图" }));
  fireEvent.change(screen.getByLabelText("新地图名称"), { target: { value: "地图" } });
  fireEvent.click(screen.getByRole("button", { name: "新建并开始建图" }));
  const summary = () => screen.getByRole("region", { name: "控制页状态" }).querySelector("summary")!.textContent;
  await waitFor(() => expect(summary()).toContain("已受理"));
  expect(summary()).not.toContain("已完成");
  await waitFor(() => expect(summary()).toContain("正在处理"), { timeout: 1600 });
  await waitFor(() => expect(summary()).toContain(terminal === "succeeded" ? "已完成" : "结果未确认"), { timeout: 1600 });
  expect(request.mock.calls.filter(([type]) => type === "map.create")).toHaveLength(1);
  expect(request.mock.calls.filter(([type]) => type === "operation.query")).toHaveLength(2);
  if (terminal === "needs_review") {
    await new Promise(resolve => setTimeout(resolve, 1100));
    expect(request.mock.calls.filter(([type]) => type === "map.create")).toHaveLength(1);
    expect(request.mock.calls.filter(([type]) => type === "operation.query")).toHaveLength(2);
  }
});

it.each(["unavailable", "failed-query"])("reports new-map %s as a terminal failure and preserves input", async (outcome) => {
  const { link } = fakeLink();
  const request = vi.fn(async (type: string, payload: unknown) => {
    if (type === "map.catalog") return { ok: true, data: { robot_id: "robot-alpha", entries: [], selection: { map_ref: null, generation: 0, state: "none" }, runtime_available: true, phase: "idle" } };
    const { operation_id } = payload as { operation_id: string };
    if (type === "map.create") return outcome === "unavailable" ? { ok: false, error: "unavailable", status: null } : { ok: true, operation_id, status: "accepted" };
    return { ok: true, operation_id, status: "failed" };
  });
  link.request = testRequest(request);
  render(<MapCatalogController robotId="robot-alpha" link={link} live />);
  fireEvent.click(await screen.findByRole("button", { name: "＋ 新建地图" }));
  fireEvent.change(screen.getByLabelText("新地图名称"), { target: { value: "保留地图名称" } });
  fireEvent.click(screen.getByRole("button", { name: "新建并开始建图" }));
  await waitFor(() => expect(screen.getByRole("region", { name: "控制页状态" }).querySelector("summary")?.textContent).toMatch(/新建地图失败/), { timeout: 2500 });
  expect(screen.getAllByRole("region", { name: "控制页状态" })).toHaveLength(1);
  expect((screen.getByLabelText("新地图名称") as HTMLInputElement).value).toBe("保留地图名称");
  expect(screen.queryByText("正在处理地图操作…")).toBeNull();
  expect(request.mock.calls.filter(([type]) => type === "map.create")).toHaveLength(1);
});

function snapshot(overrides: Partial<RobotSnapshot> = {}): RobotSnapshot {
  return {
    robot_id: "robot-alpha",
    connected: true,
    localized: true,
    map_ref: { map_id: "map-1", reference_revision: 2 },
    home: null,
    task_revision: 7,
    runnable_task_ids: [],
    execution_status: "idle",
    collected_at: 1,
    stale: false,
    last_synced_at: 1,
    home_revision: 0,
    ...overrides,
  };
}

function fakeLink() {
  let status: ((value: LinkStatus) => void) | null = null;
  const requests = vi.fn(async (_type: string, payload: unknown) => ({
    request_type: "map.clear", ok: true,
    operation_id: (payload as { operation_id: string }).operation_id, status: "succeeded",
  }));
  const link: RobotLink = {
    connect: async () => undefined,
    disconnect: () => undefined,
    request: testRequest(requests),
    subscribe: () => () => undefined,
    subscribeStatus: (listener) => {
      status = listener;
      return () => undefined;
    },
  };
  return { link, requests, open: () => status?.({ state: "open", robotId: "robot-alpha", closeCode: null }) };
}

describe("map lifecycle", () => {
  it("test_clear_requires_named_robot_confirmation", async () => {
    const { link, requests } = fakeLink();
    const port = testPort();
    render(<MapManager robotId="robot-alpha" snapshot={snapshot({ stale: true, connected: false })} link={{ ...link, vehicle: port }} />);
    fireEvent.click(screen.getByRole("button", { name: "清除地图" }));
    expect(requests).not.toHaveBeenCalled();
    fireEvent.change(screen.getByLabelText("输入机器人编号确认"), { target: { value: "robot-alpha" } });
    fireEvent.click(screen.getByRole("button", { name: "清除地图" }));
    await waitFor(() => expect(requests).toHaveBeenCalledWith("map.clear", expect.any(Object)));
  });

  it("test_import_waits_for_localization", () => {
    const { link } = fakeLink();
    render(<MapManager robotId="robot-alpha" snapshot={snapshot({ localized: false })} link={link} />);
    fireEvent.click(screen.getByRole("button", { name: "导入地图包" }));
    expect((within(screen.getByRole("dialog", { name: "导入地图包" })).getByRole("button", { name: "导入地图包" }) as HTMLButtonElement).disabled).toBe(true);
    expect(screen.getByText(/完成定位后才可导入/)).toBeTruthy();
  });

  it("test_inflight_operation_recovered_after_reconnect", async () => {
    const { link, requests, open } = fakeLink();
    (requests as ReturnType<typeof vi.fn>)
      .mockResolvedValueOnce({
        request_type: "map.export",
        ok: true,
        operation_id: "op-export",
        status: "running",
      })
      .mockResolvedValueOnce({
        request_type: "operation.query",
        ok: true,
        operation_id: "op-export",
        status: "succeeded",
      });
    render(<MapManager robotId="robot-alpha" snapshot={snapshot()} link={link} />);
    fireEvent.click(screen.getByRole("button", { name: "导出地图包" }));
    fireEvent.change(screen.getByLabelText("地图包名称"), { target: { value: "backup.zip" } });
    fireEvent.click(within(screen.getByRole("dialog", { name: "导出地图包" })).getByRole("button", { name: "导出地图包" }));
    await waitFor(() => expect(requests).toHaveBeenCalledTimes(1));
    open();
    await waitFor(() =>
      expect(requests).toHaveBeenLastCalledWith("operation.query", {
        operation_id: "op-export",
        body: {},
      }),
    );
  });
});

it("uses the live catalog for lifecycle operations and discards replies from the previous robot", async () => {
  const { ControlSurface } = await import("../devices/ControlSurface");
  const ref = (map_id: string) => ({ map_id, reference_revision: 1 });
  const row = (map_id: string, name: string) => ({ map_ref: ref(map_id), name,
    checkpoint_id: "a".repeat(32), home_id: `home-${map_id}`, version: 1, saved_at: 1000 });
  let data = { robot_id: "robot-alpha", entries: [row("a", "仓库"), row("b", "院子")],
    selection: { map_ref: ref("a"), generation: 7, state: "ready" },
    runtime_available: true, phase: "mapping" };
  let delayed: ((value: unknown) => void) | undefined;
  let delayNext = false;
  const request = vi.fn(async (type: string, payload: unknown): Promise<unknown> => {
    if (type === "map.catalog") {
      if (delayNext) { delayNext = false; return new Promise(resolve => { delayed = resolve; }); }
      return { request_type: type, ok: true, data };
    }
    const body = payload as { operation_id: string; body: { name?: string; map_id?: string; expected_generation: number } };
    if (type === "map.create") {
      expect(body.body.expected_generation).toBe(7);
      data = { ...data, entries: [...data.entries, row("c", body.body.name!)],
        selection: { map_ref: ref("c"), generation: 8, state: "ready" } };
    } else if (type === "map.activate" && data.selection.generation === 8) {
      expect(body.body).toEqual({ ...ref("b"), expected_generation: 8 });
      data = { ...data, selection: { map_ref: ref("b"), generation: 9, state: "matching" }, phase: "matching" };
    } else if (type === "map.activate") {
      expect(body.body).toEqual({ ...ref("a"), expected_generation: 9 });
      data = { ...data, selection: { map_ref: ref("a"), generation: 10, state: "pending_calibration" }, phase: "pending_calibration" };
    } else if (type === "map.delete") {
      expect(body.body).toEqual({ ...ref("b"), expected_generation: 10 });
      data = { ...data, entries: data.entries.filter(entry => entry.map_ref.map_id !== "b") };
    } else throw new Error("No map raster in this fixture");
    return { request_type: type, ok: true, operation_id: body.operation_id, status: "succeeded" };
  });
  const { link } = fakeLink();
  link.request = testRequest(request);
  const { rerender } = render(<ControlSurface robotId="robot-alpha" snapshot={snapshot({ mapping_protocol_version: 1 })} link={link} />);
  fireEvent.click(screen.getByRole("button", { name: "地图管理" }));
  await screen.findByText("仓库");
  fireEvent.click(screen.getByRole("button", { name: "＋ 新建地图" }));
  fireEvent.change(screen.getByLabelText("新地图名称"), { target: { value: "车间" } });
  fireEvent.click(screen.getByRole("button", { name: "新建并开始建图" }));
  await screen.findByText("车间");
  const { within, act } = await import("@testing-library/react");
  fireEvent.click(within(screen.getByRole("group", { name: "院子地图" })).getByRole("button", { name: "切换" }));
  await screen.findByText("正在自动匹配车辆位置");
  expect(screen.getByRole("button", { name: "＋ 新建地图" })).toHaveProperty("disabled", true);
  fireEvent.click(within(screen.getByRole("group", { name: "仓库地图" })).getByRole("button", { name: "切换" }));
  await screen.findByText("等待校准车辆位置");
  expect(screen.getByLabelText("控制页状态").textContent).toMatch(/导航定位.*车辆位置.*朝向/);
  fireEvent.click(within(screen.getByRole("group", { name: "院子地图" })).getByRole("button", { name: "删除" }));
  fireEvent.click(screen.getByRole("button", { name: "确认删除" }));
  await waitFor(() => expect(screen.queryByText("院子")).toBeNull());
  delayNext = true;
  fireEvent.click(screen.getByRole("button", { name: "刷新地图目录" }));
  await waitFor(() => expect(delayed).toBeDefined());
  const { link: other } = fakeLink();
  other.request = testRequest(vi.fn(async () => ({ ok: true, request_type: "map.catalog", data: {
    ...data, robot_id: "robot-beta", entries: [row("d", "乙车地图")],
    selection: { map_ref: ref("d"), generation: 1, state: "ready" },
  } })));
  rerender(<ControlSurface robotId="robot-beta" snapshot={snapshot({ robot_id: "robot-beta", mapping_protocol_version: 1 })} link={other} />);
  await screen.findByText("乙车地图");
  await act(async () => { delayed!({ ok: true, request_type: "map.catalog", data }); });
  expect(screen.queryByText("仓库")).toBeNull();
  expect(screen.getByText("乙车地图")).toBeTruthy();
});
