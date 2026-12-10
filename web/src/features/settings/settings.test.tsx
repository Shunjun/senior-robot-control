import {
  act,
  cleanup,
  fireEvent,
  render as testingRender,
  screen,
  waitFor,
} from "@testing-library/react";
import { afterEach, expect, it, vi } from "vitest";
import { testPort, settingsFixture, runtime } from "../../api/vehicleState.testUtils";
import type { SettingsRequest, ImuCalibrationStatus } from "../../api/vehicleState";
import { VehicleSettings } from "./VehicleSettings";
import type { ReactElement } from "react";
import { SpeedUnitContext } from "../../display/speedUnits";
const render = (element: ReactElement) => {
  const page = testingRender(
    <SpeedUnitContext.Provider value="km/h">
      {element}
    </SpeedUnitContext.Provider>,
  );
  return {
    ...page,
    rerender: (next: ReactElement) =>
      page.rerender(
        <SpeedUnitContext.Provider value="km/h">
          {next}
        </SpeedUnitContext.Provider>,
      ),
  };
};
afterEach(() => { cleanup(); sessionStorage.clear(); vi.restoreAllMocks(); vi.useRealTimers(); });
const imuStatus = (state: ImuCalibrationStatus["state"], job_id: string | null = "job", reason: ImuCalibrationStatus["reason"] = null): ImuCalibrationStatus => ({ job_id: state === "idle" ? null : job_id, state, duration_seconds: 10, applied: false, reason, summary: state === "saved" ? { sample_count: 200, bias_z_rad_s: 0.001 } : null });
const imuRuntime = (sequence = 2) => runtime({ sequence, capabilities: ["runtime.v1", "settings.v1", "imu.calibration.v1"] });

it("reads real port states, fences double clicks and preserves failure/saved wording", async () => {
  const calls: Array<{ type: string; payload: unknown }> = [];
  let job = "", state: ImuCalibrationStatus["state"] = "idle";
  let accept: ((value: ImuCalibrationStatus) => void) | undefined;
  const port = testPort(async (type, payload) => {
    calls.push({ type, payload });
    if (type === "settings.get") return settingsFixture;
    if (type === "imu.calibration.start") {
      job = (payload as { job_id: string }).job_id;
      expect(sessionStorage.getItem("imu-calibration.pending.v1:test-robot")).toBe(job);
      return new Promise<ImuCalibrationStatus>(resolve => { accept = resolve; });
    }
    return imuStatus(state, job, state === "failed" ? "sampling_failed" : null);
  });
  port.update(imuRuntime(), true);
  render(<VehicleSettings enabled port={port} />);
  fireEvent.click(screen.getByRole("button", { name: "IMU 校准" }));
  await screen.findByText("准备就绪，等待开始采样。");
  const button = screen.getByRole("button", { name: "开始 10 秒采样" });
  fireEvent.click(button); fireEvent.click(button);
  expect(calls.filter(call => call.type === "imu.calibration.start")).toHaveLength(1);
  await act(async () => { state = "waiting"; accept!(imuStatus(state, job)); });
  expect(screen.getByText("请求已受理，等待采样进程。")).toBeTruthy();
  expect(screen.getByRole("button", { name: "等待采样…" }).hasAttribute("disabled")).toBe(true);
  for (state of ["sampling", "failed", "saved"] as const) {
    fireEvent.click(screen.getByRole("button", { name: "查询原任务结果" }));
    await screen.findByText(state === "sampling" ? "正在采样，请继续保持静止。" : state === "failed" ? "校准失败，保留上次记录。" : "已保存，等待运行中的 IMU 样本确认。");
  }
  expect(screen.getByText("请让车辆与支撑面保持静止。")).toBeTruthy();
  expect(screen.getByText("尚未确认应用，可刷新校准状态继续查询。")).toBeTruthy();
  fireEvent.click(screen.getByRole("button", { name: "驾驶与操控" }));
  fireEvent.click(screen.getByRole("button", { name: "IMU 校准" }));
  expect(screen.getByText("已保存，等待运行中的 IMU 样本确认。")).toBeTruthy();
  expect(calls.every(call => ["settings.get", "imu.calibration.status", "imu.calibration.start"].includes(call.type))).toBe(true);
});

it("clears the previous saved result when a new receipt is lost and only confirms the new job by query", async () => {
  const calls: Array<{ type: string; payload: unknown }> = [];
  let job = "";
  let confirmed = false;
  const port = testPort(async (type, payload) => {
    calls.push({ type, payload });
    if (type === "settings.get") return settingsFixture;
    if (type === "imu.calibration.start") { job = (payload as { job_id: string }).job_id; throw new Error("timeout"); }
    return job ? imuStatus(confirmed ? "saved" : "unknown", job) : imuStatus("saved", "previous-job");
  });
  port.update(imuRuntime(), true);
  const view = render(<VehicleSettings enabled port={port} />);
  fireEvent.click(screen.getByRole("button", { name: "IMU 校准" }));
  await screen.findByText("已保存，等待运行中的 IMU 样本确认。");
  fireEvent.click(screen.getByRole("button", { name: "开始 10 秒采样" }));
  await screen.findByText(/开始请求结果待确认/);
  expect(screen.queryByText("已保存，等待运行中的 IMU 样本确认。")).toBeNull();
  expect(sessionStorage.getItem("imu-calibration.pending.v1:test-robot")).toBe(job);
  expect(job).not.toBe("previous-job");
  act(() => port.setConnection(false));
  expect(screen.getByText("车辆离线，连接后仅查询原任务或最近状态。")).toBeTruthy();
  act(() => port.update(imuRuntime(3), true));
  await screen.findByText(/未找到原任务的确认结果/);
  view.unmount();
  render(<VehicleSettings enabled port={port} />);
  fireEvent.click(screen.getByRole("button", { name: "IMU 校准" }));
  await screen.findByText(/未找到原任务的确认结果/);
  expect(calls.filter(call => call.type === "imu.calibration.start")).toHaveLength(1);
  expect(calls.filter(call => call.type === "imu.calibration.status").slice(1).every(call => (call.payload as { job_id: string }).job_id === job)).toBe(true);
  expect(screen.getByRole("button", { name: "重新开始 10 秒采样" }).hasAttribute("disabled")).toBe(false);
  confirmed = true;
  fireEvent.click(screen.getByRole("button", { name: "查询原任务结果" }));
  await screen.findByText("已保存，等待运行中的 IMU 样本确认。");
  expect(calls.at(-1)).toEqual({ type: "imu.calibration.status", payload: { job_id: job } });
  expect(calls.filter(call => call.type === "imu.calibration.start")).toHaveLength(1);
});

it("isolates delayed responses when the same transport changes vehicle or the link changes", async () => {
  let late: ((value: ImuCalibrationStatus) => void) | undefined;
  const port = testPort(async type => type === "settings.get" ? settingsFixture : new Promise<ImuCalibrationStatus>(resolve => { late = resolve; }));
  port.setRobotId("vehicle-a"); port.update(imuRuntime(), true);
  const view = render(<VehicleSettings enabled port={port} />);
  fireEvent.click(screen.getByRole("button", { name: "IMU 校准" }));
  await waitFor(() => expect(late).toBeDefined());
  const old = late!;
  act(() => { port.setRobotId("vehicle-b"); port.update(imuRuntime(), true); });
  await waitFor(() => expect(late).not.toBe(old));
  await act(async () => { late!(imuStatus("idle")); old(imuStatus("saved", "old-a")); });
  expect(screen.getByText("准备就绪，等待开始采样。")).toBeTruthy();
  expect(screen.queryByText("已保存，等待运行中的 IMU 样本确认。")).toBeNull();
  fireEvent.click(screen.getByRole("button", { name: "刷新校准状态" }));
  const linkLate = late!;
  const replacement = testPort(async type => type === "settings.get" ? settingsFixture : imuStatus("idle"));
  replacement.setRobotId("vehicle-c"); replacement.update(imuRuntime(), true);
  view.rerender(<VehicleSettings enabled port={replacement} />);
  await screen.findByText("准备就绪，等待开始采样。");
  await act(async () => { linkLate(imuStatus("saved", "old-link")); });
  expect(screen.queryByText("已保存，等待运行中的 IMU 样本确认。")).toBeNull();
});

it("polls only server-reported nonterminal states and never starts on mount or elapsed time", async () => {
  vi.useFakeTimers();
  const queries: unknown[] = [];
  let state: ImuCalibrationStatus["state"] = "waiting";
  const port = testPort(async (type, payload) => {
    if (type === "settings.get") return settingsFixture;
    expect(type).toBe("imu.calibration.status"); queries.push(payload);
    return imuStatus(state, "already-running");
  });
  port.update(imuRuntime(), true);
  await act(async () => { render(<VehicleSettings enabled port={port} />); });
  fireEvent.click(screen.getByRole("button", { name: "IMU 校准" }));
  expect(screen.getByText("请求已受理，等待采样进程。")).toBeTruthy();
  state = "sampling";
  await act(async () => { await vi.advanceTimersByTimeAsync(1000); });
  expect(screen.getByText("正在采样，请继续保持静止。")).toBeTruthy();
  await act(async () => { await vi.advanceTimersByTimeAsync(12000); });
  expect(screen.queryByText("已保存，等待运行中的 IMU 样本确认。")).toBeNull();
  state = "saved";
  await act(async () => { await vi.advanceTimersByTimeAsync(1000); });
  expect(screen.getByText("已保存，等待运行中的 IMU 样本确认。")).toBeTruthy();
  expect(queries[0]).toEqual({});
  expect(queries.slice(1).every(query => (query as { job_id: string }).job_id === "already-running")).toBe(true);
  const count = queries.length;
  await act(async () => { await vi.advanceTimersByTimeAsync(5000); });
  expect(queries).toHaveLength(count + 5);
});

it("does not submit when the pending identity cannot be stored before sending", async () => {
  let starts = 0;
  const port = testPort(async type => {
    if (type === "settings.get") return settingsFixture;
    if (type === "imu.calibration.start") starts++;
    return imuStatus("idle");
  });
  port.update(imuRuntime(), true);
  render(<VehicleSettings enabled port={port} />);
  fireEvent.click(screen.getByRole("button", { name: "IMU 校准" }));
  await screen.findByText("准备就绪，等待开始采样。");
  vi.spyOn(Storage.prototype, "setItem").mockImplementation(() => { throw new Error("denied"); });
  fireEvent.click(screen.getByRole("button", { name: "开始 10 秒采样" }));
  expect(screen.getByText(/无法保存待查询任务标识/)).toBeTruthy();
  expect(starts).toBe(0);
});

it("polls saved until the same job is confirmed, then stops without another start", async () => {
  vi.useFakeTimers();
  let applied = false;
  const queries: unknown[] = [];
  const port = testPort(async (type, payload) => {
    if (type === "settings.get") return settingsFixture;
    expect(type).toBe("imu.calibration.status");
    queries.push(payload);
    return { ...imuStatus("saved", "saved-job"), applied };
  });
  port.update(imuRuntime(), true);
  await act(async () => { render(<VehicleSettings enabled port={port} />); });
  fireEvent.click(screen.getByRole("button", { name: "IMU 校准" }));
  expect(screen.getByText("已保存，等待运行中的 IMU 样本确认。")).toBeTruthy();
  await act(async () => { await vi.advanceTimersByTimeAsync(1000); });
  expect(screen.queryByText("已保存，当前运行已确认应用。")).toBeNull();
  applied = true;
  await act(async () => { await vi.advanceTimersByTimeAsync(1000); });
  expect(screen.getByText("已保存，当前运行已确认应用。")).toBeTruthy();
  expect(queries.slice(1)).toEqual([{ job_id: "saved-job" }, { job_id: "saved-job" }]);
  const count = queries.length;
  await act(async () => { await vi.advanceTimersByTimeAsync(5000); });
  expect(queries).toHaveLength(count);
});

it("never displays a different job's application confirmation as the pending result", async () => {
  sessionStorage.setItem("imu-calibration.pending.v1:test-robot", "current-job");
  const port = testPort(async type => type === "settings.get" ? settingsFixture :
    { ...imuStatus("saved", "previous-job"), applied: true });
  port.update(imuRuntime(), true);
  render(<VehicleSettings enabled port={port} />);
  fireEvent.click(screen.getByRole("button", { name: "IMU 校准" }));
  await screen.findByText(/结果待确认，请查询原任务/);
  expect(screen.queryByText("已保存，当前运行已确认应用。")).toBeNull();
});

it("distinguishes an existing web job from external CLI lock contention", async () => {
  let other = true;
  const port = testPort(async type => {
    if (type === "settings.get") return settingsFixture;
    if (type === "imu.calibration.start") return other ? imuStatus("sampling", "another-job", "busy") : imuStatus("unknown", sessionStorage.getItem("imu-calibration.pending.v1:test-robot"), "busy");
    return imuStatus("idle");
  });
  port.update(imuRuntime(), true);
  const view = render(<VehicleSettings enabled port={port} />);
  fireEvent.click(screen.getByRole("button", { name: "IMU 校准" }));
  await screen.findByText("准备就绪，等待开始采样。");
  fireEvent.click(screen.getByRole("button", { name: "开始 10 秒采样" }));
  await screen.findByText("车辆已有另一项校准任务，此次请求未创建新任务。");
  expect(screen.getByText("当前显示车辆的另一项任务，不是本次新建任务。")).toBeTruthy();
  other = false; view.unmount(); sessionStorage.clear();
  render(<VehicleSettings enabled port={port} />);
  fireEvent.click(screen.getByRole("button", { name: "IMU 校准" }));
  await screen.findByText("准备就绪，等待开始采样。");
  fireEvent.click(screen.getByRole("button", { name: "开始 10 秒采样" }));
  await screen.findByText("外部校准程序（如 CLI）正在占用采样，此次请求未创建任务。");
  expect(screen.getByRole("button", { name: "重新开始 10 秒采样" }).hasAttribute("disabled")).toBe(true);
});

it("keeps legacy driving settings working and never starts unsupported or offline IMU", async () => {
  const calls: string[] = [];
  const port = testPort(async type => { calls.push(type); return settingsFixture; });
  const view = render(<VehicleSettings enabled port={port} />);
  await screen.findByText(/修订 2/);
  fireEvent.click(screen.getByRole("button", { name: "IMU 校准" }));
  expect(screen.getByText("当前车端不支持 IMU 校准。")).toBeTruthy();
  const start = screen.getByRole("button", { name: "开始 10 秒采样" });
  expect(start.hasAttribute("disabled")).toBe(true);
  fireEvent.click(start);
  expect(calls).toEqual(["settings.get"]);
  view.rerender(<VehicleSettings enabled={false} />);
  expect(screen.getByText("车辆离线，连接后仅查询原任务或最近状态。")).toBeTruthy();
  expect(screen.getByRole("button", { name: "开始 10 秒采样" }).hasAttribute("disabled")).toBe(true);
  expect(screen.queryByText("已保存，等待运行中的 IMU 样本确认。")).toBeNull();
});

it("converts only displayed km/h to SI, submits one group and reads effective values", async () => {
  let current = structuredClone(settingsFixture);
  let reads = 0;
  const submitted: SettingsRequest[] = [];
  const port = testPort(async (type, payload) => {
    if (type === "settings.get") { reads++; return current; }
    const request = payload as SettingsRequest;
    submitted.push(request);
    current = {
      ...current,
      snapshot: {
        ...current.snapshot,
        driving: request.values as typeof current.snapshot.driving,
        driving_version: 3,
      },
    };
    return {
      request_id: request.request_id,
      group: request.group,
      reason: "applied",
      snapshot: current.snapshot,
      capabilities: current.capabilities,
    };
  });
  render(<VehicleSettings port={port} enabled />);
  const field = await screen.findByLabelText("低速线速度上限");
  expect((field as HTMLInputElement).value).toBe("2");
  const degraded = screen.getByLabelText(
    "退化模式线速度上限",
  ) as HTMLInputElement;
  expect(degraded.value).toBe("1.08");
  fireEvent.change(degraded, { target: { value: "0.72" } });
  expect(
    screen.getByText(/退化模式线速度上限 · 已保存 1.08/),
  ).toBeTruthy();
  fireEvent.change(field, { target: { value: "4" } });
  const readsBeforeRefresh = reads;
  fireEvent.click(screen.getByRole("button", { name: "刷新配置" }));
  await waitFor(() => expect(reads).toBe(readsBeforeRefresh + 1));
  expect(submitted).toEqual([]);
  expect(field).toHaveProperty("value", "4");
  fireEvent.click(screen.getByRole("button", { name: "保存驾驶设置" }));
  await screen.findByText(/车端已确认配置生效/);
  expect(submitted[0]).toMatchObject({
    group: "driving",
    expected_version: 2,
    values: {
      low_linear_mps: 4 / 3.6,
      high_angular_rps: 1,
      degraded_linear_mps: 0.72 / 3.6,
    },
  });
  await screen.findByText("驾驶设置 · 配置修订号 3");
  expect(screen.getByLabelText("退化模式线速度上限")).toHaveProperty("value", "0.72");
  expect(
    screen.getByText(/退化模式线速度上限 · 已保存 0.72/),
  ).toBeTruthy();
});
it("keeps unknown request identity through disconnect and queries instead of creating another apply", async () => {
  let request: SettingsRequest | null = null;
  const queries: unknown[] = [];
  const port = testPort(async (type, payload) => {
    if (type === "settings.get") return settingsFixture;
    if (type === "settings.apply") {
      request = payload as SettingsRequest;
      throw new Error("timeout");
    }
    queries.push(payload);
    return {
      request_id: request!.request_id,
      group: request!.group,
      reason: "applied",
      snapshot: settingsFixture.snapshot,
      capabilities: settingsFixture.capabilities,
    };
  });
  const mounted = render(<VehicleSettings port={port} enabled />);
  await screen.findByLabelText("低速线速度上限");
  fireEvent.click(screen.getByRole("button", { name: "保存驾驶设置" }));
  await screen.findByText(/提交结果待确认/);
  mounted.rerender(<VehicleSettings port={port} enabled={false} />);
  mounted.rerender(<VehicleSettings port={port} enabled />);
  await act(async () => {});
  fireEvent.click(screen.getByRole("button", { name: "查询原请求结果" }));
  await waitFor(() =>
    expect(queries).toEqual([{ request_id: request!.request_id }]),
  );
});
it("allows logging while driving changes are refused by the car", async () => {
  const submitted: SettingsRequest[] = [];
  const data = { ...settingsFixture, can_apply_driving: false };
  const port = testPort(async (type, payload) => {
    if (type === "settings.get") return data;
    const request = payload as SettingsRequest;
    submitted.push(request);
    return {
      request_id: request.request_id,
      group: request.group,
      reason: "applied",
      snapshot: data.snapshot,
      capabilities: data.capabilities,
    };
  });
  render(<VehicleSettings port={port} enabled />);
  await screen.findByLabelText("低速线速度上限");
  expect(
    (screen.getByRole("button", { name: "保存驾驶设置" }) as HTMLButtonElement)
      .disabled,
  ).toBe(true);
  fireEvent.click(screen.getByRole("button", { name: "日志配置" }));
  fireEvent.click(screen.getByRole("button", { name: "保存日志设置" }));
  await waitFor(() =>
    expect(submitted[0]).toMatchObject({
      group: "logging",
      expected_version: 7,
    }),
  );
  expect(screen.queryByLabelText(/磁盘/)).toBeNull();
});

it("can restore defaults even while a draft field is empty", async () => {
  const submitted: SettingsRequest[] = [];
  const port = testPort(async (type, payload) => {
    if (type === "settings.get") return settingsFixture;
    const request = payload as SettingsRequest;
    submitted.push(request);
    return {
      request_id: request.request_id,
      group: request.group,
      reason: "applied",
      snapshot: settingsFixture.snapshot,
      capabilities: settingsFixture.capabilities,
    };
  });
  render(<VehicleSettings port={port} enabled />);
  const field = await screen.findByLabelText("低速线速度上限");
  fireEvent.change(field, { target: { value: "" } });
  fireEvent.click(screen.getByRole("button", { name: "恢复驾驶默认值" }));
  await waitFor(() =>
    expect(submitted[0]).toMatchObject({
      restore_defaults: true,
      values: settingsFixture.capabilities.driving_defaults,
    }),
  );
});

it("keeps the same SI draft across a unit roundtrip before saving", async () => {
  const sent: SettingsRequest[] = [];
  const port = testPort(async (type, payload) => {
    if (type === "settings.get") return settingsFixture;
    const request = payload as SettingsRequest;
    sent.push(request);
    return {
      request_id: request.request_id,
      group: request.group,
      reason: "applied",
      snapshot: settingsFixture.snapshot,
      capabilities: settingsFixture.capabilities,
    };
  });
  const page = testingRender(
    <SpeedUnitContext.Provider value="m/s">
      <VehicleSettings port={port} enabled />
    </SpeedUnitContext.Provider>,
  );
  fireEvent.change(await screen.findByLabelText("低速线速度上限"), {
    target: { value: "0.5" },
  });
  page.rerender(
    <SpeedUnitContext.Provider value="km/h">
      <VehicleSettings port={port} enabled />
    </SpeedUnitContext.Provider>,
  );
  expect(
    (screen.getByLabelText("低速线速度上限") as HTMLInputElement).value,
  ).toBe("1.8");
  page.rerender(
    <SpeedUnitContext.Provider value="m/s">
      <VehicleSettings port={port} enabled />
    </SpeedUnitContext.Provider>,
  );
  expect(
    (screen.getByLabelText("低速线速度上限") as HTMLInputElement).value,
  ).toBe("0.5");
  fireEvent.click(screen.getByRole("button", { name: "保存驾驶设置" }));
  await waitFor(() => expect(sent).toHaveLength(1));
  expect(sent[0]?.values).toMatchObject({
    low_linear_mps: 0.5,
    high_angular_rps: 1,
  });
});
