import type { RequestArgs } from "../../api/generated/messages";
import type { RequestReplies } from "../../api/client";
import { act, cleanup, fireEvent, render, renderHook, screen, waitFor, within } from "@testing-library/react";
import { useState, type ReactElement } from "react";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";

import { CommandError, type RobotLink } from "../../api/client";
import {
  parseInbound,
  type LinkStatus,
  type ResponsePayload,
  type RobotSnapshot,
} from "../../api/protocol";
import { HomeControls } from "./HomeControls";
import { runtime, testPort, testRequest } from "../../api/vehicleState.testUtils";
import { invalidateMap } from "../../api/mapping";
import { decodeMapManifest, decodeMapTile } from "../../api/workspace";
import { useWorkspaceMap } from "./useWorkspaceMap";
import {
  MapCanvas,
  fitView,
  gridToScreen,
  gridToWorld,
  screenToWorld,
  worldToGrid,
  worldToScreen,
  type MapView,
  type OccupancySnapshot,
  type Pose,
} from "./MapCanvas";
import { PosePicker, type MapGoal, type PoseHint } from "./PosePicker";

// jsdom has no PointerEvent, so testing-library would send a plain Event without coordinates.
if (typeof window.PointerEvent === "undefined") {
  class TestPointerEvent extends MouseEvent {
    readonly pointerId: number;
    readonly pointerType: string;
    constructor(type: string, init: PointerEventInit = {}) {
      super(type, init);
      this.pointerId = init.pointerId ?? 0;
      this.pointerType = init.pointerType ?? "mouse";
    }
  }
  Object.defineProperty(window, "PointerEvent", { configurable: true, value: TestPointerEvent });
}

beforeEach(() => {
  // jsdom has no canvas; the drawing path is skipped, the SVG overlay and the maths are tested.
  vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockReturnValue(null);
});

describe("versioned workspace raster", () => {
  const identity = { robot_id: "robot-alpha", map_ref: { map_id: "map-1", reference_revision: 2 }, grid_id: "grid" };
  const manifest = { ...identity, width: 5, height: 1, resolution: .03,
    origin: { x: 0, y: 0, yaw: 0 }, tile_size: 32 };
  const tile = { ...identity, tile_x: 0, tile_y: 0, width: 5, height: 1, cells: [0, 1, 2, 3, 4] };
  it("accepts v2 fixed-read metadata and validates cells using the source version", () => {
    expect(decodeMapManifest({ ...manifest, raster_version: 2, raster_page: {
      read_id: "cut", map_generation: "ref", offset: 0, hashes: btoa("a".repeat(32)), next_offset: null,
    } }).raster_version).toBe(2);
    expect(decodeMapTile(tile, 2).cells).toEqual([0, 1, 2, 3, 4]);
    for (const invalid of [-1, 5, 50, 100, .5, NaN]) {
      expect(() => decodeMapTile({ ...tile, cells: [invalid, 1, 2, 3, 4] }, 2)).toThrow();
    }
    for (const version of [undefined, 1] as const) {
      expect(decodeMapManifest({ ...manifest, ...(version === undefined ? {} : { raster_version: version }) }).resolution).toBe(.03);
      expect(decodeMapTile({ ...tile, cells: [-1, 0, 3, 50, 100] }, version).cells).toEqual([-1, 0, 3, 50, 100]);
    }
    expect(decodeMapManifest({ ...manifest, raster_version: 3 }).raster_version).toBe(3);
    expect(decodeMapTile({ ...tile, cells: [0, 0x14, 0x21, 0x34, 0x13] }, 3).cells).toEqual([0, 4, 4, 4, 3]);
    expect(() => decodeMapTile({ ...tile, cells: [0, 0x40, 0, 0, 0] }, 3)).toThrow();
    expect(() => decodeMapManifest({ ...manifest, raster_version: 4 })).toThrow();
  });
});

afterEach(cleanup);

it("does not show a previous vehicle's late Home result", async () => {
  const link = new FakeLink();
  let finish!: (value: ResponsePayload) => void;
  link.request = testRequest(() => new Promise<unknown>(resolve => { finish = resolve; }));
  const { rerender } = render(<HomeControls snapshot={snapshot({ home: null })} link={link} />);
  fireEvent.click(screen.getByRole("button", { name: "设为 Home" }));
  rerender(<HomeControls snapshot={snapshot({ robot_id: "robot-beta", home: null })} link={link} />);
  await act(async () => finish({ request_type: "home.set", ok: true, status: "succeeded", error: null }));
  expect(screen.queryByText(/车端已应答/)).toBeNull();
});

// ---------------------------------------------------------------- fixtures

const MAP_REF = { map_id: "map-1", reference_revision: 2 };

const ROTATED: OccupancySnapshot = {
  map_ref: MAP_REF,
  origin: { x: 3, y: -2, yaw: Math.PI / 3 },
  resolution: 0.05,
  cells: [
    { cell: [10, 10], belief: 0.95, hit_count: 6, free_count: 0, change_source: "geometric_confirmation" },
    { cell: [11, 10], belief: 0.9, hit_count: 4, free_count: 0, change_source: "geometric_confirmation" },
    { cell: [12, 10], belief: 0.2, hit_count: 3, free_count: 5, change_source: "observed_free_space" },
    { cell: [13, 10], belief: 0.1, hit_count: 1, free_count: 7, change_source: "observed_free_space" },
    { cell: [14, 10], belief: 0.05, hit_count: 0, free_count: 9, change_source: "observed_free_space" },
  ],
};

function snapshot(overrides: Partial<RobotSnapshot> = {}): RobotSnapshot {
  return {
    robot_id: "robot-alpha",
    connected: true,
    localized: true,
    map_ref: MAP_REF,
    home: { waypoint_id: "home-1", map_ref: MAP_REF, status: "ready" },
    task_revision: 7,
    runnable_task_ids: [],
    execution_status: "idle",
    collected_at: 1_000,
    last_synced_at: 1_000,
    stale: false,
    home_revision: 0,
    ...overrides,
  };
}

class FakeLink implements RobotLink {
  vehicle = testPort();
  sent: Array<{ type: string; payload: unknown }> = [];
  requestImpl: (type: string, payload: unknown) => Promise<unknown> = async (type) => ({
    request_type: type,
    ok: true,
    status: "succeeded",
  });
  async connect(): Promise<void> {}
  disconnect(): void {}
  request<A extends RequestArgs>(...args: A): Promise<RequestReplies[A[0]]>;
  request(...args: RequestArgs): Promise<unknown> {
    const [type, payload] = args;
    this.sent.push({ type, payload });
    return this.requestImpl(type, payload);
  }
  subscribe(): () => void {
    return () => undefined;
  }
  subscribeStatus(_listener: (status: LinkStatus) => void): () => void {
    return () => undefined;
  }
}

it("drops the same-ID raster immediately on clear invalidation and a new selection generation", async () => {
  const link = new FakeLink();
  let available = true;
  link.requestImpl = async (type) => {
    if (!available) return { ok: false, error: "unavailable" };
    const identity = { robot_id: "robot-alpha", map_ref: MAP_REF, grid_id: "old-grid" };
    if (type === "map.manifest") return { ok: true, data: { ...identity, width: 1, height: 1,
      resolution: 1, origin: { x: 0, y: 0, yaw: 0 }, tile_size: 32, raster_version: 1, batchEnd: 1,
      batchBytes: new Int8Array([0,0,0,0,100]), raster_batch: {
        read_id: "old", offset: 0, base_grid_id: null, map_generation: "a:1" } } };
    return { ok: false };
  };
  const value = snapshot({ map_generation: "a:1", map_grid_id: "old-grid" });
  const { result, rerender } = renderHook(({ snap }) => useWorkspaceMap(link, snap,
    { enabled: true, catalog: false, refresh: 0 }), { initialProps: { snap: value } });
  await waitFor(() => expect(result.current.map).toBeDefined());
  available = false;
  act(() => invalidateMap(link, MAP_REF.map_id));
  expect(result.current.map).toBeUndefined();
  await waitFor(() => expect(result.current.availability).toBe("raster_unavailable"));
  expect(result.current.map).toBeUndefined();
  rerender({ snap: { ...value, map_generation: "a:2" } });
  expect(result.current.map).toBeUndefined();
  await waitFor(() => expect(result.current.availability).toBe("raster_unavailable"));
  expect(result.current.map).toBeUndefined();
});

const flush = async (): Promise<void> => {
  await act(async () => {});
};

const VIEW: MapView = { center: { x: 3.4, y: -1.6 }, zoom: 120, width: 640, height: 420 };

function stubRect(element: HTMLElement): void {
  vi.spyOn(element, "getBoundingClientRect").mockReturnValue({
    left: 0,
    top: 0,
    right: 640,
    bottom: 420,
    width: 640,
    height: 420,
    x: 0,
    y: 0,
    toJSON: () => ({}),
  });
}

// ---------------------------------------------------------------- coordinates

describe("test_rotated_map_coordinates_roundtrip", () => {
  it("places grid cells by origin, resolution and yaw", () => {
    const quarter: OccupancySnapshot = { ...ROTATED, origin: { x: 1, y: 2, yaw: Math.PI / 2 }, resolution: 0.5 };
    // Two cells along grid x is one metre along the map's rotated x axis, which points at world +y.
    const world = gridToWorld(quarter, 2, 0);
    expect(world.x).toBeCloseTo(1);
    expect(world.y).toBeCloseTo(3);
    const grid = worldToGrid(quarter, world);
    expect(grid.x).toBeCloseTo(2);
    expect(grid.y).toBeCloseTo(0);
  });

  it("round-trips screen, world and grid on a rotated map", () => {
    for (const [sx, sy] of [
      [0, 0],
      [640, 420],
      [321.5, 77.25],
      [12, 400],
    ] as const) {
      const world = screenToWorld(VIEW, { x: sx, y: sy });
      const grid = worldToGrid(ROTATED, world);
      const back = gridToWorld(ROTATED, grid.x, grid.y);
      expect(back.x).toBeCloseTo(world.x, 9);
      expect(back.y).toBeCloseTo(world.y, 9);
      const screen = worldToScreen(VIEW, back);
      expect(screen.x).toBeCloseTo(sx, 6);
      expect(screen.y).toBeCloseTo(sy, 6);
    }
  });

  it("agrees with gridToScreen and flips the y axis for the screen", () => {
    const direct = gridToScreen(VIEW, ROTATED, 12.5, 10.5);
    const viaWorld = worldToScreen(VIEW, gridToWorld(ROTATED, 12.5, 10.5));
    expect(direct.x).toBeCloseTo(viaWorld.x);
    expect(direct.y).toBeCloseTo(viaWorld.y);
    // World +y is up on screen, so a larger y is a smaller screen y.
    expect(worldToScreen(VIEW, { x: 3.4, y: -1.0 }).y).toBeLessThan(
      worldToScreen(VIEW, { x: 3.4, y: -1.6 }).y,
    );
  });

  it("fits the occupied cells inside the viewport", () => {
    const view = fitView(ROTATED, 640, 420);
    for (const entry of ROTATED.cells) {
      const point = gridToScreen(view, ROTATED, entry.cell[0] + 0.5, entry.cell[1] + 0.5);
      expect(point.x).toBeGreaterThan(0);
      expect(point.x).toBeLessThan(640);
      expect(point.y).toBeGreaterThan(0);
      expect(point.y).toBeLessThan(420);
    }
  });

  it("turns a pick on the rotated map into a world pose, with heading from the drag", () => {
    const picks: Pose[] = [];
    render(<MapCanvas map={ROTATED} stale={false} view={VIEW} pickEnabled onPick={(p) => picks.push(p)} />);
    const surface = screen.getByRole("application", { name: "地图" });
    stubRect(surface);

    // Press at the view centre and drag straight up: heading is world +y (90 degrees).
    fireEvent.pointerDown(surface, { pointerId: 1, clientX: 320, clientY: 210 });
    fireEvent.pointerMove(surface, { pointerId: 1, clientX: 320, clientY: 110 });
    fireEvent.pointerUp(surface, { pointerId: 1, clientX: 320, clientY: 110 });

    expect(picks).toHaveLength(1);
    expect(picks[0]?.x).toBeCloseTo(VIEW.center.x);
    expect(picks[0]?.y).toBeCloseTo(VIEW.center.y);
    expect(picks[0]?.yaw).toBeCloseTo(Math.PI / 2);

    // Drag right: heading 0.
    fireEvent.pointerDown(surface, { pointerId: 2, clientX: 420, clientY: 210 });
    fireEvent.pointerMove(surface, { pointerId: 2, clientX: 520, clientY: 210 });
    fireEvent.pointerUp(surface, { pointerId: 2, clientX: 520, clientY: 210 });
    const expected = screenToWorld(VIEW, { x: 420, y: 210 });
    expect(picks[1]?.x).toBeCloseTo(expected.x);
    expect(picks[1]?.y).toBeCloseTo(expected.y);
    expect(picks[1]?.yaw).toBeCloseTo(0);
  });
});

// ---------------------------------------------------------------- canvas behaviour

describe("MapCanvas", () => {
  function resizeHarness() {
    let notify = () => {};
    vi.stubGlobal("ResizeObserver", class {
      constructor(callback: () => void) { notify = callback; }
      observe() {}
      disconnect() {}
    });
    let width = 640, height = 420;
    const rect = vi.spyOn(HTMLElement.prototype, "getBoundingClientRect").mockImplementation(() => ({
      x: 0, y: 0, left: 0, top: 0, width, height, right: width, bottom: height, toJSON: () => ({}),
    }));
    return {
      resize(w: number, h: number) { width = w; height = h; act(() => notify()); },
      restore() { rect.mockRestore(); vi.unstubAllGlobals(); },
    };
  }

  function readView(): MapView {
    const surface = screen.getByRole("application", { name: "地图" });
    const box = surface.querySelector("svg")!.getAttribute("viewBox")!.split(" ").map(Number);
    return { center: { x: Number(surface.dataset.centerX), y: Number(surface.dataset.centerY) },
      zoom: Number(surface.dataset.zoom), width: box[2]!, height: box[3]! };
  }

  function expectContains(outer: MapView, inner: MapView) {
    for (const x of [0, inner.width]) for (const y of [0, inner.height]) {
      const point = worldToScreen(outer, screenToWorld(inner, { x, y }));
      expect(point.x).toBeGreaterThanOrEqual(-1e-8);
      expect(point.x).toBeLessThanOrEqual(outer.width + 1e-8);
      expect(point.y).toBeGreaterThanOrEqual(-1e-8);
      expect(point.y).toBeLessThanOrEqual(outer.height + 1e-8);
    }
  }

  it.each([120, 2])("contains the selected world range through repeated resizes at zoom %s", (zoom) => {
    const harness = resizeHarness();
    try {
      const initial = { ...VIEW, zoom };
      const { rerender } = render(<MapCanvas map={ROTATED} stale={false} view={initial} />);
      harness.resize(640, 420);
      for (let cycle = 0; cycle < 3; cycle++) {
        harness.resize(248, 153);
        expect(readView().zoom).toBeCloseTo(zoom * 153 / 420, 10);
        expect(readView().center).toEqual(initial.center);
        expectContains(readView(), initial);
        harness.resize(248, 153);
        const mini = readView();
        harness.resize(0, 0);
        expect(readView()).toEqual(mini);
        rerender(<MapCanvas map={{ ...ROTATED }} stale={false} view={{ ...initial }} />);
        harness.resize(248, 153);
        expect(readView()).toEqual(mini);
        harness.resize(640, 420);
        expect(readView()).toEqual(initial);
      }
      if (zoom === 2) {
        harness.resize(248, 153);
        fireEvent.click(screen.getByRole("button", { name: "缩小" }));
        expect(readView().zoom).toBeCloseTo(2 * 153 / 420);
        fireEvent.click(screen.getByRole("button", { name: "放大" }));
        expect(readView().zoom).toBeCloseTo(2.5 * 153 / 420);
        harness.resize(640, 420);
        expect(readView().zoom).toBeCloseTo(2.5);
      }
    } finally { harness.restore(); }
  });

  it("keeps the scale measurable when contain takes effective zoom below the old scale table", () => {
    const harness = resizeHarness();
    try {
      render(<MapCanvas map={ROTATED} stale={false} view={{ ...VIEW, zoom: 2, width: 640000, height: 420000 }} mini />);
      harness.resize(248, 153);
      const bar = screen.getByLabelText("地图比例尺");
      const meters = Number(bar.textContent!.replace("m", "").trim());
      const pixels = parseFloat(bar.querySelector("i")!.style.width);
      expect(meters).toBeGreaterThan(100);
      expect(pixels).toBeGreaterThan(2);
      expect(pixels).toBeLessThan(25);
      expect(pixels).toBeCloseTo(meters * readView().zoom, 9);
    } finally { harness.restore(); }
  });

  it.each([false, true])("waits for placeholder data without discarding an early user viewport (%s)", (userZoom) => {
    const harness = resizeHarness();
    try {
      const placeholder = { ...ROTATED, origin: { x: 0, y: 0, yaw: 0 }, cells: [] };
      const { rerender } = render(<MapCanvas map={placeholder} stale={false} />);
      harness.resize(640, 420);
      if (userZoom) fireEvent.keyDown(screen.getByRole("application"), { key: "+" });
      const before = readView();
      rerender(<MapCanvas map={ROTATED} stale={false} />);
      harness.resize(640, 420);
      expect(readView()).toEqual(userZoom ? before : fitView(ROTATED, 640, 420));
    } finally { harness.restore(); }
  });

  it("fits once at the first real size and retains user framing across observer reinstalls", () => {
    const harness = resizeHarness();
    try {
      const gridMap = { ...ROTATED, grid: { width: 96, height: 80, values: new Int8Array(96 * 80) } };
      const { rerender } = render(<MapCanvas map={gridMap} stale={false} />);
      harness.resize(0, 0);
      harness.resize(640, 420);
      expect(readView()).toEqual(fitView(gridMap, 640, 420));
      fireEvent.keyDown(screen.getByRole("application"), { key: "+" });
      fireEvent.keyDown(screen.getByRole("application"), { key: "ArrowRight" });
      const selected = readView();
      harness.resize(248, 153);
      rerender(<MapCanvas map={{ ...gridMap }} stale={false} />);
      harness.resize(248, 153);
      expectContains(readView(), selected);
      expect(readView().center).toEqual(selected.center);
      harness.resize(640, 420);
      expect(readView()).toEqual(selected);
      const nextMap = { ...gridMap, map_ref: { ...MAP_REF, reference_revision: 3 } };
      rerender(<MapCanvas map={nextMap} stale={false} />);
      expect(readView()).toEqual(fitView(nextMap, 640, 420));
    } finally { harness.restore(); }
  });

  it("uses effective zoom for mini wheel anchors, pointer pan, keyboard and centering", () => {
    const harness = resizeHarness();
    try {
      render(<MapCanvas map={ROTATED} stale={false} view={VIEW} robot={{ x: 7, y: 8, yaw: 0 }} />);
      const surface = screen.getByRole("application", { name: "地图" });
      harness.resize(640, 420);
      fireEvent.click(screen.getByRole("button", { name: "放大" }));
      const main = readView();
      harness.resize(248, 153);
      expectContains(readView(), main);
      fireEvent.click(screen.getByRole("button", { name: "放大" }));
      expect(readView().zoom).toBeCloseTo(187.5 * 153 / 420);
      const anchor = { x: 65, y: 40 };
      const before = screenToWorld(readView(), anchor);
      fireEvent.wheel(surface, { clientX: anchor.x, clientY: anchor.y, deltaY: -110 });
      const after = screenToWorld(readView(), anchor);
      expect(after.x).toBeCloseTo(before.x, 10);
      expect(after.y).toBeCloseTo(before.y, 10);
      const selected = readView();
      fireEvent.pointerDown(surface, { pointerId: 1, clientX: 60, clientY: 40 });
      fireEvent.pointerMove(surface, { pointerId: 1, clientX: 80, clientY: 50 });
      fireEvent.pointerUp(surface, { pointerId: 1, clientX: 80, clientY: 50 });
      expect(readView().center.x).toBeCloseTo(selected.center.x - 20 / selected.zoom, 10);
      expect(readView().center.y).toBeCloseTo(selected.center.y + 10 / selected.zoom, 10);
      const panned = readView();
      fireEvent.keyDown(surface, { key: "ArrowRight" });
      expect(readView().center.x).toBeCloseTo(panned.center.x + 40 / panned.zoom, 10);
      fireEvent.click(screen.getByRole("button", { name: "居中车辆" }));
      expect(readView().center).toEqual({ x: 7, y: 8 });
      expect(readView().zoom).toBeCloseTo(selected.zoom, 10);
      const centered = readView();
      for (let cycle = 0; cycle < 3; cycle++) {
        harness.resize(640, 420);
        expect(readView().zoom).toBeCloseTo(centered.zoom * 420 / 153, 10);
        expect(readView().center).toEqual(centered.center);
        harness.resize(248, 153);
        expect(readView()).toEqual(centered);
      }
      fireEvent.keyDown(surface, { key: "0" });
      harness.resize(640, 420);
      expect(readView()).toEqual(fitView(ROTATED, 640, 420));
      for (let i = 0; i < 80; i++) fireEvent.keyDown(surface, { key: "+" });
      expect(readView().zoom).toBeCloseTo(5000);
      harness.resize(248, 153);
      fireEvent.keyDown(surface, { key: "+" });
      expect(readView().zoom).toBeCloseTo(5000 * 153 / 420);
    } finally { harness.restore(); }
  });

  it.each(["pointer", "keyboard"] as const)(
    "keeps the first selected position while a second %s action sets heading",
    (input) => {
      const position = vi.fn();
      const heading = vi.fn();
      const { rerender } = render(
        <MapCanvas map={ROTATED} stale={false} view={VIEW} pickEnabled onPick={position} onPickHeading={heading} />,
      );
      const surface = screen.getByRole("application", { name: "地图" });
      stubRect(surface);
      fireEvent.pointerDown(surface, { pointerId: 1, clientX: 320, clientY: 210 });
      fireEvent.pointerUp(surface, { pointerId: 1, clientX: 320, clientY: 210 });
      expect(heading).not.toHaveBeenCalled();
      const first = position.mock.calls[0]![0] as Pose;
      rerender(<MapCanvas map={ROTATED} stale={false} view={VIEW} pickEnabled draft={first} onPick={position} onPickHeading={heading} />);
      if (input === "pointer") {
        fireEvent.pointerDown(surface, { pointerId: 2, clientX: 320, clientY: 110 });
        fireEvent.pointerUp(surface, { pointerId: 2, clientX: 320, clientY: 110 });
      } else {
        fireEvent.keyDown(surface, { key: "ArrowUp" });
        fireEvent.keyDown(surface, { key: "Enter" });
      }
      expect(position).toHaveBeenCalledTimes(1);
      expect(heading).toHaveBeenCalledOnce();
      expect(heading.mock.calls[0]![0]).toEqual({ ...first, yaw: Math.PI / 2 });
    },
  );

  it("zooms and pans from buttons and the keyboard", () => {
    render(<MapCanvas map={ROTATED} stale={false} />);
    const surface = screen.getByRole("application", { name: "地图" });
    const zoom0 = Number(surface.getAttribute("data-zoom"));
    const x0 = Number(surface.getAttribute("data-center-x"));

    fireEvent.click(screen.getByRole("button", { name: "放大" }));
    expect(Number(surface.getAttribute("data-zoom"))).toBeGreaterThan(zoom0);
    fireEvent.click(screen.getByRole("button", { name: "缩小" }));
    expect(Number(surface.getAttribute("data-zoom"))).toBeCloseTo(zoom0);

    fireEvent.keyDown(surface, { key: "ArrowRight" });
    expect(Number(surface.getAttribute("data-center-x"))).toBeGreaterThan(x0);
    fireEvent.click(screen.getByRole("button", { name: "适应窗口" }));
    expect(Number(surface.getAttribute("data-center-x"))).toBeCloseTo(x0);
  });

  it("pans by dragging when picking is off", () => {
    render(<MapCanvas map={ROTATED} stale={false} view={VIEW} />);
    const surface = screen.getByRole("application", { name: "地图" });
    stubRect(surface);
    fireEvent.pointerDown(surface, { pointerId: 1, clientX: 300, clientY: 200 });
    fireEvent.pointerMove(surface, { pointerId: 1, clientX: 360, clientY: 200 });
    fireEvent.pointerUp(surface, { pointerId: 1, clientX: 360, clientY: 200 });
    // Dragging the map right moves the view centre left in the world.
    expect(Number(surface.getAttribute("data-center-x"))).toBeCloseTo(VIEW.center.x - 60 / VIEW.zoom);
  });

  it("compares raw and filtered occupancy", () => {
    render(<MapCanvas map={ROTATED} stale={false} />);
    // Raw: cells with any hit (4). Filtered: belief at or above 0.5 (2).
    const diagnostics = screen.getByRole("status", { name: "覆盖诊断" });
    expect(diagnostics.textContent).toContain("原始 4");
    expect(diagnostics.textContent).toContain("过滤 2");
    expect(diagnostics.textContent).toContain("被过滤掉 2");

    const surface = screen.getByRole("application", { name: "地图" });
    expect(surface.getAttribute("data-layer")).toBe("compare");
    fireEvent.click(screen.getByRole("radio", { name: "仅过滤层" }));
    expect(surface.getAttribute("data-layer")).toBe("filtered");
    fireEvent.click(screen.getByRole("radio", { name: "仅原始层" }));
    expect(surface.getAttribute("data-layer")).toBe("raw");
  });

  it("draws trajectory, safety zones, robot, home, goal and the draft", () => {
    render(
      <MapCanvas
        map={ROTATED}
        stale={false}
        view={VIEW}
        robot={{ x: 3.4, y: -1.6, yaw: 0 }}
        trajectory={[
          { x: 3.0, y: -2.0 },
          { x: 3.5, y: -1.5 },
        ]}
        zones={[
          {
            id: "z1",
            label: "禁行区 A",
            kind: "keep_out",
            points: [
              { x: 3, y: -2 },
              { x: 4, y: -2 },
              { x: 4, y: -1 },
            ],
          },
        ]}
        home={{ x: 3.1, y: -1.9, yaw: 0 }}
        goal={{ x: 3.6, y: -1.4, yaw: 1 }}
        draft={{ x: 3.2, y: -1.8, yaw: 0.5 }}
      />,
    );
    const overlay = screen.getByRole("img", { name: "地图叠加层" });
    expect(overlay.querySelector("polyline[data-layer='trajectory']")).not.toBeNull();
    expect(overlay.querySelector("polygon[data-zone='z1']")).not.toBeNull();
    expect(overlay.querySelector("[data-marker='robot']")).not.toBeNull();
    expect(overlay.querySelector("[data-marker='home']")).not.toBeNull();
    expect(overlay.querySelector("[data-marker='goal']")).not.toBeNull();
    expect(overlay.querySelector("[data-marker='draft']")).not.toBeNull();
    expect(within(overlay).getByText("禁行区 A")).toBeTruthy();
  });

  it("marks a cached map as not live and refuses picks on it", () => {
    const picks: Pose[] = [];
    render(<MapCanvas map={ROTATED} stale view={VIEW} pickEnabled onPick={(p) => picks.push(p)} />);
    expect(screen.getByText(/缓存地图/)).toBeTruthy();
    const surface = screen.getByRole("application", { name: "地图" });
    expect(surface.getAttribute("data-stale")).toBe("true");
    stubRect(surface);
    fireEvent.pointerDown(surface, { pointerId: 1, clientX: 320, clientY: 210 });
    fireEvent.pointerUp(surface, { pointerId: 1, clientX: 320, clientY: 210 });
    expect(picks).toEqual([]);
  });
});

// ---------------------------------------------------------------- goal gating

interface HarnessProps {
  snap: RobotSnapshot;
  map: OccupancySnapshot;
  onGoal: (goal: MapGoal) => void;
  onHint: (hint: PoseHint) => void;
  selectionMode?: "goal" | "hint" | "home";
}
function Harness({ snap, map, onGoal, onHint, selectionMode = "goal" }: HarnessProps): ReactElement {
  const [draft, setDraft] = useState<Pose | null>(null);
  return (
    <>
      <MapCanvas map={map} stale={snap.stale} view={VIEW} pickEnabled draft={draft} onPick={setDraft} />
      <PosePicker selectionMode={selectionMode} snapshot={snap} map={map} draft={draft} onDraftChange={setDraft} onGoal={onGoal} onHint={onHint} />
    </>
  );
}

function setField(name: string, value: string): void {
  fireEvent.change(screen.getByLabelText(name), { target: { value } });
}

describe("PosePicker", () => {
  it("test_stale_map_blocks_goal", () => {
    const onGoal = vi.fn();
    render(<Harness snap={snapshot({ stale: true, connected: false })} map={ROTATED} onGoal={onGoal} onHint={vi.fn()} />);
    setField("X (m)", "3.2");
    setField("Y (m)", "-1.8");
    setField("朝向 (°)", "30");
    const confirm = screen.getByRole("button", { name: "确认目标" }) as HTMLButtonElement;
    expect(confirm.disabled).toBe(true);
    expect(screen.getByText(/缓存地图.*不能下达目标/)).toBeTruthy();
    fireEvent.click(confirm);
    expect(onGoal).not.toHaveBeenCalled();
  });

  it("blocks a goal when the map on screen is not the map the robot reports", () => {
    const onGoal = vi.fn();
    const other = { ...ROTATED, map_ref: { map_id: "map-1", reference_revision: 1 } };
    render(<Harness snap={snapshot()} map={other} onGoal={onGoal} onHint={vi.fn()} />);
    setField("X (m)", "3.2");
    setField("Y (m)", "-1.8");
    expect((screen.getByRole("button", { name: "确认目标" }) as HTMLButtonElement).disabled).toBe(true);
    expect(screen.getByText(/地图版本与车端不一致/)).toBeTruthy();
  });

  it("emits a goal that carries the map reference", () => {
    const onGoal = vi.fn();
    render(<Harness snap={snapshot()} map={ROTATED} onGoal={onGoal} onHint={vi.fn()} />);
    expect(screen.queryByRole("button", { name: "确认目标" })).toBeNull();
    setField("X (m)", "3.2");
    setField("Y (m)", "-1.8");
    setField("朝向 (°)", "90");
    fireEvent.click(screen.getByRole("button", { name: "确认目标" }));
    expect(onGoal).toHaveBeenCalledTimes(1);
    const goal = onGoal.mock.calls[0]?.[0] as MapGoal;
    expect(goal.map_ref).toEqual(MAP_REF);
    expect(goal.pose.x).toBeCloseTo(3.2);
    expect(goal.pose.y).toBeCloseTo(-1.8);
    expect(goal.pose.yaw).toBeCloseTo(Math.PI / 2);
  });

  it("fills the fields from a pick on the map", () => {
    render(<Harness snap={snapshot()} map={ROTATED} onGoal={vi.fn()} onHint={vi.fn()} />);
    const surface = screen.getByRole("application", { name: "地图" });
    stubRect(surface);
    fireEvent.pointerDown(surface, { pointerId: 1, clientX: 320, clientY: 210 });
    fireEvent.pointerMove(surface, { pointerId: 1, clientX: 320, clientY: 110 });
    fireEvent.pointerUp(surface, { pointerId: 1, clientX: 320, clientY: 110 });
    expect((screen.getByLabelText("X (m)") as HTMLInputElement).value).toBe(VIEW.center.x.toFixed(2));
    expect((screen.getByLabelText("朝向 (°)") as HTMLInputElement).value).toBe("90.0");
  });

  it("rejects non-numeric input instead of sending NaN", () => {
    const onGoal = vi.fn();
    render(<Harness snap={snapshot()} map={ROTATED} onGoal={onGoal} onHint={vi.fn()} />);
    setField("X (m)", "abc");
    setField("Y (m)", "1");
    expect((screen.getByRole("button", { name: "确认目标" }) as HTMLButtonElement).disabled).toBe(true);
  });

  it("offers a localization hint while not localized, with the map reference", () => {
    const onHint = vi.fn();
    const onGoal = vi.fn();
    const { rerender } = render(<Harness snap={snapshot({ localized: false })} map={ROTATED} onGoal={onGoal} onHint={onHint} />);
    // Goals need a localized robot; a hint is how it becomes localized.
    setField("X (m)", "3.2");
    setField("Y (m)", "-1.8");
    expect((screen.getByRole("button", { name: "确认目标" }) as HTMLButtonElement).disabled).toBe(true);
    expect(screen.getByText(/定位未完成.*不能下达目标/)).toBeTruthy();

    rerender(<Harness selectionMode="hint" snap={snapshot({ localized: false })} map={ROTATED} onGoal={onGoal} onHint={onHint} />);
    const submit = screen.getByRole("button", { name: "提交定位提示" }) as HTMLButtonElement;
    expect(submit.disabled).toBe(false);
    fireEvent.click(submit);
    expect(onGoal).not.toHaveBeenCalled();
    const hint = onHint.mock.calls[0]?.[0] as PoseHint;
    expect(hint.map_ref).toEqual(MAP_REF);
    expect(hint.source).toBe("manual");
    expect(hint.pose?.x).toBeCloseTo(3.2);
  });

  it("blocks a hint on a cached map", () => {
    const onHint = vi.fn();
    render(
      <Harness selectionMode="hint" snap={snapshot({ stale: true, connected: false, localized: false })} map={ROTATED} onGoal={vi.fn()} onHint={onHint} />,
    );
    setField("X (m)", "3.2");
    setField("Y (m)", "-1.8");
    const submit = screen.getByRole("button", { name: "提交定位提示" }) as HTMLButtonElement;
    expect(submit.disabled).toBe(true);
    fireEvent.click(submit);
    expect(onHint).not.toHaveBeenCalled();
  });
});

// ---------------------------------------------------------------- home and relocalization

describe("HomeControls", () => {
  it("test_home_unset_and_localization_pending_disable_navigation", async () => {
    const link = new FakeLink();
    const { rerender } = render(<HomeControls snapshot={snapshot({ home: null })} link={link} />);
    const start = () => screen.getByRole("button", { name: "返回 Home" }) as HTMLButtonElement;
    fireEvent.click(screen.getByText("定位与 Home 详情"));
    const resume = () => screen.getByRole("button", { name: "继续导航" }) as HTMLButtonElement;

    expect(start().disabled).toBe(true);
    expect(resume().disabled).toBe(true);
    expect(screen.getByText(/Home 未设置/)).toBeTruthy();
    fireEvent.click(start());
    expect(link.sent).toEqual([]);

    rerender(<HomeControls snapshot={snapshot({ localized: false })} link={link} />);
    expect(start().disabled).toBe(true);
    expect(resume().disabled).toBe(true);
    expect(screen.getByText(/导航需要先完成定位/)).toBeTruthy();
    expect(screen.getByRole("status", { name: "定位状态" }).textContent).toContain("重新定位未完成");

    act(() => link.vehicle.setManualConnection(false));
    rerender(<HomeControls snapshot={snapshot({ stale: true })} link={link} />);
    expect(start().disabled).toBe(true);
    expect(screen.getByText(/缓存快照/)).toBeTruthy();

    act(() => link.vehicle.setManualConnection(true));
    rerender(<HomeControls snapshot={snapshot()} link={link} />);
    expect(start().disabled).toBe(true);
    fireEvent.click(start());
    await flush();
    expect(link.sent).toEqual([]);
  });

  it("blocks start and resume while a cross-robot Home is unconfirmed", () => {
    const home = { waypoint_id: "home-1", map_ref: MAP_REF, status: "pending_confirmation" };
    render(<HomeControls snapshot={snapshot({ home })} link={new FakeLink()} />);
    expect((screen.getByRole("button", { name: "返回 Home" }) as HTMLButtonElement).disabled).toBe(true);
    expect((screen.getByRole("button", { name: "继续导航", hidden: true }) as HTMLButtonElement).disabled).toBe(true);
    expect(screen.getByText(/尚未确认/)).toBeTruthy();
  });

  it("blocks navigation when Home belongs to another map", () => {
    const home = { waypoint_id: "home-1", map_ref: { map_id: "map-9", reference_revision: 1 }, status: "ready" };
    render(<HomeControls snapshot={snapshot({ home })} link={new FakeLink()} />);
    expect((screen.getByRole("button", { name: "返回 Home" }) as HTMLButtonElement).disabled).toBe(true);
    expect(screen.getByText(/Home 不属于当前地图/)).toBeTruthy();
  });

  it("keeps cancel available while navigation start is blocked", async () => {
    const link = new FakeLink();
    link.vehicle = testPort(async (type, payload) => {
      link.sent.push({ type, payload });
      const request = payload as { request_id: string; task_id: string };
      return { ...request, accepted: true, version: 4, reason: "accepted" };
    });
    link.vehicle.update(runtime({ sequence: 2, task: { task_id: "route", version: 3, phase: "running",
      completed: 0, total: 1, stopped_for: null, allowed_actions: ["cancel"] } }), true);
    render(<HomeControls snapshot={snapshot({ home: null, localized: false })} link={link} />);
    const cancel = screen.getByRole("button", { name: "取消导航" }) as HTMLButtonElement;
    expect(cancel.disabled).toBe(false);
    fireEvent.click(cancel);
    await flush();
    expect(link.sent[0]?.type).toBe("task.execution.command");
    expect(link.sent[0]?.payload).toMatchObject({ action: "cancel", task_id: "route", expected_version: 3 });
  });

  it("shows no success for a command the robot rejected", async () => {
    const link = new FakeLink();
    link.requestImpl = () => Promise.reject(new CommandError("safety_rejected", "no"));
    render(<HomeControls snapshot={snapshot({ home: null })} link={link} />);
    fireEvent.click(screen.getByRole("button", { name: "设为 Home" }));
    await flush();
    const alert = screen.getByRole("alert");
    expect(alert.textContent).toContain("安全保护拒绝");
    expect(screen.queryByText(/车端已应答/)).toBeNull();
  });

  it("sends the published home revision with 设为 Home", async () => {
    const frame = {
      v: 1,
      robot_id: "robot-alpha",
      session_id: "s",
      connection_epoch: 1,
      request_id: "r",
      seq: 1,
      expires_at: 9e9,
      type: "snapshot",
      payload: {
        connected: true,
        localized: true,
        map_ref: MAP_REF,
        home: null,
        task_revision: 7,
        runnable_task_ids: [],
        execution_status: "idle",
        collected_at: 1,
        stale: false,
        last_synced_at: 1,
        home_revision: 4,
      },
    };
    const parsed = parseInbound(JSON.stringify(frame));
    expect(parsed?.type).toBe("snapshot");
    if (parsed?.type === "snapshot") expect(parsed.payload.home_revision).toBe(4);
    const homePose = { x: 1.25, y: -0.5, yaw: 1.2 };
    const withHome = parseInbound(JSON.stringify({ ...frame, payload: { ...frame.payload,
      home: { waypoint_id: "home", map_ref: MAP_REF, status: "confirmed", pose: homePose },
    } }));
    if (withHome?.type === "snapshot") expect(withHome.payload.home?.pose).toEqual(homePose);
    expect(withHome?.type).toBe("snapshot");
    const { home_revision, ...withoutRevision } = frame.payload;
    expect(home_revision).toBe(4);
    const omitted = parseInbound(JSON.stringify({ ...frame, payload: withoutRevision }));
    if (omitted?.type === "snapshot") expect(omitted.payload.home_revision).toBe(0);

    const link = new FakeLink();
    const { rerender } = render(
      <HomeControls snapshot={snapshot({ home: null, home_revision: 0 })} link={link} />,
    );
    fireEvent.click(screen.getByRole("button", { name: "设为 Home" }));
    await flush();
    expect(link.sent[0]?.payload).toMatchObject({ expected_revision: 0, body: {} });

    link.sent.length = 0;
    rerender(<HomeControls snapshot={snapshot({ home_revision: 4 })} link={link} />);
    fireEvent.click(screen.getByRole("button", { name: "设为 Home" }));
    fireEvent.click(screen.getByRole("button", { name: "确认替换 Home" }));
    await flush();
    expect(link.sent[0]?.payload).toMatchObject({ expected_revision: 4, body: {} });
  });

  it("sets Home through an operation, only when localized, and confirms only on ok", async () => {
    const link = new FakeLink();
    const { rerender } = render(<HomeControls snapshot={snapshot({ home: null, localized: false })} link={link} />);
    expect((screen.getByRole("button", { name: "设为 Home" }) as HTMLButtonElement).disabled).toBe(true);

    rerender(<HomeControls snapshot={snapshot({ home: null })} link={link} />);
    fireEvent.click(screen.getByRole("button", { name: "设为 Home" }));
    await flush();
    expect(link.sent).toHaveLength(1);
    expect(link.sent[0]?.type).toBe("home.set");
    const payload = link.sent[0]?.payload as { operation_id: string; body: unknown };
    expect(payload.operation_id).toMatch(/\S/);
    expect(payload.body).toEqual({});
    expect(screen.getByText(/车端已应答/)).toBeTruthy();
  });

  it("asks before replacing an existing Home", async () => {
    const link = new FakeLink();
    render(<HomeControls snapshot={snapshot()} link={link} />);
    fireEvent.click(screen.getByRole("button", { name: "设为 Home" }));
    expect(link.sent).toEqual([]);
    fireEvent.click(screen.getByRole("button", { name: "确认替换 Home" }));
    await flush();
    expect(link.sent.map((entry) => entry.type)).toEqual(["home.set"]);
  });

  it("shows Home and localization state, and a missing snapshot as unknown", () => {
    const { rerender } = render(<HomeControls snapshot={snapshot()} link={new FakeLink()} />);
    expect(screen.getByText(/home-1/)).toBeTruthy();
    expect(screen.getByRole("status", { name: "定位状态" }).textContent).toContain("定位正常");
    rerender(<HomeControls snapshot={null} link={new FakeLink()} />);
    expect(screen.getByText(/等待车端快照/)).toBeTruthy();
    expect((screen.getByRole("button", { name: "返回 Home" }) as HTMLButtonElement).disabled).toBe(true);
  });
});

// Frozen geometry, keyboard focus and touch handling are checked in the actual
// three-size browser flow. The old regex test required enlarged controls and an
// extra landscape layout, both contradicted by the approved final cascade.

it("renders live scan hits in the map frame and hides all live overlays on cached maps", () => {
  const live = { map: ROTATED, view: VIEW, robot: { x: 3.4, y: -1.6, yaw: Math.PI / 2 }, scanPoints: [3.5, -1.5] };
  const { container, rerender } = render(<MapCanvas {...live} stale={false} />);
  const hit = screen.getByLabelText("当前扫描预览").querySelector("path")!;
  expect(hit.getAttribute("d")).toMatch(/^M329 198a3 3/);
  expect(container.querySelector('[data-marker="robot"]')?.getAttribute("transform")).toContain("rotate(-90)");
  rerender(<MapCanvas {...live} stale />);
  expect(screen.queryByLabelText("当前扫描预览")).toBeNull();
  expect(container.querySelector('[data-marker="robot"]')).toBeNull();
});

it('draws native unknown, legal free zero and stable occupied as distinct opaque cells', () => {
  const putImageData = vi.fn();
  const context = {createImageData:(width:number,height:number)=>({data:new Uint8ClampedArray(width*height*4),width,height}),putImageData,setTransform:vi.fn(),clearRect:vi.fn(),drawImage:vi.fn()};
  vi.spyOn(HTMLCanvasElement.prototype,'getContext').mockReturnValue(context as unknown as CanvasRenderingContext2D);
  render(<MapCanvas stale={false} map={{map_ref:{map_id:'native',reference_revision:1},resolution:.05,origin:{x:1,y:2,yaw:.3},cells:[],grid:{width:3,height:1,values:new Int8Array([-1,0,100])}}} />);
  const pixels=putImageData.mock.calls[0]?.[0].data as Uint8ClampedArray;
  expect([...pixels]).toEqual([66,68,73,255,216,211,203,255,85,87,91,255]);
  expect(screen.queryByText(/15.*m/)).toBeNull();
});

it("reuses the painted raster and writes only the changed edge tile", () => {
  const createImageData = vi.fn((width: number, height: number) =>
    ({ data: new Uint8ClampedArray(width * height * 4), width, height }));
  const putImageData = vi.fn();
  const drawImage = vi.fn();
  const context = { createImageData, putImageData, drawImage, setTransform: vi.fn(), clearRect: vi.fn() };
  vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockReturnValue(context as unknown as CanvasRenderingContext2D);
  const scope = {};
  const grid = {
    width: 33, height: 2, values: new Int8Array(66),
    tiles: { size: 32, hashes: ["left", "right-A"], scope },
  };
  const initial: OccupancySnapshot = { ...ROTATED, grid };
  const { rerender } = render(<MapCanvas stale={false} view={VIEW} map={initial} />);
  const image = drawImage.mock.calls.at(-1)?.[0];
  expect(createImageData).toHaveBeenLastCalledWith(33, 2);
  createImageData.mockClear();
  putImageData.mockClear();

  const surface = screen.getByRole("application");
  fireEvent.pointerDown(surface, { button: 2, clientX: 10 });
  fireEvent.pointerMove(surface, { clientX: 55 });
  fireEvent.pointerUp(surface, { button: 2 });
  expect(drawImage).toHaveBeenLastCalledWith(image, 0, 0);
  expect(putImageData).not.toHaveBeenCalled();

  const values = grid.values.slice();
  values[32] = 100;
  values[65] = -1;
  const updated = { ...initial, grid: { ...grid, values, tiles: { ...grid.tiles, hashes: ["left", "right-C"] } } };
  rerender(<MapCanvas stale={false} view={VIEW} map={updated} />);
  expect(createImageData.mock.calls).toEqual([[1, 2]]);
  expect(putImageData).toHaveBeenCalledTimes(1);
  const [pixels, x, y] = putImageData.mock.calls[0]!;
  expect([x, y]).toEqual([32, 0]);
  expect([...pixels.data]).toEqual([85, 87, 91, 255, 66, 68, 73, 255]);
  expect(drawImage).toHaveBeenLastCalledWith(image, 0, 0);

  putImageData.mockClear();
  fireEvent.click(screen.getByRole("button", { name: "放大" }));
  expect(putImageData).not.toHaveBeenCalled();
  expect(drawImage).toHaveBeenLastCalledWith(image, 0, 0);

  rerender(<MapCanvas stale={false} view={VIEW} map={{ ...updated, resolution: updated.resolution * 2 }} />);
  expect(createImageData).toHaveBeenLastCalledWith(33, 2);
  expect(drawImage.mock.calls.at(-1)?.[0]).not.toBe(image);

  putImageData.mockClear();
  const legacy = { ...updated, grid: { width: grid.width, height: grid.height, values } };
  rerender(<MapCanvas stale={false} view={VIEW} map={legacy} />);
  expect(putImageData).toHaveBeenCalledExactlyOnceWith(expect.objectContaining({ width: 33, height: 2 }), 0, 0);
});

it("rebuilds same-shape raster images across versions and repaints only a changed candidate tile", () => {
  const createImageData = vi.fn((width: number, height: number) =>
    ({ data: new Uint8ClampedArray(width * height * 4), width, height }));
  const putImageData = vi.fn(), drawImage = vi.fn();
  const context = { createImageData, putImageData, drawImage, setTransform: vi.fn(), clearRect: vi.fn() };
  vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockReturnValue(context as unknown as CanvasRenderingContext2D);
  const values = new Int8Array(33).fill(1);
  values.set([0, 1, 2, 3, 4]);
  values[32] = 3;
  const grid = { width: 33, height: 1, values, rasterVersion: 2 as const,
    tiles: { size: 32, scope: {}, hashes: ["stable", "candidate"] } };
  const map = { ...ROTATED, resolution: .03, grid };
  const { rerender } = render(<MapCanvas stale={false} view={VIEW} map={map} />);
  expect([...putImageData.mock.calls[0]![0].data].slice(0, 20)).toEqual([
    66, 68, 73, 255, 216, 211, 203, 255, 174, 170, 166, 255, 135, 145, 159, 255, 37, 43, 53, 255,
  ]);
  const image = drawImage.mock.calls.at(-1)![0];
  putImageData.mockClear(); createImageData.mockClear();
  const changed = values.slice(); changed[32] = 1;
  const next = { ...map, grid: { ...grid, values: changed, tiles: { ...grid.tiles, hashes: ["stable", "free"] } } };
  rerender(<MapCanvas stale={false} view={VIEW} map={next} />);
  expect(createImageData.mock.calls).toEqual([[1, 1]]);
  expect(putImageData.mock.calls).toEqual([[expect.objectContaining({ data: new Uint8ClampedArray([216, 211, 203, 255]) }), 32, 0]]);
  expect(drawImage.mock.calls.at(-1)![0]).toBe(image);
  for (const rasterVersion of [1, 2] as const) {
    createImageData.mockClear();
    const previousImage = drawImage.mock.calls.at(-1)![0];
    // Identical shape, cell bytes and tile hashes must not reuse a different version's colors.
    rerender(<MapCanvas stale={false} view={VIEW} map={{ ...next, grid: { ...next.grid, rasterVersion } }} />);
    expect(createImageData.mock.calls).toEqual([[33, 1]]);
    expect(drawImage.mock.calls.at(-1)![0]).not.toBe(previousImage);
    expect([...putImageData.mock.calls.at(-1)![0].data].slice(0, 4)).toEqual(
      rasterVersion === 2 ? [66, 68, 73, 255] : [216, 211, 203, 255]);
  }
});

it("pins v2 reads, isolates cached versions and fetches only the candidate tile on refresh", async () => {
  const link = new FakeLink();
  let version: 1 | 2 = 1, candidate = 3, rightHash = "a", invalid = false;
  const identity = { robot_id: "robot-alpha", map_ref: MAP_REF, grid_id: "same-grid" };
  link.requestImpl = async () => {
    const delta = rightHash !== "a";
    return { data: { ...identity, width: 33, height: 1, resolution: .03,
      origin: { x: 0, y: 0, yaw: 0 }, tile_size: 32, raster_version: version,
      raster_batch: { read_id: rightHash, map_generation: "reference", offset: 0,
        base_grid_id: delta ? identity.grid_id : null },
      batchBytes: new Int8Array([...(delta ? [] : Array(36).fill(0)),0,0,0,1,invalid ? 100 : candidate]),
      batchEnd: 2,
    } };
  };
  const snap = snapshot({ map_generation: "reference", map_grid_id: "same-grid" });
  const { result, rerender } = renderHook(({ refresh }) => useWorkspaceMap(link, snap,
    { enabled: true, catalog: false, refresh }), { initialProps: { refresh: 0 } });
  const tiles = () => link.sent.filter(entry => entry.type === "map.manifest" && !(entry.payload as { raster_read: { release?: boolean } }).raster_read.release);
  await waitFor(() => expect(result.current.availability).toBe("ready"));
  expect(result.current.map?.grid?.rasterVersion).toBe(1);
  expect(tiles()).toHaveLength(1);
  version = 2;
  rerender({ refresh: 1 });
  await waitFor(() => expect(result.current.map?.grid?.rasterVersion).toBe(2));
  expect(tiles()).toHaveLength(2);
  expect(result.current.map?.resolution).toBe(.03);
  const previous = result.current.map;
  candidate = 1; rightHash = "b";
  rerender({ refresh: 2 });
  await waitFor(() => expect(result.current.map?.grid?.values[32]).toBe(1));
  expect(previous?.grid?.values[32]).toBe(3);
  expect(tiles()).toHaveLength(3);
  expect(tiles().at(-1)?.payload).toMatchObject({ raster_read: { base_grid_id: "same-grid" } });
  invalid = true; rightHash = "c";
  rerender({ refresh: 3 });
  await waitFor(() => expect(result.current.availability).toBe("raster_unavailable"));
  expect(result.current.map?.grid?.values[32]).toBe(1);
  expect(link.sent.filter(entry => entry.type === "map.manifest" &&
    (entry.payload as { raster_read?: { release?: boolean } }).raster_read?.release)).toHaveLength(4);
});

it("previews each 33×35 batch, preserves old frames and discards a bad edge delta", async () => {
  const link = new FakeLink();
  const putImageData = vi.fn();
  const context = { putImageData, drawImage: vi.fn(), setTransform: vi.fn(), clearRect: vi.fn(),
    createImageData: (width: number, height: number) =>
      ({ data: new Uint8ClampedArray(width * height * 4), width, height }) };
  vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockReturnValue(context as unknown as CanvasRenderingContext2D);
  const tile = (index: number, count: number, last: number) => [0, 0, 0, index, ...Array(count - 1).fill(0), last];
  const reads = {
    full: { base: null, batches: [
      { end: 1, bytes: tile(0, 1024, 0) },
      { end: 2, bytes: tile(1, 32, 1) },
      { end: 4, bytes: [...tile(2, 96, 0), ...tile(3, 3, 4)] },
    ] },
    // Same edge and illegal high nibble as the Python binary round trip.
    edge: { base: "full", batches: [{ end: 4, bytes: tile(3, 3, 0x34) }] },
    bad: { base: "edge", batches: [
      { end: 2, bytes: tile(1, 32, 4) },
      { end: 4, bytes: tile(3, 3, 0x40) },
    ] },
  };
  let resume!: () => void;
  let read: keyof typeof reads = "full";
  link.requestImpl = async (_type, payload) => {
    const { raster_read: cursor } = payload as { raster_read: { offset?: number; release?: boolean } };
    if (cursor.release) return { ok: true };
    const offset = cursor.offset ?? 0;
    const { base, batches } = reads[read];
    const batch = batches.find(part => part.end > offset)!;
    if (offset) await new Promise<void>(resolve => { resume = resolve; });
    return { data: { robot_id: "robot-alpha", map_ref: MAP_REF, grid_id: read,
      width: 33, height: 35, resolution: .03, origin: { x: 0, y: 0, yaw: 0 }, tile_size: 32,
      raster_version: 3, batchBytes: new Int8Array(batch.bytes), batchEnd: batch.end,
      raster_batch: { read_id: read, map_generation: "reference", offset, base_grid_id: base } } };
  };
  const snap = snapshot({ map_generation: "reference" });
  const { result, rerender } = renderHook(({ refresh }) => useWorkspaceMap(link, snap,
    { enabled: true, catalog: false, refresh }), { initialProps: { refresh: 0 } });
  await flush();
  const first = result.current.map!;
  const canvas = (map: OccupancySnapshot) => <MapCanvas stale={false} view={VIEW} map={map} />;
  const view = render(canvas(first));
  putImageData.mockClear();
  await act(async () => resume());
  const second = result.current.map!;
  expect(second).not.toBe(first);
  expect(second.grid?.values).toBe(first.grid?.values);
  expect(second.grid?.tiles?.hashes).toBe(first.grid?.tiles?.hashes);
  expect(result.current.availability).toBe("loading");
  view.rerender(canvas(second));
  expect(putImageData).toHaveBeenCalledExactlyOnceWith(expect.objectContaining({ width: 1, height: 32 }), 32, 0);
  putImageData.mockClear();
  await act(async () => resume());
  expect(result.current.availability).toBe("ready");
  view.rerender(canvas(result.current.map!));
  expect(putImageData.mock.calls.map(([, x, y]) => [x, y])).toEqual([[0, 32], [32, 32]]);
  expect(result.current.map?.grid?.values).toHaveLength(33 * 35);
  expect(result.current.map?.grid?.tiles?.pages).toBeUndefined();
  read = "edge";
  rerender({ refresh: 1 });
  await flush();
  const complete = result.current.map!;
  expect(complete.grid?.tiles?.hashes).toEqual(["full", "full", "full", "edge"]);
  expect(complete.grid?.values.at(-1)).toBe(4);
  view.rerender(canvas(complete));
  read = "bad";
  rerender({ refresh: 2 });
  await flush();
  view.rerender(canvas(result.current.map!));
  await act(async () => resume());
  expect(result.current.availability).toBe("raster_unavailable");
  expect(result.current.map).toBe(complete);
  expect(complete.grid?.values[31 * 33 + 32]).toBe(1);
  view.rerender(canvas(complete));
  const lastPixel = () => [...putImageData.mock.calls.at(-1)![0].data.slice(-4)];
  expect(lastPixel()).toEqual([216, 211, 203, 255]);
  view.rerender(canvas(first));
  expect(lastPixel()).toEqual([66, 68, 73, 255]);
  view.rerender(canvas(second));
  expect(lastPixel()).toEqual([216, 211, 203, 255]);
});

it("rejects a raster version change between binary batches without caching the partial grid", async () => {
  const link = new FakeLink();
  link.requestImpl = async (_type, payload) => {
    const body = payload as { raster_read?: { offset?: number; release?: boolean } };
    const offset = body.raster_read?.offset ?? 0;
    return { data: { robot_id: "robot-alpha", map_ref: MAP_REF, grid_id: "grid",
      width: 129 * 32, height: 1, resolution: .03, origin: { x: 0, y: 0, yaw: 0 }, tile_size: 32,
      raster_version: offset === 0 ? 2 : 1,
      raster_batch: { read_id: "cut", map_generation: "reference", offset, base_grid_id: null },
      batchBytes: new Int8Array(36), batchEnd: offset + 1,
    } };
  };
  const { result } = renderHook(() => useWorkspaceMap(link,
    snapshot({ map_grid_id: "grid", map_generation: "reference" }),
    { enabled: true, catalog: false, refresh: 0 }));
  await waitFor(() => expect(result.current.availability).toBe("raster_unavailable"));
  expect(result.current.map).toBeUndefined();
  expect(link.sent.some(entry => entry.type === "map.tile")).toBe(false);
  expect(link.sent.at(-1)?.payload).toMatchObject({ raster_read: { read_id: "cut", release: true } });
});

describe("map rotation", () => {
  const base = { map: ROTATED, stale: false, view: VIEW };
  const follow = () => screen.getByRole("button", { name: "车头朝上跟随" });
  const angle = (surface: HTMLElement) => Number(surface.dataset.rotation);

  it("rotates the raster frame and scan without committing a right drag, then inverts a left drag", () => {
    const onPick = vi.fn();
    const world = gridToWorld(ROTATED, 10, 10);
    render(<MapCanvas {...base} pickEnabled onPick={onPick} scanPoints={[world.x, world.y]} robot={{ ...world, yaw: 0 }} />);
    const surface = screen.getByRole("application");
    stubRect(surface);
    fireEvent.pointerDown(surface, { button: 2, clientX: 120 });
    fireEvent.pointerMove(surface, { clientX: 210 });
    fireEvent.pointerUp(surface, { button: 2, clientX: 210 });
    expect(onPick).not.toHaveBeenCalled();
    expect(angle(surface)).toBeCloseTo(Math.PI / 2);
    const screenPoint = gridToScreen({ ...VIEW, rotation: Math.PI / 2 }, ROTATED, 10, 10);
    expect(screenPoint.x).toBeCloseTo(320 + (world.y - VIEW.center.y) * VIEW.zoom);
    expect(screenPoint.y).toBeCloseTo(210 + (world.x - VIEW.center.x) * VIEW.zoom);
    expect(surface.querySelector('[data-marker="robot"]')?.getAttribute("transform"))
      .toBe(`translate(${screenPoint.x} ${screenPoint.y}) rotate(90)`);
    expect(screen.getByLabelText("当前扫描预览").querySelector("path")?.getAttribute("d"))
      .toContain(`M${screenPoint.x - 3} ${screenPoint.y}a`);
    fireEvent.pointerDown(surface, { clientX: screenPoint.x, clientY: screenPoint.y });
    fireEvent.pointerUp(surface, { clientX: screenPoint.x + 60, clientY: screenPoint.y });
    const pose = onPick.mock.calls[0]![0];
    expect(pose.x).toBeCloseTo(world.x);
    expect(pose.y).toBeCloseTo(world.y);
    expect(pose.yaw).toBeCloseTo(Math.PI / 2);
  });

  it("keeps a compass drag through click, zooms at the cursor, pans in screen axes and resets only rotation", () => {
    render(<MapCanvas {...base} />);
    const surface = screen.getByRole("application");
    stubRect(surface);
    const compass = screen.getByRole("button", { name: "指南针" });
    fireEvent.pointerDown(compass, { clientX: 10 });
    fireEvent.pointerMove(compass, { clientX: 100 });
    fireEvent.pointerUp(compass);
    fireEvent.click(compass, { detail: 1 });
    expect(angle(surface)).toBeCloseTo(Math.PI / 2);
    fireEvent.wheel(surface, { clientX: 440, clientY: 210, deltaY: -200 });
    const zoom = Number(surface.dataset.zoom);
    expect(Number(surface.dataset.centerY) + 120 / zoom).toBeCloseTo(VIEW.center.y + 1);
    fireEvent.keyDown(surface, { key: "ArrowRight" });
    const center = surface.dataset.centerY;
    expect(Number(center) + 80 / zoom).toBeCloseTo(VIEW.center.y + 1);
    fireEvent.click(follow());
    fireEvent.click(compass);
    expect(follow().getAttribute("aria-pressed")).toBe("false");
    expect(angle(surface)).toBe(0);
    expect(surface.dataset.centerY).toBe(center);
    expect(Number(surface.dataset.zoom)).toBe(zoom);
  });

  it("retires the initial touch pick and handles cumulative native gestures without stale commits", () => {
    const onPick = vi.fn();
    const { rerender } = render(<MapCanvas {...base} pickEnabled onPick={onPick} />);
    const surface = screen.getByRole("application");
    const a = { pointerType: "touch", pointerId: 1, clientX: 50, clientY: 50 };
    const b = { ...a, pointerId: 2, clientX: 100 };
    fireEvent.pointerDown(surface, a);
    fireEvent.pointerDown(surface, b);
    fireEvent.pointerMove(surface, { ...b, clientX: 50, clientY: 100 });
    fireEvent.pointerCancel(surface, b);
    fireEvent.pointerUp(surface, a);
    expect(angle(surface)).toBeCloseTo(Math.PI / 2);
    fireEvent.pointerDown(surface, { pointerId: 3 });
    fireEvent(surface, new Event("gesturestart"));
    for (const rotation of [-15, -60]) fireEvent(surface, Object.assign(new Event("gesturechange"), { rotation }));
    fireEvent(surface, new Event("gestureend"));
    fireEvent.pointerUp(surface, { pointerId: 3 });
    expect(angle(surface)).toBeCloseTo(Math.PI / 6);
    fireEvent.pointerDown(surface, { pointerId: 4 });
    rerender(<MapCanvas {...base} map={{ ...ROTATED, map_ref: { ...MAP_REF, reference_revision: 4 } }} pickEnabled onPick={onPick} />);
    fireEvent.pointerUp(surface, { pointerId: 4 });
    expect(angle(surface)).toBe(0);
    expect(onPick).not.toHaveBeenCalled();
    fireEvent.pointerDown(surface, { pointerId: 5 });
    fireEvent.pointerUp(surface, { pointerId: 5 });
    expect(onPick).toHaveBeenCalledOnce();
  });

  it("lets a second finger take over a waypoint while preserving single activation", () => {
    const onAddWaypoint = vi.fn();
    const onPick = vi.fn();
    render(<MapCanvas {...base} pickEnabled onPick={onPick} onAddWaypoint={onAddWaypoint}
      waypointMarkers={[{ waypoint_id: "A", ...VIEW.center }]} />);
    const surface = screen.getByRole("application");
    const waypoint = screen.getByRole("button", { name: "添加地图航点 A" });
    const first = { pointerType: "touch", pointerId: 1, clientX: 320, clientY: 210 };
    const other = { ...first, pointerId: 2, clientX: 420 };
    fireEvent.pointerDown(waypoint, first);
    fireEvent.pointerDown(surface, other);
    fireEvent.pointerMove(surface, { ...other, clientX: 320, clientY: 310 });
    fireEvent.pointerUp(surface, first);
    fireEvent.pointerUp(surface, other);
    expect(angle(surface)).toBeCloseTo(Math.PI / 2);
    expect(onPick).not.toHaveBeenCalled();
    expect(onAddWaypoint).not.toHaveBeenCalled();
    fireEvent.keyDown(waypoint, { key: "Enter" });
    expect(onAddWaypoint).toHaveBeenCalledExactlyOnceWith("A");
    expect(onPick).not.toHaveBeenCalled();
  });

  it("follows across the angle boundary, freezes for picks and missing poses, and yields to manual control", () => {
    vi.useFakeTimers();
    try {
      const onPick = vi.fn();
      const renderMap = (pose: Pose | null) =>
        <MapCanvas {...base} followPose={pose} pickEnabled onPick={onPick} />;
      const start = { x: 5, y: 3, yaw: -Math.PI / 2 - .05 };
      const end = { x: 9, y: 4, yaw: -Math.PI / 2 + .05 };
      const { rerender } = render(renderMap(start));
      const surface = screen.getByRole("application");
      const tick = () => {
        for (let frame = 0; frame < 80; frame++) act(() => vi.advanceTimersByTime(16));
      };
      fireEvent.click(follow());
      tick();
      expect(angle(surface)).toBeCloseTo(Math.PI - .05);
      fireEvent.wheel(surface, { clientX: 40, deltaY: -100 });
      expect(Number(surface.dataset.centerX)).toBe(5);
      fireEvent.pointerDown(surface, { clientX: 320, clientY: 210 });
      rerender(renderMap(end));
      tick();
      expect(Number(surface.dataset.centerX)).toBe(5);
      fireEvent.pointerUp(surface, { clientX: 420, clientY: 210 });
      expect(onPick).toHaveBeenCalledWith({ x: 5, y: 3, yaw: expect.closeTo(Math.PI - .05) });
      act(() => vi.advanceTimersByTime(32));
      expect(angle(surface)).toBeGreaterThan(Math.PI - .05);
      const partial = surface.dataset.centerX;
      rerender(renderMap(null));
      tick();
      expect(surface.dataset.centerX).toBe(partial);
      rerender(renderMap(end));
      tick();
      expect(Number(surface.dataset.centerX)).toBe(9);
      expect(angle(surface)).toBeCloseTo(-Math.PI + .05);
      fireEvent.click(follow());
      expect(angle(surface)).toBeCloseTo(-Math.PI + .05);
      fireEvent.click(follow());
      fireEvent.keyDown(surface, { key: "ArrowUp" });
      expect(follow().getAttribute("aria-pressed")).toBe("false");
      fireEvent.click(follow());
      fireEvent.click(screen.getByRole("button", { name: "适应窗口" }));
      expect(follow().getAttribute("aria-pressed")).toBe("false");
    } finally {
      vi.useRealTimers();
    }
  });
});
