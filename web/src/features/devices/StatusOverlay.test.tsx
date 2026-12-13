import { act, cleanup, render, screen } from '@testing-library/react';
import { afterEach, expect, it, vi } from 'vitest';
import type { RobotSnapshot } from '../../api/protocol';
import type { VehicleTelemetry } from '../../api/vehicleState';
import { decodeVehicleFrame } from '../../api/vehicleState';
import { runtime, testPort } from '../../api/vehicleState.testUtils';
import { SpeedUnitContext } from '../../display/speedUnits';
import { StatusOverlay } from './StatusOverlay';

const chart = vi.hoisted(() => ({ setOption: vi.fn(), resize: vi.fn(), dispose: vi.fn() }));
vi.mock('./charts', () => ({ init: () => chart, chartTheme: 'dark' }));
afterEach(() => { cleanup(); vi.restoreAllMocks(); vi.unstubAllGlobals(); vi.clearAllMocks(); });
const snapshot: RobotSnapshot = {
  robot_id: 'robot', connected: true, localized: false, map_ref: null,
  home: null, home_revision: 0, task_revision: 0, runnable_task_ids: [], execution_status: 'idle',
  collected_at: 1, last_synced_at: 1, stale: false,
};
const sample: VehicleTelemetry = {
  schema: 1, source_id: 'native-test', sequence: 1, body_frame: 'base_footprint',
  linear_unit: 'm/s', angular_unit: 'rad/s', attitude_unit: 'rad',
  interval_start_ns: '1700000000000000000', interval_end_ns: '1700000000127000003',
  valid: true, reason: 'qualified', vx_mps: -.24, vy_mps: .03, wz_rad_s: -.12,
  imu_stamp_ns: '1700000000111111111', imu_frame: 'gyro_link', pitch_rad: .23, roll_rad: -.13,
};
function chartValues(): (number | null)[] {
  return chart.setOption.mock.lastCall?.[0].series[0].data ?? [];
}
function mountChart() {
  vi.spyOn(HTMLElement.prototype, 'clientWidth', 'get').mockReturnValue(270);
  vi.stubGlobal('ResizeObserver', class { observe() {} disconnect() {} });
}
it('shows signed native speed and same-window turn, independent attitude, and distinct wheel speed', () => {
  mountChart();
  const port = testPort();
  port.update(runtime({ sequence: 2, vehicle_telemetry: sample, wheel_linear_mps: .8 }), true);
  const view = (unit: 'm/s' | 'km/h') => <SpeedUnitContext value={unit}><StatusOverlay
    snapshot={snapshot} port={port} tab="motion" onTabChange={() => {}} performanceExpired={false} visible
  /></SpeedUnitContext>;
  const { rerender } = render(view('m/s'));
  expect(screen.getByText('雷达纵向速度')).toBeTruthy();
  expect(screen.getByText('-0.12')).toBeTruthy();
  expect(screen.getByText('13.2°')).toBeTruthy();
  expect(screen.getByText('-7.4°')).toBeTruthy();
  expect(screen.getByText(/轮速 0.80 m\/s/)).toBeTruthy();
  expect(chartValues()).toEqual([-.24]);
  act(() => port.update(runtime({ sequence: 3, vehicle_telemetry: { ...sample }, wheel_linear_mps: .9 }), true));
  expect(chartValues()).toEqual([-.24]);
  rerender(view('km/h'));
  expect(chartValues()).toEqual([-.24 * 3.6]);
  expect(screen.getByText(/轮速 3.24 km\/h/)).toBeTruthy();
  act(() => port.update(runtime({ sequence: 4, vehicle_telemetry: { ...sample, sequence: 2, vx_mps: 0, wz_rad_s: 0 } }), true));
  expect(chartValues()).toEqual([-.24 * 3.6, 0]);
});
it('keeps missing native values unavailable and preserves old-message speed/chart behavior', () => {
  mountChart();
  const port = testPort();
  port.update(runtime({ sequence: 2, vehicle_telemetry: { ...sample, valid: false, reason: 'initializing',
    interval_start_ns: null, vx_mps: null, vy_mps: null, wz_rad_s: null,
    imu_stamp_ns: null, imu_frame: null, pitch_rad: null, roll_rad: null }, wheel_linear_mps: .8 }), true);
  render(<StatusOverlay snapshot={snapshot} port={port} tab="motion" onTabChange={() => {}} performanceExpired={false} visible />);
  expect(chartValues()).toEqual([null]);
  expect(screen.getAllByText('不可用').length).toBeGreaterThanOrEqual(4);
  act(() => port.update(runtime({ sequence: 3, wheel_linear_mps: -.3 }), true));
  expect(screen.queryByText('雷达纵向速度')).toBeNull();
  expect(chartValues()).toEqual([null, -.3]);
  act(() => port.update(runtime({ sequence: 4, wheel_linear_mps: -.2 }), true));
  expect(chartValues()).toEqual([null, -.3, -.2]);
  expect(screen.getByText('最近速度 · 轮速')).toBeTruthy();
});
it('retains exact native stamps and nulls through the actual vehicle decoder', () => {
  const decoded = decodeVehicleFrame(runtime({ vehicle_telemetry: sample }));
  expect(decoded.vehicle_telemetry).toEqual(sample);
  expect(decodeVehicleFrame(runtime()).vehicle_telemetry).toBeUndefined();
  expect(decodeVehicleFrame(runtime({ vehicle_telemetry: null })).vehicle_telemetry).toBeNull();
  const imu_yaw = { stamp_ns: '1700000000111111113', rad: -.25 };
  for (const value of [imu_yaw, null]) {
    const telemetry = { ...sample, imu_yaw: value };
    expect(decodeVehicleFrame(runtime({ vehicle_telemetry: telemetry })).vehicle_telemetry).toEqual(telemetry);
  }
  for (const invalid of [{ rad: 1 }, { ...imu_yaw, rad: Infinity }, { ...imu_yaw, stamp_ns: '1e9' }]) {
    expect(() => decodeVehicleFrame({ ...runtime(), vehicle_telemetry: { ...sample, imu_yaw: invalid } })).toThrow();
  }
});

it('keeps gyro yaw independent of localization, sweep matching and quaternion attitude', () => {
  const port = testPort();
  const gyroOnly = { ...sample, valid: false, reason: 'initializing', interval_start_ns: null,
    vx_mps: null, vy_mps: null, wz_rad_s: null, imu_stamp_ns: null, imu_frame: null,
    pitch_rad: null, roll_rad: null, imu_yaw: { stamp_ns: '1700000000111111113', rad: Math.PI / 2 } };
  port.update(runtime({ sequence: 2, vehicle_telemetry: gyroOnly }), true);
  const view = (state: RobotSnapshot) => <StatusOverlay snapshot={state} port={port} tab="motion"
    onTabChange={() => {}} performanceExpired={false} visible />;
  const { container, rerender } = render(view(snapshot));
  const yaw = () => screen.getByText('Yaw 相对转角').nextElementSibling?.textContent;
  const arrow = () => container.querySelector('.status-overlay-heading')?.previousElementSibling
    ?.querySelector('svg')?.style.transform;
  expect(yaw()).toBe('90.0°');
  expect(arrow()).toBe('rotate(0deg)');
  const mapped = { ...snapshot, localized: true, map_generation: 'other', robot_pose: { x: 1, y: 2, yaw: -.5 } };
  rerender(view(mapped));
  expect(yaw()).toBe('90.0°');
  rerender(view({ ...mapped, stale: true }));
  expect(yaw()).toBe('不可用');
  rerender(view(mapped));
  act(() => port.update(runtime({ sequence: 3, vehicle_telemetry: { ...sample, imu_yaw: null } }), true));
  expect(yaw()).toBe('不可用');
  expect(arrow()).toBe('');
  act(() => port.update(runtime({ sequence: 4, vehicle_telemetry: sample }), true));
  expect(yaw()).toBe('不可用');
  act(() => port.update(runtime({ sequence: 5, vehicle_telemetry: { ...sample,
    imu_yaw: { stamp_ns: '1700000000111111114', rad: 0 } } }), true));
  expect(yaw()).toBe('0.0°');
  expect(arrow()).toBe('rotate(90deg)');
});
