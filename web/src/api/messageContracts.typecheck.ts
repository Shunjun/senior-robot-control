import type { RobotLink } from './client';
import type { OutputFor, RequestArgs, RequestPayloads } from './generated/messages';
import type { MapTile } from './workspace';
import type { DrivingSettings, VehiclePort } from './vehicleState';

/** Compile-only examples: never executed. tsc must consume every expected error. */
export async function messageContractChecks(link: RobotLink, vehicle: VehiclePort, driving: DrivingSettings) {
  const home = { map_id: 'map', reference_revision: 1, expected_generation: 2, x: 0, y: 0, yaw: 0 };
  // @ts-expect-error map.home requires the optimistic home revision.
  void link.request('map.home', { operation_id: 'home', body: home });
  void link.request('map.home', { operation_id: 'home', body: { ...home, expected_home_revision: 3 } });
  const task = await link.request('task.get', { map_ref: { map_id: 'map', reference_revision: 1 }, task_id: 'task' });
  if (task.ok) {
    // @ts-expect-error a successful task DTO cannot be consumed as a map tile.
    const tile: MapTile = task.data;
    void tile;
  }
  // @ts-expect-error logging values cannot be driving values.
  void link.request('settings.apply', { request_id: 'settings', expected_version: 1, group: 'logging', values: driving, restore_defaults: false });
  // @ts-expect-error explicitly widening the tuple union cannot break group/value correlation.
  void link.request<RequestArgs>('settings.apply', { request_id: 'settings', expected_version: 1, group: 'logging', values: driving, restore_defaults: false });
  // @ts-expect-error the VehiclePort entry point preserves the same correlation.
  void vehicle.settingsApply({ request_id: 'settings', expected_version: 1, group: 'logging', values: driving, restore_defaults: false });
  // @ts-expect-error a caller cannot choose a response DTO as the generic argument.
  void link.request<MapTile>('task.get', { map_ref: { map_id: 'map', reference_revision: 1 }, task_id: 'task' });
  const logging: RequestPayloads['settings.apply'] = { request_id: 'settings', expected_version: 1, group: 'logging', values: { level: 'INFO' }, restore_defaults: false };
  void link.request('settings.apply', logging);
  const nullSettings: OutputFor<'response'> = {
    v: 1, robot_id: 'robot', session_id: 'web', connection_epoch: 1,
    request_id: 'settings-result', seq: 1, expires_at: 1, type: 'response',
    payload: { request_type: 'settings.result', ok: true, error: null, status: null, operation_id: null, data: null },
  };
  void nullSettings;
  const manifest: OutputFor<'response'> = {
    v: 1, robot_id: 'robot', session_id: 'web', connection_epoch: 1,
    request_id: 'manifest', seq: 1, expires_at: 1, type: 'response',
    payload: { request_type: 'map.manifest', ok: true, error: null, status: null, operation_id: null,
      data: { robot_id: 'robot', map_ref: { map_id: 'map', reference_revision: 1 }, grid_id: 'grid', width: 1, height: 1, resolution: 0.1, origin: { x: 0, y: 0, yaw: 0 }, tile_size: 32 } },
  };
  void manifest;
  link.sendVideoSignal?.('video.answer', { sdp: 'answer' });
  // @ts-expect-error video signaling preserves kind/payload correlation.
  link.sendVideoSignal?.('video.answer', { candidate: 'candidate:fixture' });
}
