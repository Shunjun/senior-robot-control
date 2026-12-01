import { act, cleanup, fireEvent, render, screen, waitFor } from '@testing-library/react';
import { afterEach, expect, it, vi } from 'vitest';
import type { LogPage, VehicleLogPort } from '../../api/vehicleState';
import { VehicleLogs } from './VehicleLogs';
import { RobotClient, type SocketLike } from '../../api/client';
import type { ModuleRecoverySnapshot } from '../../api/protocol';
afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
});
function page(first: number, last: number, more = false): LogPage {
  return {
    entries: Array.from({ length: last - first + 1 }, (_, i) => ({
      sequence: first + i,
      kind: 'event' as const,
      level: 'INFO' as const,
      module: 'motion',
      summary: `记录 ${first + i}`,
      detail: '<img src=x onerror=alert(1)>',
      fields_json: '{}',
      source_utc: 1000,
      received_utc: 1001,
      request_id: null,
      task_id: null,
      loss_reason: null,
      loss_count: 0
    })),
    gaps: [],
    next_cursor: last,
    high_water: more ? last + 1 : last,
    has_more: more,
    scanned: last - first + 1
  };
}
it('keeps cursor/gap with pagination and escapes detail text', async () => {
  const queries: unknown[] = [];
  const port: VehicleLogPort = {
    query: async query => {
      queries.push(query);
      return query.after === 0 ? {
        ...page(1, 2, true), gaps: [{
          reason: 'evicted',
          count: 4,
          after: 0,
          through: 0,
          durable: true
        }]
      } : page(3, 3);
    }, follow: () => () => {
    }, download: async () => ({
      data: '',
      next_cursor: 0,
      has_more: false,
      gaps: []
    })
  };
  render(<VehicleLogs port={port} enabled />);
  await screen.findByText('记录 1');
  expect(screen.getByText(/日志缺口：evicted/)).toBeTruthy();
  expect(document.querySelector('img')).toBeNull();
  fireEvent.click(screen.getByRole('button', { name: '下一页历史' }));
  await screen.findByText('记录 3');
  expect(queries[1]).toMatchObject({ after: 2, limit: 200 });
  expect(screen.getAllByText(/接收/).length).toBeGreaterThan(1);
});
it('bounds the browser window and pauses only its independent subscription', async () => {
  let receive!: (page: LogPage) => void;
  const close = vi.fn();
  const port: VehicleLogPort = {
    query: async () => page(1, 1), follow: (_query, callback) => {
      receive = callback;
      return close;
    }, download: async () => ({
      data: '',
      next_cursor: 0,
      has_more: false,
      gaps: []
    })
  };
  render(<VehicleLogs port={port} enabled />);
  await screen.findByText('记录 1');
  fireEvent.click(screen.getByRole('button', { name: '继续跟随' }));
  for (let i = 0;i < 6;i++) await act(async () => receive(page(2 + 200 * i, 201 + 200 * i)));
  expect(screen.getByText(/当前 1000 条/)).toBeTruthy();
  expect(screen.getByText(/浏览器窗口已裁剪/)).toBeTruthy();
  expect(screen.queryByText('记录 1')).toBeNull();
  fireEvent.click(screen.getByRole('button', { name: '暂停跟随' }));
  expect(close).toHaveBeenCalledOnce();
});
it('reports bounded segmented download and keeps its continuation cursor', async () => {
  const download = vi.fn(async () => ({
    data: '{}\n',
    next_cursor: 3,
    has_more: true,
    gaps: []
  }));
  const create = vi.fn(() => 'blob:test');
  Object.defineProperty(URL, 'createObjectURL', { configurable: true, value: create });
  Object.defineProperty(URL, 'revokeObjectURL', { configurable: true, value: vi.fn() });
  const click = vi.spyOn(HTMLAnchorElement.prototype, 'click').mockImplementation(() => {
  });
  const port: VehicleLogPort = {
    query: async () => page(1, 1), follow: () => () => {
    }, download
  };
  render(<VehicleLogs port={port} enabled />);
  await screen.findByText('记录 1');
  fireEvent.click(screen.getByRole('button', { name: '下载当前条件' }));
  await screen.findByRole('button', { name: '下载下一段' });
  fireEvent.click(screen.getByRole('button', { name: '下载下一段' }));
  await waitFor(() => expect(download.mock.calls).toHaveLength(2));
  expect(download.mock.calls[1]).toEqual([expect.objectContaining({ after: 3 })]);
  expect(create).toHaveBeenCalled();
  click.mockRestore();
});

it('keeps management visible without motion/log connection and waits past accepted', async () => {
  const state: import('../../api/protocol').ModuleRecoveryState = {module_id:'camera_capture', phase:'exhausted', retries_used:3, retry_limit:3, owner_epoch:2, state_revision:7, failure_id:'f1', root_cause_module:null, last_error_at:1000, reason:'camera missing', can_restart:true, restart_block_reason:null};
  let view: import('../../api/client').RecoveryView = {scope:'robot:3:run1', connected:true, unavailableReason:null, snapshot:{service_run_id:'run1', capability:'module.recovery.v1', modules:[state]}};
  const listeners = new Set<() => void>();
  const receipt: import('../../api/protocol').ModuleRestartReceipt = {restart_id:'r1', module_id:'camera_capture', service_run_id:'run1', status:'accepted', state_revision:8};
  let finish!: (value: import('../../api/protocol').ModuleRestartResult) => void;
  const recovery: import('../../api/client').ModuleRecoveryPort = {getSnapshot:() => view, subscribe: fn => {listeners.add(fn); return () => {listeners.delete(fn);};}, status:async () => view.snapshot!, restart:vi.fn(async () => receipt), result:vi.fn(() => new Promise<import('../../api/protocol').ModuleRestartResult>(resolve => {finish=resolve;}))};
  const {rerender} = render(<VehicleLogs port={null} enabled={false} recovery={recovery} scopeKey="robot:3:run1" />);
  await screen.findByText('camera missing');
  fireEvent.click(screen.getByRole('button', {name:'重启相机采集'}));
  await screen.findByText(/已受理，等待真实恢复/);
  expect(screen.getByRole<HTMLButtonElement>('button', {name:'重启相机采集'}).disabled).toBe(true);
  await act(async () => finish({receipt, status:'recovered', state:{...state, phase:'idle', can_restart:false, state_revision:9}}));
  await screen.findByText(/等待开启视频/);
  expect(recovery.restart).toHaveBeenCalledOnce();
  const body = vi.mocked(recovery.restart).mock.calls[0]![0];
  expect(body.restart_id).toMatch(/^[a-zA-Z0-9_-]{1,32}$/);
  view = {...view, snapshot:{...view.snapshot!,modules:[{...state,state_revision:10}]}};
  await act(async () => listeners.forEach(fn=>fn()));
  fireEvent.click(screen.getByRole('button', {name:'重启相机采集'}));
  await waitFor(()=>expect(recovery.result).toHaveBeenCalledTimes(2));
  await act(async()=>finish({receipt,status:'exhausted',state:{...state,state_revision:11}}));
  await screen.findByText(/再次耗尽，请检查硬件后重试/);
  fireEvent.click(screen.getByRole('button', {name:'重启相机采集'}));
  await waitFor(()=>expect(recovery.result).toHaveBeenCalledTimes(3));
  view = {...view, scope:'other:4:run2', snapshot:null, connected:false};
  rerender(<VehicleLogs port={null} enabled={false} recovery={recovery} scopeKey="other:4:run2" />);
  await act(async()=>finish({receipt,status:'recovered',state:{...state,phase:'healthy',state_revision:12}}));
  expect(screen.queryByText('camera missing')).toBeNull();
  expect(screen.queryByText('模块已恢复')).toBeNull();
});

it('clears a temporary management query error after the next successful status read', async () => {
  vi.useFakeTimers();
  const snapshot: import('../../api/protocol').ModuleRecoverySnapshot = {service_run_id:'run1',capability:'module.recovery.v1',modules:[]};
  const view: import('../../api/client').RecoveryView = {scope:'robot:3:run1',connected:true,snapshot,unavailableReason:null};
  const status=vi.fn<import('../../api/client').ModuleRecoveryPort['status']>()
    .mockRejectedValueOnce(new Error('temporary'))
    .mockResolvedValue(snapshot);
  const recovery: import('../../api/client').ModuleRecoveryPort = {getSnapshot:()=>view,subscribe:()=>()=>{},status,restart:async()=>{throw new Error('unused');},result:async()=>{throw new Error('unused');}};
  try {
    render(<VehicleLogs port={null} enabled={false} recovery={recovery} scopeKey={view.scope}/>);
    await act(async()=>{});
    expect(screen.getByText('模块状态查询失败，请检查管理连接')).toBeTruthy();
    await act(async()=>{await vi.advanceTimersByTimeAsync(1000);});
    expect(status).toHaveBeenCalledTimes(2);
    expect(screen.queryByText('模块状态查询失败，请检查管理连接')).toBeNull();
  } finally {cleanup();vi.useRealTimers();}
});

class RecoverySocket implements SocketLike {
  readyState = 0;
  bufferedAmount = 0;
  sent: Record<string, unknown>[] = [];
  onopen: (() => void) | null = null;
  onmessage: ((event: {data: unknown}) => void) | null = null;
  onclose: ((event: {code: number}) => void) | null = null;
  onerror: (() => void) | null = null;
  send(data: string) { this.sent.push(JSON.parse(data) as Record<string, unknown>); }
  close() { this.readyState = 3; }
  receive(value: unknown) { this.onmessage?.({data: JSON.stringify(value)}); }
  respond(snapshot: ModuleRecoverySnapshot) {
    const request = this.sent.at(-1)!;
    expect(request.type).toBe('module.status');
    this.receive({...request, type: 'response', payload: {request_type: request.type, ok: true, data: snapshot}});
  }
}

function recoverySnapshot(failureId: string, reason = 'camera missing', revision = 7): ModuleRecoverySnapshot {
  return {service_run_id: 'run1', capability: 'module.recovery.v1', modules: [{
    module_id: 'camera_capture', phase: 'exhausted', retries_used: 3, retry_limit: 3,
    owner_epoch: 2, state_revision: revision, failure_id: failureId, root_cause_module: null,
    last_error_at: 1000, reason, can_restart: true, restart_block_reason: null,
  }]};
}

async function connectRecovery(client: RobotClient, socket: RecoverySocket, snapshot: ModuleRecoverySnapshot) {
  const opening = client.connect('robot');
  socket.readyState = 1;
  socket.onopen?.();
  await opening;
  socket.receive({v: 1, type: 'control.connection', robot_id: 'robot', connection_epoch: 3});
  const status = client.recovery.status();
  socket.respond(snapshot);
  await status;
}

function spyOnRecoveryScroll() {
  const descriptor = Object.getOwnPropertyDescriptor(HTMLElement.prototype, 'scrollIntoView');
  const scroll = vi.fn<(options?: boolean | ScrollIntoViewOptions) => void>();
  Object.defineProperty(HTMLElement.prototype, 'scrollIntoView', {configurable: true, value: scroll});
  return {scroll, restore: () => {
    if (descriptor) Object.defineProperty(HTMLElement.prototype, 'scrollIntoView', descriptor);
    else Reflect.deleteProperty(HTMLElement.prototype, 'scrollIntoView');
  }};
}

it('scrolls once while real recovery polling refreshes the card and an equal target is recreated', async () => {
  vi.useFakeTimers();
  const {scroll, restore} = spyOnRecoveryScroll();
  const socket = new RecoverySocket();
  const client = new RobotClient({socketFactory: () => socket});
  try {
    await connectRecovery(client, socket, recoverySnapshot('f1'));
    const scope = client.recovery.getSnapshot().scope;
    const target = {scope, moduleId: 'camera_capture' as const, failureId: 'f1'};
    const {rerender} = render(<VehicleLogs port={null} enabled={false} recovery={client.recovery} scopeKey={scope} target={target}/>);
    expect(scroll).toHaveBeenCalledOnce();
    expect(scroll).toHaveBeenCalledWith({block: 'nearest'});
    expect(scroll.mock.contexts[0]).toBe(document.getElementById('recovery-camera_capture'));
    await act(async () => socket.respond(recoverySnapshot('f1', 'first refresh', 8)));
    expect(screen.getByText('first refresh')).toBeTruthy();
    expect(scroll).toHaveBeenCalledOnce();
    rerender(<VehicleLogs port={null} enabled={false} recovery={client.recovery} scopeKey={scope} target={{...target}}/>);
    expect(scroll).toHaveBeenCalledOnce();
    for (const revision of [9, 10]) {
      await act(async () => { await vi.advanceTimersByTimeAsync(1000); });
      await act(async () => socket.respond(recoverySnapshot('f1', `refresh ${revision}`, revision)));
      expect(screen.getByText(`refresh ${revision}`)).toBeTruthy();
      expect(scroll).toHaveBeenCalledOnce();
    }
    expect(socket.sent.filter(request => request.type === 'module.status')).toHaveLength(4);
    expect(document.getElementById('recovery-camera_capture')?.dataset.target).toBe('true');
  } finally {cleanup(); client.disconnect(); restore(); vi.useRealTimers();}
});

it('waits for the matching failure card before scrolling once across later status refreshes', async () => {
  vi.useFakeTimers();
  const {scroll, restore} = spyOnRecoveryScroll();
  const socket = new RecoverySocket();
  const client = new RobotClient({socketFactory: () => socket});
  try {
    await connectRecovery(client, socket, {...recoverySnapshot('f0'), modules: []});
    const scope = client.recovery.getSnapshot().scope;
    render(<VehicleLogs port={null} enabled={false} recovery={client.recovery} scopeKey={scope}
      target={{scope, moduleId: 'camera_capture', failureId: 'f1'}}/>);
    expect(scroll).not.toHaveBeenCalled();
    expect(document.getElementById('recovery-camera_capture')).toBeNull();
    await act(async () => socket.respond(recoverySnapshot('f0', 'old failure', 8)));
    expect(scroll).not.toHaveBeenCalled();
    expect(document.getElementById('recovery-camera_capture')?.dataset.target).toBeUndefined();
    await act(async () => { await vi.advanceTimersByTimeAsync(1000); });
    await act(async () => socket.respond(recoverySnapshot('f1', 'target arrived', 9)));
    expect(screen.getByText('target arrived')).toBeTruthy();
    expect(document.getElementById('recovery-camera_capture')?.dataset.target).toBe('true');
    expect(scroll).toHaveBeenCalledOnce();
    await act(async () => { await vi.advanceTimersByTimeAsync(1000); });
    await act(async () => socket.respond(recoverySnapshot('f1', 'target refreshed', 10)));
    expect(screen.getByText('target refreshed')).toBeTruthy();
    expect(scroll).toHaveBeenCalledOnce();
  } finally {cleanup(); client.disconnect(); restore(); vi.useRealTimers();}
});

it('scrolls for a changed failure intent and rejects a target from the previous connection scope', async () => {
  vi.useFakeTimers();
  const {scroll, restore} = spyOnRecoveryScroll();
  const socket = new RecoverySocket();
  const client = new RobotClient({socketFactory: () => socket});
  try {
    await connectRecovery(client, socket, recoverySnapshot('f1'));
    const scope = client.recovery.getSnapshot().scope;
    const target = {scope, moduleId: 'camera_capture' as const, failureId: 'f1'};
    const {rerender} = render(<VehicleLogs port={null} enabled={false} recovery={client.recovery} scopeKey={scope} target={target}/>);
    expect(scroll).toHaveBeenCalledOnce();
    await act(async () => socket.respond(recoverySnapshot('f1')));
    rerender(<VehicleLogs port={null} enabled={false} recovery={client.recovery} scopeKey={scope} target={{...target, failureId: 'f2'}}/>);
    expect(document.getElementById('recovery-camera_capture')?.dataset.target).toBeUndefined();
    expect(scroll).toHaveBeenCalledOnce();
    rerender(<VehicleLogs port={null} enabled={false} recovery={client.recovery} scopeKey={scope} target={target}/>);
    expect(scroll).toHaveBeenCalledTimes(2);
    rerender(<VehicleLogs port={null} enabled={false} recovery={client.recovery} scopeKey={scope} target={{...target, failureId: 'f2'}}/>);
    await act(async () => { await vi.advanceTimersByTimeAsync(1000); });
    await act(async () => socket.respond(recoverySnapshot('f2', 'new failure', 8)));
    expect(document.getElementById('recovery-camera_capture')?.dataset.target).toBe('true');
    expect(scroll).toHaveBeenCalledTimes(3);
    rerender(<VehicleLogs port={null} enabled={false} recovery={client.recovery} scopeKey={scope} target={null}/>);
    rerender(<VehicleLogs port={null} enabled={false} recovery={client.recovery} scopeKey={scope} target={{...target, failureId: 'f2'}}/>);
    expect(scroll).toHaveBeenCalledTimes(4);
    await act(async () => socket.receive({v: 1, type: 'control.connection', robot_id: 'robot', connection_epoch: 4}));
    const status = client.recovery.status();
    await act(async () => socket.respond(recoverySnapshot('f2', 'new connection', 9)));
    await status;
    const nextScope = client.recovery.getSnapshot().scope;
    expect(nextScope).not.toBe(scope);
    rerender(<VehicleLogs port={null} enabled={false} recovery={client.recovery} scopeKey={nextScope} target={{...target, failureId: 'f2'}}/>);
    expect(screen.getByText('new connection')).toBeTruthy();
    expect(document.getElementById('recovery-camera_capture')?.dataset.target).toBeUndefined();
    expect(scroll).toHaveBeenCalledTimes(4);
    rerender(<VehicleLogs port={null} enabled={false} recovery={client.recovery} scopeKey={nextScope} target={{...target, scope: nextScope, failureId: 'f2'}}/>);
    expect(document.getElementById('recovery-camera_capture')?.dataset.target).toBe('true');
    expect(scroll).toHaveBeenCalledTimes(5);
  } finally {cleanup(); client.disconnect(); restore(); vi.useRealTimers();}
});
