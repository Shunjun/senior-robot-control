import { afterEach, expect, it, vi } from 'vitest';
import { RobotClient, type SocketLike } from './client';
import { runtime } from './vehicleState.testUtils';
import { parseControlConnection, parseInbound, parseVideoInbound, decodeModuleRecoverySnapshot } from './protocol';
import { ManualController } from '../features/drive/ManualController';
class Socket implements SocketLike {
  readyState = 0;
  bufferedAmount = 0;
  sent: Record<string, unknown>[] = [];
  onopen: (() => void) | null = null;
  onmessage: ((event: {
    data: unknown;
  }) => void) | null = null;
  onclose: ((event: {
    code: number;
  }) => void) | null = null;
  onerror: (() => void) | null = null;
  send(data: string): void {
    this.sent.push(JSON.parse(data) as Record<string, unknown>);
  }
  close(): void {
    this.readyState = 3;
  }
  receive(value: unknown): void {
    this.onmessage?.({ data: JSON.stringify(value) });
  }
}
async function connected() {
  const socket = new Socket(), client = new RobotClient({ socketFactory: () => socket, requestTimeoutMs: 120000, staleAfterMs: 120000 });
  const opening = client.connect('robot');
  socket.readyState = 1;
  socket.onopen?.();
  await opening;
  socket.receive({ v: 1, type: 'control.connection', robot_id: 'robot', connection_epoch: 3 });
  socket.receive(snapshot());
  return { client, socket };
}
function snapshot(epoch = 3) {
  return {
    v: 1,
    robot_id: 'robot',
    session_id: 'cloud',
    connection_epoch: epoch,
    request_id: 'snapshot',
    seq: 1,
    expires_at: Date.now() / 1000 + 10,
    type: 'snapshot',
    payload: {
      connected: true,
      localized: true,
      map_ref: null,
      home: null,
      task_revision: 0,
      runnable_task_ids: [],
      execution_status: 'idle',
      collected_at: 1000,
      stale: false,
      last_synced_at: 1000,
      home_revision: 0,
      vehicle_ui: runtime()
    }
  };
}
function respond(socket: Socket, sent: Record<string, unknown>, data: unknown) {
  socket.receive({ ...sent, type: 'response', payload: { request_type: sent.type, ok: true, data } });
}
afterEach(() => vi.useRealTimers());
it('delivers the real module_faults snapshot through RobotClient to subscribers', async () => {
  const robotId = '77091672e46d45de96bcf18c579828b1';
  const socket = new Socket();
  const client = new RobotClient({ socketFactory: () => socket });
  const received = vi.fn();
  client.subscribe(received);
  try {
    const opening = client.connect(robotId);
    socket.readyState = 1;
    socket.onopen?.();
    await opening;
    expect(received).not.toHaveBeenCalled();
    socket.receive({ v: 1, type: 'control.connection', robot_id: robotId, connection_epoch: 131, extra: true });
    const vehicle = {
      schema: 1,
      observation: { status: 'current', last_sampled_steady: 5625.18451975, age_seconds: .07389749600042705 },
      sequence: 131000001658, mode: 'idle', reason: 'standby',
      estop_revision: 131000000000, fault_revision: 131000000000, confirmed_estop_status: 'clear',
      body_reference: { kind: 'independent_body', average: { vx: 0, vy: 0, wz: -.00180190392210433 },
        source: 'fused_reference', age_seconds: .25142754999978933, stale: false },
      wheel_linear_mps: 0, task: null, allowed_actions: ['acquire'],
      capabilities: ['runtime.v1', 'task.execution.v1', 'motion.intent.v1', 'task.names.v1', 'settings.v1', 'logs.v1', 'learning.v1'],
      manual_authority: null,
      module_faults: { camera: { module: 'camera', phase: 'starting', detail: '', lost: 0, component: 'capture' } },
    };
    const envelope = {
      v: 1, robot_id: robotId, session_id: 'cloud-cache', connection_epoch: 131,
      request_id: 'cloud-cache', seq: 109, expires_at: 1795932526.5323696, type: 'snapshot',
      payload: { connected: true, localized: false, map_ref: null, home: null, task_revision: 0,
        runnable_task_ids: [], execution_status: 'idle', collected_at: 1795932466.4942,
        stale: false, last_synced_at: 1795932466.5322464, tasks: [], home_revision: 0,
        navigation_ready: false, navigation_block_reason: 'navigation unavailable', vehicle_ui: vehicle },
    };
    socket.receive(envelope);
    const { module_faults: _faults, ...knownVehicle } = vehicle;
    expect(received).toHaveBeenCalledTimes(1);
    expect(received.mock.calls[0]?.[0]).toMatchObject({ robot_id: robotId, vehicle_ui: knownVehicle });
    expect(received.mock.calls[0]?.[0].vehicle_ui).toEqual(knownVehicle);
    expect(client.vehicle.getSnapshot()).toMatchObject({ available: true, manual_connected: true, frame: knownVehicle });
    // Invalid known data must still leave the last delivered snapshot intact.
    socket.receive({ ...envelope, seq: 110, payload: { ...envelope.payload, vehicle_ui: { ...vehicle, mode: 'made-up' } } });
    socket.receive({ ...envelope, seq: 108 });
    socket.receive({ ...envelope, connection_epoch: 130, seq: 111 });
    expect(received).toHaveBeenCalledTimes(1);
  } finally {
    client.disconnect();
  }
});

it('ignores signaling extensions while preserving transport identity validation', () => {
  const connection = { v: 1, type: 'control.connection', robot_id: 'robot', connection_epoch: 3 };
  expect(parseControlConnection(JSON.stringify({ ...connection, extra: true })))
    .toEqual({ robot_id: 'robot', connection_epoch: 3 });
  const { connection_epoch: _epoch, ...missingEpoch } = connection;
  expect(parseControlConnection(JSON.stringify({ ...missingEpoch, extra: true }))).toBeNull();
  expect(parseVideoInbound(JSON.stringify({ ...snapshot(), type: 'video.close', payload: { extra: true } })))
    .toMatchObject({ type: 'video.close', payload: {} });
});

it('uses the existing authenticated envelope, keeps RTT diagnostic, and never sends timing challenges', async () => {
  vi.useFakeTimers();
  const { client, socket } = await connected();
  try {
    const stop = client.request('safety.estop', {});
    const sent = socket.sent.at(-1)!;
    await vi.advanceTimersByTimeAsync(1200);
    respond(socket, sent, undefined);
    await stop;
    expect(client.vehicle.getSnapshot().rtt_ms).not.toBeNull();
    const acquire = client.vehicle.acquire();
    const request = socket.sent.at(-1)!;
    expect(request).toMatchObject({ type: 'control.acquire', robot_id: 'robot', connection_epoch: 3 });
    respond(socket, request, { authority_id: 'prepared', state: 'prepared' });
    expect(await acquire).toEqual({ authority_id: 'prepared', state: 'prepared' });
    expect(socket.sent.map(item => item.type)).toEqual(['safety.estop', 'control.acquire']);
    const intent = client.vehicle.intent({
      authority_id: 'prepared',
      gesture: 1,
      sequence: 1,
      linear: 1,
      turn: -0.5,
      gear: 'high'
    });
    const frame = socket.sent.at(-1)!;
    expect(frame.payload).toEqual({
      authority_id: 'prepared',
      gesture: 1,
      sequence: 1,
      linear: 1,
      turn: -0.5,
      gear: 'high'
    });
    respond(socket, frame, {});
    await intent;
  } finally {
    client.disconnect();
  }
});
it('ignores mismatched session replies and accepts the matching prepared receipt', async () => {
  const { client, socket } = await connected();
  try {
    let received = false;
    const pending = client.vehicle.acquire().then(value => {
      received = true;
      return value;
    });
    const request = socket.sent.at(-1)!;
    respond(socket, { ...request, session_id: 'other' }, { authority_id: 'wrong', state: 'prepared' });
    await Promise.resolve();
    expect(received).toBe(false);
    respond(socket, request, { authority_id: 'correct', state: 'prepared' });
    expect((await pending).authority_id).toBe('correct');
  } finally {
    client.disconnect();
  }
});

it('does not send a new route when the vehicle has not advertised its capability', async () => {
  const { client, socket } = await connected();
  try {
    client.vehicle.update(runtime({ sequence: 2, capabilities: ['runtime.v1'] }), true);
    await expect(client.request('settings.get', {})).rejects.toMatchObject({ code: 'unavailable' });
    expect(socket.sent).toEqual([]);
  } finally {
    client.disconnect();
  }
});

it('keeps held input during backpressure, sends only current effort after draining, and drops released input', async () => {
  vi.useFakeTimers();
  const { client, socket } = await connected();
  const controller = new ManualController(client.vehicle, () => {});
  try {
    const preparing = controller.prepare();
    respond(socket, socket.sent.at(-1)!, { authority_id: 'a', state: 'prepared' });
    await preparing;
    socket.bufferedAmount = 100;
    controller.begin(0.1, 0, 'low');
    await vi.advanceTimersByTimeAsync(0);
    expect(controller.phase).toBe('active');
    controller.update(0.4, 0, 'low');
    controller.update(0.9, -0.2, 'high');
    await vi.advanceTimersByTimeAsync(400);
    expect(socket.sent.map(item => item.type)).toEqual(['control.acquire']);
    socket.bufferedAmount = 0;
    await vi.advanceTimersByTimeAsync(100);
    expect(socket.sent.filter(item => item.type === 'drive.intent')).toHaveLength(1);
    const latest = socket.sent.at(-1)!;
    expect(latest.payload).toMatchObject({ authority_id: 'a', linear: 0.9, turn: -0.2, gear: 'high' });
    respond(socket, latest, {});
    await vi.advanceTimersByTimeAsync(0);
    socket.bufferedAmount = 100;
    controller.update(-1, 0, 'low');
    await vi.advanceTimersByTimeAsync(0);
    controller.release();
    respond(socket, socket.sent.at(-1)!, {});
    socket.bufferedAmount = 0;
    await vi.advanceTimersByTimeAsync(500);
    expect(controller.phase).toBe('none');
    expect(socket.sent.filter(item => item.type === 'drive.intent')).toHaveLength(1);
  } finally {
    controller.dispose();
    client.disconnect();
  }
});

it('retires manual input when agent epoch changes on the same browser socket without canceling tasks', async () => {
  vi.useFakeTimers();
  const { client, socket } = await connected();
  const controller = new ManualController(client.vehicle, () => {});
  try {
    const preparing = controller.prepare();
    respond(socket, socket.sent.at(-1)!, { authority_id: 'old', state: 'prepared' });
    await preparing;
    controller.begin(1, 0, 'low');
    respond(socket, socket.sent.at(-1)!, {});
    await vi.advanceTimersByTimeAsync(0);
    const next = snapshot(4);
    next.payload.vehicle_ui = runtime({ sequence: 2, mode: 'task', task: {
      task_id: 'nav', version: 1, phase: 'running', completed: 0, total: 1,
      stopped_for: null, allowed_actions: ['pause']
    } });
    socket.receive({ v: 1, type: 'control.connection', robot_id: 'robot', connection_epoch: 4 });
    socket.receive(next);
    expect(controller.phase).toBe('none');
    const boundary = socket.sent.length;
    controller.update(0.7, 0, 'high');
    await vi.advanceTimersByTimeAsync(500);
    expect(socket.sent.slice(boundary)).toEqual([]);
    expect(socket.sent.some(item => item.type === 'task.execution.command' || item.type === 'nav.cancel')).toBe(false);
    expect(client.vehicle.getSnapshot().frame?.task?.phase).toBe('running');
    expect(socket.sent.filter(item => item.type === 'drive.intent').every(item => item.connection_epoch === 3)).toBe(true);
  } finally {
    controller.dispose();
    client.disconnect();
  }
});

it('ignores retired per-intent receipts and continues fresh samples', async () => {
  vi.useFakeTimers();
  const { client, socket } = await connected();
  const controller = new ManualController(client.vehicle, () => {});
  try {
    const preparing = controller.prepare();
    respond(socket, socket.sent.at(-1)!, { authority_id: 'a', state: 'prepared' });
    await preparing;
    controller.begin(1, 0, 'low');
    const intent = socket.sent.at(-1)!;
    socket.receive({ ...intent, type: 'response', payload: {
      request_type: 'drive.intent', ok: false, error: 'safety_rejected'
    } });
    await vi.advanceTimersByTimeAsync(0);
    expect(controller.phase).toBe('active');
    await vi.advanceTimersByTimeAsync(500);
    expect(socket.sent.filter(item => item.type === 'drive.intent')).toHaveLength(6);
    expect(socket.sent.some(item => item.type === 'control.release')).toBe(false);
  } finally {
    controller.dispose();
    client.disconnect();
  }
});


const taskState = {
  execution_id: 'execution-1', phase: 'running', epoch: 4,
  completed: ['action-1'], remaining: ['action-2']
};
it.each(['navigation.goal', 'navigation.return_home', 'operation.query'] as const)(
  'accepts serialized %s lifecycle details without claiming completion', async type => {
    const { client, socket } = await connected();
    try {
      const operation_id = 'lifecycle';
      const body = { map_id: 'map', reference_revision: 1, grid_id: 'grid', x: 0, y: 0, yaw: 0 };
      const pending = type === 'navigation.goal' ? client.request(type, { operation_id, body })
        : type === 'navigation.return_home' ? client.request(type, { operation_id, body })
        : client.request(type, { operation_id, body: {} });
      void pending.catch(() => {});
      const sent = socket.sent.at(-1)!;
      const raw = JSON.stringify({ ...sent, type: 'response', payload: {
        request_type: type, ok: true, status: 'accepted', data: { ...taskState, extra: true }
      } });
      expect(parseInbound(raw)?.payload).toMatchObject({ data: taskState });
      socket.onmessage?.({ data: raw });
      const receipt = await pending;
      expect(receipt.status).toBe('accepted');
      expect(receipt.data).toEqual(taskState);
      expect(receipt.data?.phase).toBe('running');
      expect(client.vehicle.getSnapshot().frame?.task).toBeNull();
    } finally {
      client.disconnect();
    }
  }
);
it('preserves legacy non-task operation query replies without data', async () => {
  const { client, socket } = await connected();
  try {
    const pending = client.request('operation.query', { operation_id: 'legacy', body: {} });
    respond(socket, socket.sent.at(-1)!, undefined);
    expect((await pending).data).toBeUndefined();
  } finally {
    client.disconnect();
  }
});
it('strictly restricts lifecycle data shape and request types', () => {
  const envelope = { ...snapshot(), type: 'response' };
  const invalid = [
    { ...taskState, execution_id: '' }, { ...taskState, execution_id: undefined },
    { ...taskState, phase: 'accepted' }, { ...taskState, phase: ['running'] },
    { ...taskState, epoch: 1.5 },
    { ...taskState, epoch: Number.MAX_SAFE_INTEGER + 1 },
    { ...taskState, completed: 1 }, { ...taskState, remaining: ['action-1'] }
  ];
  for (const data of invalid) {
    expect(parseInbound(JSON.stringify({ ...envelope, payload: {
      request_type: 'navigation.goal', ok: true, data
    } }))).toBeNull();
  }
  expect(parseInbound(JSON.stringify({ ...envelope, payload: {
    request_type: 'safety.estop', ok: true, data: taskState
  } }))).toBeNull();
  expect(parseInbound(JSON.stringify({ ...envelope, payload: {
    request_type: 'navigation.return_home', ok: false, error: 'conflict', data: taskState
  } }))).toBeNull();
});

it('sends every 100ms while a 400ms independent receipt is unresolved, with no intent pending or retry', async () => {
  vi.useFakeTimers();
  const { client, socket } = await connected();
  const controller = new ManualController(client.vehicle, () => {});
  try {
    const preparing = controller.prepare();
    respond(socket, socket.sent.at(-1)!, { authority_id: 'a', state: 'prepared' });
    await preparing;
    const receipt = client.request('operation.query', { operation_id: 'slow', body: {} });
    void receipt.catch(() => {});
    const request = socket.sent.at(-1)!;
    controller.begin(0.1, 0, 'low');
    for (let i = 1; i <= 4; i++) {
      await vi.advanceTimersByTimeAsync(100);
    }
    const intents = socket.sent.filter(item => item.type === 'drive.intent');
    expect(intents).toHaveLength(5);
    expect(intents.map(item => (item.payload as { sequence: number }).sequence)).toEqual([1, 2, 3, 4, 5]);
    expect((client as unknown as { pending: Map<string, unknown> }).pending.size).toBe(1);
    respond(socket, request, undefined);
    await receipt;
    expect((client as unknown as { pending: Map<string, unknown> }).pending.size).toBe(0);
    controller.release();
    respond(socket, socket.sent.at(-1)!, {});
    const boundary = socket.sent.length;
    await vi.advanceTimersByTimeAsync(1000);
    expect(socket.sent.slice(boundary)).toEqual([]);
  } finally {
    controller.dispose();
    client.disconnect();
  }
});

it('sends scoped stop over the authenticated socket without retiring ownership', async () => {
  const { client, socket } = await connected();
  try {
    const controller = new ManualController(client.vehicle, () => {});
    const preparing = controller.prepare();
    respond(socket, socket.sent.at(-1)!, { authority_id: 'same', state: 'prepared' });
    await preparing;
    controller.begin(1, 0, 'low');
    controller.stopGesture();
    const stop = socket.sent.at(-1)!;
    expect(stop).toMatchObject({ type: 'drive.stop', connection_epoch: 3, payload: { authority_id: 'same', gesture: 1 } });
    respond(socket, stop, undefined);
    await new Promise(resolve => setTimeout(resolve, 0));
    expect(controller.phase).toBe('prepared');
    expect(controller.begin(-1, 0, 'low')).toBe(true);
    expect(socket.sent.at(-1)).toMatchObject({ type: 'drive.intent', payload: { authority_id: 'same', gesture: 2, sequence: 2 } });
    expect(socket.sent.filter(item => item.type === 'control.acquire')).toHaveLength(1);
    controller.dispose();
  } finally {
    client.disconnect();
  }
});

it('puts the calibration request id in the real envelope and validates its private reply', async () => {
  const { client, socket } = await connected();
  try {
    const next = snapshot();
    next.payload.vehicle_ui = runtime({ sequence: 2, capabilities: ['runtime.v1', 'learning.v1'] });
    socket.receive(next);
    const result = client.vehicle.learningStart('original-calibration', 0);
    const sent = socket.sent.at(-1)!;
    expect(sent).toMatchObject({ type: 'learning.start', request_id: 'original-calibration',
      payload: { expected_active_revision: 0, expected_authority_id: null } });
    respond(socket, sent, { start_request_id: 'original-calibration', attempt_id: 'a'.repeat(32), state: 'accepted' });
    expect((await result).state).toBe('accepted');
    expect(socket.sent.filter(frame => frame.type === 'learning.start')).toHaveLength(1);
  } finally { client.disconnect(); }
});

it('fences snapshot publication order before projecting trusted scan metadata', async () => {
  const { client, socket } = await connected();
  let latest: import('./protocol').RobotSnapshot | undefined;
  const unsubscribe = client.subscribe(value => { latest = value; });
  const ordered = (seq: number, generation: string) => ({
    ...snapshot(), seq, payload: { ...snapshot().payload,
      map_ref: { map_id: 'map', reference_revision: 1 }, map_generation: generation,
      scan_points: [1, 2], scan_layer: {
        map_ref: { map_id: 'map', reference_revision: 1 }, map_generation: generation,
        backend_boot: 'boot', source_id: 'a'.repeat(64), sequence: 1,
        sampled_at: 10, expires_at: 10.5, remaining_s: .4,
        hit_count: 1, preview_count: 1, display_mode: 'preview', valid: true,
      } },
  });
  try {
    const old = ordered(2, 'R1');
    socket.receive(old);
    socket.receive(ordered(3, 'R2'));
    socket.receive(old);
    expect(latest?.map_generation).toBe('R2');
    expect(latest?.display_order).toMatchObject({ epoch: 3, sequence: 3 });
    socket.receive({ ...snapshot(), seq: 0 });
    expect(latest?.map_generation).toBe('R2');
    socket.receive({ v: 1, type: 'control.connection', robot_id: 'robot', connection_epoch: 4 });
    expect(latest?.scan_layer?.valid).toBe(false);
    socket.receive({ ...ordered(1, 'R3'), connection_epoch: 4 });
    expect(latest?.map_generation).toBe('R3');
    socket.receive(ordered(100, 'R1'));
    expect(latest?.map_generation).toBe('R3');
  } finally { unsubscribe(); client.disconnect(); }
});

it('exposes recovery independently of missing motion and fences old epochs', async () => {
  const {client, socket} = await connected();
  const recovery = { service_run_id: 'run1', capability: 'module.recovery.v1', modules: [{
    module_id: 'camera_capture', phase: 'exhausted', retries_used: 3, retry_limit: 3,
    owner_epoch: 2, state_revision: 7, failure_id: 'failure1', root_cause_module: null,
    last_error_at: 1000, reason: 'camera missing', can_restart: true, restart_block_reason: null,
  }] };
  const frame = snapshot();
  socket.receive({...frame, seq: 2, payload: {...frame.payload, vehicle_ui: undefined, module_recovery: recovery}});
  expect(client.vehicle.getSnapshot().available).toBe(false);
  const row = client.recovery.getSnapshot().snapshot!.modules[0]!;
  const body = {module_id: row.module_id, restart_id: 'restart1', expected_service_run_id: 'run1', expected_owner_epoch: 2, expected_state_revision: 7};
  const pending = client.recovery.restart(body);
  const sent = socket.sent.at(-1)!;
  expect(sent.type).toBe('module.restart');
  respond(socket, sent, {restart_id: 'restart1', module_id: row.module_id, service_run_id: 'run1', status: 'accepted', state_revision: 8});
  await expect(pending).resolves.toMatchObject({status: 'accepted'});
  socket.receive({v: 1, type: 'control.connection', robot_id: 'robot', connection_epoch: 4});
  const before = socket.sent.length;
  await expect(client.recovery.restart(body)).rejects.toThrow();
  await expect(client.recovery.result('restart1')).rejects.toThrow();
  expect(socket.sent).toHaveLength(before);
  expect(client.recovery.getSnapshot().snapshot).toBeNull();
  client.disconnect();
});

it('decodes canonical Python DTO output through the real control socket', async () => {
  const {execFileSync} = await import('node:child_process');
  const canonical: unknown = JSON.parse(execFileSync(process.env.MESSAGE_CONTRACTS_PYTHON ?? 'python3', ['-c', [
    'import json',
    'from senior_contracts.recovery import ModuleRecoveryState,ModuleRecoverySnapshot,ModuleRestartReceipt,ModuleRestartResult',
    's=ModuleRecoveryState(module_id="camera_capture",phase="exhausted",retries_used=3,owner_epoch=2,state_revision=7,failure_id="failure1",reason="camera missing",can_restart=True)',
    'receipt=ModuleRestartReceipt(restart_id="restart1",module_id="camera_capture",service_run_id="run1",state_revision=8)',
    'result=ModuleRestartResult(receipt=receipt,status="recovered",state=ModuleRecoveryState(module_id="camera_capture",phase="healthy",retries_used=3,owner_epoch=2,state_revision=9,failure_id="failure1",reason="camera missing",can_restart=False))',
    'print(json.dumps({"snapshot":ModuleRecoverySnapshot(service_run_id="run1",modules=[s]).model_dump(),"receipt":receipt.model_dump(),"result":result.model_dump()}))',
  ].join('\n')], {cwd:'..', env:{...process.env,PYTHONPATH:'contracts/src'},encoding:'utf8'}));
  if (!canonical || typeof canonical !== 'object' || !('snapshot' in canonical) || !('receipt' in canonical) || !('result' in canonical)) throw new Error('canonical sample missing');
  const {client,socket} = await connected();
  const frame = snapshot();
  socket.receive({...frame,seq:2,payload:{...frame.payload,vehicle_ui:undefined}});
  const status=client.recovery.status();
  respond(socket,socket.sent.at(-1)!,canonical.snapshot);
  await expect(status).resolves.toMatchObject({capability:'module.recovery.v1'});
  socket.receive({...frame,seq:3,payload:{...frame.payload,vehicle_ui:undefined}});
  expect(client.recovery.getSnapshot().snapshot?.service_run_id).toBe('run1');
  expect(client.recovery.getSnapshot().snapshot?.modules[0]?.phase).toBe('exhausted');
  const decoded=decodeModuleRecoverySnapshot(canonical.snapshot);
  expect(decodeModuleRecoverySnapshot({...decoded, future:true})).toEqual(decoded);
  expect(()=>decodeModuleRecoverySnapshot({...decoded, modules:[...decoded.modules,...decoded.modules]})).toThrow();
  expect(()=>decodeModuleRecoverySnapshot({...decoded, modules:[{...decoded.modules[0],phase:'restarting'}]})).toThrow();
  expect(()=>decodeModuleRecoverySnapshot({...decoded, service_run_id:'x'.repeat(33)})).toThrow();
  const restarting=client.recovery.restart({module_id:'camera_capture',restart_id:'restart1',expected_service_run_id:'run1',expected_owner_epoch:2,expected_state_revision:7});
  respond(socket,socket.sent.at(-1)!,canonical.receipt);
  await expect(restarting).resolves.toMatchObject({status:'accepted'});
  const result=client.recovery.result('restart1');
  respond(socket,socket.sent.at(-1)!,canonical.result);
  await expect(result).resolves.toMatchObject({status:'recovered',state:{phase:'healthy'}});
  client.disconnect();
});

it('does not resend a timed out mutation, rejects stale receipts and disables on revoke', async () => {
  vi.useFakeTimers();
  const {client,socket} = await connected();
  const row = {module_id:'lidar_driver' as const,phase:'exhausted',retries_used:3,retry_limit:3,owner_epoch:2,state_revision:7,failure_id:'f1',root_cause_module:null,last_error_at:1000,reason:'missing',can_restart:true,restart_block_reason:null};
  const frame=snapshot();
  socket.receive({...frame,seq:2,payload:{...frame.payload,module_recovery:{service_run_id:'run1',capability:'module.recovery.v1',modules:[row]}}});
  const body={module_id:row.module_id,restart_id:'original',expected_service_run_id:'run1',expected_owner_epoch:2,expected_state_revision:7};
  const failure=expect(client.recovery.restart(body)).rejects.toMatchObject({code:'timeout'});
  await vi.advanceTimersByTimeAsync(119999);
  socket.receive({...frame,seq:3,payload:{...frame.payload,module_recovery:{service_run_id:'run1',capability:'module.recovery.v1',modules:[row]}}});
  await vi.advanceTimersByTimeAsync(1);
  await failure;
  const lookup=client.recovery.result('original');
  const sent=socket.sent.at(-1)!;
  expect(sent.type).toBe('module.restart.status');
  expect(sent.payload).toEqual({restart_id:'original'});
  respond(socket,sent,{receipt:{restart_id:'original',module_id:row.module_id,service_run_id:'old-run',status:'accepted',state_revision:8},status:'recovered',state:{...row,phase:'healthy',state_revision:9}});
  await expect(lookup).rejects.toThrow();
  expect(client.recovery.getSnapshot().snapshot?.modules[0]?.phase).toBe('exhausted');
  const again=client.recovery.restart({...body,restart_id:'another'});
  await expect(again).rejects.toThrow();
  expect(socket.sent.filter(value=>value.type==='module.restart')).toHaveLength(1);
  socket.onclose?.({code:4403});
  const before=socket.sent.length;
  await expect(client.recovery.restart({...body,restart_id:'revoked'})).rejects.toThrow();
  expect(socket.sent).toHaveLength(before);
  client.disconnect();
});

it('keeps a late video answer from a retired offer out of the new peer', async () => {
  const {client,socket}=await connected();
  const received=vi.fn();
  client.subscribeVideo(received);
  client.sendVideoSignal('video.offer',{sdp:'first'});
  const first=socket.sent.at(-1)!;
  client.sendVideoSignal('video.candidate',{candidate:'candidate:old'});
  expect(socket.sent.at(-1)).toMatchObject({request_id:first.request_id,session_id:first.session_id});
  client.sendVideoSignal('video.close',{});
  expect(socket.sent.at(-1)).toMatchObject({request_id:first.request_id,session_id:first.session_id});
  client.sendVideoSignal('video.offer',{sdp:'second'});
  const second=socket.sent.at(-1)!;
  expect(second.session_id).toBe(first.session_id);
  socket.receive({...first,type:'video.answer',payload:{sdp:'old-answer'}});
  socket.receive({...first,type:'video.close',seq:0,payload:{}});
  socket.receive({...first,type:'video.candidate',payload:{candidate:'candidate:old'}});
  expect(received).not.toHaveBeenCalled();
  socket.receive({...second,type:'video.answer',payload:{sdp:'current-answer'}});
  expect(received).toHaveBeenCalledOnce();
  socket.receive({...second,type:'response',payload:{request_type:'video.offer',ok:false,error:'unavailable'}});
  expect(received).toHaveBeenLastCalledWith(expect.objectContaining({type:'video.close',seq:0}));
  client.beginVideoSession();
  client.sendVideoSignal('video.offer',{sdp:'explicit reopen'});
  expect(socket.sent.at(-1)?.session_id).not.toBe(second.session_id);
  client.disconnect();
});

it('keeps authenticated recovery live with no snapshot and after motion snapshots expire', async () => {
  vi.useFakeTimers();
  const socket = new Socket();
  const client = new RobotClient({socketFactory:()=>socket, staleAfterMs:100, requestTimeoutMs:1000});
  const row: import('./protocol').ModuleRecoveryState = {module_id:'lidar_driver',phase:'exhausted',retries_used:3,retry_limit:3,owner_epoch:2,state_revision:7,failure_id:'f1',root_cause_module:'lidar_driver',last_error_at:1000,reason:'missing',can_restart:true,restart_block_reason:null};
  const recovery: import('./protocol').ModuleRecoverySnapshot = {service_run_id:'run1',capability:'module.recovery.v1',modules:[row]};
  try {
    const opening=client.connect('robot');
    socket.readyState=1;
    socket.onopen?.();
    await opening;
    const before=socket.sent.length;
    await expect(client.recovery.status()).rejects.toThrow();
    expect(socket.sent).toHaveLength(before);
    socket.receive({v:1,type:'control.connection',robot_id:'robot',connection_epoch:3});
    expect(client.recovery.getSnapshot().connected).toBe(true);
    const status=client.recovery.status();
    expect(socket.sent.at(-1)?.type).toBe('module.status');
    respond(socket,socket.sent.at(-1)!,recovery);
    await expect(status).resolves.toEqual(recovery);
    const body={module_id:row.module_id,restart_id:'without-snapshot',expected_service_run_id:'run1',expected_owner_epoch:2,expected_state_revision:7};
    const receipt={restart_id:body.restart_id,module_id:row.module_id,service_run_id:'run1',status:'accepted',state_revision:8};
    const restart=client.recovery.restart(body);
    respond(socket,socket.sent.at(-1)!,receipt);
    await expect(restart).resolves.toMatchObject({status:'accepted'});
    socket.receive(snapshot());
    await vi.advanceTimersByTimeAsync(101);
    expect(client.vehicle.getSnapshot()).toMatchObject({ connected: true, available: true });
    expect(client.recovery.getSnapshot().connected).toBe(true);
    expect(client.recovery.getSnapshot().snapshot?.service_run_id).toBe('run1');
    const afterExpiry=client.recovery.status();
    respond(socket,socket.sent.at(-1)!,recovery);
    await expect(afterExpiry).resolves.toEqual(recovery);
    const result=client.recovery.result(body.restart_id);
    expect(socket.sent.at(-1)?.payload).toEqual({restart_id:body.restart_id});
    respond(socket,socket.sent.at(-1)!,{receipt,status:'recovered',state:{...row,phase:'healthy',can_restart:false,state_revision:9}});
    await expect(result).resolves.toMatchObject({status:'recovered'});
    const freshFailure={...recovery,modules:[{...row,state_revision:10}]};
    const refresh=client.recovery.status();
    respond(socket,socket.sent.at(-1)!,freshFailure);
    await refresh;
    const staleRestart=client.recovery.restart({...body,restart_id:'expired-motion',expected_state_revision:10});
    const lateReceipt={...receipt,restart_id:'expired-motion',state_revision:11};
    const sent=socket.sent.at(-1)!;
    expect(sent.type).toBe('module.restart');
    expect(sent.payload).toMatchObject({restart_id:'expired-motion',expected_state_revision:10});
    socket.receive({v:1,type:'control.connection',robot_id:'robot',connection_epoch:4});
    const rejected=expect(staleRestart).rejects.toThrow();
    respond(socket,sent,lateReceipt);
    await rejected;
    const retiredCount=socket.sent.length;
    await expect(client.recovery.restart({...body,restart_id:'retired'})).rejects.toThrow();
    await expect(client.recovery.result('expired-motion')).rejects.toThrow();
    expect(socket.sent).toHaveLength(retiredCount);
    const newStatus=client.recovery.status();
    respond(socket,socket.sent.at(-1)!,{...recovery,service_run_id:'run2'});
    await newStatus;
    socket.onclose?.({code:4403});
    const revokedCount=socket.sent.length;
    await expect(client.recovery.status()).rejects.toThrow();
    expect(client.recovery.getSnapshot().connected).toBe(false);
    expect(socket.sent).toHaveLength(revokedCount);
  } finally {client.disconnect();}
});

it('binds explicit video offers to the current independent recovery run without trusting caller fields', async () => {
  const {client,socket}=await connected();
  const caller={sdp:'offer',service_run_id:'caller-stale-run'};
  const answers=vi.fn();
  client.subscribeVideo(answers);
  try {
    client.sendVideoSignal('video.offer',caller);
    expect(socket.sent.at(-1)?.payload).toEqual({sdp:'offer'});
    const setRun=async (run: string) => {
      const status=client.recovery.status();
      respond(socket,socket.sent.at(-1)!,{service_run_id:run,capability:'module.recovery.v1',modules:[]});
      await status;
    };
    await setRun('run1');
    client.sendVideoSignal('video.offer',caller);
    const first=socket.sent.at(-1)!;
    expect(first.payload).toEqual({sdp:'offer',service_run_id:'run1'});
    const offersBeforeChange=socket.sent.filter(frame=>frame.type==='video.offer').length;
    await setRun('run2');
    expect(socket.sent.filter(frame=>frame.type==='video.offer')).toHaveLength(offersBeforeChange);
    expect(first.payload).toEqual({sdp:'offer',service_run_id:'run1'});
    client.sendVideoSignal('video.offer',caller);
    expect(socket.sent.at(-1)?.payload).toEqual({sdp:'offer',service_run_id:'run2'});
    client.sendVideoSignal('video.answer',{sdp:'answer'});
    expect(socket.sent.at(-1)?.payload).toEqual({sdp:'answer'});
    client.sendVideoSignal('video.candidate',{candidate:'candidate:1'});
    expect(socket.sent.at(-1)?.payload).toEqual({candidate:'candidate:1'});
    client.sendVideoSignal('video.close',{});
    expect(socket.sent.at(-1)?.payload).toEqual({});
    socket.receive({v:1,type:'control.connection',robot_id:'robot',connection_epoch:4});
    client.sendVideoSignal('video.offer',caller);
    const standalone=socket.sent.at(-1)!;
    expect(standalone.connection_epoch).toBe(4);
    expect(standalone.payload).toEqual({sdp:'offer'});
    await setRun('run3');
    expect(socket.sent.filter(frame=>frame.type==='video.offer')).toHaveLength(offersBeforeChange+2);
    client.sendVideoSignal('video.offer',caller);
    const current=socket.sent.at(-1)!;
    expect(current.connection_epoch).toBe(4);
    expect(current.payload).toEqual({sdp:'offer',service_run_id:'run3'});
    socket.receive({...first,type:'video.answer',payload:{sdp:'late'}});
    expect(answers).not.toHaveBeenCalled();
    socket.receive({...current,type:'video.answer',payload:{sdp:'current'}});
    expect(answers).toHaveBeenCalledOnce();
  } finally {client.disconnect();}
});
