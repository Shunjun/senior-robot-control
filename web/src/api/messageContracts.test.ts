import { execFileSync, spawnSync } from 'node:child_process';
import { mkdtempSync, readFileSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join, resolve } from 'node:path';
import { beforeAll, describe, expect, it } from 'vitest';
import { HttpControlApi, RobotClient, type SocketLike } from './client';
import { CONTRACT_NAMES, FRAME_TYPES, RESPONSE_REQUEST_TYPES, SIMPLE_REQUEST_TYPES, VIDEO_SIGNAL_TYPES } from './generated/messages';
import { MAX_MESSAGE_BYTES, parseInbound, type RobotSnapshot } from './protocol';
import { BrowserVehicleLogs } from './logs';
import { record, type LogQuery } from './vehicleState';
import { getMapManifest } from './workspace';

const root = resolve(import.meta.dirname, '../../..');
const python = process.env.MESSAGE_CONTRACTS_PYTHON ?? 'python3';
const environment = { ...process.env, PYTHONPATH: join(root, 'contracts/src') };
const exporter = join(root, 'tools/export_message_contracts.py');

function runPython(args: string[]): string {
  return execFileSync(python, args, { cwd: root, env: environment, encoding: 'utf8', timeout: 30_000 });
}

class MemorySocket implements SocketLike {
  readyState = 1;
  bufferedAmount = 0;
  sent: Record<string, unknown>[] = [];
  onopen: (() => void) | null = null;
  onmessage: ((event: { data: unknown }) => void) | null = null;
  onclose: ((event: { code: number }) => void) | null = null;
  onerror: (() => void) | null = null;
  send(raw: string): void { this.sent.push(record(JSON.parse(raw))); }
  close(): void { this.readyState = 3; }
  receive(value: unknown): void { this.onmessage?.({ data: JSON.stringify(value) }); }
}

let examples: Record<string, unknown>;
beforeAll(() => {
  examples = record(JSON.parse(runPython([join(root, 'tools/export_message_examples.py')])));
  expect(examples.source_root).toBe(root);
  for (const source of Object.values(record(examples.sources))) {
    expect(typeof source === 'string' && source.startsWith(root + '/')).toBe(true);
  }
}, 30_000);

async function connect() {
  const socket = new MemorySocket();
  const client = new RobotClient({ socketFactory: () => socket });
  const opening = client.connect('fixture-robot');
  socket.onopen?.();
  await opening;
  socket.receive({ v: 1, type: 'control.connection', robot_id: 'fixture-robot', connection_epoch: 1 });
  socket.receive(examples.snapshot);
  return { client, socket };
}

describe('canonical Python contracts and actual browser consumers', () => {
  it('checks registry coverage, deterministic output, source drift and unsupported structures', () => {
    runPython([exporter, '--check']);
    const registry = record(JSON.parse(runPython(['-c', `import json
from senior_contracts.wire import MAX_MESSAGE_BYTES, contract_specs
specs = contract_specs()
print(json.dumps({"names": [s.name for s in specs], "frames": [s.name for s in specs if s.channel == "frame"], "max_bytes": MAX_MESSAGE_BYTES}))`])));
    expect(CONTRACT_NAMES).toEqual(registry.names);
    expect(FRAME_TYPES).toEqual(registry.frames);
    expect(MAX_MESSAGE_BYTES).toBe(registry.max_bytes);
    expect(SIMPLE_REQUEST_TYPES).toEqual(['control.acquire', 'control.release', 'drive.stop', 'safety.estop']);
    expect(VIDEO_SIGNAL_TYPES).toContain('video.close');
    const videoTypes = new Set<string>(VIDEO_SIGNAL_TYPES);
    expect(SIMPLE_REQUEST_TYPES.filter(kind => videoTypes.has(kind))).toEqual([]);
    // Retain the old mirror test's real semantic assertion: every registered
    // request still accepts its failed response through the browser parser.
    const snapshot = record(examples.snapshot);
    for (const kind of RESPONSE_REQUEST_TYPES) {
      expect(parseInbound(JSON.stringify({ ...snapshot, type: 'response', payload: {
        request_type: kind, ok: false, error: 'unavailable',
      } }))?.type).toBe('response');
    }

    const directory = mkdtempSync(join(tmpdir(), 'message-contracts-'));
    try {
      const target = join(directory, 'messages.ts');
      runPython([exporter, '--output', target]);
      const first = readFileSync(target, 'utf8');
      runPython([exporter, '--output', target]);
      expect(readFileSync(target, 'utf8')).toBe(first);
      expect(first).toBe(readFileSync(join(root, 'web/src/api/generated/messages.ts'), 'utf8'));
      // Change the actual registered input DTO in this isolated Python process,
      // leaving the generated artifact untouched; an import error is not a pass.
      const drift = spawnSync(python, ['-c', `import importlib.util, sys
from dataclasses import replace
from pydantic import create_model
module_spec = importlib.util.spec_from_file_location("exporter", sys.argv[1])
module = importlib.util.module_from_spec(module_spec)
module_spec.loader.exec_module(module)
specs = module.contract_specs()
changed = create_model("ChangedAcquire", __base__=specs[0].input_model, required_source_field=(str, ...))
module.contract_specs = lambda: (replace(specs[0], input_model=changed), *specs[1:])
sys.argv = [sys.argv[1], "--check", "--output", sys.argv[2]]
raise SystemExit(module.main())`, exporter, target], { cwd: root, env: environment, encoding: 'utf8', timeout: 30_000 });
      expect(drift.error).toBeUndefined();
      expect(drift.status).toBe(1);
      expect(drift.stdout).toContain('Generated message contracts are stale');
      expect(drift.stderr).toBe('');
      runPython(['-c', `from tools.export_message_contracts import Emitter, UnsupportedSchema
for schema in ({}, {"type": "object", "additionalProperties": True}, {"type": "object", "patternProperties": {"x": {"type": "string"}}}):
    try:
        Emitter().emit(schema, {}, "Input")
    except UnsupportedSchema:
        continue
    raise AssertionError("unsupported schema was silently accepted")`]);
    } finally { rmSync(directory, { recursive: true, force: true }); }
  }, 30_000);

  it('consumes actual Agent serializer and cloud snapshot projection with original diagnostic handling', async () => {
    const { client, socket } = await connect();
    try {
      let received: RobotSnapshot | undefined;
      client.subscribe(value => { received = value; });
      const raw = record(examples.snapshot);
      const payload = record(raw.payload);
      const ui = record(payload.vehicle_ui);
      expect(record(ui.module_faults).camera).toMatchObject({ module: 'camera', phase: 'starting', lost: 0 });
      socket.receive({ ...raw, seq: 10 });
      expect(received).toMatchObject({ robot_id: 'fixture-robot', home_revision: 3, map_grid_id: 'grid', scan_points: [1, 2] });
      expect(received?.performance).toEqual(payload.performance);
      expect(received?.scan_layer).toEqual(payload.scan_layer);
      //Compatible: module_faults remains a tolerated display extension; the
      // established UI decoder projects defined control fields only.
      const { module_faults: _faults, ...knownUi } = ui;
      expect(received?.vehicle_ui).toEqual(knownUi);
      socket.receive({ ...raw, seq: 11, payload: { ...payload, performance: { ...record(payload.performance), cpu_percent: -1 } } });
      expect(received?.performance).toBeUndefined();
      expect(received?.scan_layer).toEqual(payload.scan_layer);
      const previous = received;
      socket.receive({ ...raw, seq: 12, payload: { ...payload, vehicle_ui: { ...ui, sequence: 'bad-known-value' } } });
      expect(received).toBe(previous);
    } finally { client.disconnect(); }
  });

  it('receives a Python binary batch and rejects a different map through the real client', async () => {
    const { client, socket } = await connect();
    const reference = { map_id: 'fixture-map', reference_revision: 2 };
    const respond = (mapId: string) => {
      const sent = socket.sent.at(-1)!;
      const encoded = runPython(['-c', `import sys,json,base64
from senior_contracts.raster_binary import encode_batch
from senior_contracts.wire import validate_frame
request = json.loads(sys.argv[1])
data = dict(robot_id=request['robot_id'], map_ref=dict(map_id=sys.argv[2], reference_revision=2),
            grid_id='grid', origin=dict(x=0,y=0,yaw=0), resolution=.03,width=2,height=1,tile_size=32,
            raster_version=2,raster_batch=dict(read_id='cut',offset=0,map_generation='map:1',base_grid_id=None))
tiles, indices = (bytes([1,4]),), [0]
base = request["payload"]["raster_read"].get("base_grid_id")
if base:
    # Same 33x35 depth-only edge as test_raster.py, including the two unmodified rows.
    data.update(width=33, height=35, raster_version=3, grid_id="edge")
    data["raster_batch"].update(base_grid_id=base, read_id="edge")
    tiles, indices = (bytes(1024), bytes(32), bytes(96), bytes([0,0,0x34])), [3]
request.update(type='response',payload=dict(request_type='map.manifest',ok=True,data=data))
frame = validate_frame(json.dumps(request).encode(),request['robot_id'])
print(base64.b64encode(encode_batch(frame,tiles,indices)).decode())`, JSON.stringify(sent), mapId]);
      socket.onmessage?.({ data: Uint8Array.from(atob(encoded), c => c.charCodeAt(0)).buffer });
    };
    try {
      const pending = getMapManifest(client, 'fixture-robot', reference, {});
      await Promise.resolve(); await Promise.resolve();
      respond(reference.map_id);
      const batch = await pending;
      expect(batch.batchEnd).toBe(1);
      expect(batch.batchBytes).toEqual(new Int8Array([0,0,0,0,1,4]));
      const edge = getMapManifest(client, 'fixture-robot', reference, { base_grid_id: 'full' });
      await Promise.resolve(); await Promise.resolve();
      respond(reference.map_id);
      expect(await edge).toMatchObject({ raster_version: 3, batchEnd: 4,
        batchBytes: new Int8Array([0,0,0,3,0,0,0x34]) });
      const changed = getMapManifest(client, 'fixture-robot', reference, {});
      await Promise.resolve(); await Promise.resolve();
      respond('another-map');
      await expect(changed).rejects.toMatchObject({ code: 'conflict' });
    } finally { client.disconnect(); }
  });

  it('consumes actual AgentLogConnection/relay query and cursor-based download with gaps intact', async () => {
    const fixture = record(examples.logs);
    const sockets: MemorySocket[] = [];
    const logs = new BrowserVehicleLogs(() => 'fixture-robot', () => { const socket = new MemorySocket(); sockets.push(socket); return socket; });
    const queryRecord = record(record(fixture.query).query);
    const query: LogQuery = { after: 0, limit: 1, levels: [], module: null, request_id: null, task_id: null, since_utc: null, until_utc: null };
    expect(query).toEqual(queryRecord);
    try {
      const pending = logs.query(query);
      sockets[0]!.onopen?.();
      expect(sockets[0]!.sent[0]).toEqual(fixture.query);
      sockets[0]!.receive(fixture.page);
      const page = await pending;
      expect(page).toEqual(record(fixture.page).data);
      expect(page.gaps).toContainEqual({ reason: 'evicted', count: null, after: 0, through: 1, durable: true });
      expect(page.entries[0]).toMatchObject({ kind: 'gap', loss_reason: 'oversize', loss_count: 1 });
      const download = logs.download({ ...query, limit: 200, after: page.next_cursor });
      sockets[1]!.onopen?.();
      expect(sockets[1]!.sent[0]).toEqual(fixture.download_query);
      sockets[1]!.receive(fixture.download);
      await expect(download).resolves.toEqual(record(fixture.download).data);
      expect(Object.keys(record(fixture.download)).sort()).toEqual(['data', 'ok']);
    } finally { logs.close(); }
  });

  it('consumes the actual authenticated HTTP listRobots output', async () => {
    const fetchImpl: typeof fetch = async () => new Response(JSON.stringify(examples.robots), { status: 200, headers: { 'Content-Type': 'application/json' } });
    const api = new HttpControlApi(fetchImpl, null);
    const robots = await api.listRobots();
    expect(robots).toEqual(record(examples.robots).robots);
    expect(robots[0]).toMatchObject({ name: 'Actual HTTP fixture robot', online: false, reconnecting: false });
  });
});
