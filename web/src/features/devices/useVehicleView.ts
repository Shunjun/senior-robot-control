import { useEffect, useState, useSyncExternalStore } from 'react';
import { EMPTY_VIEW, type VehiclePort, type VehicleView } from '../../api/vehicleState';
const none = () => () => {
};
const empty = () => EMPTY_VIEW;
export function useVehicleView(port: VehiclePort | undefined): VehicleView {
  return useSyncExternalStore(port?.subscribe ?? none, port?.getSnapshot ?? empty, empty);
}

export function useControlConnected(port: VehiclePort | undefined, fallback: boolean): boolean {
  //Compatible: standalone links without a vehicle port retain their explicit connection flag.
  return useSyncExternalStore(port?.subscribe ?? none, () => port?.getSnapshot().manual_connected ?? fallback, () => false);
}

/** Display freshness follows the existing relay's 5s report deadline, never RTT or render time.
 * It does not affect the independently fenced manual transport/authority. */
export function useVehicleDisplayLive(view: VehicleView): boolean {
  const [expiredReceipt,setExpiredReceipt]=useState<number|null>(null);
  useEffect(()=>{
    const receipt=view.received_at_ms;
    if(receipt===null) return;
    const remaining=5000-(performance.now()-receipt);
    const timer=setTimeout(()=>setExpiredReceipt(receipt),Math.max(0,remaining));
    return ()=>clearTimeout(timer);
  },[view.received_at_ms,view.frame?.sequence]);
  const receipt=view.received_at_ms;
  const expired=receipt===null || expiredReceipt===receipt || performance.now()-receipt>=5000;
  return view.connected && view.available && !expired;
}

export function useMeasuredMotion(view: VehicleView) {
  const live = useVehicleDisplayLive(view);
  const frame = live ? view.frame : null;
  const telemetry = frame?.vehicle_telemetry;
  const body = frame?.body_reference;
  const native = frame != null && 'vehicle_telemetry' in frame;
  const average = body && !body.stale ? body.average : null;
  return {
    live,
    telemetry,
    speed: native ? telemetry?.vx_mps ?? null : average?.vx ?? frame?.wheel_linear_mps ?? null,
    turn: native ? telemetry?.wz_rad_s ?? null : average?.wz ?? null,
  };
}
