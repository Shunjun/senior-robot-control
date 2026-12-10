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

export function useMeasuredSpeed(view: VehicleView): number | null {
  const live = useVehicleDisplayLive(view);
  if (!live) return null;
  //Compatible: keep the previous body/odometry path only for previous Agent payloads.
  if (view.frame && 'vehicle_telemetry' in view.frame) return view.frame.vehicle_telemetry?.vx_mps ?? null;
  const body=view.frame?.body_reference;
  return body && !body.stale ? body.average.vx : view.frame?.wheel_linear_mps ?? null;
}
