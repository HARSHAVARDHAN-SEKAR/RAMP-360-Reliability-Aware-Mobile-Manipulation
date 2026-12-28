"""Offline evaluation only. Never feed object ground truth into commands."""
import math


def evaluate(rows, gate_passed):
    settle=[r for r in rows if r['phase']=='settle' and r['elapsed_s']>=1.5]
    hold=[r for r in rows if r['phase']=='hold']
    def valid(r):
        return all(math.isfinite(r[k]) for k in ('lift_m','object_z_m')) and r['joint_fresh'] and r['gt_fresh']
    if len(settle)<5 or not all(map(valid,settle)):
        return {'outcome':'invalid_telemetry','reason':'missing baseline samples'}
    if not gate_passed:
        return {'outcome':'contact_gate_refused','reason':'no sustained bilateral target contact; no lift commanded'}
    if len(hold)<20 or not all(map(valid,hold)) or hold[-1]['elapsed_s']-hold[0]['elapsed_s']<1.8:
        return {'outcome':'invalid_telemetry','reason':'incomplete or stale hold data'}
    z0=sum(r['object_z_m'] for r in settle)/len(settle)
    q0=sum(r['lift_m'] for r in settle)/len(settle)
    lift=[r['lift_m']-q0 for r in hold]
    rise=[r['object_z_m']-z0 for r in hold]
    relative=[l-z for l,z in zip(lift,rise)]
    contact_fraction=sum(r['bilateral'] for r in hold)/len(hold)
    metrics={'hold_samples':len(hold),'baseline_object_z_m':z0,'min_measured_lift_m':min(lift),'min_object_rise_m':min(rise),'max_relative_vertical_error_m':max(abs(x) for x in relative),'hold_bilateral_fraction':contact_fraction}
    # Lower threshold permits small compliance but rejects a lift without payload.
    if min(lift)<.13:
        return dict(metrics,outcome='lift_not_reached')
    ok=min(rise)>=.12 and max(abs(x) for x in relative)<=.025 and contact_fraction>=.9
    return dict(metrics,outcome='stable_lift' if ok else 'unstable_or_dropped')
