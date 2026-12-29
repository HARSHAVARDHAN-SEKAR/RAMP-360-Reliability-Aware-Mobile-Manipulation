#!/usr/bin/env python3
"""Offline RAMP-360 stationary transfer analysis; no ROS/Gazebo required.

Usage: python3 analyze_transfer.py --run PATH/pick_transfer_09 --comparison-run
PATH/pick_transfer_07 --out PATH/analysis
Requires numpy, pandas, matplotlib. Source CSV remains unmodified.
"""
from pathlib import Path
import argparse
import json
import hashlib
import math
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

LOADED=('lift_plan','lift','lift_hold','transport','lower')
PHASES=('contact_hold','lift_plan','lift','lift_hold','transport','lower','release','placement_hold')
PHASE_COLORS={'contact_hold':'#cbd5e1','lift_plan':'#94a3b8','lift':'#99c9e6','lift_hold':'#a7d7e5','transport':'#b9dcb6','lower':'#f5d6a0','release':'#ddb7e7','placement_hold':'#bfc9e8'}
BLUE='#12689b'; GREEN='#20805e'; ORANGE='#b76c15'; RED='#bd3d45'; INK='#142b3c'; MUTED='#536879'
FINGER_GUARD_MM=1.0

def load_run(run):
    report=json.loads((run/'approach_report.json').read_text())
    plan=json.loads((run/'transfer_plan_report.json').read_text())
    d=pd.read_csv(run/'approach_trace.csv')
    if d.empty or not np.isfinite(d.sim_s).all() or not (np.diff(d.sim_s)>0).all():
        raise ValueError(f'Empty/nonmonotonic trace: {run}')
    for k in ('bilateral','object_gt_fresh','any_target_contact','support_contact_fresh'):
        if k not in d: continue
        if d[k].dtype != bool:
            parsed=d[k].astype(str).str.lower().map({'true':True,'false':False})
            if parsed.isna().any(): raise ValueError('Invalid boolean: '+k)
            d[k]=parsed
    ref=report['loaded_reference_m']
    d['left_delta_mm']=1000*(d.left_m-ref['gripper_left_finger_joint'])
    d['right_delta_mm']=1000*(d.right_m-ref['gripper_right_finger_joint'])
    d['center_mm']=(d.right_delta_mm-d.left_delta_mm)/2
    d['max_finger_mm']=np.maximum(abs(d.left_delta_mm),abs(d.right_delta_mm))
    # Offline scoring: use only fresh object telemetry.
    cols=['object_x_m','object_y_m','object_z_m','object_tilt_rad']
    valid=d.object_gt_fresh & np.isfinite(d[cols]).all(axis=1)
    d.loc[~valid,cols]=np.nan
    baseline=report['lift_evaluation']['baseline_object_z_m']
    origin=d.loc[d.phase.eq('contact_hold'),['object_x_m','object_y_m']].median().to_numpy()
    if not np.isfinite(origin).all(): raise ValueError('Missing initial XY reference')
    d['x_mm']=(d.object_x_m-origin[0])*1000
    d['y_mm']=(d.object_y_m-origin[1])*1000
    d['rise_mm']=(d.object_z_m-baseline)*1000
    d['tilt_deg']=np.degrees(d.object_tilt_rad)
    d['t']=d.sim_s-report['stages']['lift']['started_sim_s']
    return d,report,plan,origin

def group(d,phase):
    g=d[d.phase.eq(phase)]
    if not len(g): raise ValueError('Missing phase '+phase)
    return g

def phase_stats(d):
    result={}
    for phase in PHASES:
        g=d[d.phase.eq(phase)]
        if g.empty: continue
        result[phase]={'samples':len(g),'recorded_span_sim_s':float(g.sim_s.iloc[-1]-g.sim_s.iloc[0]),
                       'bilateral_fraction':float(g.bilateral.mean()),
                       'fresh_object_fraction':float(g.object_gt_fresh.mean())}
        if 'support_contact_fresh' in g: result[phase]['support_contact_fraction']=float(g.support_contact_fresh.mean())
        if phase in LOADED:
            result[phase].update(max_individual_finger_displacement_mm=float(g.max_finger_mm.max()),
                max_abs_center_deviation_mm=float(g.center_mm.abs().max()),
                max_abs_center_correction_n=float(g.center_correction_n.abs().max()),
                max_abs_effort_command_n=float(g[['left_command_n','right_command_n']].abs().max().max()))
    return result

def analyze(d,r,p,origin):
    transport=group(d,'transport'); lower=group(d,'lower'); hold=group(d,'placement_hold')
    loaded=d[d.phase.isin(LOADED)]
    origin3=np.array(r['placement_evaluation']['target_map_m'])
    xy=hold[['object_x_m','object_y_m']].to_numpy()
    if not np.isfinite(transport[['x_mm','y_mm']]).all().all() or not np.isfinite(xy).all() or not np.isfinite(loaded[['max_finger_mm','center_mm']]).all().all():
        raise ValueError('Invalid required analysis samples')
    actual=np.linalg.norm(transport[['x_mm','y_mm']].iloc[-1].to_numpy()-transport[['x_mm','y_mm']].iloc[0].to_numpy())
    release=group(d,'release')
    settle=np.linalg.norm(hold[['x_mm','y_mm']].mean().to_numpy()-release[['x_mm','y_mm']].iloc[0].to_numpy())
    touchdown=r['stages']['lower']
    m={'run_outcome':r['outcome'],'samples_total':len(d),'all_object_rows_fresh':bool(d.object_gt_fresh.all()),
       'simulation_only':r['simulation_only'],'attachment_used':r['attachment_used'],
       'planned_horizontal_transport_mm':float(np.linalg.norm(p['delta_base_m'][:2])*1000),
       'measured_transport_segment_xy_displacement_mm':float(actual),
       'transport_endpoint_xy_difference_from_planned_magnitude_mm':float(actual-np.linalg.norm(p['delta_base_m'][:2])*1000),
       'initial_xy_reference_map_m':origin.tolist(),
       'initial_to_final_xy_displacement_mm':float(np.linalg.norm(xy.mean(axis=0)-origin)*1000),
       'release_start_to_final_xy_shift_mm':float(settle),
       'max_placement_xy_error_mm':float(np.linalg.norm(xy-origin3[:2],axis=1).max()*1000),
       'max_placement_height_error_mm':float(np.abs(hold.object_z_m-origin3[2]).max()*1000),
       'max_placement_tilt_deg':float(hold.tilt_deg.max()),
       'placement_position_range_mm':float(np.linalg.norm(np.ptp(hold[['object_x_m','object_y_m','object_z_m']].to_numpy(),axis=0))*1000),
       'lift_hold_min_rise_mm':r['lift_evaluation']['min_object_rise_m']*1000,
       'lift_hold_max_rise_mm':r['lift_evaluation']['max_object_rise_m']*1000,
       'lift_hold_vertical_range_mm':r['lift_evaluation']['hold_vertical_range_m']*1000,
       'loaded_max_finger_displacement_mm':float(loaded.max_finger_mm.max()),
       'loaded_guard_threshold_mm':FINGER_GUARD_MM,
       'loaded_recorded_bilateral_fraction':float(loaded.bilateral.mean()),
       'transport_peak_abs_center_deviation_mm':float(transport.center_mm.abs().max()),
       'lower_peak_abs_center_deviation_mm':float(lower.center_mm.abs().max()),
       'touchdown_detection_to_settled_sim_s':float(touchdown['touchdown_settled_sim_s']-touchdown['touchdown_contact_sim_s']),
       'lower_contact_detection_elapsed_sim_s':float(touchdown['touchdown_contact_sim_s']-touchdown['started_sim_s']),
       'placement_hold_support_fraction':float(hold.support_contact_fresh.mean()),
       'placement_hold_no_finger_contact':bool(~hold.any_target_contact.any()),
       'phase_stats':phase_stats(d)}
    if 'joint_age_sim_s' in d:
        m['max_abs_joint_feedback_age_sim_s']=float(d.joint_age_sim_s.abs().max())
        m['max_abs_base_feedback_age_sim_s']=float(d.base_age_sim_s.abs().max())
    return m

def style():
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.titlesize':12,
       'axes.titleweight':'bold','axes.labelcolor':INK,'axes.edgecolor':'#c5d0d6',
       'xtick.color':MUTED,'ytick.color':MUTED,'text.color':INK,'axes.spines.top':False,
       'axes.spines.right':False,'axes.grid':True,'grid.alpha':.22,'grid.color':'#9baab3',
       'figure.facecolor':'white','axes.facecolor':'white','legend.frameon':False,
       'savefig.dpi':180})

def phase_bands(ax,d,r,phases,labels=False):
    for ph in phases:
        g=d[d.phase.eq(ph)]
        if g.empty: continue
        lo,hi=g.t.iloc[0],g.t.iloc[-1]
        ax.axvspan(lo,hi,color=PHASE_COLORS[ph],alpha=.20,lw=0)
        if labels and (hi-lo)>1.3:
            label={'contact_hold':'Grasp','lift_hold':'Hold','placement_hold':'Place','transport':'Transfer','lower':'Lower','release':'Release'}.get(ph,ph.capitalize())
            ax.text((lo+hi)/2,1.015,label,transform=ax.get_xaxis_transform(),ha='center',va='bottom',fontsize=8,color=MUTED,rotation=35 if hi-lo<3 else 0)
    if 'touchdown_contact_sim_s' in r['stages'].get('lower',{}):
        t=r['stages']['lower']['touchdown_contact_sim_s']-r['stages']['lift']['started_sim_s']
        ax.axvline(t,color=ORANGE,ls='--',lw=1.4,zorder=4)

def save(fig,out,name):
    fig.savefig(out/name,bbox_inches='tight',pad_inches=.18)
    plt.close(fig)

def motion_figure(d,r,p,origin,m,out):
    plot=d[d.phase.isin(PHASES)]
    target=np.array(p['target_map_m'])
    tx,ty=(target[:2]-origin)*1000
    fig,ax=plt.subplots(4,1,figsize=(11,9),sharex=True)
    fig.subplots_adjust(hspace=.37,top=.88,bottom=.10,left=.10,right=.965)
    fig.suptitle('RAMP-360 | Experiment 09 · Payload motion and contact',x=.10,ha='left',fontsize=19,fontweight='bold',y=.975)
    fig.text(.10,.925,'Nominal stationary Gazebo trial · physical contact grasp · offline ground-truth trajectory',color=MUTED,fontsize=10)
    for i,a in enumerate(ax): phase_bands(a,d,r,PHASES,labels=i==0)
    ax[0].plot(plot.t,plot.rise_mm,c=BLUE,lw=2,label='Measured rise')
    ax[0].axhline(120,c=MUTED,ls=':',label='120 mm planned lift')
    ax[0].set_ylabel('Rise (mm)'); ax[0].set_ylim(-7,134); ax[0].legend(loc='lower center',ncol=2,fontsize=9)
    ax[1].plot(plot.t,plot.x_mm,c=GREEN,lw=2,label='Map X displacement')
    ax[1].plot(plot.t,plot.y_mm,c=BLUE,lw=1.5,label='Map Y displacement')
    ax[1].axhline(tx,c=GREEN,ls=':',lw=1,label='Target X')
    ax[1].axhline(ty,c=BLUE,ls=':',lw=1,label='Target Y')
    ax[1].set_ylabel('Planar offset (mm)');ax[1].legend(loc='center left',ncol=2,fontsize=8)
    ax[2].plot(plot.t,plot.tilt_deg,c=ORANGE,lw=1.7)
    ax[2].set_ylabel('Payload tilt (deg)')
    ax[2].set_ylim(bottom=-.3)
    ax[3].step(plot.t,plot.bilateral.astype(int)*.33+1.10,where='post',c=BLUE,label='Bilateral finger contact')
    ax[3].step(plot.t,plot.support_contact_fresh.astype(int)*.33+.10,where='post',c=GREEN,label='Fresh support contact')
    ax[3].set_ylim(-.1,1.65);ax[3].set_yticks([.10,.43,1.10,1.43],['off','on','off','on'])
    ax[3].set_ylabel('Contact gate');ax[3].legend(loc='center left',ncol=2,fontsize=8)
    ax[3].set_xlabel('Simulation time relative to lift start (s)')
    ax[3].set_xlim(plot.t.iloc[0]-.2,plot.t.iloc[-1]+.3)
    fig.text(.10,.04,'Dashed orange = detected touchdown; support gate uses contact identity and freshness, not ground-truth pose.',fontsize=9,color=MUTED)
    save(fig,out,'transfer09_payload_motion.png')

def control_figure(d,r,m,out):
    g=d[d.phase.isin(LOADED)]
    fig,ax=plt.subplots(3,1,figsize=(11,7.8),sharex=True)
    fig.subplots_adjust(hspace=.35,top=.85,bottom=.13,left=.11,right=.965)
    fig.suptitle('RAMP-360 | Experiment 09 · Loaded gripper stability',x=.11,ha='left',fontsize=19,fontweight='bold',y=.97)
    fig.text(.11,.92,f"Peak individual displacement {m['loaded_max_finger_displacement_mm']:.3f} mm · guard 1.000 mm · bilateral samples {m['loaded_recorded_bilateral_fraction']:.1%}",color=MUTED,fontsize=10)
    for i,a in enumerate(ax): phase_bands(a,d,r,LOADED,labels=i==0)
    ax[0].plot(g.t,g.left_delta_mm,c=BLUE,lw=1.4,label='Left finger')
    ax[0].plot(g.t,g.right_delta_mm,c=ORANGE,lw=1.4,label='Right finger')
    ax[0].set_ylabel('Finger displacement (mm)');ax[0].legend(loc='upper left',ncol=2,fontsize=9)
    ax[1].plot(g.t,g.center_mm,c=GREEN,lw=1.3)
    ax[1].axhline(0,c=MUTED,lw=.7)
    ax[1].set_ylabel('Jaw centre change (mm)')
    ax[2].plot(g.t,g.center_correction_n,c=BLUE,lw=1.1,label='Differential correction')
    ax[2].axhline(0,c=MUTED,lw=.7)
    ax[2].set_ylabel('Correction command (N)')
    ax[2].set_xlabel('Simulation time relative to lift start (s)')
    ax[2].set_xlim(g.t.iloc[0]-.1,g.t.iloc[-1]+.2)
    fig.text(.11,.035,'Loaded phases only: opening/release intentionally change jaw position. Effort values are commands, not measured contact force.',fontsize=9,color=MUTED)
    save(fig,out,'transfer09_gripper_stability.png')

def placement_detail(d,r,p,m,out):
    target=np.array(p['target_map_m'][:2])
    transport=group(d,'transport')
    release=group(d,'release')
    hold=group(d,'placement_hold')
    def offset(g): return (g[['object_x_m','object_y_m']].to_numpy()-target)*1000
    before=offset(transport)[-1]
    path=offset(release)
    final=offset(hold).mean(axis=0)
    fig,ax=plt.subplots(figsize=(8,6.6))
    fig.subplots_adjust(left=.15,right=.95,top=.77,bottom=.15)
    fig.suptitle('Experiment 09 | Final placement detail',x=.15,ha='left',fontsize=18,fontweight='bold',y=.975)
    fig.text(.15,.915,f"Final position error {m['max_placement_xy_error_mm']:.2f} mm · release settling shift {m['release_start_to_final_xy_shift_mm']:.2f} mm",color=MUTED,fontsize=10)
    ax.plot([0,final[0]],[0,final[1]],ls=':',lw=1.5,c=MUTED,label='Final planar error')
    ax.plot(path[:,0],path[:,1],lw=2.2,c=GREEN,label='Object path during release')
    ax.scatter(*before,s=125,facecolors='none',edgecolors=BLUE,lw=2,label='Transfer endpoint',zorder=5)
    ax.scatter(*path[0],s=45,marker='D',c=ORANGE,label='Verified touchdown / release start',zorder=6)
    ax.scatter(*final,s=85,marker='s',c=GREEN,label='Final hold mean',zorder=6)
    ax.scatter(0,0,s=110,marker='+',lw=2.5,c=INK,label='Nominal placement target',zorder=6)
    ax.set_xlabel('Map X offset from target (mm)')
    ax.set_ylabel('Map Y offset from target (mm)')
    ax.set_aspect('equal',adjustable='box')
    allxy=np.vstack((before,path,final,np.zeros(2)))
    ax.set_xlim(allxy[:,0].min()-1.,allxy[:,0].max()+1.)
    ax.set_ylim(allxy[:,1].min()-1.,allxy[:,1].max()+1.)
    ax.legend(loc='lower center',bbox_to_anchor=(.5,1.005),ncol=2,fontsize=8)
    fig.text(.15,.055,'Offline ground-truth samples; displayed close-up uses equal physical axes.',color=MUTED,fontsize=9)
    save(fig,out,'transfer09_placement_detail.png')

def comparison_figure(old,now,out):
    d0,r0,_,_=old;d1,r1,_,_=now
    g0=group(d0,'lower');g1=group(d1,'lower')
    g0=g0.assign(elapsed=g0.sim_s-r0['stages']['lower']['started_sim_s'])
    g1=g1.assign(elapsed=g1.sim_s-r1['stages']['lower']['started_sim_s'])
    fig,ax=plt.subplots(2,2,figsize=(11,6.8),gridspec_kw={'height_ratios':[1,1]})
    fig.subplots_adjust(hspace=.43,wspace=.27,top=.81,bottom=.13,left=.10,right=.96)
    fig.suptitle('Lowering comparison | Aborted 07 → Contact-terminated 09',x=.10,ha='left',fontsize=18,fontweight='bold',y=.97)
    fig.text(.10,.90,'Separate nominal trials; different initial payload tilt and feedback settings. Not a controlled ablation.',fontsize=10,color=MUTED)
    for col,(g,r,name,c) in enumerate(((g0,r0,'07 · lower scale 4, aborted',RED),(g1,r1,'09 · lower scale 16, passed',GREEN))):
        ax[0,col].plot(g.elapsed,g.rise_mm,lw=2,c=BLUE)
        ax[0,col].set_ylim(-5,125);ax[0,col].set_title(name,loc='left')
        ax[0,col].set_ylabel('Payload rise (mm)')
        ax[1,col].plot(g.elapsed,g.max_finger_mm,lw=1.6,c=c,label='Logged individual max')
        ax[1,col].axhline(1.,ls='--',c=RED,lw=1.1,label='1 mm guard')
        ax[1,col].set_ylim(-.04,1.18);ax[1,col].set_ylabel('Finger deviation (mm)')
        ax[1,col].set_xlabel('Lowering elapsed simulation time (s)')
        fault=r.get('loaded_fault_snapshot')
        if fault and fault.get('phase')=='lower':
            ft=fault['sim_s']-r['stages']['lower']['started_sim_s']
            fm=fault['displacement']['max_abs_m']*1000
            ax[1,col].scatter([ft],[fm],marker='x',c=RED,s=65,zorder=6)
            ax[1,col].annotate(f'Abort sample: {fm:.3f} mm',(ft,fm),xytext=(-8,-26),textcoords='offset points',ha='right',color=RED,fontsize=9)
            ax[0,col].axvline(ft,ls=':',c=RED)
            ax[1,col].axvline(ft,ls=':',c=RED,alpha=.7)
        elif 'touchdown_contact_sim_s' in r['stages']['lower']:
            e=r['stages']['lower']['touchdown_contact_sim_s']-r['stages']['lower']['started_sim_s']
            for row in ax[:,col]: row.axvline(e,ls=':',c=ORANGE)
            ax[1,col].annotate(f"Touchdown; peak {g.max_finger_mm.max():.3f} mm",(e,g.max_finger_mm.max()),xytext=(-7,30),textcoords='offset points',ha='right',color=GREEN,fontsize=9,arrowprops={'arrowstyle':'-','color':GREEN})
        ax[1,col].legend(loc='upper left',bbox_to_anchor=(0,.86),fontsize=8)
    fig.text(.10,.035,'07 violating sample comes from the exact guard-fault snapshot; it was not written to the regular CSV. 09 logged max is sampled.',fontsize=9,color=MUTED)
    save(fig,out,'transfer07_vs_09_lowering.png')

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--comparison-run',type=Path)
    parser.add_argument('--out',type=Path,required=True)
    a=parser.parse_args();a.out.mkdir(parents=True,exist_ok=True)
    style()
    current=load_run(a.run); d,r,p,origin=current
    m=analyze(d,r,p,origin)
    m['source_sha256']={name:hashlib.sha256((a.run/name).read_bytes()).hexdigest() for name in ('approach_trace.csv','approach_report.json','transfer_plan_report.json')}
    motion_figure(d,r,p,origin,m,a.out)
    control_figure(d,r,m,a.out)
    placement_detail(d,r,p,m,a.out)
    if a.comparison_run:
        old=load_run(a.comparison_run)
        comparison_figure(old,current,a.out)
        l=group(old[0],'lower')
        fault=old[1].get('loaded_fault_snapshot',{})
        m['comparison_07']={'outcome':old[1]['outcome'],'lower_logged_samples':len(l),
          'lower_logged_peak_individual_mm':float(l.max_finger_mm.max()),
          'lower_logged_peak_center_mm':float(l.center_mm.abs().max()),
          'lower_fault_individual_mm':fault.get('displacement',{}).get('max_abs_m',0.)*1000,
          'lower_fault_sim_s':fault.get('sim_s'),
          'note':'Separate trials; exact fault sample absent from CSV. No causal ablation claim.'}
    (a.out/'transfer09_metrics.json').write_text(json.dumps(m,indent=2,allow_nan=False)+'\n')
    print(json.dumps(m,indent=2,allow_nan=False))
if __name__=='__main__': main()
