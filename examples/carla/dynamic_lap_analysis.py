#!/usr/bin/env python3
"""Evaluate a dynamic CARLA lap from saved telemetry without simulator access."""
from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import dataclass
import json
import math
from pathlib import Path


def number(value):
    return isinstance(value,(float,int)) and not isinstance(value,bool) and math.isfinite(value)


def metric(item,*keys):
    for key in keys:
        value=item.get(key)
        if number(value):
            return float(value)
    return None


def gap(a,b):
    return None if a is None or b is None else a-b


def matching_role(role):
    role=role.lower()
    if any(part in role for part in ("pedestrian","walker","crosswalk")):
        return "pedestrian"
    if any(part in role for part in ("cyclist","bicycle","rider","bike")):
        return "cyclist"
    if any(part in role for part in ("obstacle","parked","stalled","blocked","clearance_vehicle")):
        return "obstacle"
    if any(part in role for part in ("lead","follow","pace")):
        return "lead"
    return "other"


def actor_rows(row):
    actors=row.get("actors",row.get("traffic",row.get("traffic_truth",[])))
    if isinstance(actors,dict):
        return [(str(role),item) for role,item in actors.items() if isinstance(item,dict)]
    if isinstance(actors,list):
        return [(str(item.get("role",item.get("type","unknown"))),item)
                for item in actors if isinstance(item,dict)]
    return []


@dataclass(frozen=True)
class Sample:
    time: float
    speed: float | None
    throttle: float | None
    brake: float | None
    progress: float | None
    row: dict

    @classmethod
    def load(cls,row):
        t=metric(row,"simulation_time","sim_time","time_s")
        if t is None:
            raise ValueError("A trace row has no finite simulation time")
        return cls(t,metric(row,"speed","ego_speed_mps"),metric(row,"throttle"),
                   metric(row,"brake"),metric(row,"route_index","route_progress_m"),row)


@dataclass(frozen=True)
class Actor:
    time: float
    category: str
    role: str
    actor_id: str
    self_sample: Sample
    x: float | None
    y: float | None
    speed: float | None
    clearance: float | None
    center_distance: float | None

    @classmethod
    def load(cls,step,role,row):
        return cls(step.time,matching_role(role),role,str(row.get("id",row.get("actor_id",role))),
                   step,metric(row,"x","rel_x","ego_x","forward_m"),
                   metric(row,"y","rel_y","ego_y","lateral_m"),
                   metric(row,"speed","speed_mps"),metric(row,"clearance_m","footprint_clearance_m"),
                   metric(row,"center_distance_m","distance_m"))


def first(items,predicate):
    return next((item for item in items if predicate(item)),None)


def longest(items,predicate,max_gap=.20):
    """Return the longest uninterrupted observed interval for one actor."""
    best=begin=end=None
    for item in items:
        if not predicate(item):
            begin=end=None
            continue
        if end is None or item.time-end.time>max_gap:
            begin=item
        end=item
        if best is None or end.time-begin.time>best[1]-best[0]:
            best=(begin.time,end.time)
    return best


def events_from(data):
    upstream=data.get("scenario_events",data.get("summary",{}).get("scenario_events",[]))
    if isinstance(upstream,dict):
        upstream=[dict(kind=k,**v) if isinstance(v,dict) else dict(kind=k,step=v)
                  for k,v in upstream.items()]
    result=[]
    for row in upstream if isinstance(upstream,list) else []:
        if not isinstance(row,dict):
            continue
        kind=str(row.get("kind",row.get("event","")))
        time=metric(row,"simulation_time","sim_time","time_s","time")
        if time is None:
            idx=metric(row,"step","scenario_step")
            if idx is not None:
                time=idx*.05
        if kind and time is not None:
            result.append(dict(kind=kind,role=str(row.get("role","")),time=time))
    return sorted(result,key=lambda item:item["time"])


def time_for(events,category,*terms):
    for e in events:
        role=matching_role(e["role"] or e["kind"])
        action=e["kind"].lower().removeprefix("clearance_vehicle_")
        if role==category and any(text in action for text in terms):
            return e["time"]
    return None


def in_front(item,limit=18.,width=1.6):
    return item.x is not None and item.y is not None and 0<item.x<=limit and abs(item.y)<=width


def evidence(status,**fields):
    return dict(status=status,**fields)


def assess_follow(actors):
    if not actors:
        return evidence("unmeasured",reason="no lead-vehicle actor trace")
    spans=[longest(items,lambda a: in_front(a,18.,1.6) and 4.5<=a.x
                   and a.speed is not None and a.speed>=.45 and a.self_sample.speed is not None
                   and a.self_sample.speed>=.6 and abs(a.self_sample.speed-a.speed)<=1.1)
           for items in actors.values()]
    spans=[s for s in spans if s]
    span=max(spans,key=lambda s:s[1]-s[0],default=None)
    if not any(a.x is not None and a.y is not None and a.speed is not None
               for items in actors.values() for a in items):
        return evidence("unmeasured",reason="missing ego-relative positions or lead speed")
    duration=span[1]-span[0] if span else 0.
    return evidence("passed" if duration>=1.5 else "not_passed",longest_s=duration,window_s=span,
                    required_s=1.5,criteria="moving lead 4.5–18 m ahead, inside ±1.6 m, ego/lead speed difference ≤1.1 m/s")


def recovery_time(steps,release,threshold):
    """Require a powered departure followed by sustained motion near release."""
    if release is None:
        return None
    start=None
    previous=None
    for s in steps:
        if s.time<release or s.time>release+10.:
            continue
        if previous is not None and s.time-previous>.20:
            start=None
        previous=s.time
        if (s.speed or 0.)<threshold:
            start=None
        elif start is None and (s.throttle or 0.)>=.07:
            start=s.time
        elif start is not None and s.time-start>=.3:
            return start
    return None


def assess_yield(category,actors,steps,events):
    if not actors:
        return evidence("unmeasured",reason=f"no {category} actor trace")
    cross=time_for(events,category,"cross","enter","start","moving")
    clear=time_for(events,category,"clear","finish","exit")
    merge=category=="cyclist"
    if merge:
        entered=time_for(events,category,"enter")
        command=time_for(events,category,"merge_command")
        if (entered is None or clear is None or clear<=entered or
                (command is not None and command>entered) or
                time_for(events,category,"merge_aborted") is not None):
            return evidence("not_passed",reason="missing or invalid cyclist entry/clear sequence")
        cross=command if command is not None else entered
    candidates=[]
    for items in actors.values():
        nearby=[a for a in items if in_front(a,18.,3.0) and (cross is None or a.time>=cross-(.0 if merge else .75))
                and (clear is None or a.time<=clear+.15)]
        if not nearby:
            continue
        entry=first(nearby,lambda a: in_front(a,18.,1.6) and
                    (not merge or (entered-2.5<=a.time<=entered+2. and (a.speed or 0.)>=.45)))
        if entry is None:
            continue
        before=[s.speed for s in steps if entry.time-2.5<=s.time<=entry.time and s.speed is not None]
        baseline=max(before,default=0.)
        served=[a for a in nearby if a.time>=entry.time-.5 and a.self_sample.speed is not None and
                (a.self_sample.brake or 0.)>=.13
                and a.self_sample.speed<=max(.23,baseline-.45)
                and (not merge or (baseline>=.60 and a.time<=min(clear,entry.time+2.)))]
        brake=served[0] if served else None
        release=clear
        if release is None:
            release_obs=first(items,lambda a:a.time>entry.time and a.y is not None and abs(a.y)>=2.0
                              and a.x is not None and a.x>0.)
            release=release_obs.time if release_obs else None
        resume=recovery_time(steps,release,.8) if brake and release is not None and brake.time<release else None
        candidates.append((entry,brake,resume,release,baseline))
    if not candidates:
        return evidence("not_passed",reason="no in-path crossing at the observed ego approach",
                        event_window_s=[cross,clear])
    entry,brake,resume,release,baseline=max(candidates,key=lambda c:(c[1] is not None,c[2] is not None,c[4]))
    return evidence("passed" if brake and resume is not None else "not_passed",
                    event_window_s=[cross,clear],entered_ego_path_s=entry.time,prior_ego_speed_mps=baseline,
                    brake_and_slow_s=brake.time if brake else None,
                    observed_clear_s=release,resumed_s=resume)


def assess_cyclist_encounter(actors,events):
    """Validate exposure to a moving cyclist, even when it stays in its own lane."""
    if not actors:
        return evidence("unmeasured",reason="no cyclist actor trace")
    start=time_for(events,"cyclist","start","moving","enter")
    spans=[]
    minimum=None
    for items in actors.values():
        exposed=[a for a in items if (start is None or a.time>=start-.15) and
                 a.x is not None and a.y is not None and abs(a.x)<=18. and abs(a.y)<=5. and
                 a.speed is not None and a.speed>=.65]
        measured=[a.clearance for a in exposed if a.clearance is not None]
        if measured:
            candidate=min(measured)
            minimum=candidate if minimum is None else min(minimum,candidate)
        span=longest(exposed,lambda a:a.clearance is not None and a.clearance>=.50 and
                     a.self_sample.speed is not None and a.self_sample.speed>=.60)
        if span:
            spans.append(span)
    span=max(spans,key=lambda pair:pair[1]-pair[0],default=None)
    duration=span[1]-span[0] if span else 0.
    return evidence("passed" if duration>=1.0 and minimum is not None and minimum>=.50 else "not_passed",
                    longest_s=duration,window_s=span,min_moving_encounter_clearance_m=minimum,
                    required_s=1.,required_clearance_m=.50,
                    criteria="both moving in same local scene; class/path crossing not inferred")


def assess_obstacle(actors,steps,events,follow_category=False):
    if not actors:
        return evidence("unmeasured",reason="no obstacle or lead trace")
    category="lead" if follow_category else "obstacle"
    stopped=time_for(events,category,"stop","brak","appear","enter","active")
    release=time_for(events,category,"resume","clear","depart","exit")
    candidates=[]
    for items in actors.values():
        seen=first(items,lambda a:(stopped is None or a.time>=stopped-.5) and in_front(a,17.)
                   and a.speed is not None and a.speed<=.25 and a.self_sample.speed is not None
                   and a.self_sample.speed>=.55)
        if seen is None:
            continue
        after=[a for a in items if a.time>=seen.time and (release is None or a.time<=release+.15)]
        hold=longest(after,lambda a: a.self_sample.speed is not None and a.self_sample.speed<=.20
                     and (a.self_sample.brake or 0.)>=.15 and in_front(a,17.)
                     and a.speed is not None and a.speed<=.25)
        pass_candidate=first(after,lambda a:a.x is not None and a.x<=-2.5)
        encounter=[a for a in after if pass_candidate is not None and a.time<=pass_candidate.time
                   and a.x is not None and abs(a.x)<=2.5]
        measured_clear=bool(encounter) and all(a.clearance is not None and a.clearance>=.35
                                               for a in encounter)
        lateral=bool(pass_candidate and measured_clear and all(a.y is not None and abs(a.y)>=1.2 for a in encounter))
        observed_release=release
        if observed_release is None and hold:
            moving=first(items,lambda a:a.time>hold[1] and a.speed is not None and a.speed>=.55)
            observed_release=moving.time if moving else None
        resumed=(recovery_time(steps,max(hold[1],observed_release),.85)
                 if hold and observed_release is not None and hold[0]<observed_release else None)
        candidates.append((seen,hold,lateral,pass_candidate,observed_release,resumed))
    if not candidates:
        return evidence("not_passed",reason="no stationary target ahead while ego was moving",event_window_s=[stopped,release])
    seen,hold,lateral,passed,observed_release,resumed=max(candidates,key=lambda row:
                                                       (row[2],row[5] is not None,row[1] is not None))
    valid_hold=hold is not None and hold[1]-hold[0]>=.35
    return evidence("passed" if (valid_hold and resumed is not None) or lateral else "not_passed",
                    approach_s=seen.time,
                    avoidance="lateral_pass" if lateral else "brake_to_stop" if valid_hold else None,
                    stationary_hold_s=hold, stationary_hold_duration_s=hold[1]-hold[0] if hold else 0.,
                    verified_lateral_pass_s=passed.time if lateral else None,
                    released_s=observed_release,resumed_s=resumed,
                    stop_then_resume=bool(valid_hold and resumed is not None),
                    min_lateral_pass_clearance_required_m=.35)


def minimum_record(samples,field):
    measured=[a for a in samples if getattr(a,field) is not None]
    best=min(measured,key=lambda a:getattr(a,field),default=None)
    return dict(m=getattr(best,field) if best else None,
                time_s=best.time if best else None,role=best.role if best else None,
                measured_frames=len(measured))


def summarize(values):
    values=sorted(v for v in values if number(v))
    if not values:
        return dict(count=0)
    def quantile(frac):
        index=(len(values)-1)*frac
        lo,hi=math.floor(index),math.ceil(index)
        return values[lo]+(values[hi]-values[lo])*(index-lo)
    return dict(count=len(values),mean=sum(values)/len(values),p50=quantile(.50),
                p95=quantile(.95),p99=quantile(.99),max=values[-1])


def analyze(data):
    summary=data.get("summary",{})
    rows=data.get("trace",[])
    if not rows:
        raise ValueError("Input has no trace rows")
    steps=[Sample.load(r) for r in rows]
    if any(a.time>=b.time for a,b in zip(steps,steps[1:])):
        raise ValueError("Trace times must be strictly increasing")
    groups={}
    for step in steps:
        for role,row in actor_rows(step.row):
            a=Actor.load(step,role,row)
            groups.setdefault(a.category,{}).setdefault((role,a.actor_id),[]).append(a)
    events=events_from(data)
    lap=summary.get("lap") or {}
    collisions=lap.get("collisions")
    interventions=lap.get("interventions")
    checkpoints=lap.get("checkpoints")
    visited=lap.get("visited")
    if collisions is None and isinstance(summary.get("collisions"),list):
        collisions=len(summary["collisions"])
    lap_pass=(lap.get("complete") is True and number(checkpoints) and checkpoints>0
              and checkpoints==visited and collisions == 0 and interventions == 0)
    follow=assess_follow(groups.get("lead",{}))
    pedestrian=assess_yield("pedestrian",groups.get("pedestrian",{}),steps,events)
    cyclist=assess_yield("cyclist",groups.get("cyclist",{}),steps,events)
    cyclist_encounter=assess_cyclist_encounter(groups.get("cyclist",{}),events)
    lead_stop=assess_obstacle(groups.get("lead",{}),steps,events,True)
    obstacle=assess_obstacle(groups.get("obstacle",{}),steps,events)
    stop_resume=any(row.get("stop_then_resume") for row in (obstacle,lead_stop))
    interaction_clearance={}
    for category,tracks in groups.items():
        flat=[a for sequence in tracks.values() for a in sequence]
        event_start=time_for(events,category,"cross","enter","start","brak","stop","appear")
        event_end=time_for(events,category,"clear","exit","resume","finish","depart")
        window=[a for a in flat if (event_start is None or a.time>=event_start-.5)
                    and (event_end is None or a.time<=event_end+.5)]
        interaction_clearance[category]=dict(
            all_footprints=minimum_record(flat,"clearance"),
            event_footprints=minimum_record(window,"clearance"),
            all_centers=minimum_record(flat,"center_distance"),
            event_window_s=[event_start,event_end])
    return dict(lap=dict(status="passed" if lap_pass else "not_passed",
                         checkpoints=checkpoints,visited=visited,collisions=collisions,
                         interventions=interventions,progress_m=lap.get("reached_m"),
                         mission_m=lap.get("length_m")),
                dynamic_acceptance=bool(lap_pass and all(row["status"]=="passed"
                                                       for row in (follow,pedestrian,cyclist,obstacle))
                                        and stop_resume),
                follow=follow,pedestrian_yield=pedestrian,cyclist_yield=cyclist,
                cyclist_encounter=cyclist_encounter,lead_stop=lead_stop,obstacle_avoidance=obstacle,stop_resume=stop_resume,
                timings_ms={key:summarize(r.get(key) for r in rows) for key in
                            ("sim_tick_ms","sensor_ipc_ms","control_ipc_ms","planning_ms","work_after_tick_ms")},
                road_user_detection=summary.get("vulnerable_road_users",{}),
                resources=(summary.get("recording") or {}).get("observations"),
                resource_scope=(summary.get("recording") or {}).get("scope"),
                video=(summary.get("recording") or {}).get("video"),
                actor_observations={key:sum(map(len,group.values())) for key,group in groups.items()},
                clearance=interaction_clearance,scenario_events=events,
                trace_rows=len(rows),sim_duration_s=steps[-1].time-steps[0].time,
                peak_ego_speed_mps=max((s.speed for s in steps if s.speed is not None),default=None),
                planned_ticks=summary.get("planned_ticks"),
                fusion_p95_ms=summary.get("fusion_p95_ms"),
                control_ticks_per_wall_second=summary.get("ticks_per_second"))


def chart(data,result,path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    colors={"lead":"#2978b5","pedestrian":"#a45d24","cyclist":"#167c63","obstacle":"#a83043"}
    steps=[Sample.load(r) for r in data["trace"]]
    fig, axes=plt.subplots(4,1,sharex=True,figsize=(13,9),layout="constrained")
    t=[s.time for s in steps]
    axes[0].plot(t,[s.speed for s in steps],lw=1.5,label="Ego speed")
    axes[0].plot(t,[metric(s.row,"target_speed") for s in steps],lw=.9,alpha=.75,label="Speed target")
    axes[0].set_ylabel("Speed (m/s)")
    axes[0].legend(loc="upper right",frameon=False)
    axes[1].plot(t,[s.brake for s in steps],label="Brake",color="#a83043")
    axes[1].plot(t,[s.throttle for s in steps],label="Throttle",color="#167c63",alpha=.75)
    axes[1].set_ylabel("Command")
    axes[1].legend(loc="upper right",frameon=False)
    axes[2].set_ylabel("Footprint clearance (m)")
    for category,color in colors.items():
        x=[]; y=[]
        for s in steps:
            vals=[metric(row,"clearance_m","footprint_clearance_m") for role,row in actor_rows(s.row)
                  if matching_role(role)==category]
            vals=[v for v in vals if v is not None]
            if vals:
                x.append(s.time)
                y.append(min(vals))
        if x:
            axes[2].plot(x,y,label=category,color=color)
    if axes[2].lines:
        axes[2].legend(loc="upper right",frameon=False)
    axes[3].plot(t,[s.progress for s in steps],label="Route index",color="#006475")
    axes[3].set_ylabel("Route index")
    axes[3].set_xlabel("Simulation time (s)")
    for e in result["scenario_events"]:
        for ax in axes:
            ax.axvline(e["time"],color=colors.get(matching_role(e["role"] or e["kind"]),"#777"),
                       alpha=.24,lw=.9)
    for ax in axes:
        ax.grid(alpha=.2)
    fig.suptitle(f"Dynamic CARLA lap | {result['lap']['visited']}/{result['lap']['checkpoints']} checkpoints")
    fig.savefig(path,dpi=145)
    plt.close(fig)


def resource_chart(data,path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    observed=(data.get("summary",{}).get("recording") or {}).get("samples",[])
    if not observed:
        return
    traces=(
        ("Process CPU (%; one core = 100%)",
         (("integrated_python_talos_cpu_percent","Talos + model + controller"),
          ("carla_server_cpu_percent","CARLA"),("ffmpeg_encoder_cpu_percent","Encoder"))),
        ("Resident memory (MiB)",(("integrated_python_talos_rss_mib","Talos + model + controller"),
                                  ("carla_server_rss_mib","CARLA"),("ffmpeg_encoder_rss_mib","Encoder"))),
        ("GPU device usage (%)",(("gpu_device_util_percent","GPU utilization"),)),
        ("VRAM (MiB)",(("gpu_device_vram_used_mib","Whole GPU"),("integrated_python_talos_compute_vram_mib","Talos compute process"))))
    fig,axes=plt.subplots(2,2,figsize=(12,6),layout="constrained")
    for ax,(title,items) in zip(axes.flat,traces):
        for key,label in items:
            xy=[(row["wall_seconds"],row[key]) for row in observed if key in row and "wall_seconds" in row]
            if xy:
                x,y=zip(*xy)
                ax.plot(x,y,label=label,lw=1.)
        if ax.lines:
            ax.legend(frameon=False,fontsize=8)
        ax.set_title(title)
        ax.set_xlabel("Wall-clock time (s)")
        ax.grid(alpha=.22)
    fig.suptitle("CARLA visible window, Talos process and video encoder")
    fig.savefig(path,dpi=145)
    plt.close(fig)


def markdown(result,path):
    row=result["lap"]
    names=(("Dynamic lead following","follow"),("Pedestrian yielding","pedestrian_yield"),
           ("Cyclist yielding","cyclist_yield"),("Moving cyclist encounter","cyclist_encounter"),("Lead stop","lead_stop"),("Obstacle avoidance","obstacle_avoidance"))
    lines=["# Dynamic lap verification","",
           f"Lap result **{row['status']}**. Checkpoints {row['visited']}/{row['checkpoints']}, "
           f"collisions {row['collisions']}, interventions {row['interventions']}.","",
           f"Combined dynamic acceptance **{'passed' if result['dynamic_acceptance'] else 'not passed'}**.","",
           "| Check | Status | Observation |","|---|---|---|"]
    for name,key in names:
        v=result[key]
        note=v.get("reason") or v.get("avoidance") or (
            f"{v['longest_s']:.2f} s contiguous observation" if "longest_s" in v else
            f"path entry {v.get('entered_ego_path_s')} s, braking {v.get('brake_and_slow_s')} s, resume {v.get('resumed_s')} s")
        if v.get("avoidance")=="brake_to_stop":
            note+=f", held {v['stationary_hold_duration_s']:.2f} s, resume {v['resumed_s']} s"
        lines.append(f"| {name} | {v['status']} | {note} |")
    lines.extend(["",f"Stop then resume **{'passed' if result['stop_resume'] else 'not passed'}**.","",
                  "## Minimum event-window distance","",
                  "| Actor | Minimum footprint clearance | Center distance over all frames |","|---|---:|---:|"])
    format_m=lambda n:f"{n:.2f} m" if n is not None else "unmeasured"
    for role,v in result["clearance"].items():
        lines.append(f"| {role} | {format_m(v['event_footprints']['m'])} | {format_m(v['all_centers']['m'])} |")
    if result["road_user_detection"]:
        lines.extend(["","## Detection and metric tracking","","| Actor | In-image frames | Detected | Fused | Tracked | IDs changed |",
                      "|---|---:|---:|---:|---:|---:|"])
        for role,counts in result["road_user_detection"].items():
            cols=[counts.get(name,0) for name in ("in_image_frames","detected_frames","fused_frames","tracked_frames","id_changes")]
            lines.append("| "+" | ".join(map(str,[role,*cols]))+" |")
        lines.extend(["","In-image frame counts are derived from projected boxes and can include occlusions."])
    lines.extend(["","Center distance is contextual. It is never used as footprint clearance or evidence of passing.",
                  "","## Per-stage timing","","| Stage | Samples | Median ms | P95 ms | P99 ms |",
                  "|---|---:|---:|---:|---:|"])
    for key,values in result["timings_ms"].items():
        if values["count"]:
            lines.append(f"| {key} | {values['count']} | {values['p50']:.3f} | {values['p95']:.3f} | {values['p99']:.3f} |")
    lines.extend(["","## Resource utilization","","| Metric | Samples | Median | P95 | Peak |",
                  "|---|---:|---:|---:|---:|"])
    for key,values in (result["resources"] or {}).items():
        lines.append(f"| {key} | {values['count']} | {values['p50']:.2f} | {values['p95']:.2f} | {values['max']:.2f} |")
    lines.extend(["",*(result["resource_scope"] or {}).values()])
    path.write_text("\n".join(lines)+"\n")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace",type=Path)
    parser.add_argument("--output",type=Path,required=True,help="output JSON, with sibling PNG and Markdown")
    args=parser.parse_args()
    data=json.loads(args.trace.read_text())
    result=analyze(data)
    chart(data,result,args.output.with_suffix(".png"))
    markdown(result,args.output.with_suffix(".md"))
    resource_chart(data,args.output.with_name(args.output.stem+"-resources.png"))
    args.output.write_text(json.dumps(result,indent=2,ensure_ascii=False)+"\n")
    print(json.dumps(result,indent=2,ensure_ascii=False))
