#!/usr/bin/env python3
"""SIMULATION ONLY: deliberate predicted UR5/UR7e conflict + localized repair.

Companion to dual_robot_shared_pick_place.py. Does not modify the working cell.
Both boxes are picked using the existing kinematic virtual grasp. The two
unexecuted NOMINAL transfer plans intentionally route the palms through the
same shared-space waypoint. Their combined trajectory must actually fail
MoveIt's sampled collision check, or the experiment aborts. The program then
preserves UR7e's pre-conflict prefix and replaces/retimes only its suffix.
ONLY a repaired pair that passes combined-state checking is sent to Gazebo.

This is OFFLINE predicted-conflict repair, not online collision avoidance.
Never sends the collision-unsafe nominal pair; not intended for real robots.

Install alongside dual_robot_shared_pick_place.py. Use an entirely fresh
simulation, both blocks at home, and do NOT run the previous task first.

Dry run:    python3 dual_conflict_local_repair_demo.py
Execution:  python3 dual_conflict_local_repair_demo.py --execute --ack SIMULATION_ONLY
Past data:  python3 dual_conflict_local_repair_demo.py --historical-report
"""
import argparse
import copy
import json
import math
import time
from datetime import datetime
from pathlib import Path

from dual_robot_shared_pick_place import (
    DualExchange, ROBOTS, BOX, RESULTS, RUNS, JOINTS, path_interp, combine_paths,
    prepare_world, rclpy, add_common_args, validate_common_args,
)
import coordination_utils as cu

LEGACY_SCALE = 4.0   # v1 default --scale of this demo

# A common Cartesian waypoint forces an intersection in the *proposed* paths.
# This is a controlled benchmark -- the unsafe proposed paths are NEVER run.
VIA_CANDIDATES = (
    (-0.10, 0.02, 1.02),
    (-0.12, -0.03, 1.04),
    (-0.14, 0.08, 1.03),
    (-0.08, -0.02, 1.00),
    (-0.14, -0.08, 1.06),
    (-0.16, 0.02, 1.06),
)


def duration(plan):
    return float(plan['points'][-1]['time'])


def at_end(plan):
    return dict(zip(plan['joint_names'], plan['points'][-1]['positions']))


def insert_via_dwell(combined, via_index, dwell_plan_seconds):
    """Add a waypoint hold at the common intersection. No zero-time knots."""
    q = copy.deepcopy(combined)
    points = q['points']
    anchor = points[via_index]
    when = float(anchor['time'])
    hold = {'time': when + dwell_plan_seconds,
            'positions': list(anchor['positions'])}
    for pt in points[via_index+1:]:
        pt['time'] += dwell_plan_seconds
    points.insert(via_index + 1, hold)
    assert all(b['time'] > a['time'] for a,b in zip(points, points[1:]))
    return q


def replace_suffix_with_pause(original, replacement, prefix_index, hold_seconds_plan):
    """Exact original waypoint prefix; optional wait; RRT replacement suffix.

    This is a *prefix-preserving suffix repair*, NOT a bounded local segment
    replacement. A planned pause creates a stop at the splice; smoothing and
    acceleration continuity are separate, unverified work.
    """
    if original['joint_names'] != replacement['joint_names']:
        raise RuntimeError('Unexpected UR7e joint order mismatch')
    result = copy.deepcopy(original)
    anchor = result['points'][prefix_index]
    anchor_q = anchor['positions']
    replacement_q = replacement['points'][0]['positions']
    if max(abs(a-b) for a,b in zip(anchor_q,replacement_q)) > 0.015:
        raise RuntimeError('Suffix start does not match saved prefix anchor')
    prefix = result['points'][:prefix_index + 1]
    anchor_t = anchor['time']
    # There is no extra knot if hold is zero. If nonzero, the controllers
    # remain at the original anchor until the new, delayed suffix begins.
    if hold_seconds_plan > 0:
        prefix.append({'time':anchor_t + hold_seconds_plan,
                       'positions':list(anchor_q)})
    replacement_t0 = replacement['points'][0]['time']
    for pt in replacement['points'][1:]:
        prefix.append({'time':anchor_t+hold_seconds_plan+
                       pt['time']-replacement_t0,
                       'positions':list(pt['positions'])})
    if any(b['time'] <= a['time'] for a,b in zip(prefix,prefix[1:])):
        raise RuntimeError('Invalid time at localized suffix splice')
    result['points'] = prefix
    result['goal'] = list(replacement['goal'])
    result['palm_xyz'] = list(replacement['palm_xyz'])
    result['label'] = 'ur7e_preserved_prefix_RRT_suffix'
    result['planning_time'] = original['planning_time'] + replacement['planning_time']
    return result


def pause_original_suffix(original,prefix_index,hold_seconds_plan):
    """Fallback: keep entire original geometric path, delay only its suffix."""
    result=copy.deepcopy(original)
    anchor=result['points'][prefix_index]
    t=anchor['time']
    pts=result['points']
    for pt in pts[prefix_index+1:]:
        pt['time']+=hold_seconds_plan
    pts.insert(prefix_index+1,{'time':t+hold_seconds_plan,
                               'positions':list(anchor['positions'])})
    result['label']='ur7e_preserved_prefix_temporal_suffix_repair'
    return result


class Experiment(DualExchange):
    def __init__(self,args):
        super().__init__(args)
        self.results_file=RESULTS/'dual_local_repair_benchmark.json'

    def save(self,report):
        RESULTS.mkdir(parents=True,exist_ok=True)
        self.results_file.write_text(json.dumps(report,indent=2))

    def nominal_for_via(self,start,via):
        """Plan both robots start -> via -> destination.

        Returns (plans, delays) or None; self.via_failure describes WHICH robot,
        segment and failure class stopped it (v2 diagnostics)."""
        plans={};via_times={}
        self.via_failure=None
        destinations={r:(BOX[r]['dest'][0],BOX[r]['dest'][1],1.07) for r in ROBOTS}
        for r in ROBOTS:
            p1=self.plan_checked(r,via,start,r+'_unsafe_nominal_to_shared_via')
            if p1 is None:
                self.via_failure={'robot':r,'segment':'to_shared_via','failure':self.last_failure}
                return None
            mid=dict(start);mid.update(at_end(p1))
            p2=self.plan_checked(r,destinations[r],mid,r+'_unsafe_nominal_from_shared_via')
            if p2 is None:
                self.via_failure={'robot':r,'segment':'from_shared_via','failure':self.last_failure}
                return None
            both=combine_paths(p1,p2)
            both=insert_via_dwell(both,len(p1['points'])-1,0.9)
            both['label']=r+'_intentionally_conflicting_nominal'
            plans[r]=both
            via_times[r]=duration(p1)*self.args.scale
        # Ensure arms overlap at the same Cartesian via, independent of their
        # RRTConnect planning-time differences. This is *only* a nominal plan.
        arrival=max(via_times.values())
        delays={r:max(0.,arrival-via_times[r]) for r in ROBOTS}
        return plans,delays

    def screen_vias(self,start):
        """v2: cheap IK screening of every candidate BEFORE any RRTConnect call.

        A via is usable only if BOTH arms have a collision-free IK solution
        (other arm at its current pose, attached boxes included).  Usable vias
        are ranked: not-stretched first (|elbow| >= STRETCH_ELBOW_RAD for both
        arms), then by joint distance from the current state.  The original
        six candidates are screened first; BALANCED_VIA_CANDIDATES (reach
        margin >= 4 cm for both arms) are appended.  Legacy: original order."""
        candidates=list(VIA_CANDIDATES)
        if self.legacy:
            return [{'via':v} for v in candidates],[]
        candidates+= [v for v in cu.BALANCED_VIA_CANDIDATES if v not in candidates]
        usable,rejected=[],[]
        for v in candidates:
            info={'via':v,'robots':{}}
            ok=True
            for r in ROBOTS:
                sols,fail=self.ik_solutions(r,v,start)
                if not sols:
                    info['robots'][r]={'failure':fail};ok=False;break
                elbow=abs(sols[0][f'{r}_elbow_joint'])
                info['robots'][r]={'elbow_rad':elbow,'joint_distance':cu.joint_l2(sols[0],start,JOINTS[r])}
            if not ok:
                rejected.append(info)
                print(f'[SCREEN] via {v}: rejected ({info["robots"]})')
                continue
            info['stretched']=min(x['elbow_rad'] for x in info['robots'].values())<cu.STRETCH_ELBOW_RAD
            info['cost']=sum(x['joint_distance'] for x in info['robots'].values())
            usable.append(info)
        usable.sort(key=lambda i:(i['stretched'],i['cost']))
        print('[SCREEN] usable vias in order:',[(i['via'],'stretched' if i['stretched'] else 'ok') for i in usable])
        return usable,rejected

    def coordinate(self,start):
        """Optional repeated planning benchmark, then one coordination for execution."""
        trials=getattr(self.args,'benchmark_trials',0)
        if trials:
            best=self.benchmark(start,trials)
            if getattr(self.args,'benchmark_only',False):
                raise RuntimeError('Benchmark finished (--benchmark-only); no shared transfer executed. Both robots still hold their blocks.')
            if best is not None:
                print('[BENCHMARK] Executing the last successful v2 result (re-validated before execution).')
                return best
        return self._coordinate_once(start)

    def benchmark(self,start,trials):
        modes=[m.strip() for m in self.args.benchmark_modes.split(',') if m.strip()]
        v2_scale=self.args.scale
        rows=[];best=None
        self.in_benchmark=True
        for t in range(trials):
            for mode in modes:
                self.set_legacy(mode=='legacy')
                self.args.scale=LEGACY_SCALE if mode=='legacy' else v2_scale
                first=len(self.plan_log)
                t0=time.monotonic()
                row={'trial':t+1,'mode':mode}
                try:
                    trial,report=self._coordinate_once(dict(start),save=False)
                    row.update(success=True,selected=report['selected'],
                               nominal=report['original'],
                               schedule=report.get('schedule_breakdown'))
                    if mode!='legacy':best=(trial,report)
                except RuntimeError as exc:
                    row.update(success=False,error=str(exc)[:200])
                row['seconds']=time.monotonic()-t0
                log=self.plan_log[first:]
                row['planning_requests']=len(log)
                row['failures_by_class']={}
                for e in log:
                    if not e['success']:row['failures_by_class'][e['failure']]=row['failures_by_class'].get(e['failure'],0)+1
                row['rrtconnect_failed_attempts']=sum(1 for e in log for a in e.get('attempts',[])
                                                      if a.get('failure') in (cu.PLANNER_SEARCH,cu.PLANNER_TIMEOUT))
                rows.append(row)
                print(f'[BENCHMARK] trial {t+1} {mode}: {"PASS" if row["success"] else "FAIL"} '
                      f'in {row["seconds"]:.0f}s; failures {row["failures_by_class"]}')
        self.set_legacy(False);self.args.scale=v2_scale
        self.in_benchmark=False
        summary={}
        for mode in modes:
            rs=[r for r in rows if r['mode']==mode];ok=[r for r in rs if r['success']]
            tot=[r['schedule']['total_s'] for r in ok if r.get('schedule')]
            holds=[r['selected'].get('hold_inserted_wall_s',0.) for r in ok]
            summary[mode]={'trials':len(rs),'successes':len(ok),
                'success_rate':len(ok)/len(rs) if rs else None,
                'mean_wall_planning_s':sum(r['seconds'] for r in rs)/len(rs) if rs else None,
                'mean_planning_requests':sum(r['planning_requests'] for r in rs)/len(rs) if rs else None,
                'rrtconnect_failed_attempts':sum(r['rrtconnect_failed_attempts'] for r in rs),
                'failed_ik_requests':sum(v for r in rs for k,v in r['failures_by_class'].items() if k in (cu.NO_IK,cu.IK_IN_COLLISION)),
                'mean_coordinated_makespan_s':sum(tot)/len(tot) if tot else None,
                'mean_inserted_hold_s':sum(holds)/len(holds) if holds else None}
        RUNS.mkdir(parents=True,exist_ok=True)
        target=RUNS/f'{datetime.now().strftime("%Y%m%d_%H%M%S")}_coordination_benchmark.json'
        target.write_text(json.dumps({'note':'Planning-only trials from the SAME post-pickup state; nothing in these trials was executed.',
                                      'seed':self.args.seed,'modes':modes,'summary':summary,'trials':rows},indent=2,default=str))
        print('[BENCHMARK] summary:',json.dumps(summary,indent=1,default=str))
        print('[BENCHMARK] saved:',target)
        return best

    def _search_hold(self,original,make_repaired,delays,lo,hi):
        """Smallest validated hold (v2) for one repair method; None if none."""
        def safe(h):
            trial={'ur5':self._nominal_ur5,'ur7e':make_repaired(h/self.args.scale)}
            if self.check_pair(trial,delays,dt=.13,skew=.15,stop_early=True)['invalid']:return False
            return self.check_pair(trial,delays,dt=.025,skew=.15,stop_early=True)['invalid']==0
        return cu.find_min_hold(safe,lo,hi,tol=0.5)

    def _coordinate_once(self,start,save=True):
        self.current_stage='offline_conflict_generation_and_local_repair'
        self.fresh();self.assert_scene()
        if self.attached!=set(ROBOTS):
            raise RuntimeError('Expected both blocks attached in MoveIt')
        report={'experiment':'deliberately_intersecting_shared_via',
                'warning':'Collision-unsafe nominal trajectories are NEVER executed',
                'mode':'offline_prediction_then_prefix_preserving_suffix_repair',
                'sampling_is_discrete':True, 'online_replanning':False,
                'repair_splice_velocity_continuity_guaranteed':False,
                'profile':'legacy' if self.legacy else 'v2','time_scale':self.args.scale,
                'nominal_attempts':[], 'original':None, 'selected':None}
        usable,rejected=self.screen_vias(start)
        report['via_screening']={'rejected':rejected,'usable':[{k:v for k,v in u.items()} for u in usable]}
        selected=None
        for info in usable:
            via=info['via']
            print('[BENCHMARK] Exploring common nominal via:', via)
            try:
                x=self.nominal_for_via(start,via)
            except RuntimeError as e:
                report['nominal_attempts'].append({'via':via,'error':str(e)[:250]})
                continue
            if x is None:
                report['nominal_attempts'].append({'via':via,'result':'individual_RRT_or_IK_failed',
                                                  'failure':self.via_failure})
                continue
            plans,delays=x
            if not self.valid({**at_end(plans['ur5']),**at_end(plans['ur7e'])}):
                report['nominal_attempts'].append({'via':via,'result':'combined_final_goals_invalid'})
                continue
            stat=self.check_pair(plans,delays,dt=.06,skew=.15)
            print(f'[BENCHMARK] Predicted nominal: {stat["invalid"]} invalid / {stat["checked"]} sampled states')
            report['nominal_attempts'].append({'via':via,'nominal_delays':delays,
                                              'collision':stat,
                                              'result':'conflict' if stat['invalid'] else cu.NO_CONFLICT})
            if stat['invalid']:
                selected=(via,plans,delays,stat)
                break
            print(f'[BENCHMARK] via {via}: valid nominal pair but NO predicted conflict; trying next via.')
        if selected is None:
            if save:self.save(report)
            raise RuntimeError('Could not generate a verified nominal collision from the reachable shared waypoints; NOTHING unsafe was executed')

        via,nominal,delays,collision=selected
        if collision['first_conflict_time_s'] is None:
            if save:self.save(report)
            raise RuntimeError('Collision timestamp unavailable')
        report['original']={'via_xyz':list(via),'nominal_delays_s':delays,
                            'unsafe_pair':collision,
                            'ur5_nominal_duration_s':duration(nominal['ur5'])*self.args.scale,
                            'ur7e_nominal_duration_s':duration(nominal['ur7e'])*self.args.scale,
                            'nominal_metrics':{r:cu.trajectory_metrics(nominal[r],self.args.scale) for r in ROBOTS}}
        print(f'[CONFLICT DETECTED] First predicted invalid state at about {collision["first_conflict_time_s"]:.2f}s.')
        print('[SAFETY] Original intersecting trajectories will NOT be sent to controllers.')

        # UR5 stays on its original route; only UR7e changes *after* the splice.
        original=nominal['ur7e']
        self._nominal_ur5=nominal['ur5']
        max_anchor_plan=(collision['first_conflict_time_s']-delays['ur7e']-0.7)/self.args.scale
        candidates=[i for i,p in enumerate(original['points'][:-1])
                    if p['time']>=0.15 and p['time']<=max_anchor_plan]
        if not candidates:
            if save:self.save(report)
            raise RuntimeError('No pre-conflict UR7e anchor. Need a longer approach before the collision.')
        candidates=candidates[::-1]
        if len(candidates)>7:
            candidates=[candidates[round(i*(len(candidates)-1)/6)] for i in range(7)]
        candidates=list(dict.fromkeys(candidates))
        test_log=[]
        ur5_finish=delays['ur5']+duration(nominal['ur5'])*self.args.scale
        final_xyz=(BOX['ur7e']['dest'][0],BOX['ur7e']['dest'][1],1.07)
        fixed_ur5_goal=at_end(nominal['ur5'])
        successes=[]
        max_successes=1 if self.legacy else 3
        for idx in candidates:
            if len(successes)>=max_successes:break
            t_anchor=original['points'][idx]['time']
            wall_anchor=delays['ur7e']+t_anchor*self.args.scale
            # v1 policy: UR7e resumes only after UR5 has FINISHED its whole
            # transfer (+1 s).  Kept as the upper bound / fallback; v2 searches
            # the smallest hold that passes the same combined checks.
            min_hold=max(0.3,ur5_finish+1.0-wall_anchor)
            if min_hold>60:
                continue
            state=dict(start);state.update(fixed_ur5_goal)
            state.update(dict(zip(original['joint_names'],original['points'][idx]['positions'])))
            if not self.valid(state):
                test_log.append({'anchor_index':idx,'result':'anchor_invalid_with_ur5_at_goal'})
                continue
            replacement=self.plan_checked('ur7e',final_xyz,state,'ur7e_replanned_suffix')
            # First attempt genuine RRTConnect suffix replacement, then a
            # pure temporal suffix pause as a transparent baseline fallback.
            found=None
            for method in ('prefix_RRTConnect_suffix','prefix_temporal_pause'):
                if found:break
                if method=='prefix_RRTConnect_suffix' and replacement is None:continue
                if method=='prefix_RRTConnect_suffix':
                    make=lambda hp,idx=idx,rep=replacement:replace_suffix_with_pause(original,rep,idx,hp)
                else:
                    make=lambda hp,idx=idx:pause_original_suffix(original,idx,hp)
                holds=[]
                if not self.legacy:
                    # >= 0.3 s: pause_original_suffix needs a strictly later knot
                    h,search_log=self._search_hold(original,make,dict(delays),0.3,min_hold+5.)
                    test_log.append({'anchor_index':idx,'method':method,'min_hold_search':search_log,
                                     'v1_policy_hold_wall_s':min_hold})
                    if h is not None:holds.append(h)
                holds+= [min_hold+e for e in (0.,2.,5.)]
                for hold in holds:
                    hold_plan=hold/self.args.scale
                    repaired=make(hold_plan)
                    trial={'ur5':nominal['ur5'],'ur7e':repaired}
                    delay_pair=dict(delays)
                    stat=self.check_pair(trial,delay_pair,dt=.13,skew=.15,stop_early=True)
                    test_log.append({'anchor_index':idx,'anchor_plan_time_s':t_anchor,
                                     'method':method,'hold_wall_s':hold,
                                     'coarse_invalid':stat['invalid']})
                    if stat['invalid']:continue
                    fine=self.check_pair(trial,delay_pair,dt=.025,skew=.15,stop_early=True)
                    if fine['invalid']:continue
                    # Require a second full pass before execution.
                    final=self.check_pair(trial,delay_pair,dt=.025,skew=.15)
                    if final['invalid']:continue
                    found=(method,hold,repaired,trial,delay_pair,final)
                    break
            if found is None:continue
            method,hold,repaired,trial,delay_pair,final=found
            breakdown=cu.schedule_breakdown(trial,delay_pair,self.args.scale)
            successes.append({'idx':idx,'t_anchor':t_anchor,'method':method,'hold':hold,
                              'repaired':repaired,'trial':trial,'delays':delay_pair,
                              'final':final,'breakdown':breakdown,'v1_hold':min_hold})
            print(f'[REPAIR CANDIDATE] anchor {idx}: {method}, hold {hold:.1f}s '
                  f'(v1 policy {min_hold:.1f}s), makespan {breakdown["total_s"]:.1f}s')
        if successes:
            best=min(successes,key=lambda c:(c['breakdown']['total_s'],-c['idx']))
            idx,method,hold=best['idx'],best['method'],best['hold']
            trial,delay_pair,final,repaired=best['trial'],best['delays'],best['final'],best['repaired']
            report['selected']={
                'method':method,
                'repair_robot':'ur7e',
                'preserved_prefix_points':idx+1,
                'original_ur7e_points':len(original['points']),
                'preserved_prefix_duration_s':best['t_anchor']*self.args.scale,
                'hold_inserted_wall_s':hold,
                'v1_policy_hold_wall_s':best['v1_hold'],
                'nominal_ur7e_goal':list(original['goal']),
                'repaired_ur7e_goal':list(repaired['goal']),
                'delays':delay_pair,'validation':final,
                'local_repair_not_online':True,
                'candidates_compared':[{k:c[k] for k in ('idx','method','hold','v1_hold')}|{'makespan_s':c['breakdown']['total_s']}
                                       for c in successes],
            }
            report['schedule_breakdown']=best['breakdown']
            report['repair_trials']=test_log
            if save:
                self.save(report)
                (RESULTS/'dual_local_repair_trajectories.json').write_text(
                    json.dumps({'unsafe_nominal_not_executed':nominal,
                                'executed_if_approved_repaired_pair':trial,
                                'nominal_timing_delays':delays,
                                'repaired_timing_delays':delay_pair,
                                'time_scale':self.args.scale,
                                'warning':'Discrete collision checking; sim only.'},indent=2))
            print(f'[LOCAL REPAIR PASS] {method}; {idx+1}/{len(original["points"])} original UR7e points preserved; pause {hold:.1f}s')
            print(f'[VALIDATION] {final["checked"]} sampled combined states, {final["invalid"]} invalid')
            b=best['breakdown']
            print('[SCHEDULE] makespan {:.1f}s | UR5: start delay {:.1f}s, moving {:.1f}s, holds {:.1f}s | '
                  'UR7e: start delay {:.1f}s, moving {:.1f}s, holds {:.1f}s'.format(
                      b['total_s'],b['ur5']['start_delay_s'],b['ur5']['moving_s'],b['ur5']['hold_s'],
                      b['ur7e']['start_delay_s'],b['ur7e']['moving_s'],b['ur7e']['hold_s']))
            return trial,report
        report['repair_trials']=test_log
        report['selected']={'method':'NO_SAMPLED_SAFE_PREFIX_REPAIR_FOUND'}
        if save:self.save(report)
        raise RuntimeError('Nominal conflict was verified, but no validated localized repair found. Controllers were not sent shared transfer trajectories.')


def print_historical():
    p=RESULTS/'local_repair_report.json'
    if not p.is_file():raise RuntimeError(f'Missing saved historical benchmark: {p}')
    r=json.loads(p.read_text())
    print('Previous UR5/UR7e joint-space collision/repair benchmark:')
    o=r['original_pair_0p05s']
    print('  Original invalid sampled states:',o['invalid_samples'])
    print('  First original conflict (s):',o['first_conflict_time'])
    print('  Repair status:',r['status'])
    print('  Repair is OFFLINE SUFFIX replacement, not online replanning.')
    print('  Note: This older benchmark does not include grasped blocks.')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--prepare-world',action='store_true',help='Delegates to existing world preparation; requires stopped Gazebo')
    p.add_argument('--historical-report',action='store_true',help='Inspect preexisting proven joint-space conflict benchmark without Gazebo')
    p.add_argument('--execute',action='store_true',help='Execute only an offline repaired sampled-valid trajectory in Gazebo')
    p.add_argument('--ack',default='')
    add_common_args(p,default_scale=1.)
    p.add_argument('--delay-max',type=int,default=12)
    p.add_argument('--benchmark-trials',type=int,default=0,
                   help='After both pickups: repeat conflict generation + repair N times per mode (planning only) [0,50]')
    p.add_argument('--benchmark-modes',default='v2,legacy',help='Comma list of v2,legacy')
    p.add_argument('--benchmark-only',action='store_true',help='Stop after the benchmark (no shared transfer)')
    args=p.parse_args()
    if args.historical_report:
        print_historical();return
    if args.prepare_world:
        if args.execute:p.error('Cannot prepare world and execute simultaneously')
        prepare_world();return
    if args.execute and args.ack!='SIMULATION_ONLY':
        p.error('--execute requires --ack SIMULATION_ONLY')
    validate_common_args(p,args)
    if args.legacy_planning and args.scale==1.:
        args.scale=LEGACY_SCALE
    if not 0<=args.benchmark_trials<=50:
        p.error('--benchmark-trials must be 0..50')
    if args.benchmark_trials and not args.execute:
        p.error('--benchmark-trials needs --execute --ack SIMULATION_ONLY (both pickups must run first)')
    if set(m.strip() for m in args.benchmark_modes.split(','))-{'v2','legacy',''}:
        p.error('--benchmark-modes accepts v2,legacy')
    rclpy.init()
    node=Experiment(args)
    try:
        node.run(args.execute)
        if args.execute:
            node.save_run('conflict_local_repair',{'status':'COMPLETED_SIMULATION_ONLY',
                                                   'coordination':node.coordination,'stages':node.stages})
            print('\nPASS: simulation completed AFTER verified predicted conflict and localized prefix-preserving repair')
            print('Conflict/repair evidence:',node.results_file)
        else:
            print('\nNOTE: preflight checks only pickup motions. The forced conflict and suffix repair are evaluated AFTER both virtual grasps during execution.')
    except Exception:
        print('\nSTOP at stage:',node.current_stage)
        print('Do not replay the full program from a partially completed pose. Restart the clean sim if needed.')
        raise
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main()
