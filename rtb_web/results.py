"""Read model-separated run evidence; calculate repetition means on demand."""
import csv
import hashlib
import json
import math
from pathlib import Path
import statistics
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'RoadTailBench'))
from leaderboard.metrics.names import METRIC_NAMES
from leaderboard.metrics.scenario_pass_rate import aggregate_scenario_pass, review_saved_outcome
from rtb_native.telemetry import atomic_json
from rtb_native.record_integrity import setup_integrity_review


def read_json(path, default=None):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return default if default is not None else {}


def evidence_folder(folder):
    """Use additive authorized policy reviews only while original evidence matches."""
    target=folder.parent/'_analysis'/'native_terminal_tolerance_v1'/folder.name
    provenance=read_json(target/'completion_review.json')
    if provenance.get('source_run')==str(folder.resolve()) and not (folder/'stop_request.json').exists():
        try:
            if all(hashlib.sha256((folder/name).read_bytes()).hexdigest()==value
                   for name,value in provenance.get('source_sha256',{}).items()):
                if provenance.get('source_sha256'):return target
        except OSError:pass
    return folder


def run_record(folder):
    evidence=evidence_folder(folder)
    summary = read_json(evidence / 'leaderboard_run_summary.json')
    exit_record = read_json(folder / 'exit.json')
    metrics = read_json(evidence / 'leaderboard_metrics.json')
    live = read_json(folder / 'live_state.json')
    live['launcher'] = read_json(folder / 'launcher_state.json')
    outcome = metrics.get('metrics', {}).get('scenario_pass', {}).get('details', {})
    outcome = review_saved_outcome(outcome, metrics.get('metrics', {}).get('route_completion', {}), summary)
    integrity_review = setup_integrity_review(folder)
    integrity_findings = integrity_review['findings']
    valid = bool(outcome.get('valid')) and metrics.get('evaluation_schema_version') == 'roadtailbench.metrics.v4'
    if (integrity_findings or exit_record.get('returncode') != 0 or summary.get('error') or metrics.get('scoring_valid') is False or
            summary.get('status') in ('interrupted', 'diagnostic') or (folder / 'stop_request.json').exists()):
        valid = False
    status = summary.get('status') or ('interrupted' if exit_record.get('interrupted') else
        'failed' if exit_record.get('returncode') else 'finished' if exit_record else 'running')
    if exit_record and live.get('phase') != 'finished':
        live=dict(live,phase='finished',final_status=status,observer_error=exit_record.get('error'))
    return dict(id=folder.name, model=folder.parent.name, scene=metrics.get('scenario_id') or summary.get('scene_id') or folder.name.split('_')[0],
        reviewed=evidence!=folder, metric_source=str(evidence), status=status, reason=summary.get('termination_reason') or exit_record.get('error'),
        error=summary.get('error') or exit_record.get('error'),
        schema=metrics.get('evaluation_schema_version'), has_metrics=bool(metrics.get('metrics')) and
            metrics.get('observed_frame_count')!=0 and
            metrics.get('metrics',{}).get('route_completion',{}).get('details',{}).get('reason')!='missing_frames',
        path=str(folder), returncode=exit_record.get('returncode'), valid=valid,
        integrity_findings=integrity_findings, integrity_review=integrity_review,
        reviewed_outcome=dict(outcome, valid=valid, passed=bool(valid and outcome.get('passed'))),
        passed=bool(outcome.get('passed')) if valid else None, live=live,
        metrics={key: value.get('score') for key, value in metrics.get('metrics', {}).items()},
        updated_at=folder.stat().st_mtime)


def find_runs(outputs, models):
    return [run_record(folder) for model in models for folder in sorted((Path(outputs) / model).glob('RTB*_*'), reverse=True)
            if folder.is_dir() and not folder.is_symlink()]


def build_report(folders, target, model, scene):
    """Explicit model selection, with equal scenario weights across scenes."""
    target = Path(target)
    target.mkdir(parents=True, exist_ok=False)
    records, excluded, valid = [], [], []
    task_hashes = {}
    policies=set()
    seen=set()
    for folder in map(Path, folders):
        row = run_record(folder)
        if folder.resolve() in seen:raise ValueError('重复选择同一运行')
        seen.add(folder.resolve())
        if row['model'] != model or (scene and row['scene'] != scene):
            raise ValueError('所选运行不属于当前模型或场景筛选')
        records.append(dict(id=row['id'], path=str(folder),scene=row['scene'],valid=row['valid'], status=row['status'], reason=row['reason']))
        if not row['valid']:
            excluded.append(records[-1])
            continue
        config = read_json(evidence_folder(folder) / 'leaderboard_scenario_config.json')
        task = {k: v for k, v in config.items() if k not in ('runtime_summary', 'completion_evidence', 'runtime_framework')}
        task_hashes.setdefault(row['scene'],set()).add(hashlib.sha256(json.dumps(task, sort_keys=True).encode()).hexdigest())
        policies.add(json.dumps({key:config.get(key) for key in ('ego_mode','completion_policy','route_goal_tolerance_m','initial_speed_mode',
            'initial_speed_source','ego_stabilization_ticks','render_mode','algorithm_run_limits','preparation_policy',
            'episode_time_policy','navigation_policy','initial_velocity_confirmation_policy','background_host_policy',
            'expert_actor_presence_policy','expert_cleanup_policy','authored_terminal_policy')},sort_keys=True))
        valid.append((folder, read_json(evidence_folder(folder) / 'leaderboard_metrics.json')))
    if any(len(values)>1 for values in task_hashes.values()):
        raise ValueError('所选有效运行的场景配置不同，不能混合平均')
    if len(policies)>1:raise ValueError('所选有效运行的起步、完成、失败限制或渲染政策不同，不能混合平均')
    if not valid:
        raise ValueError('没有可用于评分的完整运行；人工终止、诊断、异常不进入均值')
    rows,scene_rows = [],[]
    scenes=sorted(task_hashes)
    multi=len(scenes)>1
    for key, (name, symbol) in METRIC_NAMES.items():
        if key in ('behavior_capability_score', 'hazard_capability_score', 'ability_score', 'behavior_scenario_pass', 'hazard_scenario_pass'):
            continue
        by_scene={}
        for folder,data in valid:
            score=data.get('metrics',{}).get(key,{}).get('score')
            if key == 'scenario_pass':
                score = float(run_record(folder)['passed'])
            if isinstance(score,(int,float)) and math.isfinite(float(score)):
                sid=data.get('scenario_id') or run_record(folder)['scene']
                by_scene.setdefault(sid,[]).append(float(score))
        for sid,scores in sorted(by_scene.items()):
            scene_rows.append(dict(scene=sid,metric=key,symbol=symbol,n=len(scores),mean=statistics.mean(scores),
                std=statistics.stdev(scores) if len(scores)>1 else None))
        values=([statistics.mean(scores) for scores in by_scene.values()] if multi else
                [score for scores in by_scene.values() for score in scores])
        if values:
            rows.append(dict(metric=key, display_name=name, symbol=symbol, n=len(values), mean=statistics.mean(values),
                std=statistics.stdev(values) if len(values) > 1 else None, minimum=min(values), maximum=max(values)))
    outcomes = []
    for folder, data in valid:
        outcome = run_record(folder)['reviewed_outcome']
        outcomes.append(dict(outcome, scene_id=data.get('scenario_id') or run_record(folder)['scene'],run_dir=str(folder)))
    passability = aggregate_scenario_pass(outcomes)
    result = dict(schema='roadtailbench.model_selection_summary.v1' if multi else 'roadtailbench.scene_repetition_summary.v1', metric_policy='roadtailbench.metrics.v4',
        model=model, scene=scene or 'all',scenes=scenes,scene_count=len(scenes),scene_metrics=scene_rows,
        aggregation='scenario_equal' if multi else 'selected_repetitions',selected_runs=records, valid_runs=len(valid), excluded_runs=excluded,
        metrics=rows, passability=passability, created_at=time.time(),
        statistics=('Arithmetic mean of scenario means; sample SD across scenarios; each scenario averages selected valid repeats' if multi else
            'Arithmetic mean and sample SD across selected valid repetitions')+'; n=1 SD is missing; no inferential tests',
        scope='This selected scene subset only; not whole-benchmark BC/HC/SP')
    atomic_json(target / 'summary.json', result)
    with (target/'scene_means.csv').open('w',encoding='utf-8-sig',newline='') as file:
        writer=csv.DictWriter(file,fieldnames=['scene','metric','symbol','n','mean','std'])
        writer.writeheader();writer.writerows(scene_rows)
    with (target / 'metric_means.csv').open('w', encoding='utf-8-sig', newline='') as file:
        writer = csv.DictWriter(file, fieldnames=['metric', 'display_name', 'symbol', 'n', 'mean', 'std', 'minimum', 'maximum'])
        writer.writeheader(); writer.writerows(rows)
    with (target / 'source_data.csv').open('w', encoding='utf-8-sig', newline='') as file:
        writer = csv.writer(file); writer.writerow(['run_id','scene', 'metric', 'score'])
        for folder, data in valid:
            for row in rows:
                if row['metric'] in data['metrics']:
                    writer.writerow([folder.name,data.get('scenario_id') or run_record(folder)['scene'],row['metric'],data['metrics'][row['metric']]['score']])
    render_report(result, target)
    return result


def render_report(result, target):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.family': 'sans-serif', 'font.sans-serif': ['DejaVu Sans'], 'font.size': 9,
                         'pdf.fonttype': 42, 'ps.fonttype': 42, 'svg.fonttype': 'none'})
    for filename, rows, limit in (
            ('basic_metrics', [r for r in result['metrics'] if r['symbol'] not in ('DS', 'RunPass')], 1.),
            ('driving_score', [r for r in result['metrics'] if r['symbol'] == 'DS'], 100.),
            ('run_pass_rate', [r for r in result['metrics'] if r['symbol'] == 'RunPass'], 1.)):
        fig, ax = plt.subplots(figsize=(7.2, 3.8), layout='constrained')
        values = [r['mean'] for r in rows]
        ax.bar(range(len(rows)), values, color='#277e91', width=.6)
        for index, row in enumerate(rows):
            if row['std'] is not None:
                ax.errorbar(index, row['mean'], yerr=row['std'], fmt='none', color='#203942', capsize=3, linewidth=.9)
        ax.set_xticks(range(len(rows)), [r['symbol'] for r in rows])
        extent=max([limit]+[r['mean']+(r['std'] or 0.) for r in rows])
        ax.set_ylim(min(0.,min([0.]+[r['mean']-(r['std'] or 0.) for r in rows]))-limit*.01, extent*1.2)
        ax.set_ylabel('Mean score; metric scale 0–%s' % int(limit))
        ax.set_title('%s · %s · valid runs=%d' % (result['model'],
            ('%d scenes'%result['scene_count']) if result.get('aggregation')=='scenario_equal' else result['scene'],result['valid_runs']), fontsize=10)
        ax.spines[['top', 'right']].set_visible(False)
        for i, row in enumerate(rows):
            ax.text(i, row['mean']+(row['std'] or 0.)+extent*.035, '%.3f' % row['mean'], ha='center', fontsize=8)
        unit='scene means' if result.get('aggregation')=='scenario_equal' else 'valid repeats'
        ax.set_xlabel('Mean ± sample SD across %s (n=1: no SD); excluded=%d' % (unit,len(result['excluded_runs'])),fontsize=7)
        fig.canvas.draw()
        atomic_json(target/(filename+'.alignment.json'),dict(status='NOT APPLICABLE',reason='Single plot area',axes_count=1))
        fig.savefig(target / (filename+'.svg'))
        fig.savefig(target / (filename+'.pdf'))
        fig.savefig(target / (filename+'.png'), dpi=300)
        fig.savefig(target / (filename+'.tiff'), dpi=600, pil_kwargs={'compression':'tiff_lzw'})
        plt.close(fig)
    atomic_json(target/'figure_notes.json',dict(
        purpose='Describe selected model results; scenario-equal means across multiple scenes; not inferential evidence',
        archetype='single quantitative panel per file',backend='Python matplotlib',
        repeat_unit='Scenario means' if result.get('aggregation')=='scenario_equal' else 'Selected attempts of the same model/scenario configuration',
        center='Arithmetic mean',spread='Sample SD (ddof=1); missing for n=1',
        tests='None; no significance or confidence interval claims',
        axis_note='Scores bounded by their metric scale; sample SD whiskers may extend beyond that scale and are not clipped',
        source_data='source_data.csv',selection='Explicit selected_runs in summary.json',
        excluded_count=len(result['excluded_runs']),n=result['valid_runs'],
        font='DejaVu Sans; SVG editable; PDF TrueType; minimum configured size 7 pt',
        formats=['SVG','PDF','PNG 300 dpi','TIFF 600 dpi'],
        alignment='Single plot area in each figure; not applicable to multi-panel alignment',
        review='Review final exported figures at intended manuscript size; template QA does not establish new scientific claims'))
