"""Model-wide explicit selection: equal scenes, preserved exclusion and policy."""
import json
from pathlib import Path
import time

import pytest
from tests.web.test_console import manager,make_run
from rtb_web.results import build_report
from rtb_web.server import Console
from rtb_native.telemetry import atomic_json


def scene_run(folder,scene,success=True):
    make_run(folder,success,status='completed' if success else 'failed')
    for name in ['leaderboard_metrics.json','leaderboard_scenario_config.json','leaderboard_run_summary.json']:
        path=folder/name;data=json.loads(path.read_text())
        for key in ['scenario_id','scene_id']:
            if key in data:data[key]=scene
        if 'runtime_summary' in data:data['runtime_summary']['scene_id']=scene
        atomic_json(path,data)


def test_model_report_equal_scene_weight_and_explicit_subset(tmp_path,monkeypatch):
    import rtb_web.results as results
    monkeypatch.setattr(results,'render_report',lambda *args:None)
    base=tmp_path/'transfuser_garage';folders=[]
    for index,(scene,passed) in enumerate([('RTB004',True),('RTB004',True),('RTB004',True),('RTB006',False)]):
        path=base/(scene+'_native_'+str(index));scene_run(path,scene,passed);folders.append(path)
    report=build_report(folders,tmp_path/'report','transfuser_garage',None)
    score=next(row for row in report['metrics'] if row['metric']=='scenario_pass')
    assert score['mean']==.5 and score['n']==2
    assert report['valid_runs']==4 and report['aggregation']=='scenario_equal'
    assert report['passability']['overall_scenario_pass_rate']==.5
    assert len(report['scenes'])==2 and (tmp_path/'report/scene_means.csv').is_file()
    subset=build_report(folders[:2],tmp_path/'subset','transfuser_garage',None)
    assert subset['valid_runs']==2 and subset['scene_count']==1
    with pytest.raises(ValueError,match='重复'):build_report([folders[0]]*2,tmp_path/'duplicate','transfuser_garage',None)
    config=folders[-1]/'leaderboard_scenario_config.json';data=json.loads(config.read_text());data['ego_stabilization_ticks']=100;atomic_json(config,data)
    with pytest.raises(ValueError,match='政策不同'):build_report(folders,tmp_path/'mixed','transfuser_garage',None)


@pytest.mark.parametrize('key,value', [
    ('episode_time_policy',{'policy':'native_episode_time.v2'}),
    ('preparation_policy','background_ready_before_rolling.v1'),
    ('navigation_policy','map_geometry_unrestricted.v1'),
    ('initial_velocity_confirmation_policy','nonstationary_horizontal.v1'),
    ('background_host_policy','native_actor_attachment_external_ego_terminal.v2'),
    ('expert_actor_presence_policy','registered_spawn_first_snapshot.v1'),
    ('expert_cleanup_policy','callbacks_fenced_before_early_finish.v1'),
    ('authored_terminal_policy','explicit_joint_ego_npc_endpoint.v1'),
])
def test_model_report_keeps_different_runtime_policies_separate(tmp_path, monkeypatch, key, value):
    import rtb_web.results as results
    monkeypatch.setattr(results, 'render_report', lambda *args: None)
    folders = []
    for scene in ['RTB004', 'RTB006']:
        folder = tmp_path/'transfuser_garage'/(scene+'_native_test')
        scene_run(folder, scene)
        folders.append(folder)
    path = folders[-1]/'leaderboard_scenario_config.json'
    data = json.loads(path.read_text())
    data[key] = value
    atomic_json(path, data)
    with pytest.raises(ValueError, match='政策不同'):
        build_report(folders, tmp_path/'mixed_time', 'transfuser_garage', None)


def test_model_wide_report_api_allows_blank_scene_but_confines_model(manager,monkeypatch):
    import rtb_web.results as results
    monkeypatch.setattr(results,'render_report',lambda *args:None)
    paths=[]
    for scene in ['RTB004','RTB006']:
        path=manager.outputs/'transfuser_garage'/(scene+'_native_test');scene_run(path,scene);paths.append(path)
    console=Console(manager)
    key=console.report(dict(model='transfuser_garage',scene='',run_ids=[p.name for p in paths]))['id']
    deadline=time.monotonic()+15
    while console.reports[key]['status']=='running' and time.monotonic()<deadline:time.sleep(.02)
    assert console.reports[key]['status']=='completed',console.reports[key]
    assert console.reports[key]['scenes']==['RTB004','RTB006']
    assert Path(console.reports[key]['path']).parent.name=='selected_scenes'
    assert console.directory_path(dict(report_id=key))['path']==console.reports[key]['path']
    with pytest.raises(ValueError):console.report(dict(model='lmdrive',scene='',run_ids=[p.name for p in paths]))


def test_frontend_all_subset_clipboard_and_empty_scene_defaults():
    import subprocess
    code=r'''
const fs=require('fs'),vm=require('vm'),assert=require('assert');
const app=fs.readFileSync('rtb_web/static/app.js','utf8');
const html=fs.readFileSync('rtb_web/static/index.html','utf8');
assert(!app.includes("selectedScenes.add('RTB085')"));
assert(!html.includes('id="max-memory"') && !html.includes('id="min-memory"'));
assert(html.includes('启动前至少空闲 10 GiB'));
assert(app.includes('max_used_memory_mib:0,min_free_memory_mib:10240'));
const elements={'result-model':{value:'a'},'result-scene':{value:''}};
const $=id=>elements[id]??(elements[id]={});
const selectedRuns=new Set(),copied=[];
const ctx={$,selectedRuns,state:{runs:[{id:'x',model:'a',scene:'RTB004',valid:true,status:'completed',metrics:{}},{id:'y',model:'a',scene:'RTB006',valid:true,status:'failed',metrics:{}},{id:'z',model:'a',scene:'RTB008',valid:false,status:'interrupted',metrics:{}}]},escapeHTML:String,badge:String,number:String,notice:()=>{},navigator:{clipboard:{writeText:async value=>copied.push(value)}}};
vm.createContext(ctx);vm.runInContext(app.slice(app.indexOf('function modelRuns()'),app.indexOf('async function refresh()')),ctx);
ctx.loadRuns();assert.deepEqual([...selectedRuns],['x','y']);assert.equal(elements.generate.disabled,false);
elements['result-scene'].value='RTB004';ctx.loadRuns(false);assert.deepEqual([...selectedRuns],['x','y']);
vm.runInContext(app.slice(app.indexOf("$('select-all-runs').onclick="),app.indexOf("$('generate').onclick=")),ctx);
elements['clear-runs'].onclick();assert.equal(selectedRuns.size,0);assert.equal(elements.generate.disabled,true);
elements['select-all-runs'].onclick();assert.deepEqual([...selectedRuns],['x','y']);
selectedRuns.delete('x');ctx.updateRunSelection();assert.equal(elements.generate.disabled,false);
(async()=>{await ctx.copyPath('/absolute/result');assert.deepEqual(copied,['/absolute/result']);
let removed=false,selected=false;ctx.navigator={};ctx.document={createElement:()=>({select:()=>selected=true,remove:()=>removed=true}),body:{appendChild:()=>{}},execCommand:command=>command==='copy'};
await ctx.copyPath('/fallback/path');assert(selected&&removed);})().catch(error=>{console.error(error);process.exitCode=1;});
'''
    result=subprocess.run(['node','-e',code],capture_output=True,text=True)
    assert result.returncode==0,result.stderr
