"""Regression checks for real startup failure presentation and reversible deletion."""
import json
from pathlib import Path
import sys

import pytest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
sys.path.insert(0,str(Path(__file__).parent))
from rtb_native.telemetry import atomic_json
from rtb_resources import simulator_environment, check_simulator_project
from rtb_web.results import find_runs, run_record
from rtb_web.server import Console
from test_console import manager, make_run


def test_environment_isolated_from_model_but_proxy_unchanged(monkeypatch):
    for key in ('SDL_VIDEODRIVER','LD_LIBRARY_PATH','CUDA_VISIBLE_DEVICES','PYTHONPATH'):
        monkeypatch.setenv(key,'model-only')
    monkeypatch.setenv('HTTPS_PROXY','http://127.0.0.1:7890')
    env=simulator_environment({})
    assert not any(key in env for key in ('SDL_VIDEODRIVER','LD_LIBRARY_PATH','CUDA_VISIBLE_DEVICES','PYTHONPATH'))
    assert env['HTTPS_PROXY']=='http://127.0.0.1:7890'


def test_missing_game_module_fails_before_ue_spawn(tmp_path):
    exe=tmp_path/'UE4Editor';exe.touch()
    project=tmp_path/'CarlaUE4.uproject';project.touch()
    system=dict(ue_editor=str(exe),carla_project=str(project),boot_map='RTB106')
    with pytest.raises(FileNotFoundError,match='libUE4Editor-CarlaUE4.so'):check_simulator_project(system)
    module=tmp_path/'Binaries/Linux/libUE4Editor-CarlaUE4.so';module.parent.mkdir(parents=True);module.touch()
    with pytest.raises(FileNotFoundError,match='boot map'):check_simulator_project(system)
    mapfile=tmp_path/'Content/Carla/Maps/RTB106.umap';mapfile.parent.mkdir(parents=True);mapfile.touch()
    check_simulator_project(system)


def test_old_startup_failure_is_terminal_without_rewriting_history(tmp_path):
    folder=tmp_path/'transfuser_garage/RTB007_native_x';folder.mkdir(parents=True)
    atomic_json(folder/'exit.json',dict(returncode=1,error='CARLA exited during startup'))
    atomic_json(folder/'live_state.json',dict(phase='starting',updated_at=1))
    result=run_record(folder)
    assert result['status']=='failed' and result['live']['phase']=='finished'
    assert not result['has_metrics'] and not result['valid']
    assert json.loads((folder/'live_state.json').read_text())['phase']=='starting'


def test_delete_restore_scores_and_terminal_cli_directory_match(manager):
    folder=manager.outputs/'transfuser_garage/RTB085_20261116_test'
    make_run(folder)
    before={p.name:p.read_bytes() for p in folder.iterdir()}
    console=Console(manager)
    rows=find_runs(manager.outputs,['transfuser_garage'])
    assert rows[0]['metrics']['route_completion']==1.
    removed=console.delete_run(dict(model='transfuser_garage',run_id=folder.name))
    assert not folder.exists() and not find_runs(manager.outputs,['transfuser_garage'])
    assert console.trash()[0]['run_id']==folder.name
    console.restore_run(dict(model='transfuser_garage',trash_id=removed['trash_id']))
    assert {p.name:p.read_bytes() for p in folder.iterdir()}==before


def test_deletion_blocks_active_and_symlink_and_invalidates_dependent_report(manager,tmp_path):
    folder=manager.outputs/'transfuser_garage/RTB085_native_test';make_run(folder)
    console=Console(manager)
    report_dir=tmp_path/'report';report_dir.mkdir()
    console.reports['r']=dict(status='running',source_runs=[str(folder)],path=str(report_dir))
    with pytest.raises(ValueError,match='Report'):console.delete_run(dict(model='transfuser_garage',run_id=folder.name))
    console.reports['r']['status']='completed'
    console.delete_run(dict(model='transfuser_garage',run_id=folder.name))
    assert console.reports['r']['status']=='stale'
    link=folder.parent/'RTB085_native_link';link.symlink_to(tmp_path,target_is_directory=True)
    with pytest.raises(ValueError):console.delete_run(dict(model='transfuser_garage',run_id=link.name))


def test_page_exposes_language_filter_selection_recycle_and_native_command(manager):
    html=(ROOT/'rtb_web/static/index.html').read_text()
    assert 'id="language"' in html and 'id="deselect-visible"' in html and 'id="delete-dialog"' in html
    assert '<option value="managed" selected>' in html
    manager.create(dict(models=['transfuser_garage'],scenes=['RTB085'],gpu='0',mode='managed',base_port=11800))
    command=manager.snapshot()['jobs'][0]['command']
    assert command[2]==str(ROOT/'tools/rtb_native.py')
    assert '--preflight-run' in command and '--result-report' in command


def test_startup_failure_bundle_is_explicitly_invalid_and_shape_matches_success(tmp_path):
    from rtb_native.launcher import write_empty_result_bundle
    out=tmp_path/'run';out.mkdir()
    metadata=tmp_path/'metadata.json'
    atomic_json(metadata,dict(scenario_id='RTB085',reference_trajectory=[[0,0],[100,0]]))
    write_empty_result_bundle(out,'RTB085',metadata,dict(status='failed',termination_reason='startup_failed',error='missing module'))
    for name in ('leaderboard_metrics.json','leaderboard_metrics.csv','leaderboard_scenario_config.json','leaderboard_frame_log.jsonl'):
        assert (out/name).is_file()
    data=json.loads((out/'leaderboard_metrics.json').read_text())
    assert data['evaluation_schema_version']=='roadtailbench.metrics.v4'
    assert len(data['metrics'])==16 and not data['scoring_valid']
    assert data['observed_frame_count']==0
    assert not data['metrics']['scenario_pass']['details']['valid']


def test_startup_failure_retries_same_slot_without_pausing(manager):
    manager.create(dict(models=['transfuser_garage'],scenes=['RTB085','RTB099'],repeats=1,gpu='0',mode='managed',base_port=11800))
    manager.action('resume');manager.step()
    job,process,_=next(iter(manager.active.values()))
    folder=manager.outputs/job['model']/'RTB085_native_startup';folder.mkdir(parents=True)
    atomic_json(folder/'leaderboard_run_summary.json',dict(status='failed',termination_reason='startup_failed',error='missing module'))
    atomic_json(manager.directory/('result_'+job['id']+'.json'),dict(output=str(folder),error='missing module'))
    process.code=1;manager.step()
    assert not manager.state['paused'] and len(manager.active)==1
    retry=next(iter(manager.active.values()))[0]
    assert retry['retry_of']==job['id'] and retry['slot_id']==job['slot_id']
    assert sum(j['status']=='pending' for j in manager.state['jobs'])==1
    manager.action('resume');assert not manager.state.get('scheduler_error')


def test_existing_server_crash_preserves_pending_queue(manager):
    manager.create(dict(models=['transfuser_garage'],scenes=['RTB008','RTB010'],repeats=1,gpu='0',mode='existing',base_port=2000))
    manager.action('resume');manager.step()
    job,process,_=next(iter(manager.active.values()))
    folder=manager.outputs/job['model']/'RTB008_native_crash';folder.mkdir(parents=True)
    atomic_json(folder/'leaderboard_run_summary.json',dict(status='carla_unavailable',termination_reason='carla_unavailable'))
    atomic_json(manager.directory/('result_'+job['id']+'.json'),dict(output=str(folder),simulator_unavailable=True,error='RPC unavailable'))
    process.code=1;manager.step()
    assert job['status']=='carla_unavailable'
    assert not manager.state['paused'] and manager.active
    retry=next(j for j in manager.state['jobs'] if j.get('retry_of')==job['id'])
    assert retry['retry_of']==job['id'] and retry['slot_id']==job['slot_id']
    assert sum(j['status']=='pending' for j in manager.state['jobs'])==1


def test_i18n_dictionary_and_filter_actions_in_javascript():
    import subprocess
    code=r'''
const fs=require('fs'),vm=require('vm'),assert=require('assert');
let listener;const control={value:'en',addEventListener:(event,callback)=>listener=callback};
let nodes=[{nodeValue:'创建测试',parentElement:{tagName:'BUTTON'}},{nodeValue:'已选 1 / 108',parentElement:{tagName:'SPAN'}}];
const document={documentElement:{},body:{},createTreeWalker:()=>{let i=0;return {nextNode(){this.currentNode=nodes[i++];return !!this.currentNode;}};},querySelectorAll:()=>[],getElementById:()=>control};
const storage={value:'en',getItem(){return this.value;},setItem(key,value){this.value=value;}};
const context={window:{},localStorage:storage,document,NodeFilter:{SHOW_TEXT:4},MutationObserver:class{disconnect(){}observe(){}}};
vm.createContext(context);vm.runInContext(fs.readFileSync('rtb_web/static/i18n.js','utf8'),context);
const i=context.window.RTBI18N;i.start();assert.equal(nodes[0].nodeValue,'Create tests');assert.equal(nodes[1].nodeValue,'Selected 1 / 108');
listener({target:{value:'zh'}});assert.equal(nodes[0].nodeValue,'创建测试');assert.equal(storage.value,'zh');
listener({target:{value:'en'}});assert.equal(i.t('全选当前筛选'),'Select all filtered');assert.equal(i.t('取消当前筛选全选'),'Deselect all filtered');
const app=fs.readFileSync('rtb_web/static/app.js','utf8');
let selectedScenes=new Set(['RTB001','RTB085']),visibleScenes=[{id:'RTB085'},{id:'RTB099'}];
const callbacks={};const $=id=>callbacks[id]??(callbacks[id]={});let renders=0;const renderScenes=()=>renders++;
const start=app.indexOf("$('select-visible').onclick=");const end=app.indexOf("$('queue-status').onchange",start);
vm.runInNewContext(app.slice(start,end),{$,visibleScenes,selectedScenes,renderScenes});
$('select-visible').onclick();assert.deepEqual([...selectedScenes].sort(),['RTB001','RTB085','RTB099']);
$('deselect-visible').onclick();assert.deepEqual([...selectedScenes],['RTB001']);assert.equal(renders,2);
'''
    result=subprocess.run(['node','-e',code],cwd=ROOT,capture_output=True,text=True)
    assert result.returncode==0,result.stderr


def test_deleted_old_pid_reused_by_unrelated_process_does_not_block(manager):
    import os
    folder=manager.outputs/'transfuser_garage/RTB085_native_old';make_run(folder)
    atomic_json(folder/'process.json',dict(model_pid=os.getpid(),ue=dict(pid=os.getpid(),start_ticks='wrong-old-identity')))
    result=Console(manager).delete_run(dict(model='transfuser_garage',run_id=folder.name))
    assert result['deleted'] and not folder.exists()


def test_current_live_worker_identity_blocks_deletion(manager):
    import os
    folder=manager.outputs/'transfuser_garage/RTB085_native_live';make_run(folder)
    start=Path('/proc',str(os.getpid()),'stat').read_text().rsplit(')',1)[1].split()[19]
    atomic_json(folder/'process.json',dict(model_pid=os.getpid(),model_start_ticks=start))
    with pytest.raises(ValueError,match='still alive'):
        Console(manager).delete_run(dict(model='transfuser_garage',run_id=folder.name))
    assert folder.exists()


def test_fixed_dismissible_notice_deduplicates_errors_and_modal_shows_failure():
    import subprocess
    code=r'''
const fs=require('fs'),vm=require('vm'),assert=require('assert');
const app=fs.readFileSync('rtb_web/static/app.js','utf8');
const elements={notice:{},'notice-text':{},'notice-close':{}};const $=id=>elements[id]??(elements[id]={});
let start=app.indexOf('const dismissedNotices='),end=app.indexOf('async function api',start);
const ctx={$};vm.createContext(ctx);vm.runInContext(app.slice(start,end),ctx);
ctx.notice('same server error',true,'scheduler:error');assert.equal(elements.notice.hidden,false);
elements['notice-close'].onclick();assert.equal(elements.notice.hidden,true);
ctx.notice('same server error',true,'scheduler:error');assert.equal(elements.notice.hidden,true);
ctx.notice('different error',true,'scheduler:new');assert.equal(elements.notice.hidden,false);
start=app.indexOf("$('delete-confirm').onclick=");end=app.indexOf('async function showTrash()',start);
const handler=app.slice(start,end);assert(handler.includes("$('delete-error').textContent=error.message"));
elements['delete-dialog']={close:()=>{throw Error('dialog should stay open on failure');}};
Object.assign(ctx,{pendingDelete:{model:'test',run_id:'run'},api:async()=>{throw Error('still alive');},refresh:async()=>{},loadRuns:()=>{},notice:()=>{}});
vm.runInContext(handler,ctx);
(async()=>{await elements['delete-confirm'].onclick();assert.equal(elements['delete-error'].textContent,'still alive');assert.equal(elements['delete-error'].hidden,false);assert.equal(elements['delete-confirm'].disabled,false);})().catch(error=>{console.error(error);process.exitCode=1;});
'''
    result=subprocess.run(['node','-e',code],cwd=ROOT,capture_output=True,text=True)
    assert result.returncode==0,result.stderr
    css=(ROOT/'rtb_web/static/style.css').read_text()
    assert '#notice{position:fixed' in css


def test_expert_can_be_queued_and_archived_separately(manager):
    data=dict(models=['expert_replay'],scenes=['RTB007'],gpu='0',mode='managed',base_port=14500)
    created=manager.create(data)
    assert created['count']==5
    job=manager.state['jobs'][-1]
    command=manager.command(job)
    assert command[command.index('--model')+1]=='expert_replay'
    folder=manager.outputs/'expert_replay/RTB007_native_expert';make_run(folder)
    # Synthetic function uses RTB085 data; directory separation is independent.
    assert find_runs(manager.outputs,['expert_replay'])[0]['model']=='expert_replay'


def test_large_queue_paginates_and_refreshes_without_overlapping_requests():
    app=(ROOT/'rtb_web/static/app.js').read_text()
    assert 'filtered.slice(queuePage*100,(queuePage+1)*100)' in app
    assert 'if(refreshing)return' in app
    html=(ROOT/'rtb_web/static/index.html').read_text()
    assert 'id="jobs-next"' in html and 'id="queue-scope"' in html
