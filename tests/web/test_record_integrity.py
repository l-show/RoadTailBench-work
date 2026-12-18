from rtb_native.record_integrity import setup_integrity_findings
from rtb_web.results import run_record
from tests.web.test_console import make_run


def test_spawn_failure_overrides_successful_exit_and_cached_valid(tmp_path):
    folder=tmp_path/'transfuser_garage'/'RTB112_native_test'
    make_run(folder,True,status='completed')
    (folder/'background.log').write_text('❌ 生成失败! 位置(-37.5,105.0)\n')
    result=run_record(folder)
    assert not result['valid'] and result['passed'] is None
    assert result['integrity_findings'][0]['reason']=='actor_spawn_failure_logged'


def test_expected_teardown_and_cudnn_warning_are_not_invalid(tmp_path):
    folder=tmp_path/'lmdrive'/'RTB082_native_test'
    make_run(folder,False,status='failed')
    (folder/'background.log').write_text('Traceback (most recent call last):\nKeyboardInterrupt: RTB episode complete\nERROR: failed to destroy actor 12 : not found\n')
    (folder/'evaluator.log').write_text('UserWarning: Plan failed with a cudnnException: CUDNN_STATUS_NOT_SUPPORTED\n')
    assert setup_integrity_findings(folder)==[]
    assert run_record(folder)['valid']


def test_scan_cache_refreshes_when_log_changes(tmp_path):
    p=tmp_path/'evaluator.log';p.write_text('ready\n')
    assert not setup_integrity_findings(tmp_path)
    p.write_text('Native RTB ego spawn failed\n')
    assert setup_integrity_findings(tmp_path)


def test_server_spawn_retry_is_quarantined_not_proven_missing_actor(tmp_path):
    p=tmp_path/'runtime'/'carla';p.mkdir(parents=True)
    (p/'stdout.log').write_text('LogCarlaServer: Responding error: Spawn failed because of collision at spawn position\n')
    findings=setup_integrity_findings(tmp_path)
    assert findings[0]['severity']=='review_required'


def test_renderer_assertion_is_quarantined(tmp_path):
    p=tmp_path/'runtime'/'carla';p.mkdir(parents=True)
    (p/'stdout.log').write_text('Ensure condition failed: BaseTexture\n')
    assert setup_integrity_findings(tmp_path)[0]['reason']=='renderer_texture_assertion'


def test_spawned_prop_without_mesh_is_invalid_even_with_actor_id(tmp_path):
    p=tmp_path/'runtime'/'carla';p.mkdir(parents=True)
    (p/'stdout.log').write_text('LogCarla: Warning: Failed to set the mesh\n')
    finding=setup_integrity_findings(tmp_path)[0]
    assert finding['reason']=='scene_mesh_assignment_failed'
    assert finding['severity']=='confirmed_invalid'


def test_particle_render_warning_does_not_invalidate_attempt(tmp_path):
    p = tmp_path / 'runtime' / 'carla'
    p.mkdir(parents=True)
    (p / 'stdout.log').write_text('Bad values in FParticleSystemSceneProxy\n')
    assert setup_integrity_findings(tmp_path) == []


def test_rtb045_partial_pedestrians_accepted_only_with_spawn_evidence(tmp_path):
    from rtb_native.record_integrity import setup_integrity_review
    folder=tmp_path/'RTB045_native_test'
    p=folder/'runtime'/'carla';p.mkdir(parents=True)
    (p/'stdout.log').write_text("Failed to spawn actor 'walker.pedestrian.0045'\nSpawn failed because of collision at spawn position\n")
    assert setup_integrity_findings(folder)
    (folder/'background.log').write_text('[RTB045 participants] boarding=2/10 actor=38 blueprint=walker.pedestrian.0045\n')
    review=setup_integrity_review(folder)
    assert not review['findings'] and review['accepted_findings']
    (p/'stdout.log').write_text("Failed to spawn actor 'walker.pedestrian.0045'\nSpawn failed because of collision at spawn position\nSpawning actor 'vehicle.jeep.wrangler_rubicon'\nSpawn failed because of collision at spawn position\n")
    assert setup_integrity_findings(folder)
    (p/'stdout.log').write_text('Failed to set the mesh\n')
    assert setup_integrity_findings(folder)


def test_partial_pedestrians_exception_does_not_apply_to_other_scene(tmp_path):
    folder=tmp_path/'RTB112_native_test'
    p=folder/'runtime'/'carla';p.mkdir(parents=True)
    (p/'stdout.log').write_text("Failed to spawn actor 'walker.pedestrian.0045'\nSpawn failed because of collision at spawn position\n")
    (folder/'background.log').write_text('[RTB045 participants] boarding=2/10 actor=38 blueprint=walker.pedestrian.0045\n')
    assert setup_integrity_findings(folder)


def test_author_accepted_rtb110_render_warning_does_not_accept_spawn_failure(tmp_path):
    folder=tmp_path/'RTB110_native_test';p=folder/'runtime'/'carla';p.mkdir(parents=True)
    (p/'stdout.log').write_text('Ensure condition failed: BaseTexture\n')
    assert setup_integrity_findings(folder)==[]
    (folder/'background.log').write_text('vehicle spawn failed\n')
    assert setup_integrity_findings(folder)
