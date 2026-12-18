"""Actual attempt accounting is independent of pass/fail and slot retirement."""
from rtb_web.queue import QueueManager


def test_actual_attempt_counts_include_valid_failures_and_retired_evidence():
    jobs = [
        dict(status='pending'), dict(status='skipped'), dict(status='cancelled'),
        dict(status='failed', started_at=1, scoring_valid=True, reason='ego_stalled'),
        dict(status='completed', started_at=2, scoring_valid=True, retired_at=10, result_deleted=True),
        dict(status='failed', started_at=3, scoring_valid=False, error='Traceback\nRuntimeError: setup'),
        dict(status='interrupted', started_at=4, scoring_valid=False),
        dict(status='diagnostic', started_at=5, scoring_valid=False),
        dict(status='running', started_at=6),
        dict(status='failed', started_at=7),
    ]
    assert QueueManager.attempt_counts(jobs) == dict(
        started=7, finished=6, valid=2, invalid=1, interrupted=1,
        diagnostic=1, running=1, unclassified=1, invalid_reasons={'RuntimeError: setup': 1})


def test_retired_slots_do_not_inflate_active_target():
    jobs = [dict(id='old', slot_id='old', status='completed', scoring_valid=True,
                 retired_at=10, result_deleted=True),
            dict(id='new', slot_id='new', status='pending')]
    assert QueueManager.repetition_progress(None, jobs) == dict(
        target=1, valid=0, pending=1, unfilled=0, attempts=2)
