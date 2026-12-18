"""Read-only setup-integrity checks for archived attempts; no simulator access."""
from functools import lru_cache
from collections import deque
from pathlib import Path
import re

_SPAWN_FAILURE = re.compile(r'生成失败|\bspawn(?:ing)?\s+(?:has\s+)?failed\b', re.IGNORECASE)


@lru_cache(maxsize=16384)
def _scan(path, mtime_ns, size):
    findings = {}
    recent = deque(maxlen=10)
    with open(path, encoding='utf-8', errors='replace') as stream:
        for line_number, line in enumerate(stream, 1):
            recent.append(line)
            reason = None
            severity = 'review_required'
            if _SPAWN_FAILURE.search(line):
                reason = 'actor_spawn_failure_logged'
                if Path(path).name != 'stdout.log':
                    severity = 'confirmed_invalid'
            elif 'Ensure condition failed: BaseTexture' in line:
                reason = 'renderer_texture_assertion'
            elif 'Failed to set the mesh' in line or 'scene_mesh_assignment_failed:' in line:
                reason = 'scene_mesh_assignment_failed'
                severity = 'confirmed_invalid'
            if reason:
                # Attribute server collision errors only to a nearby explicit
                # failed walker spawn, never to an arbitrary earlier walker.
                walker_failure = (reason == 'actor_spawn_failure_logged' and
                    Path(path).name == 'stdout.log' and
                    any("Failed to spawn actor 'walker.pedestrian." in x for x in recent) and
                    not any("Spawning actor 'vehicle." in x or
                            "Failed to spawn actor 'vehicle." in x for x in recent))
                key = (reason, severity, walker_failure)
                if key not in findings:
                    findings[key] = dict(reason=reason, severity=severity, file=path,
                                         line=line_number, text=line.strip()[:1000], occurrences=0,
                                         walker_spawn_failure=walker_failure)
                findings[key]['occurrences'] += 1
    return list(findings.values())


def setup_integrity_review(folder):
    """A logged failed scene actor cannot silently count as a valid repetition.

    Do not treat generic ERROR, host-requested KeyboardInterrupt, or repeated
    cleanup of an absent actor as setup failure. A logged spawn failure requires
    review/retry even if the script catches it and returns zero.
    """
    findings = []
    for name in ('background.log', 'evaluator.log', 'runtime/carla/stdout.log'):
        path = Path(folder) / name
        try:
            stat = path.stat()
            findings.extend(_scan(str(path), stat.st_mtime_ns, stat.st_size))
        except FileNotFoundError:
            pass
    accepted = []
    # User-authorized RTB045 protocol (2026-12-08): at least one spawned
    # pedestrian is sufficient; retain partial-population warnings as evidence.
    # No exception for vehicles, missing meshes, crashes, or other scenes.
    if Path(folder).name.split('_')[0] == 'RTB045':
        spawned = False
        for name in ('background.log', 'evaluator.log'):
            path = Path(folder) / name
            if path.exists():
                with path.open(encoding='utf-8', errors='replace') as stream:
                    spawned = spawned or any(re.search(
                        r'\[RTB045 participants\] (?:boarding|alighting)=[1-9]\d*/\d+ actor=\d+ blueprint=walker\.pedestrian\.',
                        line) for line in stream)
        if spawned:
            accepted = [f for f in findings if f.get('walker_spawn_failure')]
            findings = [f for f in findings if not f.get('walker_spawn_failure')]
    policy = 'rtb045_at_least_one_pedestrian.v1' if accepted else None
    # RTB110 was explicitly restored/excluded from retesting by the author:
    # its isolated BaseTexture assertion is accepted, not its crashes/errors.
    if Path(folder).name.split('_')[0] == 'RTB110':
        accepted = [f for f in findings if f['reason']=='renderer_texture_assertion']
        findings = [f for f in findings if f['reason']!='renderer_texture_assertion']
        policy = 'rtb110_author_accepted_render_warning.v1' if accepted else None
    return dict(findings=findings, accepted_findings=accepted, policy=policy)


def setup_integrity_findings(folder):
    return setup_integrity_review(folder)['findings']
