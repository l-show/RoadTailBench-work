"""Scenario-local timers follow the evaluator's synchronous world clock."""
import ast


def redirect_scene_clock(node):
    if (isinstance(node.func, ast.Attribute) and isinstance(node.func.value, ast.Name)
            and node.func.value.id == 'time'):
        if node.func.attr == 'time':
            node.func = ast.Name('_rtb_scene_sim_time', ast.Load())
        elif node.func.attr == 'sleep':
            node.func = ast.Name('_rtb_scene_no_wall_sleep', ast.Load())


def scene_clock_namespace(world):
    return dict(_rtb_scene_sim_time=lambda: float(world.get_snapshot().timestamp.elapsed_seconds),
                _rtb_scene_no_wall_sleep=lambda seconds: None)
