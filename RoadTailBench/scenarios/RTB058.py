import sys
import carla
import time
import math
import random

# 1. 动态引入标准化函数库路径
LIBRARY_PATH = r"G:\RoadTailCode\标准化函数库"
if LIBRARY_PATH not in sys.path:
    sys.path.append(LIBRARY_PATH)

# 全局导入标准化函数库
import RoadTailBenchInitV9 as RTB

# ==========================================
# 2. 轨迹数据硬编码区域 (剔除了表头，仅保留纯数字部分)
# ==========================================
RAW_TRAJ_MOTO = [
    (57.007, 14.695, 170.731),
    (56.809, 14.727, 170.731),
    (56.3, 14.806, 171.361),
    (55.807, 14.889, 169.74),
    (55.318, 14.996, 165.093),
    (54.829, 15.132, 162.58),
    (54.343, 15.301, 158.866),
    (53.877, 15.488, 158.029),
    (53.401, 15.68, 158.029),
    (52.936, 15.867, 158.323),
    (52.466, 16.053, 158.619),
    (51.983, 16.236, 159.938),
    (51.517, 16.397, 162.456),
    (51.026, 16.544, 164.007),
    (50.529, 16.682, 164.974),
    (50.036, 16.809, 166.536),
    (49.547, 16.919, 168.043),
    (49.056, 17.018, 169.173),
    (48.551, 17.11, 170.308),
    (48.05, 17.19, 171.343),
    (47.548, 17.263, 172.709),
    (47.052, 17.32, 174.122),
    (46.544, 17.359, 176.371),
    (46.031, 17.376, -179.681),
    (45.522, 17.358, -176.502),
    (45.014, 17.321, -175.058),
    (44.517, 17.271, -172.478),
    (44.008, 17.187, -169.853),
    (43.496, 17.094, -168.501),
    (43.009, 16.982, -165.864),
    (42.523, 16.846, -162.495),
    (42.039, 16.682, -159.54),
    (41.58, 16.495, -157.373),
    (41.101, 16.295, -157.303),
    (40.64, 16.102, -156.911),
    (40.183, 15.899, -155.65),
    (39.723, 15.691, -155.65),
    (39.263, 15.481, -155.02),
    (38.788, 15.26, -155.02),
    (38.339, 15.05, -155.02),
    (37.877, 14.825, -152.393),
    (37.418, 14.584, -151.973),
    (36.988, 14.352, -151.502),
    (36.535, 14.098, -149.908),
    (36.106, 13.838, -147.854),
    (35.685, 13.564, -146.056),
    (35.276, 13.281, -144.098),
    (34.869, 12.986, -143.888),
    (34.449, 12.675, -142.733),
    (34.046, 12.364, -142.033),
    (33.65, 12.053, -141.473),
    (33.262, 11.734, -139.983),
    (32.897, 11.425, -138.996),
    (32.508, 11.074, -136.563),
    (32.162, 10.724, -133.971),
    (31.814, 10.355, -132.912),
    (31.476, 9.988, -132.028),
    (31.148, 9.614, -130.939),
    (30.807, 9.221, -130.939),
    (30.475, 8.838, -130.939),
    (30.14, 8.451, -130.939),
    (29.817, 8.079, -130.939),
    (29.472, 7.682, -131.009),
    (29.13, 7.305, -133.869),
    (28.767, 6.954, -138.154),
    (28.37, 6.624, -142.37),
    (27.957, 6.34, -148.411),
    (27.52, 6.089, -151.886),
    (27.078, 5.854, -151.956),
    (26.633, 5.617, -152.42),
    (26.175, 5.404, -156.891),
    (25.699, 5.2, -156.891),
    (25.235, 5.002, -156.891),
    (24.773, 4.807, -157.62),
    (24.312, 4.619, -157.867),
    (23.833, 4.424, -157.867),
    (23.369, 4.235, -157.867),
    (22.897, 4.043, -157.867),
    (22.409, 3.851, -159.563),
    (21.936, 3.683, -161.318),
    (21.464, 3.537, -163.698),
    (20.98, 3.399, -164.461),
    (20.496, 3.267, -165.365),
    (20.001, 3.142, -166.916),
    (19.506, 3.037, -168.454),
    (19.001, 2.935, -169.608),
    (18.485, 2.852, -171.224),
    (17.999, 2.776, -171.224),
    (17.501, 2.7, -171.224),
    (16.99, 2.621, -171.224),
    (16.481, 2.547, -172.808),
    (15.975, 2.483, -172.808),
    (15.463, 2.418, -172.808),
    (14.962, 2.355, -172.561),
    (14.473, 2.289, -172.281),
    (13.975, 2.222, -172.281),
    (13.468, 2.153, -172.281),
    (12.961, 2.084, -172.281),
    (12.455, 2.016, -172.281),
    (11.95, 1.947, -172.281),
    (11.445, 1.879, -172.281),
    (10.956, 1.823, -174.771),
    (10.448, 1.79, -177.073),
    (9.953, 1.767, -177.804),
    (9.437, 1.751, -178.574),
    (8.925, 1.74, -179.361),
    (8.414, 1.735, -179.361),
    (7.905, 1.729, -179.361),
    (7.388, 1.732, 178.628),
    (6.89, 1.758, 175.624),
    (6.389, 1.813, 171.449),
    (5.881, 1.897, 169.356),
    (5.398, 2.001, 166.817),
    (4.895, 2.124, 165.621),
    (4.417, 2.261, 162.359),
    (3.924, 2.426, 160.865),
    (3.458, 2.598, 159.411),
    (2.974, 2.781, 158.96),
    (2.494, 2.967, 158.82),
    (2.031, 3.146, 158.82),
    (1.555, 3.331, 158.82),
    (1.074, 3.526, 154.579),
    (0.623, 3.768, 150.336),
    (0.188, 4.024, 147.592),
    (-0.241, 4.313, 144.882),
    (-0.647, 4.623, 141.211),
    (-1.03, 4.941, 139.449),
    (-1.417, 5.293, 135.984),
    (-1.766, 5.641, 134.654),
    (-2.119, 6.023, 130.979),
    (-2.446, 6.4, 130.979),
    (-2.782, 6.786, 130.979),
    (-3.111, 7.165, 130.979),
    (-3.448, 7.553, 130.979),
    (-3.784, 7.94, 130.979),
    (-4.122, 8.329, 131.049),
    (-4.464, 8.719, 131.636),
    (-4.8, 9.086, 133.484),
    (-5.154, 9.457, 133.703),
    (-5.509, 9.816, 135.35),
    (-5.877, 10.179, 135.35),
    (-6.228, 10.526, 135.497),
    (-6.589, 10.881, 135.567),
    (-6.942, 11.224, 136.148),
    (-7.316, 11.583, 136.148),
    (-7.687, 11.936, 137.01),
    (-8.069, 12.285, 137.749),
    (-8.448, 12.624, 138.471),
    (-8.832, 12.96, 138.853),
    (-9.204, 13.285, 139.067),
    (-9.6, 13.626, 139.347),
    (-9.99, 13.957, 140.141),
    (-10.383, 14.284, 140.212),
    (-10.784, 14.619, 140.212),
    (-11.184, 14.943, 141.106),
    (-11.574, 15.258, 141.106),
    (-11.974, 15.576, 142.051),
    (-12.366, 15.88, 142.632),
    (-12.775, 16.187, 143.506),
    (-13.192, 16.491, 144.508),
    (-13.615, 16.787, 145.409),
    (-14.043, 17.075, 146.714),
    (-14.463, 17.342, 147.972),
    (-14.906, 17.608, 150.16),
    (-15.354, 17.854, 152.648),
    (-15.819, 18.083, 154.959),
    (-16.286, 18.295, 156.481),
    (-16.76, 18.493, 158.047),
    (-17.234, 18.674, 159.755),
    (-17.712, 18.846, 161.238),
    (-18.187, 19.001, 162.191),
    (-18.685, 19.157, 163.01),
    (-19.172, 19.296, 165.981),
    (-19.656, 19.41, 167.012),
    (-20.162, 19.526, 167.012),
    (-20.65, 19.639, 167.012),
    (-21.15, 19.745, 168.362),
    (-21.663, 19.845, 170.068),
    (-22.165, 19.923, 172.553),
    (-22.678, 19.975, 174.883),
    (-23.95, 20.089, 174.883),
    (-26.413, 20.301, 175.704),
    (-28.99, 20.432, 178.644),
    (-31.481, 20.447, 179.879),
    (-34.058, 20.448, -179.958),
    (-41.035, 20.442, -179.958),
    (-45.794, 20.439, -179.958),
    (-51.267, 20.434, -179.818),
    (-58.897, 20.309, -178.736),
    (-66.368, 20.144, -178.736),
    (-74.138, 20.031, -179.599),
    (-81.96, 19.967, -179.227),
    (-89.422, 19.873, -179.367),
    (-97.03, 19.793, -179.437),
    (-104.884, 19.714, -179.297),
    (-112.397, 19.623, -179.367),
    (-119.984, 19.558, -179.577),
    (-127.755, 19.509, -179.647),
    (-135.195, 19.421, -179.157),
    (-142.988, 19.299, -179.087),
    (-150.487, 19.156, -178.473),
    (-157.99, 18.961, -178.885),
    (-165.613, 18.813, -178.885),
    (-173.236, 18.608, -177.73),
    (-180.715, 18.034, -172.993),
    (-188.223, 16.73, -167.294),
    (-195.71, 14.738, -162.159),
    (-202.949, 11.968, -155.895),
    (-209.7, 8.431, -148.215),
    (-215.856, 3.738, -138.007),
    (-221.092, -1.799, -130.294),
    (-225.731, -7.949, -121.611),
    (-229.357, -14.791, -114.135),
    (-231.963, -21.815, -106.339),
    (-233.704, -29.359, -98.925),
    (-234.487, -37.065, -93.087),
    (-234.659, -44.563, -90.86),
    (-234.599, -52.06, -87.749),
    (-234.226, -59.794, -87.418),
    (-233.895, -67.281, -87.555),
    (-233.61, -74.773, -88.711),
    (-233.516, -82.272, -89.537),
    (-233.234, -90.017, -87.313),
    (-232.944, -97.76, -87.919),
    (-232.716, -105.381, -89.0),
    (-232.527, -113.003, -87.885),
    (-232.25, -120.497, -87.885),
    (-231.974, -127.992, -87.885),
    (-231.684, -135.736, -87.54),
    (-231.183, -143.219, -86.471),
    (-230.786, -150.957, -87.954),
    (-230.535, -158.576, -88.569),
    (-230.39, -166.327, -88.982),
    (-230.252, -174.075, -88.982),
    (-230.025, -181.823, -87.423),
    (-229.676, -189.568, -87.423),
    (-229.361, -196.562, -87.423),
    (-229.361, -196.562, -87.826),
]

RAW_TRAJ_MUSTANG = """
-3.42	-48.638	91.581
-3.42	-48.638	91.371
-3.42	-48.638	91.974
-3.42	-48.638	91.974
-3.428	-48.465	92.541
-3.486	-47.203	92.681
-3.548	-45.912	92.994
-3.615	-44.63	92.994
-3.679	-43.344	92.621
-3.738	-42.092	92.691
-3.798	-40.801	92.691
-3.856	-39.563	92.691
-3.885	-38.266	90.499
-3.899	-36.995	90.883
-3.921	-35.692	91.023
-3.956	-33.715	91.023
-4.003	-31.144	91.023
-4.044	-28.57	90.883
-4.083	-26.021	90.883
-4.119	-23.456	90.743
-4.15	-20.942	90.673
-4.181	-18.46	90.743
-4.214	-15.924	90.743
-4.248	-13.333	90.813
-4.288	-10.761	91.043
-4.336	-8.162	91.043
-4.387	-5.596	91.183
-4.44	-3.055	91.253
-4.496	-0.484	91.253
-4.543	2.127	90.681
-4.55	4.662	89.639
-4.461	7.251	86.692
-4.228	9.799	81.358
-3.768	12.33	77.516
-3.016	14.705	70.021
-1.876	16.967	56.839
-0.32	18.998	48.117
1.666	20.624	30.087
3.96	21.713	23.197
6.339	22.71	21.889
8.738	23.6	18.909
11.241	24.315	12.297
13.784	24.675	5.227
16.258	24.783	-0.092
18.861	24.678	-5.428
21.399	24.421	-6.715
23.959	24.094	-7.345
26.465	23.771	-7.345
29.355	23.399	-7.345
35.372	22.622	-7.664
41.735	21.584	-9.534
48.036	20.496	-10.225
54.288	19.342	-10.539
60.614	18.197	-9.909
66.963	17.13	-9.201
73.412	16.085	-9.201
79.54	15.092	-9.201
86.796	13.917	-9.201
94.191	12.705	-9.509
101.871	11.419	-9.509
109.271	10.18	-9.509
117.427	8.813	-9.509
126.337	7.293	-10.01
135.181	5.739	-9.636
143.89	4.3	-9.163
"""

RAW_TRAJ_EGO = """
11.085	143.298	-87.951
11.085	143.298	-87.951
11.085	143.298	-87.951
11.085	143.298	-88.091
11.085	143.298	-89.415
11.133	141.526	-88.43
11.358	131.477	-90.011
11.361	121.491	-89.941
11.371	111.133	-89.941
11.321	101.282	-90.461
11.244	90.879	-90.321
11.189	80.972	-90.251
11.177	70.63	-90.018
11.176	64.879	-90.018
11.176	64.879	-90.018
11.176	64.879	-90.018
11.176	64.879	-90.018
11.176	64.879	-90.018
11.176	64.879	-90.018
11.176	64.879	-90.018
11.176	64.879	-90.018
11.176	64.879	-90.401
11.101	61.602	-91.301
10.871	51.458	-91.301
10.234	41.486	-100.629
7.07	31.929	-117.443
-0.03	24.49	-147.108
-8.923	19.998	-164.952
-13.481	19.46	171.445
-14.187	19.55	172.78
-17.439	19.931	173.59
-27.571	20.515	179.587
-37.546	20.298	-177.626
-47.556	19.819	-177.223
-57.82	19.356	-178.252
-67.972	19.191	-179.746
-78.215	19.148	179.942
-88.405	19.159	179.942
-98.49	19.169	179.942
-108.39	19.177	-179.988
-118.812	19.127	-179.458
-128.902	19.032	-179.458
-139.178	18.934	-179.458
-149.344	18.831	-178.965
"""




# === RoadTailBench Opt: ego endpoint cleanup guard ===
_RTB_OPT_EGO_GOAL_XY = (-149.344, 18.831)
_RTB_OPT_EGO_TYPE_ID = 'vehicle.audi.tt'
_RTB_OPT_EGO_ROLE_NAMES = ['ego', 'hero']
_RTB_OPT_GOAL_RADIUS_M = 5.0
_RTB_OPT_GOAL_HITS = 0


def _rtb_opt_is_alive(actor):
    return bool(actor is not None and hasattr(actor, 'is_alive') and actor.is_alive)


def _rtb_opt_iter_actor_values(value, seen=None):
    if seen is None:
        seen = set()
    obj_id = id(value)
    if obj_id in seen:
        return
    seen.add(obj_id)
    if _rtb_opt_is_alive(value) and hasattr(value, 'get_location'):
        yield value
    elif isinstance(value, dict):
        for item in value.values():
            yield from _rtb_opt_iter_actor_values(item, seen)
    elif isinstance(value, (list, tuple, set)):
        for item in value:
            yield from _rtb_opt_iter_actor_values(item, seen)


def _rtb_opt_actor_matches_ego(actor):
    if not _rtb_opt_is_alive(actor):
        return False
    try:
        role_name = actor.attributes.get('role_name', '')
        if role_name in _RTB_OPT_EGO_ROLE_NAMES:
            return True
    except Exception:
        pass
    try:
        if _RTB_OPT_EGO_TYPE_ID and actor.type_id == _RTB_OPT_EGO_TYPE_ID:
            return True
    except Exception:
        pass
    return False


def _rtb_opt_find_ego(local_vars):
    preferred_names = ('ego', 'ego_vehicle', 'vehicle_ego', 'v3_ego', 'v2_ego', 'agent_ego', 'audi', 'tesla', 'moto', 'truck', 'firetruck')
    for name in preferred_names:
        if name in local_vars:
            for actor in _rtb_opt_iter_actor_values(local_vars[name]):
                if _rtb_opt_actor_matches_ego(actor) or 'ego' in name.lower():
                    return actor
    for value in local_vars.values():
        for actor in _rtb_opt_iter_actor_values(value):
            if _rtb_opt_actor_matches_ego(actor):
                return actor
    return None


def _rtb_opt_collect_scene_actors(local_vars, world):
    actors = []
    seen = set()

    def add(actor):
        if not _rtb_opt_is_alive(actor):
            return
        try:
            actor_id = actor.id
        except Exception:
            actor_id = id(actor)
        if actor_id in seen:
            return
        seen.add(actor_id)
        actors.append(actor)

    for key in ('actor_list', 'actors', 'vehicles', 'spawned_actors'):
        if key in local_vars:
            for actor in _rtb_opt_iter_actor_values(local_vars[key]):
                add(actor)
    for value in local_vars.values():
        for actor in _rtb_opt_iter_actor_values(value):
            add(actor)
    try:
        world_actors = world.get_actors()
        for pattern in ('vehicle.*', 'walker.*', 'sensor.*', 'controller.*', 'static.prop.*', 'static.trigger.*'):
            for actor in world_actors.filter(pattern):
                add(actor)
    except Exception:
        pass
    return actors


def _rtb_opt_cleanup_scene(local_vars, client, world):
    actors = _rtb_opt_collect_scene_actors(local_vars, world)
    try:
        commands = [carla.command.DestroyActor(actor.id) for actor in actors if _rtb_opt_is_alive(actor)]
        if commands:
            client.apply_batch(commands)
        return
    except Exception:
        pass
    for actor in actors:
        try:
            if _rtb_opt_is_alive(actor):
                actor.destroy()
        except Exception:
            pass


def _rtb_opt_goal_guard(local_vars, client, world):
    global _RTB_OPT_GOAL_HITS
    if _RTB_OPT_EGO_GOAL_XY is None:
        _RTB_OPT_GOAL_HITS = 0
        return False
    ego_actor = _rtb_opt_find_ego(local_vars)
    if not _rtb_opt_is_alive(ego_actor):
        _RTB_OPT_GOAL_HITS = 0
        return False
    try:
        loc = ego_actor.get_location()
        dist = ((loc.x - _RTB_OPT_EGO_GOAL_XY[0]) ** 2 + (loc.y - _RTB_OPT_EGO_GOAL_XY[1]) ** 2) ** 0.5
    except Exception:
        _RTB_OPT_GOAL_HITS = 0
        return False
    if dist <= _RTB_OPT_GOAL_RADIUS_M:
        _RTB_OPT_GOAL_HITS += 1
    else:
        _RTB_OPT_GOAL_HITS = 0
    if _RTB_OPT_GOAL_HITS >= 2:
        print('[RoadTailBench Opt] Ego reached trajectory endpoint; cleaning all scene actors and ending simulation.')
        _rtb_opt_cleanup_scene(local_vars, client, world)
        return True
    return False
# === End RoadTailBench Opt guard ===

def main():
    actor_list = []
    client = carla.Client('localhost', 2000)
    client.set_timeout(10.0)

    try:
        world = client.get_world()
        carla_map = world.get_map()
        dt = 0.05

        # 1. 环境初始化：帧率同步与天气系统
        # ==========================================
        RTB.enable_synchronous_mode(world, dt=dt)

        # 设置天气 (由于截图未展示，暂时采用内置高可见度预设，您可以随时替换配置参数)
        weather = carla.WeatherParameters(
            cloudiness=40.0,
            precipitation=5.0,
            precipitation_deposits=0.0,
            wind_intensity=100.0,
            sun_azimuth_angle=90.0,
            sun_altitude_angle=12.0,
            fog_density=2.0,
            fog_distance=0.75,
            fog_falloff=0.1,
            wetness=0.0,
            scattering_intensity=6.5,
            mie_scattering_scale=0.21,
            rayleigh_scattering_scale=0.07,
            dust_storm=0.0
        )
        world.set_weather(weather)
        print("[场景配置] 天气系统已设置。")

        # 2. 轨迹数据清洗与解析
        # ==========================================
        # 调用标准库强大的字符串轨迹一键提取与去重功能
        cleaned_moto = RTB.clean_trajectory(RAW_TRAJ_MOTO, min_dist=1)
        traj_moto = RTB.interpolate_trajectory(cleaned_moto, interval=1)

        traj_mustang = RTB.parse_string_trajectory(RAW_TRAJ_MUSTANG, min_dist=0.5)
        traj_ego = RTB.parse_string_trajectory(RAW_TRAJ_EGO, min_dist=0.5)

        # 🚀 【新增功能】画出所有车辆的预设灰色轨迹线
        RTB.draw_preset_trajectory(world, traj_moto, color=carla.Color(150, 150, 150))
        RTB.draw_preset_trajectory(world, traj_mustang, color=carla.Color(150, 150, 150))
        RTB.draw_preset_trajectory(world, traj_ego, color=carla.Color(150, 150, 150))

        # 3. 车辆生成与安全挂载
        # ==========================================
        # -- 实体 1: 摩托车 --
        mx, my, myaw = traj_moto[0]
        moto = RTB.spawn_vehicle(world, 'vehicle.yamaha.yzf', x=mx, y=my, yaw=myaw)
        if moto: actor_list.append(moto)

        # -- 实体 2: Mustang --
        mx2, my2, myaw2 = traj_mustang[0]
        mustang = RTB.spawn_vehicle(world, 'vehicle.ford.mustang', x=mx2, y=my2, yaw=myaw2)
        if mustang: actor_list.append(mustang)

        # -- 实体 3: Audi Ego --
        ex, ey, eyaw = traj_ego[0]
        ego = RTB.spawn_vehicle(world, 'vehicle.audi.tt', x=ex, y=ey, yaw=eyaw, role_name='ego')
        if ego: actor_list.append(ego)

        # 4. 赋予初始动力学状态
        # ==========================================
        # 为车辆瞬间注入速度，规避从0启动的漫长物理预热和滑膜
        if moto: RTB.set_vehicle_initial_speed(moto, target_speed_kmh=40.0, yaw_deg=myaw)
        if mustang: RTB.set_vehicle_initial_speed(mustang, target_speed_kmh=30.0, yaw_deg=myaw2)
        if ego: RTB.set_vehicle_initial_speed(ego, target_speed_kmh=60.0, yaw_deg=eyaw)

        # 5. PID控制器配置与剧本状态机编排
        # ==========================================
        # -- 摩托车控制与剧本 (精准空间坐标触发版) --
        pid_lon_moto = RTB.PIDLongitudinalController(preset='motorcycle')
        pid_lat_moto = RTB.PIDLateralController(preset='motorcycle')
        moto_idx = 0

        # 起步速度设为 40 (与物理注入速度保持一致，防止起步瞬间暴冲)
        moto_sm = RTB.MultiStageBehaviorMachine(initial_speed=40.0)
        # 阶段1：发车后立刻在大直道加速到 80km/h
        moto_sm.add_stage(trigger_type='immediate', target_speed=80.0, accel=20.0)
        # 阶段2：坐标 X < 45 时 (距离弯道还有一段距离)，立刻重刹减速到 25km/h 安全过弯
        moto_sm.add_stage(trigger_type='x_less', target_speed=25.0, trigger_val=45.0, accel=35.0)
        # 阶段3：坐标 X < -15 时 (已经彻底驶出弯道)，重新全油门加速到 90km/h
        moto_sm.add_stage(trigger_type='x_less', target_speed=90.0, trigger_val=-15.0, accel=15.0)

        # -- Mustang控制与剧本 --
        pid_lon_mustang = RTB.PIDLongitudinalController(preset='default_car')
        pid_lat_mustang = RTB.PIDLateralController(preset='default_car')
        mustang_idx = 0
        mustang_sm = RTB.MultiStageBehaviorMachine(initial_speed=30.0)
        # 等待3s平滑加速到70
        mustang_sm.add_stage(trigger_type='time', target_speed=70.0, trigger_val=3.0, accel=10.0)

        # -- Ego控制与剧本 --
        pid_lon_ego = RTB.PIDLongitudinalController(preset='default_car')
        pid_lat_ego = RTB.PIDLateralController(preset='default_car')
        ego_idx = 0
        ego_sm = RTB.MultiStageBehaviorMachine(initial_speed=60.0)
        # 当车辆穿过 y=64 的分界线时减速到20；随之在新的阶段中等待2s后恢复60
        ego_sm.add_stage(trigger_type='y_less', target_speed=20.0, trigger_val=64.0, accel=25.0)
        ego_sm.add_stage(trigger_type='time', target_speed=60.0, trigger_val=2.0, accel=15.0)

        # 6. 仿真主循环（帧率同步与环境清理守护）
        # ==========================================
        sim_time = 0.0
        print("[RoadTailBench] 🚀 长尾场景剧本已部署完毕，仿真正式启动！")

        while True:
            # 记录本帧开始的时间，用于补齐时钟
            start_time = time.time()
            world.tick()
            if _rtb_opt_goal_guard(locals(), client, world):
                break
            sim_time += dt

            # --------------- 车辆控制逻辑与出界守护 ---------------

            # 【执行 摩托车 逻辑】
            if moto and moto.is_alive:
                    speed_moto = moto_sm.tick(moto.get_location(), sim_time, dt)

                    # 🚀 【关键优化】: 动态预瞄防乱转防丢参数
                    target_wp, moto_idx = RTB.get_target_waypoint(
                        moto.get_location(),
                        traj_moto,
                        moto_idx,
                        min_lookahead=1.0,
                        speed_kmh=speed_moto,
                        max_search_ahead=150,  # 优化1: 插值后轨迹点很密，放大局部滑窗，往前搜150个点，防止速度快时跟丢
                        fallback_dist=4.0  # 优化2: 极其严格的兜底！只要偏离轨迹超过 4 米，立刻触发全图O(N)全局搜索强行拉回，杜绝原地乱转！
                    )

                    if target_wp:
                        RTB.apply_pid_control(moto, pid_lon_moto, pid_lat_moto, speed_moto, target_wp)
                        # (可选) 画出摩托车的牵引线，观察它过弯时的预瞄动态
                        RTB.draw_lookahead_point(world, moto.get_location(), target_wp, color=carla.Color(255, 0, 0))

            # 【执行 Mustang 逻辑】
            if mustang and mustang.is_alive:
                if RTB.check_vehicle_out_of_bounds(mustang, carla_map, auto_destroy=True):
                    mustang = None
                else:
                    speed_mustang = mustang_sm.tick(mustang.get_location(), sim_time, dt)
                    target_wp, mustang_idx = RTB.get_target_waypoint(
                        mustang.get_location(), traj_mustang, mustang_idx, speed_kmh=speed_mustang
                    )
                    if target_wp:
                        RTB.apply_pid_control(mustang, pid_lon_mustang, pid_lat_mustang, speed_mustang, target_wp)

            # 【执行 Ego 逻辑】
            if ego and ego.is_alive:
                if RTB.check_vehicle_out_of_bounds(ego, carla_map, auto_destroy=True):
                    ego = None
                else:
                    speed_ego = ego_sm.tick(ego.get_location(), sim_time, dt)
                    target_wp, ego_idx = RTB.get_target_waypoint(
                        ego.get_location(), traj_ego, ego_idx, speed_kmh=speed_ego
                    )
                    if target_wp:
                        RTB.apply_pid_control(ego, pid_lon_ego, pid_lat_ego, speed_ego, target_wp)

                        # 🚀 【新增功能】实时画出Ego当前的预瞄点与牵引线 (绿色)
                        RTB.draw_lookahead_point(world, ego.get_location(), target_wp, color=carla.Color(0, 255, 0), life_time=dt*2)

            # ---------------- 硬件时钟补齐 (强制 1X 真实时间流逝) ----------------
            compute_time = time.time() - start_time
            if compute_time < dt:
                time.sleep(dt - compute_time)

    except KeyboardInterrupt:
        print("\n[场景中断] 用户手动中断了仿真。")
    finally:
        # 恢复异步模式并一键清理场景实体
        RTB.disable_synchronous_mode(world)
        RTB.cleanup_actors(client, actor_list)
        print("[场景结束] 资源已安全回收。")


if __name__ == '__main__':
    main()
