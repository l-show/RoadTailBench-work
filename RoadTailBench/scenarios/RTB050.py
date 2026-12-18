import sys
import carla
import time

# 1. 动态引入标准化函数库路径
LIBRARY_PATH = r"G:\RoadTailCode\标准化函数库"
if LIBRARY_PATH not in sys.path:
    sys.path.append(LIBRARY_PATH)

# 全局导入标准化函数库
import RoadTailBenchInitV9 as RTB

# ==========================================
# 轨迹数据硬编码区域
# 数据列格式: Location_x    Location_y    Rotation_yaw
# ==========================================
TRAJ_STR_TRUCK = """
-44.48	-8.719	72.22
-44.48	-8.719	72.22
-44.48	-8.719	72.22
-44.48	-8.719	72.22
-44.48	-8.719	72.22
-44.459	-8.655	72.08
-44.299	-8.176	70.68
-44.12	-7.695	68.72
-43.939	-7.232	68.65
-43.752	-6.753	68.65
-43.565	-6.293	67.39
-43.368	-5.819	67.39
-43.174	-5.352	67.39
-42.98	-4.886	67.39
-42.771	-4.425	65.29
-42.556	-3.958	65.29
-42.143	-3.061	65.29
-41.595	-1.922	62.77
-41.007	-0.779	62.77
-40.419	0.363	62.77
-39.835	1.485	62.211
-39.222	2.615	61.371
-38.626	3.708	61.371
-38.029	4.8	61.371
-37.413	5.929	61.371
-36.817	7.021	61.371
-36.201	8.15	61.371
-35.595	9.261	61.371
-34.978	10.39	61.371
-34.362	11.518	61.371
-33.756	12.629	61.371
-33.125	13.75	59.13
-32.482	14.819	58.99
-31.816	15.923	58.71
-31.146	17.025	58.71
-30.485	18.109	58.5
-29.806	19.206	58.22
-29.124	20.303	58.08
-28.463	21.363	58.08
-27.78	22.459	58.08
-27.12	23.52	58.08
-26.429	24.611	56.959
-25.722	25.69	56.749
-25.014	26.744	55.839
-24.284	27.808	54.649
-23.558	28.824	54.439
-22.807	29.873	54.229
-22.067	30.878	52.969
-21.309	31.87	52.549
-20.531	32.879	51.569
-19.74	33.844	49.96
-18.923	34.816	49.96
-18.107	35.788	49.96
-17.272	36.776	48.35
-16.443	37.708	48.35
-15.614	38.64	48.35
-14.771	39.587	48.35
-13.942	40.519	48.35
-13.085	41.481	47.65
-12.236	42.395	47.02
-11.351	43.331	46.53
-10.476	44.248	45.83
-9.589	45.154	45.34
-8.69	46.049	44.43
-7.795	46.917	43.66
-6.845	47.786	41.701
-5.902	48.602	39.461
-4.906	49.35	35.471
-3.837	50.071	32.741
-2.769	50.753	31.902
-1.652	51.391	26.792
-0.496	51.957	26.022
0.666	52.51	24.132
1.839	52.986	21.121
3.041	53.45	21.121
4.228	53.888	18.531
5.469	54.231	12.303
6.733	54.486	11.323
8.981	54.904	7.824
11.54	55.207	4.604
14.03	55.334	1.524
16.522	55.285	-3.375
19.088	55.044	-6.805
21.596	54.672	-8.905
24.096	54.242	-10.447
26.584	53.747	-11.567
29.026	53.239	-12.197
31.545	52.688	-12.478
34.049	52.076	-15.138
36.418	51.298	-20.738
38.774	50.359	-23.747
41.081	49.207	-29.275
43.212	47.852	-34.18
45.322	46.367	-37.243
47.322	44.738	-40.931
49.197	43.026	-44.303
50.999	41.18	-46.062
52.708	39.303	-49.269
54.392	37.347	-49.269
56.076	35.391	-49.269
57.79	33.461	-47.062
59.516	31.597	-48.5
61.216	29.653	-48.91
62.913	27.707	-48.91
64.583	25.792	-48.91
66.281	23.845	-48.633
68.01	21.988	-45.621
69.817	20.149	-45.483
71.631	18.319	-44.457
73.561	16.618	-39.962
75.278	15.179	-39.962
75.278	15.179	-39.962
75.278	15.179	-39.962
75.278	15.179	-39.962
75.278	15.179	-39.962

"""

TRAJ_STR_EGO = """
95.372	-4.163	156.772
94.194	-3.655	156.656
93.047	-3.16	156.656
91.895	-2.578	151.505
90.764	-1.954	151.091
88.959	-0.957	151.091
86.839	0.441	145.215
84.789	1.871	144.98
82.674	3.353	144.98
80.559	4.835	144.98
78.478	6.293	144.98
76.462	7.77	141.603
74.493	9.441	138.52
72.622	11.159	135.642
70.821	13.002	133.081
69.103	14.86	132.845
67.344	16.729	133.313
65.612	18.566	133.313
63.85	20.441	133.077
62.103	22.33	131.898
60.429	24.23	131.308
58.74	26.177	130.284
57.072	28.145	130.284
55.431	30.081	130.284
53.912	31.874	130.284
53.454	32.414	130.284
53.126	32.801	130.284
52.397	33.661	130.284
51.563	34.645	130.284
50.742	35.613	130.284
49.935	36.566	130.284
49.101	37.549	130.284
48.574	38.171	130.284
48.241	38.555	132.208
47.892	38.934	133.152
47.534	39.305	134.414
47.171	39.671	135.122
47.064	39.777	135.122
47.064	39.777	135.122
47.064	39.777	135.122
47.064	39.777	135.122
47.064	39.777	135.122
47.064	39.777	135.122
47.035	39.806	135.122
46.668	40.17	135.241
46.304	40.525	136.658
45.924	40.874	137.839
45.216	41.514	137.839
44.263	42.321	141.867
43.248	43.083	143.875
42.194	43.828	145.615
41.126	44.515	149.731
39.777	45.298	149.85
37.531	46.567	151.461
35.226	47.614	157.351
32.824	48.539	161.995
30.409	49.165	167.758
27.968	49.692	168.116
25.524	50.205	168.474
23.055	50.572	173.113
20.492	50.867	174.617
18.005	51.067	176.341
15.429	51.16	178.65
12.852	51.183	-179.026
10.364	51.027	-173.491
7.819	50.632	-169.903
5.378	50.125	-166.394
2.953	49.388	-159.443
0.602	48.34	-151.613
-1.585	46.992	-146.56
-3.666	45.557	-142.872
-5.566	43.946	-135.866
-7.292	42.034	-128.537
-8.897	40.014	-128.799
-10.507	38.055	-129.634
-12.151	36.07	-129.634
-13.795	34.085	-129.634
-15.412	32.133	-129.634
-17.031	30.18	-129.525
-18.617	28.198	-128.427
-20.21	26.167	-127.206
-21.735	24.135	-126.229
-23.177	22.043	-123.875
-24.601	19.889	-122.654
-25.984	17.71	-121.894
-27.329	15.509	-120.795
-28.604	13.316	-119.697
-29.872	11.073	-119.33
-31.082	8.847	-117.742
-32.237	6.64	-117.114
-33.337	4.4	-115.898
-34.507	2.099	-117.699
-35.733	-0.173	-118.676
-37.611	-3.607	-118.676
-40.429	-8.759	-118.676
-43.526	-14.422	-118.676
-46.524	-19.902	-118.676
-49.441	-25.236	-118.676
-51.27	-28.579	-118.676
-52.468	-30.772	-118.676
-52.588	-30.991	-118.676
-52.588	-30.991	-118.676
-52.588	-30.991	-118.676
-52.588	-30.991	-118.676
-52.588	-30.991	-118.676
-52.588	-30.991	-118.676
-52.588	-30.991	-118.676
-52.588	-30.991	-118.676
-52.588	-30.991	-118.676
-52.588	-30.991	-118.676
"""

TRAJ_STR_CAR3 = """
-53.085 -24.964 72.812
-53.085 -24.964 72.812
-53.085 -24.964 72.812
-53.085 -24.964 72.812
-53.085 -24.964 72.812
-53.019 -24.751 72.672
-52.857 -24.275 69.592
-52.681 -23.803 69.452
-52.193 -22.503 69.452
-50.368 -17.847 65.253
-48.111 -13.41 59.935
-45.051 -9.278 50.628
-41.892 -5.428 50.628
-38.64 -1.44 52.588
-35.895 2.818 59.794
-33.3 7.274 59.794
-30.707 11.73 59.794
-28.128 16.099 58.604
-25.264 20.386 53.705
-22.207 24.548 53.705
-19.132 28.696 53.145
-16.011 32.7 49.157
-12.674 36.412 47.616
-9.124 40.152 46.217
-5.484 43.801 42.787
-1.641 46.979 37.818
2.385 49.922 33.759
6.751 52.317 23.891
11.668 53.809 10.036
16.637 54.18 0.378
21.702 53.988 -7.32
25.598 53.488 -7.32
28.062 52.904 -15.299
30.469 52.249 -15.159
32.961 51.574 -15.16
35.38 50.918 -15.16
37.829 50.241 -17.19
40.18 49.282 -25.308
42.45 48.144 -28.316
44.669 46.828 -32.796
46.752 45.309 -40.004
48.663 43.641 -43.433
50.445 41.893 -44.833
52.247 40.051 -46.793
53.968 38.194 -47.212
55.688 36.335 -47.212
57.328 34.462 -50.011
58.973 32.482 -50.291
60.988 30.055 -50.291
63.375 27.181 -50.291
65.845 24.214 -49.872
68.332 21.329 -49.032
70.939 18.464 -44.832
73.642 15.866 -42.802
76.521 13.276 -41.823
79.329 10.795 -40.213
82.399 8.443 -36.153
85.521 6.162 -36.153
88.667 4.024 -31.535
91.911 2.151 -28.526
95.241 0.441 -24.815
98.714 -0.946 -19.426
102.408 -2.08 -12.778
106.165 -2.661 -5.221
109.97 -2.709 2.549
113.76 -2.343 8.008
117.559 -1.601 13.328
121.169 -0.604 17.669
124.724 0.746 24.106
128.155 2.38 26.205
131.559 4.07 26.485
135.026 5.782 25.784
138.419 7.366 24.664
142.202 9.104 24.664
147.913 11.726 24.664
153.776 14.418 24.664
159.631 17.122 25.084
165.456 19.889 26.063
171.143 22.704 26.343
176.737 25.473 26.343
178.3 26.247 26.343
178.3 26.247 26.343
178.3 26.247 26.343
178.3 26.247 26.343
178.3 26.247 26.343
178.3 26.247 26.343
"""




# === RoadTailBench Opt: ego endpoint cleanup guard ===
_RTB_OPT_EGO_GOAL_XY = (-52.468, -30.772)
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

        # ==========================================
        # 1. 环境初始化：帧率同步与天气系统
        # ==========================================
        RTB.enable_synchronous_mode(world, dt=dt)

        # 严格按照截图参数硬编码配置天气环境
        weather = carla.WeatherParameters(
            cloudiness=5.0,
            precipitation=100.0,
            precipitation_deposits=100.0,  # Puddles
            wind_intensity=15.0,
            sun_azimuth_angle=39.0,
            sun_altitude_angle=90.0,
            fog_density=2.0,
            fog_distance=0.75,
            fog_falloff=0.1,
            wetness=60.0,
            scattering_intensity=0.0,  # Scatter
            mie_scattering_scale=0.03,
            rayleigh_scattering_scale=0.05,
            dust_storm=0.0
        )
        world.set_weather(weather)
        print("[场景配置] 天气系统已按照截图参数精确配置完成。")

        # ==========================================
        # 2. 轨迹数据清洗与平滑稠密化 (interval=0.5m)
        # ==========================================
        raw_truck = RTB.parse_string_trajectory(TRAJ_STR_TRUCK)
        raw_ego = RTB.parse_string_trajectory(TRAJ_STR_EGO)
        raw_car3 = RTB.parse_string_trajectory(TRAJ_STR_CAR3)

        traj_truck = RTB.interpolate_trajectory(raw_truck, interval=0.5)
        traj_ego = RTB.interpolate_trajectory(raw_ego, interval=0.5)
        traj_car3 = RTB.interpolate_trajectory(raw_car3, interval=0.5)

        # 绘制所有车辆的预设路径 (灰色展示)
        RTB.draw_preset_trajectory(world, traj_truck, color=carla.Color(150, 150, 150))
        RTB.draw_preset_trajectory(world, traj_ego, color=carla.Color(150, 150, 150))
        RTB.draw_preset_trajectory(world, traj_car3, color=carla.Color(150, 150, 150))

        # ==========================================
        # 3. 车辆实体安全生成
        # ==========================================
        # 车辆1: 消防卡车 (必须使用较大的 z_offset=1.5 防止卡地)
        truck = RTB.spawn_vehicle(world, 'vehicle.carlamotors.firetruck',
                                  x=raw_truck[0][0], y=raw_truck[0][1], yaw=raw_truck[0][2],
                                  role_name='npc_truck', z_offset=1.5)

        # 车辆2: EGO 小轿车
        ego = RTB.spawn_vehicle(world, 'vehicle.audi.tt',
                                x=raw_ego[0][0], y=raw_ego[0][1], yaw=raw_ego[0][2],
                                role_name='ego', z_offset=0.5)

        # 车辆3: NPC 小轿车
        car3 = RTB.spawn_vehicle(world, 'vehicle.chevrolet.impala',
                                 x=raw_car3[0][0], y=raw_car3[0][1], yaw=raw_car3[0][2],
                                 role_name='npc_car', z_offset=0.5)

        # 保护性存活判断并将成功生成的车加入销毁列表
        for v in [truck, ego, car3]:
            if v: actor_list.append(v)

        # ==========================================
        # 4. 车辆灯光管理器设置
        # ==========================================
        if ego:
            ego_lights = RTB.VehicleLightManager(ego)
            ego_lights.set_static_lights(low_beam=False, high_beam=True)  # EGO要求行车灯、远光灯

        if car3:
            car3_lights = RTB.VehicleLightManager(car3)
            car3_lights.set_static_lights(low_beam=True, high_beam=False)  # CAR3要求行车灯、近光灯

        # ==========================================
        # 5. PID 独立控制器挂载与状态机编排
        # ==========================================
        # 必须为每一辆车实例化独立的横纵向 PID 控制器！
        pid_lon_truck = RTB.PIDLongitudinalController(preset='truck', dt=dt)
        pid_lat_truck = RTB.PIDLateralController(preset='truck', dt=dt)

        pid_lon_ego = RTB.PIDLongitudinalController(preset='default_car', dt=dt)
        pid_lat_ego = RTB.PIDLateralController(preset='default_car', dt=dt)

        pid_lon_car3 = RTB.PIDLongitudinalController(preset='default_car', dt=dt)
        pid_lat_car3 = RTB.PIDLateralController(preset='default_car', dt=dt)

        # 剧本状态机编排：
        # Truck 和 Car3 保持恒定速度即可
        sm_truck = RTB.MultiStageBehaviorMachine(initial_speed=30.0)
        sm_car3 = RTB.MultiStageBehaviorMachine(initial_speed=70.0)

        # Ego 复杂剧本：初始60 -> x>50减速到20 -> 等待2秒 -> 恢复60
        sm_ego = RTB.MultiStageBehaviorMachine(initial_speed=60.0)
        sm_ego.add_stage(trigger_type='x_greater', trigger_val=50.0, target_speed=30.0, accel=30.0)  # 刹车减速阶段
        sm_ego.add_stage(trigger_type='time', trigger_val=2.0, target_speed=60.0, accel=15.0)  # 等待2s后提速阶段

        # ==========================================
        # 6. 预热与初始物理动量注入 (防起步打滑画龙)
        # ==========================================
        if truck: RTB.set_vehicle_initial_speed(truck, 30.0, raw_truck[0][2])
        if ego: RTB.set_vehicle_initial_speed(ego, 60.0, raw_ego[0][2])
        if car3: RTB.set_vehicle_initial_speed(car3, 70.0, raw_car3[0][2])

        # ==========================================
        # 7. 仿真主循环 (帧率同步与出界守护)
        # ==========================================
        sim_time = 0.0
        idx_truck, idx_ego, idx_car3 = 0, 0, 0  # 独立维护每辆车的循迹滑窗索引

        print("\n[开始仿真] 进入实时渲染主循环...")
        while True:
            # 记录本帧开始的时间，用于补齐时钟
            start_time = time.time()
            world.tick()
            if _rtb_opt_goal_guard(locals(), client, world):
                break
            sim_time += dt

            # --- 卡车控制逻辑 ---
            if truck and truck.is_alive:
                speed_truck = sm_truck.tick(truck.get_location(), sim_time, dt)
                wp_truck, idx_truck = RTB.get_target_waypoint(truck.get_location(), traj_truck, idx_truck, speed_truck)
                RTB.apply_pid_control(truck, pid_lon_truck, pid_lat_truck, speed_truck, wp_truck)
                RTB.check_vehicle_out_of_bounds(truck, carla_map, auto_destroy=True)

            # --- EGO 控制与预瞄可视化 ---
            if ego and ego.is_alive:
                # 状态机会自动判断 X=50 的条件并返回平滑加减速
                speed_ego = sm_ego.tick(ego.get_location(), sim_time, dt)
                wp_ego, idx_ego = RTB.get_target_waypoint(ego.get_location(), traj_ego, idx_ego, speed_ego)
                RTB.apply_pid_control(ego, pid_lon_ego, pid_lat_ego, speed_ego, wp_ego)

                # 画出动态预瞄点和牵引线 (绿色)
                RTB.draw_lookahead_point(world, ego.get_location(), wp_ego, color=carla.Color(0, 255, 0))

                # 出界自动触发 destroy
                RTB.check_vehicle_out_of_bounds(ego, carla_map, auto_destroy=True)

            # --- Car3 控制逻辑 ---
            if car3 and car3.is_alive:
                speed_car3 = sm_car3.tick(car3.get_location(), sim_time, dt)
                wp_car3, idx_car3 = RTB.get_target_waypoint(car3.get_location(), traj_car3, idx_car3, speed_car3)
                RTB.apply_pid_control(car3, pid_lon_car3, pid_lat_car3, speed_car3, wp_car3)
                RTB.check_vehicle_out_of_bounds(car3, carla_map, auto_destroy=True)

            # ---------------- 硬件时钟补齐 (强制 1X 真实时间流逝) ----------------
            compute_time = time.time() - start_time
            if compute_time < dt:
                time.sleep(dt - compute_time)

    except KeyboardInterrupt:
        print("\n[场景中断] 用户手动中断了仿真。")
    finally:
        # 恢复异步模式并一键安全清理场景实体，防止报错
        RTB.disable_synchronous_mode(world)
        RTB.cleanup_actors(client, actor_list)
        print("[场景结束] 资源已安全回收。")


if __name__ == '__main__':
    main()