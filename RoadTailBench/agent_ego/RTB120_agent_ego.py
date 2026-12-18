import sys
import carla
import time
import math

# 1. 动态引入标准化函数库路径
LIBRARY_PATH = r"G:\RoadTailCode\标准化函数库"
if LIBRARY_PATH not in sys.path:
    sys.path.append(LIBRARY_PATH)

# 全局导入标准化函数库
import RoadTailBenchInitV9 as RTB

# ==========================================
# 轨迹数据硬编码区 (已去除表头，纯数值以适配解析器)
# ==========================================
RAW_TRAJ_TRUCK = """
-177.839	183.797	-91.181
-177.975	178.64	-91.601
-177.946	175.816	-88.731
-177.678	167.683	-86.222
-176.912	157.562	-83.766
-175.534	147.499	-81.68
-173.915	137.478	-79.559
-171.913	127.529	-77.765
-169.502	117.67	-73.733
-166.658	107.923	-73.663
-163.5	98.274	-70.028
-159.744	88.839	-67.123
-155.805	79.653	-66.265
-151.541	70.435	-63.385
-146.9	61.4	-62.463
-142.102	52.447	-61.601
-137.38	43.642	-62.38
-133.362	34.324	-70.466
-130.172	24.682	-71.627
-126.279	15.495	-61.191
-121.094	6.765	-56.81
-115.42	-1.658	-55.878
-109.637	-10.013	-55.017
-103.979	-18.442	-58.406
-98.816	-26.991	-59.984
-93.774	-35.813	-60.694
-88.779	-44.649	-60.344
-83.692	-53.436	-58.454
-78.202	-61.986	-57.017
-72.553	-70.43	-55.801
-66.605	-78.871	-53.662
-60.344	-86.867	-49.78
-53.714	-94.553	-48.789
-46.929	-102.096	-46.263
-39.816	-109.335	-45.4
-32.68	-116.548	-45.121
-25.486	-123.716	-44.771
-18.156	-130.748	-41.924
-10.406	-137.577	-40.426
-2.318	-144.011	-37.37
5.844	-150.062	-36.169
14.106	-155.958	-34.688
22.553	-161.573	-33.081
30.959	-166.952	-32.17
39.565	-172.337	-32.028
48.349	-177.752	-31.039
57.161	-182.802	-28.121
66.153	-187.53	-27.697
75.148	-192.252	-27.697
78.834	-194.187	-27.697
"""

RAW_TRAJ_AUDI = """
-38.146	-117.375	134.281
-43.185	-111.834	131.056
-49.953	-104.044	131.416
-56.861	-96.598	132.854
-63.657	-89.058	130.929
-69.917	-81.275	128.015
-75.786	-72.992	123.979
-81.555	-64.433	123.979
-87.098	-55.925	120.923
-92.147	-47.314	119.999
-97.213	-38.521	119.929
-102.344	-29.574	119.073
-107.779	-21.045	131.049
-113.465	-12.722	117.458
-118.476	-3.693	119.62
-123.844	4.927	122.051
-128.815	13.793	118.322
-133.611	22.756	118.112
-135.575	26.431	118.112
-140.394	35.375	118.747
-145.428	44.38	119.451
-150.385	53.237	118.599
-155.223	62.159	118.457
-159.778	71.227	115.869
-163.952	80.479	112.894
-167.734	89.903	110.979
-171.395	99.552	110.272
-174.494	109.052	107.356
-177.347	118.796	103.932
-179.737	128.666	103.152
-181.674	138.631	97.592
-182.923	148.71	97.017
-184.153	158.791	96.52
-185.083	168.902	93.513
-184.942	179.038	82.866
-182.886	188.97	74.613
-180.974	199.095	83.876
-179.921	209.199	84.057
-178.705	219.282	81.545
-176.858	229.262	77.758
-174.516	239.138	76.168
-171.775	248.908	72.018
-168.439	258.494	70.182
-164.905	268.009	67.874
-160.894	277.341	65.088
-156.581	286.546	64.876
-151.944	295.584	59.04
-146.479	304.142	56.535
-140.967	312.468	56.395
-135.239	321.048	55.967
-129.41	329.355	53.676
-124.962	335.376	53.464
"""

RAW_TRAJ_EGO = """
-174.57	179.195	-85.309
-174.43	177.288	-85.871
-174.071	172.229	-86.514
-173.79	167.166	-86.868
-173.401	162.106	-85.009
-172.952	156.965	-85.009
-172.51	151.907	-85.009
-172.009	146.856	-82.393
-171.301	141.83	-81.333
-170.361	136.759	-77.588
-169.282	131.882	-77.518
-168.159	126.931	-77.095
-166.987	121.99	-76.102
-165.726	117.07	-75.252
-164.412	112.164	-74.614
-163.018	107.28	-73.054
-161.412	102.374	-70.56
-159.649	97.61	-69.006
-157.778	92.887	-67.59
-155.754	88.226	-65.672
-153.599	83.627	-64.329
-151.429	79.133	-63.469
-149.162	74.593	-63.469
-146.891	70.057	-63.399
-144.62	65.522	-63.399
-142.323	60.978	-62.827
-141.145	58.683	-62.827
-140.879	58.165	-62.827
-139.086	53.434	-78.493
-138.261	48.424	-81.094
-137.148	43.478	-73.609
-135.747	38.597	-75.625
-134.551	33.749	-75.84
-132.935	28.939	-67.092
-130.78	24.342	-63.661
-130.522	23.819	-63.661
-129.93	22.625	-63.661
-127.653	18.085	-63.306
-125.334	13.568	-59.76
-122.51	9.354	-52.455
-119.391	5.455	-51.16
-116.191	1.482	-51.16
-112.984	-2.345	-48.22
-109.604	-6.128	-48.22
-106.288	-9.858	-49.296
-103.19	-13.872	-54.792
-100.316	-18.054	-57.38
-97.73	-22.422	-59.871
-95.175	-26.813	-59.731
-92.661	-31.13	-59.944
-90.108	-35.519	-59.731
-87.589	-39.835	-59.731
-85.029	-44.221	-59.661
-82.438	-48.588	-59.166
-79.835	-52.948	-59.166
-77.126	-57.242	-56.651
-74.377	-61.412	-56.581
-70.338	-67.526	-56.299
-65.812	-73.648	-52.509
-61.181	-79.537	-51.224
-56.339	-85.343	-49.441
-51.388	-91.128	-49.441
-46.517	-96.819	-49.441
-41.563	-102.6	-48.395
-36.328	-108.131	-46.013
-31.001	-113.572	-45.307
-25.611	-118.95	-44.245
-20.112	-124.215	-43.046
-14.438	-129.293	-40.26
-8.579	-134.165	-39.558
-2.705	-139.016	-39.416
3.185	-143.736	-37.999
9.229	-148.373	-37.149
15.258	-152.825	-35.073
21.593	-157.053	-32.289
28.095	-161.026	-30.939
34.628	-164.949	-31.009
"""


import os as _rtb_os

_RTB_READY_REPORTED = False

# RoadTailBench benchmark clock ownership ---------------------------------
# The parent evaluator is the only process allowed to advance CARLA.  Scene
# scripts keep their original NPC state machines, but their ``world.tick``
# calls become waits for the evaluator's fixed-rate tick.  They also must not
# restore asynchronous mode when they exit.
def _rtb_external_tick(world):
    global _RTB_READY_REPORTED
    if not _RTB_READY_REPORTED:
        ready_path = _rtb_os.environ.get("ROADTAILBENCH_SCENE_READY")
        if ready_path:
            try:
                with open(ready_path, "w", encoding="utf-8") as ready_file:
                    ready_file.write("ready\n")
            except OSError:
                pass
        _RTB_READY_REPORTED = True
    return world.wait_for_tick(seconds=60.0).frame


def _rtb_external_apply_settings(world, requested):
    current = world.get_settings()
    current.synchronous_mode = True
    if current.fixed_delta_seconds is None:
        current.fixed_delta_seconds = 0.05
    for name in ("substepping", "max_substeps", "max_substep_delta_time", "no_rendering_mode"):
        try:
            setattr(current, name, getattr(requested, name))
        except Exception:
            pass
    return world.apply_settings(current)


def _rtb_sim_time(world):
    return float(world.get_snapshot().timestamp.elapsed_seconds)


def _rtb_no_wall_sleep(_seconds):
    return None



def _rtb_agent_is_alive(actor):
    return bool(actor is not None and getattr(actor, "is_alive", False))


def _rtb_agent_find_ego(world, role_names=("ego", "hero"), type_id=None, start_xy=None, radius_m=12.0):
    try:
        actors = list(world.get_actors().filter("vehicle.*"))
    except Exception:
        return None
    for actor in actors:
        try:
            if actor.attributes.get("role_name", "") in role_names:
                return actor
        except Exception:
            pass
    candidates = actors
    if type_id:
        candidates = [actor for actor in candidates if getattr(actor, "type_id", "") == type_id]
    if start_xy and candidates:
        sx, sy = start_xy
        def dist(actor):
            loc = actor.get_location()
            return ((loc.x - sx) ** 2 + (loc.y - sy) ** 2) ** 0.5
        candidates = sorted(candidates, key=dist)
        try:
            if dist(candidates[0]) <= radius_m:
                return candidates[0]
        except Exception:
            return None
    return candidates[0] if len(candidates) == 1 else None

_RTB_AGENT_EGO_TYPE_ID = 'vehicle.chevrolet.impala'
_RTB_AGENT_EGO_START_XY = (-174.57, 179.195)

def main():
    actor_list = []
    client = carla.Client(_rtb_os.environ.get('ROADTAILBENCH_CARLA_HOST', 'localhost'), int(_rtb_os.environ.get('ROADTAILBENCH_CARLA_PORT', '2000')))
    client.set_timeout(10.0)

    try:
        world = client.get_world()
        carla_map = world.get_map()
        bp_lib = world.get_blueprint_library()
        dt = 0.05
        sim_time = 0.0

        # 1. 环境初始化：帧率同步与天气系统
        None  # evaluator owns the synchronous clock

        # 按照用户截图构建高度自定义天气环境 (极端风沙起雾环境)
        weather = carla.WeatherParameters(
            cloudiness=100.0,
            precipitation=0.0,
            precipitation_deposits=10.0,  # Puddles
            wind_intensity=100.0,
            sun_azimuth_angle=180.0,
            sun_altitude_angle=20.0,
            fog_density=60.0,
            fog_distance=0.0,
            fog_falloff=0.45,
            wetness=10.0,
            scattering_intensity=0.0,  # Scatter
            mie_scattering_scale=0.0,  # Mie
            rayleigh_scattering_scale=0.04,
            dust_storm=150.0  # Dust
        )
        world.set_weather(weather)
        print("[场景配置] 长尾极端天气系统已设置完毕。")

        # 2. 轨迹数据硬编码与清洗
        # 自动去重洗出干净锚点，距离阈值设为0.5m过滤原点重复抽搐点
        traj_truck = RTB.parse_string_trajectory(RAW_TRAJ_TRUCK, min_dist=0.5)
        traj_audi = RTB.parse_string_trajectory(RAW_TRAJ_AUDI, min_dist=0.5)
        traj_ego = RTB.parse_string_trajectory(RAW_TRAJ_EGO, min_dist=0.5)

        # =========================================================================
        # 3. 🚨 长尾特征注入：结冰低摩擦力区域 (根据 Carla 文档 Issue #1562 要求配置)
        # =========================================================================
        # 官方 blueprint 中 extent 单位要求是【厘米】。范围至少5米，因此填 500.0。
        # 我们的 PID 控制器使用的是底层物理指令 (throttle/steer)，因此摩擦力突降会导致真实的打滑与失控！
        friction_extent_cm = (800.0, 800.0, 200.0)
        friction_loc = carla.Location(x=-121.224, y=12.816, z=26.688)
        friction_trigger = RTB.spawn_friction_region(
            world, bp_lib,
            center_loc=friction_loc,
            friction=0.0,  # 0.0 表示极限冰面，毫无抓地力
            extent=friction_extent_cm
        )
        if friction_trigger:
            actor_list.append(friction_trigger)
            print("[场景配置] 🧊 成功生成 结冰极低摩擦力区域 (范围: 5米)。")

        # =========================================================================

        # 4. 车辆实体安全生成与物理突破限制
        # -- 车辆1：消防货车 --
        truck = RTB.spawn_vehicle(world, 'vehicle.carlamotors.firetruck',
                                  x=traj_truck[0][0], y=traj_truck[0][1], yaw=traj_truck[0][2],
                                  z_offset=1.5)  # 卡车底盘高，抬高防止爆胎卡地
        if truck:
            actor_list.append(truck)
            # 【核心突破】突破Carla物理限制，解决大型货车无法加速到70km/h的问题
            physics = truck.get_physics_control()
            physics.mass = 2500.0  # 骗过引擎，减低吨位
            physics.drag_coefficient = 0.1  # 消除风阻
            for gear in physics.forward_gears:
                gear.max_rpm = 7000.0  # 放宽转速红线
            truck.apply_physics_control(physics)
            RTB.set_vehicle_initial_speed(truck, 70.0, yaw_deg=traj_truck[0][2])

        # -- 车辆2：奥迪轿车 --
        audi = RTB.spawn_vehicle(world, 'vehicle.audi.tt',
                                 x=traj_audi[0][0], y=traj_audi[0][1], yaw=traj_audi[0][2],
                                 z_offset=0.5)
        if audi:
            actor_list.append(audi)
            RTB.set_vehicle_initial_speed(audi, 70.0, yaw_deg=traj_audi[0][2])
            # 开启灯光
            audi_lights = RTB.VehicleLightManager(audi)
            audi_lights.turn_on(carla.VehicleLightState.Position | carla.VehicleLightState.Fog)

        # -- 车辆3：EGO轿车 --
        ego = _rtb_agent_find_ego(world, type_id=_RTB_AGENT_EGO_TYPE_ID, start_xy=_RTB_AGENT_EGO_START_XY)  # scene-side ego spawn removed
        if ego:
            pass
            # 开启灯光

        # 5. PID控制器与目标点缓存挂载
        pid_lon_truck = RTB.PIDLongitudinalController(preset='truck')  # 使用卡车大扭矩PID
        pid_lat_truck = RTB.PIDLateralController(preset='truck')
        idx_truck = 0

        pid_lon_audi = RTB.PIDLongitudinalController(preset='default_car')
        pid_lat_audi = RTB.PIDLateralController(preset='default_car')
        idx_audi = 0

        idx_ego = 0

        # 6. 剧本状态机编排：控制EGO按要求变速
        # 从轨迹数据发现：车辆向东行驶，X坐标是从负向正递增 (-174 -> -141 -> 66)
        # 所以判定到达 "-141" 的条件应使用 x_greater
        # 阶段1：当驶过 x = -141 后，紧急减速到 20 km/h (减速力度设为25.0)
        # 阶段2：进入阶段1后，持续维持等待 10.0 秒，然后恢复到 60 km/h

        # 将视角绑定到 Ego 车后方以便观察
        spectator = world.get_spectator()

        # 7. 仿真主循环（帧率同步与环境清理守护）
        print("[场景执行] 仿真开始，世界循环已启动...")
        while True:
            # 记录本帧开始的时间，用于补齐时钟
            start_time = _rtb_sim_time(world)
            _rtb_external_tick(world)
            sim_time += dt

            # ---------------- 视角跟随 ----------------
            if ego and ego.is_alive:
                tf = ego.get_transform()
                spectator.set_transform(carla.Transform(
                    tf.location + carla.Location(z=3.0) - tf.get_forward_vector() * 6.0,
                    carla.Rotation(pitch=-15.0, yaw=tf.rotation.yaw)
                ))

            # =============== EGO 控制与剧本联动 ===============

            # =============== 消防货车 控制 ===============
            if truck and truck.is_alive:
                if RTB.check_vehicle_out_of_bounds(truck, carla_map, auto_destroy=True):
                    truck = None
                    continue

                target_wp_truck, idx_truck = RTB.get_target_waypoint(truck.get_location(), traj_truck, idx_truck, 70.0)
                if target_wp_truck:
                    RTB.apply_pid_control(truck, pid_lon_truck, pid_lat_truck, 70.0, target_wp_truck)

            # =============== 奥迪轿车 控制 ===============
            if audi and audi.is_alive:
                if RTB.check_vehicle_out_of_bounds(audi, carla_map, auto_destroy=True):
                    audi = None
                    continue

                target_wp_audi, idx_audi = RTB.get_target_waypoint(audi.get_location(), traj_audi, idx_audi, 70.0)
                if target_wp_audi:
                    RTB.apply_pid_control(audi, pid_lon_audi, pid_lat_audi, 70.0, target_wp_audi)
                audi_lights.auto_update_from_control()

            # ---------------- 硬件时钟补齐 (强制 1X 真实时间流逝) ----------------
            compute_time = _rtb_sim_time(world) - start_time
            if compute_time < dt:
                _rtb_no_wall_sleep(dt - compute_time)

    except KeyboardInterrupt:
        print("\n[场景中断] 用户手动中断了仿真。")
    finally:
        # 恢复异步模式并一键清理场景实体防残留
        None  # evaluator keeps synchronous mode
        _rtb_opt_cleanup_scene(locals(), client, world)
        print("[场景结束] 资源已安全回收。")

if __name__ == '__main__':
    main()
