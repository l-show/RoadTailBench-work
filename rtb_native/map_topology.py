"""Recover map-declared lanes omitted by CARLA's topology export.

No geometry, endpoint, lane direction or connection is invented here. This
view is used only if the unmodified CARLA planner cannot produce a route.
"""
import xml.etree.ElementTree as ET


class CompleteTopologyMap:
    def __init__(self, world_map):
        self.world_map = world_map
        self.topology = list(world_map.get_topology())
        self.added = []
        known = {(a.road_id, a.section_id, a.lane_id) for a, _ in self.topology}
        root = ET.fromstring(world_map.to_opendrive())
        for road in root.findall('road'):
            road_id, length = int(road.get('id')), float(road.get('length'))
            sections = road.findall('lanes/laneSection')
            for index, section in enumerate(sections):
                start = float(section.get('s'))
                end = float(sections[index + 1].get('s')) if index + 1 < len(sections) else length
                for lane in section.findall('left/lane') + section.findall('right/lane'):
                    lane_id = int(lane.get('id'))
                    key = road_id, index, lane_id
                    if key in known or lane.get('type') not in ('driving', 'bidirectional'):
                        continue
                    # Stay inside the section: CARLA's float rounding can put
                    # the exact terminal s beyond the road's valid interval.
                    margin = min(.001, (end - start) / 4.)
                    if margin <= 0:
                        continue
                    a = world_map.get_waypoint_xodr(road_id, lane_id, start + margin)
                    b = world_map.get_waypoint_xodr(road_id, lane_id, end - margin)
                    if a is None or b is None or a.section_id != index or b.section_id != index:
                        continue
                    if lane_id > 0:
                        a, b = b, a
                    # Check actual directed CARLA traversal, rather than
                    # connecting visually adjacent but unlinked road pieces.
                    cursor = a
                    visited = set()
                    while abs(cursor.s - b.s) > 1.:
                        marker = round(cursor.s, 4)
                        if marker in visited:
                            break
                        visited.add(marker)
                        candidates = [w for w in cursor.next(min(1., abs(cursor.s - b.s)))
                                      if (w.road_id, w.section_id, w.lane_id) == key]
                        if not candidates:
                            break
                        cursor = min(candidates, key=lambda w: abs(w.s - b.s))
                    else:
                        self.topology.append((a, b))
                        self.added.append(dict(road_id=road_id, section_id=index,
                                               lane_id=lane_id, lane_type=lane.get('type')))
                        known.add(key)

    def __getattr__(self, name):
        return getattr(self.world_map, name)

    def get_topology(self):
        return self.topology

    def get_waypoint(self, location, *args, **kwargs):
        # A bidirectional lane is a legal road lane, but CARLA's default
        # Driving filter excludes it. Preserve the original result whenever
        # it exists; never project to shoulders/sidewalks.
        waypoint = self.world_map.get_waypoint(location, *args, **kwargs)
        if waypoint is None and not args and not kwargs:
            import carla
            return self.world_map.get_waypoint(location, lane_type=carla.LaneType.Bidirectional)
        return waypoint
