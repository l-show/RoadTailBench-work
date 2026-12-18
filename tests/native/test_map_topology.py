"""Recovery must use declared lane geometry and respect directed traversal."""
from types import SimpleNamespace as S

from rtb_native.map_topology import CompleteTopologyMap

XML = '''<OpenDRIVE><road id="0" length="10"><lanes><laneSection s="0">
<left><lane id="1" type="driving"/></left>
<right><lane id="-1" type="driving"/><lane id="-2" type="sidewalk"/></right>
</laneSection></lanes></road></OpenDRIVE>'''


def test_missing_lane_recovery_preserves_existing_and_never_adds_sidewalk():
    def wp(lane, s):
        return S(road_id=0, section_id=0, lane_id=lane, s=s,
                 next=lambda distance: [wp(lane, s + distance * (-1 if lane > 0 else 1))])
    existing = (wp(1, 9.999), wp(1, .001))
    world_map = S(get_topology=lambda: [existing], to_opendrive=lambda: XML,
                  get_waypoint_xodr=lambda road, lane, s: wp(lane, s))
    view = CompleteTopologyMap(world_map)
    assert view.topology[0] is existing
    assert view.added == [dict(road_id=0, section_id=0, lane_id=-1, lane_type='driving')]
    assert view.topology[1][0].s < view.topology[1][1].s


def test_missing_lane_with_broken_directed_traversal_is_not_connected():
    def wp(road, lane, s):
        return S(road_id=road, section_id=0, lane_id=lane, s=s, next=lambda distance: [])
    world_map = S(get_topology=lambda: [], to_opendrive=lambda: XML,
                  get_waypoint_xodr=wp)
    assert CompleteTopologyMap(world_map).get_topology() == []
