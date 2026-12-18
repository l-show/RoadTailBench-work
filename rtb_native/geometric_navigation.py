"""Direction/marking-independent navigation over live OpenDRIVE geometry.

This graph is shared by every model. Only driving/bidirectional surfaces are
sampled; original endpoints and authored expert trajectories are not changed.
"""
import math
import xml.etree.ElementTree as ET


def distance(a,b):
    return math.sqrt(sum((x-y)**2 for x,y in zip(a,b)))


def point(w):
    p=w.transform.location
    return (p.x,p.y,p.z)


class GeometryGraph:
    def __init__(self,world_map,hop=1.):
        import networkx as nx
        self.map=world_map
        self.graph=nx.Graph()
        self.nodes=[]
        self.lanes={}
        self.connectors=[]
        self.hop=hop
        for road in ET.fromstring(world_map.to_opendrive()).findall('road'):
            rid=int(road.get('id'));length=float(road.get('length'))
            sections=road.findall('lanes/laneSection')
            for section_id,section in enumerate(sections):
                start=float(section.get('s'))
                end=float(sections[section_id+1].get('s')) if section_id+1<len(sections) else length
                margin=min(.001,(end-start)/4)
                if margin<=0:continue
                for lane in section.findall('left/lane')+section.findall('right/lane'):
                    if lane.get('type') not in ('driving','bidirectional'):continue
                    lid=int(lane.get('id'));indices=[]
                    count=max(1,math.ceil((end-start)/hop))
                    for i in range(count+1):
                        s=start+margin+(end-start-2*margin)*i/count
                        wp=world_map.get_waypoint_xodr(rid,lid,s)
                        if wp is None or wp.section_id!=section_id:continue
                        n=len(self.nodes);self.nodes.append(wp);indices.append(n)
                        self.graph.add_node(n)
                        if len(indices)>1:self.edge(indices[-2],n,'lane')
                    if indices:self.lanes[(rid,section_id,lid)]=indices
        # Spatial lookup avoids a quadratic comparison on large maps.
        self.cells={}
        for i,w in enumerate(self.nodes):
            x,y,z=point(w);self.cells.setdefault((math.floor(x/12),math.floor(y/12)),[]).append(i)
        # Cross-lane movement ignores direction and road markings, while
        # retaining road/section identity and elevation (no bridge shortcuts).
        for i,a in enumerate(self.nodes):
            pa=point(a)
            for j in self.nearby(pa,12):
                if j<=i:continue
                b=self.nodes[j]
                if (a.road_id,a.section_id)!=(b.road_id,b.section_id) or a.lane_id==b.lane_id:continue
                if abs(a.s-b.s)>hop*.55 or abs(pa[2]-point(b)[2])>1.5:continue
                # Lane numbering can omit inner lanes entirely. Opposite
                # carriageways on the same road must still support borrowing.
                if distance(pa,point(b))<=12.:
                    self.edge(i,j,'lateral')
        # Explicit next()/previous() links, in both directions. Lane ends also
        # captures links which CARLA omits from get_topology().
        for indices in self.lanes.values():
            for i in (indices[0],indices[-1]):
                a=self.nodes[i]
                for b in a.next(hop*1.5)+a.previous(hop*1.5):
                    key=(b.road_id,b.section_id,b.lane_id)
                    if key not in self.lanes:continue
                    j=min(self.lanes[key],key=lambda n:abs(self.nodes[n].s-b.s))
                    self.edge(i,j,'declared_link')

    def nearby(self,p,radius):
        x,y,_=p
        for cx in range(math.floor((x-radius)/12),math.floor((x+radius)/12)+1):
            for cy in range(math.floor((y-radius)/12),math.floor((y+radius)/12)+1):
                yield from self.cells.get((cx,cy),())

    def edge(self,i,j,kind):
        length=distance(point(self.nodes[i]),point(self.nodes[j]))
        # Prefer longitudinal travel; lateral moves remain available everywhere.
        cost=length*(2 if kind=='lateral' else 1)
        self.graph.add_edge(i,j,weight=max(cost,.001),kind=kind)

    def nearest(self,location):
        p=(location.x,location.y,location.z)
        return min(range(len(self.nodes)),key=lambda i:distance(p,point(self.nodes[i])))

    def route(self,endpoints):
        import networkx as nx
        import carla
        from rtb_native.navigation import NavigationCommand as Command
        route=[]
        for start,end in zip(endpoints,endpoints[1:]):
            a,b=self.nearest(start),self.nearest(end)
            path=nx.shortest_path(self.graph,a,b,weight='weight')
            positions=[point(self.nodes[i]) for i in path]
            # Resample cross-lane edges to a model-independent
            # metre-scale route; yaw follows actual traversal, including reverse.
            dense=[]
            for p,q in zip(positions,positions[1:]):
                n=max(1,math.ceil(distance(p,q)/self.hop))
                dense.extend([tuple(x+(y-x)*k/n for x,y in zip(p,q)) for k in range(n)])
            dense.append(positions[-1])
            for k,p in enumerate(dense):
                q=dense[min(k+1,len(dense)-1)] if k+1<len(dense) else dense[max(0,k-1)]
                dx,dy=(q[0]-p[0],q[1]-p[1]) if k+1<len(dense) else (p[0]-q[0],p[1]-q[1])
                yaw=math.degrees(math.atan2(dy,dx))
                route.append((carla.Transform(carla.Location(x=p[0],y=p[1],z=p[2]),carla.Rotation(yaw=yaw)),Command.LANEFOLLOW))
        return route
