"""Read-only startup motion/collision evidence, outside canonical scoring."""
import json
import math
import threading

from rtb_native.initialization import motion_sample


def actor_state(actor):
    transform, velocity = actor.get_transform(), actor.get_velocity()
    return dict(id=actor.id,type=actor.type_id,
        position=[transform.location.x,transform.location.y,transform.location.z],
        velocity=[velocity.x,velocity.y,velocity.z],yaw=transform.rotation.yaw)


class PreparationAudit:
    def __init__(self,out,world,ego,carla):
        self.out,self.world,self.ego=out,world,ego
        self.phase='preparation'
        self.samples=[]
        self.events=[]
        self.lock=threading.Lock()
        self.motion=(out/'preparation_motion.jsonl').open('x')
        self.collisions=(out/'startup_collision_events.jsonl').open('x')
        self.sensor=world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),
            carla.Transform(),attach_to=ego)
        self.sensor.listen(self.on_collision)

    def sample(self,snapshot,phase):
        row=motion_sample(self.ego,snapshot,phase)
        row['nearby_vehicles']=[]
        for actor in self.world.get_actors().filter('vehicle.*'):
            if actor.id==self.ego.id:continue
            state=actor_state(actor)
            if math.dist(state['position'],row['position'])<=120:
                row['nearby_vehicles'].append(state)
        self.samples.append(row)
        self.motion.write(json.dumps(row)+'\n');self.motion.flush()

    def on_collision(self,event):
        # Event frame is authoritative; actor states are callback-time evidence.
        try:
            ego,other=actor_state(self.ego),actor_state(event.other_actor)
            dx,dy=other['position'][0]-ego['position'][0],other['position'][1]-ego['position'][1]
            angle=math.radians(ego['yaw'])
            longitudinal=dx*math.cos(angle)+dy*math.sin(angle)
            lateral=-dx*math.sin(angle)+dy*math.cos(angle)
            row=dict(frame=int(event.frame),phase=self.phase,ego=ego,other=other,
                other_longitudinal_m=longitudinal,other_lateral_m=lateral,
                normal_impulse=[event.normal_impulse.x,event.normal_impulse.y,event.normal_impulse.z],
                interpretation='Relative geometry only; collision responsibility requires trajectory review')
        except Exception as exc:
            row=dict(frame=int(event.frame),phase=self.phase,evidence_error=str(exc))
        with self.lock:
            self.events.append(row)
            self.collisions.write(json.dumps(row)+'\n');self.collisions.flush()

    def close(self):
        self.sensor.stop()
        self.sensor.destroy()
        with self.lock:
            self.collisions.close()
        self.motion.close()
        rows=self.samples
        result=dict(observation_only=True,canonical_scoring_unchanged=True,
            sample_count=len(rows),collision_events=len(self.events),
            preparation_collision_events=sum(e['phase']!='evaluating' for e in self.events))
        if rows:
            origin=rows[0]
            result.update(start=origin,end=rows[-1],
                elapsed_sim_seconds=rows[-1]['simulation_time_s']-origin['simulation_time_s'],
                elapsed_frames=rows[-1]['frame']-origin['frame'],
                xy_path_distance_m=sum(math.hypot(b['position'][0]-a['position'][0],b['position'][1]-a['position'][1]) for a,b in zip(rows,rows[1:])),
                max_xy_displacement_m=max(math.hypot(r['position'][0]-origin['position'][0],r['position'][1]-origin['position'][1]) for r in rows))
        (self.out/'preparation_audit.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
