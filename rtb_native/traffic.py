"""One attempt-owned TM port for authored vehicle autopilot calls."""
import ast


def redirect_autopilot(node, port_function):
    """Route autopilot through attempt-owned lazy TM, preserving enabled."""
    if isinstance(node.func, ast.Attribute) and node.func.attr == 'set_autopilot':
        enabled = node.args[0] if node.args else next(
            (keyword.value for keyword in node.keywords if keyword.arg == 'enabled'), ast.Constant(True))
        # Do not invoke CARLA at all for a fresh actor's redundant False call:
        # even disabling autopilot otherwise creates a native TM server.
        actor = node.func.value
        node.func = ast.Name(port_function.replace('_tm_port','_set_autopilot'), ast.Load())
        node.args = [actor, enabled]
        node.keywords = []
    return node


class AttemptTraffic:
    """Create TM only when actual autopilot/configuration requires it."""
    def __init__(self,client,world,port):
        self.client,self.world,self.port=client,world,int(port)
        self.manager=None

    def get(self):
        if self.manager is None:
            # CARLA's native InMemoryMap assumes at least one Driving waypoint.
            # Bidirectional-only maps would otherwise crash the Python process.
            if not self.world.get_map().generate_waypoints(2.):
                raise RuntimeError('Traffic Manager cannot initialize this map: no Driving waypoints; '
                                   'manual scripted background remains supported')
            self.manager=self.client.get_trafficmanager(self.port)
            self.manager.set_synchronous_mode(True)
        return self.manager

    def set_autopilot(self,actor,enabled=True):
        if enabled:self.get()
        # Freshly spawned owned actors have autopilot disabled already. Calling
        # CARLA set_autopilot(False) would itself create a useless native TM.
        if self.manager is not None:
            return actor.set_autopilot(enabled,self.port)

    def close(self):
        if self.manager is not None:
            self.manager.shut_down()
            self.manager=None
