"""Synchronous simulator-side clearance filter, using shared body positions.

This is centralized coordination, not an extension of the robot's limited sensor.
Circumscribed discs cover square robots at every heading. Pair constraints bound
closing speed; a consistent tangential preference breaks head-on symmetry.
It is not a completeness/deadlock-free guarantee for arbitrary crowded maps.
"""
import math
import numpy as np


def coordinate(positions, preferred, radii, limits, mobile, boxes=(), horizon=0.6):
    p = np.asarray(positions, dtype=float)
    v = np.asarray(preferred, dtype=float).copy()
    mobile = np.asarray(mobile, dtype=bool)
    limits = np.asarray(limits, dtype=float)
    n_agents = len(p)
    constraints = []
    bias = np.zeros_like(v)
    for i in range(n_agents):
        for j in range(i + 1, n_agents):
            delta = p[i] - p[j]
            distance = float(np.linalg.norm(delta))
            clearance = radii[i] + radii[j] + 0.04
            if distance > clearance + horizon * (limits[i] + limits[j]):
                continue
            normal = delta / distance if distance > 1e-9 else np.array([1., 0.])
            # Never demand motion from a robot engaged in service or parked.
            # Existing overlaps get a bounded separating command when feasible.
            bound = min(0.3, (clearance - distance) / horizon)
            constraints.append((i, j, normal, bound))
            relative = v[i] - v[j]
            t = min(2., max(0., -float(delta @ relative) / (float(relative @ relative) + 1e-9)))
            if np.linalg.norm(delta + t * relative) < clearance + 0.25 and distance < 2.:
                tangent = np.array([-normal[1], normal[0]])
                strength = 0.65 * max(0., (2. - distance) / (2. - clearance))
                if mobile[i]:
                    bias[i] += strength * tangent
                if mobile[j]:
                    bias[j] -= strength * tangent
    v += bias
    # Static axis-aligned rectangles from the unchanged environment.
    for i in range(n_agents):
        if not mobile[i]:
            continue
        for x0, y0, x1, y1 in boxes:
            nearest = np.clip(p[i], (x0, y0), (x1, y1))
            delta = p[i] - nearest
            distance = float(np.linalg.norm(delta))
            if distance > radii[i] + 0.02 + horizon * limits[i]:
                continue
            if distance < 1e-9:
                depths = [p[i,0]-x0, x1-p[i,0], p[i,1]-y0, y1-p[i,1]]
                side = int(np.argmin(depths))
                normal = np.array([(-1.,0.), (1.,0.), (0.,-1.), (0.,1.)][side])
                distance = -depths[side]
            else:
                normal = delta / distance
            constraints.append((i, -1, normal, min(0.3, (radii[i]+0.02-distance)/horizon)))

    def clamp():
        v[~mobile] = 0.
        speed = np.linalg.norm(v, axis=1)
        v[:] *= np.minimum(1., limits / np.maximum(speed, 1e-12))[:, None]

    def residual():
        return max((b - float(normal @ (v[i] - (v[j] if j >= 0 else 0.)))
                    for i,j,normal,b in constraints), default=0.)

    clamp()
    for iteration in range(100):
        for i, j, normal, bound in constraints:
            weight = int(mobile[i]) + (int(mobile[j]) if j >= 0 else 0)
            if not weight:
                continue
            deficit = bound - float(normal @ (v[i] - (v[j] if j >= 0 else 0.)))
            if deficit > 0.:
                correction = normal * (deficit / weight)
                if mobile[i]:
                    v[i] += correction
                if j >= 0 and mobile[j]:
                    v[j] -= correction
        clamp()
        if residual() <= 1e-6:
            break
    error = residual()
    if error > 1e-4:
        # No certified feasible result: do not return a known unsafe candidate.
        # Existing overlaps cannot be repaired by this fallback; report them.
        v[:] = 0.
    return v.tolist(), {"residual": max(0., error), "fallback": error > 1e-4}


class TrafficCoordinator:
    def __init__(self):
        self.steps = 0
        self.fallback_steps = 0
        self.max_residual = 0.

    def apply(self, sim):
        from local_planners.rvo_planner import compute_V_des
        agents = sorted(sim.agents, key=lambda a: a.id)
        positions, preferred, radii, limits, mobile = [], [], [], [], []
        for a in agents:
            body = sim.b2_objects[a.id]
            positions.append(tuple(body.position))
            radii.append(a.shape.get_radius())
            limits.append(a.cruise_speed)
            moving = (a.destination_location is not None and
                      a.state.name not in ('LOADING', 'IDLE', 'HALT', 'PREQUEUE') and
                      a.position.distance(a.destination_location) >= 0.1)
            mobile.append(moving)
            preferred.append(compute_V_des(a, a.sequence_of_poses) if moving else [0., 0.])
        env = sim.environment
        objects = list(env.walls.values()) + list(env.obstacles.values()) + list(env.loading_ports.values()) + list(env.unloading_ports.values())
        boxes = [(o.location.x, o.location.y, o.location.x+o.dimension[0], o.location.y+o.dimension[1]) for o in objects]
        velocities, diagnostics = coordinate(positions, preferred, radii, limits, mobile, boxes)
        self.steps += 1
        self.fallback_steps += int(diagnostics['fallback'])
        self.max_residual = max(self.max_residual, diagnostics['residual'])
        for agent, velocity in zip(agents, velocities):
            agent.linear_velocity = velocity
