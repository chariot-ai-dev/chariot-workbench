"""route: the way to a destination, behind an interface. The product's planner will take the place of ByZones; the bench asks it for
nothing but the zones to pass, in order. Inside a zone the chair's image finds its own way."""
from collections import deque


class NoWay(ValueError):
    pass


class ByZones:
    """The fewest zones, over the crossings the chair can pass. No lengths, no costs: enough for one drawn street."""

    def plan(self, net, start, goal):
        """START, GOAL: points (x, y) → [zone, ...]."""
        a, b = net.zone_at(*start), net.zone_at(*goal)
        if a is None or b is None:
            raise NoWay("%s is on no sidewalk or crossing" % (start if a is None else goal,))
        prev, q = {a: None}, deque([a])
        while q:
            z = q.popleft()
            if z == b:
                out = []
                while z is not None:
                    out.append(z)
                    z = prev[z]
                return out[::-1]
            for n in net.neighbours(z):
                if n not in prev:
                    prev[n] = z
                    q.append(n)
        raise NoWay("no way from %s to %s that the chair can pass" % (a, b))
