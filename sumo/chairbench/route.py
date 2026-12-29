"""route: the way to a destination, behind an interface. The product's planner will take the place of ByZones; the bench asks it for
nothing but the zones to pass, in order. The chair drives itself only between roads, so what it is given is a list of legs."""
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


def legs(net, way):
    """WAY as [(who, [zone, ...])]: `chair` for each part the chair drives itself, `person` for each road between them. The chair stops at the
    end of its leg; a person takes it over the road and starts it again."""
    out = []
    for z in way:
        who = "person" if z in net.crossings else "chair"
        if out and out[-1][0] == who:
            out[-1][1].append(z)
        else:
            out.append((who, [z]))
    return out
