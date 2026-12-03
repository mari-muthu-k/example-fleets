"""Per-cart progress tracker and fleet deadlock detector. Pure module: no ROS imports.

A cart is stuck when its best progress toward its goal direction has not
improved by more than progress_epsilon for deadlock_timeout seconds of sim time.
Backing off or spinning in place never improves progress, so never resets the timer.
"""

QUEUE_DISTANCE = 3.0  # m from a corridor mouth that still counts as queued


class CartTracker:
    def __init__(self, deadlock_timeout=30.0, progress_epsilon=0.05):
        self.deadlock_timeout = deadlock_timeout
        self.progress_epsilon = progress_epsilon
        self.goal_direction = None
        self.best = None
        self.last_improved_t = None

    def update(self, sim_t, progress, goal_direction):
        """Feed one sample; returns True if the cart is now stuck."""
        if goal_direction not in (1, -1):
            raise ValueError("goal_direction must be +1 or -1")
        value = goal_direction * progress
        if goal_direction != self.goal_direction or self.best is None:
            self.goal_direction = goal_direction
            self.best = value
            self.last_improved_t = sim_t
        elif value > self.best + self.progress_epsilon:
            self.best = value
            self.last_improved_t = sim_t
        return self.is_stuck(sim_t)

    def is_stuck(self, sim_t):
        if self.last_improved_t is None:
            return False
        return sim_t - self.last_improved_t >= self.deadlock_timeout


class DeadlockDetector:
    """Tracks all carts. 'Involved carts' = stuck carts inside the corridor;
    stuck carts waiting within QUEUE_DISTANCE of a mouth are returned separately
    as `queued` (for logging only; they do not open a deadlock)."""

    def __init__(self, axis, deadlock_timeout=30.0, progress_epsilon=0.05):
        self.axis = axis
        self.deadlock_timeout = deadlock_timeout
        self.progress_epsilon = progress_epsilon
        self.trackers = {}
        self.pos = {}

    def update_cart(self, name, sim_t, x, y, goal_direction):
        """goal_direction: +1 east-bound, -1 west-bound, None if no active goal."""
        self.pos[name] = (x, y)
        if goal_direction is None:
            self.trackers.pop(name, None)
            return
        tr = self.trackers.get(name)
        if tr is None:
            tr = self.trackers[name] = CartTracker(self.deadlock_timeout,
                                                   self.progress_epsilon)
        tr.update(sim_t, self.axis.progress(x, y), goal_direction)

    def evaluate(self, sim_t):
        """Returns (deadlock_open, stuck_inside, any_stuck_inside, queued)."""
        stuck_inside, queued = [], []
        for name in sorted(self.trackers):
            if not self.trackers[name].is_stuck(sim_t):
                continue
            x, y = self.pos[name]
            if self.axis.inside_corridor(x, y):
                stuck_inside.append(name)
            elif self.axis.distance_to_mouth(x, y) <= QUEUE_DISTANCE:
                queued.append(name)
        return len(stuck_inside) >= 2, stuck_inside, bool(stuck_inside), queued
