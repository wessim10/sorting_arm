# Decisions of the task manager, kept free of ROS so they can be unit tested.
# Frame 'world' is the arm base frame, with the table top at z = 0.
import math

from arm_task_manager.pick_targets import in_reach

# Gazebo ball models with their color and start position (worlds/sorting_world.sdf).
# Vision gives only a color and a position; the attach joint needs the model name.
BALLS = {
    'ball_red_1': ('red', 0.30, 0.12),
    'ball_red_2': ('red', 0.30, -0.04),
    'ball_green_1': ('green', 0.36, 0.04),
    'ball_green_2': ('green', 0.37, -0.10),
}
# Box centers per color, and half of the outer box size.
BOXES = {'red': (-0.12, -0.30), 'green': (0.12, -0.30)}
BOX_HALF_SIZE = 0.10
# A detection farther than this from a ball's start position is not that ball.
MAX_MATCH_DISTANCE = 0.08
# Drop points inside a box, used in turn, so balls do not land on each other.
DROP_OFFSETS = [(-0.04, 0.0), (0.04, 0.0), (0.0, 0.04), (0.0, -0.04)]


def in_a_box(x, y):
    return any(abs(x - bx) <= BOX_HALF_SIZE and abs(y - by) <= BOX_HALF_SIZE
               for bx, by in BOXES.values())


def match_ball(color, x, y, candidates):
    # Name of the ball of this color nearest to (x, y), or None.
    best, best_distance = None, MAX_MATCH_DISTANCE
    for name in sorted(candidates):
        ball_color, bx, by = BALLS[name]
        distance = math.hypot(x - bx, y - by)
        if ball_color == color and distance <= best_distance:
            best, best_distance = name, distance
    return best


def plan_targets(detections, candidates):
    # Turn detections [(color, x, y)] into pick targets [(name, color, x, y)],
    # nearest to the arm first. Detections in a box, out of reach or not matching
    # a candidate ball are dropped, and each ball is used at most once.
    targets, used = [], set()
    for color, x, y in sorted(detections, key=lambda d: (math.hypot(d[1], d[2]), d)):
        if in_a_box(x, y) or not in_reach(x, y):
            continue
        name = match_ball(color, x, y, set(candidates) - used)
        if name is not None:
            used.add(name)
            targets.append((name, color, x, y))
    return targets


def drop_point(color, placed_count):
    bx, by = BOXES[color]
    dx, dy = DROP_OFFSETS[placed_count % len(DROP_OFFSETS)]
    return (bx + dx, by + dy)



def parse_positions(text):
    # 'ball_red_1:0.30:0.12,ball_red_2:...' -> {'ball_red_1': (0.30, 0.12), ...}
    # An empty text gives an empty dict (normal run, balls at their usual spots).
    positions = {}
    for item in filter(None, text.split(',')):
        name, x, y = item.split(':')
        if name not in BALLS:
            raise ValueError(f'unknown ball {name!r} in ball_positions')
        positions[name] = (float(x), float(y))
    return positions


def set_start_positions(positions):
    # Test runs place the balls at random spots. Store where each ball now starts,
    # so match_ball can still tell which detection is which ball.
    for name, (x, y) in positions.items():
        BALLS[name] = (BALLS[name][0], x, y)