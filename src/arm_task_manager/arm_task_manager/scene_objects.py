# Static collision objects for the MoveIt planning scene.
# Frame 'world' is the arm base frame (table top at z = 0). The layout matches
# arm_gazebo/worlds/sorting_world.sdf, where the table top is at z = 0.40.
# Each entry: name, box size (x, y, z) in m, box center (x, y, z) in m.

FRAME_ID = 'world'

# The table top is kept 5 mm below the arm base, so MoveIt does not report the
# base resting on the table as a collision.
TABLE_GAP = 0.005

SCENE_OBJECTS = [
    ('table', (1.2, 0.9, 0.04), (0.0, 0.0, -0.02 - TABLE_GAP)),
    ('red_box', (0.20, 0.20, 0.08), (-0.12, -0.30, 0.04)),
    ('green_box', (0.20, 0.20, 0.08), (0.12, -0.30, 0.04)),
    ('camera', (0.06, 0.06, 0.04), (0.10, -0.12, 0.90)),
]
