# States and transitions of the task manager, free of ROS so they can be unit tested.
# Success path:
#   IDLE -> SCAN -> SELECT_BALL -> MOVE_ABOVE_BALL -> DESCEND -> GRASP -> LIFT
#   -> MOVE_TO_BOX -> RELEASE -> SCAN
# After a release the arm scans from above the box and goes straight to the next
# ball, without returning home. When no ball is seen away from home, it returns
# home and scans once more, so a ball hidden by the arm is not missed:
#   SELECT_BALL (no ball, not at home) -> RETURN_HOME -> SCAN -> SELECT_BALL -> DONE
# Any failure goes to ERROR_RECOVERY, which ends at home.

IDLE = 'IDLE'
SCAN = 'SCAN'
SELECT_BALL = 'SELECT_BALL'
MOVE_ABOVE_BALL = 'MOVE_ABOVE_BALL'
DESCEND = 'DESCEND'
GRASP = 'GRASP'
LIFT = 'LIFT'
MOVE_TO_BOX = 'MOVE_TO_BOX'
RELEASE = 'RELEASE'
RETURN_HOME = 'RETURN_HOME'
ERROR_RECOVERY = 'ERROR_RECOVERY'
DONE = 'DONE'
ABORTED = 'ABORTED'

FINAL_STATES = (DONE, ABORTED)

SUCCESS_NEXT = {
    IDLE: SCAN,
    SCAN: SELECT_BALL,
    MOVE_ABOVE_BALL: DESCEND,
    DESCEND: GRASP,
    GRASP: LIFT,
    LIFT: MOVE_TO_BOX,
    MOVE_TO_BOX: RELEASE,
    RELEASE: SCAN,
    RETURN_HOME: SCAN,
    ERROR_RECOVERY: SCAN,
}

# Watchdog: the longest time each state may take, in seconds (wall time).
TIMEOUTS = {
    IDLE: 90.0,
    SCAN: 20.0,
    SELECT_BALL: 1.0,
    MOVE_ABOVE_BALL: 60.0,
    DESCEND: 30.0,
    GRASP: 15.0,
    LIFT: 30.0,
    MOVE_TO_BOX: 60.0,
    RELEASE: 15.0,
    RETURN_HOME: 60.0,
    ERROR_RECOVERY: 120.0,
}

# States that hold the arm near a ball: a failure there needs a recovery.
# Failing to start (IDLE), to see (SCAN) or to recover stops the run.
STOP_ON_FAILURE = (IDLE, SCAN, ERROR_RECOVERY)


def next_state(state, ok, has_target=True, at_home=True):
    if state in FINAL_STATES:
        return state
    if state == SELECT_BALL:
        if has_target:
            return MOVE_ABOVE_BALL
        return DONE if at_home else RETURN_HOME
    if not ok:
        return ABORTED if state in STOP_ON_FAILURE else ERROR_RECOVERY
    return SUCCESS_NEXT[state]
