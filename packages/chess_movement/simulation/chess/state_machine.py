# ============================================================
# state_machine.py
# Purpose: State Machine for chess robot logic

import signal
import sys
import time
import chess
from chess_operations import ChessOrchestrator
from enum import Enum, auto


class RobotState(Enum):
    IDLE = auto()
    START_TURN = auto()
    HOME = auto()
    WAY_POINT = auto()
    MOVE_HAND_TO_TARGET = auto()
    GRASP = auto()
    LIFT = auto()
    RELEASE = auto()
    FINISH_TURN = auto()
    ERROR = auto()

# Max seconds allowed in each state before going to ERROR. None = no limit.
# logic here: tune these on the real robot
STATE_TIMEOUTS = {
    RobotState.IDLE: None,
    RobotState.START_TURN: 30.0,
    RobotState.HOME: 10.0,
    RobotState.WAY_POINT: 10.0,
    RobotState.MOVE_HAND_TO_TARGET: 10.0,
    RobotState.GRASP: 3.0,
    RobotState.LIFT: 5.0,
    RobotState.RELEASE: 3.0,
    RobotState.FINISH_TURN: 5.0,
    RobotState.ERROR: None,
}

MAX_MAGNET_ON_TIME = 20.0    # s, longest one pick->place should ever take
MAGNET_SETTLE_TIME = 0.2     # s, wait after switching magnet before moving
SAFE_LIFT_HEIGHT_MM = 40.0   # logic here: clear the tallest piece (king) + margin

class Robot:
    def __init__(self, chess=None):
        self.chess = chess

        self.robot_state = RobotState.IDLE
        self.state_entry_time = time.monotonic()
        self.loop_period = 0.02     # 20 ms tick

        self.plan = []              # remaining (action, square) steps this turn
        self.current_action = None
        self.current_arm_side = None
        self.holding_piece = False
        self.turn_finished = False
        self.first_turn = True

        self.magnet_is_on = False
        self.magnet_on_since = None
        self.magnet_switch_time = 0.0

        self.next_motion_id = 0
        self.active_motion_id = None

        self.error_reason = None

        self.current_move = None
        self.start_location = None
        self.end_location = None
        self.promotion_type = None

    def initialize_robot(self):
        # logic here (connect to ESP32/Teensy, init motors, camera)
        self.magnet_off()           # always start from a known magnet state
        self.enter_idle()

    # ------------------------------------------------------------------ #
    # Helpers: state bookkeeping
    # ------------------------------------------------------------------ #
    def set_state(self, new_state):
        self.robot_state = new_state
        self.state_entry_time = time.monotonic()

    def time_in_state(self):
        return time.monotonic() - self.state_entry_time

    def check_timeout(self):
        limit = STATE_TIMEOUTS.get(self.robot_state)
        return limit is not None and self.time_in_state() > limit

    def next_step(self):
        return self.plan[0] if self.plan else None

    # ------------------------------------------------------------------ #
    # Helpers: magnet
    # ------------------------------------------------------------------ #
    def magnet_on(self):
        # logic here (send MAGNET_ON to ESP32)
        self.magnet_is_on = True
        self.magnet_on_since = time.monotonic()
        self.magnet_switch_time = time.monotonic()

    def magnet_off(self):
        """Must never raise. Always sends OFF, even if we think it's already off."""
        try:
            pass  # logic here (send MAGNET_OFF to ESP32)
        except Exception as e:
            print(f"WARNING: magnet_off failed: {e}")
        self.magnet_is_on = False
        self.magnet_on_since = None
        self.magnet_switch_time = time.monotonic()

    def magnet_settled(self):
        return time.monotonic() - self.magnet_switch_time > MAGNET_SETTLE_TIME

    def send_heartbeat(self):
        # logic here (send heartbeat to ESP32; firmware kills magnet if these stop)
        pass

    # ------------------------------------------------------------------ #
    # Helpers: motion (fix #2 - command IDs so a stale "done" is ignored)
    # ------------------------------------------------------------------ #
    def send_motion(self, target):
        self.next_motion_id += 1
        self.active_motion_id = self.next_motion_id
        # logic here (send motion command tagged with self.active_motion_id)

    def read_completed_motion_id(self):
        # logic here (ID of the last motion the MCU reports as finished)
        return None

    def check_motion_complete(self):
        if self.active_motion_id is None:
            return False
        return self.read_completed_motion_id() == self.active_motion_id

    def stop_all_motion(self):
        """Must never raise."""
        try:
            pass  # logic here (send stop / hold-position to all motors)
        except Exception as e:
            print(f"WARNING: stop_all_motion failed: {e}")
        self.active_motion_id = None

    # ------------------------------------------------------------------ #
    # Helpers: faults
    # ------------------------------------------------------------------ #
    def check_faults(self):
        """Returns a reason string if something is wrong, else None."""
        if (self.magnet_is_on and self.magnet_on_since is not None
                and time.monotonic() - self.magnet_on_since > MAX_MAGNET_ON_TIME):
            return "magnet on too long"
        # logic here (e-stop pressed, motor error flags, lost link to MCU)
        return None

    def emergency_shutdown(self):
        """Safe to call any number of times, from anywhere."""
        print("EMERGENCY SHUTDOWN: magnet off, motion stopped")
        self.magnet_off()
        self.stop_all_motion()

    # ------------------------------------------------------------------ #
    # IDLE
    # ------------------------------------------------------------------ #
    def enter_idle(self):
        print("-> IDLE")
        self.stop_all_motion()
        self.magnet_off()
        self.set_state(RobotState.IDLE)

    def check_our_turn(self):
        # logic here (opponent move detected by camera / button press)
        return bool(self.chess.pending_moves)

    def handle_our_turn(self):
        self.enter_start_turn()

    # ------------------------------------------------------------------ #
    # START TURN (request instruction)
    # ------------------------------------------------------------------ #
    def enter_start_turn(self):
        print("-> START_TURN")
        self.set_state(RobotState.START_TURN)
        self.turn_finished = False
        self.holding_piece = False
        self.plan = []
        # logic here (read board, ask Stockfish, start building plan)
        self.current_move = None

        try:
            uci_move = (
                self.chess.pending_moves.pop(0)
                if self.chess.pending_moves else None
            )

            if uci_move is None:
                print("Game over.")
                self.enter_idle()
                return

            self.current_move, self.plan = self.chess.create_move_plan(uci_move)
            if not self.plan:
                self.enter_error("Movement plan is empty")
                return

            print(f"Stockfish move: {uci_move}")
            print(f"Movement plan: {self.plan}")

        except Exception as e:
            self.enter_error(f"Could not create movement plan: {e}")
            return
        self.handle_instruction_received()

    def check_instruction_received(self):
        # logic here (Stockfish move received and converted to self.plan)
        return bool(self.plan)

    def handle_instruction_received(self):
        if self.first_turn:
            self.enter_home("right")
        else:
            self.enter_move_hand_to_target()

    # ------------------------------------------------------------------ #
    # HOME
    # ------------------------------------------------------------------ #
    def enter_home(self, arm_side=None):
        print("-> HOME")
        self.set_state(RobotState.HOME)

        if arm_side is None:
            arm_side = self.plan[0][2] if self.plan else self.current_arm_side

        self.current_arm_side = arm_side
        self.chess.go_home(arm_side)
        self.handle_home_reached()

    def handle_home_reached(self):
        if self.turn_finished:
            self.enter_idle()
        else:
            self.enter_way_point(self.current_arm_side)

    # ------------------------------------------------------------------ #
    # WAY POINT
    # ------------------------------------------------------------------ #
    def enter_way_point(self, arm_side=None, start="home"):
        print("-> WAY_POINT")
        self.set_state(RobotState.WAY_POINT)

        if arm_side is None:
            arm_side = self.plan[0][2] if self.plan else self.current_arm_side

        self.current_arm_side = arm_side
        self.chess.go_to_waypoint(arm_side, start=start)
        self.handle_way_point_reached()
        
    def handle_way_point_reached(self):
        if self.turn_finished:
            self.enter_idle()

        elif self.first_turn and self.current_arm_side == "right":
            self.enter_home("left")

        elif self.first_turn and self.current_arm_side == "left":
            self.first_turn = False
            self.current_arm_side = self.plan[0][2]
            self.enter_move_hand_to_target()

        elif not self.plan:
            self.enter_finish_turn()

        else:
            self.enter_move_hand_to_target()

    # ------------------------------------------------------------------ #
    # MOVE HAND TO TARGET
    # ------------------------------------------------------------------ #
    def enter_move_hand_to_target(self):
        step = self.next_step()

        # fix #1: never act on a missing or inconsistent step
        if step is None:
            self.enter_error("move_hand_to_target with empty plan")
            return
        action, square, arm_side = step

        self.current_action = action
        self.current_square = square
        self.current_arm_side = arm_side
        if action == "pick" and self.holding_piece:
            self.enter_error(f"pick at {square} while already holding a piece")
            return
        if action == "place" and not self.holding_piece:
            self.enter_error(f"place at {square} while not holding a piece")
            return
        if action not in ("pick", "place"):
            self.enter_error(f"unknown action '{action}'")
            return

        print(f"-> MOVE_HAND_TO_TARGET {step}")
        self.set_state(RobotState.MOVE_HAND_TO_TARGET)
        # logic here (travel at SAFE_LIFT_HEIGHT_MM to above square, then descend)
        #self.send_motion(("target", square))
        self.chess.move_to_square(square, arm_side)
        self.handle_target_reached()

    def handle_target_reached(self):
        if self.current_action == "pick":
            self.enter_grasp()
        elif self.current_action == "place":
            self.enter_release()
        else:
            self.enter_error("No valid current action at target")

    # ------------------------------------------------------------------ #
    # GRASP
    # ------------------------------------------------------------------ #
    def enter_grasp(self):
        print("-> GRASP")
        self.set_state(RobotState.GRASP)

        self.chess.toggle_grasp(
            self.current_square,
            self.current_arm_side
        )
        self.holding_piece = True

        while not self.check_grasp_complete():
            time.sleep(self.loop_period)

        self.handle_grasp_complete()

    def check_grasp_complete(self):
        # logic here (also verify the piece is attached: current/hall/camera)
        return self.magnet_settled()

    def handle_grasp_complete(self):
        if not self.plan:
            self.enter_error("grasp completed with empty plan")
            return
        self.holding_piece = True
        self.plan.pop(0)
        self.enter_lift()

    # ------------------------------------------------------------------ #
    # LIFT (after both grasp and release)
    # ------------------------------------------------------------------ #
    def enter_lift(self):
        print("-> LIFT")
        self.set_state(RobotState.LIFT)
        # logic here (straight vertical move up to SAFE_LIFT_HEIGHT_MM, no sideways motion)
        # self.send_motion(("lift", SAFE_LIFT_HEIGHT_MM))
        self.handle_lift_complete()

    def handle_lift_complete(self):
        if self.holding_piece:
            # just grasped: carry piece to its destination
            # handoff leg: retract to board waypoint first, so the swap swing
            # never crosses the board with the held piece at sweep height
            if self.plan and self.plan[0][0] == "place" \
                    and self.plan[0][1] == self.chess.HANDOFF_LOCATION:
                self.chess.go_to_waypoint(self.current_arm_side, start="board")
            # receiver leg: just picked the piece up at the swap point, so
            # return to waypoint before crossing the board with it
            elif self.current_action == "pick" \
                    and self.current_square == self.chess.HANDOFF_LOCATION:
                self.chess.go_to_waypoint(self.current_arm_side, start="board")
            self.enter_move_hand_to_target()
        else:
            if self.plan:
                next_arm_side = self.plan[0][2]

                if next_arm_side != self.current_arm_side:
                    self.chess.go_to_waypoint(self.current_arm_side, start="board")
                    self.current_arm_side = next_arm_side

                self.enter_move_hand_to_target()
            else:
                self.enter_way_point(start="board")

    # ------------------------------------------------------------------ #
    # RELEASE
    # ------------------------------------------------------------------ #

    def enter_release(self):
        print("-> RELEASE")
        self.set_state(RobotState.RELEASE)

        self.chess.toggle_grasp(
            self.current_square,
            self.current_arm_side,
            self.chess.held_piece_type
        )
        self.holding_piece = False

        next_step = self.plan[1] if len(self.plan) > 1 else None
        is_handoff = (
            next_step is not None
            and next_step[0] == "pick"
            and next_step[1] == self.chess.HANDOFF_LOCATION
        )

        if not is_handoff:
            self.chess.held_piece_type = None

        while not self.check_release_complete():
            time.sleep(self.loop_period)

        self.handle_release_complete()

    def check_release_complete(self):
        # logic here (also verify the piece stayed on the square)
        return self.magnet_settled()

    def handle_release_complete(self):
        if not self.plan:
            self.enter_error("release completed with empty plan")
            return
        self.holding_piece = False
        self.plan.pop(0)
        self.enter_lift()

    # ------------------------------------------------------------------ #
    # FINISH TURN
    # ------------------------------------------------------------------ #
    def enter_finish_turn(self):
        print("-> FINISH_TURN")
        self.set_state(RobotState.FINISH_TURN)
        # logic here (report move to Pi / update board state / hit clock)
        try:
            if self.current_move is None:
                raise ValueError("No pending chess move to commit")

            self.chess.commit_move(self.current_move)

            print(f"Committed move: {self.current_move.uci()}")

            self.current_move = None
            self.handle_finish_turn_complete()

        except Exception as e:
            self.enter_error(f"Could not commit chess move: {e}")
            return

    def check_finish_turn_complete(self):
        # logic here
        return True

    def handle_finish_turn_complete(self):
        self.turn_finished = True
        self.enter_idle()

    # ------------------------------------------------------------------ #
    # ERROR
    # ------------------------------------------------------------------ #
    def enter_error(self, reason):
        print(f"-> ERROR: {reason} (from {self.robot_state.name})")
        self.error_reason = reason
        self.stop_all_motion()
        self.magnet_off()           # drops a held piece; see notes
        self.holding_piece = False
        self.set_state(RobotState.ERROR)

    def check_error_cleared(self):
        # logic here (operator reset: button press / command from Pi UI)
        return False

    def handle_error_cleared(self):
        # Board state is unknown after an error: abort this turn and go home.
        # Operator must fix the board before the next turn.
        print(f"Error cleared: {self.error_reason}")
        self.error_reason = None
        self.plan = []
        self.turn_finished = True   # Home -> Idle
        self.enter_home()

    # ------------------------------------------------------------------ #
    # Main loop
    # ------------------------------------------------------------------ #
    def robot_loop(self):
        self.send_heartbeat()

        if self.robot_state != RobotState.ERROR:
            fault = self.check_faults()
            if fault:
                self.enter_error(fault)
                return
            if self.check_timeout():
                self.enter_error(
                    f"timeout after {self.time_in_state():.1f}s in {self.robot_state.name}"
                )
                return

        if self.robot_state == RobotState.IDLE:
            if self.check_our_turn():
                self.handle_our_turn()

        elif self.robot_state == RobotState.START_TURN:
            if self.check_instruction_received():
                self.handle_instruction_received()

        elif self.robot_state == RobotState.HOME:
            if self.check_motion_complete():
                self.handle_home_reached()

        elif self.robot_state == RobotState.WAY_POINT:
            if self.check_motion_complete():
                self.handle_way_point_reached()

        elif self.robot_state == RobotState.MOVE_HAND_TO_TARGET:
            if self.check_motion_complete():
                self.handle_target_reached()

        elif self.robot_state == RobotState.GRASP:
            if self.check_grasp_complete():
                self.handle_grasp_complete()

        elif self.robot_state == RobotState.LIFT:
            if self.check_motion_complete():
                self.handle_lift_complete()

        elif self.robot_state == RobotState.RELEASE:
            if self.check_release_complete():
                self.handle_release_complete()

        elif self.robot_state == RobotState.FINISH_TURN:
            if self.check_finish_turn_complete():
                self.handle_finish_turn_complete()

        elif self.robot_state == RobotState.ERROR:
            if self.check_error_cleared():
                self.handle_error_cleared()

        else:
            self.enter_error(f"unknown state {self.robot_state}")


# ---------------------------------------------------------------------- #
# Entry point with magnet failsafe
# ---------------------------------------------------------------------- #

def test_orchestrator():
    class FakeChess:
        def __init__(self):
            self.calls = []
            self.board = chess.Board()
            self.graveyard = []

        def get_stockfish_move(self):
            return "e2e4"

        def go_home(self):
            self.calls.append(("home",))

        def go_to_waypoint(self):
            self.calls.append(("waypoint",))

        def move_to_square(self, square):
            self.calls.append(("move", square))

        def grasp_piece(self, square):
            self.calls.append(("grasp", square))

        def release_piece(self):
            self.calls.append(("release",))

        def commit_move(self, move):
            self.calls.append(("commit", move.uci()))

    fake_chess = FakeChess()
    robot = Robot(chess=fake_chess)

    print("\nStarting orchestrator test...")

    robot.enter_start_turn()

    assert robot.robot_state == RobotState.IDLE
    assert robot.current_move is None
    assert len(robot.plan) == 0
    assert not robot.holding_piece

    assert ("move", (4, 1)) in fake_chess.calls
    assert ("move", (4, 3)) in fake_chess.calls
    assert ("grasp", (4, 1)) in fake_chess.calls
    assert ("release",) in fake_chess.calls
    assert ("commit", "e2e4") in fake_chess.calls

    print("\nAll orchestrator state-flow tests passed!")
    print("Recorded operations:")
    for call in fake_chess.calls:
        print(call)

def test_capture_orchestrator():
    class FakeChess:
        def __init__(self):
            self.calls = []

        def get_stockfish_move(self):
            return "e4d5"

        def create_move_plan(self, uci_move):
            move = chess.Move.from_uci(uci_move)
            plan = [
                ("pick", (3, 4)),
                ("place", (8, 0)),
                ("pick", (4, 3)),
                ("place", (3, 4))
            ]
            return move, plan

        def go_home(self):
            self.calls.append(("home",))

        def go_to_waypoint(self):
            self.calls.append(("waypoint",))

        def move_to_square(self, square):
            self.calls.append(("move", square))

        def grasp_piece(self, square):
            self.calls.append(("grasp", square))

        def release_piece(self):
            self.calls.append(("release",))

        def commit_move(self, move):
            self.calls.append(("commit", move.uci()))

    fake_chess = FakeChess()
    robot = Robot(chess=fake_chess)

    print("\nStarting capture orchestrator test...")

    robot.enter_start_turn()
    robot.handle_instruction_received()
    robot.handle_home_reached()
    robot.handle_way_point_reached()

    robot.handle_target_reached()
    robot.handle_grasp_complete()
    robot.handle_lift_complete()

    robot.handle_target_reached()
    robot.handle_release_complete()
    robot.handle_lift_complete()
    robot.handle_way_point_reached()

    robot.handle_target_reached()
    robot.handle_grasp_complete()
    robot.handle_lift_complete()

    robot.handle_target_reached()
    robot.handle_release_complete()
    robot.handle_lift_complete()
    robot.handle_way_point_reached()

    robot.handle_finish_turn_complete()
    robot.handle_way_point_reached()
    robot.handle_home_reached()

    assert robot.robot_state == RobotState.IDLE
    assert len(robot.plan) == 0
    assert not robot.holding_piece
    assert ("grasp", (3, 4)) in fake_chess.calls
    assert ("grasp", (4, 3)) in fake_chess.calls
    assert fake_chess.calls.count(("release",)) == 2
    assert ("commit", "e4d5") in fake_chess.calls

    print("\nCapture orchestrator test passed!")
    print("Recorded operations:")
    for call in fake_chess.calls:
        print(call)

def build_simulation_movement(show_viewer=True):
    """
    Summary: (main helper) Build the Genesis scene and the movement stack the
             robot drives: GenesisSetup -> SimArmController (right arm) ->
             MovementSystem. Mirrors movement_system.main()'s wiring.

    :param show_viewer: open the Genesis viewer (False for headless runs).
    :return: (sim, movement) — the GenesisSetup object and its MovementSystem.
    """
    from simulation.genesis_setup import GenesisSetup
    from simulation.sim_arm_controller import SimArmController
    from movement_system import MovementSystem

    _DIR = os.path.dirname(os.path.abspath(__file__))
    urdf = os.path.join(
        _DIR, "..", "master_assembly_v6", "urdf",
        "master_assembly_v6.urdf"
    )

    sim = GenesisSetup(urdf, show_viewer=show_viewer)
    sim.setup()

    left_arm = SimArmController(
        sim.scene, sim.robot, urdf, "left", sim.piece_ent
    )
    right_arm = SimArmController(
        sim.scene, sim.robot, urdf, "right", sim.piece_ent
    )

    left_movement = MovementSystem(left_arm)
    right_movement = MovementSystem(right_arm)

    return sim, left_movement, right_movement


def main(show_viewer=True):
    sim, left_movement, right_movement = build_simulation_movement(
        show_viewer=show_viewer
    )

    chess_operations = ChessOrchestrator(
        left_movement=left_movement,
        right_movement=right_movement,
        board_length=BOARD_LENGTH,
        board_y0=BOARD_Y0,
        lift_z=0.621  # validated travel height (matches MovementSystem.move_to tests)
    )

    chess_operations.board = chess.Board(
        "4k3/8/8/8/3N4/8/8/4K3 w - - 0 1"
    )

    print("Current board:")
    print(chess_operations.board)
    print("Piece on e4:", chess_operations.board.piece_at(chess.E4))
    print("Piece on d6:", chess_operations.board.piece_at(chess.D6))
    print("White to move:", chess_operations.board.turn == chess.WHITE)
    print("Is e4d6 legal:", chess.Move.from_uci("e4d6") in chess_operations.board.legal_moves)


    # New MovementSystem renamed grasp/release to toggle_grasp (identical
    # extend -> magnet -> retract motion for both; magnet state is the toggle).
    #left_movement.grasp = left_movement.toggle_grasp
    #left_movement.release = left_movement.toggle_grasp

    #right_movement.grasp = right_movement.toggle_grasp
    #right_movement.release = right_movement.toggle_grasp

    # Stockfish binary (/usr/games/stockfish_logic) not installed here: feed a
    # fixed notation move instead. SAN like "Nf3": chess.Board().parse_san("Nf3").uci()
    TEST_MOVE = "d4e6"
    chess_operations.get_stockfish_move = lambda: TEST_MOVE

    robot = Robot(chess=chess_operations)

    # SIGTERM (e.g. systemd stop, `kill`) normally ends the process without
    # running `finally`. Convert it to SystemExit so the finally block runs.
    # Ctrl+C (SIGINT) already raises KeyboardInterrupt, which finally catches.
    def _on_signal(signum, frame):
        raise SystemExit(f"received signal {signum}")

    signal.signal(signal.SIGTERM, _on_signal)

    try:
        robot.initialize_robot()
        while True:
            start = time.monotonic()
            robot.robot_loop()
            time.sleep(max(0.0, robot.loop_period - (time.monotonic() - start)))
    finally:
        robot.emergency_shutdown()
        #chess_operations.close_stockfish()
        left_movement.home()
        right_movement.home()

def test_real_en_passant_integration():
    class FakeMovement:
        def __init__(self):
            self.positions = []
            self.grasped = []

        def move_to(self, location):
            self.positions.append(location)

        def grasp(self, piece_type):
            self.grasped.append(piece_type)

        def release(self, piece_type):
            pass

        def home(self):
            pass

        def chess_waypoint(self):
            pass

    movement = FakeMovement()

    real_chess = ChessOrchestrator(
        movement=movement,
        board_length=0.2032,
        board_y0=0.135
    )

    real_chess.board = chess.Board(
        "4k3/8/8/3pP3/8/8/8/4K3 w - d6 0 1"
    )

    real_chess.get_stockfish_move = lambda: "e5d6"

    robot = Robot(chess=real_chess)

    def execute_turn():
        robot.enter_start_turn()
        robot.handle_instruction_received()
        robot.handle_home_reached()
        robot.handle_way_point_reached()

        while robot.plan:
            action, square = robot.next_step()
            robot.handle_target_reached()

            if action == "pick":
                robot.handle_grasp_complete()
            else:
                robot.handle_release_complete()

            robot.handle_lift_complete()

            if action == "place" and robot.plan:
                robot.handle_way_point_reached()

        robot.handle_way_point_reached()
        robot.handle_finish_turn_complete()
        robot.handle_way_point_reached()
        robot.handle_home_reached()

    print("Starting en passant integration test...")
    execute_turn()

    assert real_chess.board.piece_at(chess.D6) == chess.Piece(chess.PAWN, chess.WHITE)
    assert real_chess.board.piece_at(chess.D5) is None
    assert real_chess.board.piece_at(chess.E5) is None
    assert real_chess.board.turn == chess.BLACK

    assert len(real_chess.graveyard) == 1
    assert real_chess.graveyard[0][0] == chess.PAWN
    assert real_chess.graveyard[0][1] == chess.BLACK

    assert movement.grasped == [chess.PAWN, chess.PAWN]
    assert len(movement.positions) == 4
    assert robot.robot_state == RobotState.IDLE

    print("En passant integration test passed!")

if __name__ == "__main__":
    main()
