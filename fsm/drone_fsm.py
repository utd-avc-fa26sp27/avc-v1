import time
from enum import Enum, auto


class State(Enum):
    BOOT = auto()            # Drone starting up
    STANDBY = auto()         # Drone is idle, waiting for command
    TAKEOFF = auto()         # Drone is taking off
    SEARCH = auto()          # Drone is searching for the target cube
    CENTER_ON_CUBE = auto()  # Drone locks on cube
    PICKUP = auto()          # Drone picks up cube
    READ_NFC = auto()        # Drone reads the NFC tag
    RETURN = auto()          # Drone returns to start point
    CENTER_ON_START = auto() # Drone places itself in the center of the start square
    LAND = auto()            # Drone lands
    EMERGENCY_LAND = auto()  # Safe landing from any state
    FINISH = auto()          # Mission complete


MAX_NFC_RETRIES = 3 # How many times the NFC reader attempts to read the tag
TICK_HZ = 20        # Loop runs 20 times per second

# Finite State Machine
class DroneFSM:
    def __init__(self):
        self.state = State.BOOT         # Drone state, start on boot
        self.target_color = None        # Color cube the drone is looking for
        self.cube_retrieved = False     # True if the cube has been picked up
        self.nfc_message = None         # Data read from NFC tag
        self.nfc_retries = 0            # Number of NFC read retries
        self.emergency = False          # True if emergency landing is forced

    def at_altitude(self) -> bool:       # True once drone has reached target cruising altitude
        raise NotImplementedError

    def height(self) -> float:           # Current height
        raise NotImplementedError

    def target_cube_found(self) -> bool: # True if camera detects cube of target color
        raise NotImplementedError

    def centered_on_cube(self) -> bool:  # True if drone is aligned on the cube
        raise NotImplementedError

    def start_area_found(self) -> bool:  # True if position estimate matches the start area
        raise NotImplementedError

    def centered_on_start(self) -> bool: # True if drone is in the center of the start area
        raise NotImplementedError

    def cube_dropped(self) -> bool:      # True if cube is dropped/lost
        raise NotImplementedError

    def landed(self) -> bool:            # True if drone is landed
        raise NotImplementedError

    def arm_and_takeoff(self): ...       # TODO: Takeoff
    def sweep_search_pattern(self): ...  # TODO: Search for cube
    def align_over_cube(self): ...       # TODO: Align with cube
    def attempt_grab(self) -> bool: ...  # TODO: Grab cube
    def read_nfc(self):                  # TODO: Read NFC
        return None
    def fly_toward_start(self): ...      # TODO: Return to start
    def align_over_start(self): ...      # TODO: Drone centers itself in the start area
    def descend(self): ...               # TODO: Drone lands
    def emergency_land(self): ...        # TODO: Drone performs emergency land

    # Set state to standby after drone boots
    def on_boot(self) -> State:
        return State.STANDBY

    # Set state to takeoff after target cube has been given
    def on_standby(self) -> State:
        if self.target_color is not None:
            return State.TAKEOFF
        return State.STANDBY

    # Set state to search if cube has not been retrieved
    # Set state to return if cube has been retrieved
    def on_takeoff(self) -> State:
        self.arm_and_takeoff()
        if self.at_altitude():
            if self.cube_retrieved:
                return State.RETURN
            return State.SEARCH
        return State.TAKEOFF

    # Set state to center on cube if target cube has been found
    def on_search(self) -> State:
        self.sweep_search_pattern()
        if self.target_cube_found():
            return State.CENTER_ON_CUBE
        return State.SEARCH

    # Set state to pick up if aligned with cube
    # Set state to search if target cube not found
    def on_center_on_cube(self) -> State:
        self.align_over_cube()
        if self.centered_on_cube():
            return State.PICKUP
        if not self.target_cube_found():
            return State.SEARCH
        return State.CENTER_ON_CUBE

    # Set state to read if cube has been grabbed
    def on_pickup(self) -> State:
        if self.attempt_grab():
            self.cube_retrieved = True
            self.nfc_retries = 0
            return State.READ_NFC
        return State.PICKUP

    # If cube dropped, return to search state
    # Set state to return if NFC message has been read or max retries have been attempted
    def on_read_nfc(self) -> State:
        if self.cube_dropped():
            self.cube_retrieved = False
            return State.SEARCH
        self.nfc_message = self.read_nfc()
        if self.nfc_message is not None:
            return State.RETURN
        self.nfc_retries += 1
        if self.nfc_retries >= MAX_NFC_RETRIES:
            return State.RETURN
        return State.READ_NFC

    # If cube dropped, return to search state
    # Set state to center on start if start area has been found
    def on_return(self) -> State:
        if self.cube_dropped():
            self.cube_retrieved = False
            return State.SEARCH
        self.fly_toward_start()
        if self.start_area_found():
            return State.CENTER_ON_START
        return State.RETURN

    # Set state to land if drone is centered on start area
    def on_center_on_start(self) -> State:
        self.align_over_start()
        if self.centered_on_start():
            return State.LAND
        return State.CENTER_ON_START

    # Set state to finish if cube retrieved and landed
    # Set state to standby if only landed
    def on_land(self) -> State:
        self.descend()
        if self.landed():
            if self.cube_retrieved and self.height() <= 0:
                return State.FINISH
            return State.STANDBY
        return State.LAND

    # Set state to standby if landed
    def on_emergency_land(self) -> State:
        self.emergency_land()
        if self.landed():
            return State.STANDBY
        return State.EMERGENCY_LAND

    # Set state to finish if finished
    def on_finish(self) -> State:
        return State.FINISH

    # Step
    def step(self):
        # Emergency land
        if self.emergency and self.state not in (State.EMERGENCY_LAND, State.FINISH):
            self._transition(State.EMERGENCY_LAND)
            return

        # State functions
        handlers = {
            State.BOOT: self.on_boot,
            State.STANDBY: self.on_standby,
            State.TAKEOFF: self.on_takeoff,
            State.SEARCH: self.on_search,
            State.CENTER_ON_CUBE: self.on_center_on_cube,
            State.PICKUP: self.on_pickup,
            State.READ_NFC: self.on_read_nfc,
            State.RETURN: self.on_return,
            State.CENTER_ON_START: self.on_center_on_start,
            State.LAND: self.on_land,
            State.EMERGENCY_LAND: self.on_emergency_land,
            State.FINISH: self.on_finish,
        }
        self._transition(handlers[self.state]())

    # Transition state
    def _transition(self, new_state: State):
        if new_state != self.state:
            print(f"[FSM] {self.state.name} -> {new_state.name}")
            self.state = new_state

    # Loop
    def run(self):
        period = 1.0 / TICK_HZ
        while self.state != State.FINISH:
            t0 = time.monotonic()
            self.step()
            time.sleep(max(0.0, period - (time.monotonic() - t0)))


if __name__ == "__main__":
    fsm = DroneFSM()
    fsm.target_color = "red"
    fsm.run()