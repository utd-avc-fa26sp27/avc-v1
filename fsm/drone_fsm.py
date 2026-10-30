import time
from enum import Enum, auto


class State(Enum):
    BOOT = auto()
    STANDBY = auto()
    TAKEOFF = auto()
    SEARCH = auto()
    CENTER_ON_CUBE = auto()
    PICKUP = auto()
    READ_NFC = auto()
    RETURN = auto()
    CENTER_ON_START = auto()
    LAND = auto()
    EMERGENCY_LAND = auto()
    FINISH = auto()


MAX_NFC_RETRIES = 3
TICK_HZ = 20


class DroneFSM:
    def __init__(self):
        self.state = State.BOOT
        self.target_color = None
        self.cube_retrieved = False
        self.nfc_message = None
        self.nfc_retries = 0
        self.emergency = False

    def at_altitude(self) -> bool:
        raise NotImplementedError

    def height(self) -> float:
        raise NotImplementedError

    def target_cube_found(self) -> bool:
        raise NotImplementedError

    def centered_on_cube(self) -> bool:
        raise NotImplementedError

    def start_area_found(self) -> bool:
        raise NotImplementedError

    def centered_on_start(self) -> bool:
        raise NotImplementedError

    def cube_dropped(self) -> bool:
        raise NotImplementedError

    def landed(self) -> bool:
        raise NotImplementedError

    def arm_and_takeoff(self): ...
    def sweep_search_pattern(self): ...
    def align_over_cube(self): ...
    def attempt_grab(self) -> bool: ...
    def read_nfc(self):
        return None
    def fly_toward_start(self): ...
    def align_over_start(self): ...
    def descend(self): ...
    def emergency_land(self): ...

    def on_boot(self) -> State:
        return State.STANDBY

    def on_standby(self) -> State:
        if self.target_color is not None:
            return State.TAKEOFF
        return State.STANDBY

    def on_takeoff(self) -> State:
        self.arm_and_takeoff()
        if self.at_altitude():
            if self.cube_retrieved:
                return State.RETURN
            return State.SEARCH
        return State.TAKEOFF

    def on_search(self) -> State:
        self.sweep_search_pattern()
        if self.target_cube_found():
            return State.CENTER_ON_CUBE
        return State.SEARCH

    def on_center_on_cube(self) -> State:
        self.align_over_cube()
        if self.centered_on_cube():
            return State.PICKUP
        if not self.target_cube_found():
            return State.SEARCH
        return State.CENTER_ON_CUBE

    def on_pickup(self) -> State:
        if self.attempt_grab():
            self.cube_retrieved = True
            self.nfc_retries = 0
            return State.READ_NFC
        return State.PICKUP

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

    def on_return(self) -> State:
        if self.cube_dropped():
            self.cube_retrieved = False
            return State.SEARCH
        self.fly_toward_start()
        if self.start_area_found():
            return State.CENTER_ON_START
        return State.RETURN

    def on_center_on_start(self) -> State:
        self.align_over_start()
        if self.centered_on_start():
            return State.LAND
        return State.CENTER_ON_START

    def on_land(self) -> State:
        self.descend()
        if self.landed():
            if self.cube_retrieved and self.height() <= 0:
                return State.FINISH
            return State.STANDBY
        return State.LAND

    def on_emergency_land(self) -> State:
        self.emergency_land()
        if self.landed():
            return State.STANDBY
        return State.EMERGENCY_LAND

    def on_finish(self) -> State:
        return State.FINISH

    def step(self):
        if self.emergency and self.state not in (State.EMERGENCY_LAND, State.FINISH):
            self._transition(State.EMERGENCY_LAND)
            return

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

    def _transition(self, new_state: State):
        if new_state != self.state:
            print(f"[FSM] {self.state.name} -> {new_state.name}")
            self.state = new_state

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