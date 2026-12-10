"""Drone board (claw + NFC on one text serial port): shared port, text claw adapter."""
from command_center.adapters.drone_board import DroneBoard, TextClawAdapter
from command_center.adapters.payload_adapter import PayloadAdapter


class FakePort:
    """Bytes the board 'sent' wait in incoming; what we write lands in written."""
    def __init__(self):
        self.incoming = bytearray()
        self.written = bytearray()

    @property
    def in_waiting(self):
        return len(self.incoming)

    def read(self, count):
        data = bytes(self.incoming[:count]); del self.incoming[:count]; return data

    def write(self, data):
        self.written.extend(data); return len(data)

    def close(self):
        pass


def setup():
    port = FakePort()
    board = DroneBoard(port)
    claw = TextClawAdapter(board.view(), travel_time=0.5, reply_timeout=1.0, retries=1)
    payload = PayloadAdapter(board.view(), log=lambda line: None)
    return port, claw, payload


def test_close_command_and_reply():
    port, claw, _ = setup()
    claw.send_close(0.0)
    assert port.written == b"close\n"
    assert claw.get_state(0.1) == "MOVING"
    port.incoming.extend(b"Gripper CLOSE (serial)\n")
    assert claw.get_state(0.2) == "MOVING"      # reply seen, servo still travelling
    assert claw.get_state(0.8) == "CLOSED"
    assert claw.has_cube(0.8)


def test_no_reply_resends_once_then_faults():
    port, claw, _ = setup()
    claw.send_open(0.0)
    assert claw.get_state(1.1) == "MOVING"          # resent
    assert port.written == b"open\nopen\n"
    assert claw.get_state(2.2) == "FAULT"


def test_late_reply_after_resend_still_succeeds():
    port, claw, _ = setup()
    claw.send_close(0.0)
    claw.get_state(1.1)                              # resend
    port.incoming.extend(b"Gripper CLOSE (serial)\n")
    assert claw.get_state(1.5) == "MOVING"
    assert claw.get_state(2.1) == "CLOSED"


def test_voice_move_is_followed():
    port, claw, _ = setup()
    port.incoming.extend(b"Gripper OPEN (startup)\nGripper CLOSE (voice)\n")
    assert claw.get_state(0.0) == "CLOSED"


def test_nfc_and_claw_share_the_port():
    port, claw, payload = setup()
    payload.start_read(0.0)
    claw.send_close(0.0)
    port.incoming.extend(b"Gripper CLOSE (serial)\n[TOP] Tag UID:04A1  Type:NTAG215\n[TOP] [1] TEXT: CUBE ID 7\n")
    assert claw.get_state(0.5) == "MOVING"      # reply seen at 0.5, servo travelling
    assert claw.get_state(1.1) == "CLOSED"
    assert payload.get_result(1.1) == "CUBE ID 7"
