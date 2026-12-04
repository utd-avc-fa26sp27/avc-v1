"""Voice adapter: plugs Ani's Leader's Intent front-end (NLP) into the hub's
voice slot.

Outside (what the hub calls, see Modules in hub.py):
    get_commands(now) -> list of command dicts:
        {"kind": "target", "color": CubeColor}
        {"kind": "start"} / {"kind": "abort"}
        {"kind": "avoid", "zones": [(x0, y0, x1, y1), ...]}

Inside (the NLP code in nlp/, used as-is):
    llm_intent.interpret(text): a local LLM (llama.cpp, no cloud) reads the
    leader's sentence; the regex parser in languageInstructions is the
    fallback. Returns commands like {"cmd": "retrieve", "color": "blue"}.
    field_geometry: spoken regions ("SW", "N", "NE_corner") -> field-frame
    rectangles (our answer to the Search contract's Q5).

Two ways in:
    hear(text)            a sentence (keyboard, speech-to-text): interpreted
                          by the LLM, regex fallback
    hear_commands(cmds)   commands that were ALREADY interpreted somewhere
                          else, in the same {"cmd": ...} format. The BrainChip
                          keyword path sends these over I2C (see
                          i2c_voice_source.py), e.g. {"cmd": "abort", "stealth": false}.
                          They skip the LLM but get the same translation,
                          abort fast path, field lock, and logging.

Why an adapter: interpret() WAITS for the LLM, up to 10 s. The hub ticks 10
times a second and must never wait (or the emergency check freezes too). So
whoever hears the leader (console, speech-to-text) calls hear(), which only
queues the sentence. A worker thread interprets it, and get_commands() hands
the hub whatever is ready.

Abort skips the line: hear() checks every sentence with the regex parser
first (microseconds). If it says abort, the abort goes to the hub at once,
without waiting behind other sentences or for the LLM. The LLM still reads
the full sentence later; its abort isn't sent twice.

Field settings only before takeoff: once "start" has been sent, a new start
corner or field size is ignored (and logged). Search and the hub were built
with the field they took off with; zones in a different frame would land in
the wrong place.

What gets translated:
    retrieve          -> target
    arm               -> start (the hub arms through flight, not us)
    abort             -> abort
    avoid_region      -> avoid, with EVERY zone said so far (set_avoid
                         replaces the list, it doesn't add to it)
    set_start_corner  -> no hub command; moves the avoid zones, re-sent
    set_field_size    -> no hub command; moves the avoid zones, re-sent
                         (both only before takeoff, and only if Search's
                         size along x and y doesn't change: Search is built
                         once at launch, see command_center/mission_setup.py)
Not sent yet (the hub has no kind for them; logged so nothing is silently
lost): search a region first, location hints, route constraints, stealth.
"""

from __future__ import annotations

import queue
import threading

from command_center.types import CubeColor
from nlp.field_geometry import avoid_rects, field_dims
from nlp.intent import FieldConfig, Intent
from nlp.languageInstructions import parse
from nlp.llm_intent import DEFAULT_URL, UNITS, Interpretation, interpret


class VoiceAdapter:
    """Turns the leader's sentences into hub commands, without ever waiting.

    field:        FieldConfig (size and start corner). Must be the same one
                  Search was built from (mission_setup.build_search does this).
    interpreter:  text -> llm_intent.Interpretation. Default: the local LLM at
                  llm_url, falling back to the regex parser. Tests pass a fake.
    background:   True runs a worker thread. False leaves interpreting to
                  understand_waiting() (tests and simulated-time demos).
    """

    def __init__(self, field=None, interpreter=None, llm_url=DEFAULT_URL, log=print,
                 background=True):
        self.field = field if field is not None else FieldConfig()
        if interpreter is None:
            interpreter = lambda text: interpret(text, llm_url)
        self.interpreter = interpreter
        self.log = log

        self.intent = Intent()                # keep-out regions said so far
        self.waiting = queue.Queue()          # (sentence, abort_already_sent) not yet interpreted
        self.ready = queue.Queue()            # hub commands not yet collected
        self.heard = []                       # every Interpretation, for logs and tests
        self.start_sent = False               # after this, field settings are locked
        self.search_dims = field_dims(self.field)  # Search's size along x and y (fixed at launch)

        self.worker = None
        if background:
            self.worker = threading.Thread(target=self.work, name="voice-adapter", daemon=True)
            self.worker.start()

    # -- what the hub calls -------------------------------------------------

    def get_commands(self, now):
        """Every command ready since the last call, each exactly once."""
        commands = []
        while True:
            try:
                commands.append(self.ready.get_nowait())
            except queue.Empty:
                return commands

    # -- what the input side calls (console, speech-to-text) ----------------

    def hear(self, text):
        """Queue one sentence from the leader. Returns at once.

        An abort is sent to the hub right here, not after the LLM.
        """
        if not text.strip():
            return
        abort_sent = is_abort(text)
        if abort_sent:
            self.ready.put({"kind": "abort"})
            self.log("voice: heard " + repr(text) + " -> abort sent right away")
        self.waiting.put(("text", text, abort_sent))

    def hear_commands(self, nlp_commands, source="packet"):
        """Queue commands that were already interpreted (e.g. the BrainChip
        keyword path over I2C). Returns at once.

        nlp_commands: a list of dicts like {"cmd": "retrieve", "color": "red"}.
        source: where they came from, for the log ("i2c", ...).
        An abort is sent to the hub right here, like a spoken one.
        """
        abort_sent = False
        for nlp_command in nlp_commands:
            if isinstance(nlp_command, dict) and nlp_command.get("cmd") == "abort":
                abort_sent = True
        if abort_sent:
            self.ready.put({"kind": "abort"})
            self.log("voice: " + source + " packet -> abort sent right away")
        self.waiting.put(("packet", (list(nlp_commands), source), abort_sent))

    def listen_to_console(self, prompt="> "):
        """Read sentences typed in the terminal on their own thread."""
        def read_lines():
            while True:
                try:
                    self.hear(input(prompt))
                except (EOFError, KeyboardInterrupt):
                    return

        threading.Thread(target=read_lines, name="voice-console", daemon=True).start()

    def close(self):
        if self.worker is not None:
            self.waiting.put(None)
            self.worker.join(timeout=1.0)

    # -- inside -------------------------------------------------------------

    def work(self):
        """Worker thread: interpret sentences as they arrive."""
        while True:
            item = self.waiting.get()
            if item is None:
                return
            self.handle(item)

    def understand_waiting(self):
        """Interpret every queued sentence now, on this thread. May wait."""
        while True:
            try:
                item = self.waiting.get_nowait()
            except queue.Empty:
                return
            if item is not None:
                self.handle(item)

    def handle(self, item):
        """One queued input: a sentence to interpret, or ready-made commands."""
        kind, payload, abort_sent = item
        if kind == "text":
            self.understand(payload, abort_sent)
        else:
            nlp_commands, source = payload
            self.understand_packet(nlp_commands, source, abort_sent)

    def understand_packet(self, nlp_commands, source, abort_sent=False):
        """Queue the hub commands for already-interpreted commands."""
        valid, problems = check_packet(nlp_commands)
        text = "[" + source + "] " + str(nlp_commands)
        self.heard.append(Interpretation(text, valid, source if valid else "none", 0.0,
                                         notes=problems))
        commands, notes = self.translate(valid, abort_sent)
        self.log("voice: " + source + " packet -> " + str(valid))
        for note in problems + notes:
            self.log("voice: " + note)
        for command in commands:
            self.ready.put(command)

    def understand(self, text, abort_sent=False):
        """Interpret one sentence and queue its hub commands. May take seconds.

        abort_sent: hear() already sent this sentence's abort; don't repeat it.
        """
        try:
            interpretation = self.interpreter(text)
        except Exception as error:  # a crash here would leave the drone deaf
            self.log("voice: heard " + repr(text) + " -> interpreter failed: " + repr(error))
            return
        self.heard.append(interpretation)

        commands, notes = self.translate(interpretation.commands, abort_sent)
        self.log("voice: heard " + repr(text) + " -> " + interpretation.source
                 + " (%.2f s): " % interpretation.latency_s + str(interpretation.commands))
        for note in interpretation.notes + notes:
            self.log("voice: " + note)
        if not interpretation.commands:
            self.log("voice: not understood; mission unchanged")
        for command in commands:
            self.ready.put(command)

    def translate(self, nlp_commands, abort_sent=False):
        """NLP commands -> (hub commands, notes for the log)."""
        commands = []
        notes = []
        zones_changed = False
        for nlp_command in nlp_commands:
            name = nlp_command["cmd"]
            if name == "retrieve":
                commands.append({"kind": "target", "color": CubeColor(nlp_command["color"])})
                if nlp_command.get("region"):
                    notes.append("not sent (no hub command yet): search "
                                 + nlp_command["region"] + " first")
            elif name == "arm":
                commands.append({"kind": "start"})
                self.start_sent = True
            elif name == "abort":
                if not abort_sent:
                    commands.append({"kind": "abort"})
                if nlp_command.get("stealth"):
                    notes.append("not sent (no hub command yet): stealth")
            elif name == "avoid_region":
                self.intent.keep_out.add(nlp_command["region"])
                zones_changed = True
            elif name in ("set_start_corner", "set_field_size") and self.start_sent:
                notes.append("ignored (field settings only before takeoff): " + str(nlp_command))
            elif name == "set_start_corner":
                new_field = FieldConfig(self.field.width_m, self.field.length_m,
                                        nlp_command["corner"], self.field.start_zone_m)
                if self.apply_field(new_field, notes):
                    zones_changed = True
                    notes.append("start corner now " + self.field.start_corner)
            elif name == "set_field_size":
                meters = UNITS[nlp_command["unit"]]
                new_field = FieldConfig(nlp_command["width"] * meters, nlp_command["length"] * meters,
                                        self.field.start_corner, self.field.start_zone_m)
                if self.apply_field(new_field, notes):
                    zones_changed = True
                    notes.append("field now %.2f x %.2f m" % (self.field.width_m, self.field.length_m))
            else:
                notes.append("not sent (no hub command yet): " + str(nlp_command))

        # The zones depend on the field size and start corner, so any change
        # to those re-sends them (only if there are zones to move).
        if zones_changed and self.intent.keep_out:
            commands.append({"kind": "avoid", "zones": avoid_rects(self.intent, self.field)})
        return commands, notes

    def apply_field(self, new_field, notes):
        """Use new_field only if Search's size along x and y stays the same.

        Search is built once at launch from field_dims(field) and can't be
        resized. A start-corner change on a square field keeps the same size,
        so it's fine; a new field size isn't. Returns True if applied.
        """
        new_width, new_length = field_dims(new_field)
        search_width, search_length = self.search_dims
        if abs(new_width - search_width) > 0.01 or abs(new_length - search_length) > 0.01:
            notes.append("ignored: Search was built for %.2f x %.2f m; set the field at launch "
                         "(--field, --start-corner) instead" % (search_width, search_length))
            return False
        self.field.width_m = new_field.width_m
        self.field.length_m = new_field.length_m
        self.field.start_corner = new_field.start_corner
        return True


def check_packet(nlp_commands):
    """Split packet commands into (usable, problems). Packets come over a wire,
    so anything malformed is logged and dropped instead of crashing the worker."""
    known_colors = [color.value for color in CubeColor]
    valid = []
    problems = []
    for nlp_command in nlp_commands:
        if not isinstance(nlp_command, dict) or not isinstance(nlp_command.get("cmd"), str):
            problems.append("ignored (not a command): " + repr(nlp_command))
        elif nlp_command["cmd"] == "retrieve" and nlp_command.get("color") not in known_colors:
            problems.append("ignored (unknown color): " + repr(nlp_command))
        else:
            valid.append(nlp_command)
    return valid, problems


def is_abort(text):
    """True if the regex parser hears an abort. Fast: no LLM involved."""
    result = parse(text)
    return result is not None and result[0] == "abort"
