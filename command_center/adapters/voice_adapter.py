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

Why an adapter: interpret() WAITS for the LLM, up to 10 s. The hub ticks 10
times a second and must never wait (or the emergency check freezes too). So
whoever hears the leader (console, speech-to-text) calls hear(), which only
queues the sentence. A worker thread interprets it, and get_commands() hands
the hub whatever is ready.

What gets translated:
    retrieve          -> target
    arm               -> start (the hub arms through flight, not us)
    abort             -> abort
    avoid_region      -> avoid, with EVERY zone said so far (set_avoid
                         replaces the list, it doesn't add to it)
    set_start_corner  -> no hub command; moves the avoid zones, re-sent
    set_field_size    -> no hub command; moves the avoid zones, re-sent
Not sent yet (the hub has no kind for them; logged so nothing is silently
lost): search a region first, location hints, route constraints, stealth.
"""

from __future__ import annotations

import queue
import threading

from command_center.types import CubeColor
from nlp.field_geometry import avoid_rects
from nlp.intent import FieldConfig, Intent
from nlp.llm_intent import DEFAULT_URL, UNITS, interpret


class VoiceAdapter:
    """Turns the leader's sentences into hub commands, without ever waiting.

    field:        FieldConfig (size and start corner). Must match the field
                  Search was built with.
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
        self.waiting = queue.Queue()          # sentences not yet interpreted
        self.ready = queue.Queue()            # hub commands not yet collected
        self.heard = []                       # every Interpretation, for logs and tests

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
        """Queue one sentence from the leader. Returns at once."""
        if text.strip():
            self.waiting.put(text)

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
            text = self.waiting.get()
            if text is None:
                return
            self.understand(text)

    def understand_waiting(self):
        """Interpret every queued sentence now, on this thread. May wait."""
        while True:
            try:
                text = self.waiting.get_nowait()
            except queue.Empty:
                return
            if text is not None:
                self.understand(text)

    def understand(self, text):
        """Interpret one sentence and queue its hub commands. May take seconds."""
        try:
            interpretation = self.interpreter(text)
        except Exception as error:  # a crash here would leave the drone deaf
            self.log("voice: heard " + repr(text) + " -> interpreter failed: " + repr(error))
            return
        self.heard.append(interpretation)

        commands, notes = self.translate(interpretation.commands)
        self.log("voice: heard " + repr(text) + " -> " + interpretation.source
                 + " (%.2f s): " % interpretation.latency_s + str(interpretation.commands))
        for note in interpretation.notes + notes:
            self.log("voice: " + note)
        if not interpretation.commands:
            self.log("voice: not understood; mission unchanged")
        for command in commands:
            self.ready.put(command)

    def translate(self, nlp_commands):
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
            elif name == "abort":
                commands.append({"kind": "abort"})
                if nlp_command.get("stealth"):
                    notes.append("not sent (no hub command yet): stealth")
            elif name == "avoid_region":
                self.intent.keep_out.add(nlp_command["region"])
                zones_changed = True
            elif name == "set_start_corner":
                self.field.start_corner = nlp_command["corner"]
                zones_changed = True
                notes.append("start corner now " + self.field.start_corner
                             + " (Search and the hub's home position are set at startup)")
            elif name == "set_field_size":
                meters = UNITS[nlp_command["unit"]]
                self.field.width_m = nlp_command["width"] * meters
                self.field.length_m = nlp_command["length"] * meters
                zones_changed = True
                notes.append("field now %.2f x %.2f m (Search's size is set at startup)"
                             % (self.field.width_m, self.field.length_m))
            else:
                notes.append("not sent (no hub command yet): " + str(nlp_command))

        # The zones depend on the field size and start corner, so any change
        # to those re-sends them (only if there are zones to move).
        if zones_changed and self.intent.keep_out:
            commands.append({"kind": "avoid", "zones": avoid_rects(self.intent, self.field)})
        return commands, notes
