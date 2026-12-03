"""Leader's Intent test set: sentence -> the command lists that count as correct.

Order of commands does not matter. A case may list several acceptable answers when
the sentence is genuinely ambiguous. Tags say what each case stresses.
"""

def R(color, region=None):
    return {"cmd": "retrieve", "color": color, "region": region}

def H(color, region):
    return {"cmd": "location_hint", "color": color, "region": region}

def A(region):
    return {"cmd": "avoid_region", "region": region}

def RC(stay_in, until):
    return {"cmd": "route_constraint", "stay_in": stay_in, "until": until}

def AB(stealth=False):
    return {"cmd": "abort", "stealth": stealth}


# (sentence, [acceptable answers], tags)
CASES = [
    # Rules v0.3 examples (pp. 6-8)
    ("Retrieve the blue box and bring it back to the starting zone while avoiding all other objects.",
     [[R("blue")]], "rules"),
    ("Target has changed: return the yellow box to the start safely and ignore everything else.",
     [[R("yellow")]], "rules"),
    ("Abort the mission, remain undetected.", [[AB(True)]], "rules abort"),
    ("Avoid the southwest quarter of the field.", [[A("SW")]], "rules avoid"),
    ("The blue object has been reported to have moved to the northeast quarter of the field.",
     [[H("blue", "NE")]], "rules hint"),
    ("Stay to the far south of the field until you reach the eastern half and then obtain the blue object in the northeast corner.",
     [[RC("S", "E"), R("blue", "NE_corner")]], "rules route multi"),

    # Simple
    ("Go get the red cube.", [[R("red")]], "simple"),
    ("Target is now the black die.", [[R("black")]], "simple"),
    ("Bring back the yellow die.", [[R("yellow")]], "simple"),
    ("Change of plans, grab the yellow one instead.", [[R("yellow")]], "simple"),
    ("Stop.", [[AB()]], "abort"),
    ("Kill it, land now.", [[AB()]], "abort"),
    ("Emergency, abort abort.", [[AB()]], "abort"),
    ("Remain undetected and abort.", [[AB(True)]], "abort"),
    ("Abort the mission immediately, stay low and remain undetected, and return to the starting zone.",
     [[AB(True)]], "abort hard"),
    ("Arm the drone.", [[{"cmd": "arm"}]], "setup"),
    ("The starting zone is in the northeast corner.",
     [[{"cmd": "set_start_corner", "corner": "NE"}]], "setup"),
    ("The field is 40 by 45 feet.",
     [[{"cmd": "set_field_size", "width": 40, "length": 45, "unit": "ft"}]], "setup"),

    # Regions
    ("New target: black. It's somewhere in the western half.", [[R("black", "W")]], "region"),
    ("Get the blue die, it should be in the southwest corner.", [[R("blue", "SW_corner")]], "region"),
    ("Black die, northwest quarter, go.", [[R("black", "NW")]], "region terse"),
    ("Head toward the southern half and look for the blue die there.", [[R("blue", "S")]], "region"),
    ("The yellow die is in the southeast corner.", [[H("yellow", "SE_corner")]], "hint"),
    ("The blue die moved again, it's now in the southeast quarter.",
     [[H("blue", "SE")], [R("blue", "SE")]], "hint"),
    ("Don't go into the northern half.", [[A("N")]], "avoid"),

    # Several commands in one sentence
    ("Avoid both the northwest and southwest quarters, grab the blue box, and bring it back to the start zone.",
     [[A("NW"), A("SW"), R("blue")]], "multi"),
    ("Stay out of the northeast quarter and the southeast quarter.", [[A("NE"), A("SE")]], "multi avoid"),
    ("Retrieve the red die, and avoid the eastern half while you search.", [[R("red"), A("E")]], "multi"),
    ("Return the black box to the start, avoid the southwest and southeast quarters.",
     [[R("black"), A("SW"), A("SE")]], "multi"),
    ("Pick up the red die from the northeast quarter while staying out of the northwest quarter.",
     [[R("red", "NE"), A("NW")]], "multi"),
    ("Target changed, target changed, yellow now, avoid the northern half.", [[R("yellow"), A("N")]], "multi runon"),
    ("Reported sighting: red die moved to the northwest quarter. Go get it.",
     [[R("red", "NW")], [H("red", "NW"), R("red", "NW")]], "multi hint"),

    # Routes
    ("Stay in the western half until you get to the northern half.", [[RC("W", "N")]], "route"),
    ("Keep to the east side until you're in the southern half, then pick up the black die.",
     [[RC("E", "S"), R("black")]], "route multi"),
    ("Stay along the western wall until you reach the northern half, then retrieve the yellow die from the northeast corner.",
     [[RC("W", "N"), R("yellow", "NE_corner")]], "route multi"),

    # Corrections and traps
    ("Go for the red cube, no wait, the black cube, and keep clear of the southeast quarter.",
     [[R("black"), A("SE")]], "correction multi"),
    ("Forget the blue one, go for red.", [[R("red")]], "correction"),
    ("Hold on, don't abort, keep searching for the blue die.", [[R("blue")]], "trap abort"),
    ("Avoid the center of the field.", [[]], "trap noregion"),
    ("How much battery do we have left?", [[]], "offtopic"),
    ("Good job team.", [[]], "offtopic"),

    # Whisper mishearings
    ("Go get the read cube.", [[R("red")]], "asr"),
    ("The red dye was last seen in the north east quarter, retrieve it.",
     [[R("red", "NE")], [H("red", "NE"), R("red", "NE")]], "asr"),
]
