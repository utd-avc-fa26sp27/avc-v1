def run(args, ctx):
    # The hub arms the drone through the flight module; this only records intent.
    ctx.intent.armed = True
    print("[mission] start requested (hub: start command)")
