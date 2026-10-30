def run(args, ctx):
    # The hub lands the drone (EMERGENCY_LAND); this only records intent.
    ctx.intent.status = "aborted"
    ctx.intent.stealth = args.get("stealth", False)
    print(f"[mission] abort requested (hub: abort command), stealth={ctx.intent.stealth}")
