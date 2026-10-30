def run(args, ctx):
    intent = ctx.intent
    old = intent.target_color
    new = args["color"]

    if old and old != new:
        print(f"[retask] target {old} -> {new}; release {old} die if held, then replan")
    else:
        print(f"[mission] target = {new} die, deliver to {intent.home}")

    intent.target_color = new
    intent.search_first = args.get("region")
    intent.supersede()
