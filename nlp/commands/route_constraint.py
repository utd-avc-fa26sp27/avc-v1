from nlp.field_geometry import fmt_rect, region_rect


def run(args, ctx):
    # No Search API for this yet; needs adding to the contract.
    stay, until = args["stay_in"], args["until"]
    print(f"[mission] stay in {stay} {fmt_rect(region_rect(stay, ctx.field))} "
          f"until reaching {until} {fmt_rect(region_rect(until, ctx.field))} (not yet sent to Search)")
