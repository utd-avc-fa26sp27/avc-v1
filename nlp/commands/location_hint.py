from nlp.field_geometry import fmt_rect, region_rect


def run(args, ctx):
    intent = ctx.intent
    region, color = args["region"], args["color"]

    if intent.target_color is None:
        intent.target_color = color
        intent.supersede()
    if color == intent.target_color:
        intent.search_first = region
        print(f"[mission] search {region} {fmt_rect(region_rect(region, ctx.field))} first for {color}")
    else:
        print(f"[mission] noted: {color} die is in {region}; current target is {intent.target_color}")
