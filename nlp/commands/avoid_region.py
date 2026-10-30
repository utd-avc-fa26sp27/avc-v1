from nlp.field_geometry import avoid_rects, fmt_rect, region_rect


def run(args, ctx):
    region = args["region"]
    ctx.intent.keep_out.add(region)
    print(f"[mission] keep out of {region} {fmt_rect(region_rect(region, ctx.field))}; "
          f"all keep-out zones = {sorted(ctx.intent.keep_out)}")
    print(f"[search] set_avoid({avoid_rects(ctx.intent, ctx.field)})")
