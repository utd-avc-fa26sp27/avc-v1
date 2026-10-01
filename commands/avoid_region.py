from field_geometry import region_rect


def run(args, ctx):
    region = args["region"]
    ctx.intent.keep_out.add(region)
    print(f"[mission] keep out of {region} {region_rect(region, ctx.field)}; "
          f"all keep-out zones = {sorted(ctx.intent.keep_out)}")
