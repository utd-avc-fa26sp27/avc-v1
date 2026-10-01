from field_geometry import start_zone_rect


def run(args, ctx):
    f = ctx.field
    if "width_ft" in args:
        f.width_ft, f.length_ft = args["width_ft"], args["length_ft"]
    if "start_corner" in args:
        f.start_corner = args["start_corner"]
    print(f"[field] {f.width_ft:g}x{f.length_ft:g} ft, start zone {f.start_corner} "
          f"{start_zone_rect(f)}")
