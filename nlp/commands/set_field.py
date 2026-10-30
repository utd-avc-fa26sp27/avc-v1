from nlp.field_geometry import field_dims, fmt_rect, start_zone_rect


def run(args, ctx):
    f = ctx.field
    if "width_m" in args:
        f.width_m, f.length_m = args["width_m"], args["length_m"]
    if "start_corner" in args:
        f.start_corner = args["start_corner"]
    fw, fl = field_dims(f)
    print(f"[field] {f.width_m:.2f} m W-E x {f.length_m:.2f} m S-N, start zone {f.start_corner} "
          f"{fmt_rect(start_zone_rect(f))}; Search field {fw:.2f} x {fl:.2f} m along x, y")
