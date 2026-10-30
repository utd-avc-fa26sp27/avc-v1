from . import abort, arm, avoid_region, location_hint, retrieve, route_constraint, set_field

COMMANDS = {
    "arm": arm.run,
    "abort": abort.run,
    "retrieve": retrieve.run,
    "avoid_region": avoid_region.run,
    "location_hint": location_hint.run,
    "set_field": set_field.run,
    "route_constraint": route_constraint.run,
}
