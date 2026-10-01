import time


def run(args, ctx):
    if ctx.master is None:
        print("[dry-run] would send MAV_CMD_COMPONENT_ARM_DISARM (arm)")
    else:
        from pymavlink import mavutil

        ctx.master.mav.command_long_send(
            ctx.master.target_system, ctx.master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0, 1, 0, 0, 0, 0, 0, 0,
        )
        time.sleep(2)  # wait for the ESCs to spin up
        print("[FC] Arm command sent.")
    ctx.intent.armed = True
