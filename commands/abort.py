def run(args, ctx):
    ctx.intent.status = "aborted"
    ctx.intent.stealth = args.get("stealth", False)

    if ctx.master is None:
        print(f"[dry-run] would set LAND mode (stealth={ctx.intent.stealth})")
    else:
        ctx.master.set_mode("LAND")
        print("[FC] LAND mode set.")

    if ctx.bridge is None:
        print("[dry-run] would send UGV CMD_DISARM with estop=1")
    else:
        import v2v_bridge

        ctx.bridge.send_command(cmdSeq=0, cmd=v2v_bridge.CMD_DISARM, estop=1)
