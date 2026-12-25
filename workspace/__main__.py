"""Local operator CLI. Provisioning never uses the legacy simulation service."""
import argparse
import json
from pathlib import Path
from .store import DEFAULT_HOURS, Store, Missing, Forbidden


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--db", type=Path, required=True)
    sub = parser.add_subparsers(dest="cmd", required=True)
    sub.add_parser("init")
    tenant = sub.add_parser("tenant")
    tenant.add_argument("name")
    member = sub.add_parser("member")
    member.add_argument("tenant")
    member.add_argument("name")
    member.add_argument("role",choices=["viewer","editor","admin"])
    rotate = sub.add_parser("rotate", help="Replace an active or expired member credential")
    rotate.add_argument("tenant")
    rotate.add_argument("member")
    for command in (member, rotate):
        command.add_argument("--hours", type=int, default=DEFAULT_HOURS,
                             help="Credential lifetime in hours (1-168, default 8)")
    revoke = sub.add_parser("revoke")
    revoke.add_argument("tenant")
    revoke.add_argument("member")
    settings = sub.add_parser("configure")
    settings.add_argument("tenant")
    settings.add_argument("setting", choices=["name","state"])
    settings.add_argument("value")
    role = sub.add_parser("role")
    role.add_argument("tenant")
    role.add_argument("member")
    role.add_argument("role", choices=["viewer","editor","admin"])
    sub.add_parser("history").add_argument("tenant")
    sub.add_parser("serve")
    args = parser.parse_args()
    store = Store(args.db)
    try:
        if args.cmd == "init":
            store.initialise()
        elif not args.db.is_file() or args.db.is_symlink() or args.db.stat().st_mode & 0o077 or not store.ready():
            parser.error("Initialise or upgrade a private database first")
        elif args.cmd == "configure":
            store.configure(args.tenant,args.setting,args.value)
        elif args.cmd == "role":
            store.set_role(args.tenant,args.member,args.role)
        elif args.cmd == "history":
            print(json.dumps(store.history(args.tenant)))
        elif args.cmd == "tenant":
            print(store.create_tenant(args.name))
        elif args.cmd in ("member", "rotate"):
            if args.cmd == "rotate":
                member_id = args.member
                token = store.rotate(args.tenant, member_id, args.hours)
            else:
                member_id, token = store.provision(args.tenant,args.name,args.role,args.hours)
            # One-time display to the local operator. Do not log or redirect
            # into a repository, shared transcript or automation output.
            print(json.dumps({"member":member_id,"token":token}))
        elif args.cmd == "revoke":
            store.revoke(args.tenant,args.member)
        else:
            from .api import create_app
            import uvicorn
            uvicorn.run(create_app(store),host="127.0.0.1",port=8001,access_log=False,
                        limit_concurrency=32,timeout_keep_alive=5,server_header=False)
    except (ValueError,Missing,Forbidden) as exc:
        parser.error(str(exc) or "Unknown tenant or member")


if __name__ == "__main__":
    main()
