"""Local operator CLI. Provisioning never uses the legacy simulation service."""
import argparse
import json
from pathlib import Path
from .store import Store, Missing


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
    revoke = sub.add_parser("revoke")
    revoke.add_argument("tenant")
    revoke.add_argument("member")
    sub.add_parser("serve")
    args = parser.parse_args()
    store = Store(args.db)
    try:
        if args.cmd == "init":
            store.initialise()
        elif args.cmd == "tenant":
            print(store.create_tenant(args.name))
        elif args.cmd == "member":
            member_id, token = store.provision(args.tenant,args.name,args.role)
            # One-time display to the local operator. Do not log or redirect
            # into a repository, shared transcript or automation output.
            print(json.dumps({"member":member_id,"token":token}))
        elif args.cmd == "revoke":
            store.revoke(args.tenant,args.member)
        else:
            from .api import create_app
            import uvicorn
            if not args.db.is_file() or args.db.is_symlink() or args.db.stat().st_mode & 0o077:
                parser.error("Initialise a private database first")
            uvicorn.run(create_app(store),host="127.0.0.1",port=8001,access_log=False)
    except (ValueError,Missing) as exc:
        parser.error(str(exc) or "Unknown tenant or member")


if __name__ == "__main__":
    main()
