"""Separate local API for administrative records. No simulator import or control."""
import json
import sqlite3
from fastapi import FastAPI, Request, HTTPException, Query
from fastapi.responses import JSONResponse
from .store import Store, Denied, Forbidden, Missing

MAX_BODY = 4096


def create_app(store: Store):
    app = FastAPI(title="P13 workspace registry", version="0.1.0",
                  docs_url=None, redoc_url=None, openapi_url=None)

    @app.middleware("http")
    async def headers(request, call_next):
        # No browser cross-origin clients are supported in this local API.
        if request.headers.get("origin") or request.headers.get("host") not in {
            "localhost:8001", "127.0.0.1:8001", "testserver"
        }:
            response = JSONResponse({"detail": "Unsupported origin or host"}, status_code=403)
        else:
            response = await call_next(request)
        response.headers["Cache-Control"] = "no-store"
        response.headers["X-Content-Type-Options"] = "nosniff"
        response.headers["Referrer-Policy"] = "no-referrer"
        return response

    def error_handler(status, detail):
        async def handler(request, exc):
            return JSONResponse({"detail": detail}, status_code=status,
                                headers={"WWW-Authenticate": "Bearer"} if status == 401 else {})
        return handler

    for exc, status, detail in [(Denied,401,"Authentication required"),
                                (Forbidden,403,"Insufficient permissions"),
                                (Missing,404,"Record not found"),
                                (ValueError,400,"Invalid record"),
                                (sqlite3.OperationalError,503,"Workspace unavailable")]:
        app.add_exception_handler(exc,error_handler(status,detail))

    def token(request):
        values = request.headers.getlist("authorization")
        if len(values) != 1 or not values[0].startswith("Bearer "):
            raise Denied()
        return values[0][7:]

    @app.get("/v1/me")
    def me(request: Request):
        return store.identity(token(request))

    @app.get("/v1/records")
    def listing(request: Request, limit: int = Query(100, ge=1, le=100),
                offset: int = Query(0, ge=0, le=100000)):
        return {"records":store.list_records(token(request),limit,offset)}

    @app.get("/v1/records/{record}")
    def get_record(record: str, request: Request):
        return store.get_record(token(request),record)

    @app.post("/v1/records", status_code=201)
    async def create(request: Request):
        credential = token(request)
        if request.headers.get("content-type","").split(";")[0].strip() != "application/json":
            raise HTTPException(415,"JSON required")
        data = bytearray()
        async for chunk in request.stream():
            if len(data)+len(chunk)>MAX_BODY:
                raise HTTPException(413,"Body too large")
            data.extend(chunk)
        def unique(pairs):
            result = {}
            for key, value in pairs:
                if key in result:
                    raise ValueError("Duplicate key")
                result[key] = value
            return result
        try:
            body = json.loads(data.decode("utf-8"),object_pairs_hook=unique)
        except (ValueError,UnicodeError,RecursionError):
            raise HTTPException(400,"Invalid JSON")
        if not isinstance(body,dict) or set(body)!={"title","category"}:
            raise HTTPException(400,"Expected title and category only")
        return {"id":store.create_record(credential,body["title"],body["category"])}

    @app.post("/v1/records/{record}/archive")
    def archive(record: str, request: Request):
        store.archive_record(token(request),record)
        return {"state":"archived"}

    @app.get("/v1/audit")
    def audit(request: Request):
        return {"events":store.audit(token(request))}

    return app
