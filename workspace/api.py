"""Loopback administrative API. No simulator import or control."""
import asyncio
import json
import logging
from pathlib import Path
import sqlite3

from fastapi import APIRouter, Depends, FastAPI, HTTPException, Query, Request
from fastapi.responses import FileResponse, JSONResponse
from starlette.concurrency import run_in_threadpool

from .limits import Limits
from .store import Store, Denied, Forbidden, Missing

MAX_BODY = 4096
UI = Path(__file__).with_name("ui")
LOG = logging.getLogger("uvicorn.error")


def token(request):
    values = request.headers.getlist("authorization")
    if len(values) != 1 or not values[0].startswith("Bearer "):
        raise Denied()
    return values[0][7:]


def unique(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError("Duplicate key")
        result[key] = value
    return result


async def payload(request, fields):
    if request.headers.get("content-type","").split(";")[0].strip() != "application/json":
        raise HTTPException(415,"JSON required")
    data = bytearray()
    async for chunk in request.stream():
        if len(data) + len(chunk) > MAX_BODY:
            raise HTTPException(413,"Body too large")
        data.extend(chunk)
    try:
        body = json.loads(data.decode("utf-8"),object_pairs_hook=unique)
    except (ValueError,UnicodeError,RecursionError):
        raise HTTPException(400,"Invalid JSON")
    if not isinstance(body,dict) or set(body) != fields:
        raise HTTPException(400,"Unexpected fields")
    return body


def create_app(store: Store, limits=None):
    app = FastAPI(title="P13 workspace registry", version="0.3.0",
                  docs_url=None, redoc_url=None, openapi_url=None)
    limits = limits or Limits()

    @app.middleware("http")
    async def headers(request, call_next):
        hosts = request.headers.getlist("host")
        origins = request.headers.getlist("origin")
        if (len(hosts) != 1 or hosts[0] not in {"localhost:8001","127.0.0.1:8001","testserver"}
                or (origins and origins != ["http://" + hosts[0]])
                or request.headers.get("sec-fetch-site") == "cross-site"):
            response = JSONResponse({"detail":"Unsupported origin or host"},status_code=403)
        elif len(request.scope["query_string"]) > 256 or len(request.url.path) > 256:
            response = JSONResponse({"detail":"Request too long"},status_code=414)
        else:
            try:
                response = await call_next(request)
            except Exception:
                LOG.error("workspace request failed")
                response = JSONResponse({"detail":"Workspace unavailable"},status_code=503)
        response.headers.update({
            "Cache-Control":"no-store", "X-Content-Type-Options":"nosniff",
            "Referrer-Policy":"same-origin", "X-Frame-Options":"DENY",
            "Content-Security-Policy":"default-src 'none'; script-src 'self'; style-src 'self'; "
                "connect-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'"
        })
        return response

    def error_handler(status, detail):
        async def handler(request, exc):
            if status >= 500:
                LOG.error("workspace storage unavailable")
            return JSONResponse({"detail":detail},status_code=status,
                                headers={"WWW-Authenticate":"Bearer"} if status == 401 else {})
        return handler

    for exc, status, detail in [(Denied,401,"Authentication required"),
                                (Forbidden,403,"Insufficient permissions"),
                                (Missing,404,"Record not found"),
                                (ValueError,400,"Invalid record"),
                                (sqlite3.Error,503,"Workspace unavailable")]:
        app.add_exception_handler(exc,error_handler(status,detail))

    @app.get("/")
    def home():
        return FileResponse(UI / "index.html")

    @app.get("/workspace.css")
    def styles():
        return FileResponse(UI / "workspace.css",media_type="text/css")

    @app.get("/workspace.js")
    def script():
        return FileResponse(UI / "workspace.js",media_type="text/javascript")

    @app.get("/healthz")
    def health():
        return {"status":"alive"}

    @app.get("/readyz")
    def ready():
        if not store.ready():
            raise HTTPException(503,"Workspace unavailable")
        return {"status":"ready"}

    def admit(request: Request):
        actor = store.identity(token(request))
        retry = limits.retry_after(actor)
        if retry:
            raise HTTPException(429,"Retry later",headers={"Retry-After":str(retry)})
        return actor

    api = APIRouter(prefix="/v1",dependencies=[Depends(admit)])

    @api.get("/me")
    def me(actor=Depends(admit)):
        return actor

    @api.get("/records")
    def listing(request: Request, limit: int = Query(100, ge=1, le=100),
                offset: int = Query(0, ge=0, le=100000)):
        return {"records":store.list_records(token(request),limit,offset)}

    @api.post("/records/search")
    async def search(request: Request):
        fields = {"query", "state", "category", "limit", "offset"}
        body = await asyncio.wait_for(payload(request, fields), timeout=5)
        return await run_in_threadpool(store.search, token(request), **body)

    @api.get("/records/{record}")
    def get_record(record: str, request: Request):
        return store.get_record(token(request),record)

    @api.post("/records", status_code=201)
    async def create(request: Request):
        body = await asyncio.wait_for(payload(request,{"title","category"}),timeout=5)
        record = await run_in_threadpool(store.create_record,token(request),body["title"],body["category"])
        return {"id":record}

    @api.post("/records/{record}/archive")
    def archive(record: str, request: Request):
        store.archive_record(token(request),record)
        return {"state":"archived"}

    @api.get("/audit")
    def audit(request: Request):
        return {"events":store.audit(token(request))}

    @api.get("/templates")
    def templates(request: Request):
        return store.templates(token(request))

    @api.put("/templates/{category}")
    async def label(category: str, request: Request):
        body = await asyncio.wait_for(payload(request,{"label"}),timeout=5)
        return await run_in_threadpool(store.set_label,token(request),category,body["label"])

    app.add_exception_handler(asyncio.TimeoutError,error_handler(408,"Request timeout"))
    app.include_router(api)
    return app
