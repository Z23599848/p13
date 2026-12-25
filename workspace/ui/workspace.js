"use strict";
const el = id => document.getElementById(id);
let session, offset = 0, selected;
const size = 12;

function notice(message, error=false) {
  el("status").classList.toggle("error", error);
  el("status").textContent = message;
}

function reset() {
  session?.controller.abort();
  session = selected = null;
  offset = 0;
  for (const id of ["desk","detail","leave","archive","history","template","create"]) el(id).hidden = true;
  for (const id of ["login","create","template"]) el(id).reset();
  for (const id of ["events","records","category","type","name","meta","page"]) el(id).replaceChildren();
  el("heading").textContent = "Record registry";
  el("login").hidden = false;
  notice("Signed out. Enter a member credential to continue.");
  el("credential").focus();
}

async function api(s, path, method="GET", body) {
  const response = await fetch("/v1/" + path, {
    method, cache:"no-store", credentials:"omit", mode:"same-origin", redirect:"error",
    signal:s.controller.signal,
    headers:{Authorization:"Bearer " + s.key, ...(body && {"Content-Type":"application/json"})},
    body:JSON.stringify(body)
  });
  if (!response.ok) throw new Error(String(response.status));
  const data = await response.json();
  if (s !== session) throw new Error("stale");
  return data;
}

async function run(action) {
  const s = session;
  if (!s || s.busy) return;
  s.busy = true;
  el("desk").setAttribute("aria-busy","true");
  try {
    await action(s);
  } catch (error) {
    if (session !== s) return;
    if (!s.user || ["401","403"].includes(error.message)) reset();
    const messages = {"401":"Credential invalid or inactive.", "403":"Permission denied. Sign in again.",
      "400":"Check the fields and try again.", "429":"Request limit reached. Try again in a minute."};
    notice(messages[error.message] || "Could not refresh the workspace. Check the service and retry.",true);
  } finally {
    s.busy = false;
    if (!session || session === s) el("desk").removeAttribute("aria-busy");
  }
}

function item(list, ...children) {
  const row = document.createElement("li");
  row.append(...children);
  el(list).append(row);
}

async function templates(s) {
  const types = await api(s,"templates");
  el("category").replaceChildren();
  el("type").replaceChildren();
  for (const [key, value] of Object.entries(types)) {
    el("category").add(new Option(value.label, key));
    el("type").add(new Option(key.replaceAll("_"," ") + " · v" + value.version, key));
  }
}

async function list(s, start=0) {
  const {records} = await api(s,"records?limit=" + (size+1) + "&offset=" + start);
  offset = start;
  selected = null;
  el("detail").hidden = true;
  el("records").replaceChildren();
  if (!records.length) item("records","No records yet.");
  for (const r of records.slice(0,size)) {
    const button = document.createElement("button");
    button.textContent = r.title;
    button.onclick = () => run(async current => {
      const data = await api(current,"records/" + r.id);
      selected = data.id;
      el("detail").hidden = false;
      el("name").textContent = data.title;
      el("meta").textContent = data.display_label + " · v" + data.template_version + " · " +
        data.state + " · " + data.created_at + " UTC · " + data.id;
      el("archive").hidden = current.user.role !== "admin" || data.state === "archived";
      el("name").focus();
    });
    const info = document.createElement("span");
    info.textContent = r.display_label + " · " + r.state;
    item("records",button,info);
  }
  el("prev").disabled = !start;
  el("next").disabled = records.length <= size || start+size > 100000;
  el("page").textContent = "Page " + (1 + start/size);
  el("listHeading").focus();
}

el("login").onsubmit = event => {
  event.preventDefault();
  if (session) return;
  session = {key:el("credential").value,controller:new AbortController()};
  el("credential").value = "";
  notice("Opening workspace…");
  run(async s => {
    const user = await api(s,"me");
    await templates(s);
    el("heading").textContent = user.tenant_name;
    el("login").hidden = true;
    el("desk").hidden = el("leave").hidden = false;
    el("create").hidden = user.role === "viewer";
    el("template").hidden = el("history").hidden = user.role !== "admin";
    await list(s);
    s.user = user;
    notice("Signed in as " + user.name + " · " + user.role);
  });
};
el("leave").onclick = reset;
window.addEventListener("pagehide",reset);
el("prev").onclick = () => run(s => list(s,offset-size));
el("next").onclick = () => run(s => list(s,offset+size));
el("create").onsubmit = event => {
  event.preventDefault();
  run(async s => {
    await api(s,"records","POST",{title:el("title").value,category:el("category").value});
    el("title").value = "";
    el("events").replaceChildren();
    await list(s);
    notice("Draft created.");
  });
};
el("template").onsubmit = event => {
  event.preventDefault();
  run(async s => {
    await api(s,"templates/" + el("type").value,"PUT",{label:el("label").value});
    el("label").value = "";
    await templates(s);
    notice("Label saved for future records.");
  });
};
el("archive").onclick = () => run(async s => {
  await api(s,"records/" + selected + "/archive","POST");
  el("events").replaceChildren();
  await list(s,offset);
  notice("Record archived.");
});
el("audit").onclick = () => run(async s => {
  const {events} = await api(s,"audit");
  el("events").replaceChildren();
  if (!events.length) item("events","No events yet.");
  for (const e of events) item("events",e.recorded_at + " UTC · " + e.action + " · " + e.record_id + " · member " + e.member_id);
});
