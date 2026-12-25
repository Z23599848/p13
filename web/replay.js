"use strict";
const HEADER = "time_s,phase,latitude_deg,longitude_deg,altitude_m,speed_m_s";
const MAX_BYTES = 1024 * 1024;
const MAX_RECORDS = 6000;
const PAGE_SIZE = 50;
const PHASES = new Set(["ASCENT","COAST_TO_DEPLOY","DEPLOY","COAST_DOWN","LANDING","LANDED"]);
const DECIMAL = /^-?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?$/;
const DEMO = HEADER + "\n0,ASCENT,0,0,10,0\n1,ASCENT,0,0,11,1\n2,ASCENT,0,0,12,1\n";

function parseArchive(text) {
    if (typeof text !== "string" || new TextEncoder().encode(text).length > MAX_BYTES)
        throw new Error("Recording exceeds the supported size.");
    const lines = text.replace(/^\uFEFF/, "").split(/\r?\n/);
    if (lines[lines.length - 1] === "") lines.pop();
    if (lines.shift() !== HEADER) throw new Error("Unsupported CSV header. Use a p13 dashboard export.");
    if (!lines.length || lines.length > MAX_RECORDS) throw new Error("Recording must contain 1–6,000 samples.");
    let previous = -Infinity;
    return lines.map((line, i) => {
        const cells = line.split(",");
        const fail = () => { throw new Error("Invalid record at CSV row " + (i + 2) + "."); };
        if (cells.length !== 6 || !PHASES.has(cells[1])) fail();
        const numbers = [0,2,3,4,5].map(k => {
            if (!DECIMAL.test(cells[k])) fail();
            const value = Number(cells[k]);
            if (!Number.isFinite(value)) fail();
            return value;
        });
        if (numbers[0] < 0 || numbers[0] < previous) fail();
        previous = numbers[0];
        return Object.freeze({time: numbers[0], phase: cells[1], altitude: numbers[3], speed: numbers[4]});
    });
}
function pageFor(records, index) {
    const total = Math.ceil(records.length / PAGE_SIZE);
    const current = total ? Math.max(0, Math.min(total - 1, Number.isInteger(index) ? index : 0)) : 0;
    const start = current * PAGE_SIZE;
    return {total, current, start, rows: records.slice(start, start + PAGE_SIZE)};
}
function initialise() {
    const el = id => document.getElementById(id);
    let records = [], index = 0, generation = 0;
    function notice(text, state="info") {
        el("notice").textContent = text;
        el("notice").dataset.state = state;
    }
    function render() {
        const page = pageFor(records, index);
        index = page.current;
        const rows = document.createDocumentFragment();
        for (const [i, sample] of page.rows.entries()) {
            const tr = document.createElement("tr");
            for (const value of [page.start+i+1,sample.time,sample.phase,sample.altitude,sample.speed]) {
                const td = document.createElement("td");
                td.textContent = String(value);
                tr.append(td);
            }
            rows.append(tr);
        }
        el("rows").replaceChildren(rows);
        el("summary").textContent = records.length + " records";
        el("page").textContent = "Page " + (page.total ? index+1 : 0) + " of " + page.total;
        el("previous").disabled = index === 0;
        el("next").disabled = !page.total || index >= page.total-1;
    }
    function load(text, label) {
        try {
            records = parseArchive(text);
            index = 0;
            notice(label + ": validated CSV structure; physical accuracy is not established.");
        } catch (error) {
            records = []; index = 0;
            notice(error instanceof Error ? error.message : "Invalid recording.", "error");
        }
        render();
    }
    el("file").addEventListener("change", async () => {
        const ticket = ++generation;
        const file = el("file").files[0];
        records = []; index = 0; render();
        if (!file) { notice("No recording loaded."); return; }
        if (file.size > MAX_BYTES) { notice("Recording exceeds the supported size.", "error"); return; }
        notice("Reading local recording…");
        try {
            const text = new TextDecoder("utf-8",{fatal:true}).decode(await file.arrayBuffer());
            if (ticket === generation) load(text, "Local file");
        } catch (_) {
            if (ticket === generation) notice("Unable to read a valid UTF-8 recording.", "error");
        }
    });
    el("demo").addEventListener("click", () => {
        ++generation; el("file").value = ""; load(DEMO, "Synthetic demo");
    });
    el("clear").addEventListener("click", () => {
        ++generation; el("file").value = ""; records=[]; index=0; render(); notice("No recording loaded.");
    });
    el("previous").addEventListener("click", () => { index--; render(); });
    el("next").addEventListener("click", () => { index++; render(); });
    render();
}
if (typeof module !== "undefined" && module.exports) module.exports = {parseArchive,pageFor,HEADER,MAX_BYTES,MAX_RECORDS,PAGE_SIZE,DEMO};
else document.addEventListener("DOMContentLoaded", initialise);
