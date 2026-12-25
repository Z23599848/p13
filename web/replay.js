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
function sampleIndex(value, count) {
    if (typeof value !== "string" || !/^[1-9][0-9]*$/.test(value)) return null;
    const n = Number(value);
    return Number.isSafeInteger(n) && n <= count ? n - 1 : null;
}
function formatBytes(bytes) {
    if (!Number.isSafeInteger(bytes) || bytes < 0) return "—";
    if (bytes < 1024) return bytes + " B";
    return (bytes / 1024).toFixed(1) + " KiB";
}
function initialise() {
    const el = id => document.getElementById(id);
    let records = [], index = 0, generation = 0, selected = null;
    let source = "None", bytes = null, quality = "Awaiting data";
    function notice(text, state="info") {
        el("notice").textContent = text;
        el("notice").dataset.state = state;
    }
    function inspect() {
        const sample = selected === null ? null : records[selected];
        el("selection").textContent = sample ? "Original record " + (selected + 1) + " of " + records.length : "No sample selected.";
        for (const [id,value] of [
            ["detail-index",sample ? selected+1 : "—"],
            ["detail-time",sample ? sample.time : "—"],
            ["detail-phase",sample ? sample.phase : "—"],
            ["detail-alt",sample ? sample.altitude : "—"],
            ["detail-speed",sample ? sample.speed : "—"]
        ]) el(id).textContent = String(value);
        for (const button of el("rows").querySelectorAll("button[data-sample]")) {
            const active = Number(button.dataset.sample) === selected;
            button.setAttribute("aria-pressed", String(active));
            button.closest("tr").dataset.selected = String(active);
        }
    }
    function render() {
        const page = pageFor(records, index);
        index = page.current;
        const rows = document.createDocumentFragment();
        for (const [i, sample] of page.rows.entries()) {
            const tr = document.createElement("tr");
            const number = page.start + i;
            const cell = document.createElement("td");
            const button = document.createElement("button");
            button.type = "button";
            button.className = "sample-button";
            button.dataset.sample = String(number);
            button.textContent = String(number+1);
            button.setAttribute("aria-label", "Inspect sample " + (number+1));
            cell.append(button); tr.append(cell);
            for (const value of [sample.time,sample.phase,sample.altitude,sample.speed]) {
                const td = document.createElement("td");
                td.textContent = String(value); tr.append(td);
            }
            rows.append(tr);
        }
        el("rows").replaceChildren(rows);
        el("empty").hidden = records.length !== 0;
        el("summary").textContent = records.length + " records";
        el("count").textContent = String(records.length);
        el("bytes").textContent = formatBytes(bytes);
        el("source").textContent = source;
        el("quality").textContent = quality;
        el("page").textContent = "Page " + (page.total ? index+1 : 0) + " of " + page.total;
        el("previous").disabled = index === 0;
        el("next").disabled = !page.total || index >= page.total-1;
        el("jump").disabled = !records.length;
        el("go").disabled = !records.length;
        el("jump").max = String(records.length);
        inspect();
    }
    function reset() {
        records=[]; index=0; selected=null; bytes=null; source="None"; quality="Awaiting data";
        el("jump").value = "";
    }
    function load(text, label, size) {
        reset();
        source = label; bytes = size;
        try {
            records = parseArchive(text);
            quality = "Format valid";
            notice(label + ": CSV structure accepted. Physical accuracy is not established.", "valid");
        } catch (error) {
            quality = "Rejected";
            notice(error instanceof Error ? error.message : "Invalid recording.", "error");
        }
        render();
    }
    el("file").addEventListener("change", async () => {
        const ticket = ++generation;
        const file = el("file").files[0];
        reset(); render();
        if (!file) { notice("No recording loaded."); return; }
        source = "Local file"; bytes = file.size;
        if (file.size > MAX_BYTES) {
            quality = "Rejected"; render();
            notice("Recording exceeds the supported size.", "error"); return;
        }
        quality = "Reading"; render(); notice("Reading local recording…");
        try {
            const text = new TextDecoder("utf-8",{fatal:true}).decode(await file.arrayBuffer());
            if (ticket === generation) load(text, "Local file", file.size);
        } catch (_) {
            if (ticket === generation) {
                quality = "Rejected"; render(); notice("Unable to read a valid UTF-8 recording.", "error");
            }
        }
    });
    el("demo").addEventListener("click", () => {
        ++generation; el("file").value = "";
        load(DEMO, "Synthetic demo", new TextEncoder().encode(DEMO).length);
    });
    el("clear").addEventListener("click", () => {
        ++generation; el("file").value = ""; reset(); render(); notice("No recording loaded.");
    });
    el("rows").addEventListener("click", event => {
        const button = event.target.closest("button[data-sample]");
        if (!button || !el("rows").contains(button)) return;
        const n = Number(button.dataset.sample);
        if (Number.isInteger(n) && n >= 0 && n < records.length) {
            selected = n; el("jump").value = String(n+1); inspect();
        }
    });
    function jump() {
        const n = sampleIndex(el("jump").value, records.length);
        if (n === null) { notice("Enter a whole sample number between 1 and " + records.length + ".", "error"); return; }
        selected=n; index=Math.floor(n/PAGE_SIZE); render();
        notice("Showing original record " + (n+1) + ".", "valid");
        const button=el("rows").querySelector('button[data-sample="' + n + '"]');
        if (button) button.focus();
    }
    el("go").addEventListener("click", jump);
    el("jump").addEventListener("keydown", event => {
        if (event.key === "Enter") { event.preventDefault(); jump(); }
    });
    el("compact").addEventListener("change", () => {
        el("record-table").dataset.compact = String(el("compact").checked);
    });
    el("theme").addEventListener("click", () => {
        const light = document.documentElement.dataset.theme !== "light";
        document.documentElement.dataset.theme = light ? "light" : "dark";
        el("theme").textContent = light ? "Dark theme" : "Light theme";
        el("theme").setAttribute("aria-pressed", String(light));
    });
    el("previous").addEventListener("click", () => { index--; render(); });
    el("next").addEventListener("click", () => { index++; render(); });
    render();
}
if (typeof module !== "undefined" && module.exports) module.exports = {parseArchive,pageFor,sampleIndex,formatBytes,HEADER,MAX_BYTES,MAX_RECORDS,PAGE_SIZE,DEMO};
else document.addEventListener("DOMContentLoaded", initialise);
