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
    let reference = null, warning = "";
    const svgNS = "http://www.w3.org/2000/svg";
    function mark(parent, tag, attrs, text) {
        const node = document.createElementNS(svgNS,tag);
        for (const [name,value] of Object.entries(attrs)) node.setAttribute(name,String(value));
        if (text !== undefined) node.textContent = text;
        parent.append(node);
        return node;
    }
    function compact(n) {
        return Math.abs(n) >= 10000 || (n && Math.abs(n)<0.01) ? n.toExponential(1) : String(+n.toFixed(3));
    }
    function plot() {
        const traces = [];
        if (reference) traces.push({...reference,kind:"reference"});
        if (records.length && records !== reference?.records) traces.push({records,source,kind:"active",warning});
        el("pin").disabled = !records.length || records === reference?.records;
        el("unpin").hidden = !reference;
        el("plots").hidden = el("basis").hidden = !traces.length;
        el("legend").replaceChildren();
        let span = 0;
        for (const trace of traces) {
            const samples = trace.records;
            const duration = samples.at(-1).time - samples[0].time;
            span = Math.max(span,duration);
            const line = document.createElement("p");
            line.className = trace.kind;
            line.textContent = (trace.kind==="reference" ? "Reference" : "Active") +
                " / " + trace.source + " / " + samples.length + " samples / " + compact(duration) + " s" +
                (trace.warning ? " / " + trace.warning : "");
            el("legend").append(line);
        }
        for (const key of ["altitude","speed"]) {
            const svg = el(key);
            svg.replaceChildren();
            if (!traces.length) {
                svg.removeAttribute("aria-label");
                continue;
            }
            let low=Infinity, high=-Infinity;
            for (const t of traces) for (const row of t.records) {
                low=Math.min(low,row[key]); high=Math.max(high,row[key]);
            }
            // Scale before subtraction to avoid overflow for extreme finite CSV values.
            const scale=Math.max(Math.abs(low),Math.abs(high),1);
            const range=high/scale-low/scale;
            const y=v=>range ? 119-100*(v/scale-low/scale)/range : 69;
            const x=t=>72+(span ? t/span*376 : 0);
            for (const n of new Set([high,low])) {
                mark(svg,"line",{x1:72,y1:y(n),x2:448,y2:y(n)});
                mark(svg,"text",{x:65,y:y(n)+5,"text-anchor":"end"},compact(n));
            }
            mark(svg,"text",{x:72,y:145},"0 s");
            if (span) mark(svg,"text",{x:448,y:145,"text-anchor":"end"},compact(span)+" s");
            for (const t of traces) {
                const rows=t.records;
                const pos=r=>[x(r.time-rows[0].time),y(r[key])];
                const points=rows.map(r=>pos(r).map(v=>v.toFixed(2)).join(",")).join(" ");
                mark(svg,"polyline",{points,class:t.kind});
                if (rows.length === 1 || (t.records===records && selected !== null)) {
                    const [cx,cy]=pos(rows[t.records===records ? selected ?? 0 : 0]);
                    mark(svg,"circle",{cx,cy,r:4});
                }
            }
            svg.setAttribute("aria-label",key+" from "+compact(low)+" to "+compact(high)+
                (key==="speed" ? " metres per second" : " metres") + " over " + compact(span)+" seconds");
        }
    }
    function notice(text, state="info") {
        el("notice").textContent = text;
        el("notice").dataset.state = state;
    }
    function inspect() {
        plot();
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
        warning=""; records=[]; index=0; selected=null; bytes=null; source="None"; quality="Awaiting data";
        el("jump").value = "";
    }
    function load(input, label, size) {
        reset();
        source = label; bytes = size;
        try {
            const binary = input instanceof Uint8Array;
            if (binary || input.startsWith(ControllerLogs.header)) {
                const log = binary ? ControllerLogs.parse(input) : ControllerLogs.converted(input);
                records = log.records;
                source = log.source + (binary ? "" : " CSV");
                warning = [log.skipped ? log.skipped + " GPS samples excluded." : "",log.warning].filter(Boolean).join(" ");
                quality = warning ? "With exclusions" : "GPS decoded";
                notice(source + " / elapsed time from first usable GPS record. " + warning,"valid");
            } else {
                records = parseArchive(input);
                quality = "Format valid";
                notice(label + ": CSV structure accepted. Physical accuracy is not established.", "valid");
            }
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
        const binary = /\.(ulg|bin)$/i.test(file.name);
        if (file.size > (binary ? ControllerLogs.MAX_BYTES : MAX_BYTES)) {
            quality = "Rejected"; render();
            notice("Recording exceeds the supported size.", "error"); return;
        }
        quality = "Reading"; render(); notice("Reading local recording…");
        try {
            const buffer = await file.arrayBuffer();
            if (ticket !== generation) return;
            const input = binary ? new Uint8Array(buffer) : new TextDecoder("utf-8",{fatal:true}).decode(buffer);
            load(input, "P13 CSV", file.size);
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
    el("examples").addEventListener("click", () => {
        ++generation;
        el("file").value = "";
        reset();
        const example = (name,offset) => {
            const rows = Array.from({length:61},(_,i) => {
                const alt = 90 + offset + 3*Math.sin(i/7) + 0.4*Math.cos(i/2+offset);
                const speed = 2.5 + Math.sin(i/4+offset) + 0.25*Math.sin(i/2);
                return [name,i*500000,3,alt.toFixed(2),speed.toFixed(2)].join(",");
            });
            return ControllerLogs.converted([ControllerLogs.header,...rows].join("\n")).records;
        };
        reference = {records:example("PX4",0),source:"PX4 example",warning:""};
        records = example("ArduPilot",1);
        source = "ArduPilot example";
        quality = "Synthetic";
        notice("Synthetic comparison only. These values are examples, not recorded flights.","info");
        render();
    });
    el("pin").addEventListener("click", () => {
        if (!records.length) return;
        reference = {records,source,warning};
        el("file").value = "";
        plot();
        notice("Reference set. Open a second recording to compare.","valid");
    });
    el("unpin").addEventListener("click", () => {
        reference = null;
        plot();
        notice("Reference removed.");
    });
    el("clear").addEventListener("click", () => {
        ++generation; reference=null; el("file").value = ""; reset(); render(); notice("No recording loaded.");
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
