"use strict";

const MAX_SAMPLES = 6000;
const PHASES = new Set(["ASCENT","COAST_TO_DEPLOY","DEPLOY","COAST_DOWN","LANDING","LANDED"]);
const NUMBER_FIELDS = ["time", "lat", "lon", "alt", "velocity"];

function websocketURL(location) {
    return (location.protocol === "https:" ? "wss://" : "ws://") + location.host + "/ws";
}

function validTelemetry(data) {
    return Boolean(data && data.type === "telemetry" &&
        NUMBER_FIELDS.every(key => Number.isFinite(data[key])) &&
        PHASES.has(data.phase) && Array.isArray(data.quaternion) &&
        data.quaternion.length === 4 && data.quaternion.every(Number.isFinite));
}

function appendBounded(list, item, max = MAX_SAMPLES) {
    list.push(item);
    if (list.length > max) list.splice(0, list.length - max);
}

function telemetryCSV(samples) {
    return ["time_s,phase,latitude_deg,longitude_deg,altitude_m,speed_m_s",
        ...samples.filter(validTelemetry).map(d =>
            [d.time, d.phase, d.lat, d.lon, d.alt, d.velocity].join(","))].join("\n") + "\n";
}

function initialise() {
    const el = id => document.getElementById(id);
    const form = el("mission-form");
    const start = el("start-btn");
    const stop = el("stop-btn");
    const exportButton = el("export-btn");
    let viewer, rocket, positions = [], samples = [], socket = null;
    let terminal = false;

    function status(message, state = "info") {
        el("status").textContent = message;
        el("status").dataset.state = state;
    }

    function controls(running) {
        start.disabled = running;
        stop.disabled = !running;
        form.querySelectorAll("input").forEach(input => { input.disabled = running; });
    }

    try {
        if (typeof Cesium === "undefined") throw new Error("Globe library unavailable");
        viewer = new Cesium.Viewer("cesiumContainer", {
            baseLayer: false, baseLayerPicker: false, geocoder: false, infoBox: false,
            navigationHelpButton: false, timeline: false, animation: false,
            shouldAnimate: true
        });
        viewer.imageryLayers.addImageryProvider(new Cesium.OpenStreetMapImageryProvider({
            url: "https://tile.openstreetmap.org/"
        }));
        rocket = viewer.entities.add({
            name: "Educational simulation vehicle",
            position: Cesium.Cartesian3.fromDegrees(0, 0, 0),
            cylinder: {length: 70, topRadius: 1.85, bottomRadius: 1.85,
                material: Cesium.Color.WHITE}
        });
        viewer.entities.add({
            name: "Displayed trajectory",
            polyline: {positions: new Cesium.CallbackProperty(() => positions, false),
                width: 3, material: Cesium.Color.CYAN}
        });
        el("map-status").hidden = true;
    } catch (error) {
        el("map-status").textContent = "Globe unavailable. Local telemetry and CSV export still work.";
        viewer = rocket = null;
    }

    form.addEventListener("submit", event => {
        event.preventDefault();
        if (!form.reportValidity() || socket) return;
        const fields = {launch_lat:"l_lat",launch_lon:"l_lon",payload_alt:"p_alt",
            payload_lat:"p_lat",payload_lon:"p_lon",land_lat:"ld_lat",land_lon:"ld_lon"};
        const config = Object.fromEntries(Object.entries(fields).map(([key,id]) =>
            [key,el(id).valueAsNumber]));
        if (!Object.values(config).every(Number.isFinite)) {
            status("Enter finite numerical values.", "error"); return;
        }
        samples = [];
        positions = [];
        terminal = false;
        exportButton.disabled = true;
        el("t-phase").textContent = "STANDBY";
        el("t-time").textContent = "0.0 s";
        el("t-alt").textContent = "0 m";
        el("t-vel").textContent = "0 m/s";
        controls(true);
        status("Connecting to local simulator…");
        let current;
        try {
            current = new WebSocket(websocketURL(window.location));
        } catch (error) {
            controls(false); status("Cannot open connection.", "error"); return;
        }
        socket = current;
        current.onopen = () => {
            if (socket !== current) return;
            current.send(JSON.stringify(config));
            if (viewer && rocket) viewer.trackedEntity = rocket;
        };
        current.onmessage = event => {
            if (socket !== current) return;
            let data;
            try { data = JSON.parse(event.data); }
            catch (_) { status("Invalid server response.", "error"); terminal = true; current.close(); return; }
            if (data && data.type === "status") {
                const running = data.status === "running";
                terminal = !running;
                const failure = !["running","finished","cancelled","limit"].includes(data.status);
                status(String(data.message || data.status), failure ? "error" : "info");
                if (terminal) stop.disabled = true;
                return;
            }
            if (!validTelemetry(data)) {
                status("Invalid telemetry received.", "error"); terminal = true; current.close(); return;
            }
            el("t-phase").textContent = data.phase;
            el("t-time").textContent = data.time.toFixed(1) + " s";
            el("t-alt").textContent = Math.round(data.alt).toLocaleString() + " m";
            el("t-vel").textContent = Math.round(data.velocity).toLocaleString() + " m/s";
            appendBounded(samples, data);
            exportButton.disabled = false;
            if (viewer && rocket) {
                const position = Cesium.Cartesian3.fromDegrees(data.lon,data.lat,data.alt);
                rocket.position = position;
                rocket.orientation = new Cesium.Quaternion(...data.quaternion);
                appendBounded(positions, position);
            }
        };
        current.onerror = () => {
            if (socket !== current) return;
            terminal = true; status("Connection error.", "error"); current.close();
        };
        current.onclose = () => {
            if (socket !== current) return;
            socket = null;
            controls(false);
            if (!terminal) status("Connection closed before a terminal status.", "error");
        };
    });

    stop.addEventListener("click", () => {
        if (!socket) return;
        stop.disabled = true;
        if (socket.readyState === WebSocket.OPEN) {
            status("Stopping simulation…"); socket.send("stop");
        } else {
            terminal = true; status("Connection cancelled."); socket.close();
        }
    });

    exportButton.addEventListener("click", () => {
        if (!samples.length) return;
        const url = URL.createObjectURL(new Blob([telemetryCSV(samples)], {type:"text/csv"}));
        const link = document.createElement("a");
        link.href = url;
        link.download = "p13-displayed-telemetry.csv";
        link.click();
        setTimeout(() => URL.revokeObjectURL(url), 1000);
    });
}

if (typeof module !== "undefined" && module.exports) {
    module.exports = {websocketURL, validTelemetry, appendBounded, telemetryCSV};
} else {
    initialise();
}
