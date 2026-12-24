const {test} = require("node:test");
const assert = require("node:assert/strict");
const {websocketURL, validTelemetry, appendBounded, telemetryCSV} = require("../web/app.js");
const sample = {type:"telemetry", time:0.1, phase:"ASCENT", lat:0, lon:0, alt:35, velocity:1, quaternion:[0,0,0,1]};
test("secure websocket scheme", () => {
    assert.equal(websocketURL({protocol:"https:",host:"localhost:8000"}),"wss://localhost:8000/ws");
    assert.equal(websocketURL({protocol:"http:",host:"localhost:8000"}),"ws://localhost:8000/ws");
});
test("reject malformed or non-finite telemetry", () => {
    assert.equal(validTelemetry(sample),true);
    assert.equal(validTelemetry({...sample,alt:Infinity}),false);
    assert.equal(validTelemetry({...sample,phase:"=malicious"}),false);
    assert.equal(validTelemetry({...sample,quaternion:[0]}),false);
    assert.equal(validTelemetry(null),false);
});
test("bounded rolling history", () => {
    const a=[]; for(let i=0;i<10;i++) appendBounded(a,i,3);
    assert.deepEqual(a,[7,8,9]);
});
test("CSV contains only validated numeric fields and fixed phases", () => {
    const output=telemetryCSV([sample,{...sample,phase:"=bad"}]);
    assert.equal(output.split("\n").length,3);
    assert.match(output,/0.1,ASCENT,0,0,35,1/);
    assert.doesNotMatch(output,/=bad/);
});
