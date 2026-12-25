const {test}=require("node:test");
const assert=require("node:assert/strict");
const {ulog,dataflash}=require("./controller-fixtures.cjs");
const logs=require("../web/controller-logs.js");

test("PX4 ULog converts elapsed microseconds and selects the recorded fields",()=>{
  const {source,records}=logs.parse(ulog());
  assert.equal(source,"PX4");
  assert.deepEqual(records,[{time:0,phase:"Fix 3",altitude:42.125,speed:2},
    {time:0.25,phase:"Fix 3",altitude:43.125,speed:3}]);
});
test("ArduPilot DataFlash applies centimetre scale and uses only GPS instance zero",()=>{
  const result=logs.parse(dataflash());
  assert.equal(result.source,"ArduPilot");
  assert.deepEqual(result.records[1],{time:0.5,phase:"Fix 3",altitude:44.6,speed:2});
  assert.throws(()=>logs.parse(dataflash({instance:1})),/No usable/);
});
test("controller readers reject incomplete GPS frames, unsupported headers and invalid layouts",()=>{
  for (const b of [ulog(),dataflash()]) {
    for(const length of [0,1,7,16,b.length-1]) assert.throws(()=>logs.parse(b.subarray(0,length)));
  }
  const bad=dataflash();
  bad[4]=0;
  assert.throws(()=>logs.parse(bad));
  const unsupported=ulog();
  unsupported[7]=3;
  assert.throws(()=>logs.parse(unsupported));
  assert.throws(()=>logs.parse(Buffer.from("Not a log")));
});
test("GPS filters exclude invalid readings and apply strict resource limits",()=>{
  for (const options of [{speed:NaN},{altitude:Infinity},{fix:2},{valid:0},{stamp:2n**54n}])
    assert.throws(()=>logs.parse(ulog(options)));
  assert.throws(()=>logs.parse(ulog({count:6001})),/6,000/);
  assert.throws(()=>logs.parse(new Uint8Array(logs.MAX_BYTES+1)),/32 MiB/);
});
test("controller CSV bridge rejects mixed sources and out-of-order data",()=>{
  const prefix=logs.header+"\r\nPX4,0,3,10.1,2\r\n";
  assert.equal(logs.converted(prefix+"PX4,500000,3,11.1,2").records[1].time,0.5);
  for(const row of ["ArduPilot,0,3,10,1","PX4,1,3,=cmd,2","PX4,1,3,1,2,extra",
    "PX4,10,3,1,2\nPX4,1,3,1,2"]) assert.throws(()=>logs.converted(prefix+row));
});
