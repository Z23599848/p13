const {test} = require("node:test");
const assert = require("node:assert/strict");
const {parseArchive,pageFor,HEADER,MAX_BYTES,MAX_RECORDS,DEMO} = require("../web/replay.js");
const valid = "0,ASCENT,0,0,10,0";
test("demo is readable and excludes coordinates from display records",()=>{
    const rows=parseArchive(DEMO);
    assert.equal(rows.length,3);
    assert.deepEqual(rows[0],{time:0,phase:"ASCENT",altitude:10,speed:0});
});
test("export line endings and UTF-8 BOM are accepted",()=>{
    assert.equal(parseArchive("\uFEFF"+HEADER+"\r\n"+valid+"\r\n").length,1);
});
test("numeric exponents and negative recorded values preserve their meaning",()=>{
    assert.deepEqual(parseArchive(HEADER+"\n1e1,ASCENT,0,0,-2.5e2,0\n")[0],
        {time:10,phase:"ASCENT",altitude:-250,speed:0});
});
test("malformed headers and row shapes are rejected",()=>{
    for(const s of ["",HEADER,HEADER+"\n",HEADER+"\n"+valid+",extra",HEADER+"\n0,ASCENT,0",HEADER+"\n"+valid+"\n\n"])
        assert.throws(()=>parseArchive(s));
});
test("injection, blank, nonfinite and ambiguous numeric values are rejected",()=>{
    for(const v of ["=1+1","NaN","Infinity","1e999","", " 1","0x10", "1;2", "<script>"])
        assert.throws(()=>parseArchive(HEADER+"\n0,ASCENT,0,0,"+v+",0"));
    assert.throws(()=>parseArchive(HEADER+"\n0,=HYPERLINK,0,0,1,0"));
});
test("time order and negative time are rejected",()=>{
    assert.throws(()=>parseArchive(HEADER+"\n1,ASCENT,0,0,1,0\n"+valid));
    assert.throws(()=>parseArchive(HEADER+"\n-1,ASCENT,0,0,1,0"));
    assert.equal(parseArchive(HEADER+"\n"+valid+"\n"+valid).length,2);
});
test("file byte and row limits are enforced",()=>{
    assert.throws(()=>parseArchive("x".repeat(MAX_BYTES+1)));
    assert.throws(()=>parseArchive(HEADER+"\n"+(valid+"\n").repeat(MAX_RECORDS+1)));
    assert.equal(parseArchive(HEADER+"\n"+(valid+"\n").repeat(MAX_RECORDS)).length,MAX_RECORDS);
});
test("pagination is bounded including empty and out-of-range requests",()=>{
    const rows=Array.from({length:101},(_,i)=>i);
    assert.equal(pageFor(rows,0).rows.length,50);
    assert.deepEqual(pageFor(rows,99).rows,[100]);
    assert.equal(pageFor(rows,-1).current,0);
    assert.equal(pageFor(rows,NaN).current,0);
    assert.deepEqual(pageFor([],10),{total:0,current:0,start:0,rows:[]});
});

test("the existing dashboard exporter interoperates with the archive",()=>{
    const {telemetryCSV}=require("../web/app.js");
    const sample={type:"telemetry",phase:"ASCENT",time:0.1,lat:0,lon:0,alt:35,velocity:1,quaternion:[0,0,0,1]};
    assert.deepEqual(parseArchive(telemetryCSV([sample])),[{time:0.1,phase:"ASCENT",altitude:35,speed:1}]);
});

test("sample jump accepts only bounded original record numbers",()=>{
    const {sampleIndex}=require("../web/replay.js");
    assert.equal(sampleIndex("1",6000),0);
    assert.equal(sampleIndex("6000",6000),5999);
    for(const value of ["0","01","-1","1.5","1e2","", " 1", "6001","99999999999999999999",null,1])
        assert.equal(sampleIndex(value,6000),null);
    assert.equal(sampleIndex("1",0),null);
});
test("file size display is bounded and deterministic",()=>{
    const {formatBytes}=require("../web/replay.js");
    assert.equal(formatBytes(0),"0 B");
    assert.equal(formatBytes(1024),"1.0 KiB");
    assert.equal(formatBytes(1048576),"1024.0 KiB");
    for(const value of [-1,null,Infinity,NaN,1.2,"10"])
        assert.equal(formatBytes(value),"—");
});
