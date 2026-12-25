"use strict";
// Browser-only readers for two recorded GPS streams. No connection or command API.
const ControllerLogs = (() => {
  const MAX_BYTES = 32 * 1024 * 1024;
  const MAX_ROWS = 6000;
  const MAX_FRAMES = 1000000;
  const decoder = new TextDecoder("utf-8", {fatal:true});
  const ULOG = [85,76,111,103,1,18,53];
  const header = "source,elapsed_us,fix,altitude_m,speed_m_s";
  const requireLog = (ok, message="Invalid or incomplete controller recording.") => {
    if (!ok) throw new Error(message);
  };

  function stream(source) {
    let start, previous, skipped = 0;
    const records = [];
    return {
      add(us, fix, altitude, speed, velocityValid=true) {
        requireLog(Number.isSafeInteger(us) && us >= 0 && (previous === undefined || us >= previous),
          "Controller timestamps are invalid or out of order.");
        previous = us;
        requireLog(Number.isInteger(fix) && fix >= 0 && fix <= 255);
        if (fix < 3 || !velocityValid || !Number.isFinite(altitude) || !Number.isFinite(speed) || speed < 0) {
          skipped++;
          return;
        }
        requireLog(records.length < MAX_ROWS, "More than 6,000 usable GPS samples. Choose a shorter log.");
        if (start === undefined) start = us;
        records.push({time:(us-start)/1e6,phase:"Fix " + fix,altitude,speed});
      },
      finish(warning="") {
        requireLog(records.length, "No usable primary GPS samples. Check the recorded topic, fix and speed.");
        return {source,records,skipped,warning};
      }
    };
  }

  function ascii(bytes, start, size) {
    requireLog(size > 0 && size <= 4096 && start+size <= bytes.length);
    const value = decoder.decode(bytes.subarray(start,start+size)).split("\0",1)[0];
    requireLog(/^[ -~]+$/.test(value));
    return value;
  }

  function pxLayout(format) {
    const widths = new Map(Object.entries({int8_t:1,uint8_t:1,bool:1,char:1,int16_t:2,uint16_t:2,
      int32_t:4,uint32_t:4,float:4,int64_t:8,uint64_t:8,double:8}));
    const fields = new Map();
    let length = 0, required = 0;
    for (const entry of format.split(";")) {
      if (!entry) continue;
      const match = /^(\w+)(?:\[(\d{1,5})\])? (\w+)$/.exec(entry);
      requireLog(match && widths.has(match[1]) && !fields.has(match[3]),"Unsupported ULog GPS layout.");
      const [,type,count,name] = match;
      const n = Number(count || 1);
      requireLog(n > 0);
      fields.set(name,{type:count ? "array" : type,offset:length});
      length += widths.get(type)*n;
      requireLog(length <= 65535);
      if (!name.startsWith("_padding")) required = length;
    }
    function at(name, type) {
      const field = fields.get(name);
      requireLog(field && field.type === type,"Unsupported ULog GPS field: " + name);
      return field.offset;
    }
    const time = at("timestamp","uint64_t"), fix = at("fix_type","uint8_t");
    const speed = at("vel_m_s","float"), valid = at("vel_ned_valid","bool");
    const metric = fields.has("altitude_msl_m");
    const alt = metric ? at("altitude_msl_m","double") : at("alt","int32_t");
    return (view,p,len,out) => {
      requireLog(len >= required && len <= length);
      out.add(Number(view.getBigUint64(p+time,true)),view.getUint8(p+fix),
        metric ? view.getFloat64(p+alt,true) : view.getInt32(p+alt,true)/1000,
        view.getFloat32(p+speed,true),view.getUint8(p+valid) === 1);
    };
  }

  function px4(bytes, view) {
    requireLog(bytes.length >= 16 && bytes[7] <= 1,"Unsupported ULog header or version.");
    const formats = new Map(), ids = new Map(), streams = new Map();
    const topics = ["vehicle_gps_position","sensor_gps"];
    let frames = 0;
    for (let pos=16; pos<bytes.length;) {
      requireLog(++frames <= MAX_FRAMES && pos+3 <= bytes.length);
      const length = view.getUint16(pos,true), type=bytes[pos+2];
      const p = pos+3;
      pos = p+length;
      requireLog(pos <= bytes.length);
      if (type === 66) {
        requireLog(length >= 40 && !bytes.subarray(p+8,p+16).some(Boolean),
          "Appended or incompatible ULog data is unsupported.");
      } else if (type === 70) {
        const prefix = decoder.decode(bytes.subarray(p,Math.min(p+24,pos)));
        const topic = topics.find(t=>prefix.startsWith(t+":"));
        if (topic) {
          requireLog(!formats.has(topic));
          formats.set(topic,ascii(bytes,p,length).slice(topic.length+1));
        }
      } else if (type === 65) {
        requireLog(length >= 4);
        const id=view.getUint16(p+1,true);
        const topic=ascii(bytes,p+3,length-3);
        requireLog(!ids.has(id));
        if (bytes[p] === 0 && topics.includes(topic)) {
          requireLog(formats.has(topic));
          if (!streams.has(topic)) streams.set(topic,stream("PX4"));
          ids.set(id,{parse:pxLayout(formats.get(topic)),out:streams.get(topic)});
        } else ids.set(id,null);
      } else if (type === 82) {
        requireLog(length === 2);
        ids.delete(view.getUint16(p,true));
      } else if (type === 68) {
        requireLog(length >= 2);
        const target = ids.get(view.getUint16(p,true));
        if (target) target.parse(view,p+2,length-2,target.out);
      }
    }
    const primary = streams.get(topics[0]) || streams.get(topics[1]);
    requireLog(primary,"Missing primary vehicle_gps_position or sensor_gps topic.");
    return primary.finish();
  }

  function apLayout(format, columns, length) {
    const widths = {a:64,b:1,B:1,g:2,h:2,H:2,i:4,I:4,f:4,n:4,N:16,Z:64,
      c:2,C:2,e:4,E:4,L:4,d:8,M:1,q:8,Q:8};
    const fields = new Map();
    const names = columns.split(",");
    requireLog(names.length === format.length);
    let position = 3;
    for (const [i,name] of names.entries()) {
      const code = format[i];
      requireLog(widths[code] && name && !fields.has(name));
      fields.set(name,{code,position});
      position += widths[code];
    }
    requireLog(position === length);
    function at(name,code) {
      const field=fields.get(name);
      requireLog(field && field.code === code,"Unsupported DataFlash GPS field: " + name);
      return field.position;
    }
    const time=at("TimeUS","Q"), fix=at("Status","B"), alt=at("Alt","e"), speed=at("Spd","f");
    const instance=fields.has("I") ? at("I","B") : null;
    return (view,pos,out) => {
      if (instance !== null && view.getUint8(pos+instance) !== 0) return;
      out.add(Number(view.getBigUint64(pos+time,true)),view.getUint8(pos+fix),
        view.getInt32(pos+alt,true)/100,view.getFloat32(pos+speed,true));
    };
  }

  function ardupilot(bytes,view) {
    const out=stream("ArduPilot");
    const layouts=new Map([[128,{length:89}]]);
    let frames=0;
    for (let p=0; p<bytes.length;) {
      requireLog(++frames <= MAX_FRAMES && p+3 <= bytes.length && bytes[p]===163 && bytes[p+1]===149);
      const id=bytes[p+2], layout=layouts.get(id);
      requireLog(layout,"Unknown DataFlash message without a format definition.");
      if (p+layout.length > bytes.length) {
        // The upstream test.BIN ends inside a non-GPS message. Never decode partial samples.
        requireLog(!layout.parse && id !== 128);
        return out.finish("Partial final non-GPS message ignored.");
      }
      if (id === 128) {
        const key=bytes[p+3], length=bytes[p+4], name=ascii(bytes,p+5,4);
        requireLog(length >= 3 && (key !== 128 || (length===89 && name==="FMT")));
        const parse = name==="GPS" ? apLayout(ascii(bytes,p+9,16),ascii(bytes,p+25,64),length) : null;
        layouts.set(key,{length,parse});
      } else if (layout.parse) layout.parse(view,p,out);
      p += layout.length;
    }
    return out.finish();
  }

  function parse(bytes) {
    requireLog(bytes instanceof Uint8Array && bytes.length <= MAX_BYTES,"Maximum binary log size is 32 MiB.");
    const view=new DataView(bytes.buffer,bytes.byteOffset,bytes.length);
    if (ULOG.every((n,i)=>bytes[i]===n)) return px4(bytes,view);
    if (bytes[0]===163 && bytes[1]===149 && bytes[2]===128) return ardupilot(bytes,view);
    throw new Error("Choose a PX4 ULog (.ulg) or ArduPilot DataFlash (.bin) recording.");
  }

  function converted(text) {
    const lines=text.replace(/^\uFEFF/,"").split(/\r?\n/);
    if (lines.at(-1)==="") lines.pop();
    requireLog(lines.shift()===header && lines.length && lines.length<=MAX_ROWS);
    const source=lines[0].split(",")[0];
    requireLog(["PX4","ArduPilot"].includes(source));
    const out=stream(source);
    for (const row of lines) {
      const values=row.split(",");
      requireLog(values.length===5 && values[0]===source && /^\d+$/.test(values[1]) &&
        /^\d+$/.test(values[2]) && values.slice(3).every(v=>/^-?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?$/.test(v)));
      out.add(...values.slice(1).map(Number));
    }
    return out.finish();
  }

  return {parse,converted,header,MAX_BYTES,MAX_ROWS};
})();
if (typeof module !== "undefined") module.exports=ControllerLogs;
